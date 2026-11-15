"""Fullscreen Pillow-composited Swiss-Motorsport cockpit overlay and 5-zone F1 24 HUD."""

from __future__ import annotations

import ctypes
import math
import os
import sys
import time
import tkinter as tk
from typing import Any, Dict, List, Optional, Tuple

from PIL import Image, ImageDraw, ImageFilter, ImageFont, ImageTk

from controller.input_macros import WindowsJoystickReader
from controller.session_engine import AutomatedSessionEngine, OVERLAY_PRESET_ORDER
from controller.web.database import QueueError
from controller.web.models import formatMsToLapTime


REF_WIDTH  = 1920
REF_HEIGHT = 1080
CHROMA_BG  = "#010203"
CHROMA_RGB = (1, 2, 3)
MODAL_BG   = "#070b12"

GWL_EXSTYLE            = -20
WS_EX_LAYERED          = 0x00080000
WS_EX_TRANSPARENT      = 0x00000020
MONITOR_DEFAULTTOPRIMARY = 1

PRESET_UI_SPECS: List[Dict[str, Any]] = [
    {
        "name": "Sanft / Besucher",
        "short": "SANFT",
        "hudTag": "EINST.",
        "subtitle": "Einsteiger • 40% Motion",
        "gainPct": 40,
        "accent": (74, 222, 128),
        "subColor": (134, 239, 172),
    },
    {
        "name": "Standard",
        "short": "STANDARD",
        "hudTag": "STD",
        "subtitle": "Messe-Mix • 70% Motion",
        "gainPct": 70,
        "accent": (34, 211, 238),
        "subColor": (103, 232, 249),
    },
    {
        "name": "Intensiv / Racer",
        "short": "RACER",
        "hudTag": "PRO",
        "subtitle": "Profi • 100% Motion",
        "gainPct": 100,
        "accent": (248, 113, 113),
        "subColor": (252, 165, 165),
    },
    {
        "name": "Ferner Modus",
        "short": "FERNER",
        "hudTag": "EXTREM",
        "subtitle": "Extrem • 115% Motion",
        "gainPct": 115,
        "accent": (245, 158, 11),
        "subColor": (252, 211, 77),
    },
]

_PRESET_LOOKUP: Dict[str, Dict[str, Any]] = {spec["name"]: spec for spec in PRESET_UI_SPECS}
_FONT_CACHE: Dict[Tuple[int, str, bool], ImageFont.FreeTypeFont] = {}


class _Point(ctypes.Structure):
    _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]


class _Rect(ctypes.Structure):
    _fields_ = [
        ("left", ctypes.c_long),
        ("top", ctypes.c_long),
        ("right", ctypes.c_long),
        ("bottom", ctypes.c_long),
    ]


class _MonitorInfo(ctypes.Structure):
    _fields_ = [
        ("cbSize", ctypes.c_ulong),
        ("rcMonitor", _Rect),
        ("rcWork", _Rect),
        ("dwFlags", ctypes.c_ulong),
    ]


def enablePerMonitorDpiAwareness() -> None:
    """Enables Windows Per-Monitor DPI awareness so fullscreen coordinates stay 1:1 physical pixels."""
    if not sys.platform.startswith("win"):
        return

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
        return
    except Exception:
        pass

    try:
        ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass


def getPrimaryMonitorBounds(fallbackWidget: Optional[tk.Misc] = None) -> Tuple[int, int, int, int]:
    """Returns (left, top, width, height) of the primary monitor in physical pixels."""
    if sys.platform.startswith("win"):
        try:
            user32 = ctypes.windll.user32
            hMon = user32.MonitorFromPoint(_Point(0, 0), MONITOR_DEFAULTTOPRIMARY)
            info = _MonitorInfo()
            info.cbSize = ctypes.sizeof(_MonitorInfo)
            if user32.GetMonitorInfoW(hMon, ctypes.byref(info)):
                rc = info.rcMonitor
                w = max(800, int(rc.right - rc.left))
                h = max(600, int(rc.bottom - rc.top))
                return int(rc.left), int(rc.top), w, h
        except Exception:
            pass

    if fallbackWidget is not None:
        return (
            0,
            0,
            max(800, int(fallbackWidget.winfo_screenwidth())),
            max(600, int(fallbackWidget.winfo_screenheight())),
        )
    return 0, 0, REF_WIDTH, REF_HEIGHT


def loadOverlayFont(sizePx: int, weight: str = "Bold", mono: bool = False) -> ImageFont.FreeTypeFont:
    """Loads and caches Bahnschrift / Segoe UI / Consolas fonts with German glyph support."""
    sz = max(9, int(round(sizePx)))
    key = (sz, weight, mono)
    if key in _FONT_CACHE:
        return _FONT_CACHE[key]

    candidates = (
        ["consolab.ttf" if weight in ("Bold", "SemiBold") else "consola.ttf", "bahnschrift.ttf", "segoeui.ttf"]
        if mono
        else [
            "bahnschrift.ttf",
            "segoeuib.ttf" if weight in ("Bold", "SemiBold") else "segoeui.ttf",
            "arialbd.ttf" if weight == "Bold" else "arial.ttf",
        ]
    )

    loaded: Optional[ImageFont.FreeTypeFont] = None
    for path in candidates:
        try:
            font = ImageFont.truetype(path, sz)
            if path == "bahnschrift.ttf" and hasattr(font, "set_variation_by_name"):
                try:
                    font.set_variation_by_name(weight)
                except Exception:
                    pass
            loaded = font
            break
        except Exception:
            continue

    if loaded is None:
        try:
            loaded = ImageFont.load_default(size=sz)
        except TypeError:
            loaded = ImageFont.load_default()

    _FONT_CACHE[key] = loaded
    return loaded


def rgbaToChromaRgb(rgbaImg: Image.Image) -> Image.Image:
    """Converts a semi-transparent HUD pod into an RGB image keyed cleanly on CHROMA_RGB."""
    alpha = rgbaImg.getchannel("A")
    mask  = alpha.point(lambda a: 255 if a >= 84 else 0)
    darkGlass = Image.new("RGBA", rgbaImg.size, (10, 14, 22, 255))
    interior  = Image.alpha_composite(darkGlass, rgbaImg).convert("RGB")
    chromaOut = Image.new("RGB", rgbaImg.size, CHROMA_RGB)
    chromaOut.paste(interior, (0, 0), mask)
    return chromaOut


class OverlayArtworkRenderer:
    """
    Renders pixel-accurate Pillow RGBA artwork for every HEXADRIVE cockpit screen
    (Welcome, Vehicle Briefing, 5-Zone Driving HUD, Session End, Emergency Stop).
    """

    def __init__(self, baseImagePath: Optional[str] = None):
        if baseImagePath is None:
            repoRoot = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
            baseImagePath = os.path.join(repoRoot, "images", "Base_Screen.png")
        self._baseImagePath   = baseImagePath
        self._backdropCache: Dict[Tuple[int, int, int], Image.Image] = {}

    def _getScaleAndOrigin(self, w: int, h: int) -> Tuple[float, float, float]:
        scale = min(w / float(REF_WIDTH), h / float(REF_HEIGHT))
        ox = (w - REF_WIDTH * scale) * 0.5
        oy = (h - REF_HEIGHT * scale) * 0.5
        return scale, ox, oy

    def _getBackdrop(self, w: int, h: int, darknessAlpha: int = 175) -> Image.Image:
        """Builds blurred darkened cockpit backdrop from Base_Screen.png with procedural fallback."""
        key = (w, h, darknessAlpha)
        if key in self._backdropCache:
            return self._backdropCache[key].copy()

        if os.path.isfile(self._baseImagePath):
            try:
                raw = Image.open(self._baseImagePath).convert("RGBA")
                srcW, srcH = raw.size
                ratio = max(w / float(srcW), h / float(srcH))
                rw, rh = max(1, int(round(srcW * ratio))), max(1, int(round(srcH * ratio)))
                resized = raw.resize((rw, rh), Image.Resampling.LANCZOS)
                cx = max(0, (rw - w) // 2)
                cy = max(0, (rh - h) // 2)
                bg = resized.crop((cx, cy, cx + w, cy + h))
                bg = bg.filter(ImageFilter.GaussianBlur(radius=max(1.5, 3.2 * min(w / 1920.0, h / 1080.0))))
            except Exception:
                bg = self._buildProceduralBackdrop(w, h)
        else:
            bg = self._buildProceduralBackdrop(w, h)

        # Vignette overlay matching top halo shadow and darkened bottom console
        tint = Image.new("RGBA", (w, h), (7, 11, 18, darknessAlpha))
        bg = Image.alpha_composite(bg, tint)

        grad = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        gd = ImageDraw.Draw(grad)
        bandH = max(1, int(h * 0.16))
        for i in range(bandH):
            aTop = int(90 * (1.0 - i / float(bandH)))
            gd.line([(0, i), (w, i)], fill=(5, 8, 14, aTop))
            gd.line([(0, h - 1 - i), (w, h - 1 - i)], fill=(5, 8, 14, int(aTop * 1.15)))
        bg = Image.alpha_composite(bg, grad)

        self._backdropCache[key] = bg
        return bg.copy()

    @staticmethod
    def _buildProceduralBackdrop(w: int, h: int) -> Image.Image:
        """Fallback cockpit-silhouette gradient if Base_Screen.png is absent."""
        bg = Image.new("RGBA", (w, h), (10, 15, 24, 255))
        draw = ImageDraw.Draw(bg)
        draw.ellipse([-w * 0.15, h * 0.10, w * 1.15, h * 1.35], fill=(16, 25, 38, 255))
        draw.pieslice([-w * 0.2, -h * 0.28, w * 1.2, h * 0.45], 0, 180, fill=(6, 9, 14, 255))
        return bg.filter(ImageFilter.GaussianBlur(radius=2.0))

    @staticmethod
    def _addGlowRect(
        base: Image.Image,
        box: Tuple[float, float, float, float],
        radius: int,
        colorRgb: Tuple[int, int, int],
        alpha: int = 125,
        strokeWidth: int = 5,
        blurRadius: int = 12,
    ) -> Image.Image:
        """Composites a soft Gaussian-blurred neon border glow around a rounded rectangle."""
        glow = Image.new("RGBA", base.size, (0, 0, 0, 0))
        gd = ImageDraw.Draw(glow)
        gd.rounded_rectangle(
            box,
            radius=max(2, int(radius)),
            outline=colorRgb + (alpha,),
            width=max(2, int(strokeWidth)),
        )
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(1, int(blurRadius))))
        return Image.alpha_composite(base, glow)

    @staticmethod
    def _drawTextGlow(
        base: Image.Image,
        pos: Tuple[float, float],
        text: str,
        font: ImageFont.FreeTypeFont,
        fillRgba: Tuple[int, int, int, int],
        glowRgb: Tuple[int, int, int],
        anchor: str = "mm",
        blurRadius: int = 6,
        glowAlpha: int = 140,
    ) -> Image.Image:
        """Draws sharp text accompanied by a soft ambient neon glow halo."""
        glow = Image.new("RGBA", base.size, (0, 0, 0, 0))
        gd = ImageDraw.Draw(glow)
        gd.text(pos, text, font=font, fill=glowRgb + (glowAlpha,), anchor=anchor)
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(1, int(blurRadius))))
        out = Image.alpha_composite(base, glow)
        ImageDraw.Draw(out).text(pos, text, font=font, fill=fillRgba, anchor=anchor)
        return out

    # =========================================================================
    # WELCOME SCREEN (Welcome_Select_Screen.jpg)
    # =========================================================================

    def computeWelcomeCardRects(
        self, w: int, h: int, showFerner: bool
    ) -> Tuple[List[Tuple[Dict[str, Any], Tuple[int, int, int, int]]], Optional[Tuple[int, int, int, int]], Tuple[int, int, int, int]]:
        """Computes hit-testable screen pixel bounds for preset cards, Ferner hint, and OK bar."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        visibleSpecs = PRESET_UI_SPECS if showFerner else PRESET_UI_SPECS[:3]
        count = len(visibleSpecs)

        cardW = (308.0 if showFerner else 398.0) * s
        gap   = (24.0 if showFerner else 30.0) * s
        totalW = count * cardW + (count - 1) * gap
        startX = ox + (REF_WIDTH * s - totalW) * 0.5
        y1 = oy + 416.0 * s
        y2 = oy + 664.0 * s

        cards: List[Tuple[Dict[str, Any], Tuple[int, int, int, int]]] = []
        for idx, spec in enumerate(visibleSpecs):
            x1 = startX + idx * (cardW + gap)
            cards.append((spec, (int(x1), int(y1), int(x1 + cardW), int(y2))))

        fernerRect = (
            (int(w - 235 * s), int(h - 72 * s), int(w - 24 * s), int(h - 20 * s))
            if not showFerner
            else None
        )
        confirmRect = (int(ox + 340 * s), int(oy + 986 * s), int(ox + 1580 * s), int(oy + 1076 * s))
        return cards, fernerRect, confirmRect

    def renderWelcomeScreen(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> Image.Image:
        """Renders Screen 1 (Welcome + Sanft/Standard/Racer cards) matching Welcome_Select_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=168)

        driver     = engineSnap.get("driver") or {}
        nick       = str(driver.get("nickname") or "MAX M.").upper()
        activeName = str(engineSnap.get("selectedPreset") or "Standard")
        showFerner = (activeName == "Ferner Modus")

        # 1. Top header: HEXADRIVE // 6DoF SIMULATOR
        self._drawSplitHeader(canvas, w * 0.5, oy + 52 * s, "HEXADRIVE", "// 6DoF SIMULATOR", 24 * s, (203, 213, 225))

        # 2. Hero greeting + subtitle
        titleFont = loadOverlayFont(84 * s, "Bold")
        subFont   = loadOverlayFont(36 * s, "Regular")
        d = ImageDraw.Draw(canvas)
        d.text((w * 0.5, oy + 206 * s), f"WILLKOMMEN, {nick}", font=titleFont, fill=(255, 255, 255, 255), anchor="mm")
        d.text((w * 0.5, oy + 280 * s), "WÄHLE DEIN FAHRERLEBNIS", font=subFont, fill=(168, 178, 194, 245), anchor="mm")

        # 3. Preset glass cards row
        cards, fernerRect, _ = self.computeWelcomeCardRects(w, h, showFerner)
        for spec, rect in cards:
            canvas = self._drawWelcomeCard(canvas, rect, spec, spec["name"] == activeName, s)

        # Subtle hidden corner trigger for Ferner Modus
        if fernerRect is not None:
            fd = ImageDraw.Draw(canvas)
            fd.rounded_rectangle(fernerRect, radius=max(4, int(8 * s)), fill=(12, 18, 28, 170), outline=(51, 65, 85, 130), width=1)
            fd.text(
                ((fernerRect[0] + fernerRect[2]) * 0.5, (fernerRect[1] + fernerRect[3]) * 0.5),
                ">+  FERNER MODUS",
                font=loadOverlayFont(14 * s, "SemiBold"),
                fill=(120, 134, 152, 220),
                anchor="mm",
            )

        # 4. Bottom hairline divider & control hint bar (alpha-composited so canvas stays opaque)
        divY = int(oy + 994 * s)
        footerLayer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        fd = ImageDraw.Draw(footerLayer)
        fd.rectangle([0, divY, w, h], fill=(7, 11, 18, 188))
        fd.line([(0, divY), (w, divY)], fill=(255, 255, 255, 42), width=max(1, int(s)))
        canvas = Image.alpha_composite(canvas, footerLayer)

        self._drawFooterSegments(
            canvas,
            w * 0.5,
            oy + 1036 * s,
            [
                ("SCHALTWIPPEN: ", (148, 163, 184)),
                ("AUSWAHL", (241, 245, 249)),
                ("   •   ", (100, 116, 139)),
                ("OK-BUTTON: ", (148, 163, 184)),
                ("BESTÄTIGEN", (241, 245, 249)),
                ("   •   ", (100, 116, 139)),
                ("BEREIT IN ", (148, 163, 184)),
                ("STARTPOSITION", (241, 245, 249)),
            ],
            fontSize=21 * s,
        )
        return canvas

    def _drawWelcomeCard(
        self,
        canvas: Image.Image,
        rect: Tuple[int, int, int, int],
        spec: Dict[str, Any],
        isSelected: bool,
        s: float,
    ) -> Image.Image:
        """Draws a single frosted-glass preset card with top ambient aura & AKTIV notch."""
        x1, y1, x2, y2 = rect
        rad    = max(6, int(14 * s))
        accent = spec["accent"]

        if isSelected:
            canvas = self._addGlowRect(canvas, rect, rad, accent, alpha=165, strokeWidth=max(4, int(10 * s)), blurRadius=max(4, int(16 * s)))

        # Translucent frosted fill + subtle upper edge aura inside card
        layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        fillCol = (10, 32, 46, 168) if isSelected else (14, 21, 32, 138)
        ld.rounded_rectangle(rect, radius=rad, fill=fillCol)

        # Soft top radial highlight clipped visually along top inner half
        aura = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ad = ImageDraw.Draw(aura)
        cx = (x1 + x2) * 0.5
        ad.ellipse([x1 + 30 * s, y1 - 36 * s, x2 - 30 * s, y1 + 88 * s], fill=accent + (72 if isSelected else 42,))
        aura = aura.filter(ImageFilter.GaussianBlur(radius=max(3, int(22 * s))))

        mask = Image.new("L", canvas.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle(rect, radius=rad, fill=255)
        cardLayer = Image.alpha_composite(layer, aura)
        clipped   = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        clipped.paste(cardLayer, (0, 0), mask)
        canvas = Image.alpha_composite(canvas, clipped)

        # Card outline + colored top accent strip
        d = ImageDraw.Draw(canvas)
        if isSelected:
            d.rounded_rectangle(rect, radius=rad, outline=accent + (255,), width=max(2, int(4 * s)))
            # Top-center trapezoid notch
            nw = 98 * s
            nh = 8 * s
            d.polygon(
                [
                    (cx - nw * 0.5, y1 + 1),
                    (cx + nw * 0.5, y1 + 1),
                    (cx + nw * 0.42, y1 + nh),
                    (cx - nw * 0.42, y1 + nh),
                ],
                fill=accent + (255,),
            )
            # Bottom-center glowing AKTIV chamfered pill
            bw, bh = 114 * s, 30 * s
            by1, by2 = y2 - bh * 0.5, y2 + bh * 0.5
            d.polygon(
                [
                    (cx - bw * 0.43, by1),
                    (cx + bw * 0.43, by1),
                    (cx + bw * 0.5, by2),
                    (cx - bw * 0.5, by2),
                ],
                fill=(165, 243, 252, 255) if accent == (34, 211, 238) else accent + (255,),
                outline=(255, 255, 255, 190),
            )
            d.text((cx, y2), "AKTIV", font=loadOverlayFont(18 * s, "Bold"), fill=(6, 16, 26, 255), anchor="mm")
        else:
            d.rounded_rectangle(rect, radius=rad, outline=(120, 134, 152, 130), width=max(1, int(2 * s)))
            d.line([(x1 + rad, y1 + 1), (x2 - rad, y1 + 1)], fill=accent + (185,), width=max(1, int(2 * s)))

        # Crisp centered title and subtitle
        cy = (y1 + y2) * 0.5
        d.text((cx, cy - 16 * s), spec["short"], font=loadOverlayFont(44 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((cx, cy + 36 * s), spec["subtitle"], font=loadOverlayFont(23 * s, "SemiBold"), fill=spec["subColor"] + (245,), anchor="mm")
        return canvas

    # =========================================================================
    # BRIEFING SCREEN (Anweisungen_Screen.jpg)
    # =========================================================================

    def renderBriefingScreen(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> Image.Image:
        """Renders Screen 2 (Pedals, Automatic, Red E-Stop Stripe) matching Anweisungen_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=184)

        # 1. Header with red '//' glow & Hero Title
        canvas = self._drawHeaderRedSlash(
            canvas, w * 0.5, oy + 102 * s, "HEXADRIVE", " // ", "FAHRZEUG-EINWEISUNG", 25 * s
        )
        ImageDraw.Draw(canvas).text(
            (w * 0.5, oy + 186 * s),
            "SO FUNKTIONIERT ES",
            font=loadOverlayFont(76 * s, "Bold"),
            fill=(255, 255, 255, 255),
            anchor="mm",
        )

        # 2. Three equal frosted instruction cards
        cardW = 450.0 * s
        gap   = 28.0 * s
        startX = ox + (REF_WIDTH * s - (3 * cardW + 2 * gap)) * 0.5
        cy1, cy2 = oy + 320.0 * s, oy + 622.0 * s
        briefItems = [
            {"kind": "gas",   "title": "RECHTS: GAS",   "sub": "Gaspedal drücken",            "accent": (74, 222, 128)},
            {"kind": "brake", "title": "MITTE: BREMSE", "sub": "Bremspedal drücken",          "accent": (248, 113, 113)},
            {"kind": "auto",  "title": "AUTOMATIK",     "sub": "Schalten wird nicht benötigt", "accent": (34, 211, 238)},
        ]

        for idx, item in enumerate(briefItems):
            x1 = startX + idx * (cardW + gap)
            rect = (int(x1), int(cy1), int(x1 + cardW), int(cy2))
            canvas = self._drawBriefingCard(canvas, rect, item, s)

        # 3. Full-width 45-degree red/black hazard stripe band + glowing red E-Stop banner
        hazY1, hazY2 = int(oy + 674 * s), int(oy + 836 * s)
        canvas = self._drawHazardStripAndEstopBox(canvas, w, hazY1, hazY2, ox, s)

        # 4. Bottom countdown + circular spinner + hardware status hint
        remSec = max(0, int(math.ceil(float(engineSnap.get("briefingRemainingSec", 8.0)))))
        totSec = max(1.0, float(engineSnap.get("briefingTotalSec", 8.0)))
        frac   = max(0.0, min(1.0, float(engineSnap.get("briefingRemainingSec", 0.0)) / totSec))

        canvas = self._drawFooterSegments(
            canvas,
            w * 0.5 - 26 * s,
            oy + 1018 * s,
            [
                ("BEREIT? LENKRAD-TASTE DRÜCKEN", (241, 245, 249)),
                ("•", (168, 178, 194)),
                ("START IN ", (241, 245, 249)),
                (f"{remSec}s", (255, 255, 255)),
            ],
            fontSize=29 * s,
        )
        # Circular progress spinner right beside footer text
        d = ImageDraw.Draw(canvas)
        scx = w * 0.5 + 372 * s
        scy = oy + 1018 * s
        sr  = 16 * s
        d.ellipse([scx - sr, scy - sr, scx + sr, scy + sr], outline=(71, 85, 105, 180), width=max(2, int(3 * s)))
        d.arc([scx - sr, scy - sr, scx + sr, scy + sr], start=-90, end=-90 + int(360 * frac), fill=(241, 245, 249, 255), width=max(2, int(3 * s)))

        hw = publicState.get("hardware", {})
        if hw.get("connected") and int(hw.get("stateId", 0)) != 5:
            d.text(
                (w * 0.5, oy + 960 * s),
                f"6DoF Plattform nullt ({hw.get('stateName', 'HOMING')})...",
                font=loadOverlayFont(18 * s, "SemiBold"),
                fill=(251, 191, 36, 235),
                anchor="mm",
            )
        return canvas

    def _drawBriefingCard(
        self,
        canvas: Image.Image,
        rect: Tuple[int, int, int, int],
        item: Dict[str, Any],
        s: float,
    ) -> Image.Image:
        """Draws one frosted instruction card with a glowing vector pedal or automatic icon."""
        x1, y1, x2, y2 = rect
        rad = max(6, int(14 * s))
        cx  = (x1 + x2) * 0.5

        layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.rounded_rectangle(rect, radius=rad, fill=(18, 25, 36, 172), outline=(148, 163, 184, 92), width=max(1, int(2 * s)))
        canvas = Image.alpha_composite(canvas, layer)

        iconCy = y1 + 102 * s
        if item["kind"] in ("gas", "brake"):
            canvas = self._drawPedalBootIcon(canvas, cx, iconCy, item["accent"], s)
        else:
            canvas = self._drawAutomaticIcon(canvas, cx, iconCy, item["accent"], s)

        d = ImageDraw.Draw(canvas)
        d.text((cx, y1 + 214 * s), item["title"], font=loadOverlayFont(40 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((cx, y1 + 262 * s), item["sub"], font=loadOverlayFont(23 * s, "Regular"), fill=(203, 213, 225, 240), anchor="mm")
        return canvas

    @staticmethod
    def _drawPedalBootIcon(
        canvas: Image.Image, cx: float, cy: float, colorRgb: Tuple[int, int, int], s: float
    ) -> Image.Image:
        """Draws the tilted glowing neon racing-shoe on pedal icon matching Anweisungen_Screen.jpg."""
        glowLayer  = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        sharpLayer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))

        # Horizontal pedal ground bar + sleek rounded-sole racing shoe silhouette
        bar = [(cx - 58 * s, cy + 44 * s), (cx + 26 * s, cy + 44 * s)]
        shoe = [
            (cx - 52 * s, cy - 10 * s),
            (cx - 56 * s, cy + 2 * s),
            (cx - 34 * s, cy + 26 * s),
            (cx - 12 * s, cy + 32 * s),
            (cx + 6 * s, cy + 26 * s),
            (cx + 22 * s, cy + 8 * s),
            (cx + 38 * s, cy - 22 * s),
            (cx + 16 * s, cy - 42 * s),
            (cx + 2 * s, cy - 20 * s),
            (cx - 18 * s, cy - 8 * s),
            (cx - 42 * s, cy - 14 * s),
        ]
        laces = [
            ((cx - 10 * s, cy - 6 * s), (cx - 2 * s, cy + 4 * s)),
            ((cx + 2 * s, cy - 14 * s), (cx + 10 * s, cy - 4 * s)),
            ((cx + 12 * s, cy - 24 * s), (cx + 20 * s, cy - 14 * s)),
        ]

        for layer, widthAdd, alpha in ((glowLayer, 6, 175), (sharpLayer, 0, 255)):
            ld = ImageDraw.Draw(layer)
            col = colorRgb + (alpha,)
            fillCol = colorRgb + (34 if widthAdd == 0 else 48,)
            ld.line(bar, fill=col, width=max(2, int((5 + widthAdd) * s)))
            ld.polygon(shoe, fill=fillCol, outline=col, width=max(2, int((4 + widthAdd * 0.7) * s)))
            for p1, p2 in laces:
                ld.line([p1, p2], fill=col, width=max(1, int((2.5 + widthAdd * 0.5) * s)))

        glowLayer = glowLayer.filter(ImageFilter.GaussianBlur(radius=max(2, int(10 * s))))
        out = Image.alpha_composite(canvas, glowLayer)
        return Image.alpha_composite(out, sharpLayer)

    @staticmethod
    def _drawAutomaticIcon(
        canvas: Image.Image, cx: float, cy: float, cyanRgb: Tuple[int, int, int], s: float
    ) -> Image.Image:
        """Draws dual silver gears on the left + glowing cyan D-arc on the right."""
        base = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        bd = ImageDraw.Draw(base)

        def _gear(gx: float, gy: float, rOut: float, teeth: int) -> None:
            pts = []
            rIn = rOut * 0.75
            for t in range(teeth * 2):
                a1 = (t * math.pi) / teeth - 0.14
                a2 = (t * math.pi) / teeth + 0.14
                rad = rOut if t % 2 == 0 else rIn
                pts.append((gx + math.cos(a1) * rad, gy + math.sin(a1) * rad))
                pts.append((gx + math.cos(a2) * rad, gy + math.sin(a2) * rad))
            bd.polygon(pts, fill=(44, 52, 66, 210), outline=(148, 163, 184, 210), width=max(1, int(2 * s)))
            bd.ellipse([gx - rOut * 0.36, gy - rOut * 0.36, gx + rOut * 0.36, gy + rOut * 0.36], fill=(18, 25, 36, 255), outline=(148, 163, 184, 190), width=max(1, int(2 * s)))

        _gear(cx - 26 * s, cy - 22 * s, 22 * s, 8)
        _gear(cx - 28 * s, cy + 20 * s, 26 * s, 8)

        # Glowing cyan semicircular right ring + bold 'D'
        glow = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        sharp = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        rcx, rcy = cx + 6 * s, cy
        rRing = 48 * s
        arcBox = [rcx - rRing, rcy - rRing, rcx + rRing, rcy + rRing]
        dFont = loadOverlayFont(58 * s, "Bold")

        for target, addW, alpha in ((glow, 6, 170), (sharp, 0, 255)):
            td = ImageDraw.Draw(target)
            td.arc(arcBox, start=-90, end=90, fill=cyanRgb + (alpha,), width=max(2, int((5 + addW) * s)))
            td.text((rcx + 22 * s, rcy), "D", font=dFont, fill=cyanRgb + (alpha,), anchor="mm")

        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, int(8 * s))))
        out = Image.alpha_composite(canvas, base)
        out = Image.alpha_composite(out, glow)
        return Image.alpha_composite(out, sharp)

    def _drawHazardStripAndEstopBox(
        self, canvas: Image.Image, w: int, y1: int, y2: int, ox: float, s: float
    ) -> Image.Image:
        """Draws the full-width diagonal hazard stripes and centered glowing red E-Stop card."""
        bandH = max(4, y2 - y1)
        band = Image.new("RGBA", (w, bandH), (12, 12, 16, 235))
        bd = ImageDraw.Draw(band)
        stripeW = max(12, int(34 * s))
        step = stripeW * 2
        for x in range(-bandH - step, w + bandH + step, step):
            bd.polygon(
                [(x, bandH), (x + stripeW, bandH), (x + stripeW + bandH, 0), (x + bandH, 0)],
                fill=(185, 22, 22, 230),
            )
        canvas.alpha_composite(band, (0, y1))

        # Centered dark crimson warning container
        bx1 = int(ox + 272 * s)
        bx2 = int(ox + 1648 * s)
        box = (bx1, y1, bx2, y2)
        rad = max(6, int(14 * s))
        canvas = self._addGlowRect(canvas, box, rad, (239, 68, 68), alpha=185, strokeWidth=max(4, int(12 * s)), blurRadius=max(4, int(15 * s)))

        boxFill = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        bfd = ImageDraw.Draw(boxFill)
        bfd.rounded_rectangle(box, radius=rad, fill=(38, 8, 12, 235), outline=(248, 70, 70, 255), width=max(2, int(3 * s)))
        canvas = Image.alpha_composite(canvas, boxFill)

        # Left 3D metallic red E-Stop push button
        btnCx = bx1 + 112 * s
        btnCy = (y1 + y2) * 0.5
        d = ImageDraw.Draw(canvas)
        for r, fillCol in (
            (54 * s, (30, 32, 36, 255)),
            (48 * s, (78, 82, 90, 255)),
            (41 * s, (22, 24, 28, 255)),
            (37 * s, (220, 32, 32, 255)),
            (31 * s, (245, 48, 48, 255)),
        ):
            d.ellipse([btnCx - r, btnCy - r, btnCx + r, btnCy + r], fill=fillCol)
        d.arc(
            [btnCx - 29 * s, btnCy - 29 * s, btnCx + 29 * s, btnCy + 29 * s],
            start=195,
            end=335,
            fill=(255, 190, 190, 195),
            width=max(2, int(4 * s)),
        )

        # Multi-line formatted warning typography
        tx = bx1 + 206 * s
        canvas = self._drawTextGlow(
            canvas,
            (tx, y1 + 36 * s),
            "BEI ÜBELKEIT ODER UNWOHLSEIN:",
            loadOverlayFont(28 * s, "Bold"),
            (248, 113, 113, 255),
            (220, 38, 38),
            anchor="lm",
            blurRadius=max(1, int(4 * s)),
            glowAlpha=110,
        )
        self._drawInlineSegments(
            canvas,
            tx,
            y1 + 78 * s,
            [
                ("Sofort dem Personal Bescheid geben oder den ", (241, 245, 249), "Regular"),
                ("GROSSEN ROTEN", (248, 113, 113), "Bold"),
            ],
            26 * s,
        )
        self._drawInlineSegments(
            canvas,
            tx,
            y1 + 118 * s,
            [
                ("KNOPF RECHTS", (248, 113, 113), "Bold"),
                (" drücken / draufhauen!", (241, 245, 249), "Regular"),
            ],
            26 * s,
        )
        return canvas

    # =========================================================================
    # SESSION END SCREEN (Abschluss_Screen.jpg)
    # =========================================================================

    def renderEndScreen(self, w: int, h: int, engineSnap: Dict[str, Any]) -> Image.Image:
        """Renders Screen 4 (Rank, Hero Best Lap, Mode, Safe Exit) matching Abschluss_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=176)
        summary = engineSnap.get("lastSummary") or {}
        driver  = engineSnap.get("driver") or {}
        nick    = str(summary.get("nickname") or driver.get("nickname") or "FAHRER").upper()

        # 1. Top-left header: HEXADRIVE // SESSION BEENDET
        canvas = self._drawInlineSegments(
            canvas,
            ox + 114 * s,
            oy + 68 * s,
            [
                ("HEXADRIVE", (239, 68, 68), "Bold"),
                ("  //  ", (148, 163, 184), "Regular"),
                ("SESSION BEENDET", (226, 232, 240), "SemiBold"),
            ],
            fontSize=24 * s,
        )

        # 2. Tilted Checkered Flag icon + Hero Headline
        self._drawCheckeredFlag(canvas, ox + 114 * s, oy + 144 * s, s)
        ImageDraw.Draw(canvas).text(
            (ox + 236 * s, oy + 188 * s),
            f"ZIEL ERREICHT, {nick}!",
            font=loadOverlayFont(78 * s, "Bold"),
            fill=(255, 255, 255, 255),
            anchor="lm",
        )

        # 3. Three Summary Stat Cards
        # Left Card: Daily Rank
        leftRect = (int(ox + 196 * s), int(oy + 436 * s), int(ox + 564 * s), int(oy + 612 * s))
        if summary.get("dailyRank"):
            rankVal = f"#{summary['dailyRank']} / {summary.get('dailyTotal', 1)}"
        elif summary.get("bestLapMs"):
            rankVal = "OFF-TRACK"
        else:
            rankVal = "-- / --"
        canvas = self._drawResultSideCard(canvas, leftRect, "TAGES-RANG:", rankVal, 54 * s, s)

        # Center Hero Card: DEINE BESTZEIT with carbon lines & red glowing top bar
        midRect = (int(ox + 602 * s), int(oy + 394 * s), int(ox + 1318 * s), int(oy + 644 * s))
        bestStr = str(summary.get("bestLapFormatted") or "--:--.---")
        canvas  = self._drawResultHeroCard(canvas, midRect, bestStr, s)

        # Right Card: Mode
        rightRect = (int(ox + 1356 * s), int(oy + 436 * s), int(ox + 1724 * s), int(oy + 612 * s))
        rawPreset = str(summary.get("preset") or engineSnap.get("selectedPreset") or "Standard")
        shortPreset = _PRESET_LOOKUP.get(rawPreset, {}).get("short") or rawPreset.upper()
        canvas = self._drawResultSideCard(canvas, rightRect, "MODUS:", shortPreset, 44 * s, s)

        # 4. Bottom full-width exit banner with red/white angled stripe
        barRect = (int(ox + 96 * s), int(oy + 886 * s), int(ox + 1824 * s), int(oy + 960 * s))
        canvas = self._drawEndExitBanner(canvas, barRect, engineSnap, s)
        return canvas

    def _drawResultSideCard(
        self,
        canvas: Image.Image,
        rect: Tuple[int, int, int, int],
        label: str,
        value: str,
        valueFontPx: float,
        s: float,
    ) -> Image.Image:
        x1, y1, x2, y2 = rect
        rad = max(6, int(12 * s))
        layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.rounded_rectangle(rect, radius=rad, fill=(14, 21, 33, 188), outline=(120, 136, 158, 125), width=max(1, int(2 * s)))
        canvas = Image.alpha_composite(canvas, layer)

        d = ImageDraw.Draw(canvas)
        cx = (x1 + x2) * 0.5
        d.text((cx, y1 + 44 * s), label, font=loadOverlayFont(24 * s, "Regular"), fill=(186, 198, 214, 235), anchor="mm")
        d.text((cx, y1 + 114 * s), value, font=loadOverlayFont(valueFontPx, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        return canvas

    def _drawResultHeroCard(
        self, canvas: Image.Image, rect: Tuple[int, int, int, int], bestLapStr: str, s: float
    ) -> Image.Image:
        x1, y1, x2, y2 = rect
        rad = max(6, int(14 * s))
        cx  = (x1 + x2) * 0.5

        layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.rounded_rectangle(rect, radius=rad, fill=(13, 19, 30, 218), outline=(148, 163, 184, 115), width=max(1, int(2 * s)))
        # Subtle carbon horizontal scanlines inside center card
        for sy in range(y1 + 6, y2 - 4, max(3, int(4 * s))):
            ld.line([(x1 + 4, sy), (x2 - 4, sy)], fill=(255, 255, 255, 7), width=1)
        canvas = Image.alpha_composite(canvas, layer)

        # Glowing crimson top border + downward trapezoid notch
        glow = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        gd = ImageDraw.Draw(glow)
        gd.line([(x1 + rad, y1 + 1), (x2 - rad, y1 + 1)], fill=(239, 68, 68, 235), width=max(4, int(10 * s)))
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, int(10 * s))))
        canvas = Image.alpha_composite(canvas, glow)

        d = ImageDraw.Draw(canvas)
        d.line([(x1 + rad, y1 + 2), (x2 - rad, y1 + 2)], fill=(248, 70, 70, 255), width=max(2, int(4 * s)))
        d.polygon(
            [(cx - 46 * s, y1 + 2), (cx + 46 * s, y1 + 2), (cx + 36 * s, y1 + 12 * s), (cx - 36 * s, y1 + 12 * s)],
            fill=(248, 70, 70, 255),
        )
        d.text((cx, y1 + 46 * s), "DEINE BESTZEIT", font=loadOverlayFont(26 * s, "Regular"), fill=(203, 213, 225, 240), anchor="mm")
        canvas = self._drawTextGlow(
            canvas,
            (cx, y1 + 144 * s),
            bestLapStr,
            loadOverlayFont(114 * s, "Bold"),
            (255, 255, 255, 255),
            (186, 230, 253),
            anchor="mm",
            blurRadius=max(2, int(10 * s)),
            glowAlpha=110,
        )
        return canvas

    def _drawEndExitBanner(
        self, canvas: Image.Image, rect: Tuple[int, int, int, int], engineSnap: Dict[str, Any], s: float
    ) -> Image.Image:
        x1, y1, x2, y2 = rect
        rad = max(6, int(14 * s))
        layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.rounded_rectangle(rect, radius=rad, fill=(14, 21, 33, 200), outline=(148, 163, 184, 115), width=max(1, int(2 * s)))

        # Angled red/white left accent ribbon (alpha-composited, never overwriting banner fill)
        stripe = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        sd = ImageDraw.Draw(stripe)
        sd.polygon([(x1, y1), (x1 + 22 * s, y1), (x1 + 14 * s, y2), (x1, y2)], fill=(220, 38, 38, 255))
        sd.polygon([(x1 + 18 * s, y1), (x1 + 32 * s, y1), (x1 + 22 * s, y2), (x1 + 10 * s, y2)], fill=(248, 250, 252, 245))
        mask = Image.new("L", canvas.size, 0)
        ImageDraw.Draw(mask).rounded_rectangle(rect, radius=rad, fill=255)
        clippedStripe = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        clippedStripe.paste(stripe, (0, 0), mask)
        layer = Image.alpha_composite(layer, clippedStripe)
        canvas = Image.alpha_composite(canvas, layer)

        cy = (y1 + y2) * 0.5
        self._drawFooterSegments(
            canvas,
            (x1 + x2) * 0.5,
            cy,
            [
                ("BITTE ", (226, 232, 240)),
                ("VORSICHTIG AUSSTEIGEN", (255, 255, 255)),
                ("   •   ", (148, 163, 184)),
                ("DEINE SHARE-KARTE IST JETZT AUF DEINEM HANDY", (226, 232, 240)),
            ],
            fontSize=26 * s,
        )

        remSec = max(0, int(math.ceil(float(engineSnap.get("endScreenRemainingSec", 0.0)))))
        autoCycle = bool(engineSnap.get("autoCycleEnabled", True))
        note = (
            f"Nächster Fahrer in {remSec}s"
            if autoCycle
            else "Auto-Zyklus pausiert"
        )
        ImageDraw.Draw(canvas).text(
            (x2 - 12 * s, y2 + 34 * s),
            note,
            font=loadOverlayFont(18 * s, "SemiBold"),
            fill=(148, 163, 184, 210),
            anchor="rm",
        )
        return canvas

    @staticmethod
    def _drawCheckeredFlag(canvas: Image.Image, x: float, y: float, s: float) -> None:
        """Draws the tilted 3x2 checkered flag icon from Abschluss_Screen.jpg."""
        d = ImageDraw.Draw(canvas)
        d.line([(x + 14 * s, y + 8 * s), (x - 4 * s, y + 92 * s)], fill=(120, 130, 145, 220), width=max(2, int(3 * s)))
        cellW, cellH = 21 * s, 19 * s
        tiltX = -0.22
        for row in range(2):
            for col in range(3):
                isLight = ((row + col) % 2 == 0)
                colRgba = (148, 158, 174, 235) if isLight else (38, 46, 60, 210)
                bx = x + 16 * s + col * cellW + row * tiltX * cellH
                by = y + 8 * s + row * cellH
                pts = [
                    (bx, by),
                    (bx + cellW, by + 2 * s),
                    (bx + cellW + tiltX * cellH, by + cellH + 2 * s),
                    (bx + tiltX * cellH, by + cellH),
                ]
                d.polygon(pts, fill=colRgba)

    # =========================================================================
    # EMERGENCY STOP SCREEN
    # =========================================================================

    def renderEmergencyScreen(self, w: int, h: int, engineSnap: Dict[str, Any]) -> Tuple[Image.Image, Tuple[int, int, int, int]]:
        """Renders the Emergency Stop lock screen with a clickable reset button rectangle."""
        s, _, _ = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=195)
        redTint = Image.new("RGBA", (w, h), (75, 10, 18, 145))
        canvas = Image.alpha_composite(canvas, redTint)

        reason = str(engineSnap.get("emergencyReason") or "Not-Stopp ausgelöst!")
        canvas = self._addGlowRect(canvas, (18, 18, w - 18, h - 18), int(18 * s), (239, 68, 68), alpha=180, strokeWidth=max(4, int(10 * s)), blurRadius=16)

        canvas = self._drawTextGlow(
            canvas, (w * 0.5, h * 0.34), "NOT-STOPP AKTIV", loadOverlayFont(72 * s, "Bold"),
            (255, 255, 255, 255), (239, 68, 68), anchor="mm", blurRadius=12,
        )
        d = ImageDraw.Draw(canvas)
        d.text((w * 0.5, h * 0.45), "F1 24 PAUSIERT   •   6DoF PLATTFORM GESTOPPT", font=loadOverlayFont(28 * s, "SemiBold"), fill=(252, 165, 165, 255), anchor="mm")
        d.text((w * 0.5, h * 0.53), reason, font=loadOverlayFont(24 * s, "Regular"), fill=(241, 245, 249, 245), anchor="mm")

        btnRect = (int(w * 0.5 - 250 * s), int(h * 0.63), int(w * 0.5 + 250 * s), int(h * 0.63 + 82 * s))
        btnLayer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
        ImageDraw.Draw(btnLayer).rounded_rectangle(btnRect, radius=max(8, int(14 * s)), fill=(220, 38, 38, 245), outline=(254, 202, 202, 255), width=max(2, int(3 * s)))
        canvas = Image.alpha_composite(canvas, btnLayer)
        ImageDraw.Draw(canvas).text(
            (w * 0.5, (btnRect[1] + btnRect[3]) * 0.5),
            "NOT-STOPP QUITTIEREN (RESET)",
            font=loadOverlayFont(22 * s, "Bold"),
            fill=(255, 255, 255, 255),
            anchor="mm",
        )
        return canvas, btnRect

    # =========================================================================
    # RACING 5-ZONE HUD PODS (Racing_Screen.jpg)
    # =========================================================================

    def renderHudPods(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> List[Tuple[int, int, Image.Image]]:
        """Renders the 5 transparent HUD pods sized & positioned 1:1 like Racing_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        tel    = engineSnap.get("telemetry") or {}
        hw     = publicState.get("hardware", {})
        board  = publicState.get("leaderboard") or []
        driver = engineSnap.get("driver")
        phase  = str(engineSnap.get("phase") or "IDLE")

        pods: List[Tuple[int, int, Image.Image]] = []
        pods.append((int(ox + 72 * s), int(oy + 72 * s), self._renderPodTopLeftBest(s, engineSnap, board)))
        pods.append((int(ox + 402 * s), int(oy + 84 * s), self._renderPodTopCenterTiming(s, engineSnap, tel, driver, phase)))
        pods.append((int(ox + 1602 * s), int(oy + 72 * s), self._renderPodTopRightHexa(s, engineSnap, tel, hw)))
        pods.append((int(ox + 72 * s), int(oy + 236 * s), self._renderPodLeftSectorsAndG(s, tel)))
        pods.append((int(ox + 1510 * s), int(oy + 226 * s), self._renderPodRightTelemetryCluster(s, tel)))
        return pods

    def renderFullScreenFrame(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> Image.Image:
        """Renders a full-screen RGBA composite for any engine phase (used in headless tests & previews)."""
        phase = str(engineSnap.get("phase") or "IDLE")
        if phase == "EMERGENCY_STOP":
            frame, _ = self.renderEmergencyScreen(w, h, engineSnap)
            return frame
        if phase == "WELCOME_PREP":
            return self.renderWelcomeScreen(w, h, publicState, engineSnap)
        if phase == "HOMING_WAIT":
            return self.renderBriefingScreen(w, h, publicState, engineSnap)
        if phase == "SESSION_END":
            return self.renderEndScreen(w, h, engineSnap)

        bg = self._getBackdrop(w, h, darknessAlpha=25)
        for px, py, podRgba in self.renderHudPods(w, h, publicState, engineSnap):
            bg.alpha_composite(podRgba, (max(0, px), max(0, py)))
        return bg

    def _renderPodTopLeftBest(
        self, s: float, engineSnap: Dict[str, Any], board: List[Dict[str, Any]]
    ) -> Image.Image:
        pw, ph = max(80, int(224 * s)), max(36, int(88 * s))
        img = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)
        d.rounded_rectangle([4, 4, pw - 5, ph - 5], radius=max(6, int(18 * s)), fill=(15, 20, 30, 224), outline=(92, 106, 128, 195), width=max(1, int(2 * s)))

        bestStr = str(engineSnap.get("bestValidLapFormatted") or "--:--.---")
        recStr  = str(board[0].get("lapTimeFormatted") or "--:--.---") if board else "--:--.---"
        lblFont = loadOverlayFont(18 * s, "Regular")
        valFont = loadOverlayFont(22 * s, "Bold")

        d.text((20 * s, ph * 0.34), "BEST", font=lblFont, fill=(176, 188, 206, 235), anchor="lm")
        d.text((pw - 20 * s, ph * 0.34), bestStr, font=valFont, fill=(255, 255, 255, 255), anchor="rm")
        d.text((20 * s, ph * 0.69), "RECORD", font=lblFont, fill=(176, 188, 206, 235), anchor="lm")
        d.text((pw - 20 * s, ph * 0.69), recStr, font=valFont, fill=(255, 255, 255, 255), anchor="rm")
        return img

    def _renderPodTopCenterTiming(
        self,
        s: float,
        engineSnap: Dict[str, Any],
        tel: Dict[str, Any],
        driver: Optional[Dict[str, Any]],
        phase: str,
    ) -> Image.Image:
        pw, ph = max(320, int(1116 * s)), max(48, int(124 * s))
        pad = int(10 * s)
        box = (pad, pad, pw - pad, ph - pad)
        rad = max(8, int(18 * s))

        img = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        # Red top glow line matching Racing_Screen.jpg
        glow = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        ImageDraw.Draw(glow).line([(box[0] + rad, box[1]), (box[2] - rad, box[1])], fill=(239, 68, 68, 235), width=max(4, int(10 * s)))
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, int(7 * s))))
        img = Image.alpha_composite(img, glow)

        d = ImageDraw.Draw(img)
        d.rounded_rectangle(box, radius=rad, fill=(14, 19, 28, 228), outline=(100, 114, 136, 190), width=max(1, int(2 * s)))
        d.line([(box[0] + rad, box[1] + 1), (box[2] - rad, box[1] + 1)], fill=(248, 68, 68, 255), width=max(2, int(3 * s)))

        # Red-white-red Austrian/motorsport flag badge
        fx, fy = box[0] + 24 * s, ph * 0.5 - 12 * s
        fw, fh = 38 * s, 25 * s
        d.rounded_rectangle([fx, fy, fx + fw, fy + fh], radius=max(2, int(4 * s)), fill=(220, 38, 38, 255))
        d.rectangle([fx + 2, fy + fh * 0.33, fx + fw - 2, fy + fh * 0.67], fill=(248, 250, 252, 255))
        d.rectangle([fx + 2, fy + fh * 0.67, fx + fw - 2, fy + fh - 1], fill=(37, 99, 235, 255))

        nick = str(driver.get("nickname") or "STANDBY").upper()[:10] if driver else "STANDBY"
        presetKey = str(engineSnap.get("selectedPreset") or "Standard")
        hudTag    = _PRESET_LOOKUP.get(presetKey, {}).get("hudTag", "STD")
        d.text((fx + fw + 16 * s, ph * 0.5), f"{nick} | {hudTag}", font=loadOverlayFont(31 * s, "Bold"), fill=(255, 255, 255, 255), anchor="lm")

        # Vertical separators
        div1X = box[0] + 332 * s
        div2X = box[0] + 942 * s
        d.line([(div1X, box[1] + 14 * s), (div1X, box[3] - 14 * s)], fill=(92, 106, 128, 175), width=max(1, int(2 * s)))
        d.line([(div2X, box[1] + 14 * s), (div2X, box[3] - 14 * s)], fill=(92, 106, 128, 175), width=max(1, int(2 * s)))

        # Lap column
        isOutLap   = bool(engineSnap.get("isOutLap", False))
        doneLaps   = int(engineSnap.get("completedFlyingLaps", 0))
        targetLaps = int(engineSnap.get("targetLaps", 3))
        lapValTxt  = "OUT" if (phase == "RACING" and isOutLap) else f"{min(targetLaps, doneLaps + 1)}/{targetLaps}"
        d.text((div1X + 46 * s, box[1] + 30 * s), "LAP", font=loadOverlayFont(22 * s, "Regular"), fill=(203, 213, 225, 235), anchor="mm")
        d.text((div1X + 46 * s, box[1] + 68 * s), lapValTxt, font=loadOverlayFont(34 * s, "Bold"), fill=(251, 191, 36, 255) if lapValTxt == "OUT" else (255, 255, 255, 255), anchor="mm")

        # Delta value + horizontal bar
        deltaMs  = int(tel.get("deltaToBestMs") or 0)
        deltaStr = f"{'+' if deltaMs > 0 else ('-' if deltaMs < 0 else '')}{abs(deltaMs) / 1000.0:.3f}"
        deltaCol = (52, 240, 96) if deltaMs < 0 else ((248, 82, 82) if deltaMs > 0 else (180, 192, 210))
        deltaCx  = div1X + 242 * s
        img = self._drawTextGlow(img, (deltaCx, box[1] + 42 * s), deltaStr, loadOverlayFont(50 * s, "Bold"), deltaCol + (255,), deltaCol, anchor="mm", blurRadius=max(2, int(6 * s)), glowAlpha=95)
        d = ImageDraw.Draw(img)

        barW = 220 * s
        bx1  = deltaCx - barW * 0.5
        by1  = box[3] - 20 * s
        d.rounded_rectangle([bx1, by1, bx1 + barW, by1 + 7 * s], radius=3, fill=(32, 42, 56, 230))
        frac = min(1.0, max(0.32, abs(deltaMs) / 700.0)) if deltaMs != 0 else 0.16
        fillEnd = deltaCx + (frac * barW * 0.48 * (-1 if deltaMs < 0 else 1))
        d.rounded_rectangle([min(deltaCx, fillEnd), by1, max(deltaCx, fillEnd), by1 + 7 * s], radius=3, fill=deltaCol + (255,))

        # Live Lap Time
        invalid = bool(tel.get("currentLapInvalid", False))
        lapTxt  = str(tel.get("currentLapFormatted") or "0:00.000")
        lapCol  = (248, 82, 82, 255) if invalid else (255, 255, 255, 255)
        d.text((div2X - 118 * s, ph * 0.5), lapTxt, font=loadOverlayFont(40 * s, "Bold"), fill=lapCol, anchor="mm")
        if invalid:
            d.text((div2X - 118 * s, box[3] - 13 * s), "INVALID", font=loadOverlayFont(13 * s, "Bold"), fill=(248, 82, 82, 255), anchor="mm")

        # Remaining session countdown
        remSec = max(0, int(engineSnap.get("raceRemainingSec", 0)))
        remStr = f"{remSec // 60:02d}:{remSec % 60:02d}"
        remCol = (251, 191, 36, 255) if remSec <= 20 else (255, 255, 255, 255)
        d.text((div2X + 76 * s, ph * 0.5), remStr, font=loadOverlayFont(38 * s, "Bold"), fill=remCol, anchor="mm")
        return img

    def _renderPodTopRightHexa(
        self, s: float, engineSnap: Dict[str, Any], tel: Dict[str, Any], hw: Dict[str, Any]
    ) -> Image.Image:
        pw, ph = max(90, int(248 * s)), max(36, int(88 * s))
        img = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)
        d.rounded_rectangle([4, 4, pw - 5, ph - 5], radius=max(6, int(18 * s)), fill=(15, 20, 30, 224), outline=(92, 106, 128, 195), width=max(1, int(2 * s)))

        presetName = str(engineSnap.get("selectedPreset") or "Standard")
        gainPct = int(hw.get("motionGainPct") or _PRESET_LOOKUP.get(presetName, {}).get("gainPct", 70))

        d.text((22 * s, ph * 0.34), "HEXADRIVE", font=loadOverlayFont(20 * s, "SemiBold"), fill=(255, 255, 255, 255), anchor="lm")
        d.text((22 * s, ph * 0.69), f"6DoF | {gainPct}%", font=loadOverlayFont(21 * s, "SemiBold"), fill=(203, 213, 225, 240), anchor="lm")

        isLive = bool(hw.get("connected")) or int(tel.get("packetRateHz") or 0) > 0
        ledCol = (46, 235, 92) if isLive else (245, 158, 11)
        lcx, lcy, lr = pw - 34 * s, ph * 0.5, 10 * s
        glow = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        ImageDraw.Draw(glow).ellipse([lcx - lr * 1.6, lcy - lr * 1.6, lcx + lr * 1.6, lcy + lr * 1.6], fill=ledCol + (165,))
        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, int(6 * s))))
        img = Image.alpha_composite(img, glow)
        ImageDraw.Draw(img).ellipse([lcx - lr, lcy - lr, lcx + lr, lcy + lr], fill=ledCol + (255,), outline=(220, 255, 225, 210))
        return img

    def _renderPodLeftSectorsAndG(self, s: float, tel: Dict[str, Any]) -> Image.Image:
        pw, ph = max(140, int(330 * s)), max(180, int(414 * s))
        box = (4, 4, pw - 5, ph - 5)
        img = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)
        d.rounded_rectangle(box, radius=max(6, int(18 * s)), fill=(16, 22, 32, 224), outline=(108, 122, 146, 195), width=max(1, int(2 * s)))

        d.text((26 * s, 30 * s), "SECTOR SPLITS", font=loadOverlayFont(23 * s, "Regular"), fill=(226, 232, 240, 245), anchor="lm")
        sectors = [
            ("S1:", int(tel.get("sector1Ms") or 0), int(tel.get("bestSector1Ms") or 0)),
            ("S2:", int(tel.get("sector2Ms") or 0), int(tel.get("bestSector2Ms") or 0)),
            ("S3:", int(tel.get("sector3Ms") or 0), int(tel.get("bestSector3Ms") or 0)),
        ]
        for idx, (lbl, curMs, bestMs) in enumerate(sectors):
            ry = (76 + idx * 44) * s
            if curMs <= 0:
                valStr = "--.---"
                col = (148, 163, 184)
            else:
                valStr = f"{curMs / 1000.0:.3f}" if curMs < 60000 else formatMsToLapTime(curMs)
                col = (232, 121, 249) if (bestMs > 0 and curMs <= bestMs) else (74, 238, 108)
            d.text((28 * s, ry), lbl, font=loadOverlayFont(30 * s, "SemiBold"), fill=(226, 232, 240, 245), anchor="lm")
            d.text((92 * s, ry), valStr, font=loadOverlayFont(32 * s, "Bold"), fill=col + (255,), anchor="lm")
            dcx, dr = pw - 34 * s, 8 * s
            d.ellipse([dcx - dr, ry - dr, dcx + dr, ry + dr], fill=col + (255,))

        # Divider + G-FORCE header + lime DRS
        d.line([(20 * s, 204 * s), (pw - 20 * s, 204 * s)], fill=(92, 106, 128, 160), width=max(1, int(2 * s)))
        d.text((24 * s, 234 * s), "G-FORCE", font=loadOverlayFont(24 * s, "Regular"), fill=(226, 232, 240, 245), anchor="lm")

        drsActive  = bool(tel.get("drsActive", False))
        drsAllowed = bool(tel.get("drsAllowed", False))
        drsCol = (190, 242, 48) if drsActive else ((250, 204, 21) if drsAllowed else (71, 85, 105))
        img = self._drawTextGlow(img, (pw - 24 * s, 244 * s), "DRS", loadOverlayFont(42 * s, "Bold"), drsCol + (255,), drsCol, anchor="rm", blurRadius=max(2, int(6 * s)), glowAlpha=120 if drsActive else 25)
        d = ImageDraw.Draw(img)

        # 3 concentric G-force radar rings + crosshairs + red G-ball
        rcx, rcy, rad = 110 * s, 324 * s, 72 * s
        for frac in (1.0, 0.67, 0.34):
            rr = rad * frac
            d.ellipse([rcx - rr, rcy - rr, rcx + rr, rcy + rr], outline=(100, 114, 136, 185), width=max(1, int(1.5 * s)))
        d.line([(rcx - rad, rcy), (rcx + rad, rcy)], fill=(86, 100, 120, 165), width=1)
        d.line([(rcx, rcy - rad), (rcx, rcy + rad)], fill=(86, 100, 120, 165), width=1)
        diag = rad * 0.707
        d.line([(rcx - diag, rcy - diag), (rcx + diag, rcy + diag)], fill=(86, 100, 120, 130), width=1)
        d.line([(rcx - diag, rcy + diag), (rcx + diag, rcy - diag)], fill=(86, 100, 120, 130), width=1)

        gLat  = max(-3.0, min(3.0, float(tel.get("gLat") or 0.0)))
        gLong = max(-3.0, min(3.0, float(tel.get("gLong") or 0.0)))
        gx = rcx + (gLat / 3.0) * (rad - 10 * s)
        gy = rcy - (gLong / 3.0) * (rad - 10 * s)
        gr = 9 * s
        d.ellipse([gx - gr, gy - gr, gx + gr, gy + gr], fill=(248, 52, 52, 255), outline=(255, 220, 220, 220))
        return img

    def _renderPodRightTelemetryCluster(self, s: float, tel: Dict[str, Any]) -> Image.Image:
        """Draws the exact L-shaped shift-lights, gear/speed, THR/BRK, and ERS cluster."""
        pw, ph = max(160, int(336 * s)), max(200, int(452 * s))
        img = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        d = ImageDraw.Draw(img)

        notchX = int(112 * s)
        topH   = int(174 * s)
        rad    = max(6, int(16 * s))
        # Unified L-shaped container silhouette + clean perimeter border
        d.rounded_rectangle([4, 4, pw - 5, topH], radius=rad, fill=(16, 22, 32, 228))
        d.rounded_rectangle([notchX, topH - 22 * s, pw - 5, ph - 5], radius=rad, fill=(16, 22, 32, 228))
        borderPts = [
            (4 + rad, 4),
            (pw - 5 - rad, 4),
            (pw - 5, 4 + rad),
            (pw - 5, ph - 5 - rad),
            (pw - 5 - rad, ph - 5),
            (notchX + rad, ph - 5),
            (notchX, ph - 5 - rad),
            (notchX, topH),
            (4 + rad, topH),
            (4, topH - rad),
            (4, 4 + rad),
            (4 + rad, 4),
        ]
        d.line(borderPts, fill=(108, 122, 146, 200), width=max(1, int(2 * s)))

        # 15-LED Shift Light Bar + 0 2 4 12 legend
        revPct  = max(0, min(100, int(tel.get("revLightsPercent") or 0)))
        litLeds = int(round((revPct / 100.0) * 15))
        ledW, ledGap = 13 * s, 5.2 * s
        lxStart = 28 * s
        for i in range(15):
            lx = lxStart + i * (ledW + ledGap)
            if i < 4:
                onCol = (129, 92, 246) if i < 2 else (56, 189, 248)
            elif i < 9:
                onCol = (34, 211, 238) if i == 4 else (74, 222, 128)
            elif i < 12:
                onCol = (250, 204, 21)
            else:
                onCol = (239, 68, 68)
            fill = onCol + (255,) if i < litLeds else (42, 52, 68, 220)
            d.rounded_rectangle([lx, 18 * s, lx + ledW, 38 * s], radius=max(2, int(4 * s)), fill=fill)

        lblFont = loadOverlayFont(15 * s, "Regular")
        for idxPos, numTxt in ((0, "0"), (4, "2"), (9, "4"), (14, "12")):
            d.text((lxStart + idxPos * (ledW + ledGap) + ledW * 0.5, 49 * s), numTxt, font=lblFont, fill=(176, 188, 206, 230), anchor="mm")

        # Gear + Speed
        gear    = int(tel.get("gear") or 0)
        gearTxt = "R" if gear < 0 else ("N" if gear == 0 else str(gear))
        speed   = int(tel.get("speedKmh") or 0)
        d.text((68 * s, 114 * s), gearTxt, font=loadOverlayFont(92 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((224 * s, 96 * s), f"{speed}", font=loadOverlayFont(62 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((224 * s, 142 * s), "KM/H", font=loadOverlayFont(24 * s, "Regular"), fill=(203, 213, 225, 235), anchor="mm")

        # Vertical THR (green) + BRK (red) bars inside lower right wing
        thr = max(0.0, min(1.0, float(tel.get("throttle") or 0.0)))
        brk = max(0.0, min(1.0, float(tel.get("brake") or 0.0)))
        barW, barTop, barBot = 58 * s, 212 * s, 354 * s
        colsSpec = [
            ("THR", thr, notchX + 26 * s, (34, 211, 78), (74, 222, 128), (16, 48, 28, 220)),
            ("BRK", brk, notchX + 114 * s, (239, 58, 58), (248, 113, 113), (58, 20, 24, 220)),
        ]
        for lbl, val, bx, fillRgb, txtRgb, trackBg in colsSpec:
            d.text((bx + barW * 0.5, 194 * s), lbl, font=loadOverlayFont(19 * s, "Bold"), fill=txtRgb + (255,), anchor="mm")
            d.rounded_rectangle([bx, barTop, bx + barW, barBot], radius=max(3, int(6 * s)), fill=trackBg, outline=(92, 106, 128, 175), width=max(1, int(2 * s)))
            if val > 0.01:
                ft = barBot - (barBot - barTop - 4) * val
                d.rounded_rectangle([bx + 3, ft, bx + barW - 3, barBot - 2], radius=max(2, int(4 * s)), fill=fillRgb + (245,))
            d.text((bx + barW * 0.5, 372 * s), f"{int(round(val * 100))}%", font=loadOverlayFont(20 * s, "SemiBold"), fill=txtRgb + (255,), anchor="mm")

        # Bottom ERS Yellow/Lime Energy Bar
        ersPct = max(0, min(100, int(tel.get("ersPercent") or 92)))
        ex1, ey1, ex2, ey2 = notchX + 20 * s, ph - 48 * s, pw - 22 * s, ph - 16 * s
        d.rounded_rectangle([ex1, ey1, ex2, ey2], radius=max(3, int(6 * s)), fill=(32, 34, 18, 235), outline=(218, 195, 58, 235), width=max(1, int(2 * s)))
        fillW = max(8 * s, (ex2 - ex1 - 8) * (ersPct / 100.0))
        d.rounded_rectangle([ex1 + 4, ey1 + 4, ex1 + 4 + fillW, ey2 - 4], radius=max(2, int(4 * s)), fill=(224, 202, 48, 235))
        ersFont = loadOverlayFont(15 * s, "Bold")
        d.text((ex1 + 10 * s, (ey1 + ey2) * 0.5), "ERS", font=ersFont, fill=(20, 22, 14, 255), anchor="lm")
        d.text((ex2 - 10 * s, (ey1 + ey2) * 0.5), f"{ersPct}%", font=ersFont, fill=(248, 250, 252, 255) if ersPct < 75 else (20, 22, 14, 255), anchor="rm")
        return img

    # =========================================================================
    # SHARED TYPOGRAPHY HELPERS
    # =========================================================================

    @staticmethod
    def _drawSplitHeader(
        canvas: Image.Image,
        cx: float,
        cy: float,
        leftTxt: str,
        rightTxt: str,
        fontPx: float,
        rightColor: Tuple[int, int, int],
    ) -> None:
        fBold = loadOverlayFont(fontPx, "Bold")
        fReg  = loadOverlayFont(fontPx, "Regular")
        d = ImageDraw.Draw(canvas)
        w1 = d.textlength(leftTxt + " ", font=fBold)
        w2 = d.textlength(rightTxt, font=fReg)
        xStart = cx - (w1 + w2) * 0.5
        d.text((xStart, cy), leftTxt, font=fBold, fill=(255, 255, 255, 255), anchor="lm")
        d.text((xStart + w1, cy), rightTxt, font=fReg, fill=rightColor + (225,), anchor="lm")

    def _drawHeaderRedSlash(
        self,
        canvas: Image.Image,
        cx: float,
        cy: float,
        leftTxt: str,
        midTxt: str,
        rightTxt: str,
        fontPx: float,
    ) -> Image.Image:
        fBold = loadOverlayFont(fontPx, "Bold")
        fReg  = loadOverlayFont(fontPx, "Regular")
        d = ImageDraw.Draw(canvas)
        w1 = d.textlength(leftTxt, font=fBold)
        w2 = d.textlength(midTxt, font=fBold)
        w3 = d.textlength(rightTxt, font=fReg)
        x0 = cx - (w1 + w2 + w3) * 0.5
        d.text((x0, cy), leftTxt, font=fBold, fill=(255, 255, 255, 255), anchor="lm")
        canvas = self._drawTextGlow(canvas, (x0 + w1, cy), midTxt, fBold, (248, 72, 72, 255), (220, 38, 38), anchor="lm", blurRadius=4)
        ImageDraw.Draw(canvas).text((x0 + w1 + w2, cy), rightTxt, font=fReg, fill=(226, 232, 240, 235), anchor="lm")
        return canvas

    @staticmethod
    def _drawFooterSegments(
        canvas: Image.Image,
        cx: float,
        cy: float,
        segments: List[Tuple[str, Tuple[int, int, int]]],
        fontSize: float,
    ) -> Image.Image:
        d = ImageDraw.Draw(canvas)
        font = loadOverlayFont(fontSize, "SemiBold")
        dotRadius = max(2.0, fontSize * 0.14)
        totalW = sum(
            (fontSize * 0.9 if "•" in txt else d.textlength(txt, font=font))
            for txt, _ in segments
        )
        x = cx - totalW * 0.5
        for txt, rgb in segments:
            if "•" in txt:
                bx = x + fontSize * 0.45
                d.ellipse([bx - dotRadius, cy - dotRadius, bx + dotRadius, cy + dotRadius], fill=rgb + (235,))
                x += fontSize * 0.9
            else:
                d.text((x, cy), txt, font=font, fill=rgb + (245,), anchor="lm")
                x += d.textlength(txt, font=font)
        return canvas

    @staticmethod
    def _drawInlineSegments(
        canvas: Image.Image,
        xStart: float,
        cy: float,
        segments: List[Tuple[str, Tuple[int, int, int], str]],
        fontSize: float,
    ) -> Image.Image:
        d = ImageDraw.Draw(canvas)
        x = xStart
        for txt, rgb, weight in segments:
            f = loadOverlayFont(fontSize, weight)
            d.text((x, cy), txt, font=f, fill=rgb + (248,), anchor="lm")
            x += d.textlength(txt, font=f)
        return canvas


class InGameMiniOverlay:
    """Fullscreen Swiss-Motorsport phase overlay and transparent click-through F1 24 HUD."""

    def __init__(self, parentRoot: tk.Tk, webServer: Any, sessionEngine: Optional[AutomatedSessionEngine] = None):
        self._parentRoot    = parentRoot
        self._webServer     = webServer
        self._sessionEngine = sessionEngine or getattr(webServer, "sessionEngine", None)

        self._window: Optional[tk.Toplevel] = None
        self._canvas: Optional[tk.Canvas] = None
        self._latestState: Dict[str, Any] = {}
        self._currentModeKey: str = ""
        self._clickThroughActive: Optional[bool] = None
        self._pollJobId: Optional[str] = None
        self._joystickReader = WindowsJoystickReader()
        self._renderer       = OverlayArtworkRenderer()
        self._photoRefs: List[ImageTk.PhotoImage] = []
        self._modalRenderKey: Optional[tuple] = None
        self._lastSize: Tuple[int, int] = (REF_WIDTH, REF_HEIGHT)

    @property
    def isVisible(self) -> bool:
        return self._window is not None and self._window.winfo_exists()

    def toggle(self) -> bool:
        """Toggles fullscreen overlay visibility and returns True if now visible."""
        if self.isVisible:
            self.hide()
            return False
        self.show()
        return True

    def show(self) -> None:
        """Creates the fullscreen Always-on-Top canvas window matching the primary monitor."""
        if self.isVisible:
            self._window.lift()
            return

        enablePerMonitorDpiAwareness()
        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        self._lastSize = (w, h)

        win = tk.Toplevel(self._parentRoot)
        win.title("HEXADRIVE Cockpit Overlay")
        win.overrideredirect(True)
        win.attributes("-topmost", True)
        win.configure(bg=MODAL_BG)
        win.geometry(f"{w}x{h}+{x}+{y}")

        canvas = tk.Canvas(win, width=w, height=h, bg=MODAL_BG, highlightthickness=0, bd=0)
        canvas.pack(fill="both", expand=True)

        self._window             = win
        self._canvas             = canvas
        self._currentModeKey     = ""
        self._clickThroughActive = None
        self._modalRenderKey     = None

        self._bindEvents(win)
        self.refreshFromState(self._fetchPublicState())
        self._schedulePoll()

    def hide(self) -> None:
        """Closes the overlay and cancels background timers cleanly."""
        if self._pollJobId is not None and self._parentRoot is not None:
            try:
                self._parentRoot.after_cancel(self._pollJobId)
            except tk.TclError:
                pass
            self._pollJobId = None

        if self._window is not None:
            try:
                self._window.destroy()
            except tk.TclError:
                pass
            self._window = None
            self._canvas = None
            self._photoRefs.clear()
            self._clickThroughActive = None
            self._modalRenderKey = None

    def destroy(self) -> None:
        self.hide()

    def _bindEvents(self, win: tk.Toplevel) -> None:
        """Binds keyboard and mouse interactions used during interactive modal screens."""
        win.bind("<Left>", lambda _e: self._handlePresetNav("prev"))
        win.bind("<Right>", lambda _e: self._handlePresetNav("next"))
        win.bind("<a>", lambda _e: self._handlePresetNav("prev"))
        win.bind("<d>", lambda _e: self._handlePresetNav("next"))
        win.bind("<Return>", lambda _e: self._handleConfirmOrStart())
        win.bind("<space>", lambda _e: self._handleConfirmOrStart())
        win.bind("1", lambda _e: self._handleSelectByIndex(0))
        win.bind("2", lambda _e: self._handleSelectByIndex(1))
        win.bind("3", lambda _e: self._handleSelectByIndex(2))
        win.bind("4", lambda _e: self._handleSelectByIndex(3))
        win.bind("<F12>", lambda _e: self.hide())

    def _resolveEngine(self) -> Optional[AutomatedSessionEngine]:
        if self._sessionEngine is None:
            self._sessionEngine = getattr(self._webServer, "sessionEngine", None)
        return self._sessionEngine

    def _fetchPublicState(self) -> Dict[str, Any]:
        """Retrieves latest public state safely across live web server or mock objects."""
        if self._webServer is None:
            return {}
        if hasattr(self._webServer, "getPublicStateSnapshot"):
            return self._webServer.getPublicStateSnapshot()
        if hasattr(self._webServer, "db") and hasattr(self._webServer, "getHardwareSnapshot"):
            return self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
        return self._latestState

    def _schedulePoll(self) -> None:
        if self.isVisible:
            self._pollJobId = self._parentRoot.after(25, self._pollLoop)

    def _pollLoop(self) -> None:
        """Reads wheel buttons and refreshes live HUD telemetry at 40 Hz."""
        if not self.isVisible:
            return

        engine = self._resolveEngine()
        if engine is not None and engine.phase.value in ("WELCOME_PREP", "HOMING_WAIT"):
            for evt in self._joystickReader.readEvents():
                if evt == "left":
                    self._handlePresetNav("prev")
                elif evt == "right":
                    self._handlePresetNav("next")
                elif evt == "confirm":
                    self._handleConfirmOrStart()

        try:
            self.refreshFromState(self._fetchPublicState())
        except Exception:
            pass
        self._schedulePoll()

    def _setClickThroughMode(self, clickThrough: bool) -> None:
        """Switches between interactive solid-screen mode and transparent click-through HUD mode."""
        if self._window is None or self._canvas is None:
            return
        if self._clickThroughActive == clickThrough:
            return

        self._clickThroughActive = clickThrough
        bgCol = CHROMA_BG if clickThrough else MODAL_BG
        self._window.configure(bg=bgCol)
        self._canvas.configure(bg=bgCol)
        self._modalRenderKey = None

        if not sys.platform.startswith("win"):
            return

        try:
            self._window.attributes("-transparentcolor", CHROMA_BG if clickThrough else "")
            self._window.update_idletasks()
            hwnd = ctypes.windll.user32.GetParent(self._window.winfo_id())
            if not hwnd:
                hwnd = self._window.winfo_id()
            style = ctypes.windll.user32.GetWindowLongW(hwnd, GWL_EXSTYLE)
            newStyle = (
                (style | WS_EX_LAYERED | WS_EX_TRANSPARENT)
                if clickThrough
                else ((style | WS_EX_LAYERED) & ~WS_EX_TRANSPARENT)
            )
            ctypes.windll.user32.SetWindowLongW(hwnd, GWL_EXSTYLE, newStyle)
            self._window.update_idletasks()
        except Exception:
            pass

    def _syncWindowMode(self, modeKey: str, clickThrough: bool) -> None:
        """Ensures monitor bounds, transparency, and focus match the active session phase."""
        if self._window is None:
            return

        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        if (w, h) != self._lastSize or self._currentModeKey != modeKey:
            self._lastSize = (w, h)
            self._window.geometry(f"{w}x{h}+{x}+{y}")
            if self._canvas is not None:
                self._canvas.configure(width=w, height=h)
            self._modalRenderKey = None

        self._setClickThroughMode(clickThrough)
        if not clickThrough and self._currentModeKey != modeKey:
            try:
                self._window.lift()
                self._window.focus_force()
            except tk.TclError:
                pass
        self._currentModeKey = modeKey

    def refreshFromState(self, publicState: Dict[str, Any]) -> None:
        """Re-renders the fullscreen overlay for the current AutomatedSessionEngine phase."""
        self._latestState = publicState
        if not self.isVisible or self._canvas is None:
            return

        engine = self._resolveEngine()
        engineSnap = (
            engine.getEngineSnapshot()
            if engine is not None
            else (publicState.get("session") or {})
        )
        phase = str(engineSnap.get("phase") or "IDLE")

        if phase in ("WELCOME_PREP", "HOMING_WAIT", "SESSION_END", "EMERGENCY_STOP"):
            self._syncWindowMode(phase, clickThrough=False)
            self._drawModalPhase(phase, publicState, engineSnap)
        else:
            self._syncWindowMode("HUD", clickThrough=True)
            self._drawDrivingHud(publicState, engineSnap)

    def _drawModalPhase(self, phase: str, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Composites & caches modal screens, then attaches clickable Tkinter canvas hotspots."""
        c = self._canvas
        if c is None:
            return
        w, h = self._lastSize
        hw = publicState.get("hardware", {})
        driver = engineSnap.get("driver") or {}
        summary = engineSnap.get("lastSummary") or {}

        renderKey = (
            phase,
            w,
            h,
            driver.get("nickname"),
            engineSnap.get("selectedPreset"),
            int(math.ceil(float(engineSnap.get("briefingRemainingSec", 0.0)))),
            int(math.ceil(float(engineSnap.get("endScreenRemainingSec", 0.0)))),
            bool(engineSnap.get("autoCycleEnabled", True)),
            hw.get("connected"),
            hw.get("stateId"),
            summary.get("bestLapFormatted"),
            summary.get("dailyRank"),
            engineSnap.get("emergencyReason"),
        )
        if renderKey == self._modalRenderKey:
            return
        self._modalRenderKey = renderKey

        btnResetRect: Optional[Tuple[int, int, int, int]] = None
        if phase == "EMERGENCY_STOP":
            frame, btnResetRect = self._renderer.renderEmergencyScreen(w, h, engineSnap)
        elif phase == "WELCOME_PREP":
            frame = self._renderer.renderWelcomeScreen(w, h, publicState, engineSnap)
        elif phase == "HOMING_WAIT":
            frame = self._renderer.renderBriefingScreen(w, h, publicState, engineSnap)
        else:
            frame = self._renderer.renderEndScreen(w, h, engineSnap)

        c.delete("all")
        self._photoRefs.clear()
        photo = ImageTk.PhotoImage(frame.convert("RGB"))
        self._photoRefs.append(photo)
        c.create_image(0, 0, anchor="nw", image=photo)

        if phase == "WELCOME_PREP":
            showFerner = (str(engineSnap.get("selectedPreset")) == "Ferner Modus")
            cards, fernerRect, confirmRect = self._renderer.computeWelcomeCardRects(w, h, showFerner)
            for idx, (spec, rect) in enumerate(cards):
                self._bindHotspot(c, rect, f"card_{idx}", lambda _e, name=spec["name"]: self._handleSelectPreset(name))
            if fernerRect is not None:
                self._bindHotspot(c, fernerRect, "card_ferner", lambda _e: self._handleSelectPreset("Ferner Modus"))
            self._bindHotspot(c, confirmRect, "btn_confirm_welcome", lambda _e: self._handleConfirmOrStart())
        elif phase == "HOMING_WAIT":
            self._bindHotspot(c, (0, int(h * 0.85), w, h), "btn_confirm_briefing", lambda _e: self._handleConfirmOrStart())
        elif phase == "EMERGENCY_STOP" and btnResetRect is not None:
            self._bindHotspot(c, btnResetRect, "btn_estop_clear", lambda _e: self._onClearEmergency())

    @staticmethod
    def _bindHotspot(
        c: tk.Canvas,
        rect: Tuple[int, int, int, int],
        tag: str,
        callback: Any,
    ) -> None:
        c.create_rectangle(rect[0], rect[1], rect[2], rect[3], fill="", outline="", tags=(tag,))
        c.tag_bind(tag, "<Button-1>", callback)

    def _drawDrivingHud(self, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Draws the 5 chroma-keyed Pillow HUD pods onto the click-through canvas."""
        c = self._canvas
        if c is None:
            return
        w, h = self._lastSize
        c.delete("all")
        self._photoRefs.clear()
        c.create_rectangle(0, 0, w, h, fill=CHROMA_BG, outline="")

        for px, py, podRgba in self._renderer.renderHudPods(w, h, publicState, engineSnap):
            photo = ImageTk.PhotoImage(rgbaToChromaRgb(podRgba))
            self._photoRefs.append(photo)
            c.create_image(px, py, anchor="nw", image=photo)

    def _handlePresetNav(self, direction: str) -> None:
        engine = self._resolveEngine()
        if engine is not None and engine.phase.value == "WELCOME_PREP":
            engine.navigateOverlayPreset(direction)
            self.refreshFromState(self._fetchPublicState())

    def _handleSelectPreset(self, presetName: str) -> None:
        engine = self._resolveEngine()
        if engine is not None and engine.phase.value == "WELCOME_PREP":
            engine.selectOverlayPresetByName(presetName)
            self.refreshFromState(self._fetchPublicState())

    def _handleSelectByIndex(self, idx: int) -> None:
        if 0 <= idx < len(OVERLAY_PRESET_ORDER):
            self._handleSelectPreset(OVERLAY_PRESET_ORDER[idx])

    def _handleConfirmOrStart(self) -> None:
        engine = self._resolveEngine()
        if engine is None:
            return
        try:
            if engine.phase.value == "WELCOME_PREP":
                engine.confirmDriverReady(fromFallback=False)
            elif engine.phase.value == "HOMING_WAIT":
                engine.confirmBriefingReady()
            self.refreshFromState(self._fetchPublicState())
        except QueueError:
            pass

    def _onClearEmergency(self) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            engine.clearEmergencyStop()
            self.refreshFromState(self._fetchPublicState())


SimExperienceOverlay = InGameMiniOverlay
