"""Fullscreen Pillow-composited Swiss-Motorsport cockpit overlay and 5-zone F1 24 HUD."""

from __future__ import annotations

import ctypes
import math
import os
import sys
import time
import tkinter as tk
from typing import Any, Dict, List, Optional, Tuple

from ctypes import wintypes as wt

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:  # pragma: no cover - optional fast-path acceleration
    np = None  # type: ignore[assignment]
    HAS_NUMPY = False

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

GWL_EXSTYLE              = -20
WS_EX_TOPMOST            = 0x00000008
WS_EX_TRANSPARENT        = 0x00000020
WS_EX_LAYERED            = 0x00080000
WS_EX_NOACTIVATE         = 0x08000000
SWP_NOSIZE               = 0x0001
SWP_NOMOVE               = 0x0002
SWP_NOACTIVATE           = 0x0010
SWP_FRAMECHANGED         = 0x0020
SWP_SHOWWINDOW           = 0x0040
ULW_ALPHA                = 0x00000002
AC_SRC_OVER              = 0x00
AC_SRC_ALPHA             = 0x01
DIB_RGB_COLORS           = 0
BI_RGB                   = 0
VK_LBUTTON               = 0x01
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


class _Size(ctypes.Structure):
    _fields_ = [("cx", ctypes.c_long), ("cy", ctypes.c_long)]


class _BlendFunction(ctypes.Structure):
    _fields_ = [
        ("BlendOp", ctypes.c_ubyte),
        ("BlendFlags", ctypes.c_ubyte),
        ("SourceConstantAlpha", ctypes.c_ubyte),
        ("AlphaFormat", ctypes.c_ubyte),
    ]


class _BitmapInfoHeader(ctypes.Structure):
    _fields_ = [
        ("biSize", ctypes.c_uint32),
        ("biWidth", ctypes.c_int32),
        ("biHeight", ctypes.c_int32),
        ("biPlanes", ctypes.c_uint16),
        ("biBitCount", ctypes.c_uint16),
        ("biCompression", ctypes.c_uint32),
        ("biSizeImage", ctypes.c_uint32),
        ("biXPelsPerMeter", ctypes.c_int32),
        ("biYPelsPerMeter", ctypes.c_int32),
        ("biClrUsed", ctypes.c_uint32),
        ("biClrImportant", ctypes.c_uint32),
    ]


def _configureWin32GdiPrototypes() -> Tuple[Any, Any]:
    """Configures 64-bit safe ctypes signatures for Win32 layered-window GDI calls."""
    user32 = ctypes.windll.user32
    gdi32 = ctypes.windll.gdi32

    user32.GetParent.argtypes = [wt.HWND]
    user32.GetParent.restype = wt.HWND
    user32.GetDC.argtypes = [wt.HWND]
    user32.GetDC.restype = wt.HDC
    user32.ReleaseDC.argtypes = [wt.HWND, wt.HDC]
    user32.ReleaseDC.restype = ctypes.c_int
    user32.GetWindowLongW.argtypes = [wt.HWND, ctypes.c_int]
    user32.GetWindowLongW.restype = ctypes.c_long
    user32.SetWindowLongW.argtypes = [wt.HWND, ctypes.c_int, ctypes.c_long]
    user32.SetWindowLongW.restype = ctypes.c_long
    user32.SetWindowPos.argtypes = [wt.HWND, wt.HWND, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_uint]
    user32.SetWindowPos.restype = wt.BOOL
    user32.GetForegroundWindow.argtypes = []
    user32.GetForegroundWindow.restype = wt.HWND
    user32.GetCursorPos.argtypes = [ctypes.POINTER(_Point)]
    user32.GetCursorPos.restype = wt.BOOL
    user32.GetAsyncKeyState.argtypes = [ctypes.c_int]
    user32.GetAsyncKeyState.restype = ctypes.c_short
    user32.UpdateLayeredWindow.argtypes = [
        wt.HWND,
        wt.HDC,
        ctypes.POINTER(_Point),
        ctypes.POINTER(_Size),
        wt.HDC,
        ctypes.POINTER(_Point),
        wt.COLORREF,
        ctypes.POINTER(_BlendFunction),
        wt.DWORD,
    ]
    user32.UpdateLayeredWindow.restype = wt.BOOL

    gdi32.CreateCompatibleDC.argtypes = [wt.HDC]
    gdi32.CreateCompatibleDC.restype = wt.HDC
    gdi32.DeleteDC.argtypes = [wt.HDC]
    gdi32.DeleteDC.restype = wt.BOOL
    gdi32.SelectObject.argtypes = [wt.HDC, wt.HGDIOBJ]
    gdi32.SelectObject.restype = wt.HGDIOBJ
    gdi32.DeleteObject.argtypes = [wt.HGDIOBJ]
    gdi32.DeleteObject.restype = wt.BOOL
    gdi32.CreateDIBSection.argtypes = [
        wt.HDC,
        ctypes.c_void_p,
        ctypes.c_uint,
        ctypes.POINTER(ctypes.c_void_p),
        wt.HANDLE,
        wt.DWORD,
    ]
    gdi32.CreateDIBSection.restype = wt.HBITMAP
    return user32, gdi32


class _Win32LayeredSurface:
    """Persistent 32-bit top-down premultiplied BGRa DIB surface for UpdateLayeredWindow."""

    def __init__(self, hwnd: int):
        self._hwnd = int(hwnd)
        self._user32, self._gdi32 = _configureWin32GdiPrototypes()
        self._memDc: Optional[int] = None
        self._hBitmap: Optional[int] = None
        self._oldObj: Optional[int] = None
        self._bitsPtr = ctypes.c_void_p()
        self._npView: Any = None
        self._size: Tuple[int, int] = (0, 0)

    def _ensureSurface(self, w: int, h: int) -> bool:
        if w <= 0 or h <= 0:
            return False
        if self._size == (w, h) and self._memDc and self._hBitmap and self._bitsPtr.value:
            return True

        self._releaseBitmap()
        if not self._memDc:
            screenDc = self._user32.GetDC(None)
            try:
                self._memDc = self._gdi32.CreateCompatibleDC(screenDc)
            finally:
                self._user32.ReleaseDC(None, screenDc)
        if not self._memDc:
            return False

        bmi = _BitmapInfoHeader()
        bmi.biSize = ctypes.sizeof(_BitmapInfoHeader)
        bmi.biWidth = w
        bmi.biHeight = -h  # Negative height creates a top-down DIB matching Pillow row order.
        bmi.biPlanes = 1
        bmi.biBitCount = 32
        bmi.biCompression = BI_RGB

        bits = ctypes.c_void_p()
        hBmp = self._gdi32.CreateDIBSection(
            self._memDc,
            ctypes.byref(bmi),
            DIB_RGB_COLORS,
            ctypes.byref(bits),
            None,
            0,
        )
        if not hBmp or not bits.value:
            return False

        self._hBitmap = hBmp
        self._bitsPtr = bits
        self._oldObj = self._gdi32.SelectObject(self._memDc, hBmp)
        self._size = (w, h)

        if HAS_NUMPY:
            rawBuf = (ctypes.c_ubyte * (w * h * 4)).from_address(int(bits.value))
            self._npView = np.frombuffer(rawBuf, dtype=np.uint8).reshape((h, w, 4))
        else:
            self._npView = None
        return True

    def presentFullFrame(self, x: int, y: int, w: int, h: int, rgbaImg: Image.Image) -> bool:
        """Uploads a full-screen Pillow RGBA frame via true per-pixel alpha ULW_ALPHA."""
        if not self._ensureSurface(w, h):
            return False

        frame = rgbaImg if rgbaImg.size == (w, h) else rgbaImg.resize((w, h), Image.Resampling.BILINEAR)
        premul = frame.convert("RGBa").tobytes("raw", "BGRa")
        ctypes.memmove(self._bitsPtr, premul, len(premul))
        return self._commitLayeredWindow(x, y, w, h)

    def presentHudPods(
        self, x: int, y: int, w: int, h: int, pods: List[Tuple[int, int, Image.Image]]
    ) -> bool:
        """Blits floating RGBA pods into a zeroed premultiplied surface over transparent background."""
        if not self._ensureSurface(w, h):
            return False

        if self._npView is not None:
            ctypes.memset(self._bitsPtr, 0, w * h * 4)
            for px, py, podRgba in pods:
                pw, ph = podRgba.size
                dx1 = max(0, int(px))
                dy1 = max(0, int(py))
                dx2 = min(w, int(px) + pw)
                dy2 = min(h, int(py) + ph)
                if dx1 >= dx2 or dy1 >= dy2:
                    continue
                podArr = np.frombuffer(
                    podRgba.convert("RGBa").tobytes("raw", "BGRa"), dtype=np.uint8
                ).reshape((ph, pw, 4))
                self._npView[dy1:dy2, dx1:dx2] = podArr[dy1 - int(py) : dy2 - int(py), dx1 - int(px) : dx2 - int(px)]
        else:
            canvas = Image.new("RGBa", (w, h), (0, 0, 0, 0))
            for px, py, podRgba in pods:
                canvas.paste(podRgba.convert("RGBa"), (int(px), int(py)))
            raw = canvas.tobytes("raw", "BGRa")
            ctypes.memmove(self._bitsPtr, raw, len(raw))

        return self._commitLayeredWindow(x, y, w, h)

    def _commitLayeredWindow(self, x: int, y: int, w: int, h: int) -> bool:
        blend = _BlendFunction(AC_SRC_OVER, 0, 255, AC_SRC_ALPHA)
        dstPt = _Point(int(x), int(y))
        srcPt = _Point(0, 0)
        sz = _Size(int(w), int(h))

        screenDc = self._user32.GetDC(None)
        try:
            ok = bool(
                self._user32.UpdateLayeredWindow(
                    wt.HWND(self._hwnd),
                    screenDc,
                    ctypes.byref(dstPt),
                    ctypes.byref(sz),
                    self._memDc,
                    ctypes.byref(srcPt),
                    0,
                    ctypes.byref(blend),
                    ULW_ALPHA,
                )
            )
            return ok
        finally:
            self._user32.ReleaseDC(None, screenDc)

    def _releaseBitmap(self) -> None:
        self._npView = None
        if self._memDc and self._oldObj:
            try:
                self._gdi32.SelectObject(self._memDc, self._oldObj)
            except Exception:
                pass
            self._oldObj = None
        if self._hBitmap:
            try:
                self._gdi32.DeleteObject(self._hBitmap)
            except Exception:
                pass
            self._hBitmap = None
        self._bitsPtr = ctypes.c_void_p()
        self._size = (0, 0)

    def destroy(self) -> None:
        self._releaseBitmap()
        if self._memDc:
            try:
                self._gdi32.DeleteDC(self._memDc)
            except Exception:
                pass
            self._memDc = None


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
        self._baseImagePath = baseImagePath
        self._backdropCache: Dict[Tuple[int, int, int], Image.Image] = {}
        self._welcomeBaseCache: Dict[Tuple[Any, ...], Image.Image] = {}
        self._welcomeCardCache: Dict[Tuple[Any, ...], Tuple[Image.Image, int]] = {}
        self._briefingStaticCache: Dict[Tuple[int, int], Image.Image] = {}
        self._endStaticCache: Dict[Tuple[Any, ...], Image.Image] = {}
        self._hudTemplateCache: Dict[Tuple[Any, ...], Image.Image] = {}

    @staticmethod
    def _cacheSet(cache: Dict[Any, Any], key: Any, value: Any, maxEntries: int = 16) -> None:
        """Inserts a bounded cache entry to keep Pillow surface memory stable across drivers."""
        if len(cache) >= maxEntries:
            cache.pop(next(iter(cache)), None)
        cache[key] = value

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
        """Composites a local Gaussian-blurred neon border glow around a rounded rectangle."""
        radBlur = max(1, int(blurRadius))
        strokeW = max(2, int(strokeWidth))
        pad = radBlur * 3 + strokeW
        px1 = max(0, int(math.floor(box[0])) - pad)
        py1 = max(0, int(math.floor(box[1])) - pad)
        px2 = min(base.width, int(math.ceil(box[2])) + pad)
        py2 = min(base.height, int(math.ceil(box[3])) + pad)
        if px2 <= px1 or py2 <= py1:
            return base

        # Blur only the tight local bounding box so 1920x1080 frames avoid full-screen Gaussian passes.
        glow = Image.new("RGBA", (px2 - px1, py2 - py1), (0, 0, 0, 0))
        localBox = (box[0] - px1, box[1] - py1, box[2] - px1, box[3] - py1)
        ImageDraw.Draw(glow).rounded_rectangle(
            localBox,
            radius=max(2, int(radius)),
            outline=colorRgb + (alpha,),
            width=strokeW,
        )
        glow = glow.filter(ImageFilter.GaussianBlur(radius=radBlur))
        base.alpha_composite(glow, (px1, py1))
        return base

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
        """Draws sharp text accompanied by a local-patch neon glow halo."""
        if not text:
            return base

        radBlur = max(1, int(blurRadius))
        pad = radBlur * 3 + 6
        probe = ImageDraw.Draw(base)
        try:
            tb = probe.textbbox(pos, text, font=font, anchor=anchor)
        except Exception:
            tb = (0, 0, base.width, base.height)

        px1 = max(0, int(math.floor(tb[0])) - pad)
        py1 = max(0, int(math.floor(tb[1])) - pad)
        px2 = min(base.width, int(math.ceil(tb[2])) + pad)
        py2 = min(base.height, int(math.ceil(tb[3])) + pad)

        if px2 > px1 and py2 > py1:
            glow = Image.new("RGBA", (px2 - px1, py2 - py1), (0, 0, 0, 0))
            localPos = (pos[0] - px1, pos[1] - py1)
            ImageDraw.Draw(glow).text(localPos, text, font=font, fill=glowRgb + (glowAlpha,), anchor=anchor)
            glow = glow.filter(ImageFilter.GaussianBlur(radius=radBlur))
            base.alpha_composite(glow, (px1, py1))

        ImageDraw.Draw(base).text(pos, text, font=font, fill=fillRgba, anchor=anchor)
        return base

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

    @staticmethod
    def _alphaCompositeClipped(canvas: Image.Image, sprite: Image.Image, px: int, py: int) -> None:
        """Composites a sprite onto canvas while clamping negative or overflowing coordinates safely."""
        sw, sh = sprite.size
        cw, ch = canvas.size
        if px >= cw or py >= ch or px + sw <= 0 or py + sh <= 0:
            return
        sx = max(0, -px)
        sy = max(0, -py)
        dx = max(0, px)
        dy = max(0, py)
        wClip = min(sw - sx, cw - dx)
        hClip = min(sh - sy, ch - dy)
        if wClip <= 0 or hClip <= 0:
            return
        if sx == 0 and sy == 0 and wClip == sw and hClip == sh:
            canvas.alpha_composite(sprite, (dx, dy))
        else:
            canvas.alpha_composite(sprite, (dx, dy), (sx, sy, sx + wClip, sy + hClip))

    def _getWelcomeBasePlate(self, w: int, h: int, nick: str, showFerner: bool) -> Image.Image:
        """Builds and caches the static Welcome screen frame independent of highlighted card."""
        key = (w, h, nick, showFerner)
        if key in self._welcomeBaseCache:
            return self._welcomeBaseCache[key].copy()

        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=168)

        # 1. Top header: HEXADRIVE // 6DoF SIMULATOR
        self._drawSplitHeader(canvas, w * 0.5, oy + 52 * s, "HEXADRIVE", "// 6DoF SIMULATOR", 24 * s, (203, 213, 225))

        # 2. Hero greeting + subtitle
        titleFont = loadOverlayFont(84 * s, "Bold")
        subFont   = loadOverlayFont(36 * s, "Regular")
        d = ImageDraw.Draw(canvas)
        d.text((w * 0.5, oy + 206 * s), f"WILLKOMMEN, {nick}", font=titleFont, fill=(255, 255, 255, 255), anchor="mm")
        d.text((w * 0.5, oy + 280 * s), "WÄHLE DEIN FAHRERLEBNIS", font=subFont, fill=(168, 178, 194, 245), anchor="mm")

        # 3. Subtle hidden corner trigger for Ferner Modus
        _, fernerRect, _ = self.computeWelcomeCardRects(w, h, showFerner)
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

        # 4. Bottom hairline divider & control hint bar
        divY = int(oy + 994 * s)
        footerLayer = Image.new("RGBA", (w, max(1, h - divY)), (7, 11, 18, 188))
        ImageDraw.Draw(footerLayer).line([(0, 0), (w, 0)], fill=(255, 255, 255, 42), width=max(1, int(s)))
        canvas.alpha_composite(footerLayer, (0, divY))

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
        self._cacheSet(self._welcomeBaseCache, key, canvas, maxEntries=12)
        return canvas.copy()

    def _getWelcomeCardSprite(
        self, spec: Dict[str, Any], cardW: int, cardH: int, isSelected: bool, s: float
    ) -> Tuple[Image.Image, int]:
        """Pre-renders and caches a single frosted preset card sprite with glow & AKTIV pill."""
        key = (spec["name"], cardW, cardH, isSelected, round(s, 4))
        if key in self._welcomeCardCache:
            return self._welcomeCardCache[key]

        margin = max(24, int(round(56 * s)))
        sw = cardW + 2 * margin
        sh = cardH + 2 * margin
        rad = max(6, int(14 * s))
        accent = spec["accent"]
        rect = (margin, margin, margin + cardW, margin + cardH)
        x1, y1, x2, y2 = rect
        cx = (x1 + x2) * 0.5

        sprite = Image.new("RGBA", (sw, sh), (0, 0, 0, 0))
        if isSelected:
            sprite = self._addGlowRect(
                sprite, rect, rad, accent, alpha=165, strokeWidth=max(4, int(10 * s)), blurRadius=max(4, int(16 * s))
            )

        # Render frosted glass fill + top radial aura inside local card sprite bounds.
        cardLayer = Image.new("RGBA", (sw, sh), (0, 0, 0, 0))
        fillCol = (10, 32, 46, 168) if isSelected else (14, 21, 32, 138)
        ImageDraw.Draw(cardLayer).rounded_rectangle(rect, radius=rad, fill=fillCol)

        aura = Image.new("RGBA", (sw, sh), (0, 0, 0, 0))
        ImageDraw.Draw(aura).ellipse(
            [x1 + 30 * s, y1 - 36 * s, x2 - 30 * s, y1 + 88 * s],
            fill=accent + (72 if isSelected else 42,),
        )
        aura = aura.filter(ImageFilter.GaussianBlur(radius=max(3, int(22 * s))))
        cardLayer.alpha_composite(aura)

        mask = Image.new("L", (sw, sh), 0)
        ImageDraw.Draw(mask).rounded_rectangle(rect, radius=rad, fill=255)
        sprite.paste(cardLayer, (0, 0), mask)

        d = ImageDraw.Draw(sprite)
        if isSelected:
            d.rounded_rectangle(rect, radius=rad, outline=accent + (255,), width=max(2, int(4 * s)))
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

        cy = (y1 + y2) * 0.5
        d.text((cx, cy - 16 * s), spec["short"], font=loadOverlayFont(44 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((cx, cy + 36 * s), spec["subtitle"], font=loadOverlayFont(23 * s, "SemiBold"), fill=spec["subColor"] + (245,), anchor="mm")

        res = (sprite, margin)
        self._cacheSet(self._welcomeCardCache, key, res, maxEntries=24)
        return res

    def renderWelcomeScreen(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> Image.Image:
        """Renders Screen 1 (Welcome + Sanft/Standard/Racer cards) via cached card sprites."""
        s, _, _ = self._getScaleAndOrigin(w, h)
        driver = engineSnap.get("driver") or {}
        nick = str(driver.get("nickname") or "MAX M.").upper()
        activeName = str(engineSnap.get("selectedPreset") or "Standard")
        showFerner = (activeName == "Ferner Modus")

        canvas = self._getWelcomeBasePlate(w, h, nick, showFerner)
        cards, _, _ = self.computeWelcomeCardRects(w, h, showFerner)
        for spec, rect in cards:
            sprite, margin = self._getWelcomeCardSprite(
                spec, rect[2] - rect[0], rect[3] - rect[1], spec["name"] == activeName, s
            )
            self._alphaCompositeClipped(canvas, sprite, rect[0] - margin, rect[1] - margin)
        return canvas

    def _drawWelcomeCard(
        self,
        canvas: Image.Image,
        rect: Tuple[int, int, int, int],
        spec: Dict[str, Any],
        isSelected: bool,
        s: float,
    ) -> Image.Image:
        """Draws a single frosted-glass preset card using the cached card sprite."""
        sprite, margin = self._getWelcomeCardSprite(
            spec, max(10, rect[2] - rect[0]), max(10, rect[3] - rect[1]), isSelected, s
        )
        self._alphaCompositeClipped(canvas, sprite, rect[0] - margin, rect[1] - margin)
        return canvas

    # =========================================================================
    # BRIEFING SCREEN (Anweisungen_Screen.jpg)
    # =========================================================================

    def _getBriefingStaticPlate(self, w: int, h: int) -> Image.Image:
        """Pre-renders and caches the static Briefing screen plate without dynamic footer/spinner."""
        key = (w, h)
        if key in self._briefingStaticCache:
            return self._briefingStaticCache[key].copy()

        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=184)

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

        hazY1, hazY2 = int(oy + 674 * s), int(oy + 836 * s)
        canvas = self._drawHazardStripAndEstopBox(canvas, w, hazY1, hazY2, ox, s)
        self._cacheSet(self._briefingStaticCache, key, canvas, maxEntries=6)
        return canvas.copy()

    def renderBriefingScreen(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> Image.Image:
        """Renders Screen 2 (Pedals, Automatic, Red E-Stop Stripe) matching Anweisungen_Screen.jpg."""
        s, _, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBriefingStaticPlate(w, h)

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
        cw, ch = max(1, x2 - x1), max(1, y2 - y1)
        rad = max(6, int(14 * s))
        cx  = (x1 + x2) * 0.5

        cardFill = Image.new("RGBA", (cw + 2, ch + 2), (0, 0, 0, 0))
        ImageDraw.Draw(cardFill).rounded_rectangle(
            (0, 0, cw, ch), radius=rad, fill=(18, 25, 36, 172), outline=(148, 163, 184, 92), width=max(1, int(2 * s))
        )
        canvas.alpha_composite(cardFill, (x1, y1))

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
        """Draws the tilted glowing neon racing-shoe on pedal icon inside a compact local patch."""
        halfW, halfH = max(48, int(96 * s)), max(48, int(96 * s))
        px1 = int(round(cx)) - halfW
        py1 = int(round(cy)) - halfH
        lx, ly = cx - px1, cy - py1
        patchSize = (halfW * 2, halfH * 2)

        glowLayer  = Image.new("RGBA", patchSize, (0, 0, 0, 0))
        sharpLayer = Image.new("RGBA", patchSize, (0, 0, 0, 0))

        bar = [(lx - 58 * s, ly + 44 * s), (lx + 26 * s, ly + 44 * s)]
        shoe = [
            (lx - 52 * s, ly - 10 * s),
            (lx - 56 * s, ly + 2 * s),
            (lx - 34 * s, ly + 26 * s),
            (lx - 12 * s, ly + 32 * s),
            (lx + 6 * s, ly + 26 * s),
            (lx + 22 * s, ly + 8 * s),
            (lx + 38 * s, ly - 22 * s),
            (lx + 16 * s, ly - 42 * s),
            (lx + 2 * s, ly - 20 * s),
            (lx - 18 * s, ly - 8 * s),
            (lx - 42 * s, ly - 14 * s),
        ]
        laces = [
            ((lx - 10 * s, ly - 6 * s), (lx - 2 * s, ly + 4 * s)),
            ((lx + 2 * s, ly - 14 * s), (lx + 10 * s, ly - 4 * s)),
            ((lx + 12 * s, ly - 24 * s), (lx + 20 * s, ly - 14 * s)),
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
        OverlayArtworkRenderer._alphaCompositeClipped(canvas, glowLayer, px1, py1)
        OverlayArtworkRenderer._alphaCompositeClipped(canvas, sharpLayer, px1, py1)
        return canvas

    @staticmethod
    def _drawAutomaticIcon(
        canvas: Image.Image, cx: float, cy: float, cyanRgb: Tuple[int, int, int], s: float
    ) -> Image.Image:
        """Draws dual silver gears on the left + glowing cyan D-arc on the right via local patches."""
        halfW, halfH = max(56, int(112 * s)), max(56, int(96 * s))
        px1 = int(round(cx)) - halfW
        py1 = int(round(cy)) - halfH
        lx, ly = cx - px1, cy - py1
        patchSize = (halfW * 2, halfH * 2)

        base = Image.new("RGBA", patchSize, (0, 0, 0, 0))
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

        _gear(lx - 26 * s, ly - 22 * s, 22 * s, 8)
        _gear(lx - 28 * s, ly + 20 * s, 26 * s, 8)

        glow = Image.new("RGBA", patchSize, (0, 0, 0, 0))
        sharp = Image.new("RGBA", patchSize, (0, 0, 0, 0))
        rcx, rcy = lx + 6 * s, ly
        rRing = 48 * s
        arcBox = [rcx - rRing, rcy - rRing, rcx + rRing, rcy + rRing]
        dFont = loadOverlayFont(58 * s, "Bold")

        for target, addW, alpha in ((glow, 6, 170), (sharp, 0, 255)):
            td = ImageDraw.Draw(target)
            td.arc(arcBox, start=-90, end=90, fill=cyanRgb + (alpha,), width=max(2, int((5 + addW) * s)))
            td.text((rcx + 22 * s, rcy), "D", font=dFont, fill=cyanRgb + (alpha,), anchor="mm")

        glow = glow.filter(ImageFilter.GaussianBlur(radius=max(2, int(8 * s))))
        OverlayArtworkRenderer._alphaCompositeClipped(canvas, base, px1, py1)
        OverlayArtworkRenderer._alphaCompositeClipped(canvas, glow, px1, py1)
        OverlayArtworkRenderer._alphaCompositeClipped(canvas, sharp, px1, py1)
        return canvas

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

        bx1 = int(ox + 272 * s)
        bx2 = int(ox + 1648 * s)
        box = (bx1, y1, bx2, y2)
        rad = max(6, int(14 * s))
        canvas = self._addGlowRect(canvas, box, rad, (239, 68, 68), alpha=185, strokeWidth=max(4, int(12 * s)), blurRadius=max(4, int(15 * s)))

        bw, bh = max(1, bx2 - bx1), max(1, y2 - y1)
        boxFill = Image.new("RGBA", (bw + 2, bh + 2), (0, 0, 0, 0))
        ImageDraw.Draw(boxFill).rounded_rectangle(
            (0, 0, bw, bh), radius=rad, fill=(38, 8, 12, 235), outline=(248, 70, 70, 255), width=max(2, int(3 * s))
        )
        canvas.alpha_composite(boxFill, (bx1, y1))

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

    def _getEndStaticPlate(
        self, w: int, h: int, nick: str, rankVal: str, bestStr: str, shortPreset: str
    ) -> Image.Image:
        """Pre-renders and caches the Session End frame excluding the per-second countdown note."""
        key = (w, h, nick, rankVal, bestStr, shortPreset)
        if key in self._endStaticCache:
            return self._endStaticCache[key].copy()

        s, ox, oy = self._getScaleAndOrigin(w, h)
        canvas = self._getBackdrop(w, h, darknessAlpha=176)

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

        # 2. Tilted Checkered Flag icon + Hero Headline (keep flag on Abschluss_Screen!)
        self._drawCheckeredFlag(canvas, ox + 114 * s, oy + 144 * s, s)
        ImageDraw.Draw(canvas).text(
            (ox + 236 * s, oy + 188 * s),
            f"ZIEL ERREICHT, {nick}!",
            font=loadOverlayFont(78 * s, "Bold"),
            fill=(255, 255, 255, 255),
            anchor="lm",
        )

        # 3. Three Summary Stat Cards
        leftRect = (int(ox + 196 * s), int(oy + 436 * s), int(ox + 564 * s), int(oy + 612 * s))
        canvas = self._drawResultSideCard(canvas, leftRect, "TAGES-RANG:", rankVal, 54 * s, s)

        midRect = (int(ox + 602 * s), int(oy + 394 * s), int(ox + 1318 * s), int(oy + 644 * s))
        canvas = self._drawResultHeroCard(canvas, midRect, bestStr, s)

        rightRect = (int(ox + 1356 * s), int(oy + 436 * s), int(ox + 1724 * s), int(oy + 612 * s))
        canvas = self._drawResultSideCard(canvas, rightRect, "MODUS:", shortPreset, 44 * s, s)

        # 4. Bottom full-width static exit banner bar
        barRect = (int(ox + 96 * s), int(oy + 886 * s), int(ox + 1824 * s), int(oy + 960 * s))
        canvas = self._drawStaticEndBannerBar(canvas, barRect, s)
        self._cacheSet(self._endStaticCache, key, canvas, maxEntries=12)
        return canvas.copy()

    def renderEndScreen(self, w: int, h: int, engineSnap: Dict[str, Any]) -> Image.Image:
        """Renders Screen 4 (Rank, Hero Best Lap, Mode, Safe Exit) matching Abschluss_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        summary = engineSnap.get("lastSummary") or {}
        driver  = engineSnap.get("driver") or {}
        nick    = str(summary.get("nickname") or driver.get("nickname") or "FAHRER").upper()

        if summary.get("dailyRank"):
            rankVal = f"#{summary['dailyRank']} / {summary.get('dailyTotal', 1)}"
        elif summary.get("bestLapMs"):
            rankVal = "OFF-TRACK"
        else:
            rankVal = "-- / --"

        bestStr     = str(summary.get("bestLapFormatted") or "--:--.---")
        rawPreset   = str(summary.get("preset") or engineSnap.get("selectedPreset") or "Standard")
        shortPreset = _PRESET_LOOKUP.get(rawPreset, {}).get("short") or rawPreset.upper()

        canvas = self._getEndStaticPlate(w, h, nick, rankVal, bestStr, shortPreset)

        x2, y2 = int(ox + 1824 * s), int(oy + 960 * s)
        remSec = max(0, int(math.ceil(float(engineSnap.get("endScreenRemainingSec", 0.0)))))
        autoCycle = bool(engineSnap.get("autoCycleEnabled", True))
        note = f"Nächster Fahrer in {remSec}s" if autoCycle else "Auto-Zyklus pausiert"
        ImageDraw.Draw(canvas).text(
            (x2 - 12 * s, y2 + 34 * s),
            note,
            font=loadOverlayFont(18 * s, "SemiBold"),
            fill=(148, 163, 184, 210),
            anchor="rm",
        )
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
        cw, ch = max(1, x2 - x1), max(1, y2 - y1)
        rad = max(6, int(12 * s))
        layer = Image.new("RGBA", (cw + 2, ch + 2), (0, 0, 0, 0))
        ImageDraw.Draw(layer).rounded_rectangle(
            (0, 0, cw, ch), radius=rad, fill=(14, 21, 33, 188), outline=(120, 136, 158, 125), width=max(1, int(2 * s))
        )
        canvas.alpha_composite(layer, (x1, y1))

        d = ImageDraw.Draw(canvas)
        cx = (x1 + x2) * 0.5
        d.text((cx, y1 + 44 * s), label, font=loadOverlayFont(24 * s, "Regular"), fill=(186, 198, 214, 235), anchor="mm")
        d.text((cx, y1 + 114 * s), value, font=loadOverlayFont(valueFontPx, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        return canvas

    def _drawResultHeroCard(
        self, canvas: Image.Image, rect: Tuple[int, int, int, int], bestLapStr: str, s: float
    ) -> Image.Image:
        x1, y1, x2, y2 = rect
        cw, ch = max(1, x2 - x1), max(1, y2 - y1)
        rad = max(6, int(14 * s))
        cx  = (x1 + x2) * 0.5

        layer = Image.new("RGBA", (cw + 2, ch + 2), (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.rounded_rectangle((0, 0, cw, ch), radius=rad, fill=(13, 19, 30, 218), outline=(148, 163, 184, 115), width=max(1, int(2 * s)))
        for sy in range(6, ch - 4, max(3, int(4 * s))):
            ld.line([(4, sy), (cw - 4, sy)], fill=(255, 255, 255, 7), width=1)
        canvas.alpha_composite(layer, (x1, y1))

        # Local patch crimson glow strip above hero top edge
        blurRad = max(2, int(10 * s))
        pad = blurRad * 3 + 8
        gw = cw + 2 * pad
        gh = pad * 2
        glow = Image.new("RGBA", (gw, gh), (0, 0, 0, 0))
        ImageDraw.Draw(glow).line([(pad + rad, pad), (pad + cw - rad, pad)], fill=(239, 68, 68, 235), width=max(4, int(10 * s)))
        glow = glow.filter(ImageFilter.GaussianBlur(radius=blurRad))
        self._alphaCompositeClipped(canvas, glow, x1 - pad, y1 + 1 - pad)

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

    def _drawStaticEndBannerBar(
        self, canvas: Image.Image, rect: Tuple[int, int, int, int], s: float
    ) -> Image.Image:
        """Draws the exit instruction banner container & diagonal ribbon clipped inside bar bounds."""
        x1, y1, x2, y2 = rect
        bw, bh = max(1, x2 - x1), max(1, y2 - y1)
        rad = max(6, int(14 * s))

        layer = Image.new("RGBA", (bw + 2, bh + 2), (0, 0, 0, 0))
        ImageDraw.Draw(layer).rounded_rectangle(
            (0, 0, bw, bh), radius=rad, fill=(14, 21, 33, 200), outline=(148, 163, 184, 115), width=max(1, int(2 * s))
        )

        stripe = Image.new("RGBA", (bw + 2, bh + 2), (0, 0, 0, 0))
        sd = ImageDraw.Draw(stripe)
        sd.polygon([(0, 0), (22 * s, 0), (14 * s, bh), (0, bh)], fill=(220, 38, 38, 255))
        sd.polygon([(18 * s, 0), (32 * s, 0), (22 * s, bh), (10 * s, bh)], fill=(248, 250, 252, 245))
        mask = Image.new("L", (bw + 2, bh + 2), 0)
        ImageDraw.Draw(mask).rounded_rectangle((0, 0, bw, bh), radius=rad, fill=255)
        clippedStripe = Image.new("RGBA", (bw + 2, bh + 2), (0, 0, 0, 0))
        clippedStripe.paste(stripe, (0, 0), mask)
        layer.alpha_composite(clippedStripe)
        canvas.alpha_composite(layer, (x1, y1))

        self._drawFooterSegments(
            canvas,
            (x1 + x2) * 0.5,
            (y1 + y2) * 0.5,
            [
                ("BITTE ", (226, 232, 240)),
                ("VORSICHTIG AUSSTEIGEN", (255, 255, 255)),
                ("   •   ", (148, 163, 184)),
                ("DEINE SHARE-KARTE IST JETZT AUF DEINEM HANDY", (226, 232, 240)),
            ],
            fontSize=26 * s,
        )
        return canvas

    def _drawEndExitBanner(
        self, canvas: Image.Image, rect: Tuple[int, int, int, int], engineSnap: Dict[str, Any], s: float
    ) -> Image.Image:
        canvas = self._drawStaticEndBannerBar(canvas, rect, s)
        _, y1, x2, y2 = rect
        remSec = max(0, int(math.ceil(float(engineSnap.get("endScreenRemainingSec", 0.0)))))
        autoCycle = bool(engineSnap.get("autoCycleEnabled", True))
        note = f"Nächster Fahrer in {remSec}s" if autoCycle else "Auto-Zyklus pausiert"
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

    def _getHudTemplate(self, key: Tuple[Any, ...], pw: int, ph: int, builderFn: Any) -> Image.Image:
        """Caches static HUD pod plates (charcoal containers, dividers, static labels) across frames."""
        if key in self._hudTemplateCache:
            return self._hudTemplateCache[key].copy()
        plate = Image.new("RGBA", (pw, ph), (0, 0, 0, 0))
        plate = builderFn(plate)
        self._cacheSet(self._hudTemplateCache, key, plate, maxEntries=16)
        return plate.copy()

    @staticmethod
    def _drawRoundedUnionPanel(
        plate: Image.Image,
        rects: List[Tuple[float, float, float, float]],
        radius: int,
        fillRgba: Tuple[int, int, int, int],
        outlineRgba: Tuple[int, int, int, int],
        strokeWidth: int = 2,
    ) -> None:
        """Renders a smooth rounded composite panel (e.g., L / inverted-L) with a uniform outer border."""
        scaleUp = 2
        w, h = plate.size
        sw, sh = w * scaleUp, h * scaleUp
        b = max(1, int(round(strokeWidth * scaleUp)))
        rOut = max(4, int(round(radius * scaleUp)))
        rIn = max(2, rOut - b)

        outerMask = Image.new("L", (sw, sh), 0)
        innerMask = Image.new("L", (sw, sh), 0)
        od = ImageDraw.Draw(outerMask)
        idraw = ImageDraw.Draw(innerMask)

        for x1, y1, x2, y2 in rects:
            ox1, oy1, ox2, oy2 = x1 * scaleUp, y1 * scaleUp, x2 * scaleUp, y2 * scaleUp
            od.rounded_rectangle([ox1, oy1, ox2, oy2], radius=rOut, fill=255)
            idraw.rounded_rectangle([ox1 + b, oy1 + b, ox2 - b, oy2 - b], radius=rIn, fill=255)

        outerMask = outerMask.resize((w, h), Image.Resampling.BILINEAR)
        innerMask = innerMask.resize((w, h), Image.Resampling.BILINEAR)

        # Build crisp stroke band by pasting outline into outerMask minus interior, then interior fill.
        borderLayer = Image.new("RGBA", (w, h), outlineRgba)
        interiorLayer = Image.new("RGBA", (w, h), fillRgba)
        plate.paste(borderLayer, (0, 0), outerMask)
        plate.paste(interiorLayer, (0, 0), innerMask)

    @staticmethod
    def _solvePerspectiveCoeffs(
        dstQuad: List[Tuple[float, float]], srcQuad: List[Tuple[float, float]]
    ) -> Tuple[float, ...]:
        """Computes the 8 Pillow PERSPECTIVE coefficients mapping dst pixels back to src pixels."""
        matrix: List[List[float]] = []
        rhs: List[float] = []
        for (xd, yd), (xs, ys) in zip(dstQuad, srcQuad):
            matrix.append([xd, yd, 1.0, 0.0, 0.0, 0.0, -xs * xd, -xs * yd])
            rhs.append(xs)
            matrix.append([0.0, 0.0, 0.0, xd, yd, 1.0, -ys * xd, -ys * yd])
            rhs.append(ys)

        # Compact 8x8 Gaussian elimination with partial pivoting (pure Python, cached once).
        n = 8
        for col in range(n):
            piv = max(range(col, n), key=lambda r: abs(matrix[r][col]))
            matrix[col], matrix[piv] = matrix[piv], matrix[col]
            rhs[col], rhs[piv] = rhs[piv], rhs[col]
            diag = matrix[col][col]
            if abs(diag) < 1e-12:
                continue
            for r in range(col + 1, n):
                factor = matrix[r][col] / diag
                if factor == 0.0:
                    continue
                for c in range(col, n):
                    matrix[r][c] -= factor * matrix[col][c]
                rhs[r] -= factor * rhs[col]

        coeffs = [0.0] * n
        for r in range(n - 1, -1, -1):
            total = rhs[r] - sum(matrix[r][c] * coeffs[c] for c in range(r + 1, n))
            coeffs[r] = total / matrix[r][r] if abs(matrix[r][r]) > 1e-12 else 0.0
        return tuple(coeffs)

    def _applyInwardCockpitTilt(self, img: Image.Image, side: str) -> Image.Image:
        """Applies subtle 3D cockpit visor perspective tilting side HUD pods inward toward center."""
        w, h = img.size
        srcQuad = [(0.0, 0.0), (float(w), 0.0), (float(w), float(h)), (0.0, float(h))]
        dy = h * 0.044
        if side == "left":
            # Left pod: outer left edge stays tall; inner right edge converges smoothly toward horizon.
            dstQuad = [(0.0, 0.0), (float(w), dy), (float(w), float(h) - dy), (0.0, float(h))]
        else:
            # Right pod: inner left edge converges smoothly toward horizon; outer right edge stays tall.
            dstQuad = [(0.0, dy), (float(w), 0.0), (float(w), float(h)), (0.0, float(h) - dy)]

        coeffs = self._solvePerspectiveCoeffs(dstQuad, srcQuad)
        return img.transform((w, h), Image.Transform.PERSPECTIVE, coeffs, resample=Image.Resampling.BILINEAR)

    def _drawNeonDot(
        self,
        img: Image.Image,
        cx: float,
        cy: float,
        radius: float,
        rgb: Tuple[int, int, int],
        scale: float,
        filled: bool = True,
        glowAlpha: int = 165,
    ) -> None:
        """Draws a crisp indicator dot with a tight-bbox Gaussian neon halo."""
        glowPad = max(8, int(radius * 2.8))
        glowPatch = Image.new("RGBA", (glowPad * 2, glowPad * 2), (0, 0, 0, 0))
        ImageDraw.Draw(glowPatch).ellipse(
            [glowPad - radius * 1.6, glowPad - radius * 1.6, glowPad + radius * 1.6, glowPad + radius * 1.6],
            fill=rgb + (glowAlpha,),
        )
        glowPatch = glowPatch.filter(ImageFilter.GaussianBlur(radius=max(2, int(4.5 * scale))))
        self._alphaCompositeClipped(img, glowPatch, int(round(cx - glowPad)), int(round(cy - glowPad)))

        d = ImageDraw.Draw(img)
        if filled:
            d.ellipse(
                [cx - radius, cy - radius, cx + radius, cy + radius],
                fill=rgb + (255,),
                outline=(240, 248, 255, 220),
                width=max(1, int(scale)),
            )
        else:
            d.ellipse(
                [cx - radius, cy - radius, cx + radius, cy + radius],
                fill=(18, 22, 29, 245),
                outline=rgb + (235,),
                width=max(2, int(2 * scale)),
            )

    def renderHudPods(
        self, w: int, h: int, publicState: Dict[str, Any], engineSnap: Dict[str, Any]
    ) -> List[Tuple[int, int, Image.Image]]:
        """Renders enabled transparent HUD pods sized & positioned 1:1 like Racing_Screen.jpg."""
        s, ox, oy = self._getScaleAndOrigin(w, h)
        tel      = engineSnap.get("telemetry") or {}
        hw       = publicState.get("hardware", {})
        board    = publicState.get("leaderboard") or []
        settings = publicState.get("settings") or {}
        driver   = engineSnap.get("driver")
        phase    = str(engineSnap.get("phase") or "IDLE")

        pods: List[Tuple[int, int, Image.Image]] = []
        if bool(settings.get("hudShowBestRecord", True)):
            pods.append((int(ox + 72 * s), int(oy + 76 * s), self._renderPodTopLeftBest(s, engineSnap, board)))
        if bool(settings.get("hudShowCenterTiming", True)):
            pods.append((int(ox + 458 * s), int(oy + 72 * s), self._renderPodTopCenterTiming(s, engineSnap, tel, driver, phase, settings)))
        if bool(settings.get("hudShowHexaStatus", True)):
            pods.append((int(ox + 1624 * s), int(oy + 76 * s), self._renderPodTopRightHexa(s, engineSnap, tel, hw)))
        if bool(settings.get("hudShowLeftSectorsG", True)):
            pods.append((int(ox + 72 * s), int(oy + 224 * s), self._renderPodLeftSectorsAndG(s, tel)))
        if bool(settings.get("hudShowRightTelemetry", True)):
            pods.append((int(ox + 1560 * s), int(oy + 206 * s), self._renderPodRightTelemetryCluster(s, tel)))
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
            self._alphaCompositeClipped(bg, podRgba, px, py)
        return bg

    def _renderPodTopLeftBest(
        self, s: float, engineSnap: Dict[str, Any], board: List[Dict[str, Any]]
    ) -> Image.Image:
        pw, ph = max(84, int(218 * s)), max(38, int(76 * s))
        rad = max(8, int((ph - 10) * 0.5))
        lblFont = loadOverlayFont(16 * s, "Regular")
        valFont = loadOverlayFont(20 * s, "Bold")

        def _buildPlate(plate: Image.Image) -> Image.Image:
            pd = ImageDraw.Draw(plate)
            pd.rounded_rectangle(
                [4, 4, pw - 5, ph - 5],
                radius=rad,
                fill=(18, 22, 29, 242),
                outline=(96, 108, 126, 215),
                width=max(1, int(2 * s)),
            )
            pd.text((24 * s, ph * 0.35), "BEST", font=lblFont, fill=(182, 192, 208, 240), anchor="lm")
            pd.text((24 * s, ph * 0.68), "RECORD", font=lblFont, fill=(182, 192, 208, 240), anchor="lm")
            return plate

        img = self._getHudTemplate(("top_left_v3", pw, ph), pw, ph, _buildPlate)
        bestStr = str(engineSnap.get("bestValidLapFormatted") or "--:--.---")
        recStr  = str(board[0].get("lapTimeFormatted") or "--:--.---") if board else "--:--.---"
        d = ImageDraw.Draw(img)
        d.text((pw - 24 * s, ph * 0.35), bestStr, font=valFont, fill=(255, 255, 255, 255), anchor="rm")
        d.text((pw - 24 * s, ph * 0.68), recStr, font=valFont, fill=(255, 255, 255, 255), anchor="rm")
        return img

    def _renderPodTopCenterTiming(
        self,
        s: float,
        engineSnap: Dict[str, Any],
        tel: Dict[str, Any],
        driver: Optional[Dict[str, Any]],
        phase: str,
        settings: Optional[Dict[str, Any]] = None,
    ) -> Image.Image:
        pw, ph = max(320, int(1004 * s)), max(56, int(126 * s))
        # Leave generous transparent margin around box so the top neon rim glow never clips at y=0.
        padX = int(16 * s)
        padY = int(20 * s)
        box = (padX, padY, pw - padX, ph - padY)
        rad = max(8, int(18 * s))
        div1X = box[0] + 286 * s
        div2X = box[0] + 820 * s

        def _strokeTopRim(drawObj: ImageDraw.ImageDraw, col: Tuple[int, int, int, int], widthPx: int) -> None:
            leftArc  = [box[0], box[1], box[0] + 2 * rad, box[1] + 2 * rad]
            rightArc = [box[2] - 2 * rad, box[1], box[2], box[1] + 2 * rad]
            drawObj.arc(leftArc, start=180, end=270, fill=col, width=widthPx)
            drawObj.line([(box[0] + rad, box[1] + widthPx * 0.25), (box[2] - rad, box[1] + widthPx * 0.25)], fill=col, width=widthPx)
            drawObj.arc(rightArc, start=270, end=360, fill=col, width=widthPx)

        def _buildPlate(plate: Image.Image) -> Image.Image:
            pd = ImageDraw.Draw(plate)
            pd.rounded_rectangle(
                box, radius=rad, fill=(18, 22, 29, 242), outline=(96, 108, 126, 215), width=max(1, int(2 * s))
            )

            # Soft outer + inner red glow wrapped around top-left and top-right rounded corners.
            glowBlur = max(2, int(6 * s))
            glowH = min(ph, padY + rad + glowBlur * 3 + 8)
            glow = Image.new("RGBA", (pw, glowH), (0, 0, 0, 0))
            _strokeTopRim(ImageDraw.Draw(glow), (242, 62, 62, 220), max(4, int(9 * s)))
            glow = glow.filter(ImageFilter.GaussianBlur(radius=glowBlur))
            plate.alpha_composite(glow, (0, 0))

            pd = ImageDraw.Draw(plate)
            _strokeTopRim(pd, (248, 68, 68, 255), max(2, int(3 * s)))
            pd.line([(div1X, box[1] + 13 * s), (div1X, box[3] - 13 * s)], fill=(96, 108, 126, 190), width=max(1, int(2 * s)))
            pd.line([(div2X, box[1] + 13 * s), (div2X, box[3] - 13 * s)], fill=(96, 108, 126, 190), width=max(1, int(2 * s)))
            pd.text((div1X + 42 * s, box[1] + 26 * s), "LAP", font=loadOverlayFont(19 * s, "Regular"), fill=(203, 213, 225, 240), anchor="mm")
            return plate

        img = self._getHudTemplate(("top_center_v3", pw, ph), pw, ph, _buildPlate)
        d = ImageDraw.Draw(img)

        nick = str(driver.get("nickname") or "STANDBY").upper()[:10] if driver else "STANDBY"
        presetKey = str(engineSnap.get("selectedPreset") or "Standard")
        hudTag    = _PRESET_LOOKUP.get(presetKey, {}).get("hudTag", "STD")
        d.text(
            (box[0] + 26 * s, ph * 0.5),
            f"{nick} | {hudTag}",
            font=loadOverlayFont(27 * s, "Bold"),
            fill=(255, 255, 255, 255),
            anchor="lm",
        )

        isOutLap   = bool(engineSnap.get("isOutLap", False))
        doneLaps   = int(engineSnap.get("completedFlyingLaps", 0))
        targetLaps = int(engineSnap.get("targetLaps", 3))
        lapValTxt  = "OUT" if (phase == "RACING" and isOutLap) else f"{min(targetLaps, doneLaps + 1)}/{targetLaps}"
        d.text(
            (div1X + 42 * s, box[1] + 60 * s),
            lapValTxt,
            font=loadOverlayFont(30 * s, "Bold"),
            fill=(251, 191, 36, 255) if lapValTxt == "OUT" else (255, 255, 255, 255),
            anchor="mm",
        )

        deltaRef = str((settings or {}).get("hudDeltaReference") or tel.get("deltaReference") or "session_best")
        if deltaRef == "daily_record":
            rawDelta = tel.get("deltaToRecordMs")
            if rawDelta is None:
                rawDelta = tel.get("deltaToBestMs")
        else:
            rawDelta = tel.get("deltaToSessionBestMs")
            if rawDelta is None:
                rawDelta = tel.get("deltaToBestMs")
        deltaMs  = int(rawDelta or 0)
        deltaStr = f"{'+' if deltaMs > 0 else ('-' if deltaMs < 0 else '')}{abs(deltaMs) / 1000.0:.3f}"
        deltaCol = (52, 240, 96) if deltaMs < 0 else ((248, 82, 82) if deltaMs > 0 else (180, 192, 210))
        deltaCx  = div1X + 214 * s
        img = self._drawTextGlow(
            img,
            (deltaCx, box[1] + 36 * s),
            deltaStr,
            loadOverlayFont(44 * s, "Bold"),
            deltaCol + (255,),
            deltaCol,
            anchor="mm",
            blurRadius=max(2, int(5 * s)),
            glowAlpha=90,
        )
        d = ImageDraw.Draw(img)

        barW = 196 * s
        bx1  = deltaCx - barW * 0.5
        by1  = box[3] - 18 * s
        d.rounded_rectangle([bx1, by1, bx1 + barW, by1 + 6 * s], radius=3, fill=(22, 27, 36, 235))
        frac = min(1.0, max(0.32, abs(deltaMs) / 700.0)) if deltaMs != 0 else 0.16
        fillEnd = deltaCx + (frac * barW * 0.48 * (-1 if deltaMs < 0 else 1))
        d.rounded_rectangle([min(deltaCx, fillEnd), by1, max(deltaCx, fillEnd), by1 + 6 * s], radius=3, fill=deltaCol + (255,))

        invalid = bool(tel.get("currentLapInvalid", False))
        lapTxt  = str(tel.get("currentLapFormatted") or "0:00.000")
        lapCol  = (248, 82, 82, 255) if invalid else (255, 255, 255, 255)
        d.text((div2X - 104 * s, ph * 0.5), lapTxt, font=loadOverlayFont(34 * s, "Bold"), fill=lapCol, anchor="mm")
        if invalid:
            d.text((div2X - 104 * s, box[3] - 11 * s), "INVALID", font=loadOverlayFont(12 * s, "Bold"), fill=(248, 82, 82, 255), anchor="mm")

        remSec = max(0, int(engineSnap.get("raceRemainingSec", 0)))
        remStr = f"{remSec // 60:02d}:{remSec % 60:02d}"
        remCol = (251, 191, 36, 255) if remSec <= 20 else (255, 255, 255, 255)
        d.text((div2X + 68 * s, ph * 0.5), remStr, font=loadOverlayFont(33 * s, "Bold"), fill=remCol, anchor="mm")
        return img

    def _renderPodTopRightHexa(
        self, s: float, engineSnap: Dict[str, Any], tel: Dict[str, Any], hw: Dict[str, Any]
    ) -> Image.Image:
        pw, ph = max(88, int(224 * s)), max(38, int(76 * s))
        rad = max(8, int((ph - 10) * 0.5))

        def _buildPlate(plate: Image.Image) -> Image.Image:
            pd = ImageDraw.Draw(plate)
            pd.rounded_rectangle(
                [4, 4, pw - 5, ph - 5],
                radius=rad,
                fill=(18, 22, 29, 242),
                outline=(96, 108, 126, 215),
                width=max(1, int(2 * s)),
            )
            pd.text((22 * s, ph * 0.35), "HEXADRIVE", font=loadOverlayFont(18 * s, "SemiBold"), fill=(255, 255, 255, 255), anchor="lm")
            return plate

        img = self._getHudTemplate(("top_right_v3", pw, ph), pw, ph, _buildPlate)
        presetName = str(engineSnap.get("selectedPreset") or "Standard")
        gainPct = int(hw.get("motionGainPct") or _PRESET_LOOKUP.get(presetName, {}).get("gainPct", 70))

        d = ImageDraw.Draw(img)
        d.text((22 * s, ph * 0.68), f"6DoF | {gainPct}%", font=loadOverlayFont(19 * s, "SemiBold"), fill=(203, 213, 225, 240), anchor="lm")

        self._drawNeonDot(img, pw - 32 * s, ph * 0.5, 9 * s, (46, 255, 96), s, filled=True, glowAlpha=180)
        return img

    def _renderPodLeftSectorsAndG(self, s: float, tel: Dict[str, Any]) -> Image.Image:
        pw, ph = max(140, int(288 * s)), max(180, int(366 * s))
        cutY = int(248 * s)
        leftColX2 = int(192 * s)
        rad = max(6, int(16 * s))
        rcx, rcy, radarR = 98 * s, 286 * s, 58 * s

        def _buildPlate(plate: Image.Image) -> Image.Image:
            # Inverted-L contour: upper + DRS header wide; bottom-right corner below DRS removed.
            self._drawRoundedUnionPanel(
                plate,
                rects=[
                    (4, 4, pw - 5, cutY),
                    (4, 4, leftColX2, ph - 5),
                ],
                radius=rad,
                fillRgba=(18, 22, 29, 242),
                outlineRgba=(96, 108, 126, 215),
                strokeWidth=max(1, int(2 * s)),
            )
            pd = ImageDraw.Draw(plate)
            pd.text((22 * s, 26 * s), "SECTOR SPLITS", font=loadOverlayFont(20 * s, "Regular"), fill=(226, 232, 240, 248), anchor="lm")
            pd.line([(18 * s, 174 * s), (pw - 18 * s, 174 * s)], fill=(96, 108, 126, 190), width=max(1, int(2 * s)))
            pd.text((20 * s, 200 * s), "G-FORCE", font=loadOverlayFont(20 * s, "Regular"), fill=(226, 232, 240, 248), anchor="lm")

            for frac in (1.0, 0.67, 0.34):
                rr = radarR * frac
                pd.ellipse([rcx - rr, rcy - rr, rcx + rr, rcy + rr], outline=(112, 122, 138, 195), width=max(1, int(1.5 * s)))
            pd.line([(rcx - radarR, rcy), (rcx + radarR, rcy)], fill=(96, 106, 122, 175), width=1)
            pd.line([(rcx, rcy - radarR), (rcx, rcy + radarR)], fill=(96, 106, 122, 175), width=1)
            diag = radarR * 0.707
            pd.line([(rcx - diag, rcy - diag), (rcx + diag, rcy + diag)], fill=(96, 106, 122, 140), width=1)
            pd.line([(rcx - diag, rcy + diag), (rcx + diag, rcy - diag)], fill=(96, 106, 122, 140), width=1)
            return plate

        img = self._getHudTemplate(("left_sectors_v3", pw, ph), pw, ph, _buildPlate)

        # Distinct high-contrast neon accent colors per sector (S1 Green, S2 Cyan, S3 Magenta).
        sectors = [
            ("S1:", int(tel.get("sector1Ms") or 0), (0, 255, 118)),
            ("S2:", int(tel.get("sector2Ms") or 0), (0, 236, 255)),
            ("S3:", int(tel.get("sector3Ms") or 0), (226, 68, 255)),
        ]
        lblFont = loadOverlayFont(25 * s, "Bold")
        valFont = loadOverlayFont(27 * s, "Bold")
        for idx, (lbl, curMs, neonRgb) in enumerate(sectors):
            ry = (64 + idx * 38) * s
            if curMs <= 0:
                valStr = "--.---"
                valCol = (204, 214, 228)
            else:
                valStr = f"{curMs / 1000.0:.3f}" if curMs < 60000 else formatMsToLapTime(curMs)
                valCol = neonRgb

            img = self._drawTextGlow(
                img,
                (22 * s, ry),
                lbl,
                lblFont,
                neonRgb + (255,),
                neonRgb,
                anchor="lm",
                blurRadius=max(2, int(4 * s)),
                glowAlpha=95,
            )
            img = self._drawTextGlow(
                img,
                (78 * s, ry),
                valStr,
                valFont,
                valCol + (255,),
                neonRgb,
                anchor="lm",
                blurRadius=max(2, int(4 * s)),
                glowAlpha=125 if curMs > 0 else 25,
            )
            self._drawNeonDot(
                img,
                pw - 28 * s,
                ry,
                7 * s,
                neonRgb,
                s,
                filled=(curMs > 0),
                glowAlpha=175 if curMs > 0 else 75,
            )

        drsActive  = bool(tel.get("drsActive", False))
        drsAllowed = bool(tel.get("drsAllowed", False))
        drsCol = (190, 242, 48) if drsActive else ((250, 204, 21) if drsAllowed else (82, 92, 110))
        img = self._drawTextGlow(
            img,
            (pw - 22 * s, 210 * s),
            "DRS",
            loadOverlayFont(34 * s, "Bold"),
            drsCol + (255,),
            drsCol,
            anchor="rm",
            blurRadius=max(2, int(5 * s)),
            glowAlpha=115 if drsActive else 25,
        )

        gLat  = max(-3.0, min(3.0, float(tel.get("gLat") or 0.0)))
        gLong = max(-3.0, min(3.0, float(tel.get("gLong") or 0.0)))
        gx = rcx + (gLat / 3.0) * (radarR - 8 * s)
        gy = rcy - (gLong / 3.0) * (radarR - 8 * s)
        self._drawNeonDot(img, gx, gy, 7.5 * s, (255, 48, 68), s, filled=True, glowAlpha=155)
        return self._applyInwardCockpitTilt(img, "left")

    def _renderPodRightTelemetryCluster(self, s: float, tel: Dict[str, Any]) -> Image.Image:
        """Draws the tall rounded L-shaped telemetry cluster angled inward like a cockpit visor."""
        pw, ph   = max(160, int(290 * s)), max(220, int(448 * s))
        notchX   = int(96 * s)
        topH     = int(152 * s)
        rad      = max(6, int(16 * s))
        numLeds  = 20
        ledW     = 9.0 * s
        ledGap   = 3.5 * s
        lxStart  = 21.75 * s
        thrCx    = notchX + 52 * s
        brkCx    = notchX + 134 * s

        def _buildPlate(plate: Image.Image) -> Image.Image:
            # Smooth rounded L-shape union eliminating sharp polygonal corners.
            self._drawRoundedUnionPanel(
                plate,
                rects=[
                    (4, 4, pw - 5, topH),
                    (notchX, topH - 22 * s, pw - 5, ph - 5),
                ],
                radius=rad,
                fillRgba=(18, 22, 29, 242),
                outlineRgba=(96, 108, 126, 215),
                strokeWidth=max(1, int(2 * s)),
            )
            pd = ImageDraw.Draw(plate)
            lblFont = loadOverlayFont(12 * s, "SemiBold")
            for idxPos, numTxt in ((0, "0"), (4, "3"), (8, "6"), (12, "9"), (16, "12"), (19, "15")):
                pd.text((lxStart + idxPos * (ledW + ledGap) + ledW * 0.5, 44 * s), numTxt, font=lblFont, fill=(188, 198, 216, 240), anchor="mm")
            pd.text((194 * s, 122 * s), "KM/H", font=loadOverlayFont(20 * s, "Regular"), fill=(203, 213, 225, 240), anchor="mm")
            pd.text((thrCx, 168 * s), "THR", font=loadOverlayFont(16 * s, "Bold"), fill=(0, 255, 112, 255), anchor="mm")
            pd.text((brkCx, 168 * s), "BRK", font=loadOverlayFont(16 * s, "Bold"), fill=(255, 62, 92, 255), anchor="mm")
            return plate

        img = self._getHudTemplate(("right_telemetry_v3", pw, ph), pw, ph, _buildPlate)

        # 20-LED Neon Shift Light Strip (falls back to engineRpm when revLightsPercent == 0).
        revPct    = max(0, min(100, int(tel.get("revLightsPercent") or 0)))
        engineRpm = max(0, int(tel.get("engineRpm") or 0))
        if revPct <= 0 and engineRpm > 0:
            revPct = max(0, min(100, int(((engineRpm - 3500) / 9000.0) * 100)))
        litLeds = int(round((revPct / 100.0) * numLeds))

        ledTop, ledBot = 15 * s, 35 * s
        if litLeds > 0:
            ledGlow = Image.new("RGBA", (pw, max(40, int(52 * s))), (0, 0, 0, 0))
            lgd = ImageDraw.Draw(ledGlow)
            for i in range(litLeds):
                lx = lxStart + i * (ledW + ledGap)
                onCol = (
                    (182, 74, 255) if i < 4 else
                    (0, 244, 255) if i < 8 else
                    (0, 255, 112) if i < 13 else
                    (255, 228, 10) if i < 17 else
                    (255, 32, 74)
                )
                lgd.rounded_rectangle([lx - 2 * s, ledTop - 2 * s, lx + ledW + 2 * s, ledBot + 2 * s], radius=max(2, int(4 * s)), fill=onCol + (185,))
            ledGlow = ledGlow.filter(ImageFilter.GaussianBlur(radius=max(2, int(4 * s))))
            self._alphaCompositeClipped(img, ledGlow, 0, 0)

        d = ImageDraw.Draw(img)
        for i in range(numLeds):
            lx = lxStart + i * (ledW + ledGap)
            onCol = (
                (182, 74, 255) if i < 4 else
                (0, 244, 255) if i < 8 else
                (0, 255, 112) if i < 13 else
                (255, 228, 10) if i < 17 else
                (255, 32, 74)
            )
            if i < litLeds:
                d.rounded_rectangle(
                    [lx, ledTop, lx + ledW, ledBot],
                    radius=max(2, int(3 * s)),
                    fill=onCol + (255,),
                    outline=(255, 255, 255, 130),
                    width=1,
                )
            else:
                d.rounded_rectangle(
                    [lx, ledTop, lx + ledW, ledBot],
                    radius=max(2, int(3 * s)),
                    fill=(30, 36, 46, 235),
                    outline=(54, 62, 78, 160),
                    width=1,
                )

        # Gear + Speed
        gear    = int(tel.get("gear") or 0)
        gearTxt = "R" if gear < 0 else ("N" if gear == 0 else str(gear))
        speed   = int(tel.get("speedKmh") or 0)
        d.text((58 * s, 98 * s), gearTxt, font=loadOverlayFont(78 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")
        d.text((194 * s, 84 * s), f"{speed}", font=loadOverlayFont(52 * s, "Bold"), fill=(255, 255, 255, 255), anchor="mm")

        # Thinner, longer high-contrast vertical THR (neon green) & BRK (neon red) bars
        thr = max(0.0, min(1.0, float(tel.get("throttle") or 0.0)))
        brk = max(0.0, min(1.0, float(tel.get("brake") or 0.0)))
        barW, barTop, barBot = 30 * s, 186 * s, 362 * s
        colsSpec = [
            (thr, thrCx - barW * 0.5, (0, 255, 108), (74, 255, 148), (220, 255, 235)),
            (brk, brkCx - barW * 0.5, (255, 36, 70), (255, 86, 112), (255, 210, 220)),
        ]
        pctFont = loadOverlayFont(16 * s, "Bold")
        for val, bx, fillRgb, txtRgb, hiRgb in colsSpec:
            d.rounded_rectangle(
                [bx, barTop, bx + barW, barBot],
                radius=max(4, int(6 * s)),
                fill=(6, 8, 12, 252),
                outline=(136, 150, 172, 225),
                width=max(1, int(2 * s)),
            )
            if val > 0.01:
                ft = barBot - (barBot - barTop - 6) * val
                glowW = int(barW + 24 * s)
                glowH = int(barBot - ft + 24 * s)
                barGlow = Image.new("RGBA", (max(12, glowW), max(12, glowH)), (0, 0, 0, 0))
                ImageDraw.Draw(barGlow).rounded_rectangle(
                    [10 * s, 10 * s, glowW - 10 * s, glowH - 10 * s],
                    radius=max(3, int(6 * s)),
                    fill=fillRgb + (155,),
                )
                barGlow = barGlow.filter(ImageFilter.GaussianBlur(radius=max(2, int(4 * s))))
                self._alphaCompositeClipped(img, barGlow, int(round(bx - 12 * s)), int(round(ft - 12 * s)))
                d = ImageDraw.Draw(img)
                d.rounded_rectangle(
                    [bx + 3, ft, bx + barW - 3, barBot - 3],
                    radius=max(2, int(4 * s)),
                    fill=fillRgb + (252,),
                )
                d.line([(bx + 4, ft + 1), (bx + barW - 4, ft + 1)], fill=hiRgb + (220,), width=max(1, int(2 * s)))
            d.text((bx + barW * 0.5, 380 * s), f"{int(round(val * 100))}%", font=pctFont, fill=txtRgb + (255,), anchor="mm")

        # Bottom ERS Yellow/Lime Energy Bar
        ersPct = max(0, min(100, int(tel.get("ersPercent") or 92)))
        ex1, ey1, ex2, ey2 = notchX + 18 * s, ph - 44 * s, pw - 20 * s, ph - 16 * s
        d.rounded_rectangle([ex1, ey1, ex2, ey2], radius=max(4, int(7 * s)), fill=(16, 18, 10, 248), outline=(232, 208, 54, 245), width=max(1, int(2 * s)))
        fillW = max(8 * s, (ex2 - ex1 - 8) * (ersPct / 100.0))
        d.rounded_rectangle([ex1 + 4, ey1 + 4, ex1 + 4 + fillW, ey2 - 4], radius=max(2, int(4 * s)), fill=(238, 212, 44, 250))
        ersFont = loadOverlayFont(14 * s, "Bold")
        d.text((ex1 + 9 * s, (ey1 + ey2) * 0.5), "ERS", font=ersFont, fill=(14, 16, 10, 255) if ersPct >= 18 else (248, 250, 252, 255), anchor="lm")
        d.text((ex2 - 9 * s, (ey1 + ey2) * 0.5), f"{ersPct}%", font=ersFont, fill=(248, 250, 252, 255) if ersPct < 92 else (14, 16, 10, 255), anchor="rm")
        return self._applyInwardCockpitTilt(img, "right")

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
    """Fullscreen Swiss-Motorsport phase overlay and true per-pixel alpha F1 24 HUD."""

    def __init__(self, parentRoot: tk.Tk, webServer: Any, sessionEngine: Optional[AutomatedSessionEngine] = None):
        self._parentRoot    = parentRoot
        self._webServer     = webServer
        self._sessionEngine = sessionEngine or getattr(webServer, "sessionEngine", None)

        self._window: Optional[tk.Toplevel] = None
        self._canvas: Optional[tk.Canvas] = None
        self._layeredSurface: Optional[_Win32LayeredSurface] = None
        self._wrapperHwnd: Optional[int] = None
        self._latestState: Dict[str, Any] = {}
        self._currentModeKey: str = ""
        self._clickThroughActive: Optional[bool] = None
        self._pollJobId: Optional[str] = None
        self._joystickReader = WindowsJoystickReader()
        self._renderer       = OverlayArtworkRenderer()
        self._photoRefs: List[ImageTk.PhotoImage] = []
        self._modalRenderKey: Optional[tuple] = None
        self._activeHotspots: List[Tuple[Tuple[int, int, int, int], Any]] = []
        self._mouseWasDown: bool = False
        self._lastMouseTriggerAt: float = 0.0
        self._lastOrigin: Tuple[int, int] = (0, 0)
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
        """Creates the fullscreen Always-on-Top layered overlay matching the primary monitor."""
        if self.isVisible:
            self._window.lift()
            return

        enablePerMonitorDpiAwareness()
        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        self._lastOrigin = (x, y)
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
        self._activeHotspots.clear()
        self._initLayeredSurface(win)

        self._bindEvents(win)
        self.refreshFromState(self._fetchPublicState())
        self._schedulePoll()

    def _initLayeredSurface(self, win: tk.Toplevel) -> None:
        """Attaches Win32 ULW_ALPHA layered surface to the overrideredirect wrapper HWND."""
        self._layeredSurface = None
        self._wrapperHwnd = None
        if not sys.platform.startswith("win"):
            return

        try:
            win.update_idletasks()
            user32 = ctypes.windll.user32
            parentHwnd = user32.GetParent(win.winfo_id())
            hwnd = int(parentHwnd if parentHwnd else win.winfo_id())
            if hwnd:
                surface = _Win32LayeredSurface(hwnd)
                style = user32.GetWindowLongW(wt.HWND(hwnd), GWL_EXSTYLE)
                user32.SetWindowLongW(
                    wt.HWND(hwnd),
                    GWL_EXSTYLE,
                    style | WS_EX_LAYERED | WS_EX_TOPMOST,
                )
                self._wrapperHwnd = hwnd
                self._layeredSurface = surface
        except Exception:
            self._layeredSurface = None
            self._wrapperHwnd = None

    def hide(self) -> None:
        """Closes the overlay and releases GDI/timer resources cleanly."""
        if self._pollJobId is not None and self._parentRoot is not None:
            try:
                self._parentRoot.after_cancel(self._pollJobId)
            except tk.TclError:
                pass
            self._pollJobId = None

        if self._layeredSurface is not None:
            try:
                self._layeredSurface.destroy()
            except Exception:
                pass
            self._layeredSurface = None
        self._wrapperHwnd = None
        self._activeHotspots.clear()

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
        win.bind("<Button-1>", self._onTkClick)
        if self._canvas is not None:
            self._canvas.bind("<Button-1>", self._onTkClick)

    def _onTkClick(self, event: Any) -> None:
        """Dispatches standard Tk mouse clicks onto active hotspots if layered surface wasn't intercepting."""
        if self._clickThroughActive or event is None:
            return
        self._triggerHotspotAt(int(getattr(event, "x", -1)), int(getattr(event, "y", -1)))

    def _triggerHotspotAt(self, lx: int, ly: int) -> bool:
        """Invokes the first modal hotspot enclosing local pixel coordinates."""
        now = time.monotonic()
        if (now - self._lastMouseTriggerAt) < 0.16:
            return False
        for rect, callback in list(self._activeHotspots):
            if rect[0] <= lx <= rect[2] and rect[1] <= ly <= rect[3]:
                self._lastMouseTriggerAt = now
                try:
                    callback(None)
                except Exception:
                    pass
                return True
        return False

    def _pollModalMouseClick(self) -> None:
        """Handles mouse clicks on UpdateLayeredWindow surfaces via rising-edge cursor hit-testing."""
        if not sys.platform.startswith("win") or self._layeredSurface is None:
            return
        if self._clickThroughActive or not self._activeHotspots or self._wrapperHwnd is None:
            self._mouseWasDown = False
            return

        try:
            user32 = ctypes.windll.user32
            isDown = bool(user32.GetAsyncKeyState(VK_LBUTTON) & 0x8000)
            risingEdge = isDown and not self._mouseWasDown
            self._mouseWasDown = isDown
            if not risingEdge:
                return

            fg = int(user32.GetForegroundWindow() or 0)
            winId = int(self._window.winfo_id()) if self._window is not None else 0
            if fg not in (self._wrapperHwnd, winId):
                return

            pt = _Point()
            if not user32.GetCursorPos(ctypes.byref(pt)):
                return
            ox, oy = self._lastOrigin
            self._triggerHotspotAt(int(pt.x - ox), int(pt.y - oy))
        except Exception:
            pass

    def _resolveEngine(self) -> Optional[AutomatedSessionEngine]:
        if self._sessionEngine is None:
            self._sessionEngine = getattr(self._webServer, "sessionEngine", None)
        return self._sessionEngine

    def _fetchPublicState(self) -> Dict[str, Any]:
        """Retrieves latest cached public state without blocking 40 Hz HUD frames on SQLite."""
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
        """Polls fallback wheel/mouse events and refreshes HUD at 40 Hz."""
        if not self.isVisible:
            return

        engine = self._resolveEngine()
        # Avoid double-reading joystick events when SessionEngine's own loop actively owns the hardware wheel.
        engineOwnsWheel = (engine is not None and bool(getattr(engine, "_running", False)))
        if not engineOwnsWheel and engine is not None and engine.phase.value in ("WELCOME_PREP", "HOMING_WAIT"):
            for evt in self._joystickReader.readEvents():
                if evt == "left":
                    self._handlePresetNav("prev")
                elif evt == "right":
                    self._handlePresetNav("next")
                elif evt == "confirm":
                    self._handleConfirmOrStart()

        self._pollModalMouseClick()

        try:
            self.refreshFromState(self._fetchPublicState())
        except Exception:
            pass
        self._schedulePoll()

    def _setClickThroughMode(self, clickThrough: bool) -> None:
        """Switches extended window styles between interactive modal and click-through NOACTIVATE HUD."""
        if self._window is None or self._canvas is None:
            return
        if self._clickThroughActive == clickThrough:
            return

        self._clickThroughActive = clickThrough
        self._modalRenderKey = None

        if self._layeredSurface is None:
            bgCol = CHROMA_BG if clickThrough else MODAL_BG
            self._window.configure(bg=bgCol)
            self._canvas.configure(bg=bgCol)

        if not sys.platform.startswith("win"):
            return

        try:
            user32 = ctypes.windll.user32
            hwnd = self._wrapperHwnd
            if not hwnd:
                self._window.update_idletasks()
                hwnd = int(user32.GetParent(self._window.winfo_id()) or self._window.winfo_id())

            if self._layeredSurface is None:
                self._window.attributes("-transparentcolor", CHROMA_BG if clickThrough else "")
                style = user32.GetWindowLongW(wt.HWND(hwnd), GWL_EXSTYLE)
                newStyle = (
                    (style | WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE | WS_EX_TOPMOST)
                    if clickThrough
                    else ((style | WS_EX_LAYERED | WS_EX_TOPMOST) & ~(WS_EX_TRANSPARENT | WS_EX_NOACTIVATE))
                )
            else:
                # Never mix -transparentcolor with UpdateLayeredWindow (Windows rejects ULW_ALPHA if set).
                style = user32.GetWindowLongW(wt.HWND(hwnd), GWL_EXSTYLE)
                newStyle = (
                    (style | WS_EX_LAYERED | WS_EX_TOPMOST | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE)
                    if clickThrough
                    else ((style | WS_EX_LAYERED | WS_EX_TOPMOST) & ~(WS_EX_TRANSPARENT | WS_EX_NOACTIVATE))
                )

            user32.SetWindowLongW(wt.HWND(hwnd), GWL_EXSTYLE, newStyle)
            ox, oy = self._lastOrigin
            w, h = self._lastSize
            user32.SetWindowPos(
                wt.HWND(hwnd),
                wt.HWND(-1),
                int(ox),
                int(oy),
                int(w),
                int(h),
                SWP_NOACTIVATE | SWP_FRAMECHANGED | SWP_SHOWWINDOW,
            )
        except Exception:
            pass

    def _syncWindowMode(self, modeKey: str, clickThrough: bool) -> None:
        """Ensures monitor bounds, transparency, and Z-order/focus match the active session phase."""
        if self._window is None:
            return

        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        if (x, y) != self._lastOrigin or (w, h) != self._lastSize or self._currentModeKey != modeKey:
            self._lastOrigin = (x, y)
            self._lastSize = (w, h)
            self._window.geometry(f"{w}x{h}+{x}+{y}")
            if self._canvas is not None:
                self._canvas.configure(width=w, height=h)
            self._modalRenderKey = None

        self._setClickThroughMode(clickThrough)
        if not clickThrough and self._currentModeKey != modeKey and modeKey != "SESSION_END":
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
        board = publicState.get("leaderboard") or []
        topRecordMs = int(board[0].get("lapTimeMs")) if board and board[0].get("lapTimeMs") else None
        settings = publicState.get("settings")

        if engine is not None and hasattr(engine, "getFastOverlayState"):
            engineSnap = engine.getFastOverlayState(
                leaderboardRecordMs=topRecordMs,
                settingsOverride=settings,
            )
        elif engine is not None:
            engineSnap = engine.getEngineSnapshot()
        else:
            engineSnap = publicState.get("session") or {}

        phase = str(engineSnap.get("phase") or "IDLE")
        if phase in ("WELCOME_PREP", "HOMING_WAIT", "SESSION_END", "EMERGENCY_STOP"):
            self._syncWindowMode(phase, clickThrough=False)
            self._drawModalPhase(phase, publicState, engineSnap)
        else:
            self._syncWindowMode("HUD", clickThrough=True)
            self._drawDrivingHud(publicState, engineSnap)

    def _drawModalPhase(self, phase: str, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Composites modal screens via true Win32 alpha (or Tk fallback) and sets hotspots."""
        c = self._canvas
        if c is None:
            return
        w, h = self._lastSize
        ox, oy = self._lastOrigin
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

        hotspots: List[Tuple[Tuple[int, int, int, int], str, Any]] = []
        if phase == "WELCOME_PREP":
            showFerner = (str(engineSnap.get("selectedPreset")) == "Ferner Modus")
            cards, fernerRect, confirmRect = self._renderer.computeWelcomeCardRects(w, h, showFerner)
            for idx, (spec, rect) in enumerate(cards):
                hotspots.append((rect, f"card_{idx}", lambda _e=None, name=spec["name"]: self._handleSelectPreset(name)))
            if fernerRect is not None:
                hotspots.append((fernerRect, "card_ferner", lambda _e=None: self._handleSelectPreset("Ferner Modus")))
            hotspots.append((confirmRect, "btn_confirm_welcome", lambda _e=None: self._handleConfirmOrStart()))
        elif phase == "HOMING_WAIT":
            hotspots.append(((0, int(h * 0.85), w, h), "btn_confirm_briefing", lambda _e=None: self._handleConfirmOrStart()))
        elif phase == "EMERGENCY_STOP" and btnResetRect is not None:
            hotspots.append((btnResetRect, "btn_estop_clear", lambda _e=None: self._onClearEmergency()))

        self._activeHotspots = [(rect, cb) for rect, _tag, cb in hotspots]

        presented = False
        if self._layeredSurface is not None:
            presented = self._layeredSurface.presentFullFrame(ox, oy, w, h, frame)

        if not presented:
            c.delete("all")
            self._photoRefs.clear()
            photo = ImageTk.PhotoImage(frame.convert("RGB"))
            self._photoRefs.append(photo)
            c.create_image(0, 0, anchor="nw", image=photo)
            for rect, tag, cb in hotspots:
                self._bindHotspot(c, rect, tag, cb)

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
        """Blits the enabled transparent HUD pods cleanly over borderless-windowed F1 24."""
        c = self._canvas
        if c is None:
            return
        w, h = self._lastSize
        ox, oy = self._lastOrigin
        self._activeHotspots.clear()
        pods = self._renderer.renderHudPods(w, h, publicState, engineSnap)

        if self._layeredSurface is not None and self._layeredSurface.presentHudPods(ox, oy, w, h, pods):
            return

        c.delete("all")
        self._photoRefs.clear()
        c.create_rectangle(0, 0, w, h, fill=CHROMA_BG, outline="")
        for px, py, podRgba in pods:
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


class OverlayThreadRunner:
    """Hosts InGameMiniOverlay on an isolated background Tk thread when launched from headless hubs."""

    def __init__(self, webServer: Any = None, sessionEngine: Any = None):
        self._webServer     = webServer
        self._sessionEngine = sessionEngine
        self._thread: Optional[Any] = None
        self._root: Optional[tk.Tk] = None
        self._overlay: Optional[InGameMiniOverlay] = None
        self._running = False

    @property
    def isVisible(self) -> bool:
        """Returns True while the Win32 layered overlay host thread is active."""
        return bool(self._running and self._thread is not None and self._thread.is_alive())

    def show(self) -> bool:
        """Starts the background overlay loop if not already running."""
        if self.isVisible:
            return True

        import threading

        readyEvt = threading.Event()
        self._running = True

        def _worker() -> None:
            try:
                enablePerMonitorDpiAwareness()
                root = tk.Tk()
                root.withdraw()
                self._root = root
                self._overlay = InGameMiniOverlay(
                    root,
                    self._webServer,
                    sessionEngine=self._sessionEngine,
                )
                self._overlay.show()
                readyEvt.set()

                def _checkStop() -> None:
                    if not self._running:
                        if self._overlay is not None:
                            self._overlay.destroy()
                            self._overlay = None
                        try:
                            root.destroy()
                        except tk.TclError:
                            pass
                        return
                    root.after(100, _checkStop)

                root.after(100, _checkStop)
                root.mainloop()
            except Exception:
                readyEvt.set()
            finally:
                self._running = False
                self._root    = None
                self._overlay = None

        self._thread = threading.Thread(target=_worker, daemon=True)
        self._thread.start()
        readyEvt.wait(timeout=2.0)
        return self.isVisible

    def hide(self) -> None:
        """Signals the background overlay host thread to close and clean up."""
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None

    def toggle(self) -> bool:
        """Toggles Win32 HUD/Modal overlay visibility and returns the new state."""
        if self.isVisible:
            self.hide()
            return False
        return self.show()

    def refreshFromState(self, publicState: Dict[str, Any]) -> None:
        """Accepts external state pushes safely (overlay polls internally at 40 Hz)."""
        _ = publicState

    def destroy(self) -> None:
        """Stops and releases the overlay thread."""
        self.hide()


SimExperienceOverlay = InGameMiniOverlay
