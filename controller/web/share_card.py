"""
Generates 9:16 (1080x1920) Holo-Glass motorsport telemetry PNG result cards for Stories & Share.
"""

from datetime import datetime
import io
import math
import os
from typing import Any, Dict, List, Optional, Tuple

from PIL import Image, ImageDraw, ImageFilter, ImageFont

from controller.web.models import ORG_NAME, SYSTEM_NAME, SYSTEM_SUBTITLE
from controller.web.qr_generator import generateQrImage


def _loadFont(preferredPaths: List[str], size: int) -> ImageFont.FreeTypeFont:
    """Loads the first available TrueType font from Windows/Linux font paths with safe fallback."""
    for fontPath in preferredPaths:
        if os.path.exists(fontPath):
            try:
                return ImageFont.truetype(fontPath, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


class ShareCardGenerator:
    """Renders 1080x1920 Holo-Glass motorsport telemetry summary PNG cards via Pillow."""

    WIDTH  = 1080
    HEIGHT = 1920

    COLOR_BG_BASE = (5, 7, 16, 255)
    COLOR_TEXT    = (248, 250, 252, 255)
    COLOR_MUTED   = (148, 163, 184, 255)
    COLOR_OK      = (0, 230, 138, 255)
    COLOR_WARN    = (245, 158, 11, 255)

    THEME_PALETTES: Dict[str, Tuple[Tuple[int, int, int], Tuple[int, int, int]]] = {
        "":                 ((168, 85, 247), (56, 189, 248)),
        "theme-oled":       ((0, 229, 255),  (16, 185, 129)),
        "theme-racing-red": ((255, 42, 42),  (249, 115, 22)),
        "theme-nordic-ice": ((56, 189, 248), (129, 140, 248)),
        "theme-esport-neon":((217, 70, 239), (0, 229, 255)),
        "theme-industrial": ((251, 191, 36), (148, 163, 184)),
        "theme-moza":       ((249, 115, 22), (250, 204, 21)),
        "theme-light-auto": ((220, 38, 38),  (59, 130, 246)),
    }

    _SANS_BOLD_PATHS = [
        "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/arialbd.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ]
    _SANS_REG_PATHS = [
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    _MONO_BOLD_PATHS = [
        "C:/Windows/Fonts/consolab.ttf",
        "C:/Windows/Fonts/courbd.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",
    ]

    @classmethod
    def renderShareCardPng(
        cls,
        ticketPayload: Dict[str, Any],
        publicBaseUrl: str = "",
        webTheme: str = "",
    ) -> bytes:
        """Builds a themed 1080x1920 Holo-Glass PNG telemetry card for a completed drive."""
        brandRgb, secRgb = cls.THEME_PALETTES.get(webTheme, cls.THEME_PALETTES[""])
        brandRgba        = (*brandRgb, 255)
        isLight          = (webTheme == "theme-light-auto")

        canvas = cls._buildAmbientBackground(brandRgb, secRgb, isLight=isLight)
        draw   = ImageDraw.Draw(canvas, "RGBA")

        txtMain  = (15, 23, 42, 255) if isLight else cls.COLOR_TEXT
        txtMuted = (71, 85, 105, 255) if isLight else cls.COLOR_MUTED
        cardFill = (255, 255, 255, 214) if isLight else (16, 20, 36, 192)
        cardEdge = (15, 23, 42, 40) if isLight else (255, 255, 255, 38)

        fBrand   = _loadFont(cls._SANS_BOLD_PATHS, 58)
        fSub     = _loadFont(cls._SANS_REG_PATHS, 26)
        fTag     = _loadFont(cls._SANS_BOLD_PATHS, 23)
        fDriver  = _loadFont(cls._SANS_BOLD_PATHS, 66)
        fLapHero = _loadFont(cls._MONO_BOLD_PATHS, 132)
        fRankBig = _loadFont(cls._MONO_BOLD_PATHS, 68)
        fMeta    = _loadFont(cls._SANS_BOLD_PATHS, 32)
        fMonoSm  = _loadFont(cls._MONO_BOLD_PATHS, 25)

        cls._drawHeaderBand(canvas, draw, ticketPayload, brandRgba, txtMain, txtMuted, fBrand, fSub, fTag)
        cls._drawHeroLapPod(canvas, draw, ticketPayload, brandRgb, brandRgba, txtMain, cardFill, fTag, fLapHero)
        cls._drawDriverPod(draw, ticketPayload, brandRgba, txtMain, txtMuted, cardFill, cardEdge, fTag, fDriver, fMeta)
        cls._drawRankingPods(draw, ticketPayload, brandRgba, txtMuted, cardFill, cardEdge, fTag, fRankBig, fSub)
        cls._drawQrFooterPod(canvas, draw, publicBaseUrl, brandRgba, txtMain, txtMuted, cardFill, cardEdge, fMeta, fSub, fMonoSm)

        rgbImg = canvas.convert("RGB")
        outBuf = io.BytesIO()
        rgbImg.save(outBuf, format="PNG", optimize=True)
        return outBuf.getvalue()

    @classmethod
    def _buildAmbientBackground(
        cls,
        brandRgb: Tuple[int, int, int],
        secRgb: Tuple[int, int, int],
        isLight: bool = False,
    ) -> Image.Image:
        """Creates the atmospheric radial glow backdrop with subtle motorsport grid lines."""
        baseCol = (232, 238, 246, 255) if isLight else cls.COLOR_BG_BASE
        img     = Image.new("RGBA", (cls.WIDTH, cls.HEIGHT), baseCol)

        glowLayer = Image.new("RGBA", (cls.WIDTH, cls.HEIGHT), (0, 0, 0, 0))
        gDraw     = ImageDraw.Draw(glowLayer, "RGBA")
        alpha1    = 75 if isLight else 105
        alpha2    = 55 if isLight else 80
        gDraw.ellipse([-220, -180, 820, 860], fill=(*brandRgb, alpha1))
        gDraw.ellipse([360, 820, 1360, 1820], fill=(*secRgb, alpha2))
        gDraw.ellipse([-180, 1280, 680, 2120], fill=(*brandRgb, alpha2))
        glowLayer = glowLayer.filter(ImageFilter.GaussianBlur(radius=140))
        img       = Image.alpha_composite(img, glowLayer)

        gridOverlay = Image.new("RGBA", (cls.WIDTH, cls.HEIGHT), (0, 0, 0, 0))
        gridDraw    = ImageDraw.Draw(gridOverlay, "RGBA")
        lineCol     = (15, 23, 42, 10) if isLight else (255, 255, 255, 9)
        for x in range(0, cls.WIDTH, 72):
            gridDraw.line([(x, 0), (x, cls.HEIGHT)], fill=lineCol, width=1)
        for y in range(0, cls.HEIGHT, 72):
            gridDraw.line([(0, y), (cls.WIDTH, y)], fill=lineCol, width=1)

        # Crisp diagonal speed accents in upper backdrop
        accentLine = (*brandRgb, 28)
        for offset in (0, 26, 52):
            gridDraw.line([(720 + offset, 0), (1080, 360 - offset)], fill=accentLine, width=2)

        return Image.alpha_composite(img, gridOverlay)

    @classmethod
    def _drawHeaderBand(
        cls,
        canvas: Image.Image,
        draw: ImageDraw.ImageDraw,
        ticketPayload: Dict[str, Any],
        brandRgba: Tuple[int, int, int, int],
        txtMain: Tuple[int, int, int, int],
        txtMuted: Tuple[int, int, int, int],
        fBrand: ImageFont.FreeTypeFont,
        fSub: ImageFont.FreeTypeFont,
        fTag: ImageFont.FreeTypeFont,
    ) -> None:
        """Draws the concentric 6DoF hexagon emblem, brand title, and official telemetry badge."""
        cls._drawHexagonEmblem(draw, 118, 128, 52, brandRgba)
        draw.text((200, 74), SYSTEM_NAME, font=fBrand, fill=txtMain)
        draw.text((200, 146), f"{SYSTEM_SUBTITLE} · {ORG_NAME}", font=fSub, fill=txtMuted)

        dateStr = datetime.fromtimestamp(
            ticketPayload.get("completedAt") or ticketPayload.get("createdAt") or datetime.now().timestamp()
        ).strftime("%d.%m.%Y")
        badgeText = f"OFFICIAL TELEMETRY  ·  {dateStr}"
        placement = ticketPayload.get("tournamentPlacement")
        if placement in (1, 2, 3):
            medalMap = {1: "GOLD · CHAMPION #1", 2: "SILBER · PLATZ #2", 3: "BRONZE · PLATZ #3"}
            badgeText = f"TURNIER PODIUM · {medalMap[placement]}"
        draw.rounded_rectangle([64, 232, 680, 290], radius=29, fill=(*brandRgba[:3], 34), outline=brandRgba, width=2)
        draw.text((92, 247), badgeText, font=fTag, fill=txtMain)

    @staticmethod
    def _drawHexagonEmblem(
        draw: ImageDraw.ImageDraw,
        cx: int,
        cy: int,
        radius: int,
        brandRgba: Tuple[int, int, int, int],
    ) -> None:
        """Renders the geometric double-hexagon emblem matching the HEXADRIVE sidebar logo."""
        outerPts = [
            (
                cx + radius * math.cos(math.radians(60 * i - 90)),
                cy + radius * math.sin(math.radians(60 * i - 90)),
            )
            for i in range(6)
        ]
        innerRadius = radius * 0.56
        innerPts = [
            (
                cx + innerRadius * math.cos(math.radians(60 * i - 90)),
                cy + innerRadius * math.sin(math.radians(60 * i - 90)),
            )
            for i in range(6)
        ]
        draw.polygon(outerPts, fill=(*brandRgba[:3], 36), outline=brandRgba, width=5)
        draw.polygon(innerPts, outline=(255, 255, 255, 210), width=3)

    @classmethod
    def _drawHeroLapPod(
        cls,
        canvas: Image.Image,
        draw: ImageDraw.ImageDraw,
        ticketPayload: Dict[str, Any],
        brandRgb: Tuple[int, int, int],
        brandRgba: Tuple[int, int, int, int],
        txtMain: Tuple[int, int, int, int],
        cardFill: Tuple[int, int, int, int],
        fTag: ImageFont.FreeTypeFont,
        fLapHero: ImageFont.FreeTypeFont,
    ) -> None:
        """Draws the centerpiece fastest lap glass card with F1-style LED shift lights."""
        x0, y0, x1, y1 = 64, 338, cls.WIDTH - 64, 756
        draw.rounded_rectangle([x0, y0, x1, y1], radius=36, fill=cardFill, outline=brandRgba, width=3)

        # 15-LED motorsport shift-light strip across top of hero card
        ledCount   = 15
        ledStartX  = x0 + 52
        ledGap     = 56
        ledY       = y0 + 38
        for idx in range(ledCount):
            if idx < 5:
                ledColor = cls.COLOR_OK
            elif idx < 10:
                ledColor = cls.COLOR_WARN
            else:
                ledColor = brandRgba
            lx = ledStartX + idx * ledGap
            draw.ellipse([lx, ledY, lx + 26, ledY + 26], fill=ledColor)

        # Accent corner HUD ticks
        draw.line([(x0 + 36, y1 - 36), (x0 + 96, y1 - 36)], fill=brandRgba, width=4)
        draw.line([(x1 - 96, y1 - 36), (x1 - 36, y1 - 36)], fill=brandRgba, width=4)

        draw.text((x0 + 52, y0 + 98), "SCHNELLSTE RUNDENZEIT · BEST LAP", font=fTag, fill=brandRgba)

        lapText = str(ticketPayload.get("bestLapFormatted") or "--:--.---")
        if not ticketPayload.get("bestLapMs"):
            lapText = "SESSION OK"
        draw.text((x0 + 52, y0 + 168), lapText, font=fLapHero, fill=txtMain)

    @classmethod
    def _drawDriverPod(
        cls,
        draw: ImageDraw.ImageDraw,
        ticketPayload: Dict[str, Any],
        brandRgba: Tuple[int, int, int, int],
        txtMain: Tuple[int, int, int, int],
        txtMuted: Tuple[int, int, int, int],
        cardFill: Tuple[int, int, int, int],
        cardEdge: Tuple[int, int, int, int],
        fTag: ImageFont.FreeTypeFont,
        fDriver: ImageFont.FreeTypeFont,
        fMeta: ImageFont.FreeTypeFont,
    ) -> None:
        """Draws the driver nickname, ticket badge, track, and active 6DoF preset pod."""
        x0, y0, x1, y1 = 64, 796, cls.WIDTH - 64, 1118
        draw.rounded_rectangle([x0, y0, x1, y1], radius=34, fill=cardFill, outline=cardEdge, width=2)

        ticketNum = ticketPayload.get("ticketNumber", 0)
        nickname  = cls._truncateText(str(ticketPayload.get("nickname", "Driver")), 19)
        preset    = cls._truncateText(str(ticketPayload.get("experiencePreset", "Standard")), 22)
        trackName = cls._truncateText(str(ticketPayload.get("trackName", "Red Bull Ring")), 26)

        draw.text((x0 + 48, y0 + 34), f"FAHRER · TICKET #{ticketNum:03d}", font=fTag, fill=txtMuted)
        draw.text((x0 + 48, y0 + 74), nickname, font=fDriver, fill=txtMain)

        # Horizontal frosted hairline separator
        draw.line([(x0 + 48, y0 + 178), (x1 - 48, y0 + 178)], fill=cardEdge, width=2)

        draw.text((x0 + 48, y0 + 200), "STRECKE / CIRCUIT", font=fTag, fill=txtMuted)
        draw.text((x0 + 48, y0 + 234), trackName, font=fMeta, fill=txtMain)

        midX = (x0 + x1) // 2 + 80
        draw.text((midX, y0 + 200), "6DoF PRESET", font=fTag, fill=txtMuted)
        draw.text((midX, y0 + 234), preset, font=fMeta, fill=brandRgba)

    @classmethod
    def _drawRankingPods(
        cls,
        draw: ImageDraw.ImageDraw,
        ticketPayload: Dict[str, Any],
        brandRgba: Tuple[int, int, int, int],
        txtMuted: Tuple[int, int, int, int],
        cardFill: Tuple[int, int, int, int],
        cardEdge: Tuple[int, int, int, int],
        fTag: ImageFont.FreeTypeFont,
        fRankBig: ImageFont.FreeTypeFont,
        fSub: ImageFont.FreeTypeFont,
    ) -> None:
        """Draws two side-by-side glass pods for Daily Ranking and All-Time Track Ranking."""
        dailyRank  = ticketPayload.get("dailyRank")
        dailyTotal = ticketPayload.get("dailyTotal") or 0
        allRank    = ticketPayload.get("allTimeRank")
        allTotal   = ticketPayload.get("allTimeTotal") or 0

        midX = cls.WIDTH // 2
        y0, y1 = 1158, 1478

        draw.rounded_rectangle([64, y0, midX - 20, y1], radius=34, fill=cardFill, outline=cardEdge, width=2)
        draw.text((108, y0 + 36), "TAGES-RANKING", font=fTag, fill=txtMuted)
        dailyStr = f"#{dailyRank} / {dailyTotal}" if dailyRank else "--"
        draw.text((108, y0 + 96), dailyStr, font=fRankBig, fill=cls.COLOR_OK if dailyRank else txtMuted)
        draw.text((108, y0 + 208), "Heute auf dieser Strecke", font=fSub, fill=txtMuted)

        draw.rounded_rectangle([midX + 20, y0, cls.WIDTH - 64, y1], radius=34, fill=cardFill, outline=cardEdge, width=2)
        draw.text((midX + 64, y0 + 36), "ALL-TIME STRECKE", font=fTag, fill=txtMuted)
        allStr = f"#{allRank} / {allTotal}" if allRank else "--"
        draw.text((midX + 64, y0 + 96), allStr, font=fRankBig, fill=brandRgba if allRank else txtMuted)
        draw.text((midX + 64, y0 + 208), "Gesamte Bestenliste", font=fSub, fill=txtMuted)

    @classmethod
    def _drawQrFooterPod(
        cls,
        canvas: Image.Image,
        draw: ImageDraw.ImageDraw,
        publicBaseUrl: str,
        brandRgba: Tuple[int, int, int, int],
        txtMain: Tuple[int, int, int, int],
        txtMuted: Tuple[int, int, int, int],
        cardFill: Tuple[int, int, int, int],
        cardEdge: Tuple[int, int, int, int],
        fMeta: ImageFont.FreeTypeFont,
        fSub: ImageFont.FreeTypeFont,
        fMonoSm: ImageFont.FreeTypeFont,
    ) -> None:
        """Draws the bottom glass footer card with crisp white-framed QR pass."""
        x0, y0, x1, y1 = 64, 1520, cls.WIDTH - 64, 1854
        draw.rounded_rectangle([x0, y0, x1, y1], radius=36, fill=cardFill, outline=cardEdge, width=2)

        checkinUrl = f"{publicBaseUrl.rstrip('/')}/checkin" if publicBaseUrl else "HEXADRIVE 6DoF"
        qrImg      = generateQrImage(checkinUrl, boxSize=7, border=2).resize((236, 236), Image.Resampling.NEAREST).convert("RGBA")

        # Pure white QR tile inside the rounded footer card for effortless scanning
        draw.rounded_rectangle([x0 + 36, y0 + 36, x0 + 300, y0 + 300], radius=22, fill=(255, 255, 255, 255))
        canvas.paste(qrImg, (x0 + 50, y0 + 50))

        textX = x0 + 336
        draw.text((textX, y0 + 52), "BEAT THIS LAP TIME!", font=fMeta, fill=txtMain)
        draw.text((textX, y0 + 108), "QR-Code scannen & direkt am", font=fSub, fill=txtMuted)
        draw.text((textX, y0 + 146), "6DoF Fahrsimulator einreihen.", font=fSub, fill=txtMuted)
        draw.text((textX, y0 + 224), f"Powered by {SYSTEM_NAME} · {ORG_NAME}", font=fMonoSm, fill=brandRgba)

    @staticmethod
    def _truncateText(text: str, maxLen: int) -> str:
        """Shortens display strings safely with ellipsis to prevent card boundary overflow."""
        clean = text.strip()
        if len(clean) <= maxLen:
            return clean
        return f"{clean[:maxLen - 1].rstrip()}…"
