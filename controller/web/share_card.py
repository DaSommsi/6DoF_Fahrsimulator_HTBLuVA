"""
Generates 9:16 (1080x1920) vertical PNG result cards for Instagram Stories & WhatsApp Share.
"""

from datetime import datetime
import io
import os
from typing import Any, Dict, Optional

from PIL import Image, ImageDraw, ImageFont

from controller.web.models import ORG_NAME, SYSTEM_NAME, SYSTEM_SUBTITLE
from controller.web.qr_generator import generateQrImage


def _loadFont(preferredPaths: list, size: int) -> ImageFont.FreeTypeFont:
    """Loads the first available TrueType font from Windows/Linux font paths with safe fallback."""
    for fontPath in preferredPaths:
        if os.path.exists(fontPath):
            try:
                return ImageFont.truetype(fontPath, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


class ShareCardGenerator:
    """Renders crisp 1080x1920 racing telemetry summary PNG cards via Pillow."""

    WIDTH  = 1080
    HEIGHT = 1920

    COLOR_BG        = (248, 250, 252)  # #f8fafc
    COLOR_HEADER    = (15, 23, 42)     # #0f172a
    COLOR_CARD      = (255, 255, 255)  # #ffffff
    COLOR_BORDER    = (203, 213, 225)  # #cbd5e1
    COLOR_ACCENT    = (2, 132, 199)    # #0284c7
    COLOR_GREEN     = (22, 163, 74)    # #16a34a
    COLOR_TEXT      = (15, 23, 42)
    COLOR_MUTED     = (71, 85, 105)
    COLOR_WHITE     = (255, 255, 255)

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
    def renderShareCardPng(cls, ticketPayload: Dict[str, Any], publicBaseUrl: str = "") -> bytes:
        """Builds a 1080x1920 PNG summary graphic for a completed visitor session."""
        img  = Image.new("RGB", (cls.WIDTH, cls.HEIGHT), cls.COLOR_BG)
        draw = ImageDraw.Draw(img)

        fBrand   = _loadFont(cls._SANS_BOLD_PATHS, 64)
        fSub     = _loadFont(cls._SANS_REG_PATHS, 28)
        fTag     = _loadFont(cls._SANS_BOLD_PATHS, 26)
        fDriver  = _loadFont(cls._SANS_BOLD_PATHS, 72)
        fLapHero = _loadFont(cls._MONO_BOLD_PATHS, 128)
        fRankBig = _loadFont(cls._MONO_BOLD_PATHS, 68)
        fLabel   = _loadFont(cls._SANS_BOLD_PATHS, 24)
        fBody    = _loadFont(cls._SANS_REG_PATHS, 32)
        fMonoSm  = _loadFont(cls._MONO_BOLD_PATHS, 28)

        # Top Branding Banner
        draw.rectangle([0, 0, cls.WIDTH, 320], fill=cls.COLOR_HEADER)
        draw.rectangle([0, 310, cls.WIDTH, 324], fill=cls.COLOR_ACCENT)

        draw.text((72, 64), SYSTEM_NAME, font=fBrand, fill=cls.COLOR_WHITE)
        draw.text((72, 146), f"{SYSTEM_SUBTITLE}  ·  {ORG_NAME}", font=fSub, fill=(148, 163, 184))

        dateStr = datetime.fromtimestamp(
            ticketPayload.get("completedAt") or ticketPayload.get("createdAt") or datetime.now().timestamp()
        ).strftime("%d.%m.%Y")
        draw.text((72, 218), f"SESSION RESULT  ·  {dateStr}", font=fTag, fill=cls.COLOR_ACCENT)

        # Driver & Track Card
        cls._drawCardBox(draw, 64, 380, cls.WIDTH - 64, 700)
        ticketNum = ticketPayload.get("ticketNumber", 0)
        nickname  = str(ticketPayload.get("nickname", "Driver"))
        preset    = str(ticketPayload.get("experiencePreset", "Standard"))
        trackName = str(ticketPayload.get("trackName", "Red Bull Ring"))

        draw.text((104, 412), f"FAHRER · TICKET #{ticketNum:03d}", font=fLabel, fill=cls.COLOR_MUTED)
        draw.text((104, 452), nickname, font=fDriver, fill=cls.COLOR_TEXT)
        draw.text((104, 560), f"STRECKE: {trackName}", font=fBody, fill=cls.COLOR_TEXT)
        draw.text((104, 616), f"MODUS:   {preset}", font=fBody, fill=cls.COLOR_ACCENT)

        # Best Lap Time Hero Card
        cls._drawCardBox(draw, 64, 740, cls.WIDTH - 64, 1060, borderColor=cls.COLOR_ACCENT, borderWidth=4)
        draw.text((104, 774), "SCHNELLSTE RUNDENZEIT", font=fLabel, fill=cls.COLOR_ACCENT)
        lapText = str(ticketPayload.get("bestLapFormatted") or "--:--.---")
        if not ticketPayload.get("bestLapMs"):
            lapText = "SESSION OK"
        draw.text((104, 838), lapText, font=fLapHero, fill=cls.COLOR_TEXT)

        # Two-Column Ranking Cards
        dailyRank   = ticketPayload.get("dailyRank")
        dailyTotal  = ticketPayload.get("dailyTotal") or 0
        allRank     = ticketPayload.get("allTimeRank")
        allTotal    = ticketPayload.get("allTimeTotal") or 0

        midX = cls.WIDTH // 2
        cls._drawCardBox(draw, 64, 1100, midX - 20, 1410)
        draw.text((104, 1134), "TAGES-RANKING", font=fLabel, fill=cls.COLOR_MUTED)
        dailyStr = f"#{dailyRank} / {dailyTotal}" if dailyRank else "--"
        draw.text((104, 1192), dailyStr, font=fRankBig, fill=cls.COLOR_GREEN if dailyRank else cls.COLOR_MUTED)
        draw.text((104, 1300), "Heute auf dieser Strecke", font=fSub, fill=cls.COLOR_MUTED)

        cls._drawCardBox(draw, midX + 20, 1100, cls.WIDTH - 64, 1410)
        draw.text((midX + 60, 1134), "ALL-TIME RANKING", font=fLabel, fill=cls.COLOR_MUTED)
        allStr = f"#{allRank} / {allTotal}" if allRank else "--"
        draw.text((midX + 60, 1192), allStr, font=fRankBig, fill=cls.COLOR_ACCENT if allRank else cls.COLOR_MUTED)
        draw.text((midX + 60, 1300), "Gesamte Bestenliste", font=fSub, fill=cls.COLOR_MUTED)

        # Bottom QR Footer Card
        draw.rectangle([0, 1520, cls.WIDTH, cls.HEIGHT], fill=cls.COLOR_HEADER)
        checkinUrl = f"{publicBaseUrl.rstrip('/')}/checkin" if publicBaseUrl else "HEXADRIVE 6DoF"
        qrImg      = generateQrImage(checkinUrl, boxSize=7, border=2)
        qrImg      = qrImg.resize((260, 260), Image.Resampling.NEAREST)
        img.paste(qrImg, (72, 1590))

        draw.text((376, 1620), "SELBST FAHREN IM 6DoF COCKPIT!", font=fTag, fill=cls.COLOR_WHITE)
        draw.text((376, 1672), "QR-Code scannen & direkt in die", font=fSub, fill=(203, 213, 225))
        draw.text((376, 1712), "virtuelle Warteschlange einreihen.", font=fSub, fill=(203, 213, 225))
        draw.text((376, 1785), f"Powered by {SYSTEM_NAME} · {ORG_NAME}", font=fMonoSm, fill=cls.COLOR_ACCENT)

        outBuf = io.BytesIO()
        img.save(outBuf, format="PNG", optimize=True)
        return outBuf.getvalue()

    @classmethod
    def _drawCardBox(
        cls,
        draw: ImageDraw.ImageDraw,
        x0: int,
        y0: int,
        x1: int,
        y1: int,
        borderColor: Optional[tuple] = None,
        borderWidth: int = 2,
    ) -> None:
        """Draws a clean flat bordered white card onto the canvas."""
        draw.rectangle(
            [x0, y0, x1, y1],
            fill=cls.COLOR_CARD,
            outline=borderColor or cls.COLOR_BORDER,
            width=borderWidth,
        )
