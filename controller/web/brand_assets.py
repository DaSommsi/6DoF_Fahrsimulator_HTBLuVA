"""
Theme-adaptive precision SVG, PNG, Windows ICO, and Web App Manifest generators
for HEXADRIVE 6DoF branding across desktop window titlebar, taskbar, browser tabs,
and PWA app shell.
"""

from io import BytesIO
import math
from typing import Any, Dict, Tuple

from PIL import Image, ImageDraw

# Maps CSS theme names -> (bgHex, surfaceHex, brandHex, accentHex, textHex)
THEME_PALETTES: Dict[str, Tuple[str, str, str, str, str]] = {
    "": ("#090c1c", "#121628", "#a855f7", "#38bdf8", "#f8fafc"),
    "default": ("#090c1c", "#121628", "#a855f7", "#38bdf8", "#f8fafc"),
    "theme-oled": ("#03070b", "#0c1017", "#00e5ff", "#38bdf8", "#f8fafc"),
    "theme-racing-red": ("#120608", "#220e12", "#ff2a2a", "#f97316", "#f8fafc"),
    "theme-nordic-ice": ("#071022", "#0f182e", "#38bdf8", "#7dd3fc", "#f8fafc"),
    "theme-esport-neon": ("#110620", "#1c0c30", "#d946ef", "#a855f7", "#f8fafc"),
    "theme-industrial": ("#14120c", "#242118", "#fbbf24", "#f59e0b", "#f8fafc"),
    "theme-moza": ("#120d09", "#1e1711", "#f97316", "#fb923c", "#f8fafc"),
    "theme-light-auto": ("#f1f5f9", "#ffffff", "#dc2626", "#0f172a", "#0f172a"),
}


def getThemePalette(theme: str = "") -> Tuple[str, str, str, str, str]:
    """Returns (bgHex, surfaceHex, brandHex, accentHex, textHex) for a HEXADRIVE theme."""
    key = (theme or "").strip()
    return THEME_PALETTES.get(key, THEME_PALETTES[""])


def _hexToRgba(hexColor: str, alpha: int = 255) -> Tuple[int, int, int, int]:
    """Converts '#rrggbb' hex color into an RGBA tuple."""
    clean = hexColor.lstrip("#")
    if len(clean) != 6:
        return (168, 85, 247, alpha)
    return (int(clean[0:2], 16), int(clean[2:4], 16), int(clean[4:6], 16), alpha)


def renderHexaLogoSvg(theme: str = "") -> str:
    """Renders a precision 6DoF Stewart-platform crest SVG tuned to the active theme palette."""
    bgHex, surfaceHex, brandHex, accentHex, textHex = getThemePalette(theme)
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 128 128" fill="none">\n'
        f'  <defs>\n'
        f'    <linearGradient id="hdShield" x1="16" y1="8" x2="112" y2="120" gradientUnits="userSpaceOnUse">\n'
        f'      <stop offset="0%" stop-color="{surfaceHex}"/>\n'
        f'      <stop offset="100%" stop-color="{bgHex}"/>\n'
        f'    </linearGradient>\n'
        f'    <linearGradient id="hdBrand" x1="22" y1="18" x2="106" y2="110" gradientUnits="userSpaceOnUse">\n'
        f'      <stop offset="0%" stop-color="{brandHex}"/>\n'
        f'      <stop offset="100%" stop-color="{accentHex}"/>\n'
        f'    </linearGradient>\n'
        f'  </defs>\n'
        f'  <rect x="6" y="6" width="116" height="116" rx="28" fill="url(#hdShield)" stroke="url(#hdBrand)" stroke-width="4.5"/>\n'
        f'  <polygon points="64,18 104,41 104,87 64,110 24,87 24,41" fill="{bgHex}" fill-opacity="0.72" stroke="url(#hdBrand)" stroke-width="3.2" stroke-linejoin="round"/>\n'
        f'  <line x1="64" y1="18" x2="86" y2="51" stroke="{accentHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <line x1="104" y1="41" x2="86" y2="77" stroke="{brandHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <line x1="104" y1="87" x2="64" y2="90" stroke="{accentHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <line x1="64" y1="110" x2="42" y2="77" stroke="{brandHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <line x1="24" y1="87" x2="42" y2="51" stroke="{accentHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <line x1="24" y1="41" x2="64" y2="38" stroke="{brandHex}" stroke-width="3.2" stroke-linecap="round"/>\n'
        f'  <polygon points="64,38 86,51 86,77 64,90 42,77 42,51" fill="{brandHex}" fill-opacity="0.20" stroke="{textHex}" stroke-width="3" stroke-linejoin="round"/>\n'
        f'  <circle cx="64" cy="64" r="9.5" fill="url(#hdBrand)"/>\n'
        f'  <circle cx="64" cy="64" r="4" fill="{bgHex}"/>\n'
        f'</svg>\n'
    )


def _renderLogoImage(theme: str = "", size: int = 256) -> Image.Image:
    """Draws an anti-aliased supersampled PIL RGBA image of the HEXADRIVE 6DoF crest."""
    targetSize = max(16, min(512, int(size)))
    scale = 2 if targetSize <= 256 else 1
    canvasDim = targetSize * scale

    bgHex, surfaceHex, brandHex, accentHex, textHex = getThemePalette(theme)
    bgRgba = _hexToRgba(bgHex, 255)
    surfRgba = _hexToRgba(surfaceHex, 255)
    brandRgba = _hexToRgba(brandHex, 255)
    accentRgba = _hexToRgba(accentHex, 255)
    textRgba = _hexToRgba(textHex, 255)
    deckFill = _hexToRgba(brandHex, 58)

    img = Image.new("RGBA", (canvasDim, canvasDim), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img)

    pad = max(2, round(canvasDim * 0.045))
    radius = max(4, round(canvasDim * 0.22))
    borderW = max(1, round(canvasDim * 0.036))

    draw.rounded_rectangle(
        [pad, pad, canvasDim - pad - 1, canvasDim - pad - 1],
        radius=radius,
        fill=surfRgba,
        outline=brandRgba,
        width=borderW,
    )

    cx = canvasDim * 0.5
    cy = canvasDim * 0.5
    outerR = canvasDim * 0.365
    innerR = canvasDim * 0.205

    outerPts = []
    innerPts = []
    for k in range(6):
        ang = math.radians(-90 + k * 60)
        outerPts.append((cx + outerR * math.cos(ang), cy + outerR * math.sin(ang)))
        innerPts.append((cx + innerR * math.cos(ang), cy + innerR * math.sin(ang)))

    draw.polygon(outerPts, fill=bgRgba, outline=brandRgba, width=max(1, round(canvasDim * 0.026)))

    strutW = max(1, round(canvasDim * 0.026))
    for k in range(6):
        nextInner = innerPts[(k + 1) % 6]
        col = accentRgba if (k % 2 == 0) else brandRgba
        draw.line([outerPts[k], nextInner], fill=col, width=strutW)

    draw.polygon(innerPts, fill=deckFill, outline=textRgba, width=max(1, round(canvasDim * 0.024)))

    coreR = max(2.0, canvasDim * 0.075)
    draw.ellipse([cx - coreR, cy - coreR, cx + coreR, cy + coreR], fill=brandRgba)
    innerCoreR = max(1.0, canvasDim * 0.032)
    draw.ellipse([cx - innerCoreR, cy - innerCoreR, cx + innerCoreR, cy + innerCoreR], fill=bgRgba)

    if scale > 1:
        img = img.resize((targetSize, targetSize), Image.Resampling.LANCZOS)
    return img


def renderHexaLogoPngBytes(theme: str = "", size: int = 256) -> bytes:
    """Encodes a crisp transparent RGBA PNG badge in the active theme colors."""
    img = _renderLogoImage(theme=theme, size=size)
    buf = BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def renderHexaLogoIcoBytes(theme: str = "") -> bytes:
    """Encodes a multi-size Windows .ico container for taskbar and caption bar icons."""
    baseImg = _renderLogoImage(theme=theme, size=256)
    buf = BytesIO()
    baseImg.save(buf, format="ICO", sizes=[(16, 16), (32, 32), (48, 48), (64, 64), (256, 256)])
    return buf.getvalue()


def buildWebManifestDict(theme: str = "") -> Dict[str, Any]:
    """Generates theme-synchronized Web App Manifest JSON to color Chrome/Edge app titlebars."""
    bgHex, _surf, _brand, _acc, _txt = getThemePalette(theme)
    q = f"theme={theme}" if theme else "theme="
    return {
        "name": "HEXADRIVE 6DoF Control Hub",
        "short_name": "HEXADRIVE",
        "start_url": "/app",
        "scope": "/",
        "display": "standalone",
        "display_override": ["window-controls-overlay", "standalone"],
        "background_color": bgHex,
        "theme_color": bgHex,
        "icons": [
            {"src": f"/api/app/icon.png?{q}&size=192", "sizes": "192x192", "type": "image/png"},
            {"src": f"/api/app/icon.png?{q}&size=512", "sizes": "512x512", "type": "image/png"},
        ],
    }
