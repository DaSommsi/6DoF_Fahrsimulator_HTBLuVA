"""
Offline QR code renderer and local Ngrok tunnel detector for HEXADRIVE.
Uses ReportLab's battle-tested ISO/IEC 18004 QR encoder and Pillow for crisp PNG output.
"""

import io
import json
from typing import Optional, Tuple
import urllib.error
import urllib.request

from PIL import Image, ImageDraw
from reportlab.graphics.barcode import qr


def generateQrImage(
    dataText: str,
    boxSize: int = 10,
    border: int = 3,
    darkColor: Tuple[int, int, int] = (15, 23, 42),
    lightColor: Tuple[int, int, int] = (255, 255, 255),
) -> Image.Image:
    """Renders an ISO-compliant QR code matrix as a sharp Pillow RGB image."""
    widget = qr.QrCodeWidget(dataText or "http://127.0.0.1:8000/checkin", barLevel="M")
    widget.qr.make()

    modules     = widget.qr.modules
    moduleCount = widget.qr.getModuleCount()
    imgSize     = (moduleCount + 2 * border) * boxSize

    image = Image.new("RGB", (imgSize, imgSize), lightColor)
    draw  = ImageDraw.Draw(image)

    for rowIdx, rowData in enumerate(modules):
        for colIdx, isDark in enumerate(rowData):
            if isDark:
                x0 = (colIdx + border) * boxSize
                y0 = (rowIdx + border) * boxSize
                x1 = x0 + boxSize - 1
                y1 = y0 + boxSize - 1
                draw.rectangle([x0, y0, x1, y1], fill=darkColor)

    return image


def generateQrPngBytes(
    dataText: str,
    boxSize: int = 10,
    border: int = 3,
) -> bytes:
    """Encodes a crisp offline QR code directly into PNG bytes for HTTP streaming."""
    image  = generateQrImage(dataText=dataText, boxSize=boxSize, border=border)
    buffer = io.BytesIO()
    image.save(buffer, format="PNG", optimize=True)
    return buffer.getvalue()


def detectNgrokPublicUrl(localPort: int = 8000) -> Optional[str]:
    """Queries local Ngrok daemon API (port 4040) to auto-detect the active HTTPS tunnel URL."""
    apiUrl = "http://127.0.0.1:4040/api/tunnels"

    try:
        with urllib.request.urlopen(apiUrl, timeout=1.5) as response:
            payload = json.loads(response.read().decode("utf-8"))
    except (urllib.error.URLError, TimeoutError, OSError, ValueError):
        return None

    tunnels        = payload.get("tunnels", [])
    portSuffix     = f":{int(localPort)}"
    fallbackHttps  = None

    for tunnel in tunnels:
        publicUrl = str(tunnel.get("public_url", "")).strip()
        addr      = str(tunnel.get("config", {}).get("addr", "")).strip()
        if not publicUrl.startswith("https://"):
            continue
        if portSuffix in addr:
            return publicUrl.rstrip("/")
        if fallbackHttps is None:
            fallbackHttps = publicUrl.rstrip("/")

    return fallbackHttps
