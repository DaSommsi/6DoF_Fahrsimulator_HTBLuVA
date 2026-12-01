#!/usr/bin/env bash
set -euo pipefail

# ============================================================================
# HEXADRIVE 6DoF Fahrsimulator - Automatische Installation (Linux / macOS)
# ============================================================================

cd "$(dirname "$0")"

echo ""
echo "============================================================================"
echo "  HEXADRIVE 6DoF Fahrsimulator - Setup & Installation"
echo "============================================================================"
echo ""

PY_CMD=""
for candidate in python3 python; do
    if command -v "$candidate" >/dev/null 2>&1; then
        if "$candidate" -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)" >/dev/null 2>&1; then
            PY_CMD="$candidate"
            break
        fi
    fi
done

if [ -z "$PY_CMD" ]; then
    echo "[FEHLER] Python 3.10 oder neuer wurde nicht gefunden!"
    exit 1
fi

echo "[OK] Gefunden: $($PY_CMD --version)"

if [ ! -x ".venv/bin/python" ]; then
    echo "[..] Erstelle virtuelle Umgebung in .venv ..."
    "$PY_CMD" -m venv .venv
    echo "[OK] Virtuelle Umgebung erstellt."
else
    echo "[OK] Virtuelle Umgebung .venv bereits vorhanden."
fi

VENV_PY=".venv/bin/python"

echo "[..] Aktualisiere pip ..."
"$VENV_PY" -m pip install --upgrade pip --quiet || true

echo "[..] Installiere Abhaengigkeiten aus requirements.txt ..."
"$VENV_PY" -m pip install -r requirements.txt

echo "[..] Pruefe installierte Pakete ..."
"$VENV_PY" -c "import fastapi, uvicorn, jinja2, pydantic, numpy, PIL, serial, reportlab, httpx, pytest; print('[OK] Alle Python-Abhaengigkeiten einsatzbereit.')"

if command -v ngrok >/dev/null 2>&1; then
    echo "[OK] Optional: Ngrok CLI gefunden."
else
    echo "[INFO] Optional: Ngrok CLI nicht gefunden (fuer Smartphone-QR-Check-in)."
fi

echo ""
echo "============================================================================"
echo "  Installation erfolgreich abgeschlossen!"
echo "============================================================================"
echo ""
echo "  Starten mit:"
echo "    source .venv/bin/activate"
echo "    python main_controller.py --mode web-only"
echo ""
