@echo off
setlocal enabledelayedexpansion

REM ============================================================================
REM HEXADRIVE 6DoF Fahrsimulator - Automatische Installation (Windows)
REM ============================================================================

cd /d "%~dp0"

set "NO_PAUSE=0"
if /i "%~1"=="--no-pause" set "NO_PAUSE=1"

echo.
echo ============================================================================
echo   HEXADRIVE 6DoF Fahrsimulator - Setup und Installation
echo ============================================================================
echo.

REM 1. Python 3.10+ suchen (python oder py -3)
set "PY_CMD="
where python >nul 2>&1
if %errorlevel%==0 (
    python -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>&1
    if !errorlevel!==0 set "PY_CMD=python"
)

if not defined PY_CMD (
    where py >nul 2>&1
    if !errorlevel!==0 (
        py -3 -c "import sys; raise SystemExit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>&1
        if !errorlevel!==0 set "PY_CMD=py -3"
    )
)

if not defined PY_CMD (
    echo [FEHLER] Python 3.10 oder neuer wurde nicht gefunden!
    echo          Bitte Python 3.11+ installieren und "Add Python to PATH" aktivieren:
    echo          https://www.python.org/downloads/
    goto :fail
)

for /f "delims=" %%v in ('%PY_CMD% --version') do echo [OK] Gefunden: %%v

REM 2. Virtuelle Umgebung (.venv) erstellen falls nicht vorhanden
if not exist ".venv\Scripts\python.exe" (
    echo [..] Erstelle virtuelle Umgebung in .venv ...
    %PY_CMD% -m venv .venv
    if !errorlevel! neq 0 (
        echo [FEHLER] Konnte .venv nicht erstellen.
        goto :fail
    )
    echo [OK] Virtuelle Umgebung erstellt.
) else (
    echo [OK] Virtuelle Umgebung .venv bereits vorhanden.
)

set "VENV_PY=.venv\Scripts\python.exe"

REM 3. pip aktualisieren & requirements.txt installieren
echo [..] Aktualisiere pip ...
"%VENV_PY%" -m pip install --upgrade pip --quiet
if %errorlevel% neq 0 (
    echo [WARNUNG] pip-Upgrade fehlgeschlagen, fahre fort ...
)

echo [..] Installiere Abhaengigkeiten aus requirements.txt ...
"%VENV_PY%" -m pip install -r requirements.txt
if %errorlevel% neq 0 (
    echo [FEHLER] Installation der Python-Pakete fehlgeschlagen!
    goto :fail
)

REM 4. Import-Check der wichtigsten Pakete
echo [..] Pruefe installierte Pakete ...
"%VENV_PY%" -c "import fastapi, uvicorn, jinja2, pydantic, numpy, PIL, serial, reportlab, httpx, pytest; print('[OK] Alle Python-Abhaengigkeiten einsatzbereit.')"
if %errorlevel% neq 0 (
    echo [FEHLER] Paket-Verifikation fehlgeschlagen!
    goto :fail
)

REM 5. Optionaler Check: Ngrok
where ngrok >nul 2>&1
if %errorlevel%==0 (
    echo [OK] Optional: Ngrok CLI gefunden.
) else (
    echo [INFO] Optional: Ngrok CLI nicht gefunden - fuer Smartphone-QR-Check-in.
    echo        Installation bei Bedarf: winget install Ngrok.Ngrok
)

echo.
echo ============================================================================
echo   Installation erfolgreich abgeschlossen!
echo ============================================================================
echo.
echo   Starten mit:
echo     .venv\Scripts\python.exe main_controller.py
echo.
echo   Oder im Terminal nach Aktivierung:
echo     .\.venv\Scripts\Activate.ps1
echo     python main_controller.py
echo.
if "%NO_PAUSE%"=="0" pause
exit /b 0

:fail
echo.
echo [ABBRUCH] Installation mit Fehlern beendet.
if "%NO_PAUSE%"=="0" pause
exit /b 1
