# HEXADRIVE – 6DoF Stewart Fahrsimulator & Messe-Leitsystem (HTBLuVA Salzburg)

**HEXADRIVE** ist das modulare Steuerungssystem für den sechsachsigen Bewegungs-Rennsimulator (**6DoF Stewart Motion System**) der **HTBLuVA Salzburg**.

Das Projekt verbindet Echtzeit-Telemetrie aus *F1 24* (inkl. inverser Stewart-Kinematik und Motion-Cueing), eine sichere ESP32-Echtzeitsteuerung, ein natives Desktop-Steuerzentrum mit Always-on-Top In-Game HUD sowie ein integriertes **Web Control Center** für **Besucher-Self-Check-in (QR-Code)**, **Smartphone Live-Ticker** und **2.-Monitor Stand-TV & Leaderboard**.

---

## Architektur & Kernkomponenten

```
+-----------------------------------------------------------------------------+
|                        Simulator-PC (HTBLuVA Salzburg)                      |
|                                                                             |
|  F1 24 (UDP Telemetry) ──► controller/games/f1_telemetry.py                 |
|                              │                                              |
|                              ▼                                              |
|                     controller/kinematics.py (6DoF -> 6 Motorwinkel [rad])  |
|                              │                                              |
|                              ▼  UART (115200 Baud, A<m1>..<m6>X)            |
|                        ESP32 + MCP23S17 SPI                                 |
|                 (6 Endschalter + GPIO-21 Hardware Not-Aus)                  |
|                                                                             |
|  Control Hub (Launcher)  : controller/gui/control_hub.py                      |
|  6DoF Motion Studio      : controller/gui/app_window.py (4-Tab Fenster)       |
|  Always-on-Top F1 HUD    : controller/gui/ingame_overlay.py                   |
|  Web Backend & WS Hub    : controller/web/server.py (FastAPI + SQLite WAL)    |
+-------------------------------┬─────────────────────────────────────────────+
                                │ HTTP / WebSockets (Port 8000 / Ngrok)
          ┌─────────────────────┼─────────────────────┐
          ▼                     ▼                     ▼
   Monitor 2 (Stand-TV)    Admin-Tablet        Besucher-Smartphone
       /tv (F11)          / (Control Center)   /checkin -> /ticket/<token>
```

* **HEXADRIVE Control Hub (Launcher):** `main_controller.py` startet standardmäßig den kompakten **Control Hub** (`HexaDriveControlHubApp`) mit Schnellleiste (ESP32 START/STOP, F1 24 UDP), 5 Live-Kacheln (inkl. Ngrok-Auto-Detect & QR-Vorschau) und dem integrierten FastAPI/WebSocket-Server (`HexaDriveWebServer`) auf Port `8000`.
* **6DoF Motion & Tuning Studio (`controller/gui/app_window.py`):** Öffnet das klassische 4-Tab-SimTools-Fenster bei Bedarf als eigenes Fenster über Kachel 1, sauber getrennt von der Messe-Warteschlange.
* **ESP32-Firmware (`src/`):** Deterministische Schrittmotor-Impulsgenerierung über MCP23S17 SPI-Port-Expander, 6 induktive Homing-Sensoren und höchstpriorer Interrupt-Not-Aus (`GPIO 21`).
* **HEXADRIVE Modul 1 (Messe & Warteschlange):**
  * **Vereinfachter QR-Check-in (`/checkin`):** Sofortfokus auf Name/Nickname (2–20 Zeichen, Wortfilter), einklappbare optionale Kontaktfelder (nur Admin sichtbar), ohne Profilauswahl beim Check-in sowie **eine einzige Pflicht-Checkbox** mit klickbaren Rechtstexten (In-Page-Modal + `/legal/dsgvo`, `/legal/haftung`, `/legal/teilnahme`; ab `100 cm`, kleiner/jünger mit Erziehungsberechtigten möglich).
  * **Smartphone Live-Ticker (`/ticket/<token>`):** Echtzeit-Position & Wartezeit per WebSocket, explizite Audio-/Vibrations-Freigabe, zweistufiger Aufruf-Alarm, Self-Service *Snooze (+3)* / *Storno* und automatische **9:16 Share-Card (PNG)** nach Fahrtende.
  * **Stand-TV Vollbild (`/tv`):** Optimiert für den 2. Monitor am Messestand mit aktivem Fahrer-Timer, nächstem Aufruf, Tages-/All-Time-Strecken-Leaderboard und offline generiertem QR-Code (inkl. Ngrok-Auto-Erkennung).
  * **In-Game Mini-Overlay:** Rahmenloses Always-on-Top-HUD direkt über *F1 24* mit 1-Klick-Steuerung (`Aufrufen`, `Start`, `Ende`).

---

## Schnellstart

```bash
# Standardstart: HEXADRIVE Control Hub (Launcher) + Web-Server (Port 8000)
python main_controller.py

# Nur Web-Backend & Stand-TV Server (Headless, z. B. für reinen Browserbetrieb)
python main_controller.py --mode web-only --web-port 8000

# Control Hub ohne Web-Server
python main_controller.py --no-web
```

Standard-Admin-PIN im Auslieferungszustand: **`2026`** (PBKDF2-HMAC-SHA256-Hash in SQLite gespeichert, änderbar im Tab *Settings, Strecken & DSGVO*).

---

## Projektstruktur

```plaintext
.
├── main_controller.py             # Zentraler Einstiegspunkt (Control Hub + Web-Server / CLI)
├── simulator_config.json          # Persistente Hardware-, Tuning- und Preset-Profile
├── src/                           # ESP32 Firmware (PlatformIO / C++)
├── controller/
│   ├── kinematics.py              # 6DoF Stewart-Plattform Inverskinematik & Motion-Cueing
│   ├── serial_client.py           # UART-Kommunikation & ESP32 Status-Parser
│   ├── profile_manager.py         # Preset- und Konfigurationsverwaltung (inkl. „Ferner Modus“)
│   ├── session_engine.py          # Vollautomatische Messe-State-Machine (Welcome/Homing/Race/End)
│   ├── input_macros.py            # Windows DirectInput/MOZA-Reader & Scan-Code F1-Makros
│   ├── wheelbase.py               # Modularer Wheelbase-FFB-Adapter (MOZA Racing Hook)
│   ├── games/
│   │   ├── f1_telemetry.py        # F1 23/24 Multi-Packet UDP Engine (Port 4123 + Mirror 4124)
│   │   └── f1_mock_sender.py      # Eingebauter 60 Hz Mock F1-24 UDP-Generator (Home-Test)
│   ├── gui/
│   │   ├── control_hub.py         # HEXADRIVE Control Hub (5-Kachel-Launcher + Live-QR)
│   │   ├── app_window.py          # Entkoppeltes 4-Tab 6DoF Motion & Tuning Studio
│   │   ├── platform_3d_view.py    # Live 3D Stewart-Plattform Visualisierung (Home-Test)
│   │   └── ingame_overlay.py      # Always-on-Top Motorsport Sim-Experience Overlay
│   └── web/
│       ├── server.py              # FastAPI App, REST-APIs & Session-Engine-Hooks
│       ├── database.py            # SQLite WAL DB, Warteschlangen- & Auth-Logik
│       ├── legal_texts.py         # Ausformulierte Rechtstexte (DSGVO, Haftung, Teilnahme)
│       ├── ws_hub.py              # WebSocket Broadcast Hub
│       ├── qr_generator.py        # Offline QR-Code Generator + Ngrok 4040 Detector
│       ├── share_card.py          # Pillow 1080x1920 9:16 Ergebnis-Share-Card
│       ├── templates/             # HTML-Ansichten (checkin, ticket, tv_fullscreen, control_center, legal)
│       └── static/                # CSS-Tokens & Styling (styles.css)
├── matlab/
│   └── hexadrive_3d_visualizer.m  # MATLAB 3D Live-Plattform Visualisierung (UDP Mirror Port 4124)
└── docs/                          # Vollständige deutsche Projektdokumentation
```

---

## Dokumentation

Alle Anleitungen und technischen Details befinden sich im Ordner [`docs/`](docs/README.md):

* [Systemübersicht (Einfach)](docs/01_System_Overview_Simple.md)
* [Code-Architektur im Detail](docs/02_Code_Architektur_Detail.md)
* [Benutzeranleitung Desktop-App](docs/03_Benutzeranleitung_App.md)
* [Entwickler- & Änderungshinweise](docs/04_Entwickler_Aenderungshinweise.md)
* [HEXADRIVE Messe- & Warteschlangensystem (Modul 1)](docs/05_Messe_Queue_System_HEXADRIVE.md)
* [Messe-Setup & Bedienungsanleitung](docs/06_Messe_Setup_und_Bedienungsanleitung.md)

---

## Automatisierte Tests & Security-Suite (`pytest`)

Die Test-Suite in `tests/` prüft das Check-in-UI-Backend, die Rechtstext-Seiten (`/legal/*`), dynamische Wartezeiten, Self-Service-Funktionen, Admin-PIN-Authentifizierung inkl. Brute-Force-Sperre (`429`), XSS-/Injection-Filter, DSGVO-Anonymisierung sowie Control-Hub- und Hardware-Schnittstellen vollständig isoliert gegen temporäre Test-Datenbanken.

### Ausführung

```powershell
# Einmalig (falls pytest noch nicht installiert ist)
python -m pip install pytest

# Vollständige Test-Suite ausführen
python -m pytest tests/ -v
```

---

## Home-Test Suite & F1 24 Laptop Live-Test (Port 4123)

1. **Ohne Hardware / ohne F1 24 testen (Home-Test Suite):**
   - `python main_controller.py` starten → in Kachel 1 **„3D Plattform-Visualisierung öffnen“** und in Kachel 4 **„Home-Test: Mock F1-24 Rennen Ein/Aus“** aktivieren.
   - Alternativ in MATLAB das Skript [`matlab/hexadrive_3d_visualizer.m`](matlab/hexadrive_3d_visualizer.m) ausführen (empfängt Echtzeit-Pose & Servo-Winkel auf UDP Mirror-Port **`4124`**).
2. **Echter F1 24 Laptop-Test:**
   - In *F1 24* unter *Einstellungen → Telemetrie-Einstellungen*: **UDP-Telemetrie = Ein**, **IP = `127.0.0.1`**, **Port = `4123`**, **Senderate = `60 Hz`**, **Format = `2024`** (oder `2023`), Anzeigemodus auf **Fenster ohne Rahmen (Borderless Windowed)** stellen.
   - Detaillierte Schritt-für-Schritt-Checkliste inklusive MOZA Schaltwippen-Mapping & „Ferner Modus“ siehe [`docs/06_Messe_Setup_und_Bedienungsanleitung.md`](docs/06_Messe_Setup_und_Bedienungsanleitung.md).
