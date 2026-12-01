# HEXADRIVE – 6DoF Stewart Fahrsimulator & Messe-Leitsystem (HTBLuVA Salzburg)

**HEXADRIVE** ist das modulare Echtzeit-Steuerungssystem für einen sechsachsigen Bewegungs-Rennsimulator (**6DoF Stewart-Plattform / Hexapod**) der **HTBLuVA Salzburg**.

Das Projekt verbindet Multi-Game-Telemetrie (**F1 23 / F1 24**, **Assetto Corsa Competizione**, **EA Sports WRC**, **Forza Motorsport** und **Generic UDP JSON**) mit analytischer inverser Stewart-Kinematik und Motion-Cueing, einer deterministischen **ESP32-C++-Echtzeit-Firmware** mit Hardware-Not-Aus, einer modernen **Holo-Glass Desktop App (`/app`)**, einem **1:1 Physical Digital Twin 2.0 (`/dev-sim`)**, einem transparenten **Win32 Per-Pixel-Alpha Cockpit-Overlay** (inkl. 5-Zonen F1 Broadcast HUD) sowie einem integrierten **FastAPI/WebSocket Control Center** für QR-Self-Check-in, Smartphone-Live-Ticker, 2D-Streckenkarte, Turnier-Modus und 2.-Monitor Stand-TV.

> **Portabel & ohne PC-Abhängigkeiten:** Das gesamte Repository ist so aufgebaut, dass es auf jedem Windows-Simulator-PC (und für Entwicklung/Web/Tests plattformübergreifend) direkt geklont und per `pip install -r requirements.txt` gestartet werden kann – ohne fest verdrahtete Benutzerpfade, ohne private Ngrok-Domains und mit vollständigem Dry-Run-, Digital-Twin- und 1-PC-Demo-Modus ohne angeschlossene Hardware.

---

## Inhaltsverzeichnis

1. [Installation & Schnellstart auf jedem PC](#installation--schnellstart-auf-jedem-pc)
2. [Betriebsmodi: Freizeit, Messe & Turnier](#betriebsmodi-freizeit-messe--turnier)
3. [Systemarchitektur & Datenfluss](#systemarchitektur--datenfluss)
4. [Funktionsübersicht aller Programm-Module](#funktionsübersicht-aller-programm-module)
5. [ESP32-Hardware, Verkabelung & UART-Protokoll](#esp32-hardware-verkabelung--uart-protokoll)
6. [Projektstruktur](#projektstruktur)
7. [Dokumentation für Menschen & KI-Skills](#dokumentation-für-menschen--ki-skills)
8. [Automatisierte Tests & 1-PC Demo-Labor](#automatisierte-tests--1-pc-demo-labor)

---

## Installation & Schnellstart auf jedem PC

### Voraussetzungen
* **Python 3.10+** (empfohlen 3.11–3.14, Windows 10/11 für DirectInput-Lenkrad, FFB-Gain, Scan-Code-Makros & Win32-Layered-Overlay; Web/Kinematik/Digital-Twin/Tests laufen auch unter Linux/macOS)
* Optional für Live-Betrieb am Simulator:
  * **ESP32 DevKit v1** per USB-UART (`115200 Baud`)
  * **Unterstützte Spiele:** *EA Sports F1 23 / F1 24* (UDP Port `4123`, `60 Hz`, *Fenster ohne Rahmen*), *Assetto Corsa Competizione*, *EA Sports WRC*, *Forza Motorsport* oder *Generic UDP JSON*
  * **Ngrok CLI** (`ngrok` im `PATH` oder via `winget install Ngrok.Ngrok`) für öffentlichen Smartphone-QR-Check-in
  * **PlatformIO** (nur nötig, wenn die ESP32-Firmware in `src/`/`include/` geändert und neu geflasht werden soll)

### 1. Repository klonen & Abhängigkeiten installieren

**Variante A — Automatisches Installations-Skript (Empfohlen):**
```powershell
git clone <REPO-URL>
cd 6DoF_Fahrsimulator_HTBLuVA

# Windows (oder per Doppelklick auf install.bat im Explorer)
.\install.bat
```
*(Unter Linux/macOS entsprechend `./install.sh` ausführen.)*

**Variante B — Manuelle Installation:**
```powershell
git clone <REPO-URL>
cd 6DoF_Fahrsimulator_HTBLuVA

# Virtuelle Umgebung erstellen & aktivieren (Windows PowerShell)
python -m venv .venv
.\.venv\Scripts\Activate.ps1

# Alle Python-Abhängigkeiten installieren
pip install -r requirements.txt
```

### 2. Starten

```powershell
# Standardstart: Desktop App Hub (/app) + Web-Server (Port 8000) + Telemetrie-Listener
python main_controller.py

# Optional mit eigenem COM-Port oder Web-Port
python main_controller.py --port COM3 --web-port 8000

# Nur Web-Backend, Desktop App (/app), Digital Twin (/dev-sim) & Stand-TV Server (Headless)
python main_controller.py --mode web-only --web-port 8000

# Nur Desktop Control Hub ohne Web-Server
python main_controller.py --no-web

# Headless F1-Telemetrie ohne GUI (CLI-Test)
python main_controller.py --mode f1-cli --port COM3
```

* **Wichtige URLs im Browser:**
  * Desktop App Hub (Operator & SimTools): `http://127.0.0.1:8000/app`
  * 1:1 Physical Digital Twin 2.0: `http://127.0.0.1:8000/dev-sim`
  * Web Admin Control Center: `http://127.0.0.1:8000/`
  * Stand-TV (2. Monitor): `http://127.0.0.1:8000/tv`
  * QR Self-Check-in: `http://127.0.0.1:8000/checkin`
* **Optionale statische Ngrok-Domain:** Falls ein eigener Ngrok-Account eine reservierte Domain besitzt, einfach vor dem Start setzen (ohne Variable startet Ngrok dynamisch mit `ngrok http <port>`):
  ```powershell
  $env:HEXADRIVE_NGROK_DOMAIN = "deine-domain.ngrok-free.dev"
  ```
* **Standard-Admin-PIN im Auslieferungszustand:** **`2026`** (PBKDF2-HMAC-SHA256-Hash in SQLite gespeichert, änderbar im Admin Control Center unter *Settings, Strecken & DSGVO*).

---

## Betriebsmodi: Freizeit, Messe & Turnier

In der Schnellstart-Leiste der **HEXADRIVE Desktop App (`/app`)** lässt sich der Betriebsmodus direkt umschalten:

| Modus | Verhalten |
| :--- | :--- |
| **Freizeit-Modus (`FREE_PLAY`)** | **Direktes SimTools-artiges Fahren:** Kein Gäste-Overlay, keine Warteschlange, `motionStreamingEnabled = True`, aktives Motion-Preset + ESP32 `CSTARTX` sofort aktiv; zeichnet automatisch Runden-Ghosts & 2D-Streckenkonsens auf. |
| **Messe-Modus (`MESSE`)** | **Vollautomatischer Messe-Zyklus:** QR-Check-in (`/checkin`), Stand-TV (`/tv`), Vollbild-Cockpit-Overlay (Willkommen → Sicherheitseinweisung → 5-Zonen HUD → 15 s Ergebnis-Screen), variabler Pause-Timer & 15 s Auto-Zyklus. |
| **Turnier-Modus (`TURNIER`)** | **Eigenständiger Wettkampf-Betrieb:** 6 Turnierformate (`QUALI_KO`, `DIRECT_KO`, `TIME_ATTACK`, `TEAM_CUP`, `ELIMINATOR`, `KING_OF_THE_HILL`), Hot-Seat Ghost-Duell und Live-SVG-Turnierbaum. |

---

## Systemarchitektur & Datenfluss

```
+---------------------------------------------------------------------------------+
|                           Simulator-PC (Portabel)                               |
|                                                                                 |
|  Spiele (F1 23/24, ACC, WRC, Forza, Generic) ─► createTelemetryModule()         |
|        ▲                                          │                             |
|        │ (ENTER / ESC Scan-Codes)                 ├───────────────────────┐     |
|        │                                          ▼                       ▼     |
|  GameMacroExecutor                    StewartKinematics        AutomatedSession |
|  & WindowsJoystickReader              (6DoF -> 6 Rad-Winkel    Engine / Turnier |
|  (MOZA ES Paddles 13/14)               + Washout + Anti-Pogo)             │     |
|        ▲                                          │                       │     |
|        │                                          ▼                       ▼     |
|  WheelbaseManager                     EspSerialClient /         InGameMiniOverlay|
|  (DirectInput DIPROP_FFGAIN)          VirtualEsp32Emulator      (Win32 ULW_ALPHA |
|                                       (115200 Baud / 30 Hz)      + 5-Zonen HUD) |
|  Desktop App Hub (/app, 60 Hz WS)                                               |
|  Digital Twin 2.0 (/dev-sim)          TrackMapBuilder (10m Consensus & Ghost)   |
|  Web Backend (FastAPI + SQLite WAL)   Stand-TV (/tv) & QR-Check-in (/checkin)   |
+---------------------------------------------------┼─────────────────────────────+
                                                    │ USB-UART (ASCII-Frames + STAT:)
                                                    ▼
+---------------------------------------------------------------------------------+
|                    ESP32 DevKit v1 + MCP23S17 (C++ Firmware)                    |
|                                                                                 |
|  SerialProtocol ──► 10-Zustands-FSM ──► MotorController (Rising/Falling)        |
|  Not-Aus GPIO 21 (IRAM_ATTR Interrupt)     │                                    |
|  Start GPIO 23 / Stop GPIO 22              ▼ SPI-Bus (GPA0..5 STEP / DIR)       |
|  6x Induktivsensoren (Homing)       ──► 6x Servoverstärker / Schrittmotoren     |
+---------------------------------------------------------------------------------+
```

---

## Funktionsübersicht aller Programm-Module

* **HEXADRIVE Desktop App Hub (`/app`, `controller/gui/control_hub.py`, `desktop_app.html/.js`):** Holo-Glass Oberfläche mit Left-Sidebar-Navigation, gruppierten Sub-Tabs, Dual-Theme-System (unabhängige App- & Web-Themes), integriertem SimTools Studio, Operator Pre-Flight Check, Watchdog, 1-PC Demo Test Lab und interaktivem 18-Schritt-Tutorial (`app_tutorial.js`).
* **1:1 Physical Digital Twin 2.0 (`/dev-sim`, `controller/virtual_twin.py`, `dev_simulator.js/.html`):** Vollständige Hardware-Emulation (`VirtualEsp32Emulator` mit 6 oberen Induktiv-Sensoren `IND 1–6`, einrastendem Pilz NOT-AUS `GPIO 21`, `START`/`STOP`-Tastern, interaktiver 3D-Stewart-Plattform, virtuellem MOZA Cockpit, Multi-Game-Autopilot, CSV-Replay `0.25x–2.0x`, A/B Ghost-Wireframe, 6-Kanal-Oszilloskop, Step-Loss-Warner & 4 automatisierten E2E-Testläufen).
* **6DoF Motion & Tuning Studio (`controller/gui/app_window.py`):** Entkoppelte SimTools-Engine für Live-G-Kraft-Tuning, Hot-Multi-Game-Switching, 50:1-Getriebe-Speeds pro Preset, manuelle Pose-/Sinus-Tests, Einzelmotor-Test, Induktivsensor-Monitor und CSV-Logger.
* **Stewart-Kinematik & Motion-Safety (`controller/kinematics.py`):** Analytische inverse Kinematik für 6 Kurbelarme (`37,5 cm`) und Koppelstangen (`72,0 cm`) inkl. Tilt-Coordination, Washout-Filter, Kinder-Aufschwing-Schutz (`Anti-Oscillation`, `Anti-Pogo`, Slew-Cap), Soft-Ramp/Knee, Road-Texture/RPM-Vibration und Sicherheitsgrenzen (`[-0.95, +1.55] rad`).
* **Multi-Game Telemetrie (`controller/games/`):** Einheitliche Factory `createTelemetryModule(...)` für **F1 24 / F1 23** (Packets `0, 1, 2, 3, 6, 7` + Port `4124` Mirror), **Assetto Corsa Competizione**, **EA Sports WRC**, **Forza Motorsport** und **Generic UDP JSON**.
* **Live 2D Track-Map Builder & Battle-Zoom (`controller/track_map_builder.py`, `track_map_renderer.js`):** Multi-Ride-10m-Bucket-Konsens-Streckenkarte mit `25 m`-Ausreißerfilter, 60-FPS-2-Punkt-Ghost-Vergleich und dynamischer `±120 m`-Battle-Zoom-Lupe auf App & Stand-TV.
* **Standalone Turnier-Modus (`controller/web/tournament_engine.py`, `tournament_ui.js`):** Vollständige Turnierverwaltung mit 6 Formaten (`QUALI_KO`, `DIRECT_KO`, `TIME_ATTACK`, `TEAM_CUP`, `ELIMINATOR`, `KING_OF_THE_HILL`), Hot-Seat Ghost-Duell und SVG-Turnierbaum.
* **Vollautomatische Session-Engine (`controller/session_engine.py`):** Steuert die Phasen `IDLE` → `WELCOME_PREP` → `HOMING_WAIT` → `RACING` → `SESSION_END` (`15 s`) → Auto-Zyklus bzw. `EMERGENCY_STOP`, variablen Pause-Timer und `enterFreePlayMode()`.
* **Win32 Per-Pixel-Alpha Overlay (`controller/gui/ingame_overlay.py`):** Natives `UpdateLayeredWindow` (`ULW_ALPHA`) für Vollbild-Overlays (Willkommen mit `SANFT`/`STANDARD`/`RACER`/`FERNER MODUS`, Sicherheitseinweisung, 15 s Ergebnis-Screen, E-Stop-Alarm) und das transparente Click-Through **5-Zonen Racing HUD**.
* **Lenkrad, Force Feedback & Makros (`controller/input_macros.py`, `controller/wheelbase.py`):** DirectInput/`winmm`-Polling inkl. **MOZA ES Schaltwippen (`Button 13/14`)**, `focusGameWindow` (`AttachThreadInput`), Scan-Code `ENTER`/`ESC` sowie direktes Hardware-FFB-Gain (`DIPROP_FFGAIN`) auf angeschlossenen DirectInput-Wheelbases (z. B. MOZA R9).
* **Web-Backend, Queue, Stand-TV & Share-Card (`controller/web/`):** FastAPI + SQLite WAL + WebSockets für QR-Check-in (`/checkin`), Rechtstexte (`/legal/*`), Smartphone-Live-Ticker (`/ticket/<token>`), thematisierte 9:16 PNG Share-Cards (`share_card.py`), Vollbild Stand-TV (`/tv`) und Admin-Leitstand (`/`, PBKDF2-PIN + Rate-Limiting + DSGVO-Anonymisierung).

---

## ESP32-Hardware, Verkabelung & UART-Protokoll

* **Mikrocontroller:** ESP32 DevKit v1 (`platformio.ini`: `espressif32`, `115200 Baud`) + **MCP23S17** SPI-Port-Expander (`MISO 12`, `MOSI 13`, `SCK 14`, `CS 15`).
* **Taster & Sicherheit:** Hardware-Not-Aus **`GPIO 21`** (`IRAM_ATTR` Interrupt mit höchster Priorität), Hardware-Stop **`GPIO 22`**, Hardware-Start **`GPIO 23`**, Status-LED **`GPIO 25`**.
* **6 Induktivsensoren (Homing, Active LOW):** GPIOs `{33, 32, 35, 34, 39, 36}`.
* **ASCII-UART-Befehle (PC → ESP32):** `A<w0>..<w5>X` (6 Zielwinkel in Radiant), `S<runUs>,<transUs>,<homeUs>X` (Live-Geschwindigkeit), `P<normRad>,<baseRad>X` (Normal-/Parkwinkel), `CSTARTX`, `CSTOPX`, `CSTATX`.
* **Status-Antwort (ESP32 → PC, alle 250 ms):** `STAT:<stateId>,<isHomed>,<eStop>,<sensMask>,<act0>..<act5>`.

---

## Projektstruktur

```plaintext
.
├── main_controller.py             # Zentraler Einstiegspunkt (Desktop App Hub + Web-Server / CLI)
├── install.bat                    # Automatisches Setup-Skript für Windows (.venv + requirements)
├── install.sh                     # Automatisches Setup-Skript für Linux/macOS
├── f1_bridge.py                   # Direkter CLI-Shortcut für F1-UDP -> ESP32 Bridge
├── requirements.txt               # Portable Python-Abhängigkeiten
├── platformio.ini                 # ESP32 PlatformIO Build-Konfiguration
├── simulator_config.json          # Persistente Hardware-, Tuning- und Preset-Profile
├── include/ & src/                # ESP32 C++ Firmware (Config, MotorController, SerialProtocol, main)
├── controller/
│   ├── config.py                  # Konstanten, Stewart-Geometrie & HardwareConfig
│   ├── kinematics.py              # 6DoF Inverskinematik, Motion-Cueing, Washout & Anti-Oscillation
│   ├── serial_client.py           # Thread-sicherer UART-Client & CSV-Logger
│   ├── profile_manager.py         # Preset- & Konfigurationsverwaltung
│   ├── session_engine.py          # Automatisierte Session-State-Machine, Pause-Timer & Free-Play
│   ├── track_map_builder.py       # 10m-Bucket Konsens-Streckenkarte & Live-Ghost-Vergleich
│   ├── virtual_twin.py            # 1:1 VirtualESP32, CSV-Replay & Digital Twin 2.0 Engine
│   ├── input_macros.py            # Windows Joystick/MOZA-Reader & Scan-Code-Makros
│   ├── wheelbase.py               # DirectInput FFB-Gain & Wheelbase-Adapter
│   ├── games/                     # Multi-Game Factory (F1 23/24, ACC, WRC, Forza, Generic UDP)
│   ├── gui/                       # control_hub, app_window, ingame_overlay, platform_3d_view
│   └── web/                       # FastAPI, SQLite WAL, TournamentEngine, Share-Card, Templates & JS
├── matlab/                        # MATLAB 3D Live-Plattform Visualisierung (Port 4124)
├── tests/                         # Automatisierte pytest Test-, Twin-, Turnier- & Security-Suite
├── docs/                          # Vollständige Menschen-Dokumentation (01–11)
└── .agent/skills/                 # KI-Entwickler-Skills (sim-dev, game-integration, ui-design)
```

---

## Dokumentation für Menschen & KI-Skills

### Menschen-Dokumentation ([`docs/README.md`](docs/README.md))
* [01 — Systemübersicht (Einfach & verständlich)](docs/01_System_Overview_Simple.md)
* [02 — Code-Architektur, ESP32-Firmware & Protokolle im Detail](docs/02_Code_Architektur_Detail.md)
* [03 — Benutzeranleitung Desktop-App](docs/03_Benutzeranleitung_App.md)
* [04 — Entwickler-Leitfaden, Schnittstellen & Troubleshooting](docs/04_Entwickler_Aenderungshinweise.md)
* [05 — HEXADRIVE Messe- & Warteschlangensystem](docs/05_Messe_Queue_System_HEXADRIVE.md)
* [06 — Messe-Setup & Bedienungsanleitung](docs/06_Messe_Setup_und_Bedienungsanleitung.md)
* [07 — Bedienungsanleitung: 1:1 Digital Twin & Dev Simulator](docs/07_Digital_Twin_und_Dev_Simulator_Handbuch.md)
* [08 — Master Roadmap & Spezifikation](docs/08_Master_Roadmap_und_Spezifikation.md)
* [09 — Multi-Game, 2D Streckenkarte, Turnier-Modus & Operator-Tools](docs/09_Multi_Game_Turnier_und_Operator_Handbuch.md)
* [10 — Alle Features Gesamtverzeichnis (A–Z Nachschlagewerk)](docs/10_Alle_Features_Gesamtverzeichnis.md)
* [11 — Komplett-Testanleitung an einem PC (ohne Handys & ohne Spiel)](docs/11_Komplett_Test_Guide_Ohne_Handys.md)

### KI-Entwickler-Skills (für Coding-Assistenten)
* [`hexadrive-sim-dev` Skill](.agent/skills/hexadrive-sim-dev/SKILL.md) — Architektur, Hardware-Grenzen, Domain-Nuancen & Coding-Konventionen.
* [`hexadrive-game-integration` Skill](.agent/skills/hexadrive-game-integration/SKILL.md) — Schritt-für-Schritt Agent-Anleitung zur Anbindung neuer Spiele (UDP / SharedMem).
* [`hexadrive-ui-design` Skill](.agent/skills/hexadrive-ui-design/SKILL.md) — Holo-Glass UI/UX Design-System & Anti-Slop-Regeln für App & Web.

---

## Automatisierte Tests & 1-PC Demo-Labor

```powershell
# Vollständige Test-Suite ausführen (ohne Hardware & ohne Spiel)
python -m pytest tests/ -v
```

Für manuelle **Tests an einem PC (ohne Simulator, ohne Handys & ohne F1 24)**:
1. `python main_controller.py` starten und im Browser `http://127.0.0.1:8000/app` sowie optional `/dev-sim` und `/tv` öffnen.
2. Im **1-PC Demo-Labor** (oder über `/dev-sim`) den **VirtualESP32**, **Virtuelle Gäste/Turniere** und den **Mock-Telemetrie-Generator** aktivieren.
3. Detaillierte Schritt-für-Schritt-Anleitung: [11 — Komplett-Testanleitung an einem PC](docs/11_Komplett_Test_Guide_Ohne_Handys.md).
