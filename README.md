# HEXADRIVE – 6DoF Stewart Fahrsimulator & Messe-Leitsystem (HTBLuVA Salzburg)

**HEXADRIVE** ist das modulare Echtzeit-Steuerungssystem für einen sechsachsigen Bewegungs-Rennsimulator (**6DoF Stewart-Plattform / Hexapod**) der **HTBLuVA Salzburg**.

Das Projekt verbindet hochfrequente *F1 23 / F1 24* UDP-Telemetrie (inkl. analytischer inverser Stewart-Kinematik und Motion-Cueing), eine deterministische **ESP32-C++-Echtzeit-Firmware** mit Hardware-Not-Aus, ein natives **Control Hub & 6DoF Motion Studio**, ein transparentes **Win32 Per-Pixel-Alpha Cockpit-Overlay** (inkl. 5-Zonen F1 Broadcast HUD) sowie ein integriertes **FastAPI/WebSocket Control Center** für QR-Self-Check-in, Smartphone-Live-Ticker und 2.-Monitor Stand-TV.

> **Portabel & ohne PC-Abhängigkeiten:** Das gesamte Repository ist so aufgebaut, dass es auf jedem Windows-Simulator-PC (und für Entwicklung/Web/Tests plattformübergreifend) direkt geklont und per `pip install -r requirements.txt` gestartet werden kann – ohne fest verdrahtete Benutzerpfade, ohne private Ngrok-Domains und mit vollständigem Dry-Run-/Home-Test-Modus ohne angeschlossene Hardware.

---

## Inhaltsverzeichnis

1. [Installation & Schnellstart auf jedem PC](#installation--schnellstart-auf-jedem-pc)
2. [Betriebsmodi: Freizeit-Fahren vs. Messe-Betrieb](#betriebsmodi-freizeit-fahren-vs-messe-betrieb)
3. [Systemarchitektur & Datenfluss](#systemarchitektur--datenfluss)
4. [Funktionsübersicht aller Programm-Module](#funktionsübersicht-aller-programm-module)
5. [ESP32-Hardware, Verkabelung & UART-Protokoll](#esp32-hardware-verkabelung--uart-protokoll)
6. [Projektstruktur](#projektstruktur)
7. [Dokumentation für Menschen & KI-Skill](#dokumentation-für-menschen--ki-skill)
8. [Automatisierte Tests & Home-Test Suite](#automatisierte-tests--home-test-suite)

---

## Installation & Schnellstart auf jedem PC

### Voraussetzungen
* **Python 3.10+** (empfohlen 3.11–3.14, Windows 10/11 für DirectInput-Lenkrad, FFB-Gain, Scan-Code-Makros & Win32-Layered-Overlay; Web/Kinematik/Tests laufen auch unter Linux/macOS)
* Optional für Live-Betrieb am Simulator:
  * **ESP32 DevKit v1** per USB-UART (`115200 Baud`)
  * **EA Sports F1 23 / F1 24** (UDP-Telemetrie auf Port `4123`, `60 Hz`, Anzeigemodus *Fenster ohne Rahmen*)
  * **Ngrok CLI** (`ngrok` im `PATH` oder via `winget install Ngrok.Ngrok`) für öffentlichen Smartphone-QR-Check-in
  * **PlatformIO** (nur nötig, wenn die ESP32-Firmware in `src/`/`include/` geändert und neu geflasht werden soll)

### 1. Repository klonen & Abhängigkeiten installieren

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
# Standardstart: Control Hub (Launcher) + Web-Server (Port 8000) + F1 UDP (Port 4123)
python main_controller.py

# Optional mit eigenem COM-Port oder Web-Port
python main_controller.py --port COM3 --web-port 8000

# Nur Web-Backend & Stand-TV Server (Headless)
python main_controller.py --mode web-only --web-port 8000

# Nur Desktop Control Hub ohne Web-Server
python main_controller.py --no-web

# Headless F1-Telemetrie ohne GUI (CLI-Test)
python main_controller.py --mode f1-cli --port COM3
```

* **Optionale statische Ngrok-Domain:** Falls ein eigener Ngrok-Account eine reservierte Domain besitzt, einfach vor dem Start setzen (ohne Variable startet Ngrok dynamisch mit `ngrok http <port>`):
  ```powershell
  $env:HEXADRIVE_NGROK_DOMAIN = "deine-domain.ngrok-free.dev"
  ```
* **Standard-Admin-PIN im Auslieferungszustand:** **`2026`** (PBKDF2-HMAC-SHA256-Hash in SQLite gespeichert, änderbar im Web-Control-Center unter *Tab 3: Settings, Strecken & DSGVO*).

---

## Betriebsmodi: Freizeit-Fahren vs. Messe-Betrieb

Oben rechts in der Schnellstart-Leiste des **HEXADRIVE Control Hubs** sitzt ein direkter Umschalter:

| Zustand | Button-Anzeige | Verhalten |
| :--- | :--- | :--- |
| **Messe-Modus AUS (Freizeit)** | `⚪ MESSE-MODUS: AUS (Freizeit · Klick → AN)` | **Direktes SimTools-artiges Fahren:** Kein Gäste-Overlay, keine Warteschlange, `F1TelemetryModule.motionStreamingEnabled = True`, aktives Motion-Preset + ESP32 `CSTARTX` sofort aktiv. |
| **Messe-Modus AN (Event)** | `🟢 MESSE-MODUS: AN (Klick → Freizeit)` | **Vollautomatischer Messe-Zyklus:** QR-Check-in (`/checkin`), Stand-TV (`/tv`), Vollbild-Cockpit-Overlay (Willkommen → Sicherheitseinweisung → 5-Zonen HUD → 15 s Ergebnis-Screen) und 15 s Auto-Zyklus. |

---

## Systemarchitektur & Datenfluss

```
+-----------------------------------------------------------------------------+
|                        Simulator-PC (Portabel)                              |
|                                                                             |
|  F1 23/24 (UDP 4123: Packets 0,1,2,3,6,7) ─► F1TelemetryModule              |
|        ▲                                       │                            |
|        │ (ENTER / ESC Scan-Codes)              ├──────────────────────┐     |
|        │                                       ▼                      ▼     |
|  GameMacroExecutor                 StewartKinematics         AutomatedSessionEngine
|  & WindowsJoystickReader           (6DoF -> 6 Rad-Winkel)    (IDLE/WELCOME/HOMING/
|  (MOZA ES Paddles 13/14)                       │              RACING/SESSION_END)
|        ▲                                       ▼                      │     |
|        │                           EspSerialClient (115200)           │     |
|  WheelbaseManager                              │                      ▼     |
|  (DirectInput DIPROP_FFGAIN)                   │             InGameMiniOverlay
|                                                │             (Win32 ULW_ALPHA +
|  Control Hub (control_hub.py)                  │              Click-Through HUD)
|  Motion Studio (app_window.py)                 │                            |
|  Web Backend (server.py + SQLite WAL)          │                            |
+------------------------------------------------┼────────────────────────────+
                                                 │ USB-UART (ASCII-Frames + STAT:)
                                                 ▼
+-----------------------------------------------------------------------------+
|                    ESP32 DevKit v1 + MCP23S17 (C++ Firmware)                |
|                                                                             |
|  SerialProtocol ──► 10-Zustands-FSM ──► MotorController (Rising/Falling)    |
|  Not-Aus GPIO 21 (IRAM_ATTR Interrupt)     │                                |
|  Start GPIO 23 / Stop GPIO 22              ▼ SPI-Bus (GPA0..5 STEP / DIR)   |
|  6x Induktivsensoren (Homing)       ──► 6x Servoverstärker / Schrittmotoren |
+-----------------------------------------------------------------------------+
```

---

## Funktionsübersicht aller Programm-Module

* **HEXADRIVE Desktop App Hub & Control Hub (`controller/gui/control_hub.py`, `/app`):** Moderne Holo-Glass Oberfläche mit integriertem SimTools Studio, Messe-/HUD-Steuerung, SQLite-Queue, unabhängigen App-/Web-Themes, `MESSE`/`FREIZEIT`-Schalter, F1-UDP-Listener und Ngrok-Auto-Start.
* **1:1 Physical Digital Twin & Dev Simulator (`controller/virtual_twin.py`, `/dev-sim`):** Vollständige Hardware-Emulation (`VirtualEsp32Emulator` mit 6 oberen Induktiv-Sensoren `IND 1–6`, einrastendem Pilz NOT-AUS `GPIO 21`, `START`/`STOP`-Tastern, interaktiver 3D-Stewart-Plattform, virtuellem MOZA Cockpit, 3-Modi F1-Generator, Live-F1-Bridge & 4 automatisierten E2E-Testläufen).
* **6DoF Motion & Tuning Studio (`controller/gui/app_window.py`):** Entkoppelte SimTools-Engine für Live-G-Kraft-Tuning, manuelle Pose-/Sinus-Tests, Einzelmotor-Test, Induktivsensor-Monitor, Live-ESP-Speed-Konfig und CSV-Logger.
* **Stewart-Kinematik & Motion-Cueing (`controller/kinematics.py`):** Analytische inverse Kinematik für 6 Kurbelarme (`37,5 cm`) und Koppelstangen (`72,0 cm`) inkl. Tilt-Coordination, Tiefpass-Glättung (`smoothingAlpha`) und Sicherheitsgrenzen (`[-0.95, +1.55] rad`).
* **F1 23/24 Multi-Packet Telemetrie (`controller/games/f1_telemetry.py`):** Verarbeitet UDP Packets `0` (Motion), `1` (Session/Track-Sync), `2` (Runden-/Sektorzeiten, Track-Limits, DNF, 10m-Distanzkurve + 3-stufiges Live-Delta), `3` (Lenkrad-Buttons `BUTN`), `6` (Speed/Gang/Pedale/RPM/DRS) und `7` (DRS-Freigabe/ERS) sowie einen UDP-Mirror auf Port `4124`.
* **Vollautomatische Session-Engine (`controller/session_engine.py`):** Steuert die Phasen `IDLE` → `WELCOME_PREP` → `HOMING_WAIT` → `RACING` → `SESSION_END` (`15 s`) → Auto-Zyklus bzw. `EMERGENCY_STOP` und `enterFreePlayMode()`.
* **Win32 Per-Pixel-Alpha Overlay (`controller/gui/ingame_overlay.py`):** Natives `UpdateLayeredWindow` (`ULW_ALPHA`) für gestochen scharfe Vollbild-Overlays (Willkommen mit `SANFT`/`STANDARD`/`RACER`/`FERNER MODUS`, Sicherheitseinweisung, 15s Ergebnis-Screen, E-Stop-Alarm) und das transparente Click-Through **5-Zonen Racing HUD** (inkl. 20 Neon-RPM-LEDs, dünner kontraststarker `THR`/`BRK`-Balken, Neon-Sektorsplits `S1–S3` und 3D-Cockpit-Neigung).
* **Lenkrad, Force Feedback & Makros (`controller/input_macros.py`, `controller/wheelbase.py`):** DirectInput/`winmm`-Polling inkl. **MOZA ES Schaltwippen (`Button 13/14`)**, `focusGameWindow` (`AttachThreadInput`), Scan-Code `ENTER`/`ESC` sowie direktes Hardware-FFB-Gain (`DIPROP_FFGAIN`) auf angeschlossenen DirectInput-Wheelbases (z. B. MOZA R9).
* **Web-Backend, Queue, Stand-TV & Share-Card (`controller/web/`):** FastAPI + SQLite WAL + WebSockets für QR-Check-in (`/checkin`), Rechtstexte (`/legal/*`), Smartphone-Live-Ticker (`/ticket/<token>`), 9:16 PNG Share-Cards (`share_card.py`), Vollbild Stand-TV (`/tv`) und Admin-Leitstand (`/`, PBKDF2-PIN + Rate-Limiting + DSGVO-Anonymisierung).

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
├── main_controller.py             # Zentraler Einstiegspunkt (Control Hub + Web-Server / CLI)
├── requirements.txt               # Portable Python-Abhängigkeiten
├── platformio.ini                 # ESP32 PlatformIO Build-Konfiguration
├── simulator_config.json          # Persistente Hardware-, Tuning- und Preset-Profile
├── include/ & src/                # ESP32 C++ Firmware (Config, MotorController, SerialProtocol, main)
├── controller/
│   ├── config.py                  # Konstanten, Stewart-Geometrie & HardwareConfig
│   ├── kinematics.py              # 6DoF Inverskinematik & Motion-Cueing
│   ├── serial_client.py           # Thread-sicherer UART-Client & CSV-Logger
│   ├── profile_manager.py         # Preset- & Konfigurationsverwaltung
│   ├── session_engine.py          # Automatisierte Session-State-Machine & Free-Play
│   ├── virtual_twin.py            # 1:1 VirtualESP32, Induktiv-Sensoren & Digital Twin Engine
│   ├── input_macros.py            # Windows Joystick/MOZA-Reader & Scan-Code-Makros
│   ├── wheelbase.py               # DirectInput FFB-Gain & Wheelbase-Adapter
│   ├── games/                     # IGameTelemetrySource, F1TelemetryModule, F1MockUdpSender
│   ├── gui/                       # control_hub, app_window, ingame_overlay, platform_3d_view
│   └── web/                       # FastAPI, SQLite WAL, WebSockets, QR, Share-Card, Templates
├── matlab/                        # MATLAB 3D Live-Plattform Visualisierung (Port 4124)
├── tests/                         # Automatisierte pytest Test- & Security-Suite
├── docs/                          # Vollständige Menschen-Dokumentation
└── .agent/skills/hexadrive-sim-dev/
    └── SKILL.md                   # KI-Entwickler-Skill (Architektur, Regeln, Nuancen)
```

---

## Dokumentation für Menschen & KI-Skill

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
* [`hexadrive-sim-dev` Skill](.agent/skills/hexadrive-sim-dev/SKILL.md) — Modularer KI-Skill für Architektur, Hardware-Grenzen & Coding-Konventionen.
* [`hexadrive-game-integration` Skill](.agent/skills/hexadrive-game-integration/SKILL.md) — Schritt-für-Schritt Agent-Anleitung zur Anbindung neuer Spiele (UDP / SharedMem).

---

## Automatisierte Tests & Home-Test Suite

```powershell
# Vollständige Test-Suite ausführen (ohne Hardware & ohne F1 24)
python -m pytest tests/ -v
```

Für manuelle **Home-Tests ohne Simulator**:
1. `python main_controller.py` starten.
2. In Kachel 1 **„3D Plattform-Visualisierung öffnen“** anklicken (oder `matlab/hexadrive_3d_visualizer.m` auf UDP Port `4124` ausführen).
3. In Kachel 4 **„Home-Test: Mock F1-24 Rennen Ein/Aus“** aktivieren (`F1MockUdpSender` sendet einen kompletten 60-Hz-Stream).
