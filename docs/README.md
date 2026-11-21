# HEXADRIVE 6DoF Fahrsimulator — Zentrale Dokumentation

Willkommen in der vollständigen Dokumentation des **HEXADRIVE 6DoF Fahrsimulators** (Stewart-Plattform / Hexapod) der **HTBLuVA Salzburg**.

Alle Dokumente und Links in diesem Verzeichnis sind **relativ und portabel** gehalten, sodass das Repository auf jedem PC geklont und genutzt werden kann.

---

## Dokumentations-Übersicht

```text
docs/
├── README.md                                  <- Diese Übersicht & Navigation
├── 01_System_Overview_Simple.md               <- Verständlicher Überblick: 6DoF, Stewart-Plattform & Parameter
├── 02_Code_Architektur_Detail.md              <- Tiefgehende System-, ESP32-Firmware-, Python- & Protokoll-Referenz
├── 03_Benutzeranleitung_App.md                <- Schritt-für-Schritt-Bedienung von Motion Studio & Simulator
├── 04_Entwickler_Aenderungshinweise.md        <- Schnittstellen, neue Spiele/Adapter, Flashen & Troubleshooting
├── 05_Messe_Queue_System_HEXADRIVE.md           <- Web-Backend, Stand-TV (/tv), QR-Check-in, Auth & DSGVO
├── 06_Messe_Setup_und_Bedienungsanleitung.md    <- Messe-Checkliste, Freizeit- vs. Messe-Modus & Tagesabschluss
├── 07_Digital_Twin_und_Dev_Simulator_Handbuch.md <- 1:1 Digital Twin, Schaltschrank, Induktiv-Sensoren & /dev-sim
├── 08_Master_Roadmap_und_Spezifikation.md       <- Gesamtspezifikation (50:1 Getriebe, Multi-Game, Turnier, Map)
├── 09_Multi_Game_Turnier_und_Operator_Handbuch.md <- DAU-Handbuch für Multi-Game, Kinder-Schutz, 2D Map, Turnier & Pause
├── 10_Alle_Features_Gesamtverzeichnis.md        <- Vollständiges A–Z Gesamtverzeichnis aller HEXADRIVE-Features
└── 11_Komplett_Test_Guide_Ohne_Handys.md        <- Komplett-Testanleitung an 1 PC (ohne Handys & ohne F1 24)
```

---

## Schnell-Navigation nach Zielgruppe

| Zielgruppe | Empfohlenes Dokument | Inhalt |
| :--- | :--- | :--- |
| **Alles an 1 PC testen (ohne Handys)** | [11_Komplett_Test_Guide_Ohne_Handys.md](11_Komplett_Test_Guide_Ohne_Handys.md) | 1-PC Demo-Labor, Turnier-Durchlauf, Virtuelle Tickets, Battle-Zoom & Digital Twin Tests |
| **Alle Features auf einen Blick** | [10_Alle_Features_Gesamtverzeichnis.md](10_Alle_Features_Gesamtverzeichnis.md) | Komplettes A–Z Nachschlagewerk jeder einzelnen Funktion (Hardware, Apps, Turnier, Filter, Twin) |
| **Neuer PC / Erst-Installation** | [../README.md](../README.md) | `pip install -r requirements.txt`, Startparameter, Ngrok & Portabilität |
| **Überblick & Grundlagen** | [01_System_Overview_Simple.md](01_System_Overview_Simple.md) | Funktionsweise einer 6DoF Stewart-Plattform, Motion-Cueing & Achsen |
| **Multi-Game, Turnier & Kinder-Schutz** | [09_Multi_Game_Turnier_und_Operator_Handbuch.md](09_Multi_Game_Turnier_und_Operator_Handbuch.md) | ACC/WRC Setup, 50:1 Motor-Speed, Anti-Oscillation, Battle-Zoom, 6 Turnier-Modi & Pause |
| **Bedienung Desktop Hub (`/app`)** | [03_Benutzeranleitung_App.md](03_Benutzeranleitung_App.md) | Alle Tabs & Buttons (`Nächster`, `Bestätigen`, `SimTools`, `MESSE`/`FREIZEIT`), F1 24 Setup |
| **1:1 Digital Twin (`/dev-sim`)** | [07_Digital_Twin_und_Dev_Simulator_Handbuch.md](07_Digital_Twin_und_Dev_Simulator_Handbuch.md) | 3D-Plattform, Pilz-Not-Aus, A/B Ghost, CSV-Replay, Oszilloskop & E2E-Tests |
| **Messe-Setup & Betrieb (Checkliste)** | [06_Messe_Setup_und_Bedienungsanleitung.md](06_Messe_Setup_und_Bedienungsanleitung.md) | Freizeit- vs. Messe-Modus, Moza-Schaltwippen, Overlay-Phasen & Tagesabschluss |
| **Web-Leitsystem & QR-Queue** | [05_Messe_Queue_System_HEXADRIVE.md](05_Messe_Queue_System_HEXADRIVE.md) | Dual-Monitor `/tv`, Check-in `/checkin`, WebSockets, Admin-PIN & DSGVO |
| **Architektur & ESP32-Technik** | [02_Code_Architektur_Detail.md](02_Code_Architektur_Detail.md) | Vollständige Aufschlüsselung aller C++- & Python-Module, Mathematik & Protokolle |
| **Entwicklung & Schnittstellen** | [04_Entwickler_Aenderungshinweise.md](04_Entwickler_Aenderungshinweise.md) | Neue Spiele/Wheelbases/HUD-Pods, REST/WS-APIs, ESP32-Flashen & Fehlerbehebung |
| **KI-Agenten: Neues Spiel anbinden** | [../.agent/skills/hexadrive-game-integration/SKILL.md](../.agent/skills/hexadrive-game-integration/SKILL.md) | Schritt-für-Schritt Skill für neue Racing-/Rallye-Spiele |
| **KI-Assistenten / Coding-Skill** | [../.agent/skills/hexadrive-sim-dev/SKILL.md](../.agent/skills/hexadrive-sim-dev/SKILL.md) | Modulare KI-Richtlinien, Invarianten, Sicherheitsgrenzen & Code-Stil |

---

## System-Kurzüberblick

* **Mechanik:** 6-Achsen Stewart-Plattform (Hexapod) mit 6 AC-Servoverstärkern, Kurbelarmen (`37,5 cm`) und Koppelstangen (`72,0 cm`).
* **ESP32-Firmware (`include/`, `src/`):** Deterministische Schrittimpuls-Erzeugung über einen **MCP23S17 SPI-Port-Expander**, 6 induktive Homing-Sensoren (`GPIO 32–39`) und höchstpriorer Hardware-Not-Aus-Interrupt (`GPIO 21`).
* **Python-Controller (`controller/`, `main_controller.py`):** Analytische inverse Kinematik, F1 23/24 Multi-Packet UDP-Telemetrie (Port `4123`, Mirror `4124`), automatische 4-Phasen Session-Engine, Win32 `ULW_ALPHA` Vollbild- & 5-Zonen-HUD-Overlay, DirectInput MOZA Schaltwippen + Force-Feedback (`DIPROP_FFGAIN`) und FastAPI/SQLite-WAL Web-Plattform.
