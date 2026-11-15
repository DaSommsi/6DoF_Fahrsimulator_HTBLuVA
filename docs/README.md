# 6DoF Fahrsimulator — Technische Dokumentation (HTBLuVA Salzburg)

Herzlich willkommen in der zentralen Dokumentation des **6DoF Fahrsimulators** (Stewart-Plattform / Hexapod) der HTBLuVA Salzburg.

Dieses Verzeichnis bietet eine strukturierte, praxistaugliche Dokumentation für Schüler, Betreuer, Entwickler und Simulatorfahrer. Die Dokumentation ist modular in vier Hauptteile gegliedert:

---

## Dokumentations-Übersicht

```
docs/
├── README.md                              <- Diese Übersicht & Navigation
├── 01_System_Overview_Simple.md           <- Einfache Übersicht: Was tut was, Funktionsweise & wichtige Parameter
├── 02_Code_Architektur_Detail.md          <- Technische Code-Dokumentation (ESP32-Firmware, Kinematik, GUI, Protokoll)
├── 03_Benutzeranleitung_App.md            <- Schritt-für-Schritt-Anleitung zur Bedienung der GUI & Simulator-Steuerung
├── 04_Entwickler_Aenderungshinweise.md    <- Leitfaden für Code-Änderungen, neue Spiele & Fehlerbehebung
├── 05_Messe_Queue_System_HEXADRIVE.md     <- HEXADRIVE Architektur, APIs, Ngrok & DSGVO-Konzept
└── 06_Messe_Setup_und_Bedienungsanleitung.md <- Schritt-für-Schritt Setup- & Bedienungsanleitung für die Messe
```

---

## Schnell-Navigation nach Zielgruppe

| Zielgruppe | Empfohlenes Dokument | Inhalt |
| :--- | :--- | :--- |
| **Neue Fahrer & Schüler** | [03_Benutzeranleitung_App.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/03_Benutzeranleitung_App.md) | Wie starte ich den Simulator? Wie verbinde ich F1 24? Wie bediene ich die Taster? |
| **Messe-Setup (Checkliste)** | [06_Messe_Setup_und_Bedienungsanleitung.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/06_Messe_Setup_und_Bedienungsanleitung.md) | Aufbau in 4 Schritten, Admin-Zugriff vom Tablet/Handy, In-Game Overlay & Tagesabschluss |
| **Messe-System (Detail)** | [05_Messe_Queue_System_HEXADRIVE.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/05_Messe_Queue_System_HEXADRIVE.md) | Dual-Monitor-Betrieb (`/tv`), QR-Check-in, Ngrok-Auto-Detect, Admin-PIN & DSGVO |
| **Überblick & Verständnis** | [01_System_Overview_Simple.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/01_System_Overview_Simple.md) | Wie funktioniert die Stewart-Plattform? Was bedeuten 6DoF? Was sind die wichtigsten Parameter? |
| **Programmierer & Techniker** | [02_Code_Architektur_Detail.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/02_Code_Architektur_Detail.md) | Detaillierte Dokumentation aller C++- und Python-Klassen, Inverse Kinematik, SPI-Expander & UART-Protokoll |
| **Erweiterung & Wartung** | [04_Entwickler_Aenderungshinweise.md](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/docs/04_Entwickler_Aenderungshinweise.md) | Neue Spiele anbinden, Firmware flashen vs. Live-Config, Sicherheitsgrenzen & Troubleshooting |

---

## Projekt-Kurzübersicht

* **Mechanischer Aufbau:** 6-Achsen Stewart-Plattform (Hexapod) mit 6 AC-Servomotoren / Schrittmotorendstufen, Kurbelarmen und Koppelstangen.
* **Mikrocontroller (Firmware):** ESP32 DevKit v1 mit Adafruit MCP23S17 SPI-Port-Expander (Schritt- und Richtungssignale) und 6 induktiven Endschaltern für die obere Referenzierung (Homing).
* **High-Level-Controller (PC):** Modulares Python-System ([main_controller.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/main_controller.py)) mit Stewart-Plattform Inverskinematik, Motion-Cueing (Tilt-Coordination für echtes G-Kraft-Gefühl), F1 24 UDP-Telemetrie und grafischer Steuerzentrale (Tkinter GUI).
* **Hardware-Sicherheit:** Hardware-Not-Aus (E-Stop auf `GPIO 21`) mit höchster Interrupt-Priorität, Software-Winkelbegrenzungen und schrittverlustfreie Flankensynchronisation.
