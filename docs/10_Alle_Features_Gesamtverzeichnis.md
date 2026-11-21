# 10 — Alle Features von HEXADRIVE (Gesamtverzeichnis A–Z)

Dieses Dokument ist das **vollständige Gesamtverzeichnis aller Funktionen** des **HEXADRIVE 6DoF Fahrsimulators** (Stand: Multi-Game, 2D Streckenkarte, Turnier-Modus, Digital Twin 2.0 & Interaktives App-Tutorial). Es richtet sich sowohl an Erstbenutzer/Standbetreuer (**Was gibt es und wo klicke ich?**) als auch an Entwickler.

---

## Schnell-Überblick der 11 Funktionsbereiche

| Nr. | Bereich | Wichtigste Highlights | Vertiefende Doku |
| :--- | :--- | :--- | :--- |
| **1** | Hardware & ESP32 Sicherheit | 50:1 Getriebe, `90°/s` Safe-Cap, H1–H6 Induktiv-Homing, Pilz Not-Aus | [02 Architektur](02_Code_Architektur_Detail.md) |
| **2** | Multi-Game Telemetrie | F1 24/23, ACC, EA Sports WRC, Forza, Generic UDP, Mock-F1 60 Hz | [09 Multi-Game & Turnier](09_Multi_Game_Turnier_und_Operator_Handbuch.md) |
| **3** | 6DoF Motion Studio & Filter | Presets inkl. Ferner Modus, Kinder-Schutz (Anti-Osc/Pogo), Washout, Sinus, M1–M6 | [03 Desktop-App Anleitung](03_Benutzeranleitung_App.md) |
| **4** | Live 2D Streckenkarte & Battle-Zoom | Multi-Ride Lern-Algorithmus, Fahrer vs. Ghost, `±120m` Sektor-Lupe | [09 Multi-Game & Turnier](09_Multi_Game_Turnier_und_Operator_Handbuch.md) |
| **5** | Messe-Autopilot & Cockpit | 5-Phasen Engine, MOZA Schaltwippen & FFB, F1/Game ENTER/ESC Makros | [06 Messe-Setup](06_Messe_Setup_und_Bedienungsanleitung.md) |
| **6** | Win32 In-Game Cockpit Overlay | Klick-transparentes `ULW_ALPHA` 5-Zonen HUD, Welcome/Briefing/Result Screens | [05 Messe-Queue & Web](05_Messe_Queue_System_HEXADRIVE.md) |
| **7** | Operator-Komfort & Diagnose | Variable Pause (1–120 Min), 10s Pre-Flight Check, Watchdog, Hotkeys F8–F12 | [09 Multi-Game & Turnier](09_Multi_Game_Turnier_und_Operator_Handbuch.md) |
| **8** | Web-Plattform, TV & Check-in | `/app`, `/`, `/tv` (Attract-Mode & Rekord-Banner), `/checkin`, `/ticket`, Ngrok | [05 Messe-Queue & Web](05_Messe_Queue_System_HEXADRIVE.md) |
| **9** | Eigenständiger Turnier-Modus | 6 Formate, 3-Klick-Setup, Hot-Seat Ghost, SVG-Turnierbaum, Gold/Silber/Bronze Card | [09 Multi-Game & Turnier](09_Multi_Game_Turnier_und_Operator_Handbuch.md) |
| **10** | 1:1 Digital Twin & Dev-Simulator | Schaltschrank 1:1, A/B Ghost Wireframe, CSV-Replay, 6-Ch Oszilloskop, E2E Tests | [07 Digital Twin Handbuch](07_Digital_Twin_und_Dev_Simulator_Handbuch.md) |
| **11** | Datenbank, Themes & Interaktives Tutorial | SQLite WAL, Tagesstatistik, DSGVO-Cleanup, Dual-Themes, **18-Schritte App-Tutorial** | [03 Desktop-App Anleitung](03_Benutzeranleitung_App.md) |

---

## 1. 6DoF Hardware, ESP32-Firmware & Sicherheit

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Analytische Stewart-Inverskinematik** | Wandelt `Surge`, `Sway`, `Heave`, `Roll`, `Pitch`, `Yaw` in 6 exakte Kurbelarmwinkel (`[-0.95 .. +1.55] rad`) um. | Automatisch in `controller/kinematics.py` |
| **50:1 Getriebe & 90°/s Safe-Cap** | Schützt die AC-Servomotoren vor Schrittverlust: klemmt Schritt-Intervalle hart auf min. `1000 µs` (`= 90.0 °/s`). | `SimTools Studio -> 1. Port & Hardware` / `2. Presets` |
| **Hardware Pilz Not-Aus (`GPIO 21`)** | `IRAM_ATTR`-Interrupt stoppt alle 6 Motoren in Mikrosekunden (`STATE 9`) und löscht `isHomed`. | Schaltschrank + Roter **NOT-STOPP** links unten in `/app` |
| **Hardware Start / Stop Taster (`GPIO 23 / 22`)** | Startet vollautomatisches Aufwärts-Homing auf +85° oder sanftes Herunterfahren in die Einstiegsposition (`-0.78 rad`). | Physischer Schaltschrank & `/app -> SimTools -> Hardware` |
| **6x Induktiv-Endschalter (`H1–H6`)** | Geben beim Homing den mechanischen Nullpunkt präzise vor und melden ihren Zustand im `STAT:`-Frame zurück. | `SimTools -> 4. Debugging & Konsole` & Digital Twin |
| **Live ESP32 Stepper-Timings (`S`, `P` Frames)** | Ändert Running/Transit/Home-Intervalle (µs) sowie Normal-/Park-Winkel im laufenden Betrieb ohne ESP-Reflash. | `SimTools -> 1. Port & Hardware -> Stepper-Timings` |
| **Serial Auto-Reconnect & COM-Scanner** | Scannt aktive USB-COM-Ports und verbindet nach Kabelwacklern automatisch alle 3 Sekunden neu. | `SimTools -> 1. Hardware` & `Settings -> System & Sync` |

---

## 2. Multi-Game Telemetrie-Architektur

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **EA Sports F1 23 / F1 24 UDP (`Port 4123`)** | Empfängt Packets 0, 1, 2, 3, 6 & 7 inkl. G-Kräfte, Lenkrad-Buttons (`BUTN`), Sektorzeiten, Track-Limits & Auto-Track-Sync. | `Dashboard -> Spiel-Karte` / `SimTools -> Hardware` |
| **UDP Mirror Ausgang (`Port 4124`)** | Spiegelt F1-Daten gleichzeitig an externe Tools wie MATLAB `hexadrive_3d_visualizer.m`. | Automatisch beim F1-Empfang aktiv |
| **Assetto Corsa Competizione (`ACC`)** | Adapter über Windows Shared Memory (`Local\acpmf_*`) mit normierter G-Kraft- & Rundenzeit-Umrechnung. | `Dashboard` / `SimTools -> Hardware -> Aktives Spiel` |
| **EA Sports WRC (Rallye)** | UDP-Telemetrie-Adapter für Schotter-/Asphalt-Sprünge inkl. Rallye Point-to-Point Streckenunterstützung. | `Dashboard` / `SimTools -> Hardware -> Aktives Spiel` |
| **Forza Motorsport / Horizon** | Data-Out UDP (`311/324 Bytes`) Adapter für Arcade- & Simcade-Events. | `Dashboard` / `SimTools -> Hardware -> Aktives Spiel` |
| **Generic UDP Adapter** | Offen dokumentiertes CSV/JSON-UDP-Format (`Port 4125`) für eigene Unity/Unreal/MATLAB-Projekte. | `Dashboard` / `.agent/skills/hexadrive-game-integration/SKILL.md` |
| **60 Hz Mock-F1 Sinus-Teststream** | Simuliert ein komplettes F1-Rennen inkl. Runden, Sektoren & schaltbarer Fehler (`Ungültige Runde`, `DNF`). | `Dashboard -> Mock Toggle` / `SimTools -> 1. Hardware` |

---

## 3. 6DoF Motion Studio, Presets & Komfort-/Schutzfilter

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **4 Werks-Presets + Eigene Presets** | `Sanft / Besucher`, `Standard`, `Intensiv / Racer`, `Ferner Modus` + beliebig viele eigene Profile speichern/löschen. | `Dashboard` & `SimTools -> 2. Presets & 6DoF Tuning` |
| **Preset-eigene Motor-Speed (`runningIntervalUs` / `transitIntervalUs`)** | Bestimmt die maximale Drehgeschwindigkeit der Motoren je Fahrerprofil (langsam & sicher für Besucher, maximal direkt im *Fernen Modus*). | `SimTools -> 2. Presets -> Preset-Motorgeschwindigkeit` |
| **Anti-Oscillation (Kinder Lenk-Pendel-Schutz)** | Erkennt schnelles Links-Rechts-Reißen am Lenkrad (z. B. spielende Kinder) anhand der Richtungswechsel-Schwelle und dämpft die Seiten-G-Amplitude sofort sanft ab. | `SimTools -> 2. Presets -> Anti-Oscillation` |
| **Anti-Pogo (Gas/Bremse Hüpf-Schutz)** | Erkennt schnelles Pumpen zwischen Vollgas und Vollbremse und verhindert hartes Aufschwingen der Nick-/Längsachsen. | `SimTools -> 2. Presets -> Anti-Pogo` |
| **Washout Filter (`washoutEnabled`)** | Führt lange Kurven- oder Brems-G-Kräfte langsam zurück zur Plattform-Mitte, sodass nachfolgende Gegenlenk-Impulse wieder vollen Weg haben. | `SimTools -> 2. Presets -> Washout, Straße & Komfort` |
| **Road & Curb Texture / RPM-Vibration** | Ergänzt spürbare Vibrationen beim Überfahren von Kerbs, Asphaltwellen und hohen Motordrehzahlen. | `SimTools -> 2. Presets -> Washout, Straße & Komfort` |
| **Speed-Scaling, Soft-Ramp & Soft-Knee** | Skaliert Endausschläge geschwindigkeitsabhängig, startet/stoppt weich per S-Rampe und fängt mechanische Endanschläge elastisch ab. | `SimTools -> 2. Presets` |
| **6-Achsen Intensitäten, Invertierung & Cueing** | Einzelne Regler (`0.0–2.5x`) + Invert-Schalter für Pitch/Roll/Surge/Sway/Heave/Yaw sowie `°/G` & `cm/G` Cueing-Gains. | `SimTools -> 2. Presets -> Achsen / Cueing` |
| **3D Stewart Hexapod & 8 Schnell-Manöver** | Drehbarer 3D-Hexapod mit Ein-Klick Testmanövern (*Vollbremsung*, *Start-Beschl.*, *Kurve*, *Hub*, *Park*) & Grad/Rad Direktbefehl. | `SimTools -> 3. 3D, Manuell & Motoren` |
| **Manuelle Sollpose, Sinus-Test & Einzelmotoren `M1–M6`** | Präzise Hand-Slider je Achse, kontinuierlicher Sinus-Wellengenerator (`0.1–3.0 Hz`) und Einzeltest pro Motor `M1–M6`. | `SimTools -> 3. 3D, Manuell & Motoren` |
| **Serielle ASCII-Konsole & CSV-Logger** | Rohbefehle (`CSTARTX`, `S1800,...X`) direkt senden, `A...X` Paket-Log drucken und Telemetrie in CSV aufzeichnen. | `SimTools -> 4. Debugging & Konsole` |

---

## 4. Live 2D Streckenkarte & Dynamischer Battle-Zoom

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Multi-Ride Consensus Track-Builder (`FREE_PLAY` + `MESSE` + `TURNIER`)** | Lernt in allen Modi (auch während freien Fahrens in `FREE_PLAY`) automatisch die Streckengeometrie in 10m-Buckets, speichert Kurven + `#1 Rekord`-Ghosts nach Zieldurchfahrt in SQLite und filtert Ausrutscher (`> 25 m`) heraus. | Automatisch in `/app`, `/tv`, `/` & SQLite (`AUTO-REC`) |
| **2-Punkte Live Vergleich (Fahrer vs. Ghost)** | Zeigt aktiven Fahrer (grün) gegen Tagesrekord-Ghost oder 1v1-Turniergegner (blau) mit **60 FPS** Interpolation, Live-Zeitdelta und realem Meter-Abstand. | `Dashboard -> Live 2D Streckenkarte` & `/tv` |
| **Dynamische `±120m` Battle-Zoom Eck-Lupe** | Vergrößert automatisch bei knappen Abständen (oder auf *Immer An* stellbar) einen `±120m`-Ausschnitt rund um beide Punkte in die Ecke. | `Dashboard -> Live 2D Streckenkarte -> Zoom-Menü` |
| **Sektor-Einfärbung (`S1 / S2 / S3`) & Reset** | Färbt Streckenabschnitte nach Sektor und erlaubt mit `Karte neu anlernen` das sofortige Zurücksetzen des gelernten Kurses. | `Dashboard -> Live 2D Streckenkarte` |

---

## 5. Messe-Betrieb, Session-Autopilot & Cockpit-Steuerung

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **4 Betriebsmodi (`MESSE`, `TURNIER`, `FREE_PLAY`, `WARTUNG`)** | Trennt geführten Event-Betrieb, Wettbewerb, unbeschränktes Freizeitfahren und gesperrte Wartung sauber voneinander. | Header-Schalter `MESSE/FREIZEIT` & `Messe -> QR & Screens` |
| **5-Phasen Session State-Machine & Auto-Zyklus** | Führt Gäste automatisch durch `IDLE` -> `WELCOME_PREP` -> `HOMING_WAIT` -> `RACING` -> `SESSION_END` (`15s`) zum nächsten Fahrer. | `Messe -> 1. Session & Autopilot` & Dashboard |
| **MOZA Schaltwippen & Force-Feedback Sync** | Linke/rechte Wippe wählen im Cockpit das Preset; DirectInput setzt das Lenkrad-Drehmoment (`DIPROP_FFGAIN`, `45–100%`) passend zum Profil. | Automatisch im Betrieb (`wheelbase.py`, `input_macros.py`) |
| **`GameMacroExecutor` (Fokus + ENTER/ESC)** | Fokussiert das Rennspiel zuverlässig über Windows-API und drückt automatisch `ENTER` zum Losfahren sowie `ESC` bei Abbruch/Ende. | Automatisch + Testbutton `F1 Restart-Makro testen` |

---

## 6. Win32 In-Game Cockpit Overlay (`ULW_ALPHA`)

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Vollbild-Begrüßung, Briefing & 15s Ergebnis-Screen** | Zeigt Fahrernamen, Preset-Auswahl, Sicherheitsregeln während des Homings und nach der Fahrt Bestzeit + Rang direkt im Cockpit. | Automatisch im `MESSE`-Betrieb (`ingame_overlay.py`) |
| **Klick-transparentes 5-Zonen Broadcast HUD** | Schwebt mit Pixel-Alpha ohne FPS-Einbruch über dem Spiel: Timing/Delta, 20 Shift-LEDs, Gang/KM/H, `THR/BRK`-Balken, Sektor-Splits & Status-Pill. | `Messe -> 2. In-Game HUD & Overlay` (jeder Pod einzeln schaltbar) |
| **Delta-Referenzwahl (`Stand-Tagesrekord` / `Eigene Bestrunde`)** | Wählt, ob das Live-Delta gegen die absolute Bestzeit des Tages oder gegen die eigene Vorrunde rechnet. | `Messe -> 2. In-Game HUD -> Live Delta Referenzmodus` |

---

## 7. Operator-Komfort, Pause, Pre-Flight & Diagnose

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Variable Standpause (`1–120 Min` + QR-Sperroption)** | Pausiert den Betrieb flexibel (Quick-Buttons `5/10/15/30`, `+5 Min`, Freitextgrund) mit synchronem Live-Countdown auf TV & Handys. | `Messe -> 1. Session -> Variable Standpause` |
| **10s Geführter Pre-Flight Systemcheck + 4s Manöver** | Prüft vor Eventstart ESP32, H1–H6 Sensoren, Spiel-Socket, MOZA & QR-URL und fährt zur menschlichen Freigabe ein sanftes `3°`-Testmanöver. | `Messe -> 1. Session -> 10s Pre-Flight Systemcheck` |
| **Echtzeit Hardware-Watchdog** | Warnt im Header sofort rot bei `NOT-STOPP` oder Telemetrie-Ausfall (`0 Hz`) während einer aktiven Fahrt. | Globaler Header (`WATCHDOG: OK`) |
| **Abschaltbare Operator Hotkeys (`F8–F12`)** | `F8` Nächster · `F9` Bestätigen · `F10` 5-Min-Pause · `F12` Not-Stopp (in Eingabefeldern & während des Tutorials automatisch pausiert). | `Messe -> 1. Session -> Hotkeys F8–F12` |
| **Smartphone „Ich stehe am Stand ✓“-Ping & `Später & Nächsten`** | Aufgerufene Gäste melden per Tippen ihre Ankunft (`Am Stand ✓` Badge in der Queue); Verspätete lassen sich mit 1 Klick nach hinten schieben. | Ticket `/ticket/{token}` & `Messe` / `Datenbank` |
| **Live Nickname- & Preset-Edit** | Ändert Tippfehler im Namen oder die Motion-Stufe direkt für wartende oder bereits sitzende Fahrer im laufenden Betrieb. | `Datenbank -> 1. Warteschlange -> Edit / Preset Dropdown` |

---

## 8. Web-Plattform, Stand-TV (`/tv`), Check-in & Mobile Ticket

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Desktop Control Hub (`/app`)** | Moderne Holo-Glass Hauptoberfläche (Startet automatisch per `main_controller.py`) inkl. Live-Serverstatus-Anzeige. | `http://127.0.0.1:8000/app` |
| **Vollbild Stand-TV (`/tv`)** | Zweitmonitor-Anzeige mit Fahrer, Cockpit-Telemetriestreifen (`km/h, Gang, Gas/Bremse, S1–S3`), 2D Map, Queue, QR-Code, Top 10, **8s Rekord-Banner** & **Idle Attract Mode**. | `Messe -> 3. QR, Ngrok & Screens -> Stand-TV (/tv)` |
| **Tablet / Online Admin (`/`)** | PIN-geschütztes Control Center für Tablets oder Standpersonal mit QR-Scanner, Live-Motion-Tuning, Suche & Settings. | `http://127.0.0.1:8000/` |
| **QR Self-Check-in (`/checkin`) & Rechtstext-Modals** | Smartphone-Registrierung inkl. Größen-/Gewichtshinweis, optionaler Kontaktangabe, Turnier-Teamfeld & DSGVO/Haftung/Teilnahme-Modals. | `Messe -> 3. Screens -> Besucher Check-in (/checkin)` |
| **Live-Ticker & 9:16 Share-Card (`/ticket/{token}`)** | Zeigt Position, Countdown, Audio-/Vibrations-Alarm (2 Stufen), Snooze (`+3`), Storno, Ankunft-Ping sowie fertige 9:16 Story-PNG Grafik. | Automatisch nach QR-Check-in |
| **Ngrok Auto-Tunnel & Offline QR Generator** | Startet bei installiertem Ngrok automatisch einen HTTPS-Tunnel (oder nutzt reservierte Domain via `HEXADRIVE_NGROK_DOMAIN`) und rendert den QR lokal. | `Messe -> 3. QR, Ngrok & Screens -> Ngrok prüfen` |

---

## 9. Eigenständiger Turnier-Modus (`TURNIER`)

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **6 Turnier-Formate** | `Qualifying + K.O.-Baum`, `Direktes 1v1 K.O.`, `Time-Attack Shootout`, `Schulklassen / Team-Cup`, `Eliminator`, `King of the Hill`. | `Turnier -> 1. Turnier-Assistent` |
| **3-Klick Setup, Locked Preset & Track-Limit Regeln** | Sperrt die Motion-Intensität für alle fair auf denselben Wert und straft Track-Limits wahlweise mit `+2.0s` Strafe oder `DQ`. | `Turnier -> 1. Turnier-Assistent` |
| **1-Klick Lauf-CTA (`Nächsten Lauf starten`)** | Erkennt intelligent, welcher Qualifying-, K.O.- oder Final-Lauf als Nächstes dran ist, und startet ihn auf einen Klick. | `Turnier -> Oben rechts` & `/` |
| **1v1 Hot-Seat Ghost Duell & Re-Run** | Spieler A legt seine reale Spur als Ghost vor, Spieler B fährt live gegen den blauen Geist von Spieler A; Matches sind bei Technikproblemen wiederholbar (`Re-Run`). | `Turnier -> 2. Match-Leitstand` & 2D Map / TV |
| **Live SVG-Turnierbaum & Gold/Silber/Bronze Share-Card** | Zeichnet den kompletten Turnierbaum skalierbar auf `/app`, `/tv` & `/` und verziert Sieger-Tickets mit Gold-/Silber-/Bronze-Abzeichen. | `Turnier -> Live SVG Turnierbaum` & `/tv` |

---

## 10. 1:1 Digital Twin & Entwickler-Simulator (`/app` Tab & `/dev-sim`)

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **Isolated Sandbox vs. Full System Bridge** | Entweder reiner Entwickler-Trockentest oder volle Live-Einspeisung in `SessionEngine`, `TrackMap`, `/tv` und `EspSerialClient`. | `Digital Twin -> Obere Leiste` oder `/dev-sim` |
| **1:1 Virtueller Schaltschrank (Hardware-Emulation)** | Einrastender roter **Pilz NOT-AUS (GPIO 21)**, grüner **START (GPIO 23)**, roter **STOP/PARK (GPIO 22)**, 6 **Induktivsensor-Faults** & **COM Drop**-Test. | `Digital Twin -> Schaltschrank (Hardware 1:1)` |
| **3D Plattform + A/B Ghost Wireframe** | Zeigt gefilterte Ist-Plattform plus gestricheltes cyan **Ungefiltertes A/B-Ghost Wireframe**, um Washout/Glättung/Kinder-Schutz direkt optisch zu vergleichen. | `Digital Twin -> 3D Plattform -> Button A/B Ghost` |
| **Virtuelles MOZA Cockpit & 4 Generator-Modi** | Lenkrad-Grafik, Pedale, FFB-Balken + *Interaktiv/WASD* (inkl. 5 Physik-Impulsen), *Multi-Game Autopilot* (F1/ACC/WRC), *Signal-Generator* & *CSV-Replay (0.25x–2.0x)*. | `Digital Twin -> Virtuelles Cockpit` & `Workbench 1` |
| **4-Stufen Pipeline, 6-Kanal Oszilloskop & Step-Loss-Wächter** | Visualisiert Roh-UDP -> Filter -> Pose -> `A...X`-Frame, zeichnet M1–M6 Ist-Winkel als Echtzeit-Oszi und warnt vor Überschreitung des `90°/s`-Limits. | `Digital Twin -> Workbench 2` |
| **Automatisierte E2E-Tests, Custom Scenarios & UART-Monitor** | Führt 4 fertige Systemtests (Homing, E-Stop Recovery, 6DoF Sweep, Messe E2E) aus, speichert eigene Szenarien und exportiert CSV/JSON. | `Digital Twin -> Workbench 3` & obere Export-Buttons |

---

## 11. Datenbank, Statistik, Sicherheit, Dual-Themes & Tutorial

| Feature | Was es macht | Wo zu finden |
| :--- | :--- | :--- |
| **SQLite WAL Datenbank + Queue Management** | Crash-sichere Echtzeit-Warteschlange inkl. **VIP #1 Priority**, Verschieben (↑/↓), *Ans Ende*, *No-Show* & *Live-Ticket-History*. | `Datenbank -> 1. Warteschlange & VIP` |
| **Erweiterte Tagesstatistik & CSV Export** | Berechnet Wartende, Abgeschlossene, Wartezeit-Prognose, Gesamtdistanz (`km`) & Durchsatz (`Fahrer/h`) + UTF-8 CSV-Export. | `Datenbank -> 3. DSGVO & Pflege` |
| **DSGVO-Anonymisierung & Tages-Reset** | Löscht persönliche E-Mail/Telefon/IP-Daten aus erledigten Tickets mit einem Klick, während Bestzeiten anonym im Leaderboard bleiben. | `Datenbank -> 3. DSGVO & Pflege` |
| **PBKDF2 Admin-PIN & Brute-Force Schutz** | Sichert `/`, `/api/admin/*` und `/api/app/*` mit gesalztem PBKDF2-SHA256 Hash (`Standard-PIN: 2026`, Sperre nach 5 Fehlversuchen). | Web-Panel `/` Login & `Settings -> Admin-PIN ändern` |
| **Dual-Themes (7 Farbpaletten), Logo & Windows-Titelleiste** | Unabhängige Themes (*Holo Glass*, *OLED Neon*, *Racing Red*, *Nordic Ice*, *Esport Neon*, *Industrial*, *Auto Light*) für Desktop-App vs. Besucher-Web — inklusive passendem App-Logo, Windows-Taskbar-Icon und Titelleisten-Farbe (DWM). | `Settings -> 1. GUI & Erscheinungsbild` |
| **Konfigurations-Backup (`simulator_config.json`)** | Exportiert und importiert komplette Hardware-Timings, Presets & Achsen-Gains als JSON-Datei. | `Settings -> 3. Backup & Reset` |
| **1-PC Test- & Demo-Labor (Virtuelle Handys)** | 1-Klick Seeding für Messe-Queue, 8-Spieler K.O.-Turnier, Battle-Zoom-Spur & Öffnen virtueller Handy-Tickets ohne Smartphones ([Test-Guide](11_Komplett_Test_Guide_Ohne_Handys.md)). | `Settings -> 4. Test- & Demo-Labor (1-PC)` |
| **Interaktives 18-Schritte App-Tutorial** | Navigiert automatisch durch jeden Tab & Sub-Tab, hebt das jeweilige Live-Element mit einem Spotlight hervor und erklärt die Bedienung direkt am Objekt. | `Settings -> 1. GUI -> Interaktives Tutorial starten` |
