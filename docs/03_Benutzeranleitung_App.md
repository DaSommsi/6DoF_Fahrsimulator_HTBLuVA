# 03 — Benutzeranleitung: Desktop-Hub (`/app`) & Hardware-Bedienung

Diese Anleitung erklärt jede Ansicht, jeden Reiter und jeden Button des neuen **HEXADRIVE Desktop App Hubs** (`/app`) sowie das Verhalten der physischen Hardware am Simulator.

---

## 1. Vorbereitung & Einschalt-Reihenfolge

1. **Simulator-Hardware einschalten (nur bei realem Plattform-Betrieb):**
   * Hauptschalter am Schaltschrank einschalten.
   * Physischen **Pilz NOT-AUS-Schlagtaster** durch Drehen entriegeln.
   * ESP32 per USB mit dem Simulator-PC verbinden (oder für Home-/Entwicklertests den **1:1 Digital Twin** im Modus *Full System Bridge* nutzen — siehe [07 — Digital Twin Handbuch](07_Digital_Twin_und_Dev_Simulator_Handbuch.md)).
2. **HEXADRIVE starten:**
   ```powershell
   python main_controller.py
   ```
   Die moderne **Holo-Glass Desktop-App** öffnet sich unter `http://127.0.0.1:8000/app` (das Backend für Web-Admin, Stand-TV, F1-UDP `4123` und Ngrok läuft automatisch mit).

---

## 2. Globaler Header & Linke Seitenleiste (immer sichtbar)

### A) Linke Seitenleiste (6 Hauptbereiche + Not-Stopp)
1. **Dashboard:** Kompakte Startübersicht über F1-Telemetrie, 6DoF-Engine, aktives Preset und den aktuell geladenen Fahrer.
2. **SimTools Studio:** Alles rund um COM-Port, UDP-Port, Intensitäts-Presets, G-Kraft-Tuning, Manuelle Pose, Sinus-Test, Einzelmotor-Test, Induktiv-Sensoren und CSV-Logger (vollständig im Hub integriert, kein separates Fenster mehr nötig).
3. **Messe & HUD:** Ablaufsteuerung (`AutomatedSessionEngine`), Runden-/Zeitvorgaben, 5-Zonen Win32-Overlay-Schalter und Stand-TV/Check-in/Ngrok-QR-Links.
4. **Datenbank:** Live-Warteschlange, manueller Fahrer-/VIP-Eintrag, Rundenzeiten-Leaderboard, DSGVO-Anonymisierung und CSV-Export.
5. **Digital Twin:** 1:1-Software-Nachbildung des Simulators (3D Stewart-Plattform, 6 Induktiv-Sensoren, Pilz-Not-Aus-Schaltschrank, Telemetrie-Generator & E2E-Tests) — auch separat unter `/dev-sim` öffenbar.
6. **Settings:** Farb-Themes (getrennt einstellbar für **Desktop-App** vs. **Website/Stand-TV/Handy**), Layout-Stil, Blur, Auto-Reconnect und Backup-Import/Export (`simulator_config.json`).
7. **Turnier:** Eigenständiger Wettbewerbs-Tab (`Quali + K.O.`, `1v1 K.O.`, `Time-Attack`, `Team-Cup`, `Eliminator`, `King of the Hill`) mit **1v1 Hot-Seat Ghost Duel** und SVG-Turnierbaum (siehe [09 — Multi-Game & Turnier-Handbuch](09_Multi_Game_Turnier_und_Operator_Handbuch.md)).
8. **NOT-STOPP (Achteck rot, ganz unten links):** Löst jederzeit sofort `EMERGENCY_STOP` aus (`ESP32`-Motoren halt, Alarm auf allen Screens). Wenn aktiv, verwandelt sich der Button in **NOT-STOPP QUITT.**.

### B) Oberer Header
* **COM-Anzeige, ESP32-Badge & Hardware-Watchdog:** Zeigt COM-Port (`DRY-RUN`, `COM6` oder `VIRTUAL`), Firmware-Zustand (`ESP32: AKTIV`, `NULLUNG`, `NOT-AUS!`) sowie **`WATCHDOG: OK`**.
* **UDP-Badge & Spiel-Auswahl:** Aktuelle Paketrate (F1 24/23, ACC, EA Sports WRC, Generic UDP).
* **Master-Schalter `MESSE` / `FREIZEIT` (plus `TURNIER` & `WARTUNG`):**
  * **`MESSE` (aktiv):** Vollautomatischer Ausstellungs-Ablauf inkl. **Variable Standpause** (`1–120 Min`), **10s Pre-Flight Systemcheck**, **`Später & Nächsten laden`**, **`Am Stand ✓`** Handy-Ping & abschaltbarer **Hotkeys (`F8–F12`)**.
  * **`FREIZEIT` (aus):** Direkter SimTools-Betrieb (`enterFreePlayMode()`): kein Gäste-Overlay, keine Queue-Abhängigkeit — einfach Spiel starten und sofort losfahren.

---

## 3. Was machen die Buttons im Dashboard (`Nächster`, `Bestätigen`, `Beenden`) & im Messe-Tab?

Unten auf dem **Dashboard** (und detaillierter unter **Messe & HUD → Session State-Machine**) steuerst du den Ablauf für Besucher im Cockpit:

| Button | Zustand / Wann drücken? | Was passiert genau im System? |
| :--- | :--- | :--- |
| **`Nächster`** *(bzw. `Nächsten Fahrer laden`)* | Das Cockpit ist frei (`IDLE`) und mindestens 1 Gast steht in der Warteschlange. | 1. Holt den vordersten wartenden Gast aus der SQLite-Warteschlange (`ACTIVE`).<br>2. Schaltet `SessionEngine` auf **`WELCOME_PREP`**.<br>3. Öffnet automatisch das **Vollbild-Begrüßungs-Overlay** über *F1 24* (der Gast wählt `Sanft`, `Standard`, `Racer` oder den versteckten `Fernen Modus`). Die Plattform bleibt solange noch ruhig geparkt! |
| **`Bestätigen`** *(bzw. `Phase bestätigen / Start`)* | Der Fahrer sitzt im Simulator und der Overlay-Countdown (`WELCOME_PREP` oder `HOMING_WAIT`) läuft — der Gast kommt aber gerade nicht an den Lenkrad-Knopf. | • **In Phase `WELCOME_PREP`:** Bestätigt stellvertretend die aktuelle Profilwahl (`ENTER`), aktiviert das Preset + MOZA-FFB und startet sofort **Phase 2 (`HOMING_WAIT`: Sicherheitseinweisung + ESP32 `CSTARTX`-Aufwärtshoming)**.<br>• **In Phase `HOMING_WAIT`:** Bestätigt stellvertretend die Einweisung, sodass sobald die Plattform `RUNNING (State 5)` meldet, das Overlay klick-transparent wird, automatisch ein **`ENTER`** an *F1 24* sendet und **`RACING`** beginnt! |
| **`Beenden`** *(bzw. `Session abbrechen (ESC + Park)`)* | Ein Fahrer möchte abbrechen oder du willst die Fahrt manuell vor Runden-/Zeitende stoppen. | Sendet `ESC` an *F1 24* (pausiert exakt auf „Session neu starten“), sperrt Motion-Streaming, fährt den ESP32 per `CSTOPX` in die sichere untere Einstiegsposition (`-0,78 rad`) und kehrt sauber in `IDLE` zurück (ohne fehlerhafte Zeit ins Leaderboard zu schreiben). |

> [!TIP]
> **Kann ich F1 24 auch einfach ohne Warteschlange fahren?**
> Ja! Stelle oben rechts den Schalter von **`MESSE`** auf **`FREIZEIT`** (oder drücke im Digital Twin auf **`Full System Bridge (Live)`** und **`START`**). Öffne ggf. unter **Messe & HUD → In-Game HUD** das **`Overlay sichtbar`**-Häkchen, starte *F1 24* im Modus *Fenster ohne Rahmen* (`127.0.0.1:4123`, `60 Hz`) und fahre los — das HUD schwebt direkt über dem Spiel und die Plattform reagiert sofort.

---

## 4. Tab `SimTools Studio` (4 Untertabs)

### 4.1 `Hardware & Ports`
* **COM-Port & Baud (`115200`):** `Ports scannen`, `Verbinden`, `Trennen`, `Auto-Reconnect`-Toggle sowie direkte Plattform-Tasten **`ESP START (Homing)`** und **`ESP STOP (Park)`**.
* **Telemetrie-Quelle & UDP-Port:** Spiel-Profil wählen (*F1 24*, *F1 23*), **`F1 UDP Aktiv`** ein-/ausschalten (`Port 4123`), oder **`Mock-F1 60Hz Test`** (inkl. Schalter `Ungültige Runde simulieren` / `DNF simulieren`) für Heimtests ohne Spiel starten.
* **ESP32 Stepper-Timings & Grenzen:** Schrittintervalle (`Running`, `Transit`, `Homing` in `µs`) und `Normal-`/`Base-Position` in Radiant live per **`An ESP32 senden`** in den RAM des ESP32 übertragen (oder **`Werkswerte`** wiederherstellen).

### 4.2 `Presets & Achsen-Tuning`
* Preset auswählen (**Sanft / Besucher**, **Standard**, **Intensiv / Racer**, **Ferner Modus**), **`+ Erstellen`**, **`Speichern`**, **`Löschen`**, **`Werkswerte`**.
* **Master & Signalfilter:** Globale Verstärkung (`Master-Intensität`) und Tiefpass-Glättung (`EMA Smoothing Alpha`: `0.20` = weich, `0.65+` = sehr direkt).
* **Achsen-Intensitäten & Invertierung:** Einzelregler + Invert-Switch für `Pitch`, `Roll`, `Surge`, `Sway`, `Heave`, `Yaw`.
* **Physik & G-Kraft Cueing-Gains:** Feintuning für Brems-/Gas-Nicken (`°/G`), Längs-/Querschub (`cm/G`) und Bodenwellen-Hub (`cm/G`).

### 4.3 `3D & Manueller Test`
* Interaktive **3D-Stewart-Vorschau** (Maus ziehen zum Drehen) + 8 Ein-Klick-Manöver (`Vollbremsung`, `Start-Beschl.`, `Linkskurve`, `Rechtskurve`, `Hub Hoch`, `Hub Runter`, `Neutral-Pos`, `Park-Pos`, `Alle 0`).
* **Manuelle 6DoF-Sollpose:** Direktschieber für alle 6 Achsen (`cm` / `°`), aktiv sobald F1-UDP & Sinus gestoppt sind.
* **Sinus-Wellengenerator:** Periodischer Dauertest wahlbarer Achse, Frequenz (`Hz`) und Amplitude (`cm`/`°`).

### 4.4 `Sensoren, Debug & Log`
* **Einzelmotor-Prüfung (`M1–M6`):** Jeden der 6 Aktuatoren einzeln in `[-0.90 .. +1.50] rad` verfahren oder auf Neutral (`0.10 rad`) setzen.
* **Soll- vs. Ist-Balken & Induktivsensoren (`H1–H6`):** Zeigt den Vergleich zwischen berechneten Python-Zielwinkeln (`cmd`), zurückgemeldeten Ist-Winkeln (`act`) und den 6 oberen Induktiv-Endschaltern.
* **Live UART-Konsole & CSV-Logger:** Rohe ASCII-Befehle (z. B. `CSTATX`) direkt senden, `A...X`-Paket-Logging einschalten oder per **`CSV Starten`** Messdaten nach `logs/telemetry_log_*.csv` aufnehmen.

---

## 5. Weitere Tabs im Überblick (`Messe & HUD`, `Datenbank`, `Settings`)

* **Messe & HUD:**
  * `Session State-Machine`: Phasenanzeige (`IDLE`, `WELCOME_PREP`, `HOMING_WAIT`, `RACING`, `SESSION_END`), Auto-Zyklus-Schalter, Runden-/Zeitlimits, `Vorgaben speichern`, `F1 Restart-Makro testen`.
  * `In-Game HUD`: Live-Delta-Referenz + 5 einzeln zuschaltbare Broadcast-HUD-Zonen + **`Overlay sichtbar`**-Toggle.
  * `Stand-TV & Displays`: Ngrok-Auto-Detect, Live-QR-Vorschau, URL-Kopie sowie Direktlinks zu `/tv`, `/checkin` und `/` (vor-authentifiziert!).
* **Datenbank:**
  * `Aktive Queue`: Fahrer/VIP direkt eintragen (`VIP Priorität` ganz nach vorne), manuelle Queue-Steuerung (`Nächsten aufrufen`, `Fahrt starten`, `Fahrt abschließen`, ▲/▼, No-Show, Ans Ende).
  * `Leaderboard`: Streckenbezogene Bestenliste (Heute vs. All-Time).
  * `Wartung & Export`: CSV-Download, `Tages-Queue leeren` und `DSGVO Anonymisierung ausführen`.
* **Settings (`App & GUI Settings`):**
  * **Interaktives 18-Schritte App-Tutorial:** Ganz oben unter *1. GUI & Erscheinungsbild* startet **`Interaktives Tutorial starten`** eine geführte Live-Tour durch jeden Tab, Sub-Tab und wichtigen Button inklusive Spotlight-Hervorhebung (`Zurück` / `Weiter` / `Beenden` bzw. Pfeiltasten & `ESC`).
  * **Unabhängige Dual-Themes + Logo/Taskbar/Fenster:** Links wählst du das Farb-Theme für die **Desktop-App (`/app`)** inklusive dynamischem App-Logo, Windows-Taskbar-Icon und Titelleisten-Farbe; direkt darunter ein eigenes Farb-Theme für **Website, Stand-TV (`/tv`), Handy-Ticket (`/ticket`), Online-Admin (`/`) & 9:16 Share-Card**!
  * **1-PC Test- & Demo-Labor (`4. Test- & Demo-Labor (1-PC)`):** Füllt auf Knopfdruck Messe-Queue, 8-Spieler K.O.-Turnier, 2D-Streckenkarte und virtuelle Besucher-Handys — komplett ohne Smartphones testbar ([11 — Komplett-Testanleitung](11_Komplett_Test_Guide_Ohne_Handys.md)).
  * Layout-Auswahl, Glas-Unschärfe (`Blur`), Animations-Toggle, `E-STOP Quittieren` und Backup Export/Import (`simulator_config.json`).
  * **Vollständige Feature-Liste:** Alle Funktionen des Simulators findest du kompakt unter [10 — Alle Features Gesamtverzeichnis](10_Alle_Features_Gesamtverzeichnis.md).

---

## 6. Physisches Taster-Verhalten am Simulator

| Taster | Zustand der Plattform | Ausgelöste Aktion |
| :--- | :--- | :--- |
| **START** (Grün · `GPIO 23`) | Ungehomt / Wartet / Nach Not-Aus | Fährt alle 6 Kurbelarme nach oben zu den induktiven Sensoren (`+85°`) $\rightarrow$ senkt in Normalposition (`+0,10 rad`) $\rightarrow$ `AKTIV (RUNNING)`. |
| **STOP** (Rot · `GPIO 22`) | Simulator aktiv (`RUNNING`) | Fährt sanft nach unten in Einstiegsposition (`-0,78 rad`). |
| **STOP** (Rot · `GPIO 22`) | Noch ungehomt (`isHomed = False`) | Fährt zuerst nach oben an alle 6 Induktiv-Sensoren zur Nullpunktreferenzierung und direkt danach ganz nach unten zum Aussteigen. |
| **NOT-AUS** (Pilz · `GPIO 21`) | Jederzeit / Jede Phase | Sofortiger Puls-Stopp aller 6 Achsen (`STATE 9`), `isHomed` wird gelöscht. Zur Wiederinbetriebnahme: Pilz **herausdrehen** und **START** drücken. |
