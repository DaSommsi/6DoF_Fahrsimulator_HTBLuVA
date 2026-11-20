# 08 — Master Spezifikation, Motor-Berechnung & Ausbau-Roadmap

Dieses Dokument hält die vollständige Anforderungsspezifikation, die physikalische Berechnung der maximalen Motor-/Signalgeschwindigkeit sowie den 4-phasigen modularen Ausbauplan für **HEXADRIVE** fest.

---

## 1. Verbindliche Berechnung: Maximale Motor- & Signalgeschwindigkeit (50:1 Getriebe)

Aus den Firmware-Konstanten in [`include/Config.h`](../include/Config.h) und [`src/MotorController.cpp`](../src/MotorController.cpp):

* `MOTOR_MAX_STEP_RESOLUTION = 500_000` Encoder-Inkremente pro $360^\circ$-Umdrehung am **Getriebeausgang (Kurbelarm)**
* `MOTOR_STEPS_PER_SIGNAL = 250` (elektronische Getriebe-Untersetzung: $1\text{ ESP32-Puls} = 250\text{ Steps}$)
* **Pulse pro voller Umdrehung am Kurbelarm (nach 50:1-Getriebe):**
  $$\frac{500.000}{250} = \mathbf{2.000\text{ Pulse/Umdrehung}} \quad \left(0{,}18^\circ = 0{,}0031416\text{ rad pro Puls}\right)$$
* **Pulse pro voller Motorwellenumdrehung (vor 50:1-Getriebe):**
  $$\frac{2.000}{50} = \mathbf{40\text{ Pulse/Motorumdrehung}}$$
* **Echte Pulsfrequenz aus `runningIntervalUs`:** Weil `updatePulses()` alle `intervalUs` µs den Pegel umschaltet (`LOW -> HIGH -> LOW` = `2 × intervalUs`), gilt:
  $$f_{\text{step}} = \frac{1.000.000}{2 \times \text{intervalUs}}\text{ [Hz]}$$
  $$\omega_{\text{Arm}}\text{ [rad/s]} = f_{\text{step}} \cdot 0{,}00314159, \qquad v_{\text{Hub}}\text{ [mm/s]} = \omega_{\text{Arm}} \cdot 375\text{ mm}$$

| Modus / Grenze | `intervalUs` | Pulsfrequenz $f_{\text{step}}$ | Kurbelarm (nach 50:1) | Hub-Geschw. | Motorwelle (vor 50:1) |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Sanft / Besucher** *(Preset)* | `3.800 µs` | `131,6 Hz` | `23,7 °/s` (`0,066 U/s`) | `~155 mm/s` | `197 U/min` (`3,3 U/s`) |
| **Standard** *(Preset)* | `3.200 µs` | `156,3 Hz` | `28,1 °/s` (`0,078 U/s`) | `~184 mm/s` | `234 U/min` (`3,9 U/s`) |
| **Intensiv / Racer** *(Preset)* | `2.500 µs` | `200,0 Hz` | `36,0 °/s` (`0,100 U/s`) | `~236 mm/s` | `300 U/min` (`5,0 U/s`) |
| **Ferner Modus** *(Preset)* | `1.800 µs` | `277,8 Hz` | `50,0 °/s` (`0,139 U/s`) | `~327 mm/s` | `417 U/min` (`6,9 U/s`) |
| **Firmware Safety Cap** (`MotorController.cpp`) | **`1.000 µs`** | **`500,0 Hz`** | **`90,0 °/s` (`0,250 U/s`)** | **`~589 mm/s`** | **`750 U/min` (`12,5 U/s`)** |
| **Mechanisches Servo-Max (`1 U/s` am Arm = `3000 U/min` Motor)** | `250 µs` | `2.000 Hz` | `360 °/s` (`1,00 U/s`) | `~2.356 mm/s` | `3.000 U/min` (`50 U/s`) |

---

## 2. Abstimmungs-Ergebnisse & Gesamt-Anforderungen (alle 5 Blöcke)

### Block 1 — Turnier-Modus (Eigenständiger 4. Haupt-Betriebsmodus `TURNIER`)
* **1.1:** Komplett eigenständiger 4. Hauptmodus **`TURNIER`** (unabhängig vom Messe-Modus) + eigener Tab *„Turnier & Events“* in `/app` & `/`.
* **1.2:** 6 Turnier-Formate: `Quali + K.O.-Baum (4/8/16)`, `Direktes 1v1 K.O.-Bracket`, `Time-Attack Shootout`, `Team-/Klassen-Cup`, `Eliminator / Survival`, `King-of-the-Hill (Challenge Champion Ghost)` + interaktiver Turnierbaum auf Website/TV.
* **1.3–1.4:** Anmeldung per QR (`/checkin` schaltet im `TURNIER`-Modus automatisch auf Turnier-Anmeldung) & Operator-Eingabe, Felder pro Modus konfigurierbar (Nickname, optional Team/Klasse, Startnummer).
* **1.5–1.10:** Preset pro Turnier sperrbar (*Einheits-Preset* vs. *Freie Wahl*); Hot-Seat 1v1 (Fahrer B jagt Ghost von Fahrer A); automatisches Seeding nach Quali oder Shuffle; automatische Byes & Lucky Loser; Regelwerk (Track-Limits Ungültig vs. Zeitstrafe +`3.0s`); Rundenanzahl pro Turnier-Phase konfigurierbar.
* **1.11–1.15:** Live K.O.-Baum + 1v1 Matchup Banner + Live-Streckenkarte auf `/tv`; persönlicher Turnier-Status auf `/ticket`; **`Match / Lauf wiederholen (Re-Run)`** für den Operator; Podium-Celebration-Screen + Gold/Silber/Bronze 9:16 Share-Cards; dauerhafte SQLite-Speicherung & Archiv-Export.
* **DAU-Oberfläche:** Einfacher 3-Klick-Assistent und 1 großer grüner Button **„Nächsten Lauf starten“** für den aktuellen Duellanten.

### Block 2 — 6DoF Motion-Physics, Preset Motor-Speed, Washout & Kinder-Aufschwing-Schutz
* **2.1–2.3:** Zuschaltbarer & fein einstellbarer **Anti-Oscillation (Lenk-Pendel-Schutz)** + **Anti-Pogo / Jerk-Limiter (Gas-Brems-Hüpf-Schutz)** mit Live-Dämpfungs-Badge; sowohl im SimTools Studio (`/app`) als auch als 1-Klick-Toggle im Tablet-Admin (`/`).
* **2.4–2.9:** Zuschaltbarer **Washout-Filter** (Tau einstellbar), **Road/Curb-Texture**, **RPM-Vibration**, **Speed-Adaptive Scaling**, **1,2s Soft-Ramp-In/Out**, **Soft-Knee Endlagen-Puffer** sowie **Ansteuer-Geschwindigkeit (`runningIntervalUs`, `transitIntervalUs`) direkt in jedem Preset gespeichert**. (Gear-Shift-Kick weggelassen, da *F1* dies automatisch über G-Last liefert).
* **2.10–2.11:** Live-Diagnose der Filter-Eingriffe & Motorgeschwindigkeit im Studio & Digital Twin.

### Block 4 — Stand-TV (`/tv`), Selbstlernende Multi-Ride 2D-Streckenkarte & Battle-Zoom
* **4.1–4.5:** Selbstlernende 2D-Streckenkarte aus echten Weltkoordinaten (`worldX, worldZ` + `lapDistance`) mit **Multi-Ride Konsens-Glättung** (kombiniert mehrere Runden per Median, sodass ein Ausritt einzelner Fahrer automatisch herausgefiltert wird!), automatische Erkennung *Rundkurs (F1/ACC)* vs. *Punkt-zu-Punkt-Etappe (WRC)* + *Neu-Einlernen*-Button.
* **4.2–4.4 & 4.12:** **2 Live-Punkte** (Aktiver Fahrer vs. Rekord-/Turnier-Ghost) mit `60-FPS`-Interpolation + **Dynamischer Battle-Zoom-Lupe** (zoomt vergrößert auf `±120m` um Fahrer & Ghost, damit `0,05s`-Abstände klar erkennbar sind!). Im Messe-Modus wie im Turnier-Modus sichtbar.
* **4.6–4.11:** Live-Cockpit-Telemetrie am Stand-TV, Sektor-Splits (`S1–S3`), „NEUER STRECKENREKORD!“-Banner, Idle Attract Mode & persistenter SQLite-Ghost.

### Block 6 — Operator-Komfort, Variabler Pausen-Timer & Geführter Systemcheck
* **6.1–6.3:** Variabler Pausen-Timer (`1–120 Min.` + Schnell-Tasten `+5/+10/+15/+30 Min.` + eigener Pausen-Text + Check-in offen/geschlossen Toggle + automatisches Ende/Bereitschaft).
* **6.4:** **Geführter Pre-Flight Systemcheck:** Automatische Prüfung aller 6 Subsysteme (ESP32, 6× Induktiv-Sensoren, Spiel-UDP, MOZA DirectInput, Overlay, DB/Ngrok) + sicheres 4s-Bewegungsmanöver mit Operator-Freigabe.
* **6.5–6.10:** Live Hardware-Watchdog, abschaltbare Operator-Hotkeys (`F8/F9/F10/F12`), Handy-Check-in-Badge *„Ich stehe am Stand ✓“*, 1-Klick *„Später (+ zurück) & Nächsten laden“*, Live-Name/Preset-Edit während der Fahrt, sowie erweiterte **Tages-Statistiken** (Kilometer, Runden, Top-Speed, Peak-G, Durchsatz/h, Preset-%).

### Block 7 — Digital Twin (`/dev-sim`), Multi-Game (F1/ACC/WRC) & Replay
* **7.1–7.3:** Universelle Multi-Game-Architektur (`IGameTelemetrySource`, erweitertes `TelemetrySnapshot` mit Weltkoordinaten/SurfaceRumble/PointToPoint) inkl. Adaptern für **F1 23/24**, **Assetto Corsa Competizione**, **EA Sports WRC** und **Generic JSON UDP**, plus eigener **KI-Skill `.agent/skills/hexadrive-game-integration/SKILL.md`** + Entwickler-Doku.
* **7.4–7.9:** Digital Twin Autopilot für *F1*, *GT3/ACC* und *WRC Rallye*, **CSV-Replay-Player** (`0.25x–2.0x`), **A/B-Drahtgitter-Plattformvergleich**, **Live-6-Kanal-Oszilloskop**, **Motorgeschwindigkeits-/Schrittverlust-Warner**, und **eigene JSON-Test-Szenarien speichern/laden**.

---

## 3. Umsetzungs-Branches (4 Phasen)
1. **`feat/multi-game-and-motion-physics`** (Phase 1: Multi-Game Adapter, Preset-Speeds, Washout & Kinder-Aufschwing-Schutz)
2. **`feat/live-track-map-and-tv-broadcast`** (Phase 2: Multi-Ride Konsens 2D-Streckenkarte, Battle-Zoom-Lupe & `/tv` Live-Telemetrie)
3. **`feat/tournament-mode`** (Phase 3: Turnier-Engine, 6 Formate, K.O.-Baum auf TV & Handy, Gold/Silber/Bronze Share-Cards)
4. **`feat/operator-tools-and-twin-replay`** (Phase 4: Variabler Pausen-Timer, Geführter Systemcheck, Statistiken, Digital Twin CSV-Replay/Oszilloskop/A-B-Ghost, Game-Integration KI-Skill & DAU-Handbücher)
