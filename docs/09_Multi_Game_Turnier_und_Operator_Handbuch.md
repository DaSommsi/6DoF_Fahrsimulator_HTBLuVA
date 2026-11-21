# HEXADRIVE Handbuch: Multi-Game, 2D Streckenkarte, Turnier-Modus & Operator-Tools

Dieses Handbuch erklärt verständlich (**für Standpersonal, Lehrkräfte, Schüler und Entwickler gleichermaßen**) alle erweiterten Funktionen ab dem HEXADRIVE Major-Upgrade:

1. **Multi-Game Support** (F1 23/24, Assetto Corsa Competizione, EA Sports WRC, Forza Motorsport, Generic UDP)
2. **Kinder-Aufschwing-Schutz, Washout & Preset-Motorgeschwindigkeit (50:1 Getriebe)**
3. **Live 2D Streckenkarte, #1 Ghost-Vergleich & Dynamischer ±120m Battle-Zoom**
4. **Eigenständiger Turnier-Modus (6 Modi, 1v1 Ghost Duell, SVG Turnierbaum)**
5. **Variable Standpause, Geführter 10s Systemcheck, Watchdog, Hotkeys & Handy-Ping**
6. **Digital Twin 2.0 (Multi-Game Autopilot, CSV-Replay, A/B Ghost, 6-Kanal Oszilloskop)**

---

## 1. Multi-Game Support & Spielauswahl

Im Desktop Hub (`/app`) lässt sich im **Dashboard** oder unter **SimTools Studio → 1. Port & Hardware** jederzeit das aktive Spiel auswählen:

| Spiel | Protokoll / Port | Besonderheiten |
| :--- | :--- | :--- |
| **F1 24 / F1 23** | UDP `4123` | Vollautomatische Runden-, Out-Lap-, Sektor- (`S1–S3`), Track-Sync- & Restart-Makro-Steuerung + Win32 HUD. |
| **Assetto Corsa Competizione (ACC)** | Windows Shared Memory (`acpmf_physics`) + UDP `9000` | Automatischer GT3 Curb- & Reifen-Vibrationsextraktor; funktioniert lokal ohne Port-Konfiguration über Shared Memory. |
| **EA Sports WRC / DiRT Rally** | Codemasters Binary UDP `20777` | Punkt-zu-Punkt-Etappen (`isPointToPoint=True`), Schotter-/Sprung-Heave-Verstärkung & lineare Etappenkarte. |
| **Forza Motorsport / Generic JSON** | UDP `5300` / JSON UDP `4125` | Ideal für weitere Rennspiele, MATLAB/Simulink oder eigene Tests (`{"gLong": -1.5, "gLat": 1.2, ...}`). |

> **Anleitung für neue Spiele:** Für KI-Agenten und Entwickler existiert eine eigene Schritt-für-Schritt-Spezifikation unter [../.agent/skills/hexadrive-game-integration/SKILL.md](../.agent/skills/hexadrive-game-integration/SKILL.md).

---

## 2. Motorgeschwindigkeit pro Preset & Kinder-Aufschwing-Schutz

### Exakte 50:1 Getriebe- & Stepper-Mathematik

Auf der ESP32-Firmware (`src/MotorController.cpp`) entspricht **1 Motor-Signal-Periode** (`2 × intervalUs`) genau **1/40 Umdrehung der Motorwelle** (`MOTOR_MAX_STEP_RESOLUTION = 200` × `1/16` Microstep / `MOTOR_STEPS_PER_SIGNAL = 80`).  
Durch das **50:1 Untersetzungsgetriebe** benötigt eine volle Kurbelarm-Umdrehung am Abtrieb `40 × 50 = 2000 Impulse`:

$$\omega_{\text{Abtrieb}}\,[^{\circ}/\text{s}] = \frac{1.000.000}{2 \cdot \text{intervalUs}} \cdot \frac{360^{\circ}}{2000} = \frac{90.000}{\text{intervalUs}}$$

| Preset | Lauf-Intervall | Kurbel-Drehgeschwindigkeit | Firmware Safe-Cap Auslastung | Einsatzbereich |
| :--- | :--- | :--- | :--- | :--- |
| **Sanft / Besucher** | `3800 µs` | `23,7 °/s` | ~26 % | Kinder, Erstfahrer, empfindliche Gäste |
| **Standard** | `3200 µs` | `28,1 °/s` | ~31 % | Klassischer Messebetrieb |
| **Intensiv / Racer** | `2800 µs` | `32,1 °/s` | ~36 % | Erfahrene Simracer |
| **Ferner Modus** | `2200 µs` | `40,9 °/s` | ~45 % | Maximale Dynamik bei sicherer Hardware-Reserve |
| **Firmware-Limit** | `1000 µs` | `90,0 °/s` (`0,25 U/s`) | 100 % Ceiling | Hartes ESP32 Schutzlimit (Anti-Step-Loss) |
| **1,0 U/s Theoretisch** | `250 µs` | `360,0 °/s` (`3000 RPM` Motor) | Nur theoretisch | Würde ohne Lastabregelung Schrittverluste riskieren |

Die Motorgeschwindigkeit (`runningIntervalUs` & `transitIntervalUs`) ist nun **direkt pro Preset gespeichert** — beim Umschalten zwischen *Sanft / Besucher* und *Ferner Modus* passt sich die Hardware-Geschwindigkeit automatisch mit an.

### Schutz- & Komfortfilter (Einstellbar unter SimTools → 2. Presets & Tuning)

1. **Anti-Oscillation (Kinder Lenk-Pendel-Schutz):** Erkennt schnelles Hin- und Herlenken (`>= 3` Richtungswechsel in `1,8 s`) und dämpft die Querkräfte weich auf `35%`, bis sich die Fahrt beruhigt. Normale Kurven bleiben zu **100%** ungedämpft.
2. **Anti-Pogo (Gas/Bremse Hüpf-Schutz + Slew-Cap):** Dämpft hektisches Gas/Brems-Pumpen und begrenzt die maximale Winkelgeschwindigkeit (`rad/s`), sodass die Plattform nie unkontrolliert zu springen beginnt.
3. **Washout Filter:** Führt dauerhafte Fliehkräfte in langen Kurven (z.B. Parabolica / Blanchimont) unmerklich zurück in die Plattformmitte, damit voller Hub für plötzliche Bremspunkte frei bleibt.
4. **Road/Curb Texture, RPM-Vibration, Speed-Scaling, Soft-Ramp & Soft-Knee:** Spürbare Kerbs/Schotterwellen, sanftes Anfahren nach dem Homing sowie weiche Kompression auf den äußeren 12% vor dem Endanschlag.

---

## 3. Live 2D Streckenkarte & Dynamischer Battle-Zoom

- **Selbstlernend in allen Modi (inkl. `FREE_PLAY`):** `TrackMapBuilder` sammelt `worldX / worldZ` in `10 m`-Buckets über alle Fahrer und Betriebsmodi (`FREE_PLAY`, `MESSE`, `TURNIER`) hinweg. Bereits während freier Runden im `FREE_PLAY`-Modus werden Segmente automatisch in SQLite gesichert und abgeschlossene Bestrunden ohne Session-Ende als `#1 Rekord`-Ghost übernommen. Ab der 2. Fahrt werden Ausreißer (`> 25 m` neben der Ideallinie / Kiesbett) ignoriert. Bis die erste reale Runde aufgezeichnet ist, zeigt das System eine saubere Referenz-Kontur der gewählten Strecke an.
- **Live 2-Punkte-Vergleich (60 FPS):** Auf **Stand-TV (`/tv`)**, im **Dashboard (`/app`)** und im **Control Center (`/`)** fahren der **aktuelle Fahrer (Grün)** und der **#1 Tagesrekord-Ghost (Cyan)** (bzw. im Turnier der direkte Gegner!) gleichzeitig gegeneinander.
- **Dynamischer ±120m Battle-Zoom:** Sobald der Abstand `< 0,65 s` (oder `< 45 m`) beträgt — oder manuell über *"Lupe: Immer An"* — erscheint oben rechts automatisch eine **±120 m Vergrößerungslupe**, damit Zuschauer am Messestand Zentimeter-Abstände sofort erkennen.
- **Zurücksetzen:** Über den Button **„Karte neu anlernen“** werden gespeicherte Buckets & Ghost für die aktuelle Strecke sauber geleert.
- **Stand-TV Upgrades:** Live-Cockpit-Leiste (Speed, Gang, Gas/Bremse, `S1–S3` in Lila/Grün/Gelb), 8-Sekunden Vollbild-Banner bei **„NEUER STRECKENREKORD!“** und automatischer **Idle Attract Mode** (wechselt bei leerem Cockpit alle 18s den Fokus zwischen Karte, Bestenliste und QR Check-in).

---

## 4. Eigenständiger Turnier-Modus (6 Formate)

Der Modus **`TURNIER`** ist **komplett unabhängig vom regulären `MESSE`-Betrieb** (eigene Anmeldung, eigene SQLite-Tabellen, eigenes Preset-Lock):

1. **Qualifying + K.O.-Baum (`QUALI_KO`)** — offene Quali-Zeiten -> automatisches Seeding `1 vs N` (mit automatischen Freilosen / BYEs).
2. **Direktes 1v1 K.O. (`DIRECT_KO`)** — sofortiger K.O.-Turnierbaum.
3. **Time-Attack Shootout (`TIME_ATTACK`)** — Zeitjagd-Wertung über definierte Läufe.
4. **Team / Klassen-Cup (`TEAM_CUP`)** — Durchschnitt & Bestzeit je Schulklasse / Abteilung (z.B. `4AHET` vs `4BHET`).
5. **Eliminator (`ELIMINATOR`)** — pro Runde scheiden die Langsamsten automatisch aus bis zum Finale.
6. **King of the Hill (`KING_OF_THE_HILL`)** — Herausforderer fahren 1-gegen-1 gegen den aktuellen Thron-Inhaber.

### DAU-Bedienung in 3 Schritten (/app → „Turnier“)

1. **Turnier-Assistent:** Name, Format, Preset-Lock & Regel (*+2.0s Zeitstrafe* oder *DQ bei Track-Limit*) wählen -> **„Turnier starten“** klicken.
2. **Anmeldung:** Besucher melden sich per QR auf `/checkin` (automatisch als Turnier-Anmeldung!) oder direkt durch Standpersonal an.
3. **Einziger Hauptbutton (Grün):** Immer wieder **„Nächsten Lauf starten“** klicken -> Fahrer A legt Zeit + Ghost vor -> danach startet per Klick Fahrer B im **1v1 Hot-Seat Ghost Duel** direkt gegen Fahrer A's Ghost auf Strecke & TV! Bei Absturz/Unfall genügt 1 Klick auf **„Match wiederholen (Re-Run)“**.
4. **Podium & Pokal-Grafik:** Die Gewinner erhalten auf `/ticket/{token}` automatisch eine **Gold / Silber / Bronze Podium-Share-Card** (`9:16 PNG`).

---

## 5. Operator-Tools für den hektischen Messe-Alltag

| Tool | Wo | Funktion (DAU-sicher) |
| :--- | :--- | :--- |
| **Variable Standpause** | `/app` → Messe, `/` Admin | Quick-Buttons (`5 / 10 / 15 / 30 Min` + `1–120 Min`), Grund-Text, optional Check-in während Pause erlauben, Live `MM:SS` Countdown-Banner auf TV & Handy + Auto-Park der Plattform. |
| **10s Pre-Flight Systemcheck** | `/app` → Messe, `/` Admin | Prüft ESP32, 6x Sensoren, UDP, MOZA & Ngrok, fährt sanftes 4s Test-Manöver (`Pitch/Roll/Heave`) -> Operator bestätigt mit **„Bewegung sauber — Freigeben ✓“**. |
| **Live Hardware Watchdog** | Header in `/app` (`WATCHDOG`) | Warnt sofort rot, falls während `RACING` die ESP-Verbindung reißt, E-Stop fällt oder `0 Hz` UDP anliegt. |
| **„Ich stehe am Stand ✓“** | `/ticket/{token}` (Handy) | Aufgerufene Gäste melden sich mit 1 Tap am Handy -> Operator sieht einen grünen **`Am Stand ✓`**-Badge in der Queue. |
| **1-Klick „Später & Nächsten“** | `/app` → Messe, `/` Admin | Schiebt einen fehlenden Gast ans Ende zurück **und** ruft in einem einzigen Klick sofort den Nächsten auf. |
| **Live Nick & Preset Edit** | Queue-Tabelle (`Edit` / Preset) | Korrigiert Tippfehler oder zu starkes/schwaches Preset sogar noch **während der Gast bereits fährt**. |
| **Operator Hotkeys (abschaltbar)** | `Hotkeys F8–F12` Toggle | `F8` = Nächsten laden, `F9` = Bestätigen/Start, `F10` = 5m Pause, `F12` = NOT-STOPP (in Eingabefeldern automatisch gesperrt). |
| **Erweiterte Tagesstatistik** | Datenbank → DSGVO & Pflege | Zeigt gefahrene Kilometer, Gesamt-Runden und Durchsatz (`Fahrer / Stunde`). |

---

## 6. Digital Twin 2.0 (/app → Digital Twin oder `/dev-sim`)

- **A/B Wireframe Ghost:** Zeigt die **ungefilterte Roh-Pose (gestrichelt Cyan)** gleichzeitig zur **gedämpften Plattform-Pose** — ideal, um Washout und Kinder-Aufschwing-Schutz visuell zu prüfen.
- **CSV-Replay Player (`Modus 4`):** Spielt gespeicherte Fahrt-Traces (`0.25x`, `0.5x`, `1.0x`, `2.0x`) durch die Kinematik.
- **Multi-Game Autopilot:** Wechselt synthetische G-Kraft-Signaturen live zwischen **F1 24**, **GT3 (ACC)** und **Rallye (WRC)**.
- **6-Kanal Live Oszilloskop & Step-Loss Wächter:** Plottet `M1–M6` Echtzeitkurven und warnt sofort gelb/rot bei Annäherung an die `90 °/s` (`1000 µs`) Stepper-Grenze.
