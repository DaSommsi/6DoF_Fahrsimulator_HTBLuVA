# 02 — Code-Architektur, ESP32-Firmware & Technische Detaildokumentation

Dieses Dokument bietet eine vollständige, tiefgehende technische Dokumentation des gesamten **HEXADRIVE 6DoF Fahrsimulators** – unterteilt in die **Gesamtsystem-Architektur**, die **ESP32 C++ Echtzeit-Firmware**, das **Python High-Level Kontrollsystem**, das **Win32-Cockpit-Overlay**, die **DirectInput-/MOZA-Integration** sowie das **FastAPI/WebSocket Web-Backend**.

---

## 1. Gesamtsystem-Architektur

```mermaid
flowchart TD
    subgraph PC["Simulator-PC — Python High-Level Control Layer"]
        Game["EA Sports F1 23/24 oder F1MockUdpSender"] -->|UDP 4123: Packets 0,1,2,3,6,7| F1Module["F1TelemetryModule (controller/games/f1_telemetry.py)"]
        F1Module -->|UDP Mirror 4124| Vis3D["3D Stewart Visualizer / MATLAB"]
        F1Module -->|gLong, gLat, gVert, YawRate| Kinematics["StewartKinematics (controller/kinematics.py)"]
        ProfMgr["ProfileManager (controller/profile_manager.py)"] <-->|JSON| CfgJson["simulator_config.json"]
        ProfMgr --> Kinematics
        Kinematics -->|6 Servo-Winkel rad| SerialClient["EspSerialClient (controller/serial_client.py)"]
        Engine["AutomatedSessionEngine (controller/session_engine.py)"] <-->|Telemetrie, Delta, Gating| F1Module
        Engine -->|Homing CSTARTX / Park CSTOPX| SerialClient
        Engine -->|Focus, Click, ESC, ENTER| Macros["GameMacroExecutor & WindowsJoystickReader (controller/input_macros.py)"]
        Engine -->|DIPROP_FFGAIN| Wheelbase["WheelbaseManager / MozaWheelbaseAdapter (controller/wheelbase.py)"]
        Engine <-->|Queue, Settings, Auto-Cycle| WebSrv["HexaDriveWebServer (controller/web/server.py)"]
        Hub["HexaDriveControlHubApp (controller/gui/control_hub.py)"] -->|Messe AN/AUS & Auto-Ngrok| WebSrv
        Hub --> Overlay["InGameMiniOverlay (controller/gui/ingame_overlay.py)"]
        Hub --> MotionStudio["SimulatorControlCenterApp (controller/gui/app_window.py)"]
        Overlay <-->|60 Hz Fast State| Engine
    end

    subgraph Hardware["Simulator-Hardware — ESP32 C++ Firmware"]
        SerialClient -->|UART 115200: A..X, S..X, P..X, C..X| SerialProto["SerialProtocol (src/SerialProtocol.cpp)"]
        SerialProto -->|Command Events| StateMachine["10-State FSM (src/main.cpp)"]
        Buttons["Taster (Start GPIO 23, Stop GPIO 22)"] --> StateMachine
        EStop["Not-Aus Pilztaster (GPIO 21)"] -->|IRAM_ATTR Interrupt| EStopHandler["onEStopInterrupt()"]
        EStopHandler -->|Sofortiger Abbruch| MotorCtrl["MotorController (src/MotorController.cpp)"]
        StateMachine --> MotorCtrl
        MotorCtrl -->|SPI Bus: 16-Bit GPIOAB| MCP["MCP23S17 Port Expander"]
        MCP -->|STEP & DIR Signale| Drivers["6x AC-Servoverstärker / Motorendstufen"]
        Sensors["6x Induktivsensoren (GPIO 32..39)"] -->|Homing Active LOW| MotorCtrl
        StateMachine -->|UART 250 ms: STAT:...| SerialClient
    end
```

---

## 2. ESP32 C++ Echtzeit-Firmware (`include/` & `src/`)

Die Firmware läuft auf einem **ESP32 DevKit v1** (Arduino-Framework über PlatformIO, [`platformio.ini`](../platformio.ini)) und ist strikt **nicht-blockierend** ausgelegt (`delay()` wird in der Hauptschleife vermieden), damit die Schrittpuls-Erzeugung für alle 6 Achsen ohne Jitter im Mikrosekunden-Raster arbeitet.

### A) Hardware-Konfiguration & Pinout ([`include/Config.h`](../include/Config.h))

| Komponente | Pins / Konstanten | Funktion & Besonderheit |
| :--- | :--- | :--- |
| **SPI-Bus (ESP32 ↔ MCP23S17)** | `MISO=12`, `MOSI=13`, `SCK=14`, `CS=15` | Schnelle 16-Bit-Registerausgabe (`GPIOAB`) für alle 6 STEP- & DIR-Signale in einem einzigen SPI-Transfer. |
| **Not-Aus-Taster** | `E_STOP_GPIO = 21` | Hardware-Interrupt (`IRAM_ATTR`), bricht Bewegungen sofort ab und setzt `STATE_ERROR`. |
| **Bedientaster** | `STOP_BUTTON_GPIO = 22`, `START_BUTTON_GPIO = 23` | Entprellt (`DEBOUNCE_DELAY_MS = 50`), lösen `STATE_GOTO_BASE` bzw. `STATE_GOTO_HOME` aus. |
| **Status-LED** | `STATUS_LED_GPIO = 25` | Visuelle Rückmeldung direkt am Schaltkasten. |
| **6x Induktive Endschalter** | `{33, 32, 35, 34, 39, 36}` | Active LOW mit externem Pullup; erkennen die obere Referenzposition beim Homing. |
| **MCP23S17 STEP-Pins** | `PWM_PINS[6] = {0..5}` (`GPA0..GPA5`) | Rechteck-Schrittimpulse für Achse 0–5. |
| **MCP23S17 DIR-Pins** | `DIRECTION_PINS[6] = {6..11}` (`GPA6..GPB3`) | Drehrichtung pro Motor. |
| **Motor-Spiegelung** | `ODD_MOTOR[6] = {1, 0, 1, 0, 1, 0}` | Berücksichtigt die paarweise gespiegelte Montage der Kurbelarme. |

#### Schrittauflösung & mechanische Sicherheitsgrenzen
* **Auflösung:**
  $$\text{RAD\_PER\_SIGNAL} = \frac{\text{MOTOR\_STEPS\_PER\_SIGNAL}}{\text{MOTOR\_MAX\_STEP\_RESOLUTION}} \cdot 2\pi = \frac{250}{500000} \cdot 2\pi \approx 0{,}00314159\text{ rad} \approx 0{,}18^\circ$$
* **Mechanische Hard-Limits:**
  * `MIN_SAFE_ANGLE_RAD = -0.95f` (unterer mechanischer Anschlag / Einstiegsbereich)
  * `MAX_SAFE_ANGLE_RAD = +1.55f` (oberer mechanischer Anschlag unter den Sensoren)
  * `MAX_STEP_CHANGE_RAD = 0.20f` (maximaler Sollwertsprung pro Paket zur Entlastung der Antriebe)

---

### B) Motorsteuerung & Drift-Prävention ([`MotorController`](../include/MotorController.h) / [`MotorController.cpp`](../src/MotorController.cpp))

In einer Stewart-Plattform führt selbst ein kleiner Schrittverlust an einer Achse über die Zeit zu Schiefstand. Die Firmware verhindert Drift durch drei Maßnahmen:

1. **Flankensymmetrische Pulserzeugung (`updatePulses()`):**
   * Schritte werden exakt auf der **steigenden Flanke** gezählt (`_pwmState[i] == true`).
   * Ein Motor wird **ausschließlich auf der fallenden Flanke** deaktiviert (`_motorActive[i] = false`), sobald die Zielschrittzahl erreicht ist. Jeder gezählte Impuls kommt vollständig am Servoverstärker an.
2. **DIR-Setup-Time vor erstem Puls (`calculateDirectionAndTarget()`):**
   * Das Richtungssignal wird atomar ins SPI-Register geschrieben, *bevor* der erste STEP-Impuls erzeugt wird (Setup-Time Compliance von Servoendstufen).
3. **Proportionale Achsensynchronisation (`updateSyncIntervals()`):**
   * Für alle 6 Motoren wird die Winkeldifferenz $\Delta_i = |\text{target}_i - \text{current}_i|$ bestimmt.
   * Die Achse mit dem größten Verfahrweg $\Delta_{\max}$ läuft mit dem konfigurierten `_runningIntervalUs`.
   * Alle kürzeren Achsen werden zeitlich gestreckt ($\text{interval}_i = \text{runningIntervalUs} \cdot \Delta_{\max} / \Delta_i$, gedeckelt durch `MAX_SYNC_INTERVAL_US = 25000`).
   * Ergebnis: **Alle 6 Kurbelarme erreichen ihr Ziel exakt gleichzeitig**, was Taumelbewegungen verhindert.
4. **Live-Konfiguration ohne Neu-Flashen:**
   * `setSpeedConfig(runningUs, transitUs, homeUs)` und `setPositionConfig(normalRad, baseRad)` aktualisieren Geschwindigkeiten und Park-/Neutralwinkel direkt im RAM.

---

### C) 10-Zustands-Automat (`SystemState` in [`src/main.cpp`](../src/main.cpp))

```text
  [CSTARTX / Start-Taster]
             │
             ▼
     STATE_GOTO_HOME ──► STATE_WAIT_FOR_HOME (alle 6 Induktivsensoren erreicht)
                                 │
                                 ▼
     STATE_GOTO_NORMAL ──► STATE_GOING_NORMAL ──► STATE_RUNNING (akzeptiert A...-Frames)
                                                       │
             ┌─────────────────────────────────────────┘
             ▼ [CSTOPX / Stop-Taster]
     STATE_GOTO_BASE ──► STATE_GOING_BASE ──► STATE_AT_BASE (Einstiegsposition)

  [E-Stop GPIO 21 (IRAM_ATTR Interrupt)] ──► STATE_ERROR (sofortiger Puls-Stopp)
```

* **`sendStatusTelemetry()`** sendet alle `250 ms` sowie bei jedem Zustandswechsel blockierungsfrei (prüft `Serial.availableForWrite() >= 80`), sodass die serielle Ausgabe niemals die Motor-Timing-Schleife ausbremst.

---

### D) ASCII-UART-Protokoll ([`SerialProtocol.h`](../include/SerialProtocol.h) / [`SerialProtocol.cpp`](../src/SerialProtocol.cpp))

Alle Befehle laufen über **115200 Baud** und enden mit `X` oder `\n` (Ringpuffer in `pollIncoming()`):

| Richtung | Telegramm | Beispiel | Bedeutung |
| :--- | :--- | :--- | :--- |
| **PC → ESP32** | `A<w0>,<w1>,<w2>,<w3>,<w4>,<w5>X` | `A0.1000,0.1250,0.0890,0.1100,0.0950,0.1050X` | 6 Sollwinkel in Radiant (`STATE_RUNNING`). |
| **PC → ESP32** | `S<runUs>,<transUs>,<homeUs>X` | `S2800,3000,3250X` | Live-Schrittintervalle in Mikrosekunden (kleiner = schneller). |
| **PC → ESP32** | `P<normRad>,<baseRad>X` | `P0.1000,-0.8500X` | Normal- und untere Einstiegsposition in Radiant. |
| **PC → ESP32** | `CSTARTX` | `CSTARTX` | Startet Referenzfahrt (`Homing → Normal → Running`). |
| **PC → ESP32** | `CSTOPX` | `CSTOPX` | Fährt Plattform geordnet in die Einstiegsposition (`Base`). |
| **PC → ESP32** | `CSTATX` | `CSTATX` | Fordert sofortiges `STAT:`-Telegramm an. |
| **ESP32 → PC** | `STAT:<id>,<homed>,<estop>,<sens>,<m0>..<m5>` | `STAT:4,1,0,0,0.100,0.100,...` | Zyklischer Hardware-Status (`stateId`, Homed, E-Stop, Sensormaske, 6 Istwinkel). |

---

## 3. Python High-Level Control Layer (`controller/`)

### A) Geometrie, Kinematik & Motion-Cueing ([`controller/kinematics.py`](../controller/kinematics.py), [`controller/config.py`](../controller/config.py))

* **Geometrie-Konstanten:** Ruhedistanz $z_0 = 70{,}0\text{ cm}$, Kurbelarm $a = 37{,}5\text{ cm}$, Koppelstange $d = 72{,}0\text{ cm}$, Kurbelwinkel $\beta = (30^\circ, 90^\circ, 150^\circ, 210^\circ, 270^\circ, 330^\circ)$.
* **Analytische Inverse Kinematik (`calculateServoAnglesRad(pose)`):**
  1. Rotationsmatrix $R = R_z(\psi) \cdot R_x(\theta) \cdot R_y(\phi)$ aus Roll $\phi$, Pitch $\theta$, Yaw $\psi$.
  2. Obere Gelenkpunkte im Basissystem: $P_i = T + R \cdot p_i$ ($i = 0 \dots 5$).
  3. Analytische Schnittpunktgleichung $\|P_i - A_i(\alpha_i)\|^2 = d^2$ per $\arctan2$ in `_computeSingleServoAngle()`.
* **Motion-Cueing (`convertTelemetryToPose()`):**
  * Übersetzt Längs-G ($g_{\text{long}}$), Quer-G ($g_{\text{lat}}$), Vertikal-G ($g_{\text{vert}}$) und Gierrate ($\dot{\psi}$) in sichere Plattform-Posen (**Tilt-Coordination** für anhaltende Brems-/Kurvenkräfte + Tiefpass-Glättung $y_t = y_{t-1} + \alpha(x_t - y_{t-1})$ mit `smoothingAlpha`).
  * Workspace-Limits: Surge/Sway $\pm 9{,}0\text{ cm}$, Heave $\pm 8{,}0\text{ cm}$, Roll/Pitch/Yaw $\pm 22{,}0^\circ$.

### B) Bidirektionaler UART-Client ([`controller/serial_client.py`](../controller/serial_client.py))

* Thread-sicheres Senden über `threading.Lock()`.
* **Dry-Run-Modus (`allowDryRun=True`):** Ermöglicht vollständigen Betrieb von GUI, Web-Server und Tests ohne angeschlossenen ESP32.
* Parst `STAT:`-Antworten in `EspHardwareStatus` (`stateId`, `stateName`, `isHomed`, `eStopActive`, `sensorMask`, `actualAnglesRad`).
* **CSV-Telemetrie-Logger:** Protokolliert Zeitstempel, G-Kräfte, Posen, Sollwinkel und Istwinkel.

### C) F1 23 / F1 24 Multi-Packet UDP Telemetrie ([`controller/games/f1_telemetry.py`](../controller/games/f1_telemetry.py))

Lauscht im Hintergrund-Thread auf UDP-Port **`4123`** (`DEFAULT_F1_UDP_PORT`) und spiegelt normalisierte Posen/G-Kräfte auf Port **`4124`** (`DEFAULT_MIRROR_UDP_PORT` für 3D-Visualizer und MATLAB). Unterstützt den gemeinsamen 29-Byte-Header (`HEADER_FORMAT = "<HBBBBBQfIIBB"`) für `packetFormat = 2023` und `2024`:

* **Packet `0` (`Motion`):** Extrahiert `gLat`, `gLong`, `gVert`, `yaw`, `pitch`, `roll` und berechnet `yawRate` ($\pm\pi$-korrigiert). Sendet Winkel an den ESP32, sobald `motionStreamingEnabled == True`.
* **Packet `1` (`Session`):** Extrahiert `trackId` (aufgelöst über `F1_TRACK_ID_MAP`), `trackLengthMeters`, `sessionType` und `gamePaused`. Löscht die Strecken-Referenzkarte `_bestLapDistMap` automatisch bei Streckenwechsel.
* **Packet `2` (`LapData`):**
  * Filtert klebrige Vor-Reset-Rundenzeiten (`_staleLastLapMs`) nach Session-Restarts.
  * Speichert 10m-Distanz-Buckets (`_currentLapDistMap` $\rightarrow$ `_bestLapDistMap`) und aktualisiert Sektor-Splits (`S1`, `S2`, `S3`) nur bei echten Zustandsänderungen (`s1Ms != prevS1` / `s2Ms != prevS2`).
  * **3-stufiges Live-Delta (`_computeLiveDeltaLocked(refLapMs)`):**
    1. *Tier 1:* Exakter 10m-Distanz-Bucket-Vergleich skaliert auf `refLapMs` (Session-Best oder Tagesrekord).
    2. *Tier 2:* Sektor-Split- oder Vorrunden-Delta (`_deltaToBestMs`).
    3. *Tier 3:* Validierter Runde-1-Live-Pace-Vergleich (nur bei realistischem Rundenfortschritt $22 \le v_{\text{avg}} \le 95\text{ m/s}$, sodass Out-Lap-Anomalien niemals falsche Zahlen erzeugen).
* **Packet `3` (`Event / BUTN`):** Meldet DirectInput-/UDP-Button-Bitmasken an registrierte Callbacks.
* **Packet `6` (`CarTelemetry`) & Packet `7` (`CarStatus`):** Liefert `speedKmh`, `throttle`, `brake`, `gear`, `engineRpm`, `revLightsPercent`, `drsActive`, `drsAllowed` und `ersPercent`.
* **`F1MockUdpSender` ([`f1_mock_sender.py`](../controller/games/f1_mock_sender.py)):** Erzeugt auf Wunsch einen kompletten 60-Hz-Stream aus Packet `0, 1, 2, 6, 7` für Home-Tests ohne *F1 24*.

### D) Automatisierte Session-Engine & Freizeit-Modus ([`controller/session_engine.py`](../controller/session_engine.py))

Die `AutomatedSessionEngine` läuft mit `20 Hz` (`tickOnce`) und verwaltet alle 6 Zustände (`SessionPhase`):

1. **`IDLE`:**
   * **Freizeit-Modus (`enterFreePlayMode()`, `operatingMode = "FREE_PLAY"`):** Deaktiviert Queue-Auto-Zyklus, aktiviert `motionStreamingEnabled = True`, startet F1-UDP-Listener und sendet `CSTARTX` an den ESP32 – direktes Fahren wie in SimTools ohne Overlay oder Wartezeit.
   * **Messe-Modus (`enableAutoStartFromIdle()`, `operatingMode = "MESSE"`):** Lädt sofort den nächsten Gast aus der Queue in `WELCOME_PREP` (bzw. wartet automatisch auf den ersten QR-Check-in).
2. **`WELCOME_PREP` (Screen 1):** Plattform bleibt sicher in Parkposition (`motionStreamingEnabled = False`). Gast wählt per Schaltwippen, Tastatur oder Maus eines der Profile (`Sanft / Besucher`, `Standard`, `Intensiv / Racer`, `Ferner Modus`).
3. **`HOMING_WAIT` (Screen 2):** Zeigt Sicherheitseinweisung + Not-Stopp-Hinweis, während `CSTARTX` den ESP32 parallel referenziert. Sobald `stateId == 5` (oder Timeout + Bestätigung), erfolgt der Übergang in `RACING`.
4. **`RACING` (Fahren + 5-Zonen HUD):**
   * Schaltet Overlay auf Click-Through (`WS_EX_TRANSPARENT`), fokussiert *F1 24* (`focusGameWindow` + `sendMouseLeftClick` + `ENTER`), aktiviert `motionStreamingEnabled = True` und ruft danach `resetSessionCounters()`.
   * Unterscheidet Out-Lap vs. gezeitete Runden (über `countOutLap`, `finishedLapNum > _initialLapNum` sowie `droveFullLapFromStart`), erkennt Track-Limits (`_prevLapInvalid`) und Terminal-DNF (`resultStatus` `4, 5, 7`).
5. **`SESSION_END` (`15 s` Ergebnis-Screen):** Sendet einmalig `ESC` (Pause exakt auf *„Session neu starten“*), neutralisiert und senkt die Plattform per `CSTOPX`, speichert die Bestzeit in SQLite und schaltet nach `15 s` bei aktivem `autoCycleEnabled` automatisch zum nächsten Fahrer.
6. **`EMERGENCY_STOP`:** Sofortiges Stoppen aller Bewegungen, Game-Pause und roter Alarm-Screen bei physischem E-Stop (`GPIO 21` / `stateId == 9`) oder digitalem Not-Stopp.

### E) Win32 Per-Pixel-Alpha Overlay ([`controller/gui/ingame_overlay.py`](../controller/gui/ingame_overlay.py))

* **`_Win32LayeredSurface` (`UpdateLayeredWindow` / `ULW_ALPHA`):** Rendert echte 32-Bit-RGBA-Bilder (Pillow) pixelgenau mit weichem Alpha-Blending und Neon-Glows über *F1 24* – ohne hässliche Chroma-Key-Treppenkanten.
* **`WS_EX_TRANSPARENT | WS_EX_NOACTIVATE`:** Im Fahrbetrieb (`RACING` / `IDLE`) gehen alle Mausklicks und Tastatureingaben verlustfrei direkt an *F1 24*.
* **Template-Caching (`_hudTemplateCache`, `_welcomePlateCache`):** Statische Pod-Rahmen und Hintergrundplatten werden gecacht; pro Frame werden nur dynamische Zahlen, Balken und Glows aktualisiert (`60 Hz` ohne UI-Lag).
* **5-Zonen F1 Broadcast HUD:**
  1. *Oben Links:* `BEST` & Tages-/Strecken-`RECORD` in abgerundeter dunkler Graphit-Kapsel `(18, 22, 29, 242)`.
  2. *Oben Mitte:* Halo-Leiste mit rotem Top-Rim-Glow, Fahrername + Preset-Tag (`STD`/`PRO`/`SOFT`/`MAX`), Rundenanzeige (`OUT` bzw. `1/3`), 3-stufiges Live-Delta samt Balken, laufende Rundenzeit (rot + `INVALID` bei Vergehen) und Session-Countdown.
  3. *Oben Rechts:* `HEXADRIVE 6DoF | <Gain>%` mit leuchtend grünem Status-Punkt.
  4. *Mitte Links (mit 3D-Cockpit-Neigung):* `SECTOR SPLITS` (`S1` Neon-Grün, `S2` Neon-Cyan, `S3` Neon-Magenta), `DRS`-Indikator und Live-`G-FORCE`-Radar.
  5. *Unten Rechts (langgestrecktes Cluster mit 3D-Cockpit-Neigung):* **20 Neon-RPM-Shift-LEDs** (mit `engineRpm`-Fallback), großer Gang + `KM/H`, schmale kontraststarke vertikale `THR`- (Neon-Grün) & `BRK`-Balken (Neon-Rot) sowie `ERS`-Balken.

### F) Lenkrad, Force Feedback & Makros ([`controller/input_macros.py`](../controller/input_macros.py), [`controller/wheelbase.py`](../controller/wheelbase.py))

* **`WindowsJoystickReader` (`winmm.joyGetPosEx` über IDs `0..7`):**
  * Unterstützt nativ **MOZA ES Schaltwippen** (`Button 13` = Bit `12` → `prev`, `Button 14` = Bit `13` → `next`) sowie Standard-Controller-Bits (`0, 4` / `1, 5`), erweiterte Bestätigungstasten (`2, 3, 6, 7, 18..24, 30, 31`) und D-Pad-POV (`27000` / `9000`).
* **`GameMacroExecutor`:**
  * `focusGameWindow("F1 24")` nutzt `AttachThreadInput` + `SetForegroundWindow`, um den Fokus trotz Hintergrund-Thread zuverlässig ins Spiel zu holen.
  * `sendMouseLeftClick()` klickt in die Monitor-Mitte; `sendScanCode()` sendet echte DirectX-Hardware-Scan-Codes (`ESC`, `ENTER`).
* **`MozaWheelbaseAdapter` (`controller/wheelbase.py`):**
  * Setzt per Windows **`dinput8.dll`** (`IDirectInput8W::EnumDevices` $\rightarrow$ `SetProperty(DIPROP_FFGAIN=7, gain*100)`) die Hardware-Force-Feedback-Stärke direkt auf angeschlossenen DirectInput-Wheelbases (z. B. MOZA R9) – auch während *MOZA Pit House* läuft.

### G) Web-Backend, Datenbank & Stand-TV ([`controller/web/`](../controller/web/))

* **`QueueDatabaseManager` (`database.py`):** Thread-sichere SQLite-Datenbank im `WAL`-Modus (`queue_entries`, `lap_records`, `system_settings`, `auth_audit_log`). Speichert Admin-PINs mit `120.000` Iterationen `PBKDF2-HMAC-SHA256` und schützt Login-Routen mit IP-Rate-Limiting (`429` nach 5 Fehlversuchen in 10 min).
* **`HexaDriveWebServer` (`server.py`) & `WebSocketHub` (`ws_hub.py`):** FastAPI + Jinja2-Templates (`/`, `/tv`, `/checkin`, `/ticket/<token>`, `/legal/*`) und getrennte öffentliche/Admin-WebSocket-Kanäle (keine DSGVO-Kontaktdaten in öffentlichen Payloads).
* **`qr_generator.py` & `share_card.py`:** Komplett offlinefähige QR-Code-Generierung (ReportLab + Pillow), Port-4040-Ngrok-Erkennung und `1080×1920` (9:16) Ergebnis-Share-Card-Generator (inkl. Gold/Silber/Bronze Turnier-Podium-Badge).
* **`track_map_builder.py` & `track_map_renderer.js`:** Multi-Ride `10m`-Bucket Konsens-Streckenkarte (`25m` Outlier-Filter), SQLite `track_layouts` & `track_ghosts`, 60 FPS 2-Punkte Ghost-Vergleich sowie dynamische `±120m` Battle-Zoom-Lupe.
* **`tournament_engine.py` & `tournament_ui.js`:** Eigenständige `TURNIER`-State-Machine mit 6 Formaten (`QUALI_KO`, `DIRECT_KO`, `TIME_ATTACK`, `TEAM_CUP`, `ELIMINATOR`, `KING_OF_THE_HILL`), Hot-Seat Ghost Duel und SVG-Turnierbaum.
* **Kinematik & Schutzfilter (`kinematics.py`, `config.py`):** 50:1 Getriebe-Skalierung (`runningIntervalUs`/`transitIntervalUs` pro Preset), `Washout`, `Anti-Oscillation` (Kinder-Pendelschutz), `Anti-Pogo`, `Road/Curb Texture`, `RPM Vibration` und `Soft-Knee`. Siehe [09 — Multi-Game, Turnier & Operator-Handbuch](09_Multi_Game_Turnier_und_Operator_Handbuch.md).
