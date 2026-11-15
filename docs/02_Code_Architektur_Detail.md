# 02 — Code-Architektur & Technische Detaildokumentation

Dieses Dokument bietet eine vollständige, tiefgehende technische Dokumentation der gesamten Software-Architektur – unterteilt in die **ESP32 C++ Firmware** und das **Python High-Level Kontrollsystem**.

---

## 1. Gesamtsystem-Architektur

```mermaid
flowchart TD
    subgraph PC["PC — Python High-Level Control Layer"]
        Game["EA Sports F1 23 / 24 oder F1MockUdpSender"] -->|UDP 4123: Packets 0,1,2,3,6,7| F1Module["F1TelemetryModule (controller/games/f1_telemetry.py)"]
        F1Module -->|UDP Mirror 4124| Vis3D["3D Stewart Visualizer / MATLAB"]
        F1Module -->|gLong, gLat, gVert, YawRate| Kinematics["StewartKinematics (controller/kinematics.py)"]
        Tuning["MotionTuningConfig"] -->|Gains & Filter| Kinematics
        ProfMgr["ProfileManager"] <-->|JSON Persistenz| CfgJson["simulator_config.json"]
        ProfMgr --> Tuning
        Kinematics -->|6 Servo-Sollwinkel rad| SerialClient["EspSerialClient (controller/serial_client.py)"]
        Engine["AutomatedSessionEngine (controller/session_engine.py)"] <-->|Telemetry & Gating| F1Module
        Engine -->|Homing CSTARTX / Park CSTOPX| SerialClient
        Engine -->|ESC / ENTER Scan-Codes| Macros["GameMacroExecutor (controller/input_macros.py)"]
        Engine -->|FFB Level| Wheelbase["WheelbaseManager (controller/wheelbase.py)"]
        Engine <-->|Queue, Settings, Auto-Cycle| WebSrv["HexaDriveWebServer (FastAPI + SQLite WAL + WebSockets)"]
        Hub["HexaDriveControlHubApp (control_hub.py)"] -->|Auto-UDP + Auto-Ngrok| WebSrv
        Hub --> Overlay["InGameMiniOverlay (ingame_overlay.py: 4 Vollbild-Screens + 5-Zonen HUD)"]
        Hub --> MotionStudio["SimulatorControlCenterApp (app_window.py: 4-Tab SimTools)"]
        Overlay <--> Engine
    end

    subgraph Hardware["Simulator Hardware & ESP32 Firmware"]
        SerialClient -->|UART 115200: 'A<w0>..<w5>X', 'S...', 'P...', 'C...'| SerialProto["SerialProtocol (src/SerialProtocol.cpp)"]
        SerialProto -->|Command Events| StateMachine["State Machine (src/main.cpp)"]
        Buttons["Taster (Start GPIO 23, Stop GPIO 22)"] --> StateMachine
        EStop["Not-Aus Taster (GPIO 21)"] -->|Hardware Interrupt| EStopHandler["onEStopInterrupt() (IRAM_ATTR)"]
        EStopHandler -->|Sofortiger Abbruch| MotorCtrl["MotorController (src/MotorController.cpp)"]
        StateMachine --> MotorCtrl
        MotorCtrl -->|SPI Bus: 16 Bit GPIOAB| MCP["MCP23S17 Port Expander"]
        MCP -->|STEP & DIR Signale| Drivers["6x AC-Servoverstärker / Motorendstufen"]
        Sensors["6x Induktivsensoren (GPIO 32, 33, 34, 35, 36, 39)"] -->|Homing Active Low| MotorCtrl
        StateMachine -->|UART: 'STAT:<state>,<homed>,<estop>,<sens>,<act0>..<act5>'| SerialClient
    end
```

---

## 2. ESP32 Firmware (C++ / PlatformIO)

Die Firmware befindet sich in den Verzeichnissen [`include/`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include) und [`src/`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src).

### A) Konfigurations-Header: [Config.h](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/Config.h)
Zentrale Hardware-Pins, Geschwindigkeitsgrenzen und Zustandsdefinitionen:
* **SPI-Pins (ESP32 $\leftrightarrow$ MCP23S17):** `PIN_MISO = 12`, `PIN_MOSI = 13`, `PIN_SCK = 14`, `PIN_CS = 15`.
* **Hardware-Taster & Interrupts:** `E_STOP_GPIO = 21`, `STOP_BUTTON_GPIO = 22`, `START_BUTTON_GPIO = 23`.
* **Induktive Sensoren:** `INDUCTION_SENSOR_PINS[6] = {33, 32, 35, 34, 39, 36}` (Active LOW mit externem Pullup).
* **MCP23S17 Pin-Mapping:**
  * Schritt-Pulse (`PWM_PINS[6] = {0, 1, 2, 3, 4, 5}` $\rightarrow$ MCP GPA0 bis GPA5)
  * Richtungssignale (`DIRECTION_PINS[6] = {6, 7, 8, 9, 10, 11}` $\rightarrow$ MCP GPA6 bis GPB3)
  * `ODD_MOTOR[6] = {1, 0, 1, 0, 1, 0}`: Berücksichtigt die spiegelbildliche Montage der Servoarme.
* **Schrittauflösung & Winkelmathematik:**
  $$\text{RAD\_PER\_SIGNAL} = \frac{\text{MOTOR\_STEPS\_PER\_SIGNAL}}{\text{MOTOR\_MAX\_STEP\_RESOLUTION}} \cdot 2\pi = \frac{250}{500000} \cdot 2\pi \approx 0{,}00314159\text{ rad} \approx 0{,}18^\circ$$
* **Sicherheitsbegrenzungen:**
  * `MIN_SAFE_ANGLE_RAD = -0.95f` (mechanischer Anschlag unten)
  * `MAX_SAFE_ANGLE_RAD = +1.55f` (mechanischer Anschlag oben)

### B) Motorsteuerung: [MotorController.h](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/MotorController.h) & [MotorController.cpp](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp)
Die Klasse [`MotorController`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/MotorController.h#L13) erzeugt nicht-blockierende Schrittpulse und garantiert absolute Driftfreiheit:
* **Schrittverlust-Prävention ([`updatePulses()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp#L248-L290)):**
  * Schritte werden auf der **steigenden Flanke** gezählt (`_pwmState[i] == true`).
  * Ein Motor wird **ausschließlich auf der fallenden Flanke** deaktiviert (`_motorActive[i] = false`), sobald das Ziel erreicht ist. Dadurch wird gewährleistet, dass jeder gezählte Puls in voller Länge als physisches High/Low-Signal am Servoverstärker ankommt.
  * Das Richtungssignal (`DIR`) wird bereits in [`calculateDirectionAndTarget()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp#L294-L308) vor dem ersten Taktimpuls gesetzt (Setup-Time Compliance).
* **Achsensynchronisation ([`updateSyncIntervals()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp#L310-L332)):**
  * Berechnet die Winkeldifferenz $\Delta_i = |\text{target}_i - \text{current}_i|$ für alle 6 Motoren.
  * Die Achse mit dem größten Weg läuft mit der eingestellten `_runningIntervalUs`.
  * Achsen mit kürzeren Wegen werden zeitlich proportional gestreckt:
    $$\text{interval}_i = \text{runningIntervalUs} \cdot \frac{\Delta_{\max}}{\Delta_i}$$
  * Ergebnis: **Alle 6 Motoren beenden ihre Bewegung zum exakt gleichen Zeitpunkt**, was Taumelbewegungen verhindert.
* **Live-Parameteranpassung ohne Neu-Flashen:**
  * [`setSpeedConfig(runningUs, transitUs, homeUs)`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp#L174-L178): Überschreibt die Pulsintervalle live im RAM.
  * [`setPositionConfig(normalRad, baseRad)`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp#L183-L191): Aktualisiert Normal- und Einstiegs-Zielwinkel.

### C) Serielles Protokoll: [SerialProtocol.h](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/SerialProtocol.h) & [SerialProtocol.cpp](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/SerialProtocol.cpp)
Die Klasse [`SerialProtocol`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/SerialProtocol.h#L39) arbeitet komplett nicht-blockierend mit einem Ringpuffer ([`pollIncoming()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/SerialProtocol.cpp#L27-L56)).

Unterstützte ASCII-Frames (Terminiert mit `X` oder `\n`):
1. **Winkel-Telegramm:** `A<w0>,<w1>,<w2>,<w3>,<w4>,<w5>X`
   * Beispiel: `A0.1000,0.1250,0.0890,0.1100,0.0950,0.1050X`
   * Setzt dynamische Zielwinkel in Radiant für den Spielbetrieb.
2. **Geschwindigkeits-Telegramm:** `S<runUs>,<transUs>,<homeUs>X`
   * Beispiel: `S2750,3800,4500X`
3. **Positions-Telegramm:** `P<normRad>,<baseRad>X`
   * Beispiel: `P0.1000,-0.8500X`
4. **Befehls-Telegramme:**
   * `CSTARTX`: Triggert Start-Ablauf (Homing $\rightarrow$ Normal $\rightarrow$ Running).
   * `CSTOPX`: Triggert Stop-Ablauf (Fahrt in die untere Einstiegsposition).
   * `CSTATX`: Fordert sofortige Aussendung eines Status-Telegramms an.

### D) Hauptprogramm & Zustandsautomat: [main.cpp](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/main.cpp)
* **Hardware Not-Aus Interrupt:**
  ```cpp
  void IRAM_ATTR onEStopInterrupt() {
    if (digitalRead(E_STOP_GPIO) == HIGH) {
      eStopInterruptTriggered = true;
    }
  }
  ```
  [`handleEmergencyStop()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/main.cpp#L89-L108) steht in [`loop()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/main.cpp#L285-L301) an erster Stelle, stoppt alle MCP23S17-Ausgänge und wechselt in `STATE_ERROR`.
* **Rückmeldungs-Telemetrie ([`sendStatusTelemetry()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/main.cpp#L43-L84)):**
  * Sendet alle 250 ms (oder sofort bei Zustandswechsel) blockierungsfrei:
    `STAT:<stateId>,<isHomed>,<eStop>,<sens0..sens5>,<m0>,<m1>,<m2>,<m3>,<m4>,<m5>`
  * Prüft vor dem Senden `Serial.availableForWrite() >= 80`, damit die UART-Schnittstelle niemals den Motor-Pulsgenerator blockiert.

---

## 3. Python High-Level Control Layer

Das Python-System ist modular aufgebaut und befindet sich im Ordner [`controller/`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller).

### A) Geometrie & Kinematik: [kinematics.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/kinematics.py)
Die Klasse [`StewartKinematics`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/kinematics.py#L38) berechnet die analytische inverse Kinematik.

#### 1. Geometrische Parameter ([config.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py)):
* Ruhedistanz Basis $\leftrightarrow$ Plattform: $z_0 = 70{,}0\text{ cm}$
* Kurbelarmlänge: $a = 37{,}5\text{ cm}$
* Koppelstangenlänge: $d = 72{,}0\text{ cm}$
* Kurbelwinkel $\beta$: `(30°, 90°, 150°, 210°, 270°, 330°)`

#### 2. Inverse Kinematik (Plattform-Pose $\rightarrow$ 6 Servowinkel):
Gegeben sei eine Pose $T = [x, y, z]^T$ und die Euler-Winkel Roll $\phi$, Pitch $\theta$, Yaw $\psi$.
1. **Rotationsmatrix:**
   $$R = R_z(\psi) \cdot R_x(\theta) \cdot R_y(\phi)$$
2. **Plattform-Gelenkpunkte im Basiskoordinatensystem:**
   $$P_i = T + R \cdot p_i \quad (i = 0 \dots 5)$$
3. **Koppelstangen-Vektor:**
   $$D_i = P_i - B_i$$
   wobei $B_i$ die Drehachse des $i$-ten Servos auf der Basis ist.
4. **Analytische Schnittpunkt-Gleichung für den Kurbelwinkel $\alpha_i$:**
   $$\|P_i - A_i(\alpha_i)\|^2 = d^2$$
   Dies führt auf die trigonometrische Standardform:
   $$r \cdot \sin(\alpha_i + \gamma) = \Delta L^2$$
   die mit $\arctan2$ exakt und stabil gelöst wird ([`_computeSingleServoAngle()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/kinematics.py#L201-L235)).

#### 3. Motion-Cueing Algorithmus ([`convertTelemetryToPose()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/kinematics.py#L67-L118)):
* **Bremsvorgang ($g_{\text{long}} < 0$):**
  $$\text{Pitch} = -g_{\text{long}} \cdot \text{brakePitchDegPerG}$$
  $$\text{Surge} = -g_{\text{long}} \cdot \text{longitudinalSurgeCmG}$$
  $$\text{Heave} = g_{\text{long}} \cdot \text{brakeDiveHeaveCmPerG}$$
* **Kurvenfahrt ($g_{\text{lat}} \neq 0$):**
  $$\text{Roll} = g_{\text{lat}} \cdot \text{cornerRollDegPerG}$$
  $$\text{Sway} = -g_{\text{lat}} \cdot \text{lateralSwayCmPerG}$$
* **Tiefpass-Glättung (Low-Pass Filter):**
  $$y_t = y_{t-1} + \alpha \cdot (x_t - y_{t-1}) \quad (\alpha = \text{smoothingAlpha})$$

### B) Bidirektionaler UART-Client: [serial_client.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/serial_client.py)
* Thread-sichere Aussendung mit `threading.Lock()`.
* Unterstützt **Dry-Run-Modus**: Wenn kein COM-Port angeschlossen ist, stürzt das System nicht ab, sondern simuliert die Datenübertragung.
* Parst eingehende `STAT:`-Telemetriezeilen in das Objekt [`EspHardwareStatus`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/serial_client.py#L32-L43).
* Integrierter **CSV-Telemetrie-Logger** ([`startCsvLogging()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/serial_client.py#L317-L353)): Schreibt Zeitstempel, G-Kräfte, berechnete Posen, gesendete Soll-Winkel und vom ESP32 zurückgemeldete Ist-Winkel in eine CSV-Datei.

### C) F1 23 / F1 24 Multi-Packet UDP Telemetrie: [f1_telemetry.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_telemetry.py)
* Lauscht im Hintergrund-Thread ([`startBackground()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_telemetry.py)) auf UDP-Port `4123` (`DEFAULT_F1_UDP_PORT`) und spiegelt normalisierte Posen/G-Kräfte zusätzlich per UDP-Mirror auf Port `4124` (`DEFAULT_MIRROR_UDP_PORT`) für den 3D-Visualizer und MATLAB.
* Gemeinsamer 29-Byte Header (`HEADER_FORMAT = "<HBBBBBQfIIBB"`), unterstützt `packetFormat = 2023` und `2024`:
  * **Packet 0 (`Motion`):** `gLat`, `gLong`, `gVert`, `yaw`, `pitch`, `roll` und berechnete `yawRate` ($\Delta\text{Yaw}/\Delta t$ inkl. $\pm\pi$-Korrektur) $\rightarrow$ treibt `StewartKinematics` an, sobald `motionStreamingEnabled == True`.
  * **Packet 1 (`Session`):** `trackId` (aufgelöst über [`F1_TRACK_ID_MAP`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_telemetry.py#L22-L47)), `sessionType` und `gamePaused`.
  * **Packet 2 (`LapData`):** `currentLapNum`, `lastLapTimeMs`, `currentLapTimeMs`, Sektorzeiten (`sector1Ms`..`sector3Ms`), persönliche Bestsektoren (`bestSector1Ms`..`bestSector3Ms`), Live-Delta (`deltaToBestMs`), Track-Limit-Flag (`currentLapInvalid`) und `resultStatus` (DNF/Unfall-Erkennung bei Status `4, 5, 7`).
  * **Packet 3 (`Event / BUTN`):** `buttonBitmask` zur Lenkradtasten-Erkennung per UDP.
  * **Packet 6 (`CarTelemetry`):** `speedKmh`, `throttle`, `brake`, `gear`, `engineRpm`, `drsActive`, `revLightsPercent`, `revLightsBitmask` für das 5-Zonen F1 Broadcast HUD.
  * **Packet 7 (`CarStatus`):** `drsAllowed`, ERS-Speicherstand (`ersPercent` 0–100%).
* Für Home-Tests ohne echtes Spiel generiert [`F1MockUdpSender`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_mock_sender.py) einen realistischen 60-Hz-Stream aus Packet `0, 1, 2, 6, 7`.

### D) Profil- & Einstellungs-Manager: [profile_manager.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/profile_manager.py)
* Verwaltet die persistente JSON-Konfiguration in [simulator_config.json](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/simulator_config.json).
* Änderungen in der GUI aktualisieren die Instanzen von [`HardwareConfig`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L55-L103) und [`MotionTuningConfig`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L106-L195) in-place. Laufende Telemetrie-Threads greifen unmittelbar auf die neuen Werte zu.

### E) Desktop Control Hub & 6DoF Motion Studio: [control_hub.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/control_hub.py) & [app_window.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/app_window.py)
* [`main_controller.py`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/main_controller.py) aktiviert beim Prozessstart Windows Per-Monitor-DPI-Awareness v2 (`enablePerMonitorDpiAwareness()` mit `SetProcessDpiAwareness(2)`), sodass Vollbild-Overlays exakt mit physischen Monitor-Pixeln übereinstimmen.
* [`HexaDriveControlHubApp`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/control_hub.py) öffnet den 5-Kachel-Launcher inkl. Schnellstart-Leiste, **`🚀 1-KLICK MESSE-START`** (`_runOneClickMesseStart()`), automatischem F1-UDP-Start und Hintergrund-Start des Ngrok-Tunnels (`_autoStartNgrokTunnel()`, hidden `CREATE_NO_WINDOW`) samt Clipboard/Toast-Feedback (`_flashHubFeedback()`).
* [`SimulatorControlCenterApp`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/app_window.py) läuft als entkoppeltes 4-Tab-SimTools-Fenster über Kachel 1 mit 20-Hz-Pollloop (`_scheduleUiUpdate()`).

### F) Session-Automation, Vollbild-Overlay, Scan-Code-Makros & Web-Backend
* **Automatisierte State-Machine ([session_engine.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/session_engine.py)):**
  * [`AutomatedSessionEngine`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/session_engine.py) steuert den End-to-End-Ablauf über [`SessionPhase`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/session_engine.py):
    `IDLE` $\rightarrow$ `WELCOME_PREP` (Screen 1, kein Zeitdruck, Plattform geparkt) $\rightarrow$ `HOMING_WAIT` (Screen 2 Einweisung + `CSTARTX` Homing) $\rightarrow$ `RACING` (5-Zonen HUD + F1 `ENTER`-Start + Out-Lap-/Invalid-/DNF-Überwachung) $\rightarrow$ `SESSION_END` (`ESC`-Pause + `CSTOPX` Soft-Park + `15 s` Ergebnis-Screen) $\rightarrow$ automatischer Rücksprung in `WELCOME_PREP` für den nächsten Fahrer (über `setAutoCycle()` / `POST /api/admin/session/auto-cycle` pausierbar).
  * Physischer E-Stop (`eStopActive == True` oder `stateId == 9`) und digitaler Not-Stopp schalten unmittelbar in `EMERGENCY_STOP`.
* **Vollbild Swiss-Motorsport Overlay ([ingame_overlay.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/ingame_overlay.py)):**
  * [`InGameMiniOverlay`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/ingame_overlay.py) ermittelt per `MonitorFromPoint` / `GetMonitorInfoW` (`getPrimaryMonitorBounds()`) exakt die physischen Koordinaten des Hauptmonitors.
  * In `WELCOME_PREP`, `HOMING_WAIT`, `SESSION_END` und `EMERGENCY_STOP` läuft ein interaktiver, deckender Vollbild-Screen (inkl. Direkt-Klicks, Tastatur `1–4`/`◀ ▶`/`ENTER` und DirectInput-Lenkradtasten via [`WindowsJoystickReader`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/input_macros.py)).
  * In `RACING` und `IDLE` setzt `_setClickThroughMode(True)` Chroma-Key `#010203` sowie die Win32-Flags `WS_EX_LAYERED | WS_EX_TRANSPARENT`, sodass Mausklicks transparent an *F1 24* durchgehen und das **5-Zonen F1 Broadcast HUD** (Halo-Bar, Bestzeit, 6DoF/UDP-Status, Sektor-Splits + G-Force-Radar + DRS, 15-LED Shift-Bar + Gang/Speed/Pedale/ERS) ohne Fokusverlust schwebt.
* **Scan-Code-Makros ([input_macros.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/input_macros.py)) & Wheelbase ([wheelbase.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/wheelbase.py)):**
  * [`GameMacroExecutor`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/input_macros.py) sendet DirectX-Hardware-Scan-Codes (`SendInput`). Beim Übergang nach `SESSION_END` drückt `triggerAutoPause()` **`ESC`**, sodass *F1 24* im Pause-Menü bereits auf *„Session neu starten“* steht; beim nächsten Start nach `HOMING_WAIT` genügt in [`GAME_MACRO_PROFILES`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/base_game.py) ein einzelnes **`ENTER`**.
  * [`WheelbaseManager`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/wheelbase.py) ordnet jedem Preset das passende Force-Feedback-Level zu (`40%`, `70%`, `100%`).
* **FastAPI & WebSocket Backend ([server.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/web/server.py)):**
  * [`HexaDriveWebServer`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/web/server.py) persistiert Queue, Settings und Rundenzeiten in SQLite WAL (`QueueDatabaseManager`), verteilt Live-Updates per [`ws_hub.py`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/web/ws_hub.py) an `/tv`, `/checkin`, `/ticket/<token>` und das Admin Control Center (`/`) und bietet Live-Slider-APIs (`/api/admin/motion/live`, `/api/admin/motion/save-preset`) sowie den Auto-Zyklus-Schalter (`/api/admin/session/auto-cycle`).
