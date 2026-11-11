# 02 — Code-Architektur & Technische Detaildokumentation

Dieses Dokument bietet eine vollständige, tiefgehende technische Dokumentation der gesamten Software-Architektur – unterteilt in die **ESP32 C++ Firmware** und das **Python High-Level Kontrollsystem**.

---

## 1. Gesamtsystem-Architektur

```mermaid
flowchart TD
    subgraph PC["PC — Python High-Level Control Layer"]
        Game["Rennspiel (F1 23 / 24)"] -->|UDP 4123: Motion Data Packet| F1Module["controller.games.f1_telemetry.F1TelemetryModule"]
        F1Module -->|gLong, gLat, gVert, YawRate| Kinematics["controller.kinematics.StewartKinematics"]
        Tuning["controller.config.MotionTuningConfig"] -->|Gains & Direction| Kinematics
        ProfMgr["controller.profile_manager.ProfileManager"] <-->|JSON Persistence| CfgJson["simulator_config.json"]
        ProfMgr --> Tuning
        Kinematics -->|6 Servo Target Angles (rad)| SerialClient["controller.serial_client.EspSerialClient"]
        GUI["controller.gui.app_window.SimulatorControlCenterApp"] <--> SerialClient
        GUI <--> ProfMgr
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

### C) F1 24 UDP Telemetrie: [f1_telemetry.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_telemetry.py)
* Lauscht auf UDP-Port 4123 (`DEFAULT_F1_UDP_PORT`).
* Dekodiert Packet ID 0 (`Motion Packet`):
  * Header-Größe: 29 Bytes (`<HBBBBBQfIIBB`)
  * Car Data Offset: 36 Bytes
  * Formatextraktion: `gLat`, `gLong`, `gVert`, `yaw`, `pitch`, `roll` via `struct.unpack_from("<ffffff")`.
* Berechnet die dynamische Gierrate:
  $$\text{YawRate} = \frac{\Delta\text{Yaw}}{\Delta t}$$
  inklusive Wrap-Around-Korrektur bei $\pm\pi$.
* Läuft vollständig in einem separaten Daemon-Thread ([`startBackground()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/f1_telemetry.py#L78-L89)), wodurch die Benutzeroberfläche flüssig bleibt.

### D) Profil- & Einstellungs-Manager: [profile_manager.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/profile_manager.py)
* Verwaltet die persistente JSON-Konfiguration in [simulator_config.json](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/simulator_config.json).
* Änderungen in der GUI aktualisieren die Instanzen von [`HardwareConfig`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L55-L103) und [`MotionTuningConfig`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L106-L195) in-place. Laufende Telemetrie-Threads greifen unmittelbar auf die neuen Werte zu.

### E) Benutzeroberfläche: [app_window.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/app_window.py)
* Entwickelt mit Tkinter & TTK.
* Die Methode [`_scheduleUiUpdate()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/app_window.py#L790-L803) läuft mit **20 Hz** ($50\text{ ms}$ Intervall) im GUI-Hauptthread:
  1. Pollt serielle RX-Puffer ([`_serial.pollIncoming()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/serial_client.py#L265-L315))
  2. Führt bei Verbindungsabriss Auto-Reconnect durch
  3. Berechnet ggf. den nächsten Sinus-Schritt ([`_updateSineGeneratorStep()`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/gui/app_window.py#L818-L832))
  4. Aktualisiert Header-Badges, Telemetrie-Kacheln, Motorbalken und das serielle Terminal.
