# 04 — Entwickler-Leitfaden, Schnittstellen, Erweiterungen & Troubleshooting

Dieses Dokument richtet sich an Entwickler, Projektgruppen, Diplomanden und Lehrkräfte, die HEXADRIVE um neue Spiele, Wheelbase-Adapter, HUD-Elemente, Web-APIs oder Hardware-Funktionen erweitern möchten.

---

## 1. Übersicht aller Erweiterungs-Schnittstellen

HEXADRIVE ist konsequent über Interfaces und entkoppelte Services strukturiert:

| Erweiterungsziel | Schnittstelle / Basisklasse | Datei |
| :--- | :--- | :--- |
| **Neues Rennspiel / Telemetrie** | `IGameTelemetrySource` + `TelemetrySnapshot` | [`controller/games/base_game.py`](../controller/games/base_game.py) |
| **Neue Wheelbase / FFB-SDK** | `IWheelbaseController` + `WheelbaseManager` | [`controller/wheelbase.py`](../controller/wheelbase.py) |
| **Neues Game-Restart-Makro** | `GAME_MACRO_PROFILES` + `GameMacroExecutor` | [`controller/games/base_game.py`](../controller/games/base_game.py), [`controller/input_macros.py`](../controller/input_macros.py) |
| **Neues Motion-Preset / Spiel** | `ProfileManager` + `simulator_config.json` | [`controller/profile_manager.py`](../controller/profile_manager.py) |
| **Neue Overlay-Ansicht / HUD-Pod** | `OverlayArtworkRenderer` + `InGameMiniOverlay` | [`controller/gui/ingame_overlay.py`](../controller/gui/ingame_overlay.py) |
| **Neuer REST-/WebSocket-Endpunkt** | `HexaDriveWebServer._createFastApiApp()` | [`controller/web/server.py`](../controller/web/server.py) |
| **Hardware-Protokoll (ESP32)** | ASCII-Frames in `SerialProtocol` & `EspSerialClient` | [`src/SerialProtocol.cpp`](../src/SerialProtocol.cpp), [`controller/serial_client.py`](../controller/serial_client.py) |

---

## 2. Neues Spiel anbinden (`IGameTelemetrySource`)

Beliebige Spiele (*Assetto Corsa*, *iRacing*, *BeamNG.drive*, *rFactor 2*) können integriert werden, ohne Kinematik, Overlay oder ESP32 zu verändern.

### Schritt 1: Telemetrie-Klasse implementieren
> **Vollständiger Agent- & Entwickler-Skill:** Siehe [../.agent/skills/hexadrive-game-integration/SKILL.md](../.agent/skills/hexadrive-game-integration/SKILL.md) inkl. Koordinatensystem-Tabelle (`ACC`, `WRC`, `Forza`, `F1`), `TrackMapBuilder`-Anbindung und Unit-Test-Checkliste.

Erstelle eine neue Datei unter `controller/games/` (z. B. `assetto_telemetry.py`) und erbe von `IGameTelemetrySource`:

```python
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient

class AssettoCorsaModule(IGameTelemetrySource):
    def __init__(self, kinematics: StewartKinematics, serialClient: EspSerialClient):
        super().__init__(kinematics, serialClient)
        self._isRunning = False

    @property
    def name(self) -> str:
        return "Assetto Corsa Shared Memory"

    def run(self) -> None:
        self._isRunning = True
        while self._isRunning:
            # 1. Rohdaten vom Spiel lesen (Shared Memory / UDP)
            # 2. In 6DoF-Pose umwandeln & Servowinkel berechnen:
            pose = self._kinematics.convertTelemetryToPose(
                gLong=0.0, gLat=0.0, gVert=0.0,
                rollRad=0.0, pitchRad=0.0, yawRateRadPerSec=0.0,
            )
            anglesRad = self._kinematics.calculateServoAnglesRad(pose)

            # 3. Nur senden, wenn motionStreamingEnabled aktiv ist!
            if self.motionStreamingEnabled and self._serialClient is not None:
                self._serialClient.sendAnglesRad(anglesRad)
```

> **Wichtig:** Achte immer darauf, `self.motionStreamingEnabled` zu prüfen, bevor Winkel an `_serialClient.sendAnglesRad(...)` gesendet werden. Während der Welcome- und Park-Phasen (`WELCOME_PREP`, `SESSION_END`) schaltet die `AutomatedSessionEngine` dieses Flag gezielt auf `False`.

### Schritt 2: Makro-Profil & `ProfileManager` ergänzen
1. In [`controller/games/base_game.py`](../controller/games/base_game.py) das Dictionary `GAME_MACRO_PROFILES` um das neue Spiel (Fenstertitel-Präfix, `timeTrialRestartSequence`, `raceRestartSequence`) ergänzen.
2. In [`controller/profile_manager.py`](../controller/profile_manager.py) den Spielnamen in `getAvailableGames()` registrieren.
3. Optional in [`controller/web/database.py`](../controller/web/database.py) `activeGame` in `DEFAULT_SETTINGS` / `SettingsUpdateRequest` konfigurierbar machen.

---

## 3. Wheelbase-Adapter erweitern (`IWheelbaseController`)

Die FFB-Steuerung ist über [`controller/wheelbase.py`](../controller/wheelbase.py) abstrahiert:
* Standardmäßig nutzt `WheelbaseManager` den `MozaWheelbaseAdapter`, welcher über Windows **`dinput8.dll`** (`DIPROP_FFGAIN`, Bereich `0..10000`) jede angeschlossene DirectInput-Wheelbase steuert.
* Für herstellerspezifische SDKs (z. B. *Simucube*, *Fanatec*, *MOZA C++ SDK*) genügt eine Subklasse von `IWheelbaseController` mit `adapterName` und `applyProfile(presetName: str) -> bool`.

---

## 4. Web-APIs & WebSocket-Schnittstellen (`controller/web/server.py`)

### Öffentliche Endpunkte (ohne Admin-Login)
* `GET /api/state` — Öffentlicher System-, Hardware-, Queue- und Leaderboard-Status (ohne DSGVO-Kontaktdaten).
* `POST /api/checkin` — Besucher-Self-Check-in mit Nickname-Filter und Einwilligungsprüfung.
* `GET /api/ticket/{token}` — Live-Ticketstatus für Smartphone.
* `POST /api/ticket/{token}/snooze` & `POST /api/ticket/{token}/cancel` — Self-Service Snooze (`+3`) / Storno.
* `GET /api/ticket/{token}/share-card.png` — Generiert eine `1080×1920` 9:16 Ergebnis-Grafik.
* `GET /api/qr.png` — Offline-QR-Code auf `publicBaseUrl + "/checkin"`.
* `WS /ws/live?role=public` — Echtzeit-Updates für `/tv`, `/checkin` und `/ticket/<token>`.

### Admin-Endpunkte (PIN-Login `/api/admin/login` → Cookie oder `Bearer`-Token)
* **Session-Automation:** `/api/admin/session/prepare-next`, `/api/admin/session/confirm`, `/api/admin/session/abort`, `/api/admin/session/emergency-stop`, `/api/admin/session/auto-cycle`.
* **Live-Motion & Presets:** `/api/admin/motion/live`, `/api/admin/motion/save-preset`.
* **Queue & Hardware:** `/api/admin/queue/*`, `/api/admin/hardware/start`, `/api/admin/hardware/stop`, `/api/admin/mock-f1/toggle`, `/api/admin/settings`.
* **DSGVO & Export:** `POST /api/admin/gdpr/anonymize`, `GET /api/admin/export.csv`, `POST /api/admin/queue/reset`.

---

## 5. ESP32 Firmware: Flashen vs. Live-Konfiguration

### Wann muss der ESP32 NICHT neu geflasht werden?
In fast allen Fällen reicht die Live-Konfiguration über Python (`S...X` / `P...X` Frames oder GUI / `simulator_config.json`):
* Schrittgeschwindigkeiten (`runningIntervalUs`, `transitIntervalUs`, `homeIntervalUs`)
* Normal- und Einstiegsposition (`normalPositionRad`, `basePositionRad`)
* Achsen-Intensitäten, G-Kraft-Gains, Invertierungen und Presets

### Wann muss der ESP32 neu geflasht werden?
Nur bei Änderungen in [`include/Config.h`](../include/Config.h) oder [`src/`](../src) (z. B. geänderte GPIOs, andere Motorendstufen-Schrittauflösung `MOTOR_MAX_STEP_RESOLUTION`, geänderte State-Machine in `src/main.cpp`).

### Kompilieren & Hochladen (PlatformIO CLI auf jedem PC)
```powershell
# PlatformIO im PATH oder VS Code PlatformIO Terminal nutzen:
pio run
pio run --target upload --upload-port COM3
```
*(Falls mehrere COM-Ports existieren, `--upload-port` entsprechend anpassen und vorher Python/Serial-Monitor schließen.)*

---

## 6. Mechanische Grenzwerte & Geometrie-Regeln

> [!CAUTION]
> **Mechanische Kollisionsgefahr:**
> Überschreiten die Servos den definierten Winkelbereich, können Koppelstangen verkanten oder Kurbelarme mechanisch anschlagen.

Die Grenzen in [`include/Config.h`](../include/Config.h) und [`controller/config.py`](../controller/config.py) dürfen **nicht** unbedacht vergrößert werden:
* `MIN_SERVO_ANGLE_RAD = -0.95f` ($\approx -54^\circ$) / Software-Grenze `-0.90 rad`
* `MAX_SERVO_ANGLE_RAD = +1.55f` ($\approx +88^\circ$) / Software-Grenze `+1.50 rad`
* Bei mechanischem Umbau der Hebel/Stangen müssen `CONNECTING_ROD_LENGTH_CM`, `SERVO_ARM_LENGTH_CM`, `PLATFORM_TO_BASE_DISPLACEMENT_CM`, `PLATFORM_JOINT_COORDS_CM` und `BASE_SERVO_COORDS_CM` in [`controller/config.py`](../controller/config.py) exakt neu eingemessen werden.

---

## 7. Portabilität, Umgebungsvariablen & Ngrok

* **Keine harten Pfade:** Alle Ressourcen (Fonts, Templates, SQLite DB, Config) werden relativ zum Projektverzeichnis bzw. über Windows-Systemverzeichnisse aufgelöst.
* **Ngrok-Konfiguration:**
  * Standardmäßig startet der Control Hub `ngrok http <port>` dynamisch über den Account des jeweiligen PCs.
  * Optional kann per Umgebungsvariable `HEXADRIVE_NGROK_DOMAIN` (oder `hardware.ngrokDomain` in `simulator_config.json`) eine reservierte Domain hinterlegt werden.

---

## 8. Troubleshooting-Matrix (Fehlerbehebung)

| Problem | Mögliche Ursache | Lösung |
| :--- | :--- | :--- |
| **Fahren ohne Messe nicht möglich** | Messe-Modus noch aktiv bzw. `motionStreamingEnabled == False` | Im Control Hub oben rechts auf den Toggle klicken, sodass **`⚪ MESSE-MODUS: AUS (Freizeit)`** aktiv ist. Dies schaltet direkt in `enterFreePlayMode()` (`motionStreamingEnabled = True` + `CSTARTX`). |
| **Schaltwippen reagieren im Overlay nicht** | Lenkrad-Button-Index weicht ab (MOZA ES nutzt Bit 12/13 = Button 13/14) oder Joystick-ID > 3 | `WindowsJoystickReader` scannt IDs `0..7` inkl. Bits `12`/`13` (MOZA ES). Prüfe in `joy.cpl`, ob das Lenkrad dort unter Button 13/14 ausschlägt. |
| **Force Feedback ändert sich bei Preset-Wechsel nicht** | Wheelbase unterstützt kein DirectInput `DIPROP_FFGAIN` oder wird vom Treiber überschrieben | Prüfen, ob *MOZA Pit House* das Gerät als DirectInput-FFB-Controller bereitstellt; `MozaWheelbaseAdapter.applyProfile()` setzt `DIPROP_FFGAIN` (`0..10000`). |
| **Plattform bewegt sich gar nicht** | Not-Aus gedrückt, ESP32 nicht auf `RUNNING` (`stateId == 5`) oder Hauptstrom aus | Not-Aus-Pilztaster entriegeln, im Hub **ESP32 START** klicken (wartet auf Homing) und Schaltschrank-Versorgung prüfen. |
| **COM-Port: „Zugriff verweigert“** | Anderes Programm (Arduino Monitor, PuTTY, zweite Python-Instanz) belegt Port | Alle anderen seriellen Programme schließen. Hinweis: Ein angeschlossenes MOZA-Lenkrad belegt ggf. ebenfalls einen virtuellen COM-Port (`VID:PID 346E:0002`) – wähle im Dropdown den echten ESP32-Port! |
| **F1 24 verliert Fokus beim Rennstart** | Spiel läuft im exklusiven Vollbild statt *Fenster ohne Rahmen* | In *F1 24* Anzeigemodus auf **Fenster ohne Rahmen (Borderless Windowed)** stellen; `GameMacroExecutor` fokussiert automatisch + Linksklick + `ENTER`. |
| **Ngrok-Tunnel startet nicht automatisch** | `ngrok` nicht installiert oder nicht authentifiziert | `winget install Ngrok.Ngrok` ausführen, einmalig `ngrok config add-authtoken <TOKEN>` setzen und Control Hub neu starten. |
