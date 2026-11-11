# 04 — Entwickler-Leitfaden, Erweiterungen & Troubleshooting

Dieses Dokument richtet sich an Entwickler, Diplomanden und betreuende Lehrkräfte, die den Simulator erweitern, neue Spiele anbinden, Parameter kalibrieren oder Fehler beheben möchten.

---

## 1. Wie binde ich ein neues Spiel an? (Modulares Game-System)

Die Architektur ist so aufgebaut, dass beliebige Spiele (z.B. *Assetto Corsa*, *iRacing*, *Project CARS*, *BeamNG.drive*) angebunden werden können, ohne die Kinematik oder den ESP32 anfassen zu müssen.

### Schritt 1: Neues Telemetrie-Modul erstellen
Lege im Ordner [`controller/games/`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games) eine neue Datei an (z.B. `assetto_telemetry.py`), die von der Basisklasse [`IGameTelemetrySource`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/games/base_game.py#L9) erbt:

```python
from controller.games.base_game import IGameTelemetrySource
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
        # 1. Telemetrie aus Shared Memory oder UDP lesen:
        #    gLong, gLat, gVert, rollRad, pitchRad, yawRate = readTelemetry()
        #
        # 2. In 6DoF Pose umwandeln:
        #    pose = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, rollRad, pitchRad, yawRate)
        #
        # 3. Servowinkel berechnen & an ESP32 senden:
        #    anglesRad = self._kinematics.calculateServoAnglesRad(pose)
        #    self._serialClient.sendAnglesRad(anglesRad)
```

### Schritt 2: Spiel im ProfileManager registrieren
Füge in [`controller/profile_manager.py`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/profile_manager.py#L32-L35) den Namen des neuen Spiels zur Liste der verfügbaren Spiele hinzu:
```python
def getAvailableGames(self):
    return ["F1 24", "Assetto Corsa"]
```
Dadurch erscheint das Spiel automatisch im Dropdown-Menü der Benutzeroberfläche und erhält eigene Presets in [simulator_config.json](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/simulator_config.json).

---

## 2. ESP32 Firmware: Flashen vs. Live-Konfiguration

### Wann MUSS der ESP32 geflasht werden?
Ein Neu-Flashen des ESP32 ist **nur** in folgenden seltenen Fällen notwendig:
* Wenn die physische Verkabelung geändert wird (z.B. andere GPIOs für SPI, Endschalter oder Taster in [`include/Config.h`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/Config.h)).
* Wenn die Hardware-Schrittauflösung (`MOTOR_MAX_STEP_RESOLUTION` = 500.000) der Endstufen geändert wird.
* Wenn an der Low-Level State-Machine in [`src/main.cpp`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/main.cpp) etwas umprogrammiert wird.

### Wann muss der ESP32 NICHT geflasht werden?
In **99% aller Fälle** reicht die Live-Bedienung über die GUI:
* Geschwindigkeiten (`runningIntervalUs`, `transitIntervalUs`, `homeIntervalUs`)
* Positionen (`normalPositionRad`, `basePositionRad`)
* Brems- und Kurvenstärken, Invertierungen, G-Kraft-Skalierungen
* Presets für verschiedene Fahrer

### Wie wird der ESP32 geflasht? (PlatformIO)
Im Terminal (mit verbundenem USB-Kabel):
```powershell
# 1. Kompilieren
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run

# 2. Auf ESP32 hochladen
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run --target upload
```
*(Alternativ über die PlatformIO-Erweiterung in VS Code mit dem Häkchen- und Pfeil-Symbol in der blauen Statusleiste unten).*

---

## 3. Mechanische Grenzwerte & Geometrie-Regeln

> [!CAUTION]
> **Mechanische Kollisionsgefahr:**
> Das Hebelsystem der Stewart-Plattform hat feste geometrische Grenzen. Überschreiten die Motoren diese Winkel, schlagen Koppelstangen aneinander oder Kurbelarme überstrecken sich.

Die Grenzwerte sind in [`include/Config.h`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/include/Config.h#L61-L62) und [`controller/config.py`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L47-L48) hardcodiert und dürfen **nicht vergrößert** werden:
* **`MIN_SERVO_ANGLE_RAD = -0.95 rad` ($\approx -54^\circ$ nach unten):** Maximaler Tiefpunkt.
* **`MAX_SERVO_ANGLE_RAD = +1.55 rad` ($\approx +88^\circ$ nach oben):** Maximaler Hochpunkt kurz vor den Sensoren.

### Physische Geometrie-Änderungen:
Wenn Hebellängen oder Koppelstangen am Simulator umgebaut werden, müssen die Längen in [`controller/config.py`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/controller/config.py#L33-L34) angepasst werden:
* `CONNECTING_ROD_LENGTH_CM = 72.0` (Länge der Koppelstangen von Kugelgelenk zu Kugelgelenk)
* `SERVO_ARM_LENGTH_CM = 37.5` (Länge des Kurbelhebels von der Motorwelle zum Kugelgelenk)
* `PLATFORM_TO_BASE_DISPLACEMENT_CM = (0.0, 0.0, 70.0)` (Ruhehöhe des Cockpits über der Bodenplatte)

---

## 4. Warum driftet die Plattform nicht mehr ab? (Technischer Hintergrund)

In frühen Versionen trat das Problem auf, dass die Plattform nach längerer Betriebszeit langsam schief wurde (Plattform-Drift). Dies wurde durch drei entscheidende Maßnahmen in [`src/MotorController.cpp`](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/src/MotorController.cpp) vollständig behoben:

1. **Flankensymmetrie beim Pulsen:**
   * Schritt-Takte werden exakt auf der steigenden Flanke gezählt.
   * Ein Motor wird **nur auf der fallenden Flanke** abgeschaltet (`_motorActive[i] = false`). Dadurch wird verhindert, dass ein Impuls mitten im High-Zustand abgeschnitten wird, was die Motorendstufe verwirren würde.
2. **Vorab-Einstellung der Richtungs-Pins (`DIR`):**
   * Die Richtungssignale werden atomar über das SPI-Register des MCP23S17 geschrieben, **bevor** der erste Schrittimpuls erzeugt wird. Servoverstärker benötigen typischerweise $5 - 10\,\mu s$ Setup-Zeit für die Richtung, bevor ein Takt akzeptiert wird.
3. **Keine Paket-Abschneidung:**
   * Jeder vom PC gesendete Zielwinkel wird direkt als absoluter Endpunkt gesetzt, anstatt ihn willkürlich in künstliche Sub-Schritte zu zerstückeln.

---

## 5. Troubleshooting-Matrix (Fehlerbehebung)

| Problem | Mögliche Ursache | Lösung |
| :--- | :--- | :--- |
| **Plattform bewegt sich gar nicht** | Not-Aus gedrückt oder nicht entriegelt | Not-Aus-Pilztaster am Simulator durch Drehen nach rechts entriegeln. In der GUI auf **START** klicken. |
| **Plattform bewegt sich gar nicht** | ESP32 steht nicht auf `RUNNING` | In der GUI oben rechts auf den grünen Button **START (Nullen $\rightarrow$ Normal $\rightarrow$ Aktiv)** klicken. Erst im Status `AKTIV (RUNNING)` akzeptiert die Firmware Steuerbefehle. |
| **Plattform bewegt sich gar nicht** | 400V / 230V Hauptstromversorgung aus | Sicherungen und Schaltschrank prüfen (LEDs der Servoverstärker müssen leuchten). |
| **COM-Port: "Zugriff verweigert" / Error** | Port wird von anderem Programm blockiert | Prüfen, ob der *Arduino Serial Monitor*, *PuTTY* oder eine andere Python-Instanz im Hintergrund läuft. Diese schließen. |
| **F1 Telemetrie: Keine Bewegung im Spiel** | UDP-Telemetrie im Spiel nicht aktiviert | In F1 24 Menü öffnen: `Einstellungen` $\rightarrow$ `Telemetrie` $\rightarrow$ `UDP-Telemetrie: Ein`, `Port: 4123`, `IP: 127.0.0.1`, `Rate: 60 Hz`. |
| **F1 Telemetrie: "Address already in use"** | Zweite Instanz von Python belegt Port 4123 | Im Task-Manager alle `python.exe`-Prozesse beenden oder Port mit `Get-Process` prüfen. |
| **Falsche Bewegungsrichtung (z.B. Linkskurve neigt nach rechts)** | Invertierungs-Flag nicht gesetzt | In **Tab 2 (Spiel-Tuning)** neben `Roll (Wanken)` das Häkchen bei `Invert.` setzen oder entfernen. Der Wert wird sofort dauerhaft gespeichert. |
| **Plattform fährt zu ruckartig / zu zittrig** | Glättung zu aggressiv eingestellt | In **Tab 2 (Spiel-Tuning)** den Schieberegler `Reaktions-Direktheit (Smoothing Alpha)` von `0.65` auf `0.35` reduzieren. |
| **Ein Motor brummt oder verliert Schritte** | Mechanische Blockade oder Kugelgelenk klemmt | Simulator sofort mit Not-Aus stoppen. Koppelstangen von Hand auf Leichtgängigkeit prüfen. |
| **Plattform steht schief nach Not-Aus** | Motoren wurden stromlos verdreht | Völlig normal nach Not-Aus. Einfach E-Stop entriegeln und **START** drücken $\rightarrow$ Der Simulator homed automatisch alle 6 Achsen neu auf die Induktivsensoren und steht wieder perfekt waagerecht. |
