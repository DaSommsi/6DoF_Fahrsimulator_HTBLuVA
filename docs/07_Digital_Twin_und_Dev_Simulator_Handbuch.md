# 07 — Bedienungsanleitung: 1:1 Digital Twin & Developer Simulator (`/dev-sim`)

Diese Anleitung erklärt Schritt für Schritt die Bedienung der integrierten **1:1-Simulations- und Entwickler-Testumgebung** von **HEXADRIVE**. Sie bildet den physischen Simulator (ESP32-Firmware, 6 Schrittmotoren/Kurbelarme, 6 obere Induktiv-Sensoren, Pilz-Not-Aus-Schlagtaster, MOZA-Lenkrad & F1-24-Telemetrie) exakt in Software nach — ideal zum gefahrlosen Entwickeln, Testen und Vorführen auf jedem PC ohne echte Hardware.

---

## 1. Wo finde ich den Digital Twin?

Du kannst den Digital Twin auf **zwei Arten** öffnen:

1. **Integriert im Desktop App Hub (`/app`):**
   * Nach dem Start von `python main_controller.py` öffnet sich `/app`.
   * Klicke in der linken Seitenleiste auf das **3D-Würfel-Icon „Digital Twin“** (`#tabDevSim`).
2. **Als eigene Vollbild-Entwickler-Ansicht (`/dev-sim`):**
   * Klicke im Digital Twin oben rechts auf **„Vollbild /dev-sim“** (oder öffne direkt `http://127.0.0.1:8000/dev-sim` im Browser).
   * Perfekt für **Dual-Monitor-Tests**: Links *F1 24* inkl. Win32-Overlay, rechts den 3D-Digital-Twin + Schaltschrank.

---

## 2. Kopplungs-Modi: `Isolated Sandbox` vs. `Full System Bridge (Live)`

Ganz oben links im Digital Twin wählst du mit einem Klick, wie stark die Simulation mit dem restlichen System verbunden ist:

| Modus | Was passiert dahinter? | Wann nutzen? |
| :--- | :--- | :--- |
| **`Isolated Sandbox`** *(Standard beim Start)* | Der `VirtualEsp32Emulator` läuft **isoliert**. Du kannst Homing, Induktiv-Sensoren, Pilz Not-Aus, 3D-Bewegungen, Signale und CSV-Exports testen, **ohne** die echte Datenbank (`hexadrive.db`), den Stand-TV oder einen echten COM-Port zu beeinflussen. | Zum gefahrlosen Ausprobieren der Kinematik, Sensor-Fehlertests oder Demos ohne Messe-Einträge. |
| **`Full System Bridge (Live)`** | Verbindet den `VirtualEsp32Emulator` direkt mit `EspSerialClient` (als wäre ein echter ESP32 per USB angeschlossen!), verknüpft den Pilz-Not-Aus & die Cockpit-Tasten mit `AutomatedSessionEngine`, Stand-TV (`/tv`) sowie Admin-Panel (`/`) **und** spiegelt laufende *F1 24*-UDP-Daten (oder Mock-F1) direkt auf die 3D-Plattform! | Wenn du **F1 24 + Win32-Overlay + Stand-TV + Warteschlange + virtuelle 3D-Plattform** komplett als echtes Gesamtsystem ohne echte Plattform testen willst. |

> [!TIP]
> **Automatische Sicherheit:** Ist bereits ein echter physischer ESP32 per USB-COM-Port verbunden, überschreibt `Full System Bridge` diesen nicht. Für virtuelle Home-Tests sollte kein echter COM-Port geöffnet sein (Status `DRY-RUN`), bevor du auf `Full System Bridge (Live)` schaltest.

---

## 3. Schaltschrank (Hardware 1:1) — Welcher Knopf macht was?

Auf der rechten Seite des Digital Twin ist der echte Schaltschrank des HEXADRIVE-Simulators 1:1 nachgebildet:

| Bedienelement | GPIO / Befehl | Exakte Funktion & physisches Verhalten |
| :--- | :--- | :--- |
| **Pilz `NOT-AUS` (Rot/Gelber Pilztaster)** | `GPIO 21` (`STATE 9`) | **1. Klick (Schlag):** Der Pilztaster **rastet mechanisch ein**. Alle 6 Motoren werden augenblicklich abgeschaltet, `isHomed` wird auf `UNHOMED` zurückgesetzt, der Zustand springt auf `STATE 9: NOT-AUS / E-STOP AKTIV!`. Solange der Pilz eingerastet ist, bleibt **`START` gesperrt**. Im `Bridge`-Modus erscheint der rote E-Stop-Alarm auch auf Stand-TV, Admin-Panel und Ticket.<br>**2. Klick („ENTRIEGELN ↻“):** Simuliert das Rechtsdrehen zum Entriegeln. Der Zustand wechselt auf `STATE 0: WARTET (Bereit)`. Danach muss einmal `START` für eine frische Nullung gedrückt werden. |
| **Grüner Taster `START`** | `GPIO 23` / `CSTARTX` | Startet die exakte ESP32-Einschaltsequenz:<br>1. **`STATE 1 → 2 (NULLUNG / HOMING)`:** Alle 6 Kurbelarme fahren **nach oben** Richtung obere Induktiv-Sensoren (`+85°`).<br>2. Sobald jeder der 6 oberen Induktiv-Sensoren (`S1..S6`) auslöst, wird `HOMED` grün (`isHomed = True`).<br>3. **`STATE 3 → 4 (TRANSIT)`:** Alle 6 Arme fahren sanft auf Normalhöhe (`+0,10 rad`).<br>4. **`STATE 5 (AKTIV / RUNNING)`:** Die Plattform reagiert jetzt live auf *F1 24* oder den Telemetrie-Generator! |
| **Roter Taster `STOP / PARK`** | `GPIO 22` / `CSTOPX` | Senkt die Plattform zum sicheren Ein- und Aussteigen:<br>• **Wenn schon genullt (`HOMED`):** Fährt direkt nach unten in Einstiegsposition (`-0,78 rad` → `STATE 8`).<br>• **Wenn noch nicht genullt (`UNHOMED`):** Fährt aus Sicherheitsgründen zuerst **nach oben** zu den Induktiv-Sensoren (`Homing`) und danach automatisch ganz nach unten auf `-0,78 rad` (`STATE 8`). |
| **Status-LEDs (`GPIO25` & `HOMED`)** | `GPIO 25` | `GPIO25` leuchtet grün im Normalbetrieb (aus bei E-Stop). `HOMED` zeigt amber/aus vor Nullung und grün, sobald alle 6 oberen Induktiv-Sensoren einmal durchfahren wurden. |
| **6× Induktiv-Sensoren (`IND1..6`)** | `GPIO 33, 32, 35, 34, 39, 36` | Zeigt für jeden Aktuator `M1–M6`, ob der obere induktive Näherungssensor gerade Metall erkennt (grün leuchtend bei `≥ +85°`). |
| **`OK / FAULT` Schalter pro Sensor** | Störungssimulation | Klick auf **`OK`** schaltet den jeweiligen Sensor auf **`FAULT`** (Drahtbruch/Defekt simuliert). Startest du jetzt das Homing, bleibt der betroffene Aktuator oben stehen / meldet nicht fertig, bis der Fehler wieder behoben wird. |
| **`Alle Impuls`** | Diagnose | Löst einmalig einen manuellen Sensor-Impuls auf allen nicht-defekten Induktiv-Sensoren aus (setzt Arme auf Triggerwinkel `+85°`). |
| **`COM Drop`** | Fehlerinjektion | Simuliert einen abgebrochenen USB-Stecker / Serial-Timeout zwischen PC und ESP32 (unterbricht `RX/TX` bis zum erneuten Klicken). |

---

## 4. Interaktive 3D-Plattform & 6 Aktuator-Karten (`M1–M6`)

* **Kamerasteuerung:** Im 3D-Fenster mit gedrückter Maustaste **ziehen**, um frei um den Simulator zu rotieren; **Mausrad** zum Zoomen; Tasten **`ISO`**, **`Front`**, **`Seite`**, **`Oben`** für feste Perspektiven.
* **Was du im 3D-Modell siehst:**
  * **Basis-Sechseck (grau):** Fest stehender Stahlrahmen.
  * **6 Kurbelarme (`37,5 cm`) + gestrichelte Cyan-Linien:** Gestrichelt = **Soll-Winkel** vom PC (`cmdAnglesRad`), durchgezogen = **echter physikalischer Ist-Winkel** (`actAnglesRad`) des virtuellen ESP32.
  * **6 Leuchtpunkte `S1–S6` oben über jedem Motor:** Die **6 oberen Induktiv-Sensoren**. Sie leuchten **amber** während der Aufwärts-Nullung, **grün mit Ring** sobald der Kurbelarm oben vorbeifährt (`IND: TOP ✓`), und **rot** bei injiziertem Sensor-`FAULT`.
  * **6 Koppelstangen (`72,0 cm`) & obere Plattform:** Bewegen sich nach der exakten inversen Stewart-Kinematik inkl. blauem Cockpit-Richtungspfeil nach vorne.
* **Die 6 Aktuator-Karten (`M1 HR` bis `M6 HL`):** Zeigen pro Achse den Ist-Winkel in Grad (`°`), den linearen Hub in Millimetern (`mm`), den Soll-Winkel (`rad`), den Sensorstatus und den Schnell-Schalter **`Fault`**.
* **Neu in Digital Twin 2.0:** **A/B Ghost-Wireframe** (gestrichelte Cyan-Plattform zeigt ungefilterte Roh-Pose im Vergleich zur gedämpften Plattform), **Multi-Game Autopilot** (`F1 24`, `GT3 ACC`, `Rallye WRC`), **Modus 4: CSV-Replay Player (`0.25x–2.0x`)** und das **Live 6-Kanal Oszilloskop + Step-Loss Wächter** in Tab 2 (`Kinematik-Pipeline`).

---

## 5. Virtuelles Cockpit (MOZA & Overlay-Fernsteuerung)

Direkt unter dem Schaltschrank befindet sich das virtuelle Fahrer-Cockpit:
* **Lenkrad-Visualisierung + `FFB Drehmoment`:** Rotiert synchron zum Lenkeinschlag und zeigt die aktive Force-Feedback-Stärke (`40%` Sanft / `70%` Standard / `100%` Racer / `115%` Ferner Modus) in `%` und `Nm` an.
* **`Gas (Throttle)` & `Bremse (Brake)`:** Zeigen die aktuellen Pedalwerte (von *F1 24*, Autopilot oder Interaktiv-Reglern).
* **Die 4 direkten Cockpit-Buttons (steuern im `Bridge`-Modus das echte In-Game Overlay!):**
  * **`< Paddle Links` / `Paddle Rechts >`:** Simuliert die MOZA ES Schaltwippen (`Bit 12` / `Bit 13`) — blättert auf Overlay Screen 1 zwischen den Profilen (`Sanft`, `Standard`, `Racer`, `Ferner Modus`).
  * **`ENTER Overlay`:** Bestätigt auf Overlay Screen 1 (Profilwahl) bzw. Screen 2 (Sicherheitseinweisung).
  * **`ESC Abbruch`:** Löst wie die Lenkrad-ESC-Taste den geordneten Session-Abbruch aus (`ESC` + Soft-Parken in Einstiegsposition).

---

## 6. Untere Workbench: Die 3 Entwickler-Tabs

### Tab 1: `Telemetrie- & Physik-Generator (3 Modi)`
Wähle, woher die Bewegungsdaten kommen (oder lasse im **`Bridge`**-Modus bei **`Generator: PAUSE`** einfach dein echtes ***F1 24*** die Daten liefern!):
1. **`Modus 1: Interaktiv / WASD`:**
   * Regle `G-Long` (Bremsen/Gas), `G-Lat` (Kurven), `G-Vert` (Bodenwellen) und `Lenkwinkel` direkt per Slider.
   * **One-Shot Physik-Impulse:** `Vollbremsung -3.4G`, `Launch +1.8G`, `Curb Links`, `Curb Rechts`, `Bodenwelle` erzeugen realitätsnahe kurze Kraftspitzen mit Ausklingverhalten.
   * **`WASD Steuern: AUS/AKTIV`:** Aktiviert Fahren per Tastatur (`W`/`S`/`A`/`D` oder Pfeiltasten).
2. **`Modus 2: Strecken-Autopilot`:** Simuliert fortlaufend ein komplettes Fahrzeug auf einer `4.318 m` langen Rennstrecke (Beschleunigen, Anbremsen, Kurven, Curbs, Sektorzeiten `S1–S3`). Mit **`Runde beenden`** und **`Track-Limit!`** testest du Rundenwertung und Invalid-Lap-Anzeige sofort ohne 70 Sekunden warten zu müssen.
3. **`Modus 3: Signal-Generator`:** Erzeugt definierte Testsignale (`Sinus`, `Sprung`, `Dreieck`, `Brems-Puls`) wahlweise auf `Roll`, `Pitch`, `Heave` oder `Kombiniert` mit einstellbarer Frequenz.
4. **`UDP-Abriss`:** Blockiert F1-UDP-Pakete zur Laufzeit, um Verbindungsverlust-Verhalten zu testen.

### Tab 2: `4-Stufen Kinematik-Pipeline`
Zeigt in Echtzeit, wie aus einer F1-Zahl sechs Motoren werden:
* **STUFE 1 – Roh-Telemetrie (UDP):** Ungefilterte G-Kräfte & Gierrate.
* **STUFE 2 – Motion-Cueing & EMA:** Aktiver `Master-Gain`, `Smoothing Alpha` und rohe Tilt-Coordination-Winkel vor der Glättung.
* **STUFE 3 – Stewart 6DoF Pose:** Resultierende Plattform-Pose (`Surge`, `Sway`, `Heave` in `cm` + `Roll`, `Pitch`, `Yaw` in `°`).
* **STUFE 4 – 6× Stepper Ausgabe:** Berechnete 6 Motor-Zielwinkel in Radiant, aktuelles Schrittintervall (`µs`) und der exakte ASCII-Frame `A...X`.

### Tab 3: `Automatisierte E2E-Tests & Serial-Monitor`
* **4 fertige Ein-Klick-Testläufe (mit Pass/Fail-Protokoll):**
  1. **`1. Homing & Induktiv-Test`:** Drückt Start, überwacht Aufwärtsfahrt bis alle 6 Induktiv-Sensoren auslösen (`STATE 5`) und parkt wieder ab (`STATE 8`).
  2. **`2. Pilz Not-Aus Recovery`:** Prüft E-Stop-Auslösung während `RUNNING`, verifiziert `START`-Sperre im Fehlerzustand, entriegelt per Drehung und fährt neu hoch.
  3. **`3. 6DoF Grenz-Sweep`:** Fährt alle 6 Achsen durch ein Mehrachsen-Signal und prüft, dass alle 6 Schrittmotorwinkel innerhalb `[-0.90, +1.50] rad` bleiben.
  4. **`4. Messe Komplett E2E`:** Fügt im `Bridge`-Modus einen virtuellen Gast in die Queue ein, lädt ihn in `WELCOME_PREP`, bestätigt per Overlay-Steuerung bis `RACING`, beendet sauber und parkt ab.
* **UART 115200 Serial Monitor & Daten-Recorder:** Rechts siehst du alle `RX ->` und `TX <-` Meldungen des virtuellen ESP32 inkl. `STAT:`-Telegramm. Über **`REC Start`** oben rechts und **`CSV`** / **`JSON`** exportierst du jede Testfahrt direkt.

---

## 7. Praxisanleitung: Echtes *F1 24* + Win32-Overlay + 3D Digital Twin (ohne echte Plattform)

So probierst du das komplette Spiel-Erlebnis inkl. In-Game Overlay und 3D-Plattform auf deinem Entwicklungs-PC aus:

1. Starte HEXADRIVE wie gewohnt: `python main_controller.py`
2. Öffne die Desktop-App (`/app`) → klicke links auf **Digital Twin** (oder öffne `/dev-sim` auf einem zweiten Bildschirm).
3. Schalte im Digital Twin oben links auf **`Full System Bridge (Live)`**.
   * *Ergebnis:* Im App-Header steht `COM` sofort auf grün (`VERBUNDEN`) — dein `VirtualESP32` ist jetzt direkt mit dem Hub gekoppelt!
4. Achte darauf, dass im Digital Twin Tab 1 **`Generator: PAUSE`** aktiv ist (damit das echte *F1 24* die Kontrolle hat).
5. Prüfe im Hub-Header den Schalter **`MESSE / FREIZEIT`**:
   * **Option A — Direkt selbst fahren (Freizeit-Modus):** Schalter auf **`FREIZEIT`** stellen (so ist das Gäste-Overlay weg oder nur das Fahr-HUD sichtbar), im Hub unter **Messe & HUD → In-Game HUD** ggf. `Overlay sichtbar` einschalten, und im Digital Twin Schaltschrank auf den grünen **`START`**-Knopf drücken (Plattform nullt über alle 6 Induktiv-Sensoren hoch auf `STATE 5: AKTIV`).
   * **Option B — Kompletten Messe-Ablauf mit Overlay durchspielen:** Schalter auf **`MESSE`** lassen. Im Tab **Datenbank** (oder am Handy per `/checkin`) einen Fahrer eintragen → auf **`Dashboard`** unten auf **`Nächster`** klicken (das Vollbild-Willkommens-Overlay öffnet sich!) → am Lenkrad/Tastatur/Maus oder auf **`Bestätigen`** bzw. im Digital Twin **`ENTER Overlay`** drücken → Overlay springt auf *Einweisung*, während im Digital Twin die Plattform automatisch durch die 6 Induktiv-Sensoren hoch-homt → das Overlay drückt automatisch `ENTER` im Spiel!
6. Starte ***F1 24*** (Grafikmodus: **Fenster ohne Rahmen**, Telemetrie: `127.0.0.1`, Port `4123`, `60 Hz`, Format `2024`) und fahre auf die Strecke.
7. **Live-Ergebnis:** Über *F1 24* schwebt das transparente **5-Zonen Racing HUD**, und gleichzeitig neigt, nickt und hebt sich die **3D-Stewart-Plattform** im Digital Twin exakt passend zu jedem Bremsmanöver, jeder Kurve und jedem Curb!
