# HEXADRIVE – Schritt-für-Schritt Setup- & Bedienungsanleitung (Messebetrieb)

Diese Anleitung beschreibt praxisnah, wie du das **HEXADRIVE-System** (6DoF-Simulator + Warteschlange + Stand-TV + Ngrok + Admin-Tablet) vor Ort aufbaust, startest und bedienst.

---

## 1. Voraussetzungen (einmalig pro PC)

1. **Python-Pakete:** Im Projektordner sind `fastapi`, `uvicorn`, `websockets`, `Jinja2`, `pillow`, `reportlab`, `httpx` und `pyserial` installiert.
2. **Ngrok installiert & verknüpft:**
   * Prüfen mit `ngrok version` (erforderlich `>= 3.29.0`, ggf. `ngrok update`).
   * Einmalig Token aus dem Ngrok-Dashboard hinterlegen:
     ```powershell
     ngrok config add-authtoken <DEIN_NGROK_TOKEN>
     ```

---

## 2. Messe-Startablauf (Jeden Tag in 4 Schritten)

### Schritt 1: Hardware anschließen
1. ESP32 per USB an den Simulator-PC anschließen (COM-Port, z. B. `COM6`).
2. Sicherstellen, dass der physische **Not-Aus (E-Stop)** entriegelt ist und alle Endschalter frei sind.

### Schritt 2: Ngrok-Tunnel starten (Terminal 1)
Falls Besucher per Mobilfunk oder ohne Messe-WLAN einchecken sollen, in einem eigenen Terminal starten:
```powershell
ngrok http --url=flatfoot-riptide-margarine.ngrok-free.dev 8080
```
*(Alternativ ohne feste Domain `ngrok http 8080` – dann ändert sich die URL bei jedem Start.)*

### Schritt 3: HEXADRIVE Control Hub starten (Terminal 2)
Starte das System passend zum Ngrok-Port (`8080`, oder `8000` ohne Angabe):
```powershell
python main_controller.py --web-port 8080
```
Es öffnet sich der zentrale **HEXADRIVE Control Hub** mit 5 Live-Kacheln und dem Hintergrund-Webserver.

### Schritt 4: Stand-TV & Ngrok-QR aktivieren
1. Im **HEXADRIVE Control Hub** rechts unten in **Kachel 5 (System-, Ngrok-Tunnel-Status & Live QR-Check-in)** direkt auf **„Ngrok automatisch erkennen (Port 4040)“** klicken.
   * Die URL `https://<DEINE-NGROK-URL>/checkin` wird sofort übernommen und der **Live-QR-Code** direkt in Kachel 5 sowie am Stand-TV aktualisiert.
2. In **Kachel 3** auf **„Stand-TV Vollbild öffnen (/tv)“** klicken, das Browser-Fenster auf den **2. Monitor** ziehen und mit **`F11`** auf Vollbild schalten.
3. Optional in **Kachel 1** auf **„6DoF Motion & Tuning öffnen“** klicken, falls Achsen-Intensitäten oder ESP32-Geschwindigkeiten angepasst werden sollen.

---

## 3. Zugriff auf die Admin-Seite von anderen Geräten (Tablet / Smartphone)

Wenn du **nicht direkt am Simulator-PC sitzt**, erreichst du den Admin-Leitstand über einen der beiden Wege:

### Weg A: Über Ngrok (überall, auch per Mobilfunk)
1. Im Tablet-/Handy-Browser die **Basis-URL** öffnen *(ohne `/checkin`!)*:
   ```
   https://flatfoot-riptide-margarine.ngrok-free.dev/
   ```
2. Oben auf **„2. Admin-Leitstand“** (oder **„3. Settings“**) tippen.
3. **Admin-PIN eingeben** (Standard-PIN: **`2026`**) → anmelden.

### Weg B: Im selben lokalen WLAN (ohne Internet / Ngrok)
1. Lokale IP-Adresse des Simulator-PCs am PC nachschauen (`ipconfig`, z. B. `192.168.1.50`).
2. Am Tablet im Browser öffnen:
   ```
   http://192.168.1.50:8080/
   ```
3. Tab **„2. Admin-Leitstand“** wählen und mit der **Admin-PIN** (`2026`) anmelden.

> **Sicherheitshinweis:** Aus Sicherheitsgründen ist der Admin-Bereich von externen Geräten immer durch die PIN geschützt. Nach **5 falschen PIN-Eingaben** wird die IP-Adresse automatisch für **15 Minuten** gesperrt. Die Standard-PIN **`2026`** kannst du im Tab **3. Settings** jederzeit ändern.

---

## 4. Laufender Betrieb während *F1 24*

### Option A: Direkt am Simulator-PC (mit In-Game Mini-Overlay)
1. *F1 24* starten (im Spiel unter Telemetrie-Einstellungen: **UDP = Ein**, **Port = 4123**, **Format = 2023/2024**).
2. In der oberen Schnellleiste des **HEXADRIVE Control Hubs**: **COM verbinden** → **ESP32 START** → **F1 24 TELEMETRIE STARTEN**.
3. In **Kachel 4** auf **„In-Game Mini-Overlay Ein/Aus“** klicken: Ein kleines, verschiebbares Fenster bleibt immer im Vordergrund über *F1 24*.
4. Ablauf je Fahrer:
   * **Aufrufen:** Nächster Besucher bekommt grünen Vollbild-Alarm am Handy.
   * **Start:** Besucher steigt ein → **Start** klicken (Preset *Sanft / Standard / Intensiv* wird automatisch geladen & Timer startet).
   * **Ende:** Fahrt vorbei → **Ende** klicken (optionaler ESP32-Soft-Stop, Besucher erhält seine 9:16 Share-Card).

### Option B: Über das Admin-Tablet
* Im Tab **2. Admin-Leitstand** stehen dieselben Aktionen (**Aufrufen**, **Fahrt starten**, **Fahrt beenden + Rundenzeit eintragen**, **No-Show**, **VIP einfügen**, **Reihenfolge verschieben**) sowie die Hardware-Buttons **ESP32 Start / Stop** zur Verfügung.

---

## 5. Nach der Messe (DSGVO & Tagesabschluss)

1. Im Web Control Center auf **„3. Settings, Strecken & DSGVO“** gehen.
2. Optional **„CSV-Export“** herunterladen (Statistik / Rundenzeiten).
3. Auf **„DSGVO: Kontakte anonymisieren“** klicken, um Telefonnummern und E-Mail-Adressen abgeschlossener Fahrten unwiderruflich zu löschen.
4. Mit **„Tages-Reset (Queue leeren)“** die Warteschlange für den nächsten Messetag zurücksetzen.
5. In der Desktop-GUI **STOP / EINSTIEG (Unten)** drücken, damit die Plattform sicher in die Parkposition fährt, und danach die App schließen.

---

## 6. Vollautomatische Session-Engine, „Ferner Modus“ & Home-/Live-Test Checkliste

### A. Vollautomatischer Messe-Zyklus (End-to-End)
1. **Nächsten Fahrer laden:** Im Admin-Leitstand (oder In-Game-Overlay) auf **„Nächsten ins Cockpit laden (Overlay + Homing)“** klicken.
   - Das transparente Cockpit-Overlay erscheint über dem pausierten *F1 24* (inkl. **großem rotem Pfeil nach rechts** als Sicherheits-Hinweis auf den rechtsseitigen physischen Not-Aus-Taster).
   - Gleichzeitig sendet HEXADRIVE bereits `CSTARTX` an den ESP32, damit die Plattform während des Briefings hochfährt und nullt.
2. **Profilwahl durch den Fahrer (MOZA Lenkrad oder Tastatur):**
   - **Links / Rechts (`A`/`D`, Pfeiltasten `◀`/`▶`, MOZA Schaltwippen / D-Pad):** Wechsel zwischen *Sanft / Besucher*, *Standard*, *Intensiv / Racer* und *Ferner Modus*. Jede Eingabe setzt den **15-Sekunden-Countdown** zurück.
   - **Bestätigen (`Enter` / `Leertaste` / Lenkrad-Buttons / Klick):** Fixiert das Preset, setzt den ESP32-Speed sowie das MOZA-FFB-Profil und wartet auf `ESP32 RUNNING (State 5)` (im Trockenlauf ohne ESP32 sofort bereit).
   - Ohne Eingabe startet nach 15 s automatisch das **Standard**-Profil.
3. **Automatischer F1-Neustart & Telemetrie-Überwachung:**
   - Die Engine navigiert das *F1 24* Pause-Menü per Scan-Code-Makro zu *„Session neu starten“* und schaltet 6DoF-Motion aktiv.
   - **Out-Lap-Filter (`countOutLap = False`):** Die erste angebrochene Ausfahrtsrunde zählt noch nicht auf das Rundenlimit.
   - **Off-Track-Erkennung:** Ungültige Runden zählen für Runden-/Zeitlimit, gelangen jedoch standardmäßig nicht ins Leaderboard (umschaltbar unter *Settings → Ungültige Runden werten*).
   - **Unfall / DNF (`resultStatus` 4, 5, 7):** Sofortiger Soft-Park, Auto-Pause (`ESC`) und Anzeige der End-Karte; einfacher Dreher lässt weiterfahren.
4. **Session-Ende, Abbruch vs. Not-Stopp:**
   - Bei Rundenlimit oder Ablauf der Slot-Zeit (inkl. `20 s` Nachlaufzeit für eine laufende fliegende Runde) pausiert die Engine *F1 24*, stellt die Plattform neutral (`CSTOPX`), speichert die beste gültige Runde und zeigt 10 s lang die Ergebnis-Karte (Rang & QR/Ticket).
   - **„Session abbrechen“:** Geordneter Soft-Stopp ohne Leaderboard-Eintrag.
   - **„NOT-STOPP“ (Button oder physischer Taster):** Sofortiger Bewegungsabbruch + Game-Pause + Alarm-Banner auf allen Displays bis zur ausdrücklichen Quittierung.

### B. „Ferner Modus“ & Live Motion-Schieberegler am Tablet
* **Ferner Modus:** Voreingestelltes Hochleistungs-Profil mit `masterIntensity = 1.75`, schnellerer ESP32-Ansteuerung (`runningIntervalUs = 2200`) und `100 %` Wheelbase-FFB.
* Im Tab **2. Admin-Leitstand** stehen 4 Echtzeit-Schieberegler (*Master-Gain*, *Glättung Alpha*, *Achsen-Skalierung*, *ESP32 Schritt-Intervall µs*) bereit:
  - Änderungen gelten **standardmäßig nur temporär für den aktuellen Fahrer** (der nächste Gast startet wieder mit dem sauberen Preset).
  - Über **„Als Preset-Standard speichern“** werden die aktuellen Slider-Werte dauerhaft in `simulator_config.json` gesichert.
* Walk-In-Gäste können im Formular über **„Regulär ans Ende einreihen“** (ohne VIP-Platz #1) normal hinten angestellt werden; mit **„Ans Ende“** in der Tabelle wird ein wartender Gast ans Tabellenende geschoben.

### C. Home-Test Suite (Testen zu Hause ohne Rig & ohne F1 24)
1. Control Hub starten (`python main_controller.py`).
2. In **Kachel 1** auf **„3D Plattform-Visualisierung öffnen“** klicken (alternativ in MATLAB [`matlab/hexadrive_3d_visualizer.m`](../matlab/hexadrive_3d_visualizer.m) starten, lauscht automatisch auf UDP-Mirror-Port **`4124`**).
3. In **Kachel 4** (oder im Admin-Leitstand) **„Home-Test: Mock F1-24 Rennen Ein/Aus“** aktivieren.
4. Der eingebaute `F1MockUdpSender` sendet ein realistisches 60 Hz *F1 24*-Rennen auf `127.0.0.1:4123`; die 3D-Stewart-Plattform bewegt alle 6 Aktuatoren, Hörner und G-Kräfte in Echtzeit mit.

### D. Schritt-für-Schritt Checkliste: F1 24 Live-Test am Laptop
1. **F1 24 Grafik:** Unter *Video-Modus* **„Fenster ohne Rahmen“ (Borderless Windowed)** einstellen, damit das Always-on-Top Cockpit-Overlay sauber über dem Spiel schwebt.
2. **F1 24 Telemetrie-Einstellungen:**
   - **UDP-Telemetrie:** `Ein`
   - **UDP-Broadcast-Modus:** `Aus`
   - **UDP-IP-Adresse:** `127.0.0.1`
   - **UDP-Port:** **`4123`**
   - **UDP-Senderate:** `60 Hz`
   - **UDP-Format:** `2024` (auch `2023` kompatibel)
3. **Spielmodus wählen:** *F1 World → Time Trial (Zeitfahren)* auf einer beliebigen Strecke (z. B. Red Bull Ring) starten; Fahrzeug auf der Strecke pausieren (`ESC`) oder fahren lassen.
4. **Makro-Trockentest:** Im Admin-Leitstand auf **„F1-Reset-Makro testen“** klicken und prüfen, ob *F1 24* im Pause-Menü sauber *„Session neu starten“* anwählt (Wartezeiten ggf. in `controller/input_macros.py` feinjustieren).
5. **Vollautomatischen Zyklus prüfen:** Test-Ticket einchecken → **„Nächsten ins Cockpit laden“** → Preset am MOZA-Lenkrad oder mit `Pfeil rechts` + `Enter` bestätigen → **3D-Visualisierung** beobachten: Out-Lap (Runde 1) wird übersprungen, Runde 2 zählt als gezeitete Runde 1/3, und nach dem Rundenlimit fährt alles sauber in Pause + Parkposition.
