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
