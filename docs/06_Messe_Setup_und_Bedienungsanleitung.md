# HEXADRIVE – Schritt-für-Schritt Setup- & Bedienungsanleitung (Messebetrieb)

Diese Anleitung beschreibt praxisnah, wie du das gesamte **HEXADRIVE-System** (6DoF-Plattform, Vollbild-Cockpit-Overlay, F1 24 Telemetrie, Warteschlange, Stand-TV, Ngrok und Admin-Tablet) vor Ort einrichtest, startest und bedienst.

---

## 1. Einmalige Voraussetzungen & *F1 24* Grundeinstellungen

### A) System & Ngrok (einmalig pro Simulator-PC)
1. **Python-Abhängigkeiten:** `fastapi`, `uvicorn`, `websockets`, `Jinja2`, `pillow`, `reportlab`, `httpx` und `pyserial` sind installiert.
2. **Ngrok eingerichtet:** Prüfen mit `ngrok version` (`>= 3.29.0`) und einmalig Authtoken speichern:
   ```powershell
   ngrok config add-authtoken <DEIN_NGROK_TOKEN>
   ```

### B) *F1 24* Einstellungen (zwingend vor Messebeginn)
1. **Video-Modus:** **„Fenster ohne Rahmen“ (Borderless Windowed)** wählen — nur so schwebt das transparente Always-on-Top Vollbild-Overlay (`controller/gui/ingame_overlay.py`) sauber über dem Spiel.
2. **Telemetrie-Einstellungen:**
   * **UDP-Telemetrie:** `Ein`
   * **UDP-Broadcast-Modus:** `Aus`
   * **UDP-IP-Adresse:** `127.0.0.1`
   * **UDP-Port:** **`4123`**
   * **UDP-Senderate:** `60 Hz`
   * **UDP-Format:** `2024` (auch `2023` kompatibel)
3. **Spielmodus vorbereiten:** *F1 World → Time Trial (Zeitfahren)* auf der gewünschten Strecke starten, auf die Strecke fahren und **einmal `ESC` drücken**, sodass das Pause-Menü exakt auf dem obersten Punkt (**„Session neu starten“**) stehen bleibt.

---

## 2. Täglicher Messe-Start in 3 Schritten

Dank **Auto-Start** von F1 UDP & Ngrok sowie **`🚀 1-KLICK MESSE-START`** dauert das Hochfahren nur noch wenige Sekunden:

### Schritt 1: Hardware einschalten
1. Hauptschalter am Schaltschrank einschalten und physischen **Not-Aus-Schlagtaster** entriegeln.
2. ESP32 per USB mit dem Simulator-PC verbinden (z. B. `COM6`) und Lenkrad/Pedale einschalten.

### Schritt 2: HEXADRIVE Control Hub starten
```powershell
python main_controller.py
# Optional mit Port-Override: python main_controller.py --web-port 8080 --port COM6
```
Beim Start passieren automatisch im Hintergrund:
* Aktivierung der Windows **Per-Monitor DPI Awareness (`SetProcessDpiAwareness(2)`)** für pixelgenaues Vollbild.
* Start des **FastAPI/WebSocket-Backends** (Standardport `8000`) und der `AutomatedSessionEngine`.
* Automatischer Start des **F1 24 UDP-Listeners (Port `4123`)**.
* Automatischer Hintergrundstart des **Ngrok-Tunnels** (`ngrok http <webPort>`, optional mit gesetztem `HEXADRIVE_NGROK_DOMAIN`, verdeckt ohne extra Fenster) inkl. Live-Aktualisierung des QR-Codes.

### Schritt 3: Betriebsmodus wählen (Freizeit vs. Messe-Modus) & Stand-TV
1. Oben rechts in der blauen Schnellstart-Leiste des Control Hubs befindet sich der Umschalter **`MESSE-MODUS`**:
   * **`⚪ MESSE-MODUS: AUS (Freizeit · Klick → AN)`:** Schaltet das System in den freien SimTools-Betrieb (`enterFreePlayMode()`): F1-Telemetrie & ESP32 laufen direkt ohne Gäste-Queue oder Vollbild-Overlay.
   * **`🟢 MESSE-MODUS: AN (Klick → Freizeit)`:** Verbindet ESP32 (`COM`), stellt F1 UDP & Ngrok sicher, aktiviert das **Vollbild-Cockpit-Overlay**, schaltet Auto-Zyklus an und lädt den ersten wartenden Gast.
2. In **Kachel 3** auf **„Stand-TV Vollbild öffnen (/tv)“** klicken, das Browser-Fenster auf den **2. Monitor** ziehen und mit **`F11`** auf Vollbild stellen.
3. Optional in **Kachel 1** auf **„6DoF Motion & Tuning öffnen“** klicken, falls das klassische 4-Tab-SimTools-Fenster separat gebraucht wird.

---

## 3. Der vollautomatische Fahrer-Kreislauf (4 Phasen)

Sobald sich der erste Gast per QR-Code eingecheckt hat, lädt der Operator ihn im **Admin-Leitstand** einmalig mit **„1. Nächsten ins Cockpit laden“** — danach läuft der Wechsel über den **15s Auto-Zyklus** vollautomatisch:

1. **Phase 1 — Willkommen & Profilwahl (`WELCOME_PREP`):**
   * Auf dem Simulator-Bildschirm erscheint das cleane Vollbild-Begrüßungs-Overlay. Die **6DoF-Plattform bleibt dabei ruhig in Parkposition** (kein Zeitdruck beim Einsteigen und Anschnallen).
   * Der Gast wählt per Schaltwippen/Lenkradtasten (`◀ ▶` + `OK`), Tastatur (`1–4` / `◀ ▶` + `ENTER`) oder Maus eines von 3 Profilen: **SANFT (40%)**, **STANDARD (70%)** oder **RACER (100%)**.
   * *Verstecktes Profi-Profil:* Drückt man bei **RACER** noch einmal nach **rechts** (oder Taste `4`), klappt der **FERNER MODUS (115%)** auf.
2. **Phase 2 — Sicherheits-Einweisung & Plattform-Nullen (`HOMING_WAIT`):**
   * Nach Profilbestätigung erscheint der Vollbild-Einweisungs-Screen: **RECHTS: GAS**, **MITTE: BREMSE**, **NICHT SCHALTEN (Automatik)** plus großes rotes **Not-Stopp-Banner** (*„Bei Unwohlsein oder Gefahr sofort den GROSSEN ROTEN NOT-STOPP-KNOPF RECHTS drücken und Personal Bescheid geben“*).
   * **Gleichzeitig** fährt die Plattform per `CSTARTX` in die Start-/Betriebsposition.
3. **Phase 3 — Rennen & 5-Zonen Broadcast HUD (`RACING`):**
   * Sobald Plattform bereit (`stateId == 5`) und Einweisung abgeschlossen sind, schaltet das Overlay auf **Click-Through-Transparenz (`WS_EX_TRANSPARENT`)** um und sendet genau ein **`ENTER`** an *F1 24* (da *F1 24* bereits pausiert auf *„Session neu starten“* steht).
   * Auf dem Schirm schwebt das **5-Zonen F1 Broadcast HUD**:
     * *Oben Mitte (Halo-Bar):* Fahrername & Modus, `OUT-LAP` / `LAP X/Y`, Live-Delta, aktuelle Rundenzeit (**rot + INVALID LAP** bei Track-Limits) und Restzeit.
     * *Oben Links:* `BEST` & Tages-/Strecken-`RECORD`.
     * *Oben Rechts:* `HEXADRIVE 6DoF | <Gain>%` & grüne Status-LED.
     * *Mitte Links:* Neon-`SECTOR SPLITS (S1–S3)`, live **G-Force-Radar** und `DRS`-Status.
     * *Unten Rechts:* **20 Neon-RPM-LEDs**, Gang, `KM/H`, schmale kontraststarke vertikale **THR / BRK**-Balken und `ERS`-Stand.
   * *Fairness & Schutz:* Out-Lap zählt standardmäßig nicht als gezeitete Runde (`countOutLap = False`); ein Terminal-Crash/DNF (`resultStatus` `4, 5, 7`) oder Slot-/Rundenlimit beendet die Session geordnet.
4. **Phase 4 — Fahrtende & 15s Ergebnis-Screen (`SESSION_END`):**
   * Nach der letzten Runde (inkl. optional `20 s` Nachlaufzeit für eine laufende fliegende Runde) drückt HEXADRIVE automatisch **`ESC`** (*F1 24* pausiert sofort wieder exakt auf *„Session neu starten“*) und senkt die Plattform per **`CSTOPX`** sanft in die Parkposition ab.
   * Für **15 Sekunden** erscheint der Vollbild-Abschluss-Screen mit **TAGES-RANG**, **DEINE BESTZEIT**, **MODUS** und dem Hinweis, bis zum Stillstand angeschnallt sitzen zu bleiben.
   * Nach Ablauf der 15 Sekunden startet automatisch Phase 1 für den nächsten Gast in der Warteschlange (oder das System kehrt bis zum nächsten Check-in in Standby zurück).

---

## 4. Bedienung des Admin-Leitstands (Live-Betrieb vs. Debugging)

Im Web Control Center (**Tab 2: Admin-Leitstand**) sind Live-Messebetrieb und Testwerkzeuge sauber getrennt:

* **5-Schritte-Phasenanzeige:** `1. Bereit` → `2. Profil` → `3. Einweisung` → `4. Rennen` → `5. Ergebnis (15s)` zeigt jederzeit die aktuelle Phase.
* **Die 4 Live-Buttons:**
  1. **`1. Nächsten ins Cockpit laden`:** Holt den nächsten wartenden Fahrer in Screen 1 (Willkommen).
  2. **`2. Weiter / Starten (Bestätigen)`:** Bestätigt stellvertretend Screen 1 (Profil) bzw. Screen 2 (Einweisung), falls ein Gast am Lenkrad Hilfe braucht.
  3. **`Session beenden (ESC + Soft-Park)`:** Geordneter vorzeitiger Abbruch ohne Leaderboard-Eintrag.
  4. **`NOT-STOPP AUSLÖSEN`:** Sofortiger Bewegungsabbruch + Game-Pause + roter Alarm auf allen Bildschirmen (erst nach Quittierung wieder frei).
* **Auto-Zyklus unterbrechen (`⏸ Auto-Zyklus unterbrechen` / `▶ fortsetzen`):** Pausiert den automatischen Fahrerwechsel nach den 15 s (z. B. für kurze Durchsagen oder Sitzumbau), ohne Tickets zu verlieren.
* **Eingeklappte Schublade `🛠️ Debugging, Einzel-Hardware & Home-Test`:** Enthält *Mock-F1 Start/Stop*, *F1-Reset-Makro testen*, manuelles *ESP32 START/STOP* sowie manuelle Rundenzeit-Eingabe.
* **Live Motion-Schieberegler & Walk-In:** Änderungen an den 4 Motion-Slidern gelten temporär nur für den aktiven Fahrer (oder mit *„Als Preset-Standard speichern“* dauerhaft). Walk-In-Gäste können wahlweise auf **Platz #1 (VIP)** oder **regulär ans Ende** eingereiht werden.
* **Sofortiges Feedback:** Jeder Klick sowohl im Web-Leitstand als auch im Control Hub bestätigt sofort visuell über Button-Highlight und Toast-Meldung.

### Die 3 Betriebsmodi (Tab 3 → Settings)
* **`MESSE`:** Öffentlicher QR-Check-in ist offen, Queue und automatischer 15s-Fahrerwechsel laufen normal.
* **`FREE_PLAY`:** VIP-, Vorführ- & Pause-Modus — neuer Check-in ist gesperrt, die bestehende Warteschlange bleibt für später vollständig erhalten.
* **`WARTUNG`:** Komplettpause für Wartung, Tests und Hardware-Kalibrierung (Check-in zu, Hinweisbanner am Stand-TV).

---

## 5. Zugriff von Tablet / Handy, Home-Test & Tagesabschluss

### Zugriff vom Tablet/Smartphone (Admin)
* **Über Ngrok:** Die im Control Hub (Kachel 5) angezeigte Ngrok-Basis-URL `https://<deine-ngrok-url>/` *(ohne `/checkin`!)* → Tab **„2. Admin-Leitstand“** → **Admin-PIN eingeben** (Standard: **`2026`**).
* **Im lokalen WLAN:** `http://<PC-IP>:8000/` (bzw. gewählter `--web-port`) → PIN eingeben.
* Nach **5 falschen PIN-Versuchen** innerhalb von 10 Minuten sperrt das System die anfragende IP für **15 Minuten** (`429`).

### Home-Test Suite (ohne Simulator-Hardware & ohne *F1 24*)
1. `python main_controller.py` starten.
2. In **Kachel 1** auf **„3D Plattform-Visualisierung öffnen“** klicken (oder [`matlab/hexadrive_3d_visualizer.m`](../matlab/hexadrive_3d_visualizer.m) auf UDP Mirror-Port **`4124`** ausführen).
3. Im Hub (Kachel 4) oder im Admin-Leitstand unter **Debugging** **„Mock-F1 Start/Stop“** aktivieren — der `F1MockUdpSender` sendet nun ein komplettes 60-Hz-*F1 24*-Rennen (Motion + Sektorzeiten + CarTelemetry).

### Nach der Messe (DSGVO & Herunterfahren)
1. Im Tab **„3. Settings, Strecken & DSGVO“** optional **„CSV-Export herunterladen“** sichern.
2. Auf **„Kontaktdaten anonymisieren (DSGVO)“** klicken (löscht freiwillige E-Mails & Telefonnummern unwiderruflich; Nicknames und Bestzeiten bleiben erhalten).
3. Mit **„Tages-Warteschlange zurücksetzen“** offene Tickets bereinigen, oben rechts im Control Hub **`STOP / EINSTIEG`** drücken und nach Stillstand das Programm schließen.
