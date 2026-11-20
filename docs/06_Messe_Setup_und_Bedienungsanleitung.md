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
1. Oben rechts im Header des Desktop App Hubs (`/app`) befindet sich der Master-Schalter **`MESSE` / `FREIZEIT`**:
   * **`FREIZEIT` (aus):** Schaltet das System in den freien SimTools-Betrieb (`enterFreePlayMode()`): F1-Telemetrie & ESP32 laufen direkt ohne Gäste-Queue oder Vollbild-Overlay.
   * **`MESSE` (an):** Verbindet ESP32 (`COM`), stellt F1 UDP & Ngrok sicher, aktiviert das **Vollbild-Cockpit-Overlay**, schaltet Auto-Zyklus an und lädt über **`Nächster`** den ersten wartenden Gast.
2. Unter **Messe & HUD → Stand-TV & Displays** (oder über den Button im Online-Admin-Panel) auf **„Stand-TV Display (/tv)“** klicken, das Browser-Fenster auf den **2. Monitor** ziehen und mit **`F11`** auf Vollbild stellen.
3. Das integrierte **SimTools Studio** und der **1:1 Digital Twin** befinden sich jetzt direkt links in der Desktop-App-Seitenleiste (bzw. unter `/dev-sim`).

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

## 4. Bedienung des Online Admin-Leitstands (`/`)

Im Web Control Center (**Tab 2: Admin-Leitstand** & **Tab 3: Settings**) sorgt die KPI-Leiste + 3 Sub-Tabs pro Bereich für sofortige Übersicht auf PC & Tablet:

* **KPI-Leiste oben:** Aktives Cockpit & Phase, Warteschlange & Nächster Fahrer, Runden/Bestzeit sowie ESP32- & Web-Theme-Status.
* **Sub-Tab `1. Cockpit & Warteschlange`:** 5-Schritte-Phasenanzeige (`1. Bereit` → `2. Profil` → `3. Einweisung` → `4. Rennen` → `5. Ergebnis (15s)`), die 4 Live-Buttons (*1. Nächsten ins Cockpit laden*, *2. Weiter / Starten*, *Session beenden (ESC + Soft-Park)*, *NOT-STOPP AUSLÖSEN*), Auto-Zyklus-Schalter, Walk-In/VIP-Einschub sowie Live-Suchfilter in der Warteschlange.
* **Sub-Tab `2. Live 6DoF Tuning & Hardware`:** Live Motion-Slider, ESP32 START/STOP, Mock-F1, Reset-Makro-Test und manuelle Bestzeit-Eintragung.
* **Sub-Tab `3. Letzte Fahrten & Export`:** Letzte Ergebnis-Karten inkl. Ticket/Share-Card-Links, CSV-Export und Tages-Reset.
* **Tab 3 Settings (`1. Modus, Strecke & Design` | `2. Zeiten, Limits & Ngrok QR` | `3. In-Game HUD, PIN & DSGVO`):** Inklusive direktem Farb-Theme-Umschalter für Website, Stand-TV & Ticket sowie fester unterer Save-Bar.

### Die 3 Betriebsmodi (Tab 3 → Settings)
* **`MESSE`:** Öffentlicher QR-Check-in ist offen, Queue und automatischer 15s-Fahrerwechsel laufen normal.
* **`FREE_PLAY`:** VIP-, Vorführ- & Pause-Modus — neuer Check-in ist gesperrt, die bestehende Warteschlange bleibt für später vollständig erhalten.
* **`WARTUNG`:** Komplettpause für Wartung, Tests und Hardware-Kalibrierung (Check-in zu, Hinweisbanner am Stand-TV).

---

## 5. Zugriff von Tablet / Handy, Home-Test & Tagesabschluss

### Zugriff vom Tablet/Smartphone (Admin)
* **Über Ngrok:** Die im Hub (**Messe & HUD → Stand-TV & Displays**) angezeigte Ngrok-Basis-URL `https://<deine-ngrok-url>/` *(ohne `/checkin`!)* → Tab **„2. Admin-Leitstand“** → **Admin-PIN eingeben** (Standard: **`2026`**).
* **Im lokalen WLAN:** `http://<PC-IP>:8000/` (bzw. gewählter `--web-port`) → PIN eingeben.
* Nach **5 falschen PIN-Versuchen** innerhalb von 10 Minuten sperrt das System die anfragende IP für **15 Minuten** (`429`).

### Home-Test Suite & 1:1 Digital Twin (ohne Simulator-Hardware)
1. `python main_controller.py` starten.
2. In `/app` links auf **Digital Twin** klicken (oder `/dev-sim` öffnen) und **Full System Bridge (Live)** aktivieren.
3. Optional zusätzlich im Tab **SimTools Studio → Hardware & Ports** **Mock-F1 60Hz Test** starten oder direkt **F1 24** auf Port `4123` senden lassen — siehe [07 — 1:1 Digital Twin Handbuch](07_Digital_Twin_und_Dev_Simulator_Handbuch.md).

### Nach der Messe (DSGVO & Herunterfahren)
1. Im Tab **„3. Settings, Strecken & DSGVO“** optional **„CSV-Export herunterladen“** sichern (inkl. Tagesstatistik: Gesamtdistanz `km`, Runden, Durchsatz `Fahrer/h`).
2. Auf **„Kontaktdaten anonymisieren (DSGVO)“** klicken (löscht freiwillige E-Mails & Telefonnummern unwiderruflich; Nicknames und Bestzeiten bleiben erhalten).
3. Mit **„Tages-Warteschlange zurücksetzen“** offene Tickets bereinigen, oben rechts im Control Hub **`STOP / EINSTIEG`** drücken und nach Stillstand das Programm schließen.

> **Tipp vor Event-Beginn:** Starte einmalig unter **Messe & HUD → 10s Pre-Flight Systemcheck** das sanfte 4s Test-Manöver, prüfe Watchdog & Sensoren und gib das System per **„Bewegung sauber — Freigeben ✓“** frei. Alle neuen Turnier- & Operator-Tools sind in [09 — Multi-Game, Turnier & Operator-Handbuch](09_Multi_Game_Turnier_und_Operator_Handbuch.md) beschrieben.
