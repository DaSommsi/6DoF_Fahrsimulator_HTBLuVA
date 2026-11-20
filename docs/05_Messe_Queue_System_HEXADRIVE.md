# HEXADRIVE – Virtuelles Warteschlangen- & Messe-Leitsystem (Modul 1)

Dieses Dokument beschreibt den Betrieb, die Architektur, das Dual-Monitor-Messe-Setup, die Ngrok-Anbindung, die Sicherheits- und DSGVO-Mechanismen sowie die vorbereiteten Erweiterungspunkte (Hooks) von **HEXADRIVE Modul 1**.

---

## 1. Systemüberblick & Weboberflächen

Alle Browser-Ansichten werden zentral vom integrierten FastAPI/WebSocket-Server (`controller/web/server.py`, Standardport `8000`) bereitgestellt und greifen auf dieselbe SQLite-WAL-Datenbank (`data/hexadrive.db`) zu:

| Route / Ansicht | Zielgerät | Zweck |
| :--- | :--- | :--- |
| `/dev-sim` | Entwickler-Monitor (Dual-Screen) | **1:1 Physical Digital Twin & Dev Simulator**: Interaktive 3D Stewart-Plattform, 6 Induktiv-Sensoren, Schaltschrank (Pilz E-Stop, START/STOP), Virtual Cockpit, 3-Modi F1-Generator & E2E-Testläufe (`/api/dev-sim/*`) |
| `/app` | Simulator-PC (Desktop Control Hub) | **Holo-Glass Desktop App Hub**: Vereint Control Hub, 4-Tab SimTools Studio, Messe/HUD, Datenbank, Digital Twin & Dual-Theme Settings |
| `/` | Simulator-PC / Admin-Tablet | **Unified Web Control Center** mit Top-Navigation für *Stand-TV & Leaderboard*, *Admin-Leitstand* (KPI-Leiste + 3 Sub-Tabs) und *Settings, Strecken & DSGVO* (3 Sub-Tabs + Web-Theme-Picker) |
| `/tv` | 2. Monitor (Stand-TV im F11-Vollbild) | Ablenkungsfreies **Stand-TV Board**: Aktiver Fahrer + Countdown, nächster Aufruf, Warteliste, Tages-/All-Time-Leaderboard & großer QR-Code |
| `/checkin` | Besucher-Smartphone (per QR-Scan) | **Vereinfachter Mobile-Check-in**: Nickname-Fokus oben, einklappbare optionale Kontaktfelder, eine einzige Pflicht-Checkbox mit In-Page-Rechtstext-Modals & Ticket-Resume (`localStorage`) |
| `/legal/dsgvo`, `/legal/haftung`, `/legal/teilnahme` | Besucher-Smartphone | Vollständige ausformulierte Rechtstext-Seiten für die HTBLuVA Salzburg (Datenschutz, Haftungsausschluss, Teilnahmebedingungen ab `100 cm`, kleiner/jünger mit Erziehungsberechtigten) |
| `/api/legal` | Alle Clients | Strukturierte JSON-Rechtstexte passend zu den aktiven Settings |
| `/ticket/<token>` | Besucher-Smartphone | **WebSocket Live-Ticker**: Echtzeit-Position & Wartezeit, 2-Stufen-Aufrufalarm, Audio-/Vibrations-Button, Snooze (`+3`), Storno & **9:16 Share-Card PNG** |
| `/api/qr.png` | Stand-TV / Poster | Dynamisch offline über `reportlab` + `Pillow` erzeugter QR-Code auf `<publicBaseUrl>/checkin` |
| `/api/ticket/<token>/share-card.png` | Smartphone nach Fahrtende | Generierte `1080×1920` (9:16) Instagram-Story / WhatsApp Ergebnis-Karte |
| `/ws/live` | Alle Clients | Echtzeit-WebSocket (`role=public`, `role=admin`, `role=ticket`) |
| `/api/session/state`, `/api/session/overlay/select` | Overlay / Admin / Wheel | Live-State der `AutomatedSessionEngine`, Profilwahl (`Sanft`..`Ferner Modus`) & 2-Stufen-Bestätigung (`WELCOME_PREP` $\rightarrow$ `HOMING_WAIT` $\rightarrow$ `RACING`) |
| `/api/admin/session/auto-cycle` | Admin-Leitstand | Pausiert oder setzt den automatischen 15s-Fahrerwechsel (`autoCycleEnabled`) zwischen den Sessions fort |
| `/api/admin/motion/live`, `/api/admin/motion/save-preset` | Admin-Tablet | Temporäre Live-Schieberegler (Gain, Alpha, Scale, ESP-µs) und optionales Speichern als Preset-Standard |

---

## 2. Startmodi (`main_controller.py`)

Das gesamte System wird weiterhin über einen einzigen Befehl gestartet:

```bash
# 1. Standardstart: HEXADRIVE Control Hub (Launcher) + Web-Server (Port 8000)
python main_controller.py

# 2. Alternativer Web-Port oder COM-Port Override
python main_controller.py --web-port 8080 --port COM6

# 3. Headless Web-Only-Modus (ohne Desktop-Tkinter-GUI, z. B. für reinen Tablet-/Browserbetrieb)
python main_controller.py --mode web-only --web-port 8000

# 4. Control Hub ohne Web-Server (Offline-Werkstattbetrieb)
python main_controller.py --no-web
```

---

## 3. HEXADRIVE Control Hub, Dual-Monitor-Workflow & Vollbild-Cockpit-Overlay

`python main_controller.py` aktiviert Windows Per-Monitor-DPI-Awareness (`SetProcessDpiAwareness(2)`), startet beim Öffnen automatisch den **F1 24 UDP-Listener (`Port 4123`)** sowie den **Ngrok-Tunnel** im Hintergrund und zeigt den kompakten **HEXADRIVE Control Hub** (`controller/gui/control_hub.py`) mit:
* **Schnellstart-Leiste & `🚀 1-KLICK MESSE-START`:** Permanente 3-Schritte-Checkliste direkt unter dem Header inkl. 1-Klick-Start (ESP32 verbinden, F1 UDP prüfen, Ngrok prüfen, Vollbild-Overlay aktivieren) und Status-/Button-Feedback-Badge (`_hubFeedbackBadge`).
* **5 Live-Kacheln:**
  1. **Kachel 1 – 6DoF Motion & Tuning Studio:** Zeigt Live-Preset, F1-UDP-Paketrate sowie 6DoF-Pose und öffnet per Klick das entkoppelte 4-Tab-SimTools-Fenster (`controller/gui/app_window.py`) oder die 3D-Plattform-Visualisierung (`controller/gui/platform_3d_view.py`).
  2. **Kachel 2 – Messe-Leitstand & Queue-Manager:** Zeigt aktiven Fahrer, Warteschlangen-Zähler, 1-Klick-Queue-Tasten und öffnet das vor-authentifizierte Browser-Admin-Dashboard (`/`).
  3. **Kachel 3 – Stand-TV Display (2. Monitor):** Öffnet `/tv` für Monitor 2 (`F11` Vollbild) und zeigt Modus + Tagesbestzeit.
  4. **Kachel 4 – F1 In-Game Cockpit-Overlay & HUD:** Schaltet das Vollbild Swiss-Motorsport Overlay (`controller/gui/ingame_overlay.py`) über *F1 24* ein/aus und bietet den *Mock F1-24*-Home-Test.
  5. **Kachel 5 – System-, Ngrok-Tunnel-Status & Live QR-Check-in:** Zeigt lokale/öffentliche URLs, Ngrok-Auto-Detect (Port `4040`), URL-Tools und eine automatische **`136×136` Live-QR-Vorschau**.

### Vollbild-Cockpit-Overlay (`controller/gui/ingame_overlay.py`):
* **True-Fullscreen über DPI-Awareness & Win32 `GetMonitorInfoW`:** Skaliert automatisch auf die volle Monitor-Auflösung (`1080p`, `1440p`, `4K`).
* **Screen 1 – Willkommen & Profilwahl (`WELCOME_PREP`):** 3 klare Karten (**SANFT** `40%`, **STANDARD** `70%`, **RACER** `100%`) plus verstecktem **FERNER MODUS** (`115%`, erreichbar durch Rechts-Navigieren über `RACER` hinaus). Bleibt ohne Zeitdruck stehen, während die Plattform geparkt wartet.
* **Screen 2 – Sicherheits- & Pedal-Einweisung (`HOMING_WAIT`):** Zeigt **RECHTS: GAS**, **MITTE: BREMSE**, **NICHT SCHALTEN / AUTOMATIK** und den roten Not-Stopp-Hinweis (*„Großen roten Not-Stopp-Knopf rechts“*), während `CSTARTX` im Hintergrund die Plattform nullt.
* **5-Zonen Click-Through Driving HUD (`RACING` / `IDLE`):** Mit Win32 `UpdateLayeredWindow` (`ULW_ALPHA`) und `WS_EX_TRANSPARENT` über *F1 24* ohne Fokusverlust: Top Halo-Bar (Fahrer, Preset, Lap/Out-Lap, 3-stufiges Live-Delta, Rundenzeit rot bei Invalid, Countdown), Top-Left (Best Lap & Record), Top-Right (6DoF-Gain & grüner Status-Punkt), Mid-Left (Neon-Sektor-Splits `S1–S3`, G-Force-Radar, `DRS`), Bottom-Right (20 Neon-RPM-LEDs, Gang, `KM/H`, schmale kontraststarke `THR`/`BRK`-Balken, `ERS`).
* **Screen 3 – Ergebnis & Auto-Zyklus (`SESSION_END`):** Zeigt `15 s` lang **TAGES-RANG**, **DEINE BESTZEIT** und **MODUS** (nach automatischem `ESC` + `CSTOPX`), bevor automatisch der nächste Fahrer in Screen 1 geladen wird.

### Admin-Leitstand (`/` → Tab 2 & Tab 3) – KPI-Übersicht, Sub-Tabs & Live-Theme:
* **Live-KPI-Leiste im Admin-Leitstand:** Zeigt dauerhaft oben *Aktives Cockpit & Phase*, *Warteschlange & Nächster Fahrer*, *Runden & Bestzeit* sowie *ESP32-Status & aktives Web-Theme*.
* **3 klare Admin Sub-Tabs:**
  1. **`1. Cockpit & Warteschlange`:** 5-Schritte-Phasenanzeige (`1. Bereit` → `2. Profil` → `3. Einweisung` → `4. Rennen` → `5. Ergebnis (15s)`), 4 Operator-Buttons (*1. Nächsten ins Cockpit laden*, *2. Weiter / Starten*, *Session beenden (ESC + Soft-Park)*, *NOT-STOPP AUSLÖSEN*), Auto-Zyklus-Schalter, VIP-/Walk-In-Einschub sowie Suchfilter in der Warteschlangen-Tabelle.
  2. **`2. Live 6DoF Tuning & Hardware`:** Live-Slider (`Master-Gain`, `Alpha`, `Scale`, `ESP-Intervall`) plus direkte ESP32 `START`/`STOP`, `Mock-F1` und `F1-Reset-Makro testen`-Steuerung sowie manuelle Bestzeit-Buchung.
  3. **`3. Letzte Fahrten & Export`:** Letzte Ergebnis-Karten inkl. Direktlinks zu `/ticket/<token>`, CSV-Export und Tages-Reset.
* **Settings in 3 Sub-Tabs (mit Sticky Save-Bar):**
  1. **`1. Modus, Strecke & Design`:** Betriebsmodus (`MESSE` / `FREE_PLAY` / `WARTUNG`), Strecke, Leaderboard-Scope sowie **Website/Stand-TV Farb-Theme Picker** (`webTheme` unabhängig vom Desktop-App-Theme `appTheme`) mit Sofortvorschau auf `/`, `/tv`, `/checkin`, `/ticket` und 9:16 Share-Cards.
  2. **`2. Zeiten, Limits & Ngrok QR`:** 3-Spalten-Raster aller Timer/Limits & Ngrok-Auto-Detect.
  3. **`3. In-Game HUD, PIN & DSGVO`:** 5 einzeln schaltbare HUD-Zonen, Admin-PIN-Wechsel und DSGVO-Cleanup.

---

## 4. Ngrok-Tunnel & QR-Code Einrichtung

Externe Besucher-Smartphones ohne Zugriff auf das lokale Messe-WLAN erreichen das Check-in-Portal über einen Ngrok-Tunnel:

1. **Automatischer Start:** Beim Start von `python main_controller.py` (und bei aktiviertem Messe-Modus) prüft der Control Hub Port `4040` und startet bei Bedarf automatisch `ngrok http <webPort>` verdeckt im Hintergrund (`CREATE_NO_WINDOW`). Ist optional `HEXADRIVE_NGROK_DOMAIN` (oder `hardware.ngrokDomain` in `simulator_config.json`) gesetzt, wird automatisch `--domain=<domain>` übergeben.
2. **Manuelle Kontrolle / Port 4040:** Im **Control Hub** (Kachel 5) oder **Web Control Center → Tab 3** lässt sich jederzeit **„Ngrok automatisch erkennen (Port 4040)“** ausführen oder die `Public Base URL` manuell setzen.
3. Sowohl der QR-Code am Stand-TV (`/api/qr.png`) als auch alle Tickets und neuen Share-Cards aktualisieren sich sofort live. Die QR-Erzeugung funktioniert komplett offline ohne externe APIs.

---

## 5. Besucher-Live-Ticker & Smartphone-Verhalten

* **Mobile Wake-Up-Sync:** Wenn das Smartphone entsperrt wird oder der Browser-Tab aus dem Hintergrund zurückkehrt (`visibilitychange` / `focus`), lädt `ticket.html` den aktuellen Status sofort nach und verbindet WebSockets bei Bedarf automatisch neu.
* **Explizite Audio- & Vibrations-Freigabe:** Da mobile Browser (insbesondere iOS Safari & Android Chrome) Töne/Vibration erst nach Nutzerinteraktion erlauben, bietet `/ticket/<token>` einen prominenten Button **„Alarm & Vibration aktivieren“**.
* **2-Stufen-Alarm:**
  * **Stufe 1 (Vorbereitung):** Sobald die eigene Position `<= callThreshold` (Standard: `3`) liegt, wechselt die Karte auf Amber (*„Bitte bereitmachen“*).
  * **Stufe 2 (Aufruf):** Sobald der Operator auf *Aufrufen* klickt (`status == CALLED`), wechselt der Bildschirm auf Grün mit akustischem Signal/Vibration.
* **Self-Service Snooze & Storno:** Besucher können sich selbst einmalig um `snoozePositions` (Standard: `+3` Plätze, max. `maxSnoozeCount = 2` Mal) nach hinten schieben lassen oder ihr Ticket stornieren.
* **9:16 Share Card:** Nach Sessionschluss (`COMPLETED`) kann der Besucher seine persönliche Ergebnis-Grafik (`1080×1920 PNG` mit Rundenzeit, Strecke, Preset, Ticket-Nr. und HEXADRIVE-Branding) direkt herunterladen oder teilen.

---

## 6. Sicherheit, Betriebsmodi & DSGVO

* **Gehärteter Admin-PIN-Schutz:**
  * Standard-PIN: **`2026`** (wird mit `120.000` Iterationen `PBKDF2-HMAC-SHA256` + zufälligem Salt in SQLite gespeichert).
  * Brute-Force-Schutz: Nach **5 Fehlversuchen** innerhalb von **10 Minuten** wird die anfragende IP-Adresse (inkl. `X-Forwarded-For` bei Ngrok) für **15 Minuten (900 Sekunden)** gesperrt.
  * Session-Gültigkeit: 12 Stunden (`httponly`, `samesite=lax` Cookie bzw. Bearer-Header). Der lokale Desktop-Button auf dem Simulator-PC nutzt zusätzlich ein nur im RAM gespeichertes Einmal-Token (`_localToken`).
* **Betriebsmodi (`OperatingMode`):**
  * `MESSE`: Regulärer Betrieb inkl. öffentlichem QR-Self-Check-in und automatischem 15s-Fahrerwechsel.
  * `FREE_PLAY`: VIP-, Vorführ- und Demobetrieb (neuer Check-in pausiert, bestehende Warteschlange bleibt für später erhalten).
  * `WARTUNG`: Vollständige Betriebspause für Wartung, Tests und Hardware-Kalibrierung (Check-in geschlossen, Banner am Stand-TV).
* **DSGVO & Datensparsamkeit:**
  * Telefonnummern und E-Mail-Adressen werden ausschließlich im Admin-Leitstand angezeigt und **niemals** an öffentliche Endpunkte (`/api/state`, `/tv`, `/ws/live?role=public`) übertragen.
  * Im Settings-Tab stehen **„DSGVO: Kontakte anonymisieren“** (ersetzt Telefon/E-Mail abgeschlossener/abgebrochener Tickets unwiderruflich), **„CSV Export“** sowie **„Tages-Reset (Queue leeren)“** bereit.

---

## 7. End-to-End Session-Automation & Hardware-Integration

Alle ursprünglich geplanten Erweiterungsmodule sind vollständig über `AutomatedSessionEngine`, `HexaDriveWebServer` und `F1TelemetryModule` integriert:

* **Experience-Preset- & Wheelbase-Sync:** Beim Bestätigen von Screen 1 aktiviert die Engine automatisch das gewählte Preset in `ProfileManager.selectPreset(...)`, aktualisiert ESP32-Step-Timings sowie das MOZA-FFB-Level (`WheelbaseManager`).
* **2-Stufen-Briefing + ESP32-Soft-Start/Stop:** `CSTARTX` startet erst während der Sicherheits-Einweisung (`HOMING_WAIT`); bei Runden-/Zeitende, DNF oder Abbruch sendet `GameMacroExecutor` automatisch `ESC`, neutralisiert die Plattform und fährt sie per `CSTOPX` in die Einstiegsposition.
* **Hardware-E-Stop-Sync:** Physischer E-Stop (`GPIO 21` / `stateId == 9`) und digitaler Not-Stopp werden live über `notifyHardwareStateIfChanged()` und `AutomatedSessionEngine.tickOnce()` synchron auf Stand-TV, Smartphone-Ticker, Admin-Leitstand und Vollbild-Overlay signalisiert.
* **Live-Rundenzeiten, Sektor-Splits & Strecken-Sync:** `F1TelemetryModule` synchronisiert auf Wunsch automatisch die aktive Strecke (`autoTrackSync`), wertet Out-Lap vs. gezeitete Runden sowie Track-Limits (`allowInvalidLapsInLeaderboard`) aus und speichert Ergebnisse direkt für das Stand-TV-Leaderboard und Share-Cards.
* **Live 2D Streckenkarte, Pausen-Timer & Turnier-TV:** Stand-TV (`/tv`), Handy-Ticket (`/ticket` inkl. **„Ich stehe am Stand ✓“**-Ping) und `/checkin` unterstützen zusätzlich den eigenständigen **`TURNIER`**-Modus (SVG-Turnierbaum + 1v1 Ghost Duell), die variable **Standpause** (`MM:SS`) sowie den **8s Streckenrekord-Banner** (Details in [09 — Multi-Game, Turnier & Operator-Handbuch](09_Multi_Game_Turnier_und_Operator_Handbuch.md)).
