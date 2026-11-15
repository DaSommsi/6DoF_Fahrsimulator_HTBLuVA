# HEXADRIVE – Virtuelles Warteschlangen- & Messe-Leitsystem (Modul 1)

Dieses Dokument beschreibt den Betrieb, die Architektur, das Dual-Monitor-Messe-Setup, die Ngrok-Anbindung, die Sicherheits- und DSGVO-Mechanismen sowie die vorbereiteten Erweiterungspunkte (Hooks) von **HEXADRIVE Modul 1**.

---

## 1. Systemüberblick & Weboberflächen

Alle Browser-Ansichten werden zentral vom integrierten FastAPI/WebSocket-Server (`controller/web/server.py`, Standardport `8000`) bereitgestellt und greifen auf dieselbe SQLite-WAL-Datenbank (`data/hexadrive.db`) zu:

| Route / Ansicht | Zielgerät | Zweck |
| :--- | :--- | :--- |
| `/` | Simulator-PC / Admin-Tablet | **Unified Web Control Center** mit Top-Navigation für *Stand-TV & Leaderboard*, *Admin-Leitstand* und *Settings, Strecken & DSGVO* |
| `/tv` | 2. Monitor (Stand-TV im F11-Vollbild) | Ablenkungsfreies **Stand-TV Board**: Aktiver Fahrer + Countdown, nächster Aufruf, Warteliste, Tages-/All-Time-Leaderboard & großer QR-Code |
| `/checkin` | Besucher-Smartphone (per QR-Scan) | **Vereinfachter Mobile-Check-in**: Nickname-Fokus oben, einklappbare optionale Kontaktfelder, eine einzige Pflicht-Checkbox mit In-Page-Rechtstext-Modals & Ticket-Resume (`localStorage`) |
| `/legal/dsgvo`, `/legal/haftung`, `/legal/teilnahme` | Besucher-Smartphone | Vollständige ausformulierte Rechtstext-Seiten für die HTBLuVA Salzburg (Datenschutz, Haftungsausschluss, Teilnahmebedingungen ab `100 cm`, kleiner/jünger mit Erziehungsberechtigten) |
| `/api/legal` | Alle Clients | Strukturierte JSON-Rechtstexte passend zu den aktiven Settings |
| `/ticket/<token>` | Besucher-Smartphone | **WebSocket Live-Ticker**: Echtzeit-Position & Wartezeit, 2-Stufen-Aufrufalarm, Audio-/Vibrations-Button, Snooze (`+3`), Storno & **9:16 Share-Card PNG** |
| `/api/qr.png` | Stand-TV / Poster | Dynamisch offline über `reportlab` + `Pillow` erzeugter QR-Code auf `<publicBaseUrl>/checkin` |
| `/api/ticket/<token>/share-card.png` | Smartphone nach Fahrtende | Generierte `1080×1920` (9:16) Instagram-Story / WhatsApp Ergebnis-Karte |
| `/ws/live` | Alle Clients | Echtzeit-WebSocket (`role=public`, `role=admin`, `role=ticket`) |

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

## 3. HEXADRIVE Control Hub, Dual-Monitor-Workflow & In-Game Mini-Overlay

`python main_controller.py` öffnet den kompakten **HEXADRIVE Control Hub** (`controller/gui/control_hub.py`) mit oberer Hardware-Schnellleiste (COM-Port, ESP32 START/STOP, E-Stop-Badge, F1 24 UDP Start/Stop) und **5 Live-Kacheln**:

1. **Kachel 1 – 6DoF Motion & Tuning Studio:** Zeigt Live-Preset, F1-UDP-Paketrate sowie 6DoF-Pose und öffnet per Klick unser entkoppeltes 4-Tab-SimTools-Fenster (`controller/gui/app_window.py`) als eigenes Fenster. Schließen dieses Fensters stoppt weder Control Hub noch Telemetrie oder Web-Server.
2. **Kachel 2 – Messe-Leitstand & Queue-Manager:** Zeigt den aktiven Fahrer + Restzeit, wartende/aufgerufene Besucher, 1-Klick-Schnelltasten (`Aufrufen`, `Start`, `Ende`) und öffnet das vor-authentifizierte Browser-Admin-Dashboard (`/`).
3. **Kachel 3 – Stand-TV Display (2. Monitor):** Zeigt Betriebsmodus, Check-in-Status sowie Tagesbestzeit und öffnet `/tv` für Monitor 2 (`F11` Vollbild) bzw. kopiert die TV-URL.
4. **Kachel 4 – F1 In-Game Mini-Overlay:** Aktiviert/deaktiviert das kompakte, rahmenlose **Always-on-Top HUD** (`controller/gui/ingame_overlay.py`, `356×176 px`) oben rechts über *F1 24*.
5. **Kachel 5 – System-, Ngrok-Tunnel-Status & Live QR-Check-in:** Zeigt lokale/öffentliche URLs, eine **1-Klick „Ngrok automatisch erkennen (Port 4040)“**-Schaltfläche, URL-Copy/Test-Buttons und eine automatische **`136×136` Live-QR-Vorschau**.

### Bedienung direkt über das In-Game Mini-Overlay:
* Anzeige von aktivem Fahrer (`#S-xxx Nickname [Preset]`), Restzeit-Countdown (`MM:SS`), nächstem wartendem Fahrer, Warteschlangenlänge und ESP32-Status (`RUNNING`, `DRY-RUN`, `NOT-AUS!`).
* **1-Klick-Buttons:**
  * `Aufrufen`: Ruft den nächsten wartenden Besucher aus der Queue (`WAITING -> CALLED`); Smartphone-Ticker springt sofort auf den grünen Aufruf-Bildschirm.
  * `Start`: Startet die Fahrt (`-> ACTIVE`), übernimmt das gespeicherte **Experience Preset** (`ProfileManager.selectPreset(...)`) und startet den Countdown.
  * `Ende`: Schließt die aktive Session ab (`-> COMPLETED`) und löst (wenn in den Settings aktiviert) automatisch den sanften ESP32-Soft-Stop (`sendRemoteStop()`) aus.

---

## 4. Ngrok-Tunnel & QR-Code Einrichtung

Externe Besucher-Smartphones ohne Zugriff auf das lokale Messe-WLAN erreichen das Check-in-Portal am einfachsten über einen separaten Ngrok-Tunnel:

1. Separates Terminal öffnen und Tunnel auf Port `8000` starten:
   ```bash
   ngrok http 8000
   ```
2. Im **Web Control Center** unter **Tab 3 (Settings, Strecken & DSGVO)** entweder:
   * auf **„Ngrok automatisch erkennen (Port 4040)“** klicken (fragt `http://127.0.0.1:4040/api/tunnels` ab und übernimmt die aktuelle HTTPS-URL automatisch), oder
   * die gewünschte `Public Base URL` manuell speichern.
3. Sowohl der QR-Code am Stand-TV (`/api/qr.png`) als auch der Link in den Settings und auf neuen Share-Cards aktualisieren sich sofort live. Die QR-Erzeugung funktioniert komplett offline ohne externe APIs.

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
* **Betriebsmodi:**
  * `MESSE`: Regulärer Betrieb inkl. QR Self-Check-in.
  * `FREE_PLAY`: Freies Fahren ohne Check-in (neuer Check-in pausiert).
  * `WARTUNG`: Wartungsmodus (Check-in geschlossen, Banner im Stand-TV).
* **DSGVO & Datensparsamkeit:**
  * Telefonnummern und E-Mail-Adressen werden ausschließlich im Admin-Leitstand angezeigt und **niemals** an öffentliche Endpunkte (`/api/state`, `/tv`, `/ws/live?role=public`) übertragen.
  * Im Settings-Tab stehen **„DSGVO: Kontakte anonymisieren“** (ersetzt Telefon/E-Mail abgeschlossener/abgebrochener Tickets unwiderruflich), **„CSV Export“** sowie **„Tages-Reset (Queue leeren)“** bereit.

---

## 7. Vorbereitete Architektur-Hooks für weitere Module (`ToDo_NewFeatures`)

Datenbank, Modelle und Web-Backend sind bereits so strukturiert, dass nachfolgende Module ohne Schema-Bruch andocken können:

* **Experience-Preset-Sync (Modul 2):** Beim Start einer Fahrt wählt `HexaDriveWebServer` automatisch das vom Besucher gewählte Preset über `ProfileManager.selectPreset(...)`; die Desktop-GUI übernimmt Änderungen automatisch.
* **ESP32 Soft-Stop-Hook (Modul 3):** Bei Fahrtende sendet `HexaDriveWebServer._maybeAutoStopHardware()` optional `EspSerialClient.sendRemoteStop()`, wenn `autoEspStopOnComplete` aktiv ist.
* **Hardware-E-Stop-Sync (Modul 4):** `SimulatorControlCenterApp` meldet Status-, Homing- und E-Stop-Änderungen per `notifyHardwareStateIfChanged()` direkt per WebSocket an Control Center, Stand-TV und Mini-Overlay.
* **Rundenzeiten & Strecken-Schema (Modul 3/5):** `queue_entries` und `lap_records` speichern bereits `trackName`, `bestLapMs`, `lapCount` und `validLaps` für Tages- und All-Time-Bestenlisten je Strecke.
