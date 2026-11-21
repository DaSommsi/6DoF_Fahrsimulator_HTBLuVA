# 11 — Komplette Test-Anleitung an einem PC (ohne Handys & ohne F1 24)

Du hast keine Handys oder keinen zweiten Fahrer zum Testen parat? Kein Problem!
Ab sofort ist direkt in HEXADRIVE das **1-PC Test- & Demo-Labor** integriert. Damit kannst du **alle** Funktionen — inklusive Turnier-Modus, 1v1 Hot-Seat Ghost, Messe-Queue, virtuelle Besucher-Handys, Stand-TV, 2D Streckenkarte, Dual-Themes und Digital Twin — in wenigen Minuten komplett allein an deinem PC durchspielen.

---

## Schnellstart: So öffnest du das 1-PC Test-Labor

1. Starte die Anwendung:
   ```powershell
   python main_controller.py
   ```
2. Öffne in der App links **Settings** (Zahnrad) → oben auf den 4. Reiter **`4. Test- & Demo-Labor (1-PC)`** (oder im Tutorial-Banner auf **`1-PC Test-Labor öffnen`**).
3. Im Reiter **Alle Zusatz-Displays** kannst du mit einem Klick nebenbei folgende Tabs im Browser öffnen:
   * **`Stand-TV Display (/tv)`** (was die Besucher vor dem Stand sehen)
   * **`Besucher Check-in (/checkin)`** (was man normalerweise am Handy scannt)
   * **`Tablet Admin-Panel (/)`** (mobile Standbetreuer-Steuerung)
   * **`1:1 Digital Twin Vollbild (/dev-sim)`** (Hardware-Emulation)

---

## Test 1: Kompletten Turnier-Modus an 1 PC durchspielen (ca. 2 Minuten)

1. Gehe in die linke Seitenleiste auf **`Turnier`** (Pokal-Symbol) **oder** ins **Test- & Demo-Labor**.
2. Klicke auf **`Demo: 8-Spieler Turnier füllen`** (unter `2. Teilnehmer & Match-Leitstand` bzw. Button `2.` im Test-Labor).
   * *Was passiert automatisch?* Es entsteht der *„HEXADRIVE Demo-Cup“*, schaltet `TURNIER` aktiv, meldet **8 Fahrer** aus Teams (`4AHET`, `4BHET`, `5AHET`, `5BHET`) an, simuliert das Qualifying (inkl. einer `+2.0s` Track-Limit Zeitstrafe bei `Mia`) und baut den fertigen **Top-8 K.O.-Turnierbaum**.
3. Öffne zum Zuschauen `/tv` in einem zweiten Browser-Tab — dort siehst du sofort den Live **SVG-Turnierbaum** und das **1v1 Duell-Banner**.
4. Klicke im Tab **Turnier** oben rechts auf den grünen Haupt-Button **`Nächsten Lauf starten`**.
   * Im Viertelfinale startet zuerst **Spieler A** und legt eine Ghost-Spur.
   * Klicke nun auf **`Demo: Lauf + Ghost simulieren`** (oder gib unten rechts manuell `1:12.400` + `Valid verbuchen` ein).
5. Klicke wieder auf **`Nächsten Lauf starten`**: Jetzt fährt **Spieler B** gegen den blauen **1v1 Hot-Seat Ghost** von Spieler A!
   * Schau dir währenddessen unter **Messe & HUD → `2. Live 2D Streckenkarte`** oder auf **`/tv`** die zwei Live-Punkte + **`±120m` Battle-Zoom Lupe** an!
6. Teste auch **`Match wiederholen (Re-Run)`** während ein Match läuft, um das Zurücksetzen bei einem Technikfehler zu prüfen.
7. Drücke mehrfach **`Demo: Lauf + Ghost simulieren`**, bis Halbfinale und Finale durchgespielt sind:
   * Status springt auf **`FINISHED`**, auf `/tv` erscheint das Top-3 Siegerpodest!
8. Gehe zurück nach **Settings → `4. Test- & Demo-Labor`** → unter **Virtuelle Besucher-Handys** beim Turniersieger auf **`Handy-Ticket öffnen ↗`** oder **`9:16 PNG ↗`**: Die **Gold / Silber / Bronze Share-Card** wird mit Platzierung gerendert!

---

## Test 2: Messe-Modus & „Virtuelle Besucher-Handys“ ohne Smartphone testen

1. Gehe in **Settings → `4. Test- & Demo-Labor (1-PC)`**.
2. Klicke auf **`1. Messe-Queue + 5 Besucher & Leaderboard füllen`**.
   * Es werden `Lena_VIP` (VIP #1 + aufgerufen + `Am Stand ✓`), `Max_HTL`, `Lukas_Racer`, `Sarah_Sanft` und `Felix_Ferner` + 2 Leaderboard-Zeiten eingetragen.
3. Scrolle auf derselben Seite nach unten zu **Virtuelle Besucher-Handys**:
   * Klicke bei `Max_HTL` auf **`Handy-Ticket öffnen ↗`** — ein Browser-Tab öffnet `/ticket/...` exakt so, wie ein Besucher es auf seinem Handy sieht!
   * Klicke im Test-Labor (oder direkt in der Datenbank-Queue per `Ticket ↗`) auf **`Am Stand ✓ simulieren`**: In **Datenbank → `1. Warteschlange & VIP`** erscheint sofort das grüne Badge **`Am Stand ✓`**.
4. Teste auf **Dashboard** oder **Messe & HUD**:
   * **`Nächster`**, **`Bestätigen`**, **`Später & Nächsten laden`** (überspringt säumige Gäste mit 1 Klick!).
   * **`Variable Standpause`** (z. B. `5 Min`): Auf `/tv` und im geöffneten Ticket-Tab läuft sofort derselbe Countdown mit Grund!
5. Klicke im Test-Labor auf **`3. Aktiven Lauf / Fahrt simulieren`** und aktualisiere den offenen `/ticket/...` Tab:
   * Das Ticket wechselt auf **`FAHRT BEENDET`** mit Bestzeit, Platzierung und der fertigen **9:16 Instagram/WhatsApp Share-Card**!
6. **Nach dem Testen:** Klicke auf Button **`5. Alle Demo-Daten komplett zurücksetzen`** im Test-Labor — dann sind Demo-Queue, Demo-Turnier und Test-Spur sofort sauber geleert für echte Messe-Besucher!

---

## Test 3: Live 2D Streckenkarte & Dynamischer Battle-Zoom

1. Gehe auf **Messe & HUD → `2. Live 2D Streckenkarte`**.
2. Klicke oben auf **`Demo-Spur & Lupe testen`**.
3. Sofort erscheinen zwei Punkte (grüner Fahrer + blauer Ghost), die Sektorfarben (`S1/S2/S3`), der Meter-Abstand und oben rechts die **`±120m` Battle-Zoom Lupe**.
4. Ändere oben im Dropdown zwischen `Zoom: Auto-Duell`, `Lupe: Immer An` und `Lupe: Aus`, oder lösche den gelernten Kurs mit `Karte neu anlernen`.

---

## Test 4: Theme-Wechsel, neues Logo, Taskbar-Icon & Titelleiste prüfen

1. Gehe in **Settings → `1. GUI & Erscheinungsbild`**.
2. Klicke nacheinander auf **OLED Neon**, **Racing Red**, **Nordic Ice**, **Industrial** und **Auto Light**:
   * Die **Browser-/Tab-Favicons** (`.ico`, `.svg`, `.png`) und das **Seiten-Logo** wechseln sofort live in die neue Theme-Farbe.
   * Im Windows-Desktop-Fenster (`python main_controller.py`) passen sich außerdem die **Windows-Titelleisten-Farbe** (kein harter schwarzer Balken mehr) und das **Taskbar-Symbol** an dein gewähltes Desktop-Theme an!
3. Teste darunter ein unabhängiges **Website/Stand-TV Farb-Theme** und prüfe in `/tv` oder `/checkin`, dass PC-App und Besucher-Screens getrennte Themes behalten!

---

## Test 5: 1:1 Digital Twin & Bewegungs-Simulation ohne Hardware

1. Gehe in der linken Leiste auf **`Digital Twin`** (oder öffne `/dev-sim`).
2. Schalte oben links auf **`Isolated Sandbox`** (Trockentest) oder **`Full System Bridge (Live)`** (speist alles live ins gesamte System ein).
3. Drücke am **Schaltschrank (Hardware 1:1)** auf den grünen **`START`**-Taster → alle 6 Aktuatoren fahren zu den oberen **Induktiv-Sensoren (`IND 1–6`)** und in die Normalposition.
4. Aktiviere in **`1. Telemetrie- & Physik-Generator`** den **`Modus 2: Multi-Game Autopilot`** (`F1 24`, `GT3 (ACC)`, `Rallye (WRC)`) oder drücke den einrastenden roten **`Pilz NOT-AUS`** → prüfe im **`2. 4-Stufen Kinematik-Pipeline`** Tab das **6-Kanal Oszilloskop** sowie die **gestrichelte blaue A/B Ghost-Plattform**!
5. Starte unter **`3. Automatisierte E2E-Tests & Serial-Monitor`** alle 4 eingebauten Testläufe (`Homing`, `Not-Aus Recovery`, `Grenz-Sweep`, `Messe E2E`).
