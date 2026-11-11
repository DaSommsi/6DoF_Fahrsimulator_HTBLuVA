# 03 — Benutzeranleitung für die Simulator-Steuerung (GUI)

Diese Anleitung führt Schritt für Schritt durch die Bedienung des Fahrsimulators und der dazugehörigen PC-Steuerzentrale ([main_controller.py](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/main_controller.py)).

---

## 1. Vorbereitung & Einschalt-Reihenfolge

Damit das System sicher und fehlerfrei startet, bitte immer folgende Reihenfolge einhalten:

1. **Simulator-Hardware einschalten:**
   * Hauptschalter am Schaltschrank einschalten (Spannungsversorgung der Servoverstärker).
   * Not-Aus-Schlagtaster entriegeln (durch leichtes Drehen nach rechts).
2. **USB-Kabel anschließen:**
   * ESP32 per USB mit dem PC verbinden.
3. **App starten:**
   * Auf dem Steuer-PC ein Terminal (PowerShell oder CMD) öffnen und im Projektordner eingeben:
     ```bash
     python main_controller.py
     ```
   * Das **6DoF Fahrsimulator Control Center** öffnet sich direkt im Standard-Preset.

---

## 2. Die obere Steuerleiste (Permanent sichtbar)

Die Leiste ganz oben bleibt in allen Tabs sichtbar und steuert die Hardwareverbindung:

```
[COM-Port: COM6 ▼] [Ports suchen] [Baud: 115200 ▼] [Verbinden] [x] Auto-Reconnect  │  [VERBUNDEN (COM6)]  [ESP32: AKTIV]  │  [START (Grün)] [STOP (Rot)]
```

* **COM-Port & Verbinden:**
  * Wenn der Port nicht bekannt ist: Auf **"Ports suchen"** klicken und den passenden Port (z.B. `COM6` oder `COM3` für *Silicon Labs CP210x* / *CH340*) wählen.
  * Klick auf **"Verbinden"**. Nach erfolgreicher Verbindung leuchtet der Badge grün: `VERBUNDEN`.
* **Auto-Reconnect (Empfohlen):**
  * Ist dieses Häkchen aktiv, versucht die App bei einem versehentlichen USB-Wackler alle 3 Sekunden automatisch neu zu verbinden.
* **START-Button (Grün):**
  * Entspricht dem physischen grünen Taster am Simulator (`GPIO 23`).
  * Fährt die Plattform nach oben zur Nullung (Induktivsensoren), danach in die waagerechte Normalposition (`+0,10 rad`) und schaltet den Simulator auf `AKTIV (RUNNING)`.
* **STOP / EINSTIEG-Button (Rot):**
  * Entspricht dem physischen roten Taster am Simulator (`GPIO 22`).
  * Stoppt die Spieltelemetrie und fährt die Plattform ganz nach unten in die Einstiegsposition (`-0,85 rad`), damit der Fahrer sicher aussteigen kann.

---

## 3. Tab 1: Dashboard & Spiel-Start

Dieses Tab ist die primäre Arbeitsansicht für den Fahrbetrieb.

### Schritt-für-Schritt: F1 24 Telemetrie aktivieren
1. Wähle im Dropdown **"Intensitäts-Preset"** dein gewünschtes Profil:
   * **Sanft / Besucher:** Reduzierte Kräfte, sehr weiche Dämpfung für Gäste und Simulator-Einsteiger.
   * **Standard:** Ausgewogenes, realistisches GT/Formel-Fahrgefühl.
   * **Intensiv / Racer:** Harte, direkte Schläge über Curbs, starkes Bremsnicken für erfahrene Fahrer.
   * **Testing:** Speziell abgestimmtes Testprofil.
2. Klicke auf den blauen Button **"F1 24 TELEMETRIE STARTEN"**.
3. Der Button wird rot (**"F1 24 TELEMETRIE STOPPEN"**) und die Statusanzeige wechselt auf:
   `UDP-Status: Wartet auf F1 24 Pakete (Port 4123)...`
4. **Im Spiel F1 23 / F1 24:**
   * Gehe ins Spielmenü $\rightarrow$ **Optionen / Einstellungen** $\rightarrow$ **Telemetrie-Einstellungen**.
   * Folgende Werte einstellen:
     * **UDP-Telemetrie:** `Ein`
     * **UDP-Übertragungsrate:** `60 Hz`
     * **UDP-Format:** `2024` (oder `2023`)
     * **UDP-IP-Adresse:** `127.0.0.1` (wenn Spiel und Controller auf demselben PC laufen)
     * **UDP-Port:** `4123`
5. Fahre mit dem Auto auf die Rennstrecke.
6. Sobald du fährst, springt die Statusanzeige auf:
   `UDP-Status: EMPFANG AKTIV (60.0 Hz auf Port 4123)`
   und die Plattform folgt jeder Kurve, jedem Bremsmanöver und jeder Bodenwelle!

---

## 4. Tab 2: Spiel-Tuning & Profile

Hier kann das Fahrgefühl bis ins kleinste Detail angepasst werden. **Jede Änderung wird sofort live wirksam und in der Datei [simulator_config.json](file:///D:/Schule/Projekte/6DoF_Fahrsimulator_HTBLuVA/simulator_config.json) gespeichert.**

### Wichtige Regler & ihre Bedeutung:
* **Master-Intensität (0.0 bis 2.0):**
  * Ein globaler Lautstärkeregler für die gesamte Plattform. Auf `1.0` belässt er alles normal, auf `1.5` werden alle Bewegungen um 50% verstärkt.
* **Reaktions-Direktheit (Smoothing Alpha, 0.05 bis 1.0):**
  * `0.20`: Sehr weich, filtert Schläge heraus (gut für empfindliche Mägen).
  * `0.65 - 1.0`: Extrem knackig und direkt (man spürt jeden einzelnen Stein und Reifenrutscher).
* **Achsen-Stärken & Invertieren (`Invert.`-Häkchen):**
  * Wenn dir das Bremsen zu schwach ist: Erhöhe `Pitch (Nicken)`.
  * Wenn du in einer Linkskurve nach rechts geneigt wirst: Setze das Häkchen bei `Invert.` neben Roll.
* **G-Kraft Tilt-Coordination (Rechte Spalte):**
  * **Brems-Nickwinkel (°/G):** Wie viele Grad kippt die Nase pro 1G Verzögerung nach vorne.
  * **Längsschub Surge (cm/G):** Wie weit schiebt der Schlitten beim Bremsen zusätzlich linear nach vorne.
  * **Bodenwellen-Hub (cm/G):** Wie intensiv Curbs und Bodenwellen in vertikale Hubbewegungen (Heave) umgewandelt werden.

### Presets anlegen & verwalten:
* **"Als neues Preset...":** Gibt dem aktuellen Setup einen Namen (z.B. *"Regen-Setup"* oder *"Max_Verstappen"*).
* **"Auf Standard zurücksetzen":** Setzt das gewählte Preset wieder auf die Werkseinstellungen zurück.
* **"Exportieren / Importieren":** Ermöglicht das Sichern der Einstellungen auf einen USB-Stick als `.json`-Datei.

---

## 5. Tab 3: Manueller Test & Manöver

> [!NOTE]
> Die Regler und Tasten in diesem Tab sind aktiv, sobald der F1-Telemetrie-Stream gestoppt ist und der ESP32 im Status `AKTIV (RUNNING)` steht.

* **A) 6DoF Pose-Schieberegler:**
  * Schiebe die Regler für `Surge`, `Sway`, `Heave`, `Roll`, `Pitch`, `Yaw`. Die inverse Kinematik berechnet sofort die passenden Motorwinkel und fährt die Plattform sanft in die Pose.
  * **"Alle 6DoF-Achsen auf 0 zentrieren":** Stellt die Plattform wieder exakt waagerecht in Normalstellung.
* **B) Direkte Motorwinkel-Vorgabe:**
  * Hier können alle 6 Motoren gleichzeitig auf einen festen Winkel in Radiant (z.B. `0.10 rad`) oder Grad (z.B. `5.7°`) gestellt werden.
* **C) Fahr-Manöver Schnelltest:**
  * Testknöpfe für typische Fahrsituationen: `Vollbremsung`, `Vollgas / Launch`, `Linkskurve`, `Rechtskurve`, `Bodenwelle (+6 cm)`, `Senke (-6 cm)`.
  * Ideal zur Sichtprüfung vor dem Einsteigen!
* **D) Sinus- / Vibrations-Test:**
  * Lässt eine gewählte Achse (z.B. Heave oder Roll) kontinuierlich mit einer einstellbaren Frequenz (z.B. $0{,}8\text{ Hz}$) und Amplitude auf und ab schwingen.

---

## 6. Tab 4: Debug, Konsole & ESP32-Hardware

Dieses Tab dient Technikern und der Fehlersuche:
* **A) Live-Motorwinkel & Induktivsensoren:**
  * Zeigt für jeden Motor einen Fortschrittsbalken mit dem **Soll-Winkel** aus Python und dem echten vom ESP32 zurückgemeldeten **Ist-Winkel**.
  * Die Sensor-Badges (`OFFEN` / `HOME (EIN)`) zeigen an, ob ein Induktivsensor oben gerade Metall erkennt.
* **B) ESP32 Geschwindigkeiten & Positionen (Live ohne Flashen):**
  * Ändere das `Running-Pulsintervall` (z.B. von `3200` auf `2750 µs` für schnellere Reaktionen) oder die `Einstiegsposition` (z.B. `-0.85 rad`).
  * Klick auf **"Live an ESP32 senden & speichern"** überträgt die Werte sofort in den RAM des ESP32.
* **C) Einzel-Motor-Test:**
  * Hier kann jeder der 6 Motoren völlig unabhängig von den anderen angesteuert werden (z.B. um Koppelstangen spielfrei einzustellen oder einzelne Motoren zu prüfen).
* **D) Serielles Terminal & CSV-Aufnahme:**
  * Zeigt die Live-Meldungen des ESP32 mit Zeitstempel.
  * **"CSV-Aufnahme starten":** Zeichnet alle Telemetriedaten (G-Kräfte, Posen, Motor-Soll- und Ist-Winkel) in eine Excel-kompatible `.csv`-Datei auf (ideal für wissenschaftliche Auswertungen oder Fehleranalysen).

---

## 7. Physisches Taster-Verhalten am Simulator

| Taster | Zustand der Plattform | Ausgelöste Aktion |
| :--- | :--- | :--- |
| **START** (Grün) | Ungehomt / Wartet / Error | Startet Referenzfahrt nach oben zu den Sensoren $\rightarrow$ fährt in Normalposition $\rightarrow$ schaltet auf `AKTIV (RUNNING)`. |
| **STOP** (Rot) | Simulator ist aktiv (`RUNNING`) | Fährt sanft und zügig ganz nach unten in die Einstiegsposition (`-0.85 rad`). |
| **STOP** (Rot) | Noch ungehomt / Im Startvorgang | Fährt erst nach oben zum Nullen (damit die Position bekannt ist) und danach sofort ganz nach unten zum Einsteigen. |
| **NOT-AUS** (E-Stop) | Jederzeit / In jeder Situation | **Sofortiger Signal-Stopp aller 6 Motoren!** Der Servoverstärker stoppt auf der Stelle. Zur Wiederinbetriebnahme: E-Stop herausdrehen und **START** drücken. |
