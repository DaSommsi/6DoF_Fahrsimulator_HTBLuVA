# 01 — System-Übersicht & Grundlagen (Simple Version)

Dieses Dokument erklärt den Aufbau und die Funktionsweise des Fahrsimulators in einfacher, verständlicher Sprache – ohne tiefere mathematische Formeln.

---

## 1. Was ist eine 6DoF Stewart-Plattform?

Der Fahrsimulator basiert auf einer sogenannten **Stewart-Gough-Plattform** (auch *Hexapod* genannt). 
Das System besteht aus zwei Platten:
1. Einer fest am Boden montierten **Basisplatte**, auf der 6 Motoren im Kreis angeordnet sind.
2. Einer beweglichen **Plattform** (dem Cockpit mit Sitz, Lenkrad und Pedalen), die über 6 Koppelstangen von den Motorhebeln getragen wird.

**6DoF** steht für **6 Degrees of Freedom (6 Freiheitsgrade)**. Das bedeutet, das Cockpit kann sich im dreidimensionalen Raum in alle Richtungen bewegen:

| Bewegung | Fachbegriff | Im Rennauto entspricht das: |
| :--- | :--- | :--- |
| **Vor / Zurück** | **Surge** (cm) | Anfahren (Schub nach hinten) und Vollbremsung (Schub nach vorne) |
| **Links / Rechts** | **Sway** (cm) | Zentrifugalkraft in Kurven (Plattform versetzt sich seitlich) |
| **Hoch / Runter** | **Heave** (cm) | Bodenwellen, Randsteine (Curbs), Kompressionen und Kuppen |
| **Seitenneigung** | **Roll** (Grad) | Neigung des Autos in Kurven |
| **Längsneigung** | **Pitch** (Grad) | Eintauchen der Front beim Bremsen / Anheben beim Beschleunigen |
| **Gierung (Drehung)** | **Yaw** (Grad) | Fahrzeug dreht sich um die eigene Hochachse (Drift / Übersteuern) |

---

## 2. Wie arbeitet das Gesamtsystem? (Der Datenfluss)

Früher musste der kleine ESP32-Chip alle komplexen Raum-Berechnungen selbst durchführen. Im neuen **modularen System** ist die Arbeit sauber aufgeteilt:

```
[ Rennspiel (z.B. F1 24) ]
           │  (Sendet 60x pro Sekunde G-Kräfte & Geschwindigkeiten per UDP-Netzwerk)
           ▼
[ PC-Software: Python Controller & GUI ]
   • Wandelt G-Kräfte in Cockpit-Bewegungen um (Motion-Cueing)
   • Berechnet die 6 exakten Motorwinkel (Inverse Kinematik)
   • Sendet die fertigen Winkel per USB-Kabel an den ESP32: "A0.10,0.10,0.10,0.10,0.10,0.10X"
           │
           ▼
[ ESP32 Mikrocontroller (Firmware) ]
   • Höchste Priorität: Überwacht den roten NOT-AUS-Taster (E-Stop)
   • Verarbeitet die physischen Taster (START = Grün, STOP = Rot)
   • Sendet Schritt- und Richtungspulse absolut synchron an die 6 Motoren
           │  (Schnelle SPI-Verbindung)
           ▼
[ MCP23S17 Port-Expander & Motor-Endstufen ]
   • Schaltet die Hardware-Pins für STEP und DIRECTION der 6 Servoverstärker
           │
           ▼
[ 6 Motoren & Koppelstangen ]
   • Die Plattform bewegt sich millimetergenau!
```

---

## 3. Die wichtigsten Hardware-Komponenten

1. **ESP32 DevKit Mikrocontroller:**
   * Das "Gehirn" am Simulator-Rahmen. Er empfängt die fertigen Winkelbefehle vom PC und sorgt dafür, dass alle 6 Motoren im Gleichschritt und ohne Schrittverluste fahren.
2. **MCP23S17 Port-Expander:**
   * Ein elektronischer Zusatzbaustein, der über den SPI-Bus an den ESP32 angebunden ist. Er stellt 16 digitale Ausgänge bereit (jeweils STEP und DIR für Motor 1 bis 6).
3. **6 Induktive Näherungssensoren (Homing):**
   * Metallsensoren ganz oben an den Motoren. Beim Starten fährt der Simulator nach oben. Sobald ein Metallhebel den Sensor berührt, stoppt dieser Motor. Dadurch weiß das System exakt, wo die Nullposition ist.
4. **Hardware-Bedienelemente am Rahmen:**
   * **Not-Aus (E-Stop, GPIO 21):** Schaltet bei Betätigung sofort alle Schrittsignale ab.
   * **Start-Taster (Grün, GPIO 23):** Startet die Nullungsfahrt nach oben, fährt danach in die waagerechte Normalposition und schaltet den Simulator aktiv.
   * **Stop-Taster (Rot, GPIO 22):** Fährt die Plattform ganz nach unten in die Einstiegsposition.

---

## 4. Die wichtigsten Parameter einfach erklärt

### A) Motorwinkel (Radiant vs. Grad)
Die Motoren arbeiten intern in **Radiant (rad)** ($1\text{ rad} \approx 57{,}3^\circ$):
* **0,10 rad ($\approx +5{,}7^\circ$): Normalposition.** Das ist die waagerechte Mittelstellung. In dieser Position hat die Plattform in alle Richtungen genügend Spielraum.
* **-0,78 bis -0,85 rad ($\approx -45^\circ$ bis $-49^\circ$): Einstiegsposition (Base).** Die Motoren stehen weit nach unten, die Plattform ist ganz niedrig, sodass man bequem ein- und aussteigen kann.
* **Grenzwerte:** Unter `-0,95 rad` oder über `+1,55 rad` darf die Plattform mechanisch niemals fahren, da sonst Koppelstangen und Kurbelarme kollidieren könnten. Die Software riegelt hier strikt ab.

### B) Geschwindigkeiten (Pulsintervalle in Mikrosekunden $\mu s$)
Im Schrittmotor-System bedeutet: **Kleinerer Zahlenwert = Schnellere Bewegung!**
* **Running-Intervall (z.B. $2750 - 3200\,\mu s$):** Das Tempo im aktiven Spielbetrieb. 
* **Transit-Intervall (z.B. $3800\,\mu s$):** Die Geschwindigkeit für die Fahrten zwischen Normalstellung und Einstiegsposition.
* **Homing-Intervall (z.B. $4500 - 6000\,\mu s$):** Die langsame, präzise Suchfahrt nach oben zu den Induktivsensoren.

> [!TIP]
> Im Tab **4. Debug & Hardware** der GUI können diese Geschwindigkeiten live mit Schiebereglern geändert werden. Der ESP32 übernimmt sie sofort, **ohne dass er neu geflasht werden muss**.

### C) Motion-Cueing (Tilt-Coordination: Warum neigt sich der Sitz?)
Im echten Auto drückt dich die Beschleunigung in den Sitz oder die Bremsung in die Gurte. In einem stehenden Simulator im Raum hat man aber nur wenige Zentimeter Platz. 

Deshalb nutzt die Software den **Motion-Cueing-Trick**:
* **Vollbremsung:** Die Plattform kippt die Nase nach unten (**Pitch**). Die Erdanziehungskraft zieht den Fahrer nach vorne in die Gurte. Der Fahrer fühlt dauerhaft 1G Bremskraft!
* **Vollgas:** Die Plattform kippt nach hinten. Die Erdanziehung zieht den Fahrer in die Rückenlehne.
* **Kurvenfahrt:** Die Plattform neigt sich seitlich (**Roll**) und versetzt sich kurz linear (**Sway**), um die Fliehkraft der Kurve nachzubilden.

---

## 5. Das Sicherheitskonzept

1. **Hardware-Interrupt für Not-Aus:**
   * Der E-Stop ist direkt an `GPIO 21` des ESP32 verdrahtet. Wenn der Not-Aus gedrückt wird, unterbricht die ESP32-CPU augenblicklich das Hauptprogramm (Interrupt) und setzt alle Motor-Ausgänge auf Null.
2. **Schrittverlust-Prävention (Null Drift):**
   * Motoren schalten nur auf der fallenden Taktflanke ab, wenn ein Signal vollständig übertragen wurde. Das Richtungssignal (`DIR`) wird bereits vor dem ersten Schritt angelegt. Dadurch verstellt sich die Plattform auch nach Stunden nicht um einen einzigen Schritt.
3. **Software-Workspace-Clamping:**
   * Jede Telemetrieberechnung aus dem Spiel wird vor dem Senden begrenzt (z.B. maximal $\pm 9\text{ cm}$ Hub, maximal $\pm 22^\circ$ Neigung). Ein versehentliches Überschlagen oder Verbiegen der Mechanik ist programmtechnisch ausgeschlossen.
