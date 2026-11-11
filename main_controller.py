"""
Main Modular Controller for the 6DoF Driving Simulator (HTBLuVA Salzburg).

Computes the Stewart Platform Inverse Kinematics and Motion-Cueing on the PC
and streams the 6 target servo angles in radians ('A<w0>,...,<w5>X') to the ESP32.
"""

import argparse
import sys
from controller.config import (
    DEFAULT_BAUD_RATE,
    DEFAULT_F1_UDP_PORT,
    DEFAULT_SERIAL_PORT,
    MotionTuningConfig,
)
from controller.games.f1_telemetry import F1TelemetryModule
from controller.games.manual_ui import ManualControlModule
from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient


# ============================================================================
# SCHNELL-KONFIGURATION FUER RICHTUNGEN & INTENSITAETEN
# Hier kannst du direkt einstellen, wie stark und in welche Richtung (+1 / -1)
# sich die einzelnen Achsen und das Brems-/Kurven-Gefuehl auswirken:
# ============================================================================
def createDefaultTuningConfig() -> MotionTuningConfig:
    """Creates and returns the customizable motion tuning configuration."""
    tuning = MotionTuningConfig()

    # 1. Gesamtstaerke (1.0 = 100%, 1.3 = 130%)
    tuning.masterIntensity = 1.0

    # 2. Staerke der einzelnen Richtungen (Achsen-Multiplikatoren)
    tuning.surgeIntensity = 1.25  # Vor / Zurueck (Längsbewegung)
    tuning.swayIntensity  = 1.20  # Rechts / Links (Querbewegung)
    tuning.heaveIntensity = 1.20  # Oben / Unten (Bodenwellen / Curbs)
    tuning.rollIntensity  = 1.35  # Seitenneigung in Kurven
    tuning.pitchIntensity = 1.45  # Nicken beim Bremsen & Beschleunigen
    tuning.yawIntensity   = 1.15  # Drehung um die Hochachse (Einlenken)

    # 3. Richtungs-Umkehr (+1.0 = Normal, -1.0 = Invertiert)
    tuning.surgeDirection = 1.0
    tuning.swayDirection  = 1.0
    tuning.heaveDirection = 1.0
    tuning.rollDirection  = 1.0
    tuning.pitchDirection = 1.0
    tuning.yawDirection   = 1.0

    # 4. Brems-, Gas- & Kurven-Neigung (Tilt-Coordination fuer echtes G-Kraft-Gefuehl)
    tuning.brakePitchDegPerG    = 14.0  # Wie stark kippt die Nase beim Bremsen nach unten (° pro G)
    tuning.accelPitchDegPerG    = 11.0  # Wie stark hebt sich die Nase beim Gasgeben (° pro G)
    tuning.brakeDiveHeaveCmPerG = 2.5   # Eintauchen beim starken Anbremsen (cm pro G)
    tuning.cornerRollDegPerG    = 12.0  # Seitenneigung in Kurven (° pro G)

    return tuning


def configureInteractiveCli(tuning: MotionTuningConfig) -> None:
    """Allows quick terminal adjustment of intensities and directions."""
    print("\n--- Aktuelle Richtungs- & Intensitaets-Einstellungen ---")
    print(f"  [1] Master-Staerke : {tuning.masterIntensity:.2f}x")
    print(f"  [2] Pitch (Bremsen): {tuning.pitchIntensity:.2f}x (Richtung: {tuning.pitchDirection:+.0f}, {tuning.brakePitchDegPerG:.1f}°/G)")
    print(f"  [3] Roll  (Kurven) : {tuning.rollIntensity:.2f}x (Richtung: {tuning.rollDirection:+.0f}, {tuning.cornerRollDegPerG:.1f}°/G)")
    print(f"  [4] Surge (Vor/Zur): {tuning.surgeIntensity:.2f}x (Richtung: {tuning.surgeDirection:+.0f})")
    print(f"  [5] Sway  (Re/Li)  : {tuning.swayIntensity:.2f}x (Richtung: {tuning.swayDirection:+.0f})")
    print(f"  [6] Heave (Auf/Ab) : {tuning.heaveIntensity:.2f}x (Richtung: {tuning.heaveDirection:+.0f})")
    print(f"  [7] Yaw   (Gieren) : {tuning.yawIntensity:.2f}x (Richtung: {tuning.yawDirection:+.0f})")
    print("  [Enter] Zurueck zum Hauptmenue")

    choice = input("\nWelche Nummer moechtest du anpassen? ").strip()
    attrMap = {
        "1": ("masterIntensity", None),
        "2": ("pitchIntensity", "pitchDirection"),
        "3": ("rollIntensity", "rollDirection"),
        "4": ("surgeIntensity", "surgeDirection"),
        "5": ("swayIntensity", "swayDirection"),
        "6": ("heaveIntensity", "heaveDirection"),
        "7": ("yawIntensity", "yawDirection"),
    }

    if choice in attrMap:
        gainAttr, dirAttr = attrMap[choice]
        try:
            newVal = float(input(f"Neuer Staerke-Faktor fuer {gainAttr} (z.B. 1.5): ").strip())
            setattr(tuning, gainAttr, max(0.0, min(3.0, newVal)))
            if dirAttr is not None:
                inv = input("Richtung umkehren? (j/n): ").strip().lower()
                if inv in ("j", "y", "ja", "yes", "-1"):
                    setattr(tuning, dirAttr, -1.0)
                elif inv in ("n", "no", "nein", "1", "+1"):
                    setattr(tuning, dirAttr, 1.0)
            print("[OK] Einstellung aktualisiert!")
        except ValueError:
            print("[WARNUNG] Ungueltige Eingabe, Wert beibehalten.")


def parseArguments() -> argparse.Namespace:
    """Parses optional command-line arguments."""
    parser = argparse.ArgumentParser(description="Modulares 6DoF Fahrsimulator Steuerungssystem")
    parser.add_argument("--port", default=DEFAULT_SERIAL_PORT, help="COM-Port des ESP32 (Standard: COM6)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD_RATE, help="Baudrate (Standard: 115200)")
    parser.add_argument("--udp-port", type=int, default=DEFAULT_F1_UDP_PORT, help="F1 UDP-Port (Standard: 4123)")
    parser.add_argument(
        "--mode",
        choices=["f1", "ui", "menu"],
        default="menu",
        help="Direktstart: 'f1' (F1 Telemetrie) oder 'ui' (Interaktive Test-Oberflaeche)",
    )
    return parser.parse_args()


def main() -> None:
    """Main entry point for selecting and running simulator modules."""
    args         = parseArguments()
    tuningConfig = createDefaultTuningConfig()
    kinematics   = StewartKinematics(tuningConfig)
    serialClient = EspSerialClient(port=args.port, baudRate=args.baud, allowDryRun=True)

    serialClient.connect()

    try:
        if args.mode == "f1":
            F1TelemetryModule(kinematics, serialClient, udpPort=args.udp_port).run()
            return
        if args.mode == "ui":
            ManualControlModule(kinematics, serialClient, tuningConfig).run()
            return

        while True:
            print("\n========================================================")
            print("   6DoF FAHRSIMULATOR - MODULARER HAUPT-CONTROLLER")
            print("========================================================")
            print(f"  ESP32 Port : {args.port} ({'VERBUNDEN' if serialClient.isConnected else 'SIMULATION / DRY-RUN'})")
            print("--------------------------------------------------------")
            print("  [1] F1 23 / F1 24 Telemetrie starten (UDP Port 4123)")
            print("  [2] Interaktiver Test- & Manuell-Modus (GUI zum Tippen & Testen)")
            print("  [3] Richtungen & Intensitaeten in der Konsole anpassen")
            print("  [4] Plattform in Neutralposition (0.10 rad) senden")
            print("  [q] Beenden")
            print("--------------------------------------------------------")

            selection = input("Auswahl: ").strip().lower()

            if selection == "1":
                F1TelemetryModule(kinematics, serialClient, udpPort=args.udp_port).run()
            elif selection == "2":
                ManualControlModule(kinematics, serialClient, tuningConfig).run()
            elif selection == "3":
                configureInteractiveCli(tuningConfig)
            elif selection == "4":
                pkt = serialClient.sendNeutral()
                print(f"[OK] Neutralposition gesendet: {pkt}")
            elif selection in ("q", "quit", "exit"):
                break
            else:
                print("[INFO] Bitte 1, 2, 3, 4 oder q eingeben.")
    except KeyboardInterrupt:
        print("\n[INFO] Haupt-Controller wird beendet...")
    finally:
        serialClient.close()
        print("[OK] Verbindung getrennt.")


if __name__ == "__main__":
    main()
