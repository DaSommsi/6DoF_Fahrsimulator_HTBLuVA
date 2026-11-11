"""
Main Modular Controller & GUI Control Center for the 6DoF Driving Simulator (HTBLuVA Salzburg).

Running `python main_controller.py` directly opens the 4-Tab SimTools-style GUI Control Center
with all saved configurations, presets, and hardware settings loaded from `simulator_config.json`.
"""

import argparse
from controller.config import DEFAULT_CONFIG_PATH
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.app_window import SimulatorControlCenterApp
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient


def parseArguments() -> argparse.Namespace:
    """Parses optional command-line arguments (defaults directly to the full GUI)."""
    parser = argparse.ArgumentParser(description="6DoF Fahrsimulator Control Center (HTBLuVA)")
    parser.add_argument(
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help="Pfad zur JSON-Konfigurationsdatei (Standard: simulator_config.json)",
    )
    parser.add_argument(
        "--mode",
        choices=["gui", "f1-cli"],
        default="gui",
        help="Startmodus: 'gui' (Standard: Volle 4-Tab GUI) oder 'f1-cli' (Headless F1 Telemetrie)",
    )
    parser.add_argument("--port", default=None, help="Optionaler COM-Port Override")
    return parser.parse_args()


def main() -> None:
    """Entry point that loads persistent settings and launches the 6DoF GUI Control Center."""
    args       = parseArguments()
    profileMgr = ProfileManager(configPath=args.config)

    if args.port:
        profileMgr.hardware.serialPort = args.port
        profileMgr.saveConfig()

    if args.mode == "f1-cli":
        kinematics   = StewartKinematics(profileMgr.tuning)
        serialClient = EspSerialClient(
            port=profileMgr.hardware.serialPort,
            baudRate=profileMgr.hardware.baudRate,
            allowDryRun=True,
        )
        if serialClient.connect():
            serialClient.applyHardwareConfig(profileMgr.hardware)
        try:
            F1TelemetryModule(
                kinematics=kinematics,
                serialClient=serialClient,
                udpPort=profileMgr.hardware.f1UdpPort,
            ).run()
        finally:
            serialClient.close()
        return

    app = SimulatorControlCenterApp(profileManager=profileMgr)
    app.run()


if __name__ == "__main__":
    main()
