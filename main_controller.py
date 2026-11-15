"""
Main Modular Controller & GUI Control Center for the HEXADRIVE 6DoF Driving Simulator (HTBLuVA Salzburg).

Running `python main_controller.py` directly opens the 4-Tab HEXADRIVE GUI Control Center
alongside the FastAPI/WebSocket backend for mobile Check-in, Stand-TV, and Admin Control Center.
"""

import argparse
import uvicorn
from controller.config import DEFAULT_CONFIG_PATH
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.app_window import SimulatorControlCenterApp
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.web.server import HexaDriveWebServer


def parseArguments() -> argparse.Namespace:
    """Parses optional command-line arguments (defaults directly to the full GUI + web server)."""
    parser = argparse.ArgumentParser(description="HEXADRIVE 6DoF Fahrsimulator Control Center (HTBLuVA)")
    parser.add_argument(
        "--config",
        default=DEFAULT_CONFIG_PATH,
        help="Pfad zur JSON-Konfigurationsdatei (Standard: simulator_config.json)",
    )
    parser.add_argument(
        "--mode",
        choices=["gui", "f1-cli", "web-only"],
        default="gui",
        help="Startmodus: 'gui' (Standard), 'f1-cli' (Headless F1 Telemetrie) oder 'web-only' (Nur Web-Server)",
    )
    parser.add_argument("--port", default=None, help="Optionaler COM-Port Override")
    parser.add_argument(
        "--web-port",
        type=int,
        default=8000,
        help="HTTP/WebSocket-Port für HEXADRIVE Web Control Center & Stand-TV (Standard: 8000)",
    )
    parser.add_argument(
        "--no-web",
        action="store_true",
        help="Deaktiviert den integrierten Web-Server im GUI-Modus",
    )
    return parser.parse_args()


def _createConnectedSerialClient(profileMgr: ProfileManager) -> EspSerialClient:
    """Initializes and optionally connects an EspSerialClient for headless CLI/web-only modes."""
    serialClient = EspSerialClient(
        port=profileMgr.hardware.serialPort,
        baudRate=profileMgr.hardware.baudRate,
        allowDryRun=True,
    )
    if serialClient.connect():
        serialClient.applyHardwareConfig(profileMgr.hardware)
    return serialClient


def main() -> None:
    """Entry point that loads persistent settings and launches the selected HEXADRIVE mode."""
    args       = parseArguments()
    profileMgr = ProfileManager(configPath=args.config)

    if args.port:
        profileMgr.hardware.serialPort = args.port
        profileMgr.saveConfig()

    if args.mode == "f1-cli":
        kinematics   = StewartKinematics(profileMgr.tuning)
        serialClient = _createConnectedSerialClient(profileMgr)
        try:
            F1TelemetryModule(
                kinematics=kinematics,
                serialClient=serialClient,
                udpPort=profileMgr.hardware.f1UdpPort,
            ).run()
        finally:
            serialClient.close()
        return

    if args.mode == "web-only":
        serialClient = _createConnectedSerialClient(profileMgr)
        webServer    = HexaDriveWebServer(
            profileManager=profileMgr,
            serialClient=serialClient,
            port=args.web_port,
        )
        try:
            uvicorn.run(webServer.app, host="0.0.0.0", port=args.web_port, log_level="info")
        finally:
            serialClient.close()
        return

    webServer = None if args.no_web else HexaDriveWebServer(
        profileManager=profileMgr,
        port=args.web_port,
    )
    if webServer is not None:
        webServer.startInBackground()

    app = SimulatorControlCenterApp(profileManager=profileMgr, webServer=webServer)
    app.run()


if __name__ == "__main__":
    main()
