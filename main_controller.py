"""
Main Modular Controller & Control Hub Launcher for the HEXADRIVE 6DoF Driving Simulator (HTBLuVA Salzburg).

Running `python main_controller.py` opens the central HEXADRIVE Control Hub (Launcher)
alongside the FastAPI/WebSocket backend and allows opening the decoupled 4-Tab 6DoF Motion Studio.
"""

import argparse
import ctypes


def enablePerMonitorDpiAwareness() -> None:
    """Enables Windows Per-Monitor DPI Awareness v2 so fullscreen overlays match physical pixels."""
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


enablePerMonitorDpiAwareness()

import uvicorn
from controller.config import DEFAULT_CONFIG_PATH
from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.control_hub import HexaDriveControlHubApp
from controller.input_macros import GameMacroExecutor, WindowsJoystickReader
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.session_engine import AutomatedSessionEngine
from controller.web.server import HexaDriveWebServer
from controller.wheelbase import WheelbaseManager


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
        kinematics   = StewartKinematics(profileMgr.tuning)
        serialClient = _createConnectedSerialClient(profileMgr)
        f1Module     = F1TelemetryModule(
            kinematics=kinematics,
            serialClient=serialClient,
            udpPort=profileMgr.hardware.f1UdpPort,
        )
        f1Module.startBackground()
        mockSender   = F1MockUdpSender(targetPort=profileMgr.hardware.f1UdpPort)
        webServer    = HexaDriveWebServer(
            profileManager=profileMgr,
            serialClient=serialClient,
            f1Module=f1Module,
            mockSender=mockSender,
            port=args.web_port,
        )
        sessionEngine = AutomatedSessionEngine(
            dbManager=webServer.db,
            profileManager=profileMgr,
            serialClient=serialClient,
            f1Module=f1Module,
            wheelbaseMgr=WheelbaseManager(),
            macroExecutor=GameMacroExecutor(dryRun=False),
            joystickReader=WindowsJoystickReader(),
            mockSender=mockSender,
            onStateChanged=webServer._broadcastFromSyncThread,
        )
        webServer.attachAutomation(sessionEngine, f1Module=f1Module, mockSender=mockSender)
        sessionEngine.start()
        try:
            uvicorn.run(webServer.app, host="0.0.0.0", port=args.web_port, log_level="info")
        finally:
            sessionEngine.stop()
            mockSender.stop()
            f1Module.stopBackground()
            serialClient.close()
        return

    webHost   = "127.0.0.1" if args.no_web else "0.0.0.0"
    webServer = HexaDriveWebServer(
        profileManager=profileMgr,
        host=webHost,
        port=args.web_port,
    )
    serverReady = webServer.startInBackground()
    if not serverReady:
        print(
            f"[HEXADRIVE WARNUNG] Webserver auf Port {args.web_port} konnte nicht gestartet werden (Port bereits belegt?).",
            flush=True,
        )

    hub = HexaDriveControlHubApp(profileManager=profileMgr, webServer=webServer)
    hub.run()


if __name__ == "__main__":
    main()
