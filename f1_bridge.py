"""
Shortcut launcher for F1 23 / F1 24 UDP Telemetry.
Uses the modular Stewart Kinematics & Motion-Cueing system from main_controller.py.
"""

from controller.config import DEFAULT_BAUD_RATE, DEFAULT_F1_UDP_PORT, DEFAULT_SERIAL_PORT
from controller.games.f1_telemetry import F1TelemetryModule
from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient
from main_controller import createDefaultTuningConfig


def runF1Bridge() -> None:
    """Starts the F1 UDP telemetry bridge using the modular kinematics engine."""
    tuningConfig = createDefaultTuningConfig()
    kinematics   = StewartKinematics(tuningConfig)
    serialClient = EspSerialClient(port=DEFAULT_SERIAL_PORT, baudRate=DEFAULT_BAUD_RATE, allowDryRun=False)

    serialClient.connect()
    try:
        F1TelemetryModule(kinematics, serialClient, udpPort=DEFAULT_F1_UDP_PORT).run()
    finally:
        serialClient.close()


if __name__ == "__main__":
    runF1Bridge()
