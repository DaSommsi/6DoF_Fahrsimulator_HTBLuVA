"""Modular game telemetry sources and multi-game factory."""

from controller.games.acc_telemetry import AccTelemetryModule
from controller.games.acevo_telemetry import AcEvoTelemetryModule
from controller.games.base_game import GAME_MACRO_PROFILES, IGameTelemetrySource, TelemetrySnapshot
from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.games.generic_udp_telemetry import GenericUdpTelemetryModule
from controller.games.wrc_telemetry import WrcTelemetryModule


def createTelemetryModule(gameName: str, kinematics, serialClient, udpPort: int | None = None):
    """Instantiates the matching IGameTelemetrySource adapter for the requested game profile."""
    profile = GAME_MACRO_PROFILES.get(gameName, GAME_MACRO_PROFILES["F1 24"])
    targetPort = int(udpPort or profile.get("defaultUdpPort", 4123))

    if gameName == "Assetto Corsa Competizione":
        return AccTelemetryModule(kinematics=kinematics, serialClient=serialClient, udpPort=targetPort)
    if gameName == "Assetto Corsa EVO":
        return AcEvoTelemetryModule(
            kinematics=kinematics,
            serialClient=serialClient,
            udpPort=targetPort,
        )
    if gameName == "EA Sports WRC":
        return WrcTelemetryModule(kinematics=kinematics, serialClient=serialClient, udpPort=targetPort)
    if gameName == "Generic UDP JSON":
        return GenericUdpTelemetryModule(kinematics=kinematics, serialClient=serialClient, udpPort=targetPort)
    return F1TelemetryModule(kinematics=kinematics, serialClient=serialClient, udpPort=targetPort)


__all__ = [
    "AcEvoTelemetryModule",
    "AccTelemetryModule",
    "F1MockUdpSender",
    "F1TelemetryModule",
    "GAME_MACRO_PROFILES",
    "GenericUdpTelemetryModule",
    "IGameTelemetrySource",
    "TelemetrySnapshot",
    "WrcTelemetryModule",
    "createTelemetryModule",
]
