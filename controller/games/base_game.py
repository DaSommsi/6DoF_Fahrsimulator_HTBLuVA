"""Base interfaces, telemetry snapshots, and multi-game macro profiles."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
import time

from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient


GAME_MACRO_PROFILES = {
    "F1 24": {
        "displayName": "EA Sports F1 24",
        "defaultUdpPort": 4123,
        "pauseKey": "ESC",
        "timeTrialRestartSequence": [
            {"key": "ENTER", "delaySec": 0.20},
        ],
        "raceRestartSequence": [
            {"key": "DOWN",  "delaySec": 0.12},
            {"key": "ENTER", "delaySec": 0.25},
            {"key": "LEFT",  "delaySec": 0.12},
            {"key": "ENTER", "delaySec": 0.20},
        ],
    },
    "Assetto Corsa Competizione": {
        "displayName": "Assetto Corsa Competizione",
        "defaultUdpPort": 9000,
        "pauseKey": "ESC",
        "timeTrialRestartSequence": [
            {"key": "DOWN",  "delaySec": 0.12},
            {"key": "ENTER", "delaySec": 0.20},
        ],
        "raceRestartSequence": [
            {"key": "DOWN",  "delaySec": 0.12},
            {"key": "ENTER", "delaySec": 0.20},
        ],
    },
    "Forza Motorsport": {
        "displayName": "Forza Motorsport",
        "defaultUdpPort": 5300,
        "pauseKey": "ESC",
        "timeTrialRestartSequence": [
            {"key": "DOWN",  "delaySec": 0.15},
            {"key": "DOWN",  "delaySec": 0.15},
            {"key": "ENTER", "delaySec": 0.25},
        ],
        "raceRestartSequence": [
            {"key": "DOWN",  "delaySec": 0.15},
            {"key": "ENTER", "delaySec": 0.25},
        ],
    },
}


@dataclass
class TelemetrySnapshot:
    """Normalized live race telemetry shared across F1 24 and future game adapters."""

    gameName: str          = "F1 24"
    isConnected: bool      = False
    packetRateHz: float    = 0.0
    gLong: float           = 0.0
    gLat: float            = 0.0
    gVert: float           = 0.0
    yawRate: float         = 0.0
    currentLapNum: int     = 0
    lastLapTimeMs: int     = 0
    currentLapTimeMs: int  = 0
    bestSessionLapMs: int  = 0
    lapDistance: float     = 0.0
    currentLapInvalid: bool = False
    driverStatus: int      = 0
    resultStatus: int      = 0
    pitStatus: int         = 0
    gamePaused: bool       = False
    sessionType: int       = 0
    trackId: int           = -1
    trackName: str         = ""
    buttonBitmask: int     = 0
    sessionTimeSec: float  = 0.0
    lastUpdateTs: float    = 0.0
    speedKmh: int          = 0
    gear: int              = 0
    throttle: float        = 0.0
    brake: float           = 0.0
    engineRpm: int         = 0
    revLightsPercent: int  = 0
    revLightsBitmask: int  = 0
    drsActive: bool        = False
    drsAllowed: bool       = False
    ersPercent: int        = 92
    sector1Ms: int         = 0
    sector2Ms: int         = 0
    sector3Ms: int         = 0
    bestSector1Ms: int     = 0
    bestSector2Ms: int     = 0
    bestSector3Ms: int     = 0
    deltaToBestMs: int     = 0


class IGameTelemetrySource(ABC):
    """Abstract base class for modular game telemetry sources."""

    def __init__(self, kinematics: StewartKinematics, serialClient: EspSerialClient):
        self._kinematics   = kinematics
        self._serialClient = serialClient
        self._isRunning    = False

    @property
    @abstractmethod
    def name(self) -> str:
        """Returns the human-readable name of the game or control mode."""

    @abstractmethod
    def run(self) -> None:
        """Starts the main telemetry or interactive loop until stopped."""

    def getSnapshot(self) -> TelemetrySnapshot:
        """Returns a normalized TelemetrySnapshot for the active session engine."""
        return TelemetrySnapshot(gameName=self.name, lastUpdateTs=time.time())

    def stop(self) -> None:
        """Signals the telemetry loop to stop and resets the platform to neutral."""
        self._isRunning = False
        self._kinematics.resetFilter()
        self._serialClient.sendNeutral()
