"""Base interface for all game telemetry modules."""

from abc import ABC, abstractmethod
from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient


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

    def stop(self) -> None:
        """Signals the telemetry loop to stop and resets the platform to neutral."""
        self._isRunning = False
        self._kinematics.resetFilter()
        self._serialClient.sendNeutral()
