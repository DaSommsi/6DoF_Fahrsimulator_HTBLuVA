"""Modular Wheelbase Force-Feedback controller abstraction (Moza Racing & generic)."""

from abc import ABC, abstractmethod
from typing import Dict, Optional


PRESET_FFB_LEVELS: Dict[str, int] = {
    "Sanft / Besucher": 45,
    "Standard":         70,
    "Intensiv / Racer": 90,
    "Ferner Modus":     100,
    "Testing":          60,
}


class IWheelbaseController(ABC):
    """Interface for vendor-specific direct-drive wheelbase FFB profile switching."""

    @property
    @abstractmethod
    def adapterName(self) -> str:
        """Returns the human-readable name of the configured wheelbase adapter."""

    @abstractmethod
    def applyProfile(self, presetName: str) -> bool:
        """Switches the wheelbase force-feedback profile matching the active Experience Preset."""


class NoOpWheelbaseAdapter(IWheelbaseController):
    """Default safe fallback adapter when no hardware SDK or Pit House CLI hook is attached."""

    def __init__(self):
        self.lastPreset: str = "Standard"
        self.lastFfbPercent: int = PRESET_FFB_LEVELS["Standard"]

    @property
    def adapterName(self) -> str:
        """Returns adapter label for diagnostics."""
        return "Generic No-Op Wheelbase Hook"

    def applyProfile(self, presetName: str) -> bool:
        """Records the requested preset and FFB percentage without external OS calls."""
        self.lastPreset     = presetName
        self.lastFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        return True


class MozaWheelbaseAdapter(IWheelbaseController):
    """
    Moza Racing Pit House profile bridge.
    Tracks target FFB strength (%) per preset and invokes an optional custom callback/hook
    when integrated with Moza Pit House SDK or CLI hotkeys.
    """

    def __init__(self, onApplyHook=None):
        self._onApplyHook      = onApplyHook
        self.lastPreset: str   = "Standard"
        self.lastFfbPercent: int = PRESET_FFB_LEVELS["Standard"]

    @property
    def adapterName(self) -> str:
        """Returns Moza Racing adapter identifier."""
        return "MOZA Racing DirectDrive Adapter"

    def applyProfile(self, presetName: str) -> bool:
        """Computes target Moza FFB percentage and dispatches any configured external hook."""
        self.lastPreset     = presetName
        self.lastFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        if self._onApplyHook is not None:
            try:
                self._onApplyHook(presetName, self.lastFfbPercent)
            except Exception:
                return False
        return True


class WheelbaseManager:
    """Coordinates active wheelbase adapter selection and preset synchronization."""

    def __init__(self, adapter: Optional[IWheelbaseController] = None):
        self._adapter: IWheelbaseController = adapter or MozaWheelbaseAdapter()
        self.currentPreset: str = "Standard"
        self.currentFfbPercent: int = PRESET_FFB_LEVELS["Standard"]

    @property
    def adapterName(self) -> str:
        """Returns the active controller adapter display name."""
        return self._adapter.adapterName

    def applyPreset(self, presetName: str) -> int:
        """Applies preset FFB configuration via the active adapter and returns target FFB %."""
        self.currentPreset     = presetName
        self.currentFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        self._adapter.applyProfile(presetName)
        return self.currentFfbPercent
