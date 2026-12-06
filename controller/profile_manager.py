"""Manages persistent JSON configurations, game profiles, and presets for the 6DoF Simulator."""

import copy
import json
import os

from controller.config import (
    BUILTIN_PRESETS,
    DEFAULT_CONFIG_PATH,
    DEFAULT_RUNNING_INTERVAL_US,
    DEFAULT_TRANSIT_INTERVAL_US,
    HardwareConfig,
    MotionTuningConfig,
    PRESET_RUNNING_INTERVAL_US,
)


SUPPORTED_GAME_NAMES = [
    "F1 24",
    "F1 23",
    "Assetto Corsa Competizione",
    "Assetto Corsa EVO",
    "EA Sports WRC",
    "Forza Motorsport",
    "Generic UDP JSON",
]


class ProfileManager:
    """
    Loads, saves, exports, and imports simulator configurations and per-game presets.
    Keeps a single MotionTuningConfig and HardwareConfig instance updated in-place
    so running telemetry threads immediately see every GUI change.
    """

    def __init__(self, configPath=DEFAULT_CONFIG_PATH):
        self.configPath   = configPath
        self.hardware     = HardwareConfig()
        self.tuning       = MotionTuningConfig()
        self.selectedGame = "F1 24"
        self.activePreset = "Standard"

        self._presetsByGame = {
            game: copy.deepcopy(BUILTIN_PRESETS) for game in SUPPORTED_GAME_NAMES
        }

        self.loadConfig()

    def getAvailableGames(self):
        """Returns the list of supported game telemetry modules."""
        return list(SUPPORTED_GAME_NAMES)

    def getPresetNames(self, gameName=None):
        """Returns all preset names (built-in + custom) for the selected game."""
        targetGame = gameName or self.selectedGame
        gamePresets = self._presetsByGame.get(targetGame, BUILTIN_PRESETS)
        return list(gamePresets.keys())

    def selectPreset(self, presetName):
        """Applies the named preset (including per-preset motor speed) to live tuning & hardware."""
        gamePresets = self._presetsByGame.setdefault(
            self.selectedGame, copy.deepcopy(BUILTIN_PRESETS)
        )

        if presetName not in gamePresets:
            return False

        self.activePreset = presetName
        presetData = gamePresets[presetName]
        self.tuning.fromDict(presetData)
        presetSpeed = presetData.get(
            "runningIntervalUs",
            PRESET_RUNNING_INTERVAL_US.get(presetName, DEFAULT_RUNNING_INTERVAL_US),
        )
        self.hardware.runningIntervalUs = max(1000, min(10000, int(presetSpeed)))
        self.hardware.transitIntervalUs = max(
            1200,
            min(10000, int(presetData.get("transitIntervalUs", DEFAULT_TRANSIT_INTERVAL_US))),
        )
        self.saveConfig()
        return True

    def applyLiveOverride(
        self,
        masterIntensity=None,
        smoothingAlpha=None,
        axisScale=None,
        runningIntervalUs=None,
        antiOscillationEnabled=None,
        antiPogoEnabled=None,
        washoutEnabled=None,
    ):
        """Applies temporary live motion overrides in memory without mutating saved presets."""
        if masterIntensity is not None:
            self.tuning.masterIntensity = max(0.0, min(2.5, float(masterIntensity)))

        if smoothingAlpha is not None:
            self.tuning.smoothingAlpha = max(0.05, min(1.0, float(smoothingAlpha)))

        if axisScale is not None:
            scale = max(0.0, min(2.0, float(axisScale)))
            gamePresets = self._presetsByGame.get(self.selectedGame, BUILTIN_PRESETS)
            basePreset  = gamePresets.get(self.activePreset, BUILTIN_PRESETS["Standard"])
            for axisAttr in (
                "surgeIntensity",
                "swayIntensity",
                "heaveIntensity",
                "rollIntensity",
                "pitchIntensity",
                "yawIntensity",
            ):
                baseVal = float(basePreset.get(axisAttr, 1.0))
                setattr(self.tuning, axisAttr, round(baseVal * scale, 3))

        if runningIntervalUs is not None:
            clampedUs = max(1000, min(10000, int(runningIntervalUs)))
            self.hardware.runningIntervalUs = clampedUs
            self.tuning.runningIntervalUs = clampedUs

        if antiOscillationEnabled is not None:
            self.tuning.antiOscillationEnabled = bool(antiOscillationEnabled)

        if antiPogoEnabled is not None:
            self.tuning.antiPogoEnabled = bool(antiPogoEnabled)

        if washoutEnabled is not None:
            self.tuning.washoutEnabled = bool(washoutEnabled)

    def saveCurrentToActivePreset(self):
        """Stores the current live tuning values into the currently active preset and saves JSON."""
        gamePresets = self._presetsByGame.setdefault(
            self.selectedGame, copy.deepcopy(BUILTIN_PRESETS)
        )
        gamePresets[self.activePreset] = self.tuning.toDict()
        self.saveConfig()

    def saveCustomPreset(self, presetName):
        """Creates or overwrites a named preset with the current tuning values."""
        cleanedName = presetName.strip()
        if not cleanedName:
            return False

        gamePresets = self._presetsByGame.setdefault(
            self.selectedGame, copy.deepcopy(BUILTIN_PRESETS)
        )
        gamePresets[cleanedName] = self.tuning.toDict()
        self.activePreset = cleanedName
        self.saveConfig()
        return True

    def deleteCustomPreset(self, presetName):
        """Deletes a user-created preset (built-in presets are protected)."""
        if presetName in BUILTIN_PRESETS:
            return False

        gamePresets = self._presetsByGame.get(self.selectedGame, {})
        if presetName in gamePresets:
            del gamePresets[presetName]
            self.selectPreset("Standard")
            return True

        return False

    def resetPresetToFactory(self, presetName=None):
        """Resets the specified (or active) preset back to factory defaults."""
        targetPreset = presetName or self.activePreset
        gamePresets = self._presetsByGame.setdefault(
            self.selectedGame, copy.deepcopy(BUILTIN_PRESETS)
        )

        if targetPreset in BUILTIN_PRESETS:
            gamePresets[targetPreset] = copy.deepcopy(BUILTIN_PRESETS[targetPreset])
            self.tuning.fromDict(gamePresets[targetPreset])
        else:
            self.tuning.resetToDefaults()
            gamePresets[targetPreset] = self.tuning.toDict()

        self.saveConfig()

    def toFullDict(self):
        """Builds the complete configuration dictionary for JSON persistence."""
        return {
            "selectedGame": self.selectedGame,
            "activePreset": self.activePreset,
            "hardware": self.hardware.toDict(),
            "activeTuning": self.tuning.toDict(),
            "presetsByGame": self._presetsByGame,
        }

    def fromFullDict(self, data):
        """Restores state from a full configuration dictionary."""
        if not isinstance(data, dict):
            return

        self.selectedGame = str(data.get("selectedGame", "F1 24"))
        self.activePreset = str(data.get("activePreset", "Standard"))

        if "hardware" in data:
            self.hardware.fromDict(data["hardware"])

        loadedPresets = data.get("presetsByGame")
        if isinstance(loadedPresets, dict):
            for gameName, gameMap in loadedPresets.items():
                if isinstance(gameMap, dict):
                    merged = copy.deepcopy(BUILTIN_PRESETS)
                    merged.update(gameMap)
                    self._presetsByGame[gameName] = merged

        if "activeTuning" in data and isinstance(data["activeTuning"], dict):
            self.tuning.fromDict(data["activeTuning"])
        elif self.activePreset in self._presetsByGame.get(self.selectedGame, {}):
            self.tuning.fromDict(self._presetsByGame[self.selectedGame][self.activePreset])

    def loadConfig(self, customPath=None):
        """Loads configuration from disk if the file exists, otherwise writes defaults."""
        targetPath = customPath or self.configPath

        if not os.path.exists(targetPath):
            self.saveConfig(targetPath)
            return True

        try:
            with open(targetPath, "r", encoding="utf-8") as fileHandle:
                data = json.load(fileHandle)
            self.fromFullDict(data)
            return True
        except (OSError, ValueError, json.JSONDecodeError) as err:
            print(f"[ProfileManager] Warnung beim Laden von {targetPath}: {err}")
            return False

    def saveConfig(self, customPath=None):
        """Saves the full configuration dictionary to disk as formatted JSON."""
        targetPath = customPath or self.configPath

        gamePresets = self._presetsByGame.setdefault(
            self.selectedGame, copy.deepcopy(BUILTIN_PRESETS)
        )
        gamePresets[self.activePreset] = self.tuning.toDict()

        try:
            with open(targetPath, "w", encoding="utf-8") as fileHandle:
                json.dump(self.toFullDict(), fileHandle, indent=2, ensure_ascii=False)
            return True
        except OSError as err:
            print(f"[ProfileManager] Fehler beim Speichern von {targetPath}: {err}")
            return False
