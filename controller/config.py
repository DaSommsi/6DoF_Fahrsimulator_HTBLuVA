"""Configuration constants, hardware settings, and tunable motion parameters for the 6DoF Simulator."""

import os

DEFAULT_SERIAL_PORT    = "COM6"
DEFAULT_BAUD_RATE      = 115200
DEFAULT_UDP_IP         = "0.0.0.0"
DEFAULT_F1_UDP_PORT    = 4123
DEFAULT_MIRROR_UDP_PORT = 4124
UPDATE_RATE_HZ         = 60

DEFAULT_CONFIG_PATH = "simulator_config.json"

PRESET_RUNNING_INTERVAL_US = {
    "Sanft / Besucher": 3800,
    "Standard": 3200,
    "Intensiv / Racer": 2800,
    "Ferner Modus": 2200,
}

# ============================================================================
# ESP32 DEFAULT HARDWARE SPEED & POSITION PARAMETERS
# ============================================================================
DEFAULT_RUNNING_INTERVAL_US = 3200
DEFAULT_TRANSIT_INTERVAL_US = 3800
DEFAULT_HOME_INTERVAL_US    = 4500

DEFAULT_NORMAL_POSITION_RAD = 0.10
DEFAULT_BASE_POSITION_RAD   = -0.78

# ============================================================================
# STEWART PLATFORM GEOMETRY (in cm and degrees)
# Coordinate System: X = Right (+), Y = Front (+), Z = Up (+)
# ============================================================================
PLATFORM_TO_BASE_DISPLACEMENT_CM = (0.0, 0.0, 70.0)

PLATFORM_JOINT_COORDS_CM = (
    ( 15.0, -56.8, 0.0),  # Servo 1 (Right Rear)
    ( 54.5,  22.2, 0.0),  # Servo 2 (Right Mid)
    ( 40.0,  34.7, 0.0),  # Servo 3 (Right Front)
    (-40.0,  34.7, 0.0),  # Servo 4 (Left Front)
    (-54.5,  22.2, 0.0),  # Servo 5 (Left Mid)
    (-15.0, -56.8, 0.0),  # Servo 6 (Left Rear)
)

BASE_SERVO_COORDS_CM = (
    ( 23.0, -38.7, 0.0),  # Servo 1 (Right Rear)
    ( 45.0,   0.0, 0.0),  # Servo 2 (Right Mid)
    ( 23.0,  38.7, 0.0),  # Servo 3 (Right Front)
    (-23.0,  38.7, 0.0),  # Servo 4 (Left Front)
    (-45.0,   0.0, 0.0),  # Servo 5 (Left Mid)
    (-23.0, -38.7, 0.0),  # Servo 6 (Left Rear)
)

CONNECTING_ROD_LENGTH_CM = 72.0
SERVO_ARM_LENGTH_CM      = 37.5

SERVO_BETA_DEG  = (30.0, 90.0, 150.0, 210.0, 270.0, 330.0)
ODD_MOTOR_FLAGS = (1, 0, 1, 0, 1, 0)

# Safe workspace limits for translation (cm) and rotation (deg)
MAX_SURGE_CM  = 9.0
MAX_SWAY_CM   = 9.0
MAX_HEAVE_CM  = 8.0
MAX_ROLL_DEG  = 22.0
MAX_PITCH_DEG = 22.0
MAX_YAW_DEG   = 22.0

MIN_SERVO_ANGLE_RAD = -0.90
MAX_SERVO_ANGLE_RAD = 1.50
NEUTRAL_ANGLE_RAD   = 0.10


class HardwareConfig:
    """
    Stores serial connection settings and live ESP32 speed/position parameters.
    """

    def __init__(self):
        self.serialPort        = DEFAULT_SERIAL_PORT
        self.baudRate          = DEFAULT_BAUD_RATE
        self.autoReconnect     = True
        self.f1UdpPort         = DEFAULT_F1_UDP_PORT

        self.runningIntervalUs = DEFAULT_RUNNING_INTERVAL_US
        self.transitIntervalUs = DEFAULT_TRANSIT_INTERVAL_US
        self.homeIntervalUs    = DEFAULT_HOME_INTERVAL_US

        self.normalPositionRad = DEFAULT_NORMAL_POSITION_RAD
        self.basePositionRad   = DEFAULT_BASE_POSITION_RAD
        self.ngrokDomain       = os.environ.get("HEXADRIVE_NGROK_DOMAIN", "").strip()

    def resetToDefaults(self):
        """Restores all hardware speed and position settings to factory defaults."""
        self.runningIntervalUs = DEFAULT_RUNNING_INTERVAL_US
        self.transitIntervalUs = DEFAULT_TRANSIT_INTERVAL_US
        self.homeIntervalUs    = DEFAULT_HOME_INTERVAL_US
        self.normalPositionRad = DEFAULT_NORMAL_POSITION_RAD
        self.basePositionRad   = DEFAULT_BASE_POSITION_RAD
        self.f1UdpPort         = DEFAULT_F1_UDP_PORT

    def toDict(self):
        """Serializes hardware settings to a JSON-compatible dictionary."""
        payload = {
            "serialPort": self.serialPort,
            "baudRate": int(self.baudRate),
            "autoReconnect": bool(self.autoReconnect),
            "f1UdpPort": int(self.f1UdpPort),
            "runningIntervalUs": int(self.runningIntervalUs),
            "transitIntervalUs": int(self.transitIntervalUs),
            "homeIntervalUs": int(self.homeIntervalUs),
            "normalPositionRad": float(self.normalPositionRad),
            "basePositionRad": float(self.basePositionRad),
        }
        if self.ngrokDomain:
            payload["ngrokDomain"] = self.ngrokDomain
        return payload

    def fromDict(self, data):
        """Loads hardware settings from a dictionary with safe fallbacks."""
        if not isinstance(data, dict):
            return

        self.serialPort        = str(data.get("serialPort", self.serialPort))
        self.baudRate          = int(data.get("baudRate", self.baudRate))
        self.autoReconnect     = bool(data.get("autoReconnect", self.autoReconnect))
        self.f1UdpPort         = int(data.get("f1UdpPort", self.f1UdpPort))
        self.runningIntervalUs = int(data.get("runningIntervalUs", self.runningIntervalUs))
        self.transitIntervalUs = int(data.get("transitIntervalUs", self.transitIntervalUs))
        self.homeIntervalUs    = int(data.get("homeIntervalUs", self.homeIntervalUs))
        self.normalPositionRad = float(data.get("normalPositionRad", self.normalPositionRad))
        self.basePositionRad   = float(data.get("basePositionRad", self.basePositionRad))
        cfgDomain              = str(data.get("ngrokDomain", "") or "").strip()
        self.ngrokDomain       = cfgDomain or os.environ.get("HEXADRIVE_NGROK_DOMAIN", "").strip()


class MotionTuningConfig:
    """
    Holds live-adjustable intensity and direction settings for all 6 DoF axes
    as well as G-force tilt-coordination gains for braking, acceleration, and cornering.
    """

    def __init__(self):
        self.resetToDefaults()

    def resetToDefaults(self):
        """Restores all motion tuning parameters to the Standard preset."""
        self.masterIntensity      = 1.0

        self.surgeIntensity       = 1.2
        self.swayIntensity        = 1.2
        self.heaveIntensity       = 1.2
        self.rollIntensity        = 1.3
        self.pitchIntensity       = 1.4
        self.yawIntensity         = 1.1

        self.surgeDirection       = 1.0
        self.swayDirection        = 1.0
        self.heaveDirection       = 1.0
        self.rollDirection        = 1.0
        self.pitchDirection       = 1.0
        self.yawDirection         = 1.0

        self.brakePitchDegPerG    = 13.5
        self.accelPitchDegPerG    = 10.5
        self.longitudinalSurgeCmG = 6.0
        self.brakeDiveHeaveCmPerG = 2.5

        self.cornerRollDegPerG    = 11.5
        self.lateralSwayCmPerG    = 5.5

        self.verticalHeaveCmPerG  = 6.5
        self.yawDegPerRadSec      = 9.0

        self.smoothingAlpha       = 0.45

        self.runningIntervalUs            = DEFAULT_RUNNING_INTERVAL_US
        self.transitIntervalUs            = DEFAULT_TRANSIT_INTERVAL_US

        # Anti-oscillation & Kinder-Schutz (steering waving + throttle pumping)
        self.antiOscillationEnabled       = True
        self.oscillationReversalThreshold = 3
        self.oscillationWindowSec         = 1.8
        self.oscillationDampingPct        = 0.35

        self.antiPogoEnabled              = True
        self.pogoReversalThreshold        = 3
        self.pogoDampingPct               = 0.40
        self.maxAngularSlewRadPerSec      = 3.50

        # Washout high-pass return-to-center & immersion filters
        self.washoutEnabled               = False
        self.washoutDecayHz               = 0.35
        self.roadTextureEnabled           = True
        self.roadTextureGain              = 0.35
        self.rpmVibrationEnabled          = False
        self.rpmVibrationGain             = 0.20
        self.speedScalingEnabled          = True
        self.speedScalingGain             = 0.25
        self.softRampEnabled              = True
        self.softKneeEnabled              = True

    def toDict(self):
        """Serializes all tuning parameters into a JSON-compatible dictionary."""
        return {
            "masterIntensity": float(self.masterIntensity),
            "surgeIntensity": float(self.surgeIntensity),
            "swayIntensity": float(self.swayIntensity),
            "heaveIntensity": float(self.heaveIntensity),
            "rollIntensity": float(self.rollIntensity),
            "pitchIntensity": float(self.pitchIntensity),
            "yawIntensity": float(self.yawIntensity),
            "surgeDirection": float(self.surgeDirection),
            "swayDirection": float(self.swayDirection),
            "heaveDirection": float(self.heaveDirection),
            "rollDirection": float(self.rollDirection),
            "pitchDirection": float(self.pitchDirection),
            "yawDirection": float(self.yawDirection),
            "brakePitchDegPerG": float(self.brakePitchDegPerG),
            "accelPitchDegPerG": float(self.accelPitchDegPerG),
            "longitudinalSurgeCmG": float(self.longitudinalSurgeCmG),
            "brakeDiveHeaveCmPerG": float(self.brakeDiveHeaveCmPerG),
            "cornerRollDegPerG": float(self.cornerRollDegPerG),
            "lateralSwayCmPerG": float(self.lateralSwayCmPerG),
            "verticalHeaveCmPerG": float(self.verticalHeaveCmPerG),
            "yawDegPerRadSec": float(self.yawDegPerRadSec),
            "smoothingAlpha": float(self.smoothingAlpha),
            "runningIntervalUs": int(self.runningIntervalUs),
            "transitIntervalUs": int(self.transitIntervalUs),
            "antiOscillationEnabled": bool(self.antiOscillationEnabled),
            "oscillationReversalThreshold": int(self.oscillationReversalThreshold),
            "oscillationWindowSec": float(self.oscillationWindowSec),
            "oscillationDampingPct": float(self.oscillationDampingPct),
            "antiPogoEnabled": bool(self.antiPogoEnabled),
            "pogoReversalThreshold": int(self.pogoReversalThreshold),
            "pogoDampingPct": float(self.pogoDampingPct),
            "maxAngularSlewRadPerSec": float(self.maxAngularSlewRadPerSec),
            "washoutEnabled": bool(self.washoutEnabled),
            "washoutDecayHz": float(self.washoutDecayHz),
            "roadTextureEnabled": bool(self.roadTextureEnabled),
            "roadTextureGain": float(self.roadTextureGain),
            "rpmVibrationEnabled": bool(self.rpmVibrationEnabled),
            "rpmVibrationGain": float(self.rpmVibrationGain),
            "speedScalingEnabled": bool(self.speedScalingEnabled),
            "speedScalingGain": float(self.speedScalingGain),
            "softRampEnabled": bool(self.softRampEnabled),
            "softKneeEnabled": bool(self.softKneeEnabled),
        }

    def fromDict(self, data):
        """Updates tuning parameters in-place from a dictionary so live references stay valid."""
        if not isinstance(data, dict):
            return

        boolFields = {
            "antiOscillationEnabled",
            "antiPogoEnabled",
            "washoutEnabled",
            "roadTextureEnabled",
            "rpmVibrationEnabled",
            "speedScalingEnabled",
            "softRampEnabled",
            "softKneeEnabled",
        }
        intFields = {
            "runningIntervalUs",
            "transitIntervalUs",
            "oscillationReversalThreshold",
            "pogoReversalThreshold",
        }
        for key in self.toDict().keys():
            if key not in data:
                continue
            val = data[key]
            if key in boolFields:
                setattr(self, key, bool(val))
            elif key in intFields:
                setattr(self, key, int(val))
            else:
                setattr(self, key, float(val))


BUILTIN_PRESETS = {
    "Sanft / Besucher": {
        "masterIntensity": 0.65,
        "surgeIntensity": 0.9,
        "swayIntensity": 0.9,
        "heaveIntensity": 0.85,
        "rollIntensity": 0.95,
        "pitchIntensity": 1.0,
        "yawIntensity": 0.8,
        "surgeDirection": 1.0,
        "swayDirection": 1.0,
        "heaveDirection": 1.0,
        "rollDirection": 1.0,
        "pitchDirection": 1.0,
        "yawDirection": 1.0,
        "brakePitchDegPerG": 10.0,
        "accelPitchDegPerG": 8.0,
        "longitudinalSurgeCmG": 4.5,
        "brakeDiveHeaveCmPerG": 1.8,
        "cornerRollDegPerG": 8.5,
        "lateralSwayCmPerG": 4.0,
        "verticalHeaveCmPerG": 4.5,
        "yawDegPerRadSec": 6.5,
        "smoothingAlpha": 0.30,
        "runningIntervalUs": 3800,
        "transitIntervalUs": 4200,
        "antiOscillationEnabled": True,
        "oscillationReversalThreshold": 2,
        "oscillationDampingPct": 0.25,
        "antiPogoEnabled": True,
        "pogoDampingPct": 0.30,
        "maxAngularSlewRadPerSec": 2.4,
        "washoutEnabled": True,
        "washoutDecayHz": 0.45,
        "roadTextureEnabled": True,
        "roadTextureGain": 0.20,
        "rpmVibrationEnabled": False,
        "speedScalingEnabled": True,
        "speedScalingGain": 0.20,
        "softRampEnabled": True,
        "softKneeEnabled": True,
    },
    "Standard": {
        "masterIntensity": 1.0,
        "surgeIntensity": 1.2,
        "swayIntensity": 1.2,
        "heaveIntensity": 1.2,
        "rollIntensity": 1.3,
        "pitchIntensity": 1.4,
        "yawIntensity": 1.1,
        "surgeDirection": 1.0,
        "swayDirection": 1.0,
        "heaveDirection": 1.0,
        "rollDirection": 1.0,
        "pitchDirection": 1.0,
        "yawDirection": 1.0,
        "brakePitchDegPerG": 13.5,
        "accelPitchDegPerG": 10.5,
        "longitudinalSurgeCmG": 6.0,
        "brakeDiveHeaveCmPerG": 2.5,
        "cornerRollDegPerG": 11.5,
        "lateralSwayCmPerG": 5.5,
        "verticalHeaveCmPerG": 6.5,
        "yawDegPerRadSec": 9.0,
        "smoothingAlpha": 0.45,
        "runningIntervalUs": 3200,
        "transitIntervalUs": 3800,
        "antiOscillationEnabled": True,
        "oscillationReversalThreshold": 3,
        "oscillationDampingPct": 0.35,
        "antiPogoEnabled": True,
        "pogoDampingPct": 0.40,
        "maxAngularSlewRadPerSec": 3.5,
        "washoutEnabled": False,
        "washoutDecayHz": 0.35,
        "roadTextureEnabled": True,
        "roadTextureGain": 0.35,
        "rpmVibrationEnabled": False,
        "speedScalingEnabled": True,
        "speedScalingGain": 0.25,
        "softRampEnabled": True,
        "softKneeEnabled": True,
    },
    "Intensiv / Racer": {
        "masterIntensity": 1.35,
        "surgeIntensity": 1.45,
        "swayIntensity": 1.45,
        "heaveIntensity": 1.40,
        "rollIntensity": 1.55,
        "pitchIntensity": 1.65,
        "yawIntensity": 1.30,
        "surgeDirection": 1.0,
        "swayDirection": 1.0,
        "heaveDirection": 1.0,
        "rollDirection": 1.0,
        "pitchDirection": 1.0,
        "yawDirection": 1.0,
        "brakePitchDegPerG": 16.0,
        "accelPitchDegPerG": 13.0,
        "longitudinalSurgeCmG": 7.5,
        "brakeDiveHeaveCmPerG": 3.2,
        "cornerRollDegPerG": 14.0,
        "lateralSwayCmPerG": 7.0,
        "verticalHeaveCmPerG": 8.0,
        "yawDegPerRadSec": 11.5,
        "smoothingAlpha": 0.65,
        "runningIntervalUs": 2800,
        "transitIntervalUs": 3200,
        "antiOscillationEnabled": True,
        "oscillationReversalThreshold": 4,
        "oscillationDampingPct": 0.55,
        "antiPogoEnabled": True,
        "pogoDampingPct": 0.60,
        "maxAngularSlewRadPerSec": 4.8,
        "washoutEnabled": True,
        "washoutDecayHz": 0.30,
        "roadTextureEnabled": True,
        "roadTextureGain": 0.50,
        "rpmVibrationEnabled": True,
        "rpmVibrationGain": 0.25,
        "speedScalingEnabled": True,
        "speedScalingGain": 0.30,
        "softRampEnabled": True,
        "softKneeEnabled": True,
    },
    "Ferner Modus": {
        "masterIntensity": 1.75,
        "surgeIntensity": 1.85,
        "swayIntensity": 1.85,
        "heaveIntensity": 1.80,
        "rollIntensity": 1.95,
        "pitchIntensity": 2.00,
        "yawIntensity": 1.70,
        "surgeDirection": 1.0,
        "swayDirection": 1.0,
        "heaveDirection": 1.0,
        "rollDirection": 1.0,
        "pitchDirection": 1.0,
        "yawDirection": 1.0,
        "brakePitchDegPerG": 20.0,
        "accelPitchDegPerG": 16.5,
        "longitudinalSurgeCmG": 9.0,
        "brakeDiveHeaveCmPerG": 4.0,
        "cornerRollDegPerG": 18.0,
        "lateralSwayCmPerG": 8.5,
        "verticalHeaveCmPerG": 9.5,
        "yawDegPerRadSec": 14.0,
        "smoothingAlpha": 0.85,
        "runningIntervalUs": 2200,
        "transitIntervalUs": 2600,
        "antiOscillationEnabled": False,
        "oscillationReversalThreshold": 5,
        "oscillationDampingPct": 0.70,
        "antiPogoEnabled": False,
        "pogoDampingPct": 0.75,
        "maxAngularSlewRadPerSec": 6.28,
        "washoutEnabled": True,
        "washoutDecayHz": 0.25,
        "roadTextureEnabled": True,
        "roadTextureGain": 0.70,
        "rpmVibrationEnabled": True,
        "rpmVibrationGain": 0.35,
        "speedScalingEnabled": True,
        "speedScalingGain": 0.35,
        "softRampEnabled": False,
        "softKneeEnabled": True,
    },
}
