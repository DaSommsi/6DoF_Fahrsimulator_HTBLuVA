"""Configuration constants and tunable motion parameters for the 6DoF Simulator."""

DEFAULT_SERIAL_PORT = "COM6"
DEFAULT_BAUD_RATE   = 115200
DEFAULT_UDP_IP      = "0.0.0.0"
DEFAULT_F1_UDP_PORT = 4123
UPDATE_RATE_HZ      = 60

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


class MotionTuningConfig:
    """
    Holds live-adjustable intensity and direction settings for all 6 DoF axes
    as well as G-force tilt-coordination gains for braking, acceleration, and cornering.
    """

    def __init__(self):
        # Master multiplier for all platform motions (0.0 to 2.0)
        self.masterIntensity = 1.0

        # Per-axis strength multipliers (0.0 = off, 1.0 = standard, >1.0 = amplified)
        self.surgeIntensity = 1.2
        self.swayIntensity  = 1.2
        self.heaveIntensity = 1.2
        self.rollIntensity  = 1.3
        self.pitchIntensity = 1.4
        self.yawIntensity   = 1.1

        # Direction inversion switches (+1.0 = normal, -1.0 = inverted)
        self.surgeDirection = 1.0
        self.swayDirection  = 1.0
        self.heaveDirection = 1.0
        self.rollDirection  = 1.0
        self.pitchDirection = 1.0
        self.yawDirection   = 1.0

        # Intensive Motion-Cueing (Tilt-Coordination) gains for realistic G-force feel
        # Braking pitches nose down strongly + surges forward + dips front slightly
        self.brakePitchDegPerG     = 13.5
        self.accelPitchDegPerG     = 10.5
        self.longitudinalSurgeCmG  = 6.0
        self.brakeDiveHeaveCmPerG  = 2.5

        # Cornering tilts platform sideways (roll) + shifts laterally (sway)
        self.cornerRollDegPerG     = 11.5
        self.lateralSwayCmPerG     = 5.5

        # Road bumps, curbs, and elevation changes
        self.verticalHeaveCmPerG   = 6.5
        self.yawDegPerRadSec       = 9.0

        # Exponential smoothing factor (0.1 = very soft, 0.5 = crisp/direct, 1.0 = raw)
        self.smoothingAlpha        = 0.45
