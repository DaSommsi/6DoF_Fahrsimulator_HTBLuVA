"""6DoF Stewart Platform Inverse Kinematics and Motion-Cueing Engine."""

import math
from dataclasses import dataclass
from typing import List, Tuple
from controller.config import (
    BASE_SERVO_COORDS_CM,
    CONNECTING_ROD_LENGTH_CM,
    MAX_HEAVE_CM,
    MAX_PITCH_DEG,
    MAX_ROLL_DEG,
    MAX_SERVO_ANGLE_RAD,
    MAX_SURGE_CM,
    MAX_SWAY_CM,
    MAX_YAW_DEG,
    MIN_SERVO_ANGLE_RAD,
    ODD_MOTOR_FLAGS,
    PLATFORM_JOINT_COORDS_CM,
    PLATFORM_TO_BASE_DISPLACEMENT_CM,
    SERVO_ARM_LENGTH_CM,
    SERVO_BETA_DEG,
    MotionTuningConfig,
)


@dataclass
class PlatformPose:
    """Represents a 6DoF platform pose in cm (translations) and degrees (rotations)."""

    surgeCm: float  = 0.0  # Forward (+) / Backward (-) along Y-axis
    swayCm: float   = 0.0  # Right (+) / Left (-) along X-axis
    heaveCm: float  = 0.0  # Up (+) / Down (-) along Z-axis
    rollDeg: float  = 0.0  # Tilt Right (+) / Left (-) around Y-axis
    pitchDeg: float = 0.0  # Nose Up (+) / Nose Down (-) around X-axis
    yawDeg: float   = 0.0  # Rotate Counter-Clockwise (+) / Clockwise (-) around Z-axis


class StewartKinematics:
    """
    Computes exact 6DoF Stewart platform servo angles in radians and applies
    Motion-Cueing (Tilt-Coordination) so braking, acceleration, and cornering feel realistic.
    """

    def __init__(self, tuningConfig: MotionTuningConfig):
        self._tuning = tuningConfig
        self._twoArmLength = 2.0 * SERVO_ARM_LENGTH_CM
        self._rodArmSqDiff = (CONNECTING_ROD_LENGTH_CM ** 2) - (SERVO_ARM_LENGTH_CM ** 2)
        self._trigBeta: List[Tuple[float, float]] = self._precomputeServoBetaTrig()
        self._smoothedPose = PlatformPose()

    def _precomputeServoBetaTrig(self) -> List[Tuple[float, float]]:
        """Precomputes (cos(beta), sin(beta)) for all 6 servo mounting angles."""
        trigList: List[Tuple[float, float]] = []

        for i in range(6):
            betaRad = math.radians(SERVO_BETA_DEG[i])
            if ODD_MOTOR_FLAGS[i]:
                betaRad += math.pi
            trigList.append((math.cos(betaRad), math.sin(betaRad)))

        return trigList

    def resetFilter(self) -> None:
        """Resets the exponential smoothing state to neutral."""
        self._smoothedPose = PlatformPose()

    def convertTelemetryToPose(
        self,
        gLongitudinal: float,
        gLateral: float,
        gVertical: float,
        roadRollRad: float = 0.0,
        roadPitchRad: float = 0.0,
        yawRateRadSec: float = 0.0,
        useSmoothing: bool = True,
    ) -> PlatformPose:
        """
        Converts vehicle G-forces and angular rates into a 6DoF platform pose using
        Tilt-Coordination (combining pitch/roll tilt with linear surge/sway/heave).
        """
        cfg = self._tuning

        # Longitudinal G: Braking (gLong < 0) tilts nose down; Acceleration (gLong > 0) tilts nose up
        if gLongitudinal < 0.0:
            cuedPitchDeg = -gLongitudinal * cfg.brakePitchDegPerG
            brakeDiveCm  = gLongitudinal * cfg.brakeDiveHeaveCmPerG
        else:
            cuedPitchDeg = -gLongitudinal * cfg.accelPitchDegPerG
            brakeDiveCm  = 0.0

        rawSurgeCm  = -gLongitudinal * cfg.longitudinalSurgeCmG
        rawSwayCm   = -gLateral * cfg.lateralSwayCmPerG
        rawHeaveCm  = (gVertical * cfg.verticalHeaveCmPerG) + brakeDiveCm
        rawRollDeg  = (gLateral * cfg.cornerRollDegPerG) - math.degrees(roadRollRad)
        rawPitchDeg = cuedPitchDeg - math.degrees(roadPitchRad)
        rawYawDeg   = yawRateRadSec * cfg.yawDegPerRadSec

        targetPose = PlatformPose(
            surgeCm=rawSurgeCm,
            swayCm=rawSwayCm,
            heaveCm=rawHeaveCm,
            rollDeg=rawRollDeg,
            pitchDeg=rawPitchDeg,
            yawDeg=rawYawDeg,
        )

        if not useSmoothing:
            self._smoothedPose = PlatformPose(
                surgeCm=targetPose.surgeCm,
                swayCm=targetPose.swayCm,
                heaveCm=targetPose.heaveCm,
                rollDeg=targetPose.rollDeg,
                pitchDeg=targetPose.pitchDeg,
                yawDeg=targetPose.yawDeg,
            )
            return targetPose

        return self.applySmoothing(targetPose)

    def applySmoothing(self, rawPose: PlatformPose) -> PlatformPose:
        """Applies exponential low-pass smoothing to prevent harsh mechanical steps."""
        alpha = max(0.05, min(1.0, self._tuning.smoothingAlpha))

        self._smoothedPose.surgeCm  += alpha * (rawPose.surgeCm - self._smoothedPose.surgeCm)
        self._smoothedPose.swayCm   += alpha * (rawPose.swayCm - self._smoothedPose.swayCm)
        self._smoothedPose.heaveCm  += alpha * (rawPose.heaveCm - self._smoothedPose.heaveCm)
        self._smoothedPose.rollDeg  += alpha * (rawPose.rollDeg - self._smoothedPose.rollDeg)
        self._smoothedPose.pitchDeg += alpha * (rawPose.pitchDeg - self._smoothedPose.pitchDeg)
        self._smoothedPose.yawDeg   += alpha * (rawPose.yawDeg - self._smoothedPose.yawDeg)

        return self._smoothedPose

    def calculateServoAnglesRad(self, pose: PlatformPose) -> List[float]:
        """
        Applies axis intensities, direction inversions, and workspace clamping,
        then computes the 6 target servo angles in radians.
        """
        cfg    = self._tuning
        master = cfg.masterIntensity

        surgeCm = self._clamp(
            pose.surgeCm * cfg.surgeIntensity * cfg.surgeDirection * master,
            -MAX_SURGE_CM,
            MAX_SURGE_CM,
        )
        swayCm = self._clamp(
            pose.swayCm * cfg.swayIntensity * cfg.swayDirection * master,
            -MAX_SWAY_CM,
            MAX_SWAY_CM,
        )
        heaveCm = self._clamp(
            pose.heaveCm * cfg.heaveIntensity * cfg.heaveDirection * master,
            -MAX_HEAVE_CM,
            MAX_HEAVE_CM,
        )
        rollRad = math.radians(
            self._clamp(
                pose.rollDeg * cfg.rollIntensity * cfg.rollDirection * master,
                -MAX_ROLL_DEG,
                MAX_ROLL_DEG,
            )
        )
        pitchRad = math.radians(
            self._clamp(
                pose.pitchDeg * cfg.pitchIntensity * cfg.pitchDirection * master,
                -MAX_PITCH_DEG,
                MAX_PITCH_DEG,
            )
        )
        yawRad = math.radians(
            self._clamp(
                pose.yawDeg * cfg.yawIntensity * cfg.yawDirection * master,
                -MAX_YAW_DEG,
                MAX_YAW_DEG,
            )
        )

        rotMatrix = self._buildRotationMatrix(rollRad, pitchRad, yawRad)
        anglesRad: List[float] = []

        for i in range(6):
            angle = self._computeSingleServoAngle(i, swayCm, surgeCm, heaveCm, rotMatrix)
            anglesRad.append(angle)

        return anglesRad

    def _buildRotationMatrix(
        self, rollRad: float, pitchRad: float, yawRad: float
    ) -> Tuple[Tuple[float, float, float], ...]:
        """Builds the 3x3 rotation matrix R = Rz(yaw) * Rx(pitch) * Ry(roll)."""
        cy, sy = math.cos(yawRad), math.sin(yawRad)
        cp, sp = math.cos(pitchRad), math.sin(pitchRad)
        cr, sr = math.cos(rollRad), math.sin(rollRad)

        return (
            (cy * cr - sy * sp * sr, -sy * cp, cy * sr + sy * sp * cp),
            (sy * cr + cy * sp * sr,  cy * cp, sy * sr - cy * sp * cr),
            (-cp * sr,                sp,      cp * cr),
        )

    def _computeSingleServoAngle(
        self,
        index: int,
        transX: float,
        transY: float,
        transZ: float,
        rotMatrix: Tuple[Tuple[float, float, float], ...],
    ) -> float:
        """Computes the target angle in radians for a single servo arm."""
        jointX, jointY, _ = PLATFORM_JOINT_COORDS_CM[index]
        baseX, baseY, baseZ = BASE_SERVO_COORDS_CM[index]

        platX = PLATFORM_TO_BASE_DISPLACEMENT_CM[0] + transX + rotMatrix[0][0] * jointX + rotMatrix[0][1] * jointY
        platY = PLATFORM_TO_BASE_DISPLACEMENT_CM[1] + transY + rotMatrix[1][0] * jointX + rotMatrix[1][1] * jointY
        platZ = PLATFORM_TO_BASE_DISPLACEMENT_CM[2] + transZ + rotMatrix[2][0] * jointX + rotMatrix[2][1] * jointY

        dx = platX - baseX
        dy = platY - baseY
        dz = platZ - baseZ

        segmentLengthSq = dx * dx + dy * dy + dz * dz
        cosBeta, sinBeta = self._trigBeta[index]

        ax = self._twoArmLength * dz
        ay = self._twoArmLength * (cosBeta * dx + sinBeta * dy)
        r  = math.hypot(ax, ay)

        if r < 1e-4:
            return 0.1

        ratio = self._clamp((segmentLengthSq - self._rodArmSqDiff) / r, -1.0, 1.0)
        servoAlpha = math.asin(ratio) - math.atan2(ay, ax)

        return self._clamp(servoAlpha, MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)

    @staticmethod
    def _clamp(value: float, minVal: float, maxVal: float) -> float:
        """Clamps a float value between minVal and maxVal."""
        return max(minVal, min(maxVal, value))
