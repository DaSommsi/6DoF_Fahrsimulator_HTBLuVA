"""6DoF Stewart Platform Inverse Kinematics, Washout, Anti-Oscillation & Motion-Cueing Engine."""

from collections import deque
from dataclasses import dataclass
import math
import time
from typing import Deque, Dict, List, Optional, Tuple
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
    Computes exact 6DoF Stewart platform servo angles in radians with:
      - Motion-Cueing (Tilt-Coordination) & exponential smoothing
      - Steering oscillation & throttle-pogo detectors ("Kinder-Aufschwing-Schutz")
      - High-pass linear washout filter & road/RPM textures
      - Soft-ramp takeover, soft-knee end-stop cushioning, and angular slew-rate protection
    """

    def __init__(self, tuningConfig: MotionTuningConfig):
        self._tuning = tuningConfig
        self._twoArmLength = 2.0 * SERVO_ARM_LENGTH_CM
        self._rodArmSqDiff = (CONNECTING_ROD_LENGTH_CM ** 2) - (SERVO_ARM_LENGTH_CM ** 2)
        self._trigBeta: List[Tuple[float, float]] = self._precomputeServoBetaTrig()
        self._smoothedPose = PlatformPose()

        # Runtime filter & protection states
        self._lastStepTs: Optional[float] = None
        self._rampStartTs: Optional[float] = None
        self._speedKmh: float = 0.0
        self._surfaceRumble: float = 0.0
        self._revLightsPct: int = 0

        self._prevLatSign: int = 0
        self._prevLongSign: int = 0
        self._latReversalTimes: Deque[float] = deque(maxlen=24)
        self._longReversalTimes: Deque[float] = deque(maxlen=24)
        self._latDampingMult: float = 1.0
        self._longDampingMult: float = 1.0

        self._washoutSurgeBias: float = 0.0
        self._washoutSwayBias: float = 0.0
        self._washoutHeaveBias: float = 0.0

        self._lastOutputAnglesRad: Optional[List[float]] = None
        self._peakRadPerSec: float = 0.0
        self._lastWashoutDeltaCm: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def _precomputeServoBetaTrig(self) -> List[Tuple[float, float]]:
        """Precomputes (cos(beta), sin(beta)) for all 6 servo mounting angles."""
        trigList: List[Tuple[float, float]] = []

        for i in range(6):
            betaRad = math.radians(SERVO_BETA_DEG[i])
            if ODD_MOTOR_FLAGS[i]:
                betaRad += math.pi
            trigList.append((math.cos(betaRad), math.sin(betaRad)))

        return trigList

    def updateDynamicContext(
        self,
        speedKmh: float = 0.0,
        surfaceRumble: float = 0.0,
        revLightsPercent: int = 0,
    ) -> None:
        """Supplies auxiliary car state for speed-adaptive cueing, curb texture, and RPM vibes."""
        self._speedKmh = max(0.0, float(speedKmh))
        self._surfaceRumble = max(0.0, min(1.0, float(surfaceRumble)))
        self._revLightsPct = max(0, min(100, int(revLightsPercent)))

    def resetFilter(self) -> None:
        """Resets smoothing, washout offsets, oscillation dampeners, and ramp state cleanly."""
        self._smoothedPose = PlatformPose()
        self._lastStepTs = None
        self._rampStartTs = None
        self._prevLatSign = 0
        self._prevLongSign = 0
        self._latReversalTimes.clear()
        self._longReversalTimes.clear()
        self._latDampingMult = 1.0
        self._longDampingMult = 1.0
        self._washoutSurgeBias = 0.0
        self._washoutSwayBias = 0.0
        self._washoutHeaveBias = 0.0
        self._lastOutputAnglesRad = None
        self._peakRadPerSec = 0.0
        self._lastWashoutDeltaCm = (0.0, 0.0, 0.0)

    def _detectAndDampenOscillation(self, gLong: float, gLat: float, nowTs: float, dt: float) -> Tuple[float, float]:
        """Detects rapid left-right steering oscillation & throttle pumping and softly attenuates gain."""
        cfg = self._tuning
        window = max(0.5, float(getattr(cfg, "oscillationWindowSec", 1.8)))

        if getattr(cfg, "antiOscillationEnabled", True):
            latSign = 1 if gLat > 0.35 else (-1 if gLat < -0.35 else 0)
            if latSign != 0:
                if self._prevLatSign != 0 and latSign != self._prevLatSign:
                    self._latReversalTimes.append(nowTs)
                self._prevLatSign = latSign
            while self._latReversalTimes and (nowTs - self._latReversalTimes[0]) > window:
                self._latReversalTimes.popleft()

            thresh = max(2, int(getattr(cfg, "oscillationReversalThreshold", 3)))
            if len(self._latReversalTimes) >= thresh:
                targetLat = max(0.15, min(1.0, float(getattr(cfg, "oscillationDampingPct", 0.35))))
                self._latDampingMult += min(1.0, dt * 6.0) * (targetLat - self._latDampingMult)
            else:
                self._latDampingMult += min(1.0, dt * 1.2) * (1.0 - self._latDampingMult)
        else:
            self._latDampingMult = 1.0

        if getattr(cfg, "antiPogoEnabled", True):
            longSign = 1 if gLong > 0.40 else (-1 if gLong < -0.45 else 0)
            if longSign != 0:
                if self._prevLongSign != 0 and longSign != self._prevLongSign:
                    self._longReversalTimes.append(nowTs)
                self._prevLongSign = longSign
            while self._longReversalTimes and (nowTs - self._longReversalTimes[0]) > window:
                self._longReversalTimes.popleft()

            pogoThresh = max(2, int(getattr(cfg, "pogoReversalThreshold", 3)))
            if len(self._longReversalTimes) >= pogoThresh:
                targetLong = max(0.15, min(1.0, float(getattr(cfg, "pogoDampingPct", 0.40))))
                self._longDampingMult += min(1.0, dt * 6.0) * (targetLong - self._longDampingMult)
            else:
                self._longDampingMult += min(1.0, dt * 1.2) * (1.0 - self._longDampingMult)
        else:
            self._longDampingMult = 1.0

        return self._latDampingMult, self._longDampingMult

    def _applyWashout(self, rawSurge: float, rawSway: float, rawHeave: float, dt: float) -> Tuple[float, float, float]:
        """Applies high-pass linear washout so sustained forces slowly recenter available stroke."""
        cfg = self._tuning
        if not getattr(cfg, "washoutEnabled", False):
            self._washoutSurgeBias = 0.0
            self._washoutSwayBias = 0.0
            self._washoutHeaveBias = 0.0
            self._lastWashoutDeltaCm = (0.0, 0.0, 0.0)
            return rawSurge, rawSway, rawHeave

        alphaW = min(0.5, dt * max(0.05, float(getattr(cfg, "washoutDecayHz", 0.35))))
        self._washoutSurgeBias += alphaW * (rawSurge - self._washoutSurgeBias)
        self._washoutSwayBias += alphaW * (rawSway - self._washoutSwayBias)
        self._washoutHeaveBias += alphaW * (rawHeave - self._washoutHeaveBias)

        outSurge = rawSurge - self._washoutSurgeBias
        outSway = rawSway - self._washoutSwayBias
        outHeave = rawHeave - self._washoutHeaveBias
        self._lastWashoutDeltaCm = (
            round(self._washoutSurgeBias, 2),
            round(self._washoutSwayBias, 2),
            round(self._washoutHeaveBias, 2),
        )
        return outSurge, outSway, outHeave

    def convertTelemetryToPose(
        self,
        gLongitudinal: float,
        gLateral: float,
        gVertical: float,
        roadRollRad: float = 0.0,
        roadPitchRad: float = 0.0,
        yawRateRadSec: float = 0.0,
        useSmoothing: bool = True,
        nowTs: Optional[float] = None,
    ) -> PlatformPose:
        """
        Converts vehicle G-forces and angular rates into a 6DoF platform pose using
        Tilt-Coordination, anti-oscillation/pogo damping, washout, and road textures.
        """
        cfg = self._tuning
        ts = nowTs if nowTs is not None else time.monotonic()
        dt = 0.016 if self._lastStepTs is None else max(0.002, min(0.15, ts - self._lastStepTs))
        self._lastStepTs = ts

        if useSmoothing and getattr(cfg, "softRampEnabled", True):
            if self._rampStartTs is None:
                self._rampStartTs = ts
            rampMult = min(1.0, max(0.05, (ts - self._rampStartTs) / 1.2))
        else:
            rampMult = 1.0

        latMult, longMult = self._detectAndDampenOscillation(gLongitudinal, gLateral, ts, dt) if useSmoothing else (1.0, 1.0)

        speedMult = 1.0
        if getattr(cfg, "speedScalingEnabled", True) and self._speedKmh > 0.0:
            speedGain = float(getattr(cfg, "speedScalingGain", 0.25))
            speedMult = max(0.85, min(1.25, 0.90 + (self._speedKmh / 300.0) * speedGain))

        effLong = gLongitudinal * longMult * rampMult * speedMult
        effLat = gLateral * latMult * rampMult * speedMult
        effVert = gVertical * rampMult

        if effLong < 0.0:
            cuedPitchDeg = -effLong * cfg.brakePitchDegPerG
            brakeDiveCm = effLong * cfg.brakeDiveHeaveCmPerG
        else:
            cuedPitchDeg = -effLong * cfg.accelPitchDegPerG
            brakeDiveCm = 0.0

        rawSurgeCm = -effLong * cfg.longitudinalSurgeCmG
        rawSwayCm = -effLat * cfg.lateralSwayCmPerG
        rawHeaveCm = (effVert * cfg.verticalHeaveCmPerG) + brakeDiveCm
        rawRollDeg = (effLat * cfg.cornerRollDegPerG) - math.degrees(roadRollRad)
        rawPitchDeg = cuedPitchDeg - math.degrees(roadPitchRad)
        rawYawDeg = yawRateRadSec * cfg.yawDegPerRadSec * latMult

        if useSmoothing:
            rawSurgeCm, rawSwayCm, rawHeaveCm = self._applyWashout(rawSurgeCm, rawSwayCm, rawHeaveCm, dt)

            if getattr(cfg, "roadTextureEnabled", True) and self._surfaceRumble > 0.05:
                texGain = float(getattr(cfg, "roadTextureGain", 0.35))
                rawHeaveCm += self._surfaceRumble * texGain * 0.45 * math.sin(ts * 68.0)

            if getattr(cfg, "rpmVibrationEnabled", False) and self._revLightsPct >= 75:
                rpmGain = float(getattr(cfg, "rpmVibrationGain", 0.20))
                rawHeaveCm += rpmGain * 0.30 * math.sin(ts * 110.0)

        targetPose = PlatformPose(
            surgeCm=rawSurgeCm,
            swayCm=rawSwayCm,
            heaveCm=rawHeaveCm,
            rollDeg=rawRollDeg,
            pitchDeg=rawPitchDeg,
            yawDeg=rawYawDeg,
        )

        if not useSmoothing:
            self._smoothedPose = PlatformPose(**vars(targetPose))
            return targetPose

        return self.applySmoothing(targetPose, extraDampingFactor=min(latMult, longMult))

    def applySmoothing(self, rawPose: PlatformPose, extraDampingFactor: float = 1.0) -> PlatformPose:
        """Applies exponential low-pass smoothing, adapting smoothly when oscillation damping engages."""
        baseAlpha = max(0.05, min(1.0, self._tuning.smoothingAlpha))
        # Soften alpha automatically while anti-oscillation damping is active
        alpha = max(0.05, min(1.0, baseAlpha * max(0.35, extraDampingFactor)))

        self._smoothedPose.surgeCm += alpha * (rawPose.surgeCm - self._smoothedPose.surgeCm)
        self._smoothedPose.swayCm += alpha * (rawPose.swayCm - self._smoothedPose.swayCm)
        self._smoothedPose.heaveCm += alpha * (rawPose.heaveCm - self._smoothedPose.heaveCm)
        self._smoothedPose.rollDeg += alpha * (rawPose.rollDeg - self._smoothedPose.rollDeg)
        self._smoothedPose.pitchDeg += alpha * (rawPose.pitchDeg - self._smoothedPose.pitchDeg)
        self._smoothedPose.yawDeg += alpha * (rawPose.yawDeg - self._smoothedPose.yawDeg)

        return self._smoothedPose

    def calculateServoAnglesRad(self, pose: PlatformPose) -> List[float]:
        """
        Applies axis intensities, direction inversions, soft-knee cushioning,
        and angular slew-rate protection, then returns 6 safe target angles in radians.
        """
        cfg = self._tuning
        master = cfg.masterIntensity

        surgeCm = self._clamp(pose.surgeCm * cfg.surgeIntensity * cfg.surgeDirection * master, -MAX_SURGE_CM, MAX_SURGE_CM)
        swayCm = self._clamp(pose.swayCm * cfg.swayIntensity * cfg.swayDirection * master, -MAX_SWAY_CM, MAX_SWAY_CM)
        heaveCm = self._clamp(pose.heaveCm * cfg.heaveIntensity * cfg.heaveDirection * master, -MAX_HEAVE_CM, MAX_HEAVE_CM)
        rollRad = math.radians(self._clamp(pose.rollDeg * cfg.rollIntensity * cfg.rollDirection * master, -MAX_ROLL_DEG, MAX_ROLL_DEG))
        pitchRad = math.radians(self._clamp(pose.pitchDeg * cfg.pitchIntensity * cfg.pitchDirection * master, -MAX_PITCH_DEG, MAX_PITCH_DEG))
        yawRad = math.radians(self._clamp(pose.yawDeg * cfg.yawIntensity * cfg.yawDirection * master, -MAX_YAW_DEG, MAX_YAW_DEG))

        rotMatrix = self._buildRotationMatrix(rollRad, pitchRad, yawRad)
        anglesRad = [
            self._applySoftKnee(self._computeSingleServoAngle(i, swayCm, surgeCm, heaveCm, rotMatrix))
            for i in range(6)
        ]

        # Track speed diagnostics and protect against excessive angular slew jumps
        if self._lastOutputAnglesRad is not None:
            dtApprox = 0.016
            maxDelta = max(abs(anglesRad[i] - self._lastOutputAnglesRad[i]) for i in range(6))
            rawSpeed = maxDelta / dtApprox
            slewCap = float(getattr(cfg, "maxAngularSlewRadPerSec", 3.5))
            if getattr(cfg, "antiPogoEnabled", True) and rawSpeed > slewCap and self._lastStepTs is not None:
                scale = (slewCap * dtApprox) / max(1e-6, maxDelta)
                anglesRad = [
                    self._lastOutputAnglesRad[i] + (anglesRad[i] - self._lastOutputAnglesRad[i]) * scale
                    for i in range(6)
                ]
                self._peakRadPerSec = slewCap
            else:
                self._peakRadPerSec = rawSpeed
        self._lastOutputAnglesRad = list(anglesRad)

        return anglesRad

    def _applySoftKnee(self, angleRad: float) -> float:
        """Applies smooth hyperbolic-tangent cushioning on the outer 12% of servo travel."""
        if not getattr(self._tuning, "softKneeEnabled", True):
            return self._clamp(angleRad, MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)

        mid = 0.5 * (MAX_SERVO_ANGLE_RAD + MIN_SERVO_ANGLE_RAD)
        halfSpan = 0.5 * (MAX_SERVO_ANGLE_RAD - MIN_SERVO_ANGLE_RAD)
        kneeStart = 0.88 * halfSpan
        offset = angleRad - mid
        if abs(offset) <= kneeStart:
            return angleRad
        excess = abs(offset) - kneeStart
        headroom = halfSpan - kneeStart
        cushioned = kneeStart + headroom * math.tanh(excess / max(1e-5, headroom))
        return self._clamp(mid + math.copysign(cushioned, offset), MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)

    def getFilterDiagnostics(self) -> Dict[str, object]:
        """Returns live protection & motor speed telemetry relative to firmware cap."""
        intervalUs = int(getattr(self._tuning, "runningIntervalUs", 3200))
        stepHz = 1_000_000.0 / float(2 * max(1000, intervalUs))
        maxPossibleRadSec = stepHz * 0.00314159
        loadPct = min(100, int(round((self._peakRadPerSec / max(0.05, maxPossibleRadSec)) * 100.0)))
        return {
            "latDampingPct": int(round(self._latDampingMult * 100)),
            "longDampingPct": int(round(self._longDampingMult * 100)),
            "oscillationActive": self._latDampingMult < 0.90,
            "pogoActive": self._longDampingMult < 0.90,
            "washoutOffsetCm": list(self._lastWashoutDeltaCm),
            "peakDegPerSec": round(math.degrees(self._peakRadPerSec), 1),
            "armMaxDegPerSec": round(math.degrees(maxPossibleRadSec), 1),
            "armMaxMmPerSec": round(maxPossibleRadSec * 375.0, 1),
            "motorLoadPct": loadPct,
        }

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
        r = math.hypot(ax, ay)

        if r < 1e-4:
            return 0.1

        ratio = self._clamp((segmentLengthSq - self._rodArmSqDiff) / r, -1.0, 1.0)
        servoAlpha = math.asin(ratio) - math.atan2(ay, ax)

        return self._clamp(servoAlpha, MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)

    @staticmethod
    def _clamp(value: float, minVal: float, maxVal: float) -> float:
        """Clamps a float value between minVal and maxVal."""
        return max(minVal, min(maxVal, value))
