"""Headless 6DoF Motion Studio & Hardware Diagnostics engine integrated into the Web Desktop UI."""

import copy
from datetime import datetime
import math
import os
import threading
import time
from typing import Any, Dict, List, Optional

from controller.config import (
    MAX_HEAVE_CM,
    MAX_PITCH_DEG,
    MAX_ROLL_DEG,
    MAX_SERVO_ANGLE_RAD,
    MAX_SURGE_CM,
    MAX_SWAY_CM,
    MAX_YAW_DEG,
    MIN_SERVO_ANGLE_RAD,
    NEUTRAL_ANGLE_RAD,
)
from controller.games import createTelemetryModule
from controller.games.base_game import IGameTelemetrySource
from controller.games.f1_telemetry import F1TelemetryModule
from controller.kinematics import PlatformPose, StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient


class SimulatorControlCenterApp:
    """
    Decoupled 6DoF Motion & Tuning Studio backend (SimTools-equivalent feature set).
    Exposes preset management, axis tuning, motion-cueing gains, manual pose testing,
    sine vibration generator, single-motor debug, live ESP32 timings, and CSV logging
    without any direct dependency on Tkinter.
    """

    def __init__(
        self,
        profileManager: Optional[ProfileManager] = None,
        kinematics: Optional[StewartKinematics] = None,
        serialClient: Optional[EspSerialClient] = None,
        f1Module: Optional[F1TelemetryModule] = None,
    ):
        self._profileMgr = profileManager or ProfileManager()
        self._kinematics = kinematics or StewartKinematics(self._profileMgr.tuning)
        self._serial     = serialClient or EspSerialClient(
            port=self._profileMgr.hardware.serialPort,
            baudRate=self._profileMgr.hardware.baudRate,
            allowDryRun=True,
        )
        self._f1Module   = f1Module or F1TelemetryModule(
            kinematics=self._kinematics,
            serialClient=self._serial,
            udpPort=self._profileMgr.hardware.f1UdpPort,
        )
        self._activeTelemetryModule: IGameTelemetrySource = self._f1Module

        self._lock = threading.RLock()
        self._sineActive: bool = False
        self._sineStartTime: float = 0.0
        self._sineAxis: str = "heaveCm"
        self._sineFreqHz: float = 0.8
        self._sineAmp: float = 4.0

        self._currentPose = PlatformPose()
        self._singleMotorAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6
        self._lastTelemetryError: str = ""

    # =========================================================================
    # PROPERTIES
    # =========================================================================

    @property
    def isWindowOpen(self) -> bool:
        """Retained for compatibility; web-integrated studio is always available."""
        return True

    @property
    def sineActive(self) -> bool:
        """Returns True when the continuous sine wave generator is active."""
        return self._sineActive

    # =========================================================================
    # SERIAL CONNECTION & ESP32 HARDWARE COMMANDS
    # =========================================================================

    def connectSerial(self, port: Optional[str] = None, baudRate: Optional[int] = None) -> bool:
        """Opens the selected COM port/baud rate, saves config, and pushes ESP32 timings."""
        with self._lock:
            targetPort = (port or self._profileMgr.hardware.serialPort).strip()
            targetBaud = int(baudRate or self._profileMgr.hardware.baudRate)
            self._profileMgr.hardware.serialPort = targetPort
            self._profileMgr.hardware.baudRate   = targetBaud
            self._profileMgr.saveConfig()

            ok = self._serial.connect(port=targetPort, baudRate=targetBaud)
            if ok:
                self._serial.applyHardwareConfig(self._profileMgr.hardware)
            return ok

    def disconnectSerial(self) -> None:
        """Closes the active ESP32 serial connection."""
        self._serial.disconnect()

    def setAutoReconnect(self, enabled: bool) -> bool:
        """Enables or disables automatic USB serial reconnect."""
        with self._lock:
            self._profileMgr.hardware.autoReconnect = bool(enabled)
            self._profileMgr.saveConfig()
            return self._profileMgr.hardware.autoReconnect

    def updateHardwareConfigLive(
        self,
        runningIntervalUs: Optional[int] = None,
        transitIntervalUs: Optional[int] = None,
        homeIntervalUs: Optional[int] = None,
        normalPositionRad: Optional[float] = None,
        basePositionRad: Optional[float] = None,
        baudRate: Optional[int] = None,
        serialPort: Optional[str] = None,
        f1UdpPort: Optional[int] = None,
        autoReconnect: Optional[bool] = None,
    ) -> Dict[str, Any]:
        """Clamps, persists, and transmits updated ESP32 speeds/positions live without reflashing."""
        with self._lock:
            hw = self._profileMgr.hardware
            if runningIntervalUs is not None:
                hw.runningIntervalUs = max(1000, min(30000, int(runningIntervalUs)))
            if transitIntervalUs is not None:
                hw.transitIntervalUs = max(1200, min(30000, int(transitIntervalUs)))
            if homeIntervalUs is not None:
                hw.homeIntervalUs = max(2000, min(30000, int(homeIntervalUs)))
            if normalPositionRad is not None:
                hw.normalPositionRad = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(normalPositionRad)))
            if basePositionRad is not None:
                hw.basePositionRad = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(basePositionRad)))
            if baudRate is not None:
                hw.baudRate = int(baudRate)
                self._serial.baudRate = hw.baudRate
            if serialPort is not None and serialPort.strip():
                hw.serialPort = serialPort.strip()
                self._serial.port = hw.serialPort
            if f1UdpPort is not None:
                hw.f1UdpPort = max(1024, min(65535, int(f1UdpPort)))
                self._f1Module.udpPort = hw.f1UdpPort
            if autoReconnect is not None:
                hw.autoReconnect = bool(autoReconnect)

            self._profileMgr.saveConfig()
            self._serial.applyHardwareConfig(hw)
            return hw.toDict()

    def resetHardwareConfigDefaults(self) -> Dict[str, Any]:
        """Restores factory default ESP32 speeds/positions and pushes them live."""
        with self._lock:
            self._profileMgr.hardware.resetToDefaults()
            self._profileMgr.saveConfig()
            self._serial.applyHardwareConfig(self._profileMgr.hardware)
            return self._profileMgr.hardware.toDict()

    # =========================================================================
    # GAME & TELEMETRY CONTROL
    # =========================================================================

    def setActiveGame(self, gameName: str) -> str:
        """Selects the active simulator game profile, swaps telemetry adapter if needed, and saves config."""
        with self._lock:
            if gameName not in self._profileMgr.getAvailableGames():
                return self._profileMgr.selectedGame

            wasRunning = bool(self._activeTelemetryModule.isRunning)
            if wasRunning and hasattr(self._activeTelemetryModule, "stopBackground"):
                self._activeTelemetryModule.stopBackground()

            self._profileMgr.selectedGame = gameName
            if gameName in ("F1 24", "F1 23"):
                self._activeTelemetryModule = self._f1Module
                port = self._profileMgr.hardware.f1UdpPort
            else:
                self._activeTelemetryModule = createTelemetryModule(
                    gameName=gameName,
                    kinematics=self._kinematics,
                    serialClient=self._serial,
                )
                port = getattr(self._activeTelemetryModule, "udpPort", self._profileMgr.hardware.f1UdpPort)

            if wasRunning:
                self._activeTelemetryModule.startBackground(udpPort=port)

            self._profileMgr.saveConfig()
            return self._profileMgr.selectedGame

    def toggleF1Telemetry(self, enabled: Optional[bool] = None, udpPort: Optional[int] = None) -> bool:
        """Starts or stops the background telemetry listener for the currently selected game."""
        with self._lock:
            mod = self._activeTelemetryModule
            target = (not mod.isRunning) if enabled is None else bool(enabled)
            if not target:
                if mod.isRunning:
                    mod.stopBackground()
                return False

            if self._sineActive:
                self.toggleSineGenerator(enabled=False)

            targetPort = mod.udpPort
            if udpPort is not None:
                targetPort = max(1024, min(65535, int(udpPort)))
                if mod is self._f1Module:
                    self._profileMgr.hardware.f1UdpPort = targetPort
                    self._profileMgr.saveConfig()

            ok = mod.startBackground(udpPort=targetPort)
            self._lastTelemetryError = "" if ok else (mod.lastError or "Telemetrie Start fehlgeschlagen")
            return bool(mod.isRunning)

    # =========================================================================
    # PRESET & 6DOF MOTION TUNING (SIMTOOLS)
    # =========================================================================

    def selectPreset(self, presetName: str) -> bool:
        """Activates the named motion preset and syncs ESP32 running interval."""
        with self._lock:
            ok = self._profileMgr.selectPreset(presetName)
            if ok:
                if self._serial.isConnected:
                    self._serial.applyHardwareConfig(self._profileMgr.hardware)
                self._serial.appendLog(f"PROFIL: Preset '{presetName}' aktiviert.")
            return ok

    def updateTuningParam(self, key: str, value: Any) -> Dict[str, Any]:
        """Updates one MotionTuningConfig field (scalar or protection toggle) and saves active preset."""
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
        intLimits = {
            "runningIntervalUs":            (1000, 10000),
            "transitIntervalUs":            (1200, 10000),
            "oscillationReversalThreshold": (2, 8),
            "pogoReversalThreshold":        (2, 8),
        }
        floatLimits = {
            "masterIntensity":      (0.0, 2.5),
            "smoothingAlpha":       (0.05, 1.0),
            "pitchIntensity":       (0.0, 2.5),
            "rollIntensity":        (0.0, 2.5),
            "surgeIntensity":       (0.0, 2.5),
            "swayIntensity":        (0.0, 2.5),
            "heaveIntensity":       (0.0, 2.5),
            "yawIntensity":         (0.0, 2.5),
            "brakePitchDegPerG":    (0.0, 25.0),
            "accelPitchDegPerG":    (0.0, 25.0),
            "longitudinalSurgeCmG": (0.0, 15.0),
            "brakeDiveHeaveCmPerG": (0.0, 10.0),
            "cornerRollDegPerG":    (0.0, 25.0),
            "lateralSwayCmPerG":    (0.0, 15.0),
            "verticalHeaveCmPerG":  (0.0, 15.0),
            "yawDegPerRadSec":      (0.0, 25.0),
            "oscillationDampingPct":(0.15, 1.0),
            "oscillationWindowSec": (0.8, 4.0),
            "pogoDampingPct":       (0.15, 1.0),
            "maxAngularSlewRadPerSec": (0.8, 8.0),
            "washoutDecayHz":       (0.05, 1.5),
            "roadTextureGain":      (0.0, 1.5),
            "rpmVibrationGain":     (0.0, 1.0),
            "speedScalingGain":     (0.0, 1.0),
        }
        with self._lock:
            if key in boolFields:
                setattr(self._profileMgr.tuning, key, bool(value))
                self._profileMgr.saveCurrentToActivePreset()
            elif key in intLimits:
                minV, maxV = intLimits[key]
                clamped = max(minV, min(maxV, int(round(float(value)))))
                setattr(self._profileMgr.tuning, key, clamped)
                if key == "runningIntervalUs":
                    self._profileMgr.hardware.runningIntervalUs = clamped
                    self._serial.applyHardwareConfig(self._profileMgr.hardware)
                elif key == "transitIntervalUs":
                    self._profileMgr.hardware.transitIntervalUs = clamped
                    self._serial.applyHardwareConfig(self._profileMgr.hardware)
                self._profileMgr.saveCurrentToActivePreset()
            elif key in floatLimits:
                minV, maxV = floatLimits[key]
                clamped = round(max(minV, min(maxV, float(value))), 3)
                setattr(self._profileMgr.tuning, key, clamped)
                self._profileMgr.saveCurrentToActivePreset()
            return self._profileMgr.tuning.toDict()

    def setAxisDirection(self, directionKey: str, inverted: bool) -> Dict[str, Any]:
        """Flips axis sign (+1.0 normal or -1.0 inverted) and saves active preset."""
        validDirs = {
            "surgeDirection",
            "swayDirection",
            "heaveDirection",
            "rollDirection",
            "pitchDirection",
            "yawDirection",
        }
        with self._lock:
            if directionKey in validDirs:
                setattr(self._profileMgr.tuning, directionKey, -1.0 if inverted else 1.0)
                self._profileMgr.saveCurrentToActivePreset()
            return self._profileMgr.tuning.toDict()

    def saveCurrentPreset(self) -> str:
        """Persists live tuning values into the currently active preset."""
        with self._lock:
            self._profileMgr.saveCurrentToActivePreset()
            self._serial.appendLog(f"PROFIL: Preset '{self._profileMgr.activePreset}' gespeichert.")
            return self._profileMgr.activePreset

    def saveAsNewPreset(self, presetName: str) -> bool:
        """Creates or overwrites a custom named preset from current tuning values."""
        with self._lock:
            ok = self._profileMgr.saveCustomPreset(presetName)
            if ok:
                self._serial.appendLog(f"PROFIL: Neues Preset '{presetName.strip()}' angelegt.")
            return ok

    def deleteCustomPreset(self, presetName: str) -> bool:
        """Deletes a user-created preset while protecting built-in factory presets."""
        with self._lock:
            return self._profileMgr.deleteCustomPreset(presetName)

    def resetPresetToFactory(self) -> Dict[str, Any]:
        """Restores factory defaults on the active preset."""
        with self._lock:
            self._profileMgr.resetPresetToFactory()
            self._serial.appendLog(f"PROFIL: Preset '{self._profileMgr.activePreset}' auf Werkswerte zurückgesetzt.")
            return self._profileMgr.tuning.toDict()

    def exportConfigDict(self) -> Dict[str, Any]:
        """Returns the full simulator_config.json payload for backup/download."""
        with self._lock:
            return copy.deepcopy(self._profileMgr.toFullDict())

    def importConfigDict(self, data: Dict[str, Any]) -> Dict[str, Any]:
        """Imports a JSON configuration dictionary and pushes updated hardware timings."""
        with self._lock:
            self._profileMgr.fromFullDict(data)
            self._profileMgr.saveConfig()
            self._serial.applyHardwareConfig(self._profileMgr.hardware)
            self._serial.appendLog("PROFIL: Konfiguration aus JSON importiert.")
            return self.getStudioSnapshot()

    # =========================================================================
    # MANUAL 6DOF POSE, MANEUVERS, SINE GENERATOR & SINGLE-MOTOR CONTROL
    # =========================================================================

    def _transmitPoseLocked(self, pose: PlatformPose) -> List[float]:
        """Clamps a 6DoF pose to workspace limits, computes IK, and sends servo angles."""
        clamped = PlatformPose(
            surgeCm=max(-MAX_SURGE_CM, min(MAX_SURGE_CM, float(pose.surgeCm))),
            swayCm=max(-MAX_SWAY_CM, min(MAX_SWAY_CM, float(pose.swayCm))),
            heaveCm=max(-MAX_HEAVE_CM, min(MAX_HEAVE_CM, float(pose.heaveCm))),
            rollDeg=max(-MAX_ROLL_DEG, min(MAX_ROLL_DEG, float(pose.rollDeg))),
            pitchDeg=max(-MAX_PITCH_DEG, min(MAX_PITCH_DEG, float(pose.pitchDeg))),
            yawDeg=max(-MAX_YAW_DEG, min(MAX_YAW_DEG, float(pose.yawDeg))),
        )
        self._currentPose = clamped
        angles = self._kinematics.calculateServoAnglesRad(clamped)
        self._serial.sendAnglesRad(angles)
        return angles

    def setManualPose(
        self,
        surgeCm: float = 0.0,
        swayCm: float = 0.0,
        heaveCm: float = 0.0,
        rollDeg: float = 0.0,
        pitchDeg: float = 0.0,
        yawDeg: float = 0.0,
    ) -> Dict[str, Any]:
        """Sets manual 6DoF sliders and transmits IK motor angles when F1 UDP is stopped."""
        with self._lock:
            pose = PlatformPose(
                surgeCm=surgeCm,
                swayCm=swayCm,
                heaveCm=heaveCm,
                rollDeg=rollDeg,
                pitchDeg=pitchDeg,
                yawDeg=yawDeg,
            )
            self._currentPose = PlatformPose(
                surgeCm=max(-MAX_SURGE_CM, min(MAX_SURGE_CM, float(surgeCm))),
                swayCm=max(-MAX_SWAY_CM, min(MAX_SWAY_CM, float(swayCm))),
                heaveCm=max(-MAX_HEAVE_CM, min(MAX_HEAVE_CM, float(heaveCm))),
                rollDeg=max(-MAX_ROLL_DEG, min(MAX_ROLL_DEG, float(rollDeg))),
                pitchDeg=max(-MAX_PITCH_DEG, min(MAX_PITCH_DEG, float(pitchDeg))),
                yawDeg=max(-MAX_YAW_DEG, min(MAX_YAW_DEG, float(yawDeg))),
            )
            if not self._f1Module.isRunning:
                self._transmitPoseLocked(pose)
            return self.getStudioSnapshot()

    def resetManualPoseToZero(self) -> Dict[str, Any]:
        """Centers all 6 manual DoF axes to 0 and sends neutral kinematics."""
        with self._lock:
            if self._sineActive:
                self._sineActive = False
            return self.setManualPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def runManeuver(self, maneuverId: str) -> Dict[str, Any]:
        """Applies one of the 8 predefined physical platform maneuver tests."""
        with self._lock:
            if self._sineActive:
                self._sineActive = False

            maneuverMap = {
                "full_brake":  dict(surgeCm=6.0, pitchDeg=15.0, heaveCm=-2.0),
                "launch_accel": dict(surgeCm=-6.0, pitchDeg=-13.0, heaveCm=1.5),
                "turn_left":   dict(swayCm=-5.5, rollDeg=14.0),
                "turn_right":  dict(swayCm=5.5, rollDeg=-14.0),
                "bump_up":     dict(heaveCm=6.0),
                "dip_down":    dict(heaveCm=-6.0),
            }
            if maneuverId == "neutral_pos":
                return self.sendUniformAngleRad(self._profileMgr.hardware.normalPositionRad)
            if maneuverId == "entry_base":
                return self.sendUniformAngleRad(self._profileMgr.hardware.basePositionRad)

            params = maneuverMap.get(maneuverId, {})
            return self.setManualPose(**params)

    def sendUniformAngleRad(self, angleRad: float) -> Dict[str, Any]:
        """Sends an identical radian angle to all 6 servos directly."""
        with self._lock:
            self._sineActive = False
            clamped = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(angleRad)))
            self._singleMotorAnglesRad = [clamped] * 6
            if not self._f1Module.isRunning:
                self._serial.sendAnglesRad([clamped] * 6)
            return self.getStudioSnapshot()

    def sendUniformAngleDeg(self, angleDeg: float) -> Dict[str, Any]:
        """Converts degrees to radians and transmits to all 6 servos."""
        return self.sendUniformAngleRad(math.radians(float(angleDeg)))

    def configureSineGenerator(
        self,
        axis: Optional[str] = None,
        freqHz: Optional[float] = None,
        amp: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Updates sine-wave test axis, frequency (Hz), and amplitude without stopping."""
        validAxes = {"heaveCm", "pitchDeg", "rollDeg", "surgeCm", "swayCm", "yawDeg"}
        with self._lock:
            if axis in validAxes:
                self._sineAxis = axis
            if freqHz is not None:
                self._sineFreqHz = max(0.05, min(5.0, float(freqHz)))
            if amp is not None:
                self._sineAmp = max(0.0, min(18.0, float(amp)))
            return {
                "active": self._sineActive,
                "axis": self._sineAxis,
                "freqHz": self._sineFreqHz,
                "amp": self._sineAmp,
            }

    def toggleSineGenerator(
        self,
        enabled: Optional[bool] = None,
        axis: Optional[str] = None,
        freqHz: Optional[float] = None,
        amp: Optional[float] = None,
    ) -> bool:
        """Starts or stops the continuous sine wave generator (automatically stops on F1 conflict)."""
        with self._lock:
            self.configureSineGenerator(axis=axis, freqHz=freqHz, amp=amp)
            target = (not self._sineActive) if enabled is None else bool(enabled)
            if not target:
                self._sineActive = False
                if not self._f1Module.isRunning:
                    self._transmitPoseLocked(PlatformPose())
                return False

            if self._f1Module.isRunning:
                self._lastTelemetryError = "Bitte zuerst F1 24 Telemetrie stoppen bevor der Sinus-Test startet."
                self._sineActive = False
                return False

            self._sineActive    = True
            self._sineStartTime = time.time()
            self._lastTelemetryError = ""
            return True

    def stepSineGenerator(self, nowTs: Optional[float] = None) -> None:
        """Advances the sine generator one step when active and transmits angles."""
        with self._lock:
            if not self._sineActive or self._f1Module.isRunning:
                return
            now     = nowTs if nowTs is not None else time.time()
            elapsed = max(0.0, now - self._sineStartTime)
            value   = self._sineAmp * math.sin(2.0 * math.pi * self._sineFreqHz * elapsed)

            poseKwargs = {
                "surgeCm": 0.0,
                "swayCm": 0.0,
                "heaveCm": 0.0,
                "rollDeg": 0.0,
                "pitchDeg": 0.0,
                "yawDeg": 0.0,
            }
            poseKwargs[self._sineAxis] = round(value, 3)
            self._transmitPoseLocked(PlatformPose(**poseKwargs))

    def setSingleMotorAngle(self, motorIdx: int, angleRad: float) -> List[float]:
        """Updates one motor's angle in rad (0..5) and transmits all 6 single-motor targets."""
        with self._lock:
            idx = max(0, min(5, int(motorIdx)))
            clamped = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(angleRad)))
            self._singleMotorAnglesRad[idx] = clamped
            if not self._f1Module.isRunning and not self._sineActive:
                self._serial.sendAnglesRad(list(self._singleMotorAnglesRad))
            return list(self._singleMotorAnglesRad)

    def resetAllSingleMotorsNeutral(self) -> List[float]:
        """Resets all 6 single-motor targets to configured normalPositionRad."""
        with self._lock:
            norm = float(self._profileMgr.hardware.normalPositionRad)
            self._singleMotorAnglesRad = [norm] * 6
            if not self._f1Module.isRunning and not self._sineActive:
                self._serial.sendAnglesRad(list(self._singleMotorAnglesRad))
            return list(self._singleMotorAnglesRad)

    # =========================================================================
    # CSV LOGGING & SERIAL TERMINAL
    # =========================================================================

    def toggleCsvRecording(self, enabled: Optional[bool] = None, customPath: Optional[str] = None) -> Dict[str, Any]:
        """Starts or stops CSV telemetry recording under logs/telemetry_log_*.csv."""
        with self._lock:
            shouldRecord = (not self._serial.isCsvRecording) if enabled is None else bool(enabled)
            if not shouldRecord:
                self._serial.stopCsvLogging()
                return {"active": False, "path": "", "rows": 0}

            targetPath = customPath
            if not targetPath:
                logsDir = os.path.join(os.getcwd(), "logs")
                os.makedirs(logsDir, exist_ok=True)
                targetPath = os.path.join(
                    logsDir,
                    f"telemetry_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
                )
            ok = self._serial.startCsvLogging(targetPath)
            return {
                "active": bool(ok and self._serial.isCsvRecording),
                "path": self._serial.csvFilePath if ok else "",
                "rows": self._serial.csvRowCount,
            }

    def setLogPacketTx(self, enabled: bool) -> bool:
        """Toggles verbose TX angle packet ('A...X') logging in the serial console."""
        self._serial.logPacketTx = bool(enabled)
        return self._serial.logPacketTx

    def sendManualRawCommand(self, command: str) -> str:
        """Appends frame terminator 'X' if needed and sends raw ASCII command to ESP32."""
        cleaned = (command or "").strip()
        if not cleaned:
            return ""
        if not cleaned.endswith("X") and not cleaned.endswith("\n"):
            cleaned += "X"
        self._serial._writeRawPacket(cleaned)
        return cleaned

    def clearSerialTerminal(self) -> None:
        """Clears the serial console ring buffer."""
        self._serial.clearLogs()

    # =========================================================================
    # UNIFIED SNAPSHOT FOR WEB DESKTOP APP & 60 HZ WEBSOCKETS
    # =========================================================================

    def getFastTelemetryFrame(self) -> Dict[str, Any]:
        """Returns lightweight 60 Hz telemetry payload (G-forces, 6DoF pose, angles, sensors)."""
        mod = self._activeTelemetryModule
        if mod.isRunning:
            pose  = mod.lastPose
            gLong = float(mod.lastGLong)
            gLat  = float(mod.lastGLat)
            gVert = float(mod.lastGVert)
        else:
            pose  = self._currentPose
            gLong = 0.0
            gLat  = 0.0
            gVert = 0.0

        hwStatus = self._serial.hardwareStatus
        diag = self._kinematics.getFilterDiagnostics() if hasattr(self._kinematics, "getFilterDiagnostics") else {}
        return {
            "udpRunning": bool(mod.isRunning),
            "udpReceiving": bool(mod.isRunning and mod.isReceivingPackets),
            "udpRateHz": round(float(mod.packetRateHz), 1),
            "udpPort": int(mod.udpPort),
            "filterDiagnostics": diag,
            "gForces": {
                "long": round(gLong, 2),
                "lat": round(gLat, 2),
                "vert": round(gVert, 2),
            },
            "pose": {
                "surgeCm": round(float(pose.surgeCm), 2),
                "swayCm": round(float(pose.swayCm), 2),
                "heaveCm": round(float(pose.heaveCm), 2),
                "rollDeg": round(float(pose.rollDeg), 2),
                "pitchDeg": round(float(pose.pitchDeg), 2),
                "yawDeg": round(float(pose.yawDeg), 2),
            },
            "cmdAnglesRad": [round(float(a), 4) for a in self._serial.lastAnglesRad],
            "actAnglesRad": [round(float(a), 4) for a in hwStatus.actualAnglesRad],
            "sensors": list(hwStatus.sensorStates),
            "lastPacketStr": self._serial.lastPacketStr or "A0.1000,0.1000,0.1000,0.1000,0.1000,0.1000X",
            "espState": {
                "connected": bool(self._serial.isConnected),
                "port": self._serial.port,
                "baudRate": int(self._serial.baudRate),
                "stateId": int(hwStatus.stateId),
                "stateName": hwStatus.stateName,
                "isHomed": bool(hwStatus.isHomed),
                "eStopActive": bool(hwStatus.eStopActive),
            },
            "csv": {
                "active": bool(self._serial.isCsvRecording),
                "rows": int(self._serial.csvRowCount),
                "path": self._serial.csvFilePath,
            },
        }

    def getStudioSnapshot(self) -> Dict[str, Any]:
        """Returns complete Motion Studio configuration + live telemetry + serial logs."""
        frame = self.getFastTelemetryFrame()
        ports = [{"port": p[0], "label": p[1]} for p in self._serial.listAvailablePorts()]
        frame.update(
            {
                "selectedGame": self._profileMgr.selectedGame,
                "availableGames": self._profileMgr.getAvailableGames(),
                "activePreset": self._profileMgr.activePreset,
                "presetNames": self._profileMgr.getPresetNames(),
                "tuning": self._profileMgr.tuning.toDict(),
                "hardware": self._profileMgr.hardware.toDict(),
                "comPorts": ports,
                "sine": {
                    "active": self._sineActive,
                    "axis": self._sineAxis,
                    "freqHz": self._sineFreqHz,
                    "amp": self._sineAmp,
                },
                "singleMotorsRad": [round(float(a), 3) for a in self._singleMotorAnglesRad],
                "logPacketTx": bool(self._serial.logPacketTx),
                "serialLogs": self._serial.getLogLines()[-120:],
                "error": self._lastTelemetryError or self._activeTelemetryModule.lastError,
            }
        )
        return frame
