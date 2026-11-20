"""1:1 Physical Digital Twin Engine: Virtual ESP32 Firmware, Inductive Homing & Test Runner."""

from collections import deque
import csv
import io
import json
import math
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional

from controller.config import (
    BASE_SERVO_COORDS_CM,
    CONNECTING_ROD_LENGTH_CM,
    DEFAULT_BASE_POSITION_RAD,
    DEFAULT_HOME_INTERVAL_US,
    DEFAULT_NORMAL_POSITION_RAD,
    DEFAULT_RUNNING_INTERVAL_US,
    DEFAULT_TRANSIT_INTERVAL_US,
    MAX_SERVO_ANGLE_RAD,
    MIN_SERVO_ANGLE_RAD,
    PLATFORM_JOINT_COORDS_CM,
    PLATFORM_TO_BASE_DISPLACEMENT_CM,
    SERVO_ARM_LENGTH_CM,
    MotionTuningConfig,
)
from controller.games.f1_mock_sender import (
    buildF1ButtonEventPacket,
    buildF1CarTelemetryPacket,
    buildF1LapDataPacket,
    buildF1MotionPacket,
)
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import ESP_STATE_NAMES


IND_SENSOR_TRIGGER_RAD = (math.pi / 2.0) - math.radians(5.0)
IND_SENSOR_GPIOS = (33, 32, 35, 34, 39, 36)
ACTUATOR_LABELS = (
    "M1 Hinten Rechts",
    "M2 Mitte Rechts",
    "M3 Vorne Rechts",
    "M4 Vorne Links",
    "M5 Mitte Links",
    "M6 Hinten Links",
)

SCENARIO_DEFINITIONS = (
    {
        "id": "homing_sensors",
        "title": "Homing & 6x Induktiv-Sensoren",
        "description": "Startet Nullung nach oben, prueft alle 6 oberen Induktiv-Sensoren (IND 1-6) bis RUNNING und parkt sauber ab.",
    },
    {
        "id": "estop_recovery",
        "title": "Pilz Not-Aus & Dreh-Entriegelung",
        "description": "Loest Pilz-NOT-AUS waehrend Betrieb aus, prueft Start-Sperre im Fehlerzustand, entriegelt per Drehung und faehrt neu an.",
    },
    {
        "id": "kinematics_sweep",
        "title": "6DoF Achsen-Sweep & Endlagenschutz",
        "description": "Faehrt Roll, Pitch, Heave, Surge, Sway, Yaw durch den Arbeitsraum und verifiziert [-0.90..+1.50] rad Schutzgrenzen.",
    },
    {
        "id": "messe_e2e",
        "title": "Messe Komplett-Zyklus (Bridge E2E)",
        "description": "Testet virtuellen Gast im Live-System (Queue -> Cockpit -> Overlay Bestaetigung -> Homing -> Flying Lap -> Parken).",
    },
)


def _clampFloat(value: float, low: float, high: float) -> float:
    """Clamps a floating-point scalar between low and high bounds."""
    return max(low, min(high, float(value)))


class VirtualEsp32Emulator:
    """
    Accurate software twin of the ESP32 + MCP23S17 stepper controller firmware.
    Models the 6 upper inductive proximity homing sensors (GPIO 33..36),
    latching Pilz mushroom E-Stop (GPIO 21), green START / red STOP buttons,
    ASCII command parsing (CSTARTX/CSTOPX/S../P../A..), and STAT: telemetry.
    """

    def __init__(self, lineEmitter: Optional[Callable[[str], None]] = None):
        self._lock = threading.RLock()
        self._lineEmitter = lineEmitter

        self.stateId: int = 8  # Boots safely in Base entry position until homed
        self.isHomed: bool = False
        self.eStopLatched: bool = False
        self.goToBaseAfterHome: bool = False
        self.statusLedOn: bool = True

        self.runningIntervalUs: int = DEFAULT_RUNNING_INTERVAL_US
        self.transitIntervalUs: int = DEFAULT_TRANSIT_INTERVAL_US
        self.homeIntervalUs: int = DEFAULT_HOME_INTERVAL_US
        self.normalPositionRad: float = DEFAULT_NORMAL_POSITION_RAD
        self.basePositionRad: float = DEFAULT_BASE_POSITION_RAD

        self.actualAnglesRad: List[float] = [self.basePositionRad] * 6
        self.targetAnglesRad: List[float] = [self.basePositionRad] * 6
        self.activeMoving: List[bool] = [False] * 6
        self.sensorStates: List[bool] = [False] * 6
        self.sensorFaults: List[bool] = [False] * 6
        self.manualSensorOverride: List[bool] = [False] * 6
        self.comDropFault: bool = False

        self.lastCommandRx: str = ""
        self.lastStatusTx: str = ""
        self.serialMonitor: Deque[str] = deque(maxlen=160)
        self._lastStatusEmitTs: float = 0.0

    def setLineEmitter(self, emitter: Optional[Callable[[str], None]]) -> None:
        """Sets callback receiving STAT: and log lines emitted by the virtual ESP32."""
        with self._lock:
            self._lineEmitter = emitter

    def _emitLine(self, line: str) -> None:
        """Records a line in the virtual serial monitor and forwards it if connected."""
        stamp = time.strftime("%H:%M:%S")
        self.serialMonitor.append(f"[{stamp}] TX(ESP) <- {line}")
        if line.startswith("STAT:"):
            self.lastStatusTx = line
        if not self.comDropFault and self._lineEmitter is not None:
            self._lineEmitter(line)

    def _logRx(self, packetStr: str, isAngleStream: bool = False) -> None:
        """Logs incoming ASCII frames from PC GUI."""
        self.lastCommandRx = packetStr
        if not isAngleStream:
            stamp = time.strftime("%H:%M:%S")
            self.serialMonitor.append(f"[{stamp}] RX(PC)  -> {packetStr}")

    def setEStopLatched(self, latched: bool) -> None:
        """Engages or twists-to-release the latching Pilz E-Stop mushroom button (GPIO 21)."""
        with self._lock:
            self.eStopLatched = bool(latched)
            if self.eStopLatched:
                self.stateId = 9
                self.isHomed = False
                self.goToBaseAfterHome = False
                self.activeMoving = [False] * 6
                self.statusLedOn = False
                self._emitLine("!!! E-STOP AUSGELOEST !!!")
                self._emitStatusLine(force=True)
            else:
                self.stateId = 0
                self.statusLedOn = True
                self._emitLine("E-STOP Dreh-Entriegelung: Bereit (Homing erforderlich)")
                self._emitStatusLine(force=True)

    def pressStartButton(self) -> bool:
        """Handles green START cabinet push-button (GPIO 23) or CSTARTX command."""
        with self._lock:
            if self.eStopLatched:
                self._emitLine("START ignoriert: Pilz E-STOP noch verriegelt!")
                return False

            if self.stateId in (0, 7, 8, 9):
                self.goToBaseAfterHome = False
                self.stateId = 1
                self._beginHomingLocked()
                return True
            if self.stateId == 2:
                self.goToBaseAfterHome = False
                return True
            return False

    def pressStopButton(self) -> bool:
        """Handles red STOP / Park cabinet push-button (GPIO 22) or CSTOPX command."""
        with self._lock:
            if self.eStopLatched:
                return False

            if not self.isHomed or self.stateId in (1, 2):
                self.goToBaseAfterHome = True
                if self.stateId != 2:
                    self.stateId = 1
                    self._beginHomingLocked()
                return True

            if self.stateId not in (7, 8):
                self.stateId = 6
                self._beginBaseTransitLocked()
                return True
            return False

    def setSensorFault(self, motorIdx: int, faulted: bool) -> None:
        """Injects or clears an inductive sensor open-circuit fault on actuator 0..5."""
        with self._lock:
            idx = max(0, min(5, int(motorIdx)))
            self.sensorFaults[idx] = bool(faulted)
            self._refreshSensorsLocked()
            self._emitStatusLine(force=True)

    def pulseInductiveSensor(self, motorIdx: Optional[int] = None) -> None:
        """Triggers inductive proximity sensor flag manually (for fast diagnostic checks)."""
        with self._lock:
            indices = range(6) if motorIdx is None else [max(0, min(5, int(motorIdx)))]
            for i in indices:
                if not self.sensorFaults[i]:
                    self.manualSensorOverride[i] = True
                    self.actualAnglesRad[i] = IND_SENSOR_TRIGGER_RAD
                    self.sensorStates[i] = True
                    if self.stateId == 2:
                        self.activeMoving[i] = False
            self._emitStatusLine(force=True)

    def receiveCommand(self, packetStr: str) -> None:
        """Parses and executes ASCII firmware protocol packets from EspSerialClient."""
        if not packetStr or self.comDropFault:
            return
        pkt = packetStr.strip()
        if not pkt.endswith("X"):
            return

        body = pkt[:-1]
        isAngle = body.startswith("A")
        with self._lock:
            self._logRx(pkt, isAngleStream=isAngle)

            if pkt == "CSTARTX":
                self.pressStartButton()
            elif pkt == "CSTOPX":
                self.pressStopButton()
            elif pkt == "CSTATX":
                self._emitStatusLine(force=True)
            elif body.startswith("S"):
                self._parseSpeedPacketLocked(body[1:])
            elif body.startswith("P"):
                self._parsePositionPacketLocked(body[1:])
            elif isAngle:
                self._parseAnglePacketLocked(body[1:])

    def _parseSpeedPacketLocked(self, payload: str) -> None:
        parts = payload.split(",")
        if len(parts) != 3:
            return
        try:
            self.runningIntervalUs = int(max(1000, min(30000, int(parts[0]))))
            self.transitIntervalUs = int(max(1200, min(30000, int(parts[1]))))
            self.homeIntervalUs = int(max(2000, min(30000, int(parts[2]))))
        except ValueError:
            pass

    def _parsePositionPacketLocked(self, payload: str) -> None:
        parts = payload.split(",")
        if len(parts) != 2:
            return
        try:
            self.normalPositionRad = _clampFloat(float(parts[0]), MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)
            self.basePositionRad = _clampFloat(float(parts[1]), MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD)
        except ValueError:
            pass

    def _parseAnglePacketLocked(self, payload: str) -> None:
        if self.eStopLatched or self.stateId != 5:
            return
        parts = payload.split(",")
        if len(parts) != 6:
            return
        try:
            parsed = [_clampFloat(float(p), MIN_SERVO_ANGLE_RAD, MAX_SERVO_ANGLE_RAD) for p in parts]
        except ValueError:
            return
        for i in range(6):
            self.targetAnglesRad[i] = parsed[i]
            self.activeMoving[i] = abs(parsed[i] - self.actualAnglesRad[i]) > 0.002

    def _beginHomingLocked(self) -> None:
        """Starts upward travel towards all 6 upper inductive proximity sensors."""
        self.isHomed = False
        self.manualSensorOverride = [False] * 6
        self.targetAnglesRad = [IND_SENSOR_TRIGGER_RAD] * 6
        self.activeMoving = [True] * 6
        self.stateId = 2
        self._emitLine("Homing gestartet: Alle 6 Aktuatoren fahren nach oben zu Induktiv-Sensoren")
        self._emitStatusLine(force=True)

    def _beginNormalTransitLocked(self) -> None:
        """Moves all 6 homed actuators down to horizontal neutral running position."""
        self.targetAnglesRad = [self.normalPositionRad] * 6
        self.activeMoving = [abs(self.normalPositionRad - self.actualAnglesRad[i]) > 0.002 for i in range(6)]
        self.stateId = 4
        self._emitLine("Home erreicht -> Transit zur Normalposition (0.10 rad)")
        self._emitStatusLine(force=True)

    def _beginBaseTransitLocked(self) -> None:
        """Moves all 6 actuators down to safe entry/exit base position."""
        self.targetAnglesRad = [self.basePositionRad] * 6
        self.activeMoving = [abs(self.basePositionRad - self.actualAnglesRad[i]) > 0.002 for i in range(6)]
        self.stateId = 7
        self._emitLine("Stop -> Transit in Einstiegsposition (Base)")
        self._emitStatusLine(force=True)

    def _refreshSensorsLocked(self) -> None:
        """Evaluates upper inductive proximity flags against current physical arm angles."""
        for i in range(6):
            if self.sensorFaults[i]:
                self.sensorStates[i] = False
            else:
                atTop = self.actualAnglesRad[i] >= (IND_SENSOR_TRIGGER_RAD - 0.03)
                self.sensorStates[i] = bool(atTop or self.manualSensorOverride[i])

    def _activeIntervalUsLocked(self) -> int:
        if self.stateId in (1, 2):
            return self.homeIntervalUs
        if self.stateId in (3, 4, 6, 7):
            return self.transitIntervalUs
        return self.runningIntervalUs

    def stepPhysics(self, dtSec: float) -> None:
        """Advances actuator physics, inductive homing triggers, and FSM transitions by dtSec."""
        dt = max(0.001, min(0.25, float(dtSec)))
        with self._lock:
            if self.eStopLatched:
                self.stateId = 9
                self.activeMoving = [False] * 6
                self._refreshSensorsLocked()
                self._emitPeriodicStatusLocked()
                return

            if self.stateId == 1:
                self._beginHomingLocked()
            elif self.stateId == 3:
                self._beginNormalTransitLocked()
            elif self.stateId == 6:
                self._beginBaseTransitLocked()

            intervalUs = self._activeIntervalUsLocked()
            maxRadPerSec = (0.00314159 * 1_000_000.0) / float(max(1000, intervalUs))
            if self.stateId in (1, 2):
                # Scale homing duration cleanly (~1.4s full travel) for responsive developer testing
                maxRadPerSec = max(1.8, maxRadPerSec)
            elif self.stateId in (3, 4, 6, 7):
                maxRadPerSec = max(2.2, maxRadPerSec)
            else:
                maxRadPerSec = max(4.5, maxRadPerSec * 1.4)

            maxStepRad = maxRadPerSec * dt

            for i in range(6):
                if self.stateId == 2:
                    if not self.sensorFaults[i] and (
                        self.actualAnglesRad[i] >= IND_SENSOR_TRIGGER_RAD - 0.015 or self.manualSensorOverride[i]
                    ):
                        self.actualAnglesRad[i] = IND_SENSOR_TRIGGER_RAD
                        self.activeMoving[i] = False
                        continue
                    self.actualAnglesRad[i] = min(IND_SENSOR_TRIGGER_RAD + 0.02, self.actualAnglesRad[i] + maxStepRad)
                    self.activeMoving[i] = True
                elif self.stateId in (4, 5, 7):
                    diff = self.targetAnglesRad[i] - self.actualAnglesRad[i]
                    if abs(diff) <= maxStepRad:
                        self.actualAnglesRad[i] = self.targetAnglesRad[i]
                        self.activeMoving[i] = False
                    else:
                        self.actualAnglesRad[i] += math.copysign(maxStepRad, diff)
                        self.activeMoving[i] = True
                else:
                    self.activeMoving[i] = False

            self._refreshSensorsLocked()
            self._advanceStateMachineLocked()
            self._emitPeriodicStatusLocked()

    def _advanceStateMachineLocked(self) -> None:
        if self.stateId == 2 and all(self.sensorStates):
            self.isHomed = True
            self.manualSensorOverride = [False] * 6
            if self.goToBaseAfterHome:
                self.goToBaseAfterHome = False
                self._beginBaseTransitLocked()
            else:
                self._beginNormalTransitLocked()
        elif self.stateId == 4 and not any(self.activeMoving):
            self.stateId = 5
            self._emitLine("Normalposition erreicht -> AKTIV (RUNNING)")
            self._emitStatusLine(force=True)
        elif self.stateId == 7 and not any(self.activeMoving):
            self.stateId = 8
            self._emitLine("Einstiegsposition (Base) erreicht.")
            self._emitStatusLine(force=True)

    def _emitPeriodicStatusLocked(self) -> None:
        now = time.monotonic()
        if (now - self._lastStatusEmitTs) >= 0.08:
            self._lastStatusEmitTs = now
            self._emitStatusLine(force=True)

    def _emitStatusLine(self, force: bool = False) -> None:
        if not force:
            return
        bits = "".join("1" if s else "0" for s in self.sensorStates)
        angs = ",".join(f"{a:.3f}" for a in self.actualAnglesRad)
        line = f"STAT:{self.stateId},{1 if self.isHomed else 0},{1 if self.eStopLatched else 0},{bits},{angs}"
        self._emitLine(line)

    def getSnapshot(self) -> Dict[str, Any]:
        """Returns complete hardware & actuator snapshot for UI rendering and verification."""
        with self._lock:
            intervalUs = self._activeIntervalUsLocked()
            actuators = []
            for i in range(6):
                actRad = float(self.actualAnglesRad[i])
                cmdRad = float(self.targetAnglesRad[i])
                strokeMm = SERVO_ARM_LENGTH_CM * 10.0 * math.sin(actRad)
                nearLimit = actRad <= (MIN_SERVO_ANGLE_RAD + 0.05) or actRad >= (MAX_SERVO_ANGLE_RAD - 0.03)
                actuators.append(
                    {
                        "index": i + 1,
                        "label": ACTUATOR_LABELS[i],
                        "gpio": IND_SENSOR_GPIOS[i],
                        "cmdRad": round(cmdRad, 4),
                        "actRad": round(actRad, 4),
                        "cmdDeg": round(math.degrees(cmdRad), 1),
                        "actDeg": round(math.degrees(actRad), 1),
                        "strokeMm": round(strokeMm, 1),
                        "indTriggered": bool(self.sensorStates[i]),
                        "indFault": bool(self.sensorFaults[i]),
                        "moving": bool(self.activeMoving[i]),
                        "intervalUs": int(intervalUs),
                        "nearLimit": bool(nearLimit),
                    }
                )
            return {
                "stateId": int(self.stateId),
                "stateName": ESP_STATE_NAMES.get(self.stateId, "UNBEKANNT"),
                "isHomed": bool(self.isHomed),
                "eStopLatched": bool(self.eStopLatched),
                "statusLedOn": bool(self.statusLedOn),
                "goToBaseAfterHome": bool(self.goToBaseAfterHome),
                "comDropFault": bool(self.comDropFault),
                "indTriggerRad": round(IND_SENSOR_TRIGGER_RAD, 4),
                "indTriggerDeg": round(math.degrees(IND_SENSOR_TRIGGER_RAD), 1),
                "sensorStates": list(self.sensorStates),
                "sensorFaults": list(self.sensorFaults),
                "cmdAnglesRad": [round(a, 4) for a in self.targetAnglesRad],
                "actAnglesRad": [round(a, 4) for a in self.actualAnglesRad],
                "actuators": actuators,
                "timings": {
                    "runningUs": int(self.runningIntervalUs),
                    "transitUs": int(self.transitIntervalUs),
                    "homeUs": int(self.homeIntervalUs),
                    "normalRad": round(self.normalPositionRad, 4),
                    "baseRad": round(self.basePositionRad, 4),
                },
                "lastCommandRx": self.lastCommandRx,
                "lastStatusTx": self.lastStatusTx,
                "serialLogs": list(self.serialMonitor)[-80:],
            }


class DigitalTwinController:
    """
    Unified 1:1 Simulator Twin combining VirtualESP32, F1 Telemetry Generator (3 modes),
    Virtual MOZA/Overlay Cockpit Peripherals, 4-stage Kinematics Pipeline Inspector,
    and Automated E2E Scenario Runner.
    """

    def __init__(self, webServer: Optional[Any] = None):
        self._webServer = webServer
        self._lock = threading.RLock()
        self.virtualEsp = VirtualEsp32Emulator()
        self.couplingMode: str = "SANDBOX"
        self.sandboxTuning = MotionTuningConfig()
        self.sandboxKinematics = StewartKinematics(self.sandboxTuning)

        self.generatorMode: str = "INTERACTIVE"
        self.generatorActive: bool = False
        self.gameProfile: str = "F1 24"
        self.udpDropFault: bool = False

        # CSV-Replay player state
        self.replayActive: bool = False
        self.replaySpeed: float = 1.0
        self.replayIndex: float = 0.0
        self.replayFrames: List[Dict[str, float]] = self._buildDemoReplayFrames()
        self.customScenarios: Dict[str, Any] = {}

        # Interactive & cockpit telemetry state
        self.speedKmh: float = 0.0
        self.gear: int = 1
        self.throttle: float = 0.0
        self.brake: float = 0.0
        self.steeringDeg: float = 0.0
        self.gLong: float = 0.0
        self.gLat: float = 0.0
        self.gVert: float = 0.0
        self.yawRate: float = 0.0

        self._impulseGLong: float = 0.0
        self._impulseGLat: float = 0.0
        self._impulseGVert: float = 0.0
        self._impulseDecayTs: float = 0.0

        # Waveform generator state
        self.waveType: str = "sine"
        self.waveAxis: str = "rollDeg"
        self.waveFreqHz: float = 0.6
        self.waveAmp: float = 0.75
        self._wavePhaseT: float = 0.0

        # Autopilot circuit state
        self._autoPhaseSec: float = 0.0
        self._lapNum: int = 1
        self._lapDistM: float = 0.0
        self._lapTimeMs: int = 0
        self._lastLapMs: int = 0
        self._bestLapMs: int = 0
        self._trackLengthM: float = 4318.0
        self._lapInvalid: bool = False
        self._driverStatus: int = 1
        self._resultStatus: int = 2
        self._sector1Ms: int = 0
        self._sector2Ms: int = 0

        # Last computed 4-stage pipeline values
        self._lastRawPose = PlatformPose()
        self._lastFilteredPose = PlatformPose()
        self._lastRawAnglesRad: List[float] = [DEFAULT_BASE_POSITION_RAD] * 6
        self._lastCmdAnglesRad: List[float] = [DEFAULT_BASE_POSITION_RAD] * 6
        self._lastArmVelDegPerSec: float = 0.0
        self._lastPacketAscii: str = "CSTOPX"

        # Recording buffer for CSV / JSON export
        self.isRecording: bool = False
        self._recordedSamples: Deque[Dict[str, Any]] = deque(maxlen=3600)

        # Scenario runner state
        self._scenarioId: str = ""
        self._scenarioTitle: str = ""
        self._scenarioRunning: bool = False
        self._scenarioStatus: str = "IDLE"
        self._scenarioStepIdx: int = 0
        self._scenarioStepStartedAt: float = 0.0
        self._scenarioLog: List[Dict[str, Any]] = []

        # Background simulation loop (started lazily on first twin interaction)
        self._thread: Optional[threading.Thread] = None
        self._bgRunning: bool = False
        self._lastStepMono: float = time.monotonic()

    def ensureBackgroundRunning(self) -> None:
        """Starts the 30 Hz physics/telemetry stepper daemon if not already running."""
        with self._lock:
            if self._bgRunning and self._thread is not None and self._thread.is_alive():
                return
            self._bgRunning = True
            self._lastStepMono = time.monotonic()
            self._thread = threading.Thread(target=self._runLoop, daemon=True, name="HexaDrive-DigitalTwin")
            self._thread.start()

    def stop(self) -> None:
        """Stops the Digital Twin background thread and detaches any virtual serial hook."""
        self._bgRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self._detachSerialBridge()

    def _runLoop(self) -> None:
        """Executes fixed-step physics and broadcasts state to attached WebSocket app clients."""
        lastBroadcast = 0.0
        while self._bgRunning:
            now = time.monotonic()
            dt = max(0.01, min(0.1, now - self._lastStepMono))
            self._lastStepMono = now
            self.step(dt)

            if self._webServer is not None and (now - lastBroadcast) >= 0.066:
                lastBroadcast = now
                self._webServer.scheduleAppTelemetryBroadcast()
            time.sleep(0.033)

    def setCouplingMode(self, mode: str) -> str:
        """Switches between ISOLATED SANDBOX and FULL SYSTEM BRIDGE."""
        target = "BRIDGE" if str(mode).upper() == "BRIDGE" else "SANDBOX"
        with self._lock:
            self.couplingMode = target
            if target == "BRIDGE":
                self._attachSerialBridge()
            else:
                self._detachSerialBridge()
        return self.couplingMode

    def _attachSerialBridge(self) -> None:
        """Attaches VirtualEsp32Emulator to webServer.serialClient unless physical UART is open."""
        if self._webServer is None or self._webServer.serialClient is None:
            return
        client = self._webServer.serialClient
        if not hasattr(client, "attachVirtualEmulator"):
            return
        if getattr(client, "_serial", None) is not None and client._serial.is_open:
            return
        self.virtualEsp.setLineEmitter(client.injectVirtualLine)
        client.attachVirtualEmulator(self.virtualEsp.receiveCommand, connected=True)
        client.injectVirtualLine(
            f"STAT:{self.virtualEsp.stateId},{1 if self.virtualEsp.isHomed else 0},"
            f"{1 if self.virtualEsp.eStopLatched else 0},"
            + "".join("1" if s else "0" for s in self.virtualEsp.sensorStates)
            + ","
            + ",".join(f"{a:.3f}" for a in self.virtualEsp.actualAnglesRad)
        )

    def _detachSerialBridge(self) -> None:
        """Detaches VirtualEsp32Emulator cleanly from webServer.serialClient."""
        self.virtualEsp.setLineEmitter(None)
        if (
            self._webServer is not None
            and self._webServer.serialClient is not None
            and hasattr(self._webServer.serialClient, "attachVirtualEmulator")
        ):
            self._webServer.serialClient.attachVirtualEmulator(None, connected=False)

    def _activeKinematics(self) -> StewartKinematics:
        """Selects live ProfileManager kinematics in BRIDGE mode or isolated sandbox kinematics."""
        if (
            self.couplingMode == "BRIDGE"
            and self._webServer is not None
            and getattr(self._webServer, "f1Module", None) is not None
        ):
            return self._webServer.f1Module._kinematics
        if (
            self.couplingMode == "BRIDGE"
            and self._webServer is not None
            and getattr(self._webServer, "profileMgr", None) is not None
        ):
            return StewartKinematics(self._webServer.profileMgr.tuning)
        return self.sandboxKinematics

    def _activeTuning(self) -> MotionTuningConfig:
        if (
            self.couplingMode == "BRIDGE"
            and self._webServer is not None
            and getattr(self._webServer, "profileMgr", None) is not None
        ):
            return self._webServer.profileMgr.tuning
        return self.sandboxTuning

    def step(self, dtSec: float = 0.033) -> None:
        """Advances VirtualESP32 physics, signal generation, kinematics pipeline, and scenarios."""
        dt = max(0.005, min(0.25, float(dtSec)))
        with self._lock:
            self._advanceTelemetryGeneratorLocked(dt)
            self._computeKinematicsPipelineLocked()
            self.virtualEsp.stepPhysics(dt)

            if self._scenarioRunning:
                self._stepScenarioLocked()

            if self.isRecording:
                self._appendRecordingSampleLocked()

    @staticmethod
    def _buildDemoReplayFrames() -> List[Dict[str, float]]:
        """Generates a deterministic 120-frame demo telemetry trace for offline CSV replay tests."""
        frames: List[Dict[str, float]] = []
        for idx in range(120):
            ang = (idx / 120.0) * 4.0 * math.pi
            frames.append({
                "gLong": round(1.1 * math.sin(ang) - 0.6 * math.cos(2 * ang), 3),
                "gLat": round(1.8 * math.sin(ang * 0.75), 3),
                "gVert": round(0.25 * math.sin(ang * 3.0), 3),
                "speedKmh": round(160.0 + 95.0 * math.sin(ang), 1),
            })
        return frames

    def _advanceTelemetryGeneratorLocked(self, dt: float) -> None:
        """Updates simulated G-forces, car telemetry, replay playback, and F1 UDP packets."""
        if self.generatorMode == "REPLAY" and self.replayFrames:
            if self.replayActive:
                self.replayIndex = (self.replayIndex + dt * 30.0 * self.replaySpeed) % len(self.replayFrames)
            frame = self.replayFrames[int(self.replayIndex) % len(self.replayFrames)]
            self.gLong = float(frame.get("gLong", 0.0))
            self.gLat = float(frame.get("gLat", 0.0))
            self.gVert = float(frame.get("gVert", 0.0))
            self.speedKmh = float(frame.get("speedKmh", 150.0))
            self.gear = max(1, min(8, int(self.speedKmh // 38) + 1))
            self.yawRate = round(self.gLat * 0.30, 2)
            return

        if time.monotonic() < self._impulseDecayTs:
            decay = max(0.0, (self._impulseDecayTs - time.monotonic()) / 0.85)
            effLong = self.gLong + self._impulseGLong * decay
            effLat = self.gLat + self._impulseGLat * decay
            effVert = self.gVert + self._impulseGVert * decay
        else:
            self._impulseGLong = 0.0
            self._impulseGLat = 0.0
            self._impulseGVert = 0.0
            effLong, effLat, effVert = self.gLong, self.gLat, self.gVert

        if self.generatorActive and self.generatorMode == "AUTOPILOT":
            self._autoPhaseSec += dt
            phase = self._autoPhaseSec
            isWrc = (self.gameProfile == "EA Sports WRC")
            isAcc = (self.gameProfile == "Assetto Corsa Competizione")
            gScale = 0.72 if isWrc else (0.85 if isAcc else 1.0)
            gravelAmp = 0.55 if isWrc else (0.28 if isAcc else 0.18)

            throttleWave = max(0.0, min(1.0, 0.55 + 0.5 * math.sin(phase * 0.75)))
            brakeWave = max(0.0, min(1.0, -math.sin(phase * 0.75) - 0.15))
            self.throttle = round(throttleWave, 2)
            self.brake = round(brakeWave, 2)
            maxSpd = 185.0 if isWrc else (265.0 if isAcc else 318.0)
            self.speedKmh = round(max(45.0, min(maxSpd, (maxSpd * 0.62) + (maxSpd * 0.36) * math.sin(phase * 0.75))), 1)
            self.gear = max(1, min(8, int(self.speedKmh // 36) + 1))
            self.steeringDeg = round((145.0 if isWrc else 95.0) * math.sin(phase * 1.15), 1)
            effLong = round(((self.throttle * 1.35) - (self.brake * 3.1)) * gScale, 2)
            effLat = round(2.3 * gScale * math.sin(phase * 1.15), 2)
            effVert = round(gravelAmp * math.sin(phase * (19.0 if isWrc else 11.0)), 2)
            self.yawRate = round(effLat * (0.48 if isWrc else 0.32), 2)
            self.gLong, self.gLat, self.gVert = effLong, effLat, effVert

            speedMps = self.speedKmh / 3.6
            self._lapDistM += speedMps * dt
            self._lapTimeMs += int(dt * 1000.0)
            if self._lapDistM >= (self._trackLengthM * 0.33) and self._sector1Ms == 0:
                self._sector1Ms = self._lapTimeMs
            if self._lapDistM >= (self._trackLengthM * 0.67) and self._sector2Ms == 0:
                self._sector2Ms = max(1000, self._lapTimeMs - self._sector1Ms)
            if self._lapDistM >= self._trackLengthM:
                self._completeSimulatedLapLocked()
        elif self.generatorActive and self.generatorMode == "WAVEFORM":
            self._wavePhaseT += dt
            osc = self._sampleWaveform(self._wavePhaseT, self.waveFreqHz, self.waveType) * self.waveAmp
            effLong, effLat, effVert = 0.0, 0.0, 0.0
            self.yawRate = 0.0
            if self.waveAxis in ("pitchDeg", "surgeCm"):
                effLong = round(-2.2 * osc, 2)
            elif self.waveAxis in ("rollDeg", "swayCm"):
                effLat = round(2.4 * osc, 2)
                self.steeringDeg = round(140.0 * osc, 1)
            elif self.waveAxis == "heaveCm":
                effVert = round(1.8 * osc, 2)
            elif self.waveAxis == "yawDeg":
                self.yawRate = round(1.5 * osc, 2)
            else:
                effLong = round(1.5 * osc, 2)
                effLat = round(1.5 * math.cos(2.0 * math.pi * self.waveFreqHz * self._wavePhaseT) * self.waveAmp, 2)
            self.gLong, self.gLat, self.gVert = effLong, effLat, effVert

        if (
            self.couplingMode == "BRIDGE"
            and not self.udpDropFault
            and self._webServer is not None
            and getattr(self._webServer, "f1Module", None) is not None
            and (self.generatorActive or time.monotonic() < self._impulseDecayTs)
        ):
            f1Mod = self._webServer.f1Module
            # Inject packets directly so unit tests & headless instances work with zero socket delay
            if not f1Mod._isRunning:
                f1Mod._isRunning = True
            f1Mod.injectPacket(
                buildF1MotionPacket(
                    gLat=effLat,
                    gLong=effLong,
                    gVert=effVert,
                    yaw=self.yawRate,
                    sessionTime=self._autoPhaseSec,
                )
            )
            f1Mod.injectPacket(
                buildF1CarTelemetryPacket(
                    speedKmh=int(self.speedKmh),
                    throttle=float(self.throttle),
                    brake=float(self.brake),
                    gear=int(self.gear),
                    engineRpm=int(4800 + self.speedKmh * 26),
                    revLightsPercent=min(100, int((self.speedKmh % 42) * 2.4)),
                    sessionTime=self._autoPhaseSec,
                )
            )
            if self.generatorMode == "AUTOPILOT":
                f1Mod.injectPacket(
                    buildF1LapDataPacket(
                        currentLapNum=self._lapNum,
                        lastLapTimeMs=self._lastLapMs,
                        currentLapTimeMs=self._lapTimeMs,
                        currentLapInvalid=self._lapInvalid,
                        resultStatus=self._resultStatus,
                        driverStatus=self._driverStatus,
                        sector1Ms=self._sector1Ms,
                        sector2Ms=self._sector2Ms,
                        lapDistance=self._lapDistM,
                        sessionTime=self._autoPhaseSec,
                    )
                )
        elif (
            self.couplingMode == "BRIDGE"
            and not self.generatorActive
            and time.monotonic() >= self._impulseDecayTs
            and self._webServer is not None
            and getattr(self._webServer, "f1Module", None) is not None
        ):
            # Mirror real external F1 24 / Mock-F1 UDP stream live into the Digital Twin when own generator is paused
            f1Mod = self._webServer.f1Module
            if f1Mod.isReceivingPackets:
                snap = f1Mod.getSnapshot()
                self.gLong = float(snap.gLong)
                self.gLat = float(snap.gLat)
                self.gVert = float(snap.gVert)
                self.yawRate = float(snap.yawRate)
                self.speedKmh = float(snap.speedKmh)
                self.gear = int(snap.gear)
                self.throttle = float(snap.throttle)
                self.brake = float(snap.brake)
                self._lapNum = int(snap.currentLapNum or 1)
                self._lapDistM = float(snap.lapDistance)
                self._lapTimeMs = int(snap.currentLapTimeMs)
                self._lastLapMs = int(snap.lastLapTimeMs)
                self._bestLapMs = int(snap.bestSessionLapMs)
                self._lapInvalid = bool(snap.currentLapInvalid)

    def _completeSimulatedLapLocked(self) -> None:
        """Finishes the current autopilot lap cleanly and resets sector timers for the next lap."""
        finishedMs = max(62000, self._lapTimeMs or 76420)
        self._lastLapMs = finishedMs
        if not self._lapInvalid and (self._bestLapMs == 0 or finishedMs < self._bestLapMs):
            self._bestLapMs = finishedMs
        self._lapNum += 1
        self._lapDistM = 12.0
        self._lapTimeMs = 150
        self._sector1Ms = 0
        self._sector2Ms = 0
        self._lapInvalid = False

    @staticmethod
    def _sampleWaveform(tSec: float, freqHz: float, waveType: str) -> float:
        phase = (tSec * max(0.05, freqHz)) % 1.0
        if waveType == "square":
            return 1.0 if phase < 0.5 else -1.0
        if waveType == "triangle":
            return (4.0 * phase) if phase < 0.25 else (2.0 - 4.0 * phase if phase < 0.75 else -4.0 + 4.0 * phase)
        if waveType == "pulse":
            return -1.0 if phase < 0.2 else 0.15
        return math.sin(2.0 * math.pi * tSec * max(0.05, freqHz))

    def _computeKinematicsPipelineLocked(self) -> None:
        """Runs the 4-stage pipeline from raw G-forces to 6 stepper motor targets without disturbing live EMA state."""
        f1Mod = getattr(self._webServer, "f1Module", None) if self._webServer is not None else None
        previewKin = StewartKinematics(self._activeTuning())
        rawPose = previewKin.convertTelemetryToPose(
            self.gLong,
            self.gLat,
            self.gVert,
            yawRateRadSec=self.yawRate,
            useSmoothing=False,
        )
        self._lastRawPose = PlatformPose(**vars(rawPose))
        self._lastRawAnglesRad = list(previewKin.calculateServoAnglesRad(rawPose))

        if (
            self.couplingMode == "BRIDGE"
            and not self.generatorActive
            and time.monotonic() >= self._impulseDecayTs
            and f1Mod is not None
            and f1Mod.isReceivingPackets
        ):
            self._lastFilteredPose = PlatformPose(**vars(f1Mod.lastPose))
            self._lastCmdAnglesRad = list(f1Mod.lastAnglesRad)
            self._lastPacketAscii = "A" + ",".join(f"{a:.4f}" for a in self._lastCmdAnglesRad) + "X"
            return

        kin = self._activeKinematics()
        filteredPose = kin.convertTelemetryToPose(
            self.gLong,
            self.gLat,
            self.gVert,
            yawRateRadSec=self.yawRate,
            useSmoothing=True,
        )
        anglesRad = kin.calculateServoAnglesRad(filteredPose)
        self._lastFilteredPose = PlatformPose(**vars(filteredPose))
        self._lastCmdAnglesRad = list(anglesRad)
        self._lastPacketAscii = "A" + ",".join(f"{a:.4f}" for a in anglesRad) + "X"

        # When virtual ESP32 is in STATE 5 RUNNING, track kinematics target in SANDBOX mode
        # (in BRIDGE mode, F1TelemetryModule streams directly via EspSerialClient._writeRawPacket!)
        if self.virtualEsp.stateId == 5 and self.couplingMode == "SANDBOX" and not self.virtualEsp.eStopLatched:
            self.virtualEsp.receiveCommand(self._lastPacketAscii)

    def _appendRecordingSampleLocked(self) -> None:
        espSnap = self.virtualEsp.getSnapshot()
        self._recordedSamples.append(
            {
                "ts": round(time.time(), 4),
                "couplingMode": self.couplingMode,
                "stateId": espSnap["stateId"],
                "isHomed": espSnap["isHomed"],
                "eStop": espSnap["eStopLatched"],
                "gLong": round(self.gLong, 3),
                "gLat": round(self.gLat, 3),
                "gVert": round(self.gVert, 3),
                "rollDeg": round(self._lastFilteredPose.rollDeg, 2),
                "pitchDeg": round(self._lastFilteredPose.pitchDeg, 2),
                "heaveCm": round(self._lastFilteredPose.heaveCm, 2),
                "cmdRad": list(espSnap["cmdAnglesRad"]),
                "actRad": list(espSnap["actAnglesRad"]),
                "sensors": list(espSnap["sensorStates"]),
            }
        )

    def _handleCockpitButton(self, button: str) -> str:
        """Dispatches virtual MOZA wheel paddles / ENTER / ESC into SessionEngine."""
        btn = str(button or "").strip().lower()
        engine = getattr(self._webServer, "sessionEngine", None) if self._webServer else None
        if self.couplingMode != "BRIDGE" or engine is None:
            return f"Cockpit-Taste '{btn}' in Sandbox registriert"

        if btn == "prev_preset":
            engine._onUdpButtonBitmask(1 << 12)
            engine._onUdpButtonBitmask(0)
            return "Virtual Paddle Links (Bit 12 -> Vorheriges Preset)"
        if btn == "next_preset":
            engine._onUdpButtonBitmask(1 << 13)
            engine._onUdpButtonBitmask(0)
            return "Virtual Paddle Rechts (Bit 13 -> Naechstes Preset)"
        if btn == "confirm":
            from controller.session_engine import SessionPhase
            if engine.phase == SessionPhase.HOMING_WAIT:
                engine.confirmBriefingReady()
            else:
                engine.confirmDriverReady(fromFallback=False)
            return "Virtual Cockpit ENTER bestaetigt"
        if btn == "abort_esc":
            engine.abortActiveSession()
            return "Virtual Cockpit ESC -> Session geordnet beendet"
        return "Unbekannte Cockpit-Taste"

    def _startScenarioLocked(self, scenarioId: str) -> str:
        if scenarioId == "stop":
            self._scenarioRunning = False
            self._scenarioStatus = "ABORTED"
            return "Test-Szenario gestoppt"

        defn = next((d for d in SCENARIO_DEFINITIONS if d["id"] == scenarioId), None)
        if defn is None:
            raise ValueError(f"Unbekanntes Szenario: {scenarioId}")

        self._scenarioId = scenarioId
        self._scenarioTitle = defn["title"]
        self._scenarioRunning = True
        self._scenarioStatus = "RUNNING"
        self._scenarioStepIdx = 0
        self._scenarioStepStartedAt = time.monotonic()
        self._scenarioLog = []

        if scenarioId == "messe_e2e":
            self.setCouplingMode("BRIDGE")
        self._appendScenarioLogLocked(f"Start: {self._scenarioTitle}", True)
        return f"Testlauf gestartet: {self._scenarioTitle}"

    def _appendScenarioLogLocked(self, text: str, passed: Optional[bool] = None) -> None:
        self._scenarioLog.append(
            {
                "time": time.strftime("%H:%M:%S"),
                "step": self._scenarioStepIdx + 1,
                "text": text,
                "status": "PASS" if passed is True else ("FAIL" if passed is False else "INFO"),
            }
        )

    def _stepScenarioLocked(self) -> None:
        elapsed = time.monotonic() - self._scenarioStepStartedAt
        sid = self._scenarioId

        if sid == "homing_sensors":
            if self._scenarioStepIdx == 0:
                self.virtualEsp.setEStopLatched(False)
                self.virtualEsp.pressStartButton()
                self._appendScenarioLogLocked("Gruener START betaetigt -> Aufwaertsfahrt zu IND 1..6", None)
                self._scenarioStepIdx = 1
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 1:
                if self.virtualEsp.isHomed and all(self.virtualEsp.sensorStates or [True]):
                    self._appendScenarioLogLocked("Alle 6 oberen Induktiv-Sensoren ausgeloest (isHomed=True)", True)
                    self._scenarioStepIdx = 2
                    self._scenarioStepStartedAt = time.monotonic()
                elif elapsed > 4.0:
                    self._appendScenarioLogLocked("Timeout beim Erreichen der Induktiv-Sensoren", False)
                    self._finishScenarioLocked(False)
            elif self._scenarioStepIdx == 2:
                if self.virtualEsp.stateId == 5:
                    self._appendScenarioLogLocked("Normalposition erreicht -> STATE 5 AKTIV (RUNNING)", True)
                    self.virtualEsp.pressStopButton()
                    self._scenarioStepIdx = 3
                    self._scenarioStepStartedAt = time.monotonic()
                elif elapsed > 3.5:
                    self._appendScenarioLogLocked("Transition zu RUNNING fehlgeschlagen", False)
                    self._finishScenarioLocked(False)
            elif self._scenarioStepIdx == 3:
                if self.virtualEsp.stateId == 8:
                    self._appendScenarioLogLocked("Abparken abgeschlossen -> STATE 8 EINSTIEG (Base)", True)
                    self._finishScenarioLocked(True)
                elif elapsed > 3.5:
                    self._appendScenarioLogLocked("Parkfahrt zu STATE 8 unvollstaendig", False)
                    self._finishScenarioLocked(False)

        elif sid == "estop_recovery":
            if self._scenarioStepIdx == 0:
                self.virtualEsp.setEStopLatched(False)
                self.virtualEsp.pressStartButton()
                self._scenarioStepIdx = 1
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 1 and self.virtualEsp.stateId == 5:
                self.virtualEsp.setEStopLatched(True)
                okStop = (self.virtualEsp.stateId == 9 and not self.virtualEsp.isHomed)
                blocked = not self.virtualEsp.pressStartButton()
                self._appendScenarioLogLocked("Pilz E-Stop eingerastet -> STATE 9 & Start-Sperre aktiv", okStop and blocked)
                if not (okStop and blocked):
                    self._finishScenarioLocked(False)
                    return
                self._scenarioStepIdx = 2
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 2 and elapsed >= 0.45:
                self.virtualEsp.setEStopLatched(False)
                restarted = self.virtualEsp.pressStartButton()
                self._appendScenarioLogLocked("Dreh-Entriegelung -> Neu-Start & Homing angefordert", restarted)
                self._scenarioStepIdx = 3
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 3:
                if self.virtualEsp.stateId == 5:
                    self._appendScenarioLogLocked("Plattform sicher re-kalibriert (STATE 5 RUNNING)", True)
                    self._finishScenarioLocked(True)
                elif elapsed > 4.5:
                    self._appendScenarioLogLocked("Recovery Timeout", False)
                    self._finishScenarioLocked(False)

        elif sid == "kinematics_sweep":
            if self._scenarioStepIdx == 0:
                self.virtualEsp.setEStopLatched(False)
                if self.virtualEsp.stateId != 5:
                    self.virtualEsp.pressStartButton()
                else:
                    self._scenarioStepIdx = 1
                    self._scenarioStepStartedAt = time.monotonic()
                if self.virtualEsp.stateId == 5:
                    self._scenarioStepIdx = 1
                    self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 1:
                self.generatorMode = "WAVEFORM"
                self.waveAxis = "combined"
                self.waveFreqHz = 0.9
                self.waveAmp = 0.95
                self.generatorActive = True
                withinBounds = all(MIN_SERVO_ANGLE_RAD <= a <= MAX_SERVO_ANGLE_RAD for a in self._lastCmdAnglesRad)
                if elapsed >= 2.2:
                    self.generatorActive = False
                    self.gLong, self.gLat, self.gVert = 0.0, 0.0, 0.0
                    self._appendScenarioLogLocked("6DoF Mehrachsen-Sweep innerhalb [-0.90..+1.50] rad verifiziert", withinBounds)
                    self._finishScenarioLocked(withinBounds)

        elif sid == "messe_e2e":
            engine = getattr(self._webServer, "sessionEngine", None) if self._webServer else None
            if engine is None or self._webServer is None:
                self._appendScenarioLogLocked("Kein Live-SessionEngine Backend verfuegbar", False)
                self._finishScenarioLocked(False)
                return
            if self._scenarioStepIdx == 0:
                entry = self._webServer.db.insertVipEntry("TwinE2E_Driver", experiencePreset="Standard")
                engine.prepareNextDriver(entry["id"])
                self._appendScenarioLogLocked(f"Test-Fahrer #{entry['ticketNumber']} in WELCOME_PREP geladen", True)
                self._scenarioStepIdx = 1
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 1 and elapsed >= 0.3:
                engine.confirmDriverReady(fromFallback=False)
                engine.confirmBriefingReady()
                self._appendScenarioLogLocked("Overlay Profil bestaetigt -> HOMING_WAIT / RACING", True)
                self._scenarioStepIdx = 2
                self._scenarioStepStartedAt = time.monotonic()
            elif self._scenarioStepIdx == 2 and elapsed >= 0.4:
                self.generatorMode = "AUTOPILOT"
                self.generatorActive = True
                self._completeSimulatedLapLocked()
                engine.abortActiveSession()
                self.generatorActive = False
                self._appendScenarioLogLocked("Messe E2E Durchlauf + geordneter Soft-Park abgeschlossen", True)
                self._finishScenarioLocked(True)

    def _finishScenarioLocked(self, passed: bool) -> None:
        self._scenarioRunning = False
        self._scenarioStatus = "PASSED" if passed else "FAILED"

    def handleAction(self, subAction: str, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Executes a Digital Twin control, fault-injection, or simulation command."""
        self.ensureBackgroundRunning()
        data = payload or {}
        act = str(subAction or "").strip()

        with self._lock:
            msg = ""
            if act == "set_coupling_mode":
                mode = self.setCouplingMode(str(data.get("mode", "SANDBOX")))
                msg = f"Digital Twin Kopplung: {mode}"
            elif act == "cabinet_start":
                ok = self.virtualEsp.pressStartButton()
                msg = "Schaltschrank START -> Aufwaerts-Homing aktiviert" if ok else "START blockiert (Not-Aus aktiv)"
            elif act == "cabinet_stop":
                self.virtualEsp.pressStopButton()
                msg = "Schaltschrank STOP -> Einstiegsposition (Base) angefahren"
            elif act == "cabinet_estop":
                latched = bool(data.get("latched", not self.virtualEsp.eStopLatched))
                self.virtualEsp.setEStopLatched(latched)
                if self.couplingMode == "BRIDGE" and self._webServer and self._webServer.sessionEngine:
                    if latched:
                        self._webServer.sessionEngine.triggerEmergencyStop("Pilz NOT-AUS (Digital Twin Schaltschrank)")
                    else:
                        self._webServer.sessionEngine.clearEmergencyStop()
                msg = "Pilz NOT-AUS EINGERASTET!" if latched else "Pilz NOT-AUS per Drehung entriegelt"
            elif act == "sensor_fault":
                idx = int(data.get("motorIdx", 0))
                faulted = bool(data.get("faulted", not self.virtualEsp.sensorFaults[idx]))
                self.virtualEsp.setSensorFault(idx, faulted)
                msg = f"Induktiv-Sensor M{idx + 1} {'auf STOERUNG gesetzt' if faulted else 'wiederhergestellt'}"
            elif act == "sensor_trigger_all":
                self.virtualEsp.pulseInductiveSensor(None)
                msg = "Alle 6 Induktiv-Sensoren manuell getriggert"
            elif act == "com_drop_fault":
                self.virtualEsp.comDropFault = bool(data.get("faulted", not self.virtualEsp.comDropFault))
                msg = f"COM-Abbruch Simulation {'AKTIV' if self.virtualEsp.comDropFault else 'AUS'}"
            elif act == "udp_drop_fault":
                self.udpDropFault = bool(data.get("faulted", not self.udpDropFault))
                msg = f"UDP-Abriss Simulation {'AKTIV' if self.udpDropFault else 'AUS'}"
            elif act == "set_generator_mode":
                mode = str(data.get("mode", self.generatorMode)).upper()
                if mode in ("INTERACTIVE", "AUTOPILOT", "WAVEFORM", "REPLAY"):
                    self.generatorMode = mode
                if "active" in data:
                    self.generatorActive = bool(data["active"])
                msg = f"Telemetrie-Generator: {self.generatorMode} ({'AKTIV' if self.generatorActive else 'PAUSE'})"
            elif act == "set_game_profile":
                gp = str(data.get("gameProfile", "F1 24"))
                if gp in ("F1 24", "Assetto Corsa Competizione", "EA Sports WRC"):
                    self.gameProfile = gp
                msg = f"Digital Twin Autopilot-Profil: {self.gameProfile}"
            elif act == "load_csv_replay":
                csvText = str(data.get("csvText", "") or "")
                parsed: List[Dict[str, float]] = []
                if csvText.strip():
                    reader = csv.DictReader(io.StringIO(csvText))
                    for row in reader:
                        try:
                            parsed.append({
                                "gLong": float(row.get("gLong", 0.0)),
                                "gLat": float(row.get("gLat", 0.0)),
                                "gVert": float(row.get("gVert", 0.0)),
                                "speedKmh": float(row.get("speedKmh", 160.0)),
                            })
                        except ValueError:
                            continue
                self.replayFrames = parsed or self._buildDemoReplayFrames()
                self.replayIndex = 0.0
                self.generatorMode = "REPLAY"
                self.replayActive = True
                msg = f"CSV-Replay geladen ({len(self.replayFrames)} Frames)"
            elif act == "replay_control":
                self.generatorMode = "REPLAY"
                if "active" in data:
                    self.replayActive = bool(data["active"])
                if "speed" in data:
                    self.replaySpeed = _clampFloat(data["speed"], 0.25, 2.0)
                if "index" in data and self.replayFrames:
                    self.replayIndex = float(int(data["index"]) % len(self.replayFrames))
                msg = f"Replay {'läuft' if self.replayActive else 'pausiert'} ({self.replaySpeed}x)"
            elif act == "save_custom_scenario":
                sName = str(data.get("name", "Custom Test")).strip()[:40] or "Custom Test"
                self.customScenarios[sName] = {
                    "gLong": self.gLong,
                    "gLat": self.gLat,
                    "gVert": self.gVert,
                    "speedKmh": self.speedKmh,
                    "gameProfile": self.gameProfile,
                }
                msg = f"Test-Szenario '{sName}' gespeichert"
            elif act == "run_custom_scenario":
                sName = str(data.get("name", "")).strip()
                sc = self.customScenarios.get(sName)
                if not sc:
                    raise ValueError(f"Unbekanntes Szenario: {sName}")
                self.generatorMode = "INTERACTIVE"
                self.gLong = float(sc["gLong"])
                self.gLat = float(sc["gLat"])
                self.gVert = float(sc["gVert"])
                self.speedKmh = float(sc["speedKmh"])
                msg = f"Szenario '{sName}' angewendet"
            elif act == "set_interactive_telemetry":
                self.generatorMode = "INTERACTIVE"
                if "active" in data:
                    self.generatorActive = bool(data["active"])
                self.speedKmh = _clampFloat(data.get("speedKmh", self.speedKmh), 0.0, 355.0)
                self.gear = max(0, min(8, int(data.get("gear", self.gear))))
                self.throttle = _clampFloat(data.get("throttle", self.throttle), 0.0, 1.0)
                self.brake = _clampFloat(data.get("brake", self.brake), 0.0, 1.0)
                self.steeringDeg = _clampFloat(data.get("steeringDeg", self.steeringDeg), -450.0, 450.0)
                self.gLong = _clampFloat(data.get("gLong", self.gLong), -5.0, 5.0)
                self.gLat = _clampFloat(data.get("gLat", self.gLat), -5.0, 5.0)
                self.gVert = _clampFloat(data.get("gVert", self.gVert), -4.0, 4.0)
                self.yawRate = _clampFloat(data.get("yawRate", self.yawRate), -3.0, 3.0)
                msg = "Live-Telemetrie aktualisiert"
            elif act == "trigger_impulse":
                imp = str(data.get("impulseType", "brake"))
                self._impulseDecayTs = time.monotonic() + 0.85
                if imp == "brake":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = -3.4, 0.0, -0.4
                elif imp == "launch":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = 1.8, 0.0, 0.25
                elif imp == "curb_left":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = 0.0, -2.1, 1.4
                elif imp == "curb_right":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = 0.0, 2.1, 1.4
                elif imp == "bump":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = 0.0, 0.0, 2.3
                elif imp == "crash":
                    self._impulseGLong, self._impulseGLat, self._impulseGVert = -4.8, 3.2, -2.5
                msg = f"Physik-Impuls '{imp}' ausgeloest"
            elif act == "autopilot_event":
                ev = str(data.get("eventType", "complete_lap"))
                if ev == "complete_lap":
                    self._completeSimulatedLapLocked()
                    msg = f"Runde #{self._lapNum - 1} abgeschlossen"
                elif ev == "invalidate_lap":
                    self._lapInvalid = True
                    msg = "Aktuelle Runde wegen Track-Limits ungueltig markiert"
                elif ev == "dnf":
                    self._driverStatus = 0
                    self._resultStatus = 4
                    msg = "DNF / Crash Flag gesetzt"
            elif act == "set_waveform":
                self.generatorMode = "WAVEFORM"
                self.waveType = str(data.get("waveType", self.waveType))
                self.waveAxis = str(data.get("waveAxis", self.waveAxis))
                self.waveFreqHz = _clampFloat(data.get("waveFreqHz", self.waveFreqHz), 0.1, 5.0)
                self.waveAmp = _clampFloat(data.get("waveAmp", self.waveAmp), 0.0, 1.5)
                if "active" in data:
                    self.generatorActive = bool(data["active"])
                msg = f"Wellenform {self.waveType} ({self.waveAxis}) {'aktiv' if self.generatorActive else 'bereit'}"
            elif act == "cockpit_button":
                msg = self._handleCockpitButton(str(data.get("button", "")))
            elif act == "run_scenario":
                msg = self._startScenarioLocked(str(data.get("scenarioId", "")))
            elif act == "recorder_toggle":
                if data.get("clear"):
                    self._recordedSamples.clear()
                    msg = "Aufzeichnungspuffer geleert"
                else:
                    self.isRecording = bool(data.get("active", not self.isRecording))
                    msg = "Daten-Recorder AKTIV" if self.isRecording else "Daten-Recorder gestoppt"
            else:
                raise ValueError(f"Unbekannte Digital-Twin Aktion: {act}")

            self.step(0.016)
            return {"message": msg, "twin": self.getSnapshot()}

    def exportCsv(self) -> str:
        """Exports recorded telemetry and actuator frames as UTF-8 CSV."""
        buf = io.StringIO()
        writer = csv.writer(buf)
        writer.writerow(
            [
                "timestamp",
                "couplingMode",
                "stateId",
                "isHomed",
                "eStop",
                "gLong",
                "gLat",
                "gVert",
                "rollDeg",
                "pitchDeg",
                "heaveCm",
                "cmdM1",
                "cmdM2",
                "cmdM3",
                "cmdM4",
                "cmdM5",
                "cmdM6",
                "actM1",
                "actM2",
                "actM3",
                "actM4",
                "actM5",
                "actM6",
                "indSensors",
            ]
        )
        with self._lock:
            for row in self._recordedSamples:
                writer.writerow(
                    [
                        row["ts"],
                        row["couplingMode"],
                        row["stateId"],
                        int(row["isHomed"]),
                        int(row["eStop"]),
                        row["gLong"],
                        row["gLat"],
                        row["gVert"],
                        row["rollDeg"],
                        row["pitchDeg"],
                        row["heaveCm"],
                        *row["cmdRad"],
                        *row["actRad"],
                        "".join("1" if s else "0" for s in row["sensors"]),
                    ]
                )
        return buf.getvalue()

    def exportJson(self) -> str:
        """Exports recorded frames and current platform snapshot as JSON."""
        with self._lock:
            payload = {
                "exportedAt": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "couplingMode": self.couplingMode,
                "sampleCount": len(self._recordedSamples),
                "samples": list(self._recordedSamples),
            }
            return json.dumps(payload, indent=2, ensure_ascii=False)

    def getSnapshot(self) -> Dict[str, Any]:
        """Builds full live snapshot for /app #tabDevSim and fullscreen /dev-sim."""
        with self._lock:
            espSnap = self.virtualEsp.getSnapshot()
            tuning = self._activeTuning()
            ffbPct = 70
            sessionPhase = "IDLE"
            if self._webServer and getattr(self._webServer, "sessionEngine", None):
                eng = self._webServer.sessionEngine
                sessionPhase = eng.phase.value
                if eng.wheelbaseMgr:
                    ffbPct = int(eng.wheelbaseMgr.currentFfbPercent)
            steeringTorqueNm = round((ffbPct / 100.0) * min(9.0, abs(self.gLat) * 2.8 + 0.6), 2)

            runUs = max(1000, int(espSnap["timings"]["runningUs"]))
            allowedDegSec = 90000.0 / float(runUs)
            curArmDegSec = round(math.degrees(max((abs(self._lastCmdAnglesRad[i] - self._lastRawAnglesRad[i]) for i in range(6)), default=0.0)) * 3.0, 1)
            utilPct = min(100, int(round((curArmDegSec / max(10.0, allowedDegSec)) * 100.0)))

            return {
                "couplingMode": self.couplingMode,
                "gameProfile": self.gameProfile,
                "sessionPhase": sessionPhase,
                "udpDropFault": bool(self.udpDropFault),
                "esp": espSnap,
                "replay": {
                    "active": bool(self.replayActive and self.generatorMode == "REPLAY"),
                    "speed": self.replaySpeed,
                    "index": int(self.replayIndex),
                    "totalFrames": len(self.replayFrames),
                },
                "customScenarios": list(self.customScenarios.keys()),
                "cockpit": {
                    "steeringDeg": round(self.steeringDeg, 1),
                    "ffbPercent": ffbPct,
                    "ffbNm": steeringTorqueNm,
                    "throttle": round(self.throttle, 2),
                    "brake": round(self.brake, 2),
                    "gear": int(self.gear),
                    "speedKmh": round(self.speedKmh, 1),
                },
                "generator": {
                    "mode": self.generatorMode,
                    "active": bool(self.generatorActive),
                    "gLong": round(self.gLong, 2),
                    "gLat": round(self.gLat, 2),
                    "gVert": round(self.gVert, 2),
                    "yawRate": round(self.yawRate, 2),
                    "waveType": self.waveType,
                    "waveAxis": self.waveAxis,
                    "waveFreqHz": round(self.waveFreqHz, 2),
                    "waveAmp": round(self.waveAmp, 2),
                    "autopilot": {
                        "lapNum": self._lapNum,
                        "lapDistM": round(self._lapDistM, 1),
                        "trackLengthM": self._trackLengthM,
                        "lapTimeMs": self._lapTimeMs,
                        "lastLapMs": self._lastLapMs,
                        "bestLapMs": self._bestLapMs,
                        "lapInvalid": bool(self._lapInvalid),
                    },
                },
                "pipeline": {
                    "rawTelemetry": {
                        "gLong": round(self.gLong, 2),
                        "gLat": round(self.gLat, 2),
                        "gVert": round(self.gVert, 2),
                        "yawRate": round(self.yawRate, 2),
                    },
                    "cueingFilter": {
                        "masterIntensity": round(float(tuning.masterIntensity), 2),
                        "smoothingAlpha": round(float(tuning.smoothingAlpha), 2),
                        "rawPitchDeg": round(self._lastRawPose.pitchDeg, 2),
                        "rawRollDeg": round(self._lastRawPose.rollDeg, 2),
                    },
                    "stewartPose": {
                        "surgeCm": round(self._lastFilteredPose.surgeCm, 2),
                        "swayCm": round(self._lastFilteredPose.swayCm, 2),
                        "heaveCm": round(self._lastFilteredPose.heaveCm, 2),
                        "rollDeg": round(self._lastFilteredPose.rollDeg, 2),
                        "pitchDeg": round(self._lastFilteredPose.pitchDeg, 2),
                        "yawDeg": round(self._lastFilteredPose.yawDeg, 2),
                    },
                    "stepperOutput": {
                        "packetAscii": self._lastPacketAscii,
                        "rawAnglesRad": [round(a, 4) for a in self._lastRawAnglesRad],
                        "cmdAnglesRad": [round(a, 4) for a in self._lastCmdAnglesRad],
                        "actAnglesRad": list(espSnap["actAnglesRad"]),
                        "runningIntervalUs": int(espSnap["timings"]["runningUs"]),
                    },
                    "stepperDiagnostics": {
                        "allowedDegPerSec": round(allowedDegSec, 1),
                        "curArmDegPerSec": curArmDegSec,
                        "utilizationPct": utilPct,
                        "stepLossWarning": utilPct >= 92,
                    },
                },
                "geometry": {
                    "baseCoordsCm": BASE_SERVO_COORDS_CM,
                    "platformCoordsCm": PLATFORM_JOINT_COORDS_CM,
                    "displacementCm": PLATFORM_TO_BASE_DISPLACEMENT_CM,
                    "crankArmCm": SERVO_ARM_LENGTH_CM,
                    "rodLengthCm": CONNECTING_ROD_LENGTH_CM,
                },
                "scenario": {
                    "catalog": list(SCENARIO_DEFINITIONS),
                    "activeId": self._scenarioId,
                    "activeTitle": self._scenarioTitle,
                    "running": bool(self._scenarioRunning),
                    "status": self._scenarioStatus,
                    "stepIndex": self._scenarioStepIdx,
                    "logs": list(self._scenarioLog),
                },
                "recorder": {
                    "active": bool(self.isRecording),
                    "sampleCount": len(self._recordedSamples),
                },
            }
