"""Assetto Corsa / Assetto Corsa Competizione (ACC) Shared-Memory & UDP Telemetry Adapter."""

import json
import math
import socket
import struct
import threading
import time
from collections.abc import Callable

from controller.config import NEUTRAL_ANGLE_RAD
from controller.games.acevo_telemetry import _clampG, _safeFloat, _safeInt
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.games.win32_shm import readWindowsSharedMemory
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient

_TARGET_TICK_SEC = 1.0 / 60.0
_MAX_UDP_DRAIN_PER_TICK = 16


class AccTelemetryModule(IGameTelemetrySource):
    """
    Reads Assetto Corsa / ACC live physics from Windows Shared Memory ('acpmf_physics')
    when available on the local PC, with an additional JSON UDP listener on port 9000.
    """

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = "0.0.0.0",
        udpPort: int = 9000,
        sharedMemName: str = "Local\\acpmf_physics",
        gameName: str = "Assetto Corsa Competizione",
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp = udpIp
        self._udpPort = int(udpPort)
        self._sharedMemName = sharedMemName
        self._gameName = gameName
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._buttonCallbacks: list[Callable[[int], None]] = []

        self.lastGLong: float = 0.0
        self.lastGLat: float = 0.0
        self.lastGVert: float = 0.0
        self.lastYawRate: float = 0.0
        self.lastPose: PlatformPose = PlatformPose()
        self.lastAnglesRad: list[float] = [NEUTRAL_ANGLE_RAD] * 6
        self.packetRateHz: float = 0.0
        self.lastPacketTs: float = 0.0
        self.lastError: str = ""

        self._speedKmh: int = 0
        self._gear: int = 0
        self._throttle: float = 0.0
        self._brake: float = 0.0
        self._engineRpm: int = 0
        self._revLightsPercent: int = 0
        self._currentLapNum: int = 1
        self._currentLapTimeMs: int = 0
        self._lastLapTimeMs: int = 0
        self._bestSessionLapMs: int = 0
        self._lapDistance: float = 0.0
        self._trackLengthMeters: float = 5793.0
        self._worldX: float = 0.0
        self._worldZ: float = 0.0
        self._normPos: float = 0.0
        self._surfaceRumble: float = 0.0
        self._slipAngle: float = 0.0
        self._trackName: str = "Monza – Autodromo Nazionale"
        self._lapInvalid: bool = False
        self._gamePaused: bool = False

    @property
    def name(self) -> str:
        """Returns the module display label."""
        return f"ACC SharedMemory / UDP ({self._udpPort})"

    @property
    def isRunning(self) -> bool:
        """Returns True while the ACC telemetry background loop is active."""
        return self._isRunning

    @property
    def isReceivingPackets(self) -> bool:
        """Returns True if ACC data arrived within the last 1.5 seconds."""
        return self._isRunning and (time.time() - self.lastPacketTs) < 1.5

    @property
    def udpPort(self) -> int:
        """Returns the fallback UDP port."""
        return self._udpPort

    @udpPort.setter
    def udpPort(self, port: int) -> None:
        self._udpPort = int(port)

    def registerButtonCallback(self, callback: Callable[[int], None]) -> None:
        """Registers an optional wheel button listener for interface compatibility."""
        if callback not in self._buttonCallbacks:
            self._buttonCallbacks.append(callback)

    def resetSessionCounters(self) -> None:
        """Resets tracked lap and distance counters for a fresh driver stint."""
        with self._lock:
            self._currentLapTimeMs = 0
            self._lastLapTimeMs = 0
            self._bestSessionLapMs = 0
            self._lapDistance = 0.0
            self._lapInvalid = False

    def startBackground(self, udpPort: int | None = None) -> bool:
        """Launches the non-blocking Shared-Memory + UDP receive loop."""
        if self._isRunning:
            return True
        if udpPort is not None:
            self._udpPort = int(udpPort)
        self.lastError = ""
        self._isRunning = True
        self._thread = threading.Thread(target=self.run, daemon=True, name="HexaDrive-ACC")
        self._thread.start()
        return True

    def stopBackground(self) -> None:
        """Stops the background ACC telemetry thread cleanly."""
        self._isRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self.packetRateHz = 0.0

    def injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None:
        """Processes an ACC JSON UDP payload."""
        try:
            payload = json.loads(packetData.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError, ValueError, TypeError):
            return
        if isinstance(payload, dict):
            self._applyTelemetryDict(payload)

    def _readSharedMemory(self) -> dict | None:
        """Reads Assetto Corsa/ACC shared memory blocks safely without creating mappings."""
        rawPhys = readWindowsSharedMemory(self._sharedMemName, maxBytes=800)
        if not rawPhys or len(rawPhys) < 56:
            return None

        # AC/ACC SPageFilePhysics layout: speedKmh@28, gas@4, brake@8, gear@16, rpms@20, accG[3]@44..56
        gas, brake = struct.unpack_from("<ff", rawPhys, 4)
        gear, rpms = struct.unpack_from("<ii", rawPhys, 16)
        speedKmh = struct.unpack_from("<f", rawPhys, 28)[0]
        gLatRaw, gVertRaw, gLongRaw = struct.unpack_from("<fff", rawPhys, 44)
        if not (
            math.isfinite(speedKmh)
            and math.isfinite(gLatRaw)
            and math.isfinite(gVertRaw)
            and math.isfinite(gLongRaw)
        ):
            return None
        return {
            "speedKmh": max(0, int(speedKmh)),
            "throttle": _safeFloat(gas, 0.0),
            "brake": _safeFloat(brake, 0.0),
            "gear": max(0, int(gear) - 1),
            "rpm": int(rpms),
            "gLong": _clampG(gLongRaw),
            "gLat": _clampG(gLatRaw),
            "gVert": _clampG(gVertRaw - 1.0),
        }

    def _applyTelemetryDict(self, data: dict) -> None:
        """Normalizes ACC physics values, computes Stewart pose, and respects streaming gate."""
        gLong = _clampG(_safeFloat(data.get("gLong", 0.0), 0.0))
        gLat = _clampG(_safeFloat(data.get("gLat", 0.0), 0.0))
        gVert = _clampG(_safeFloat(data.get("gVert", 0.0), 0.0))
        yawRate = _safeFloat(data.get("yawRate", gLat * 0.28), gLat * 0.28)
        speedKmh = max(0, _safeInt(data.get("speedKmh", 0), 0))
        defaultRumble = min(1.0, abs(gVert) / 2.2)
        rumble = max(0.0, min(1.0, _safeFloat(data.get("surfaceRumble", defaultRumble), defaultRumble)))
        revLightsPercent = max(0, min(100, _safeInt(data.get("revLightsPercent", 0), 0)))

        if hasattr(self._kinematics, "updateDynamicContext"):
            self._kinematics.updateDynamicContext(
                speedKmh=speedKmh,
                surfaceRumble=rumble,
                revLightsPercent=revLightsPercent,
            )

        pose = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, yawRateRadSec=yawRate)
        angles = self._kinematics.calculateServoAnglesRad(pose)

        if (
            self.motionStreamingEnabled
            and self._serialClient is not None
            and hasattr(self._serialClient, "sendAnglesRad")
        ):
            self._serialClient.sendAnglesRad(angles)

        with self._lock:
            self.lastPacketTs = time.time()
            self.packetRateHz = 60.0
            self.lastGLong = gLong
            self.lastGLat = gLat
            self.lastGVert = gVert
            self.lastYawRate = yawRate
            self.lastPose = pose
            self.lastAnglesRad = angles
            self._speedKmh = speedKmh
            self._gear = _safeInt(data.get("gear", self._gear), self._gear)
            self._throttle = _safeFloat(data.get("throttle", self._throttle), self._throttle)
            self._brake = _safeFloat(data.get("brake", self._brake), self._brake)
            self._engineRpm = _safeInt(data.get("rpm", self._engineRpm), self._engineRpm)
            self._revLightsPercent = revLightsPercent
            self._worldX = _safeFloat(data.get("worldX", self._worldX), self._worldX)
            self._worldZ = _safeFloat(data.get("worldZ", self._worldZ), self._worldZ)
            self._lapDistance = _safeFloat(data.get("lapDistance", self._lapDistance), self._lapDistance)
            self._currentLapTimeMs = _safeInt(data.get("currentLapTimeMs", self._currentLapTimeMs), self._currentLapTimeMs)
            self._lastLapTimeMs = _safeInt(data.get("lastLapTimeMs", self._lastLapTimeMs), self._lastLapTimeMs)
            self._currentLapNum = _safeInt(data.get("currentLapNum", self._currentLapNum), self._currentLapNum)
            self._lapInvalid = bool(data.get("currentLapInvalid", self._lapInvalid))
            if data.get("trackName"):
                self._trackName = str(data["trackName"])
            self._normPos = max(0.0, min(1.0, self._lapDistance / max(100.0, self._trackLengthMeters)))
            self._surfaceRumble = rumble
            self._slipAngle = _safeFloat(data.get("slipAngle", 0.0), 0.0)

    def run(self) -> None:
        """Polls ACC Shared Memory at 60 Hz and drains queued UDP frames non-blockingly."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.setblocking(False)
        try:
            sock.bind((self._udpIp, self._udpPort))
        except OSError:
            sock.close()
            sock = None

        self._isRunning = True
        try:
            while self._isRunning:
                tickStart = time.perf_counter()
                shm = self._readSharedMemory()
                if shm is not None:
                    self._applyTelemetryDict(shm)
                if sock is not None:
                    for _ in range(_MAX_UDP_DRAIN_PER_TICK):
                        try:
                            chunk, _ = sock.recvfrom(4096)
                        except (BlockingIOError, OSError):
                            break
                        self.injectPacket(chunk)
                remaining = _TARGET_TICK_SEC - (time.perf_counter() - tickStart)
                if remaining > 0.0:
                    time.sleep(remaining)
        finally:
            self._isRunning = False
            if sock is not None:
                sock.close()

    def getSnapshot(self) -> TelemetrySnapshot:
        """Returns a normalized TelemetrySnapshot matching F1TelemetryModule."""
        with self._lock:
            connected = (time.time() - self.lastPacketTs) < 2.0
            return TelemetrySnapshot(
                gameName=self._gameName,
                isConnected=connected,
                packetRateHz=self.packetRateHz if connected else 0.0,
                gLong=self.lastGLong,
                gLat=self.lastGLat,
                gVert=self.lastGVert,
                yawRate=self.lastYawRate,
                currentLapNum=self._currentLapNum,
                lastLapTimeMs=self._lastLapTimeMs,
                currentLapTimeMs=self._currentLapTimeMs,
                bestSessionLapMs=self._bestSessionLapMs,
                lapDistance=self._lapDistance,
                currentLapInvalid=self._lapInvalid,
                gamePaused=self._gamePaused,
                trackName=self._trackName,
                lastUpdateTs=self.lastPacketTs,
                speedKmh=self._speedKmh,
                gear=self._gear,
                throttle=self._throttle,
                brake=self._brake,
                engineRpm=self._engineRpm,
                revLightsPercent=self._revLightsPercent,
                worldX=self._worldX,
                worldZ=self._worldZ,
                normalizedTrackPos=self._normPos,
                trackLengthMeters=self._trackLengthMeters,
                isPointToPointStage=False,
                surfaceRumble=self._surfaceRumble,
                slipAngle=self._slipAngle,
            )
