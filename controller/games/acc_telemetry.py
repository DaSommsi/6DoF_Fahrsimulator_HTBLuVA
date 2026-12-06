"""Assetto Corsa / Assetto Corsa Competizione (ACC) Shared-Memory & UDP Telemetry Adapter."""

import json
import math
import mmap
import platform
import socket
import struct
import threading
import time
from typing import Callable, List, Optional

from controller.config import NEUTRAL_ANGLE_RAD
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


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
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp = udpIp
        self._udpPort = int(udpPort)
        self._sharedMemName = sharedMemName
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self._buttonCallbacks: List[Callable[[int], None]] = []

        self.lastGLong: float = 0.0
        self.lastGLat: float = 0.0
        self.lastGVert: float = 0.0
        self.lastYawRate: float = 0.0
        self.lastPose: PlatformPose = PlatformPose()
        self.lastAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6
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

    def startBackground(self, udpPort: Optional[int] = None) -> bool:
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
        """Processes an ACC JSON UDP payload or minimal binary test frame."""
        try:
            payload = json.loads(packetData.decode("utf-8"))
        except Exception:
            return
        self._applyTelemetryDict(payload)

    def _readSharedMemoryLocked(self) -> Optional[dict]:
        """Reads Assetto Corsa/ACC shared memory blocks when running on Windows."""
        if platform.system() != "Windows":
            return None
        try:
            physMem = mmap.mmap(-1, 512, self._sharedMemName, access=mmap.ACCESS_READ)
            rawPhys = physMem.read(256)
            physMem.close()
            # AC/ACC SPageFilePhysics layout: speedKmh@28, gas@4, brake@8, gear@16, rpms@20, accG[3]@44..56
            gas, brake = struct.unpack_from("<ff", rawPhys, 4)
            gear, rpms = struct.unpack_from("<ii", rawPhys, 16)
            speedKmh = struct.unpack_from("<f", rawPhys, 28)[0]
            gLat, gVert, gLong = struct.unpack_from("<fff", rawPhys, 44)
            if not math.isfinite(speedKmh):
                return None
            return {
                "speedKmh": max(0, int(speedKmh)),
                "throttle": float(gas),
                "brake": float(brake),
                "gear": max(0, int(gear - 1)),
                "rpm": int(rpms),
                "gLong": float(gLong),
                "gLat": float(gLat),
                "gVert": float(gVert - 1.0),
            }
        except OSError:
            return None

    def _applyTelemetryDict(self, data: dict) -> None:
        """Normalizes ACC physics values, computes Stewart pose, and respects streaming gate."""
        gLong = float(data.get("gLong", 0.0))
        gLat = float(data.get("gLat", 0.0))
        gVert = float(data.get("gVert", 0.0))
        yawRate = float(data.get("yawRate", gLat * 0.28))
        speedKmh = int(data.get("speedKmh", 0))
        rumble = float(data.get("surfaceRumble", min(1.0, abs(gVert) / 2.2)))

        if hasattr(self._kinematics, "updateDynamicContext"):
            self._kinematics.updateDynamicContext(
                speedKmh=speedKmh,
                surfaceRumble=rumble,
                revLightsPercent=int(data.get("revLightsPercent", 0)),
            )

        pose = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, yawRateRadSec=yawRate)
        angles = self._kinematics.calculateServoAnglesRad(pose)

        if self.motionStreamingEnabled and self._serialClient is not None:
            if hasattr(self._serialClient, "sendAnglesRad"):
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
            self._gear = int(data.get("gear", self._gear))
            self._throttle = float(data.get("throttle", self._throttle))
            self._brake = float(data.get("brake", self._brake))
            self._engineRpm = int(data.get("rpm", self._engineRpm))
            self._worldX = float(data.get("worldX", self._worldX))
            self._worldZ = float(data.get("worldZ", self._worldZ))
            self._lapDistance = float(data.get("lapDistance", self._lapDistance))
            self._currentLapTimeMs = int(data.get("currentLapTimeMs", self._currentLapTimeMs))
            self._lastLapTimeMs = int(data.get("lastLapTimeMs", self._lastLapTimeMs))
            self._currentLapNum = int(data.get("currentLapNum", self._currentLapNum))
            self._lapInvalid = bool(data.get("currentLapInvalid", self._lapInvalid))
            if data.get("trackName"):
                self._trackName = str(data["trackName"])
            self._normPos = max(0.0, min(1.0, self._lapDistance / max(100.0, self._trackLengthMeters)))
            self._surfaceRumble = rumble
            self._slipAngle = float(data.get("slipAngle", 0.0))

    def run(self) -> None:
        """Polls ACC Shared Memory at 60 Hz or receives JSON frames on UDP."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.settimeout(0.016)
        try:
            sock.bind((self._udpIp, self._udpPort))
        except OSError:
            sock.close()
            sock = None

        self._isRunning = True
        try:
            while self._isRunning:
                shm = self._readSharedMemoryLocked()
                if shm is not None:
                    self._applyTelemetryDict(shm)
                if sock is not None:
                    try:
                        chunk, _ = sock.recvfrom(4096)
                        self.injectPacket(chunk)
                    except (socket.timeout, OSError):
                        pass
                time.sleep(0.016)
        finally:
            self._isRunning = False
            if sock is not None:
                sock.close()

    def getSnapshot(self) -> TelemetrySnapshot:
        """Returns a normalized TelemetrySnapshot matching F1TelemetryModule."""
        with self._lock:
            connected = (time.time() - self.lastPacketTs) < 2.0
            return TelemetrySnapshot(
                gameName="Assetto Corsa Competizione",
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
                worldX=self._worldX,
                worldZ=self._worldZ,
                normalizedTrackPos=self._normPos,
                trackLengthMeters=self._trackLengthMeters,
                isPointToPointStage=False,
                surfaceRumble=self._surfaceRumble,
                slipAngle=self._slipAngle,
            )
