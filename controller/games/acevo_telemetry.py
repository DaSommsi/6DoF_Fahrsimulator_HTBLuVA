"""Assetto Corsa EVO Shared-Memory & UDP Telemetry Adapter."""

import json
import math
import socket
import struct
import threading
import time
from collections.abc import Callable

from controller.config import NEUTRAL_ANGLE_RAD
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.games.win32_shm import readWindowsSharedMemory
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient

ACEVO_PHYSICS_SHM = "Local\\acevo_pmf_physics"
ACEVO_GRAPHICS_SHM = "Local\\acevo_pmf_graphics"
ACEVO_STATIC_SHM = "Local\\acevo_pmf_static"

ACEVO_PHYSICS_SIZE = 800
ACEVO_GRAPHICS_MAX_SIZE = 4904
ACEVO_STATIC_SIZE = 256

ACEVO_STATUS_OFF = 0
ACEVO_STATUS_REPLAY = 1
ACEVO_STATUS_LIVE = 2
ACEVO_STATUS_PAUSE = 3

_MAX_G_CLAMP = 4.0
_STATIC_REFRESH_INTERVAL_SEC = 0.5
_STALE_PHYSICS_TIMEOUT_SEC = 1.0
_TARGET_TICK_SEC = 1.0 / 60.0
_MAX_UDP_DRAIN_PER_TICK = 16


def _clampG(value: float) -> float:
    """Clamps a G-force value to the safe HEXADRIVE motion envelope."""
    return max(-_MAX_G_CLAMP, min(_MAX_G_CLAMP, float(value)))


def _safeFloat(value, default: float = 0.0) -> float:
    """Converts a telemetry field to a finite float, returning default on NaN/Inf/bad types."""
    if value is None or isinstance(value, bool):
        return default
    try:
        num = float(value)
    except (TypeError, ValueError):
        return default
    return num if math.isfinite(num) else default


def _safeInt(value, default: int = 0) -> int:
    """Converts a telemetry field to an int, rejecting None, bools, NaN/Inf, and bad types."""
    if value is None or isinstance(value, bool):
        return default
    if isinstance(value, int):
        return value
    try:
        num = float(value)
    except (TypeError, ValueError, OverflowError):
        return default
    return int(num) if math.isfinite(num) else default


def _decodeAsciiField(rawBytes: bytes) -> str:
    """Decodes a null-terminated ASCII shared-memory string field."""
    return rawBytes.split(b"\x00", 1)[0].decode("ascii", errors="ignore").strip()


def _parseBinaryStatic(rawStatic: bytes) -> dict:
    """Extracts track name, configuration, and track length from static shared memory."""
    if len(rawStatic) < 208:
        return {}

    track = _decodeAsciiField(rawStatic[136:169])
    trackCfg = _decodeAsciiField(rawStatic[169:202])
    trackLenM = struct.unpack_from("<f", rawStatic, 204)[0]

    result: dict = {}
    parts = [part for part in (track, trackCfg) if part]
    if parts:
        result["trackName"] = " - ".join(parts)
    if math.isfinite(trackLenM) and 100.0 <= trackLenM <= 100000.0:
        result["trackLengthMeters"] = float(trackLenM)
    return result


class AcEvoTelemetryModule(IGameTelemetrySource):
    """
    Reads Assetto Corsa EVO live physics, session status, and track metadata from
    Windows Shared Memory ('Local\\acevo_pmf_*') with a JSON/binary UDP listener on port 9001.
    """

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = "0.0.0.0",
        udpPort: int = 9001,
        shmReader: Callable[[str, int], bytes | None] | None = None,
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp = udpIp
        self._udpPort = int(udpPort)
        self._shmReader = shmReader if shmReader is not None else readWindowsSharedMemory
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._buttonCallbacks: list[Callable[[int], None]] = []

        self._lastPhysicsPacketId: int | None = None
        self._lastPhysicsChangeTs: float = 0.0
        self._cachedStaticData: dict | None = None
        self._lastStaticReadTs: float | None = None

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
        self._trackLengthMeters: float = 4318.0
        self._worldX: float = 0.0
        self._worldZ: float = 0.0
        self._normPos: float = 0.0
        self._surfaceRumble: float = 0.0
        self._slipAngle: float = 0.0
        self._trackName: str = ""
        self._lapInvalid: bool = False
        self._gamePaused: bool = False

    @property
    def name(self) -> str:
        """Returns the module display label."""
        return f"Assetto Corsa EVO SharedMemory / UDP ({self._udpPort})"

    @property
    def isRunning(self) -> bool:
        """Returns True while the AC EVO telemetry background loop is active."""
        return self._isRunning

    @property
    def isReceivingPackets(self) -> bool:
        """Returns True if AC EVO telemetry arrived within the last 1.5 seconds."""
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
        self._thread = threading.Thread(target=self.run, daemon=True, name="HexaDrive-ACEVO")
        self._thread.start()
        return True

    def stopBackground(self) -> None:
        """Stops the background AC EVO telemetry thread cleanly."""
        self._isRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self.packetRateHz = 0.0

    def _parseBinaryPhysics(self, rawPhys: bytes) -> dict | None:
        """Decodes AC EVO SPageFilePhysics binary layout into normalized HEXADRIVE telemetry."""
        if len(rawPhys) < 56:
            return None

        packetId = struct.unpack_from("<i", rawPhys, 0)[0]
        gas, brake = struct.unpack_from("<ff", rawPhys, 4)
        gear, rpms = struct.unpack_from("<ii", rawPhys, 16)
        steerAngle, speedKmh = struct.unpack_from("<ff", rawPhys, 24)
        gLatRaw, gVertRaw, gLongRaw = struct.unpack_from("<fff", rawPhys, 44)

        if not (
            math.isfinite(speedKmh)
            and math.isfinite(gLatRaw)
            and math.isfinite(gVertRaw)
            and math.isfinite(gLongRaw)
        ):
            return None

        gLong = _clampG(gLongRaw)
        gLat = _clampG(gLatRaw)
        # Subtract 1.0 G Earth gravity before clamping so stationary cars sit at 0.0 G heave.
        gVert = _clampG(gVertRaw - 1.0)

        result: dict = {
            "packetId": int(packetId),
            "_isZeroBuffer": (
                packetId == 0
                and rpms == 0
                and speedKmh == 0.0
                and (gLatRaw, gVertRaw, gLongRaw) == (0.0, 0.0, 0.0)
            ),
            "speedKmh": max(0, int(speedKmh)),
            "throttle": float(gas) if math.isfinite(gas) else 0.0,
            "brake": float(brake) if math.isfinite(brake) else 0.0,
            "gear": max(0, int(gear) - 1),
            "rpm": int(rpms),
            "steerAngle": float(steerAngle) if math.isfinite(steerAngle) else 0.0,
            "gLong": gLong,
            "gLat": gLat,
            "gVert": gVert,
        }

        self._parseExtendedPhysics(rawPhys, rpms, gVert, result)
        return result

    def _parseExtendedPhysics(
        self, rawPhys: bytes, rpms: int, gVert: float, result: dict
    ) -> None:
        """Populates optional extended physics channels when the shared-memory block is full size."""
        if len(rawPhys) >= 308:
            localYawVel = struct.unpack_from("<f", rawPhys, 300)[0]
            if math.isfinite(localYawVel) and localYawVel != 0.0:
                result["yawRate"] = float(localYawVel)

        if len(rawPhys) >= 468:
            pts = struct.unpack_from("<12f", rawPhys, 420)
            xs = pts[0::3]
            zs = pts[2::3]
            if all(math.isfinite(v) for v in xs) and all(math.isfinite(v) for v in zs):
                meanX = sum(xs) / 4.0
                meanZ = sum(zs) / 4.0
                if meanX != 0.0 or meanZ != 0.0:
                    result["worldX"] = float(meanX)
                    result["worldZ"] = float(meanZ)

        if len(rawPhys) >= 592:
            currentMaxRpm = struct.unpack_from("<i", rawPhys, 588)[0]
            if 500 <= currentMaxRpm <= 30000 and rpms > 0:
                result["revLightsPercent"] = max(0, min(100, round((rpms * 100.0) / currentMaxRpm)))

        if len(rawPhys) >= 672:
            slips = struct.unpack_from("<4f", rawPhys, 656)
            finiteSlips = [abs(a) for a in slips if math.isfinite(a)]
            if finiteSlips:
                result["slipAngle"] = sum(finiteSlips) / len(finiteSlips)

        if len(rawPhys) >= 800:
            kerbVib, slipVib, roadVib, _absVib = struct.unpack_from("<4f", rawPhys, 784)
            kerb = kerbVib if math.isfinite(kerbVib) else 0.0
            slip = slipVib if math.isfinite(slipVib) else 0.0
            road = roadVib if math.isfinite(roadVib) else 0.0
            result["surfaceRumble"] = min(
                1.0, max(0.0, kerb, road, slip * 0.5, abs(gVert) / 2.2)
            )

    def _refreshStaticCache(self, now: float) -> None:
        """Refreshes cached static track metadata at most twice per second."""
        if (
            self._lastStaticReadTs is not None
            and (now - self._lastStaticReadTs) < _STATIC_REFRESH_INTERVAL_SEC
        ):
            return

        self._lastStaticReadTs = now
        rawStatic = self._shmReader(ACEVO_STATIC_SHM, ACEVO_STATIC_SIZE)
        if rawStatic is not None:
            parsedStatic = _parseBinaryStatic(rawStatic)
            if parsedStatic:
                self._cachedStaticData = parsedStatic

    def _readSharedMemory(self) -> dict | None:
        """Reads AC EVO physics, graphics status, and cached static metadata safely."""
        now = time.time()
        # Only the 8-byte header (packetId, status) is needed from graphics SHM.
        rawGfx = self._shmReader(ACEVO_GRAPHICS_SHM, 8)
        status: int | None = None
        if rawGfx is not None and len(rawGfx) >= 8:
            _gfxPacketId, status = struct.unpack_from("<ii", rawGfx, 0)
            if status == ACEVO_STATUS_OFF:
                return None

        self._refreshStaticCache(now)

        if status == ACEVO_STATUS_PAUSE:
            paused = {
                "gamePaused": True,
                "gLong": 0.0,
                "gLat": 0.0,
                "gVert": 0.0,
                "yawRate": 0.0,
                "speedKmh": 0,
            }
            if self._cachedStaticData:
                paused.update(self._cachedStaticData)
            return paused

        rawPhys = self._shmReader(ACEVO_PHYSICS_SHM, ACEVO_PHYSICS_SIZE)
        if rawPhys is None:
            return None

        phys = self._parseBinaryPhysics(rawPhys)
        if phys is None:
            return None

        # Reject zeroed physics buffers even if graphics status already reads LIVE during load.
        if phys.pop("_isZeroBuffer", False):
            return None

        packetId = phys.pop("packetId", 0)
        if self._lastPhysicsPacketId is None or packetId != self._lastPhysicsPacketId:
            self._lastPhysicsPacketId = packetId
            self._lastPhysicsChangeTs = now
        elif status != ACEVO_STATUS_PAUSE and (now - self._lastPhysicsChangeTs) > _STALE_PHYSICS_TIMEOUT_SEC:
            return None

        if self._cachedStaticData:
            phys.update(self._cachedStaticData)

        return phys

    def injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None:
        """Processes an AC EVO JSON UDP payload or raw binary SPageFilePhysics frame."""
        stripped = packetData.lstrip()
        if stripped.startswith(b"{"):
            try:
                payload = json.loads(stripped.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError, TypeError):
                return
            if isinstance(payload, dict):
                self._applyTelemetryDict(payload)
            return

        if len(packetData) >= 56:
            parsed = self._parseBinaryPhysics(packetData)
            if parsed is not None:
                parsed.pop("_isZeroBuffer", None)
                parsed.pop("packetId", None)
                self._applyTelemetryDict(parsed)

    def _applyTelemetryDict(self, data: dict) -> None:
        """Normalizes AC EVO physics values, computes Stewart pose, and respects streaming gate."""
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
            self._gamePaused = bool(data.get("gamePaused", False))
            if data.get("trackName"):
                self._trackName = str(data["trackName"])
            trackLenM = _safeFloat(data.get("trackLengthMeters", 0.0), 0.0)
            if trackLenM > 0.0:
                self._trackLengthMeters = trackLenM
            self._normPos = max(0.0, min(1.0, self._lapDistance / max(100.0, self._trackLengthMeters)))
            self._surfaceRumble = rumble
            self._slipAngle = _safeFloat(data.get("slipAngle", 0.0), 0.0)

    def run(self) -> None:
        """Polls AC EVO Shared Memory at 60 Hz and drains queued UDP frames non-blockingly."""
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
        """Returns a normalized TelemetrySnapshot for Assetto Corsa EVO."""
        with self._lock:
            connected = (time.time() - self.lastPacketTs) < 2.0
            return TelemetrySnapshot(
                gameName="Assetto Corsa EVO",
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
