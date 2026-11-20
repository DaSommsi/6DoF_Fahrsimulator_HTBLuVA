"""EA Sports WRC / Dirt Rally Point-to-Point UDP Telemetry Adapter."""

import json
import math
import socket
import struct
import threading
import time
from typing import Callable, List, Optional

from controller.config import NEUTRAL_ANGLE_RAD
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


class WrcTelemetryModule(IGameTelemetrySource):
    """
    Decodes EA Sports WRC / Dirt Rally Codemasters UDP motion telemetry on port 20777
    (with JSON packet support for tests), modeling point-to-point stages and gravel rumble.
    """

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = "0.0.0.0",
        udpPort: int = 20777,
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp = udpIp
        self._udpPort = int(udpPort)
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
        self._gear: int = 1
        self._throttle: float = 0.0
        self._brake: float = 0.0
        self._lapDistance: float = 0.0
        self._stageLengthMeters: float = 6500.0
        self._currentLapTimeMs: int = 0
        self._lastLapTimeMs: int = 0
        self._worldX: float = 0.0
        self._worldZ: float = 0.0
        self._surfaceRumble: float = 0.0
        self._slipAngle: float = 0.0
        self._trackName: str = "Rallye Etappe (Gravel)"

    @property
    def name(self) -> str:
        """Returns the module display name."""
        return f"EA Sports WRC UDP ({self._udpPort})"

    @property
    def isRunning(self) -> bool:
        """Returns True if the WRC UDP loop is active."""
        return self._isRunning

    @property
    def isReceivingPackets(self) -> bool:
        """Returns True when recent WRC UDP packets arrived."""
        return self._isRunning and (time.time() - self.lastPacketTs) < 1.5

    @property
    def udpPort(self) -> int:
        """Returns configured UDP listening port."""
        return self._udpPort

    @udpPort.setter
    def udpPort(self, port: int) -> None:
        self._udpPort = int(port)

    def registerButtonCallback(self, callback: Callable[[int], None]) -> None:
        """Registers an optional wheel button listener."""
        if callback not in self._buttonCallbacks:
            self._buttonCallbacks.append(callback)

    def resetSessionCounters(self) -> None:
        """Resets stage distance and elapsed timer for a new rally run."""
        with self._lock:
            self._lapDistance = 0.0
            self._currentLapTimeMs = 0

    def startBackground(self, udpPort: Optional[int] = None) -> bool:
        """Starts the non-blocking WRC UDP receive thread."""
        if self._isRunning:
            return True
        if udpPort is not None:
            self._udpPort = int(udpPort)
        self.lastError = ""
        self._isRunning = True
        self._thread = threading.Thread(target=self.run, daemon=True, name="HexaDrive-WRC")
        self._thread.start()
        return True

    def stopBackground(self) -> None:
        """Stops the background WRC UDP receive thread cleanly."""
        self._isRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self.packetRateHz = 0.0

    def injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None:
        """Decodes Codemasters 64-float UDP packets or JSON simulation packets."""
        if len(packetData) > 0 and packetData[:1] == b"{":
            try:
                self._applyPayload(json.loads(packetData.decode("utf-8")))
            except Exception:
                pass
            return

        if len(packetData) < 264:
            return
        floats = struct.unpack_from("<66f", packetData, 0)
        elapsedSec = floats[0]
        worldX, _wy, worldZ = floats[4], floats[5], floats[6]
        vx, _vy, vz = floats[7], floats[8], floats[9]
        speedKmh = int(round(math.hypot(vx, vz) * 3.6))
        gLat = max(-4.0, min(4.0, floats[34] if math.isfinite(floats[34]) else 0.0))
        gLong = max(-4.0, min(4.0, floats[35] if math.isfinite(floats[35]) else 0.0))
        gVert = max(-3.5, min(3.5, floats[36] if math.isfinite(floats[36]) else 0.0))
        self._applyPayload(
            {
                "gLong": gLong,
                "gLat": gLat,
                "gVert": gVert,
                "worldX": worldX,
                "worldZ": worldZ,
                "speedKmh": speedKmh,
                "lapDistance": max(0.0, floats[2]),
                "currentLapTimeMs": int(max(0.0, elapsedSec * 1000.0)),
                "throttle": floats[29],
                "brake": floats[31],
                "gear": int(floats[33]),
            }
        )

    def _applyPayload(self, data: dict) -> None:
        gLong = float(data.get("gLong", 0.0))
        gLat = float(data.get("gLat", 0.0))
        gVert = float(data.get("gVert", 0.0))
        yawRate = float(data.get("yawRate", gLat * 0.45))
        speedKmh = int(data.get("speedKmh", 0))
        rumble = float(data.get("surfaceRumble", min(1.0, abs(gVert) * 0.55 + 0.12)))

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
            self._worldX = float(data.get("worldX", self._worldX))
            self._worldZ = float(data.get("worldZ", self._worldZ))
            self._lapDistance = float(data.get("lapDistance", self._lapDistance))
            self._currentLapTimeMs = int(data.get("currentLapTimeMs", self._currentLapTimeMs))
            self._surfaceRumble = rumble
            self._slipAngle = float(data.get("slipAngle", abs(gLat) * 4.5))
            if data.get("trackName"):
                self._trackName = str(data["trackName"])

    def run(self) -> None:
        """Runs the UDP receive loop on port 20777."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.settimeout(0.25)
        try:
            sock.bind((self._udpIp, self._udpPort))
        except OSError as exc:
            self.lastError = f"WRC UDP Port {self._udpPort}: {exc}"
            sock.close()
            self._isRunning = False
            return

        self._isRunning = True
        try:
            while self._isRunning:
                try:
                    data, _ = sock.recvfrom(4096)
                    self.injectPacket(data)
                except socket.timeout:
                    continue
                except OSError:
                    break
        finally:
            self._isRunning = False
            sock.close()

    def getSnapshot(self) -> TelemetrySnapshot:
        """Returns normalized stage telemetry for WRC."""
        with self._lock:
            connected = (time.time() - self.lastPacketTs) < 2.0
            norm = max(0.0, min(1.0, self._lapDistance / max(100.0, self._stageLengthMeters)))
            return TelemetrySnapshot(
                gameName="EA Sports WRC",
                isConnected=connected,
                packetRateHz=self.packetRateHz if connected else 0.0,
                gLong=self.lastGLong,
                gLat=self.lastGLat,
                gVert=self.lastGVert,
                yawRate=self.lastYawRate,
                currentLapNum=1,
                currentLapTimeMs=self._currentLapTimeMs,
                lastLapTimeMs=self._lastLapTimeMs,
                lapDistance=self._lapDistance,
                trackName=self._trackName,
                lastUpdateTs=self.lastPacketTs,
                speedKmh=self._speedKmh,
                gear=self._gear,
                throttle=self._throttle,
                brake=self._brake,
                worldX=self._worldX,
                worldZ=self._worldZ,
                normalizedTrackPos=norm,
                trackLengthMeters=self._stageLengthMeters,
                isPointToPointStage=True,
                surfaceRumble=self._surfaceRumble,
                slipAngle=self._slipAngle,
            )
