"""Generic JSON-over-UDP telemetry adapter for external simulators and Simulink."""

import json
import socket
import threading
import time
from typing import Callable, List, Optional

from controller.config import NEUTRAL_ANGLE_RAD
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


class GenericUdpTelemetryModule(IGameTelemetrySource):
    """Receives standardized JSON telemetry datagrams on UDP port 4125."""

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = "0.0.0.0",
        udpPort: int = 4125,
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
        self._snap = TelemetrySnapshot(gameName="Generic UDP JSON")

    @property
    def name(self) -> str:
        """Returns the module display name."""
        return f"Generic UDP JSON ({self._udpPort})"

    @property
    def isRunning(self) -> bool:
        """Returns True if the listener loop is running."""
        return self._isRunning

    @property
    def isReceivingPackets(self) -> bool:
        """Returns True if data arrived within the last 1.5 seconds."""
        return self._isRunning and (time.time() - self.lastPacketTs) < 1.5

    @property
    def udpPort(self) -> int:
        """Returns configured UDP port."""
        return self._udpPort

    @udpPort.setter
    def udpPort(self, port: int) -> None:
        self._udpPort = int(port)

    def registerButtonCallback(self, callback: Callable[[int], None]) -> None:
        """Registers an optional wheel button listener."""
        if callback not in self._buttonCallbacks:
            self._buttonCallbacks.append(callback)

    def resetSessionCounters(self) -> None:
        """Resets tracked lap and distance counters."""
        with self._lock:
            self._snap.currentLapTimeMs = 0
            self._snap.lapDistance = 0.0

    def startBackground(self, udpPort: Optional[int] = None) -> bool:
        """Starts background JSON UDP receive loop."""
        if self._isRunning:
            return True
        if udpPort is not None:
            self._udpPort = int(udpPort)
        self._isRunning = True
        self._thread = threading.Thread(target=self.run, daemon=True, name="HexaDrive-GenericUDP")
        self._thread.start()
        return True

    def stopBackground(self) -> None:
        """Stops the background listener cleanly."""
        self._isRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None:
        """Parses one JSON telemetry packet and streams kinematics if enabled."""
        try:
            data = json.loads(packetData.decode("utf-8"))
        except Exception:
            return

        gLong = float(data.get("gLong", 0.0))
        gLat = float(data.get("gLat", 0.0))
        gVert = float(data.get("gVert", 0.0))
        yawRate = float(data.get("yawRate", 0.0))
        speedKmh = int(data.get("speedKmh", 0))
        rumble = float(data.get("surfaceRumble", 0.0))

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
            self._snap = TelemetrySnapshot(
                gameName="Generic UDP JSON",
                isConnected=True,
                packetRateHz=60.0,
                gLong=gLong,
                gLat=gLat,
                gVert=gVert,
                yawRate=yawRate,
                speedKmh=speedKmh,
                gear=int(data.get("gear", 1)),
                throttle=float(data.get("throttle", 0.0)),
                brake=float(data.get("brake", 0.0)),
                lapDistance=float(data.get("lapDistance", 0.0)),
                currentLapNum=int(data.get("currentLapNum", 1)),
                currentLapTimeMs=int(data.get("currentLapTimeMs", 0)),
                lastLapTimeMs=int(data.get("lastLapTimeMs", 0)),
                worldX=float(data.get("worldX", 0.0)),
                worldZ=float(data.get("worldZ", 0.0)),
                trackLengthMeters=float(data.get("trackLengthMeters", 4318.0)),
                isPointToPointStage=bool(data.get("isPointToPointStage", False)),
                surfaceRumble=rumble,
                slipAngle=float(data.get("slipAngle", 0.0)),
                lastUpdateTs=self.lastPacketTs,
            )

    def run(self) -> None:
        """Runs blocking socket loop until stopped."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.settimeout(0.25)
        try:
            sock.bind((self._udpIp, self._udpPort))
        except OSError as exc:
            self.lastError = f"Generic UDP Port {self._udpPort}: {exc}"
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
        """Returns latest snapshot with connection freshness."""
        with self._lock:
            self._snap.isConnected = (time.time() - self.lastPacketTs) < 2.0
            return self._snap
