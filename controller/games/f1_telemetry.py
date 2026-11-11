"""F1 23 / F1 24 UDP Telemetry Module with Intensive Motion-Cueing and GUI Threading."""

import math
import socket
import struct
import threading
import time
from typing import List, Optional, Tuple

from controller.config import DEFAULT_F1_UDP_PORT, DEFAULT_UDP_IP, NEUTRAL_ANGLE_RAD
from controller.games.base_game import IGameTelemetrySource
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


class F1TelemetryModule(IGameTelemetrySource):
    """
    Receives F1 23 / F1 24 UDP motion packets, applies G-force Tilt-Coordination
    (strong braking pitch, acceleration pitch, cornering roll, curb heave),
    computes the 6 Stewart platform servo angles, and streams them to the ESP32.
    Can run either blocking (CLI) or in a background daemon thread (GUI).
    """

    HEADER_FORMAT = "<HBBBBBQfIIBB"
    HEADER_SIZE   = 29
    CAR_DATA_SIZE = 60
    MOTION_OFFSET = 36
    MOTION_FORMAT = "<ffffff"

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = DEFAULT_UDP_IP,
        udpPort: int = DEFAULT_F1_UDP_PORT,
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp     = udpIp
        self._udpPort   = udpPort
        self._lastYaw   = 0.0
        self._lastTime  = time.time()
        self._lastPrint = time.time()
        self._thread: Optional[threading.Thread] = None

        self.lastGLong: float            = 0.0
        self.lastGLat: float             = 0.0
        self.lastGVert: float            = 0.0
        self.lastYawRate: float          = 0.0
        self.lastPose: PlatformPose      = PlatformPose()
        self.lastAnglesRad: List[float]  = [NEUTRAL_ANGLE_RAD] * 6
        self.packetRateHz: float         = 0.0
        self.lastPacketTs: float         = 0.0
        self.lastError: str              = ""

        self._packetCountWindow: int     = 0
        self._rateWindowStartTs: float   = time.time()

    @property
    def name(self) -> str:
        """Returns the module display name."""
        return f"F1 24 UDP Telemetry ({self._udpIp}:{self._udpPort})"

    @property
    def udpPort(self) -> int:
        """Returns the UDP port listened on."""
        return self._udpPort

    @udpPort.setter
    def udpPort(self, port: int) -> None:
        self._udpPort = int(port)

    @property
    def isRunning(self) -> bool:
        """Returns True if the UDP listener loop is active."""
        return self._isRunning

    @property
    def isReceivingPackets(self) -> bool:
        """Returns True if a valid F1 motion packet arrived within the last 1.0 second."""
        return self._isRunning and (time.time() - self.lastPacketTs) < 1.0

    def startBackground(self, udpPort: Optional[int] = None) -> bool:
        """Starts the F1 UDP listener in a non-blocking background thread for the GUI."""
        if self._isRunning:
            return True

        if udpPort is not None:
            self._udpPort = int(udpPort)

        self.lastError = ""
        self._thread = threading.Thread(target=self._runLoop, kwargs={"cliPrint": False}, daemon=True)
        self._thread.start()
        return True

    def stopBackground(self) -> None:
        """Stops the background UDP listener thread and resets telemetry indicators."""
        self._isRunning = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None
        self.packetRateHz = 0.0
        self.lastGLong    = 0.0
        self.lastGLat     = 0.0
        self.lastGVert    = 0.0
        self.lastYawRate  = 0.0

    def run(self) -> None:
        """Binds the UDP socket and processes incoming F1 motion packets in CLI mode."""
        self._runLoop(cliPrint=True)

    def _runLoop(self, cliPrint: bool = False) -> None:
        """Internal UDP socket receive loop shared by CLI and GUI background modes."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.settimeout(0.25)

        try:
            sock.bind((self._udpIp, self._udpPort))
            self._serialClient.appendLog(f"UDP: F1 24 Listener aktiv auf Port {self._udpPort}.")
            if cliPrint:
                print(f"[OK] {self.name} gestartet.")
                print("Starte F1 und fahre auf die Strecke. Druecke Strg+C zum Beenden.\n")
        except Exception as exc:
            self.lastError = f"UDP-Port {self._udpPort} Fehler: {exc}"
            self._serialClient.appendLog(f"ERR: {self.lastError}")
            sock.close()
            self._isRunning = False
            if cliPrint:
                raise RuntimeError(self.lastError) from exc
            return

        self._isRunning          = True
        self._lastTime           = time.time()
        self._rateWindowStartTs  = time.time()
        self._packetCountWindow  = 0

        try:
            while self._isRunning:
                try:
                    data, _ = sock.recvfrom(2048)
                except socket.timeout:
                    if time.time() - self.lastPacketTs > 1.0:
                        self.packetRateHz = 0.0
                    continue
                except OSError:
                    break

                motionValues = self._extractPlayerMotion(data)
                if motionValues is None:
                    continue

                self._processMotionFrame(*motionValues, cliPrint=cliPrint)
        except KeyboardInterrupt:
            if cliPrint:
                print("\n\n[INFO] F1-Telemetrie durch Benutzer beendet.")
        finally:
            self._isRunning   = False
            self.packetRateHz = 0.0
            sock.close()
            self._serialClient.appendLog("UDP: F1 24 Listener gestoppt.")

    def _extractPlayerMotion(
        self, packetData: bytes
    ) -> Optional[Tuple[float, float, float, float, float, float]]:
        """Unpacks gLat, gLong, gVert, yaw, pitch, roll for the player's car."""
        if len(packetData) < self.HEADER_SIZE:
            return None

        header         = struct.unpack_from(self.HEADER_FORMAT, packetData, 0)
        packetId       = header[5]
        playerCarIndex = header[10]

        if packetId != 0:
            return None

        carOffset = self.HEADER_SIZE + (playerCarIndex * self.CAR_DATA_SIZE)
        if len(packetData) < carOffset + self.MOTION_OFFSET + 24:
            return None

        return struct.unpack_from(self.MOTION_FORMAT, packetData, carOffset + self.MOTION_OFFSET)

    def _processMotionFrame(
        self,
        gLat: float,
        gLong: float,
        gVert: float,
        yaw: float,
        pitch: float,
        roll: float,
        cliPrint: bool = False,
    ) -> None:
        """Calculates yaw rate, converts G-forces to servo angles, and sends to ESP32."""
        nowTime = time.time()
        dt      = max(0.002, min(0.1, nowTime - self._lastTime))
        self._lastTime   = nowTime
        self.lastPacketTs = nowTime

        self._packetCountWindow += 1
        elapsedWindow = nowTime - self._rateWindowStartTs
        if elapsedWindow >= 0.5:
            self.packetRateHz       = self._packetCountWindow / elapsedWindow
            self._packetCountWindow = 0
            self._rateWindowStartTs = nowTime

        deltaYaw = yaw - self._lastYaw
        if deltaYaw > math.pi:
            deltaYaw -= 2.0 * math.pi
        elif deltaYaw < -math.pi:
            deltaYaw += 2.0 * math.pi
        self._lastYaw = yaw

        yawRate = max(-4.0, min(4.0, deltaYaw / dt))

        pose      = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, roll, pitch, yawRate)
        anglesRad = self._kinematics.calculateServoAnglesRad(pose)
        packetStr = self._serialClient.sendAnglesRad(anglesRad)

        self.lastGLong     = gLong
        self.lastGLat      = gLat
        self.lastGVert     = gVert
        self.lastYawRate   = yawRate
        self.lastPose      = pose
        self.lastAnglesRad = anglesRad

        if self._serialClient.isCsvRecording:
            self._serialClient.logTelemetrySample(gLong, gLat, gVert, pose, anglesRad)

        if cliPrint and (nowTime - self._lastPrint > 0.15):
            print(
                f"G_Long:{gLong:+5.2f}G | G_Lat:{gLat:+5.2f}G | "
                f"Pitch:{pose.pitchDeg:+5.1f}deg | Roll:{pose.rollDeg:+5.1f}deg -> {packetStr}   ",
                end="\r",
            )
            self._lastPrint = nowTime
