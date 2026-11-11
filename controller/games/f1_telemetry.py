"""F1 23 / F1 24 UDP Telemetry Module with Intensive Motion-Cueing."""

import math
import socket
import struct
import time
from typing import Optional, Tuple
from controller.config import DEFAULT_F1_UDP_PORT, DEFAULT_UDP_IP
from controller.games.base_game import IGameTelemetrySource
from controller.kinematics import StewartKinematics
from controller.serial_client import EspSerialClient


class F1TelemetryModule(IGameTelemetrySource):
    """
    Receives F1 23 / F1 24 UDP motion packets, applies G-force Tilt-Coordination
    (strong braking pitch, acceleration pitch, cornering roll, curb heave),
    computes the 6 Stewart platform servo angles, and streams them to the ESP32.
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

    @property
    def name(self) -> str:
        """Returns the module display name."""
        return f"F1 23/24 UDP Telemetry ({self._udpIp}:{self._udpPort})"

    def run(self) -> None:
        """Binds the UDP socket and processes incoming F1 motion packets."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.5)

        try:
            sock.bind((self._udpIp, self._udpPort))
            print(f"[OK] {self.name} gestartet.")
            print("Starte F1 und fahre auf die Strecke. Druecke Strg+C zum Beenden.\n")
        except Exception as exc:
            sock.close()
            raise RuntimeError(f"UDP-Socket auf Port {self._udpPort} fehlgeschlagen: {exc}") from exc

        self._isRunning = True
        self._lastTime  = time.time()

        try:
            while self._isRunning:
                try:
                    data, _ = sock.recvfrom(2048)
                except socket.timeout:
                    continue

                motionValues = self._extractPlayerMotion(data)
                if motionValues is None:
                    continue

                self._processMotionFrame(*motionValues)
        except KeyboardInterrupt:
            print("\n\n[INFO] F1-Telemetrie durch Benutzer beendet.")
        finally:
            self.stop()
            sock.close()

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
    ) -> None:
        """Calculates yaw rate, converts G-forces to servo angles, and sends to ESP32."""
        nowTime = time.time()
        dt      = max(0.002, min(0.1, nowTime - self._lastTime))
        self._lastTime = nowTime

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

        if nowTime - self._lastPrint > 0.15:
            print(
                f"G_Long:{gLong:+5.2f}G | G_Lat:{gLat:+5.2f}G | "
                f"Pitch:{pose.pitchDeg:+5.1f}deg | Roll:{pose.rollDeg:+5.1f}deg -> {packetStr}   ",
                end="\r",
            )
            self._lastPrint = nowTime
