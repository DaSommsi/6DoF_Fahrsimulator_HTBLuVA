"""Built-in F1 24 Mock UDP Generator for home testing without launching F1 24."""

import math
import socket
import struct
import threading
import time
from typing import Optional

from controller.config import DEFAULT_F1_UDP_PORT
from controller.games.f1_telemetry import F1TelemetryModule


def buildF1MotionPacket(
    gLat: float,
    gLong: float,
    gVert: float,
    yaw: float = 0.0,
    pitch: float = 0.0,
    roll: float = 0.0,
    sessionTime: float = 0.0,
    playerCarIndex: int = 0,
    packetFormat: int = 2024,
    worldX: float = 0.0,
    worldY: float = 0.0,
    worldZ: float = 0.0,
) -> bytes:
    """Encodes a valid F1 23/24 Motion packet (packetId = 0) with world position and G-forces."""
    buf = bytearray(F1TelemetryModule.HEADER_SIZE + 22 * F1TelemetryModule.MOTION_CAR_SIZE)
    struct.pack_into(
        F1TelemetryModule.HEADER_FORMAT,
        buf,
        0,
        packetFormat, 24, 1, 0, 1, 0, 999999, sessionTime, 1, 1, playerCarIndex, 255,
    )
    carStart = F1TelemetryModule.HEADER_SIZE + (playerCarIndex * F1TelemetryModule.MOTION_CAR_SIZE)
    struct.pack_into("<fff", buf, carStart, float(worldX), float(worldY), float(worldZ))
    offset = carStart + F1TelemetryModule.MOTION_OFFSET
    struct.pack_into(F1TelemetryModule.MOTION_FORMAT, buf, offset, gLat, gLong, gVert, yaw, pitch, roll)
    return bytes(buf)


def buildF1SessionPacket(
    trackId: int = 17,
    gamePaused: bool = False,
    sessionType: int = 15,
    totalLaps: int = 5,
    sessionTime: float = 0.0,
    packetFormat: int = 2024,
) -> bytes:
    """Encodes a valid F1 23/24 Session packet (packetId = 1) with track ID and pause state."""
    buf = bytearray(F1TelemetryModule.HEADER_SIZE + 40)
    struct.pack_into(
        F1TelemetryModule.HEADER_FORMAT,
        buf,
        0,
        packetFormat, 24, 1, 0, 1, 1, 999999, sessionTime, 1, 1, 0, 255,
    )
    struct.pack_into(
        F1TelemetryModule.SESSION_PREFIX_FORMAT,
        buf,
        F1TelemetryModule.HEADER_SIZE,
        0, 32, 24, totalLaps, 4318, sessionType, trackId, 0, 180, 180, 80, 1 if gamePaused else 0,
    )
    return bytes(buf)


def buildF1LapDataPacket(
    currentLapNum: int,
    lastLapTimeMs: int = 0,
    currentLapTimeMs: int = 0,
    currentLapInvalid: bool = False,
    resultStatus: int = 2,
    driverStatus: int = 1,
    pitStatus: int = 0,
    sector1Ms: int = 0,
    sector2Ms: int = 0,
    lapDistance: float = 0.0,
    sessionTime: float = 0.0,
    playerCarIndex: int = 0,
    packetFormat: int = 2024,
) -> bytes:
    """Encodes a valid F1 23/24 LapData packet (packetId = 2) for the player's car."""
    carSize = F1TelemetryModule.LAP_CAR_SIZE_23 if packetFormat == 2023 else F1TelemetryModule.LAP_CAR_SIZE_24
    buf = bytearray(F1TelemetryModule.HEADER_SIZE + 22 * carSize + 2)
    struct.pack_into(
        F1TelemetryModule.HEADER_FORMAT,
        buf,
        0,
        packetFormat, 24, 1, 0, 1, 2, 999999, sessionTime, 1, 1, playerCarIndex, 255,
    )
    carOffset = F1TelemetryModule.HEADER_SIZE + (playerCarIndex * carSize)
    struct.pack_into("<II", buf, carOffset, int(lastLapTimeMs), int(currentLapTimeMs))

    s1Min = int(sector1Ms) // 60000
    s1MsPart = int(sector1Ms) % 60000
    s2Min = int(sector2Ms) // 60000
    s2MsPart = int(sector2Ms) % 60000
    struct.pack_into("<HBHB", buf, carOffset + 8, s1MsPart, s1Min, s2MsPart, s2Min)

    if packetFormat == 2023:
        struct.pack_into("<f", buf, carOffset + 18, float(lapDistance))
        struct.pack_into("<BB", buf, carOffset + 31, int(currentLapNum), int(pitStatus))
        struct.pack_into("<B", buf, carOffset + 35, 1 if currentLapInvalid else 0)
        struct.pack_into("<BB", buf, carOffset + 42, int(driverStatus), int(resultStatus))
    else:
        struct.pack_into("<f", buf, carOffset + 20, float(lapDistance))
        struct.pack_into("<BB", buf, carOffset + 33, int(currentLapNum), int(pitStatus))
        struct.pack_into("<B", buf, carOffset + 37, 1 if currentLapInvalid else 0)
        struct.pack_into("<BB", buf, carOffset + 44, int(driverStatus), int(resultStatus))

    return bytes(buf)


def buildF1ButtonEventPacket(buttonBitmask: int, sessionTime: float = 0.0) -> bytes:
    """Encodes an F1 24 Event packet ('BUTN', packetId = 3) for wheel button testing."""
    buf = bytearray(F1TelemetryModule.HEADER_SIZE + 8)
    struct.pack_into(
        F1TelemetryModule.HEADER_FORMAT,
        buf,
        0,
        2024, 24, 1, 0, 1, 3, 999999, sessionTime, 1, 1, 0, 255,
    )
    buf[F1TelemetryModule.HEADER_SIZE : F1TelemetryModule.HEADER_SIZE + 4] = b"BUTN"
    struct.pack_into("<I", buf, F1TelemetryModule.HEADER_SIZE + 4, int(buttonBitmask))
    return bytes(buf)


def buildF1CarTelemetryPacket(
    speedKmh: int = 240,
    throttle: float = 0.85,
    brake: float = 0.0,
    gear: int = 6,
    engineRpm: int = 11200,
    drs: int = 0,
    revLightsPercent: int = 75,
    revLightsBitmask: int = 0x03FF,
    sessionTime: float = 0.0,
    playerCarIndex: int = 0,
    packetFormat: int = 2024,
) -> bytes:
    """Encodes a valid F1 23/24 CarTelemetry packet (packetId = 6) for cockpit HUD indicators."""
    carSize = F1TelemetryModule.CAR_TELEMETRY_SIZE
    buf = bytearray(F1TelemetryModule.HEADER_SIZE + 22 * carSize + 3)
    struct.pack_into(
        F1TelemetryModule.HEADER_FORMAT,
        buf,
        0,
        packetFormat, 24, 1, 0, 1, 6, 999999, sessionTime, 1, 1, playerCarIndex, 255,
    )
    carOffset = F1TelemetryModule.HEADER_SIZE + (playerCarIndex * carSize)
    struct.pack_into(
        F1TelemetryModule.CAR_TELEMETRY_PREFIX_FMT,
        buf,
        carOffset,
        int(speedKmh),
        float(throttle),
        0.0,
        float(brake),
        0,
        int(gear),
        int(engineRpm),
        int(drs),
        int(revLightsPercent),
        int(revLightsBitmask),
    )
    return bytes(buf)


class F1MockUdpSender:
    """
    Streams realistic 60 Hz F1 24 binary UDP packets over loopback for dry-run
    testing of Motion Cueing, 3D visualizers, and the AutomatedSessionEngine.
    """

    def __init__(
        self,
        targetIp: str = "127.0.0.1",
        targetPort: int = DEFAULT_F1_UDP_PORT,
        lapDurationSec: float = 6.0,
    ):
        self._targetIp       = targetIp
        self._targetPort     = int(targetPort)
        self._lapDurationSec = max(2.0, float(lapDurationSec))
        self._running        = False
        self._thread: Optional[threading.Thread] = None

        self.trackId: int     = 17  # Red Bull Ring – Spielberg
        self.isPaused: bool   = False
        self.forceInvalid: bool = False
        self.forceDnf: bool   = False
        self.currentLapNum: int = 1
        self.lastLapMs: int   = 0

    @property
    def isRunning(self) -> bool:
        """Returns True when the mock race telemetry loop is active."""
        return self._running

    def start(self, targetPort: Optional[int] = None) -> bool:
        """Starts the 60 Hz mock F1 24 UDP packet stream in a daemon thread."""
        if self._running:
            return True
        if targetPort is not None:
            self._targetPort = int(targetPort)

        self.isPaused      = False
        self.forceInvalid  = False
        self.forceDnf      = False
        self.currentLapNum = 1
        self.lastLapMs     = 0

        self._running = True
        self._thread  = threading.Thread(target=self._runLoop, daemon=True)
        self._thread.start()
        return True

    def stop(self) -> None:
        """Stops the mock telemetry stream gracefully."""
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def toggle(self, targetPort: Optional[int] = None) -> bool:
        """Toggles the mock F1 sender on/off and returns the resulting active state."""
        if self._running:
            self.stop()
            return False
        return self.start(targetPort=targetPort)

    def resetSession(self) -> None:
        """Resets lap counters and unpauses as if F1 24 executed a session restart."""
        self.currentLapNum = 1
        self.lastLapMs     = 0
        self.isPaused      = False
        self.forceInvalid  = False
        self.forceDnf      = False

    def _runLoop(self) -> None:
        """Generates smooth braking, cornering, and lap progression telemetry at 60 Hz."""
        sock         = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        startTs      = time.time()
        lapStartTs   = startTs
        yawAccum     = 0.0
        simulatedLapsMs = [78452, 77218, 76890, 77012, 76540]

        try:
            while self._running:
                now        = time.time()
                simTime    = now - startTs
                lapElapsed = now - lapStartTs

                if not self.isPaused and not self.forceDnf and lapElapsed >= self._lapDurationSec:
                    lapIdx = max(0, (self.currentLapNum - 1) % len(simulatedLapsMs))
                    self.lastLapMs     = 0 if self.currentLapNum == 1 else simulatedLapsMs[lapIdx]
                    self.currentLapNum += 1
                    lapStartTs         = now
                    lapElapsed         = 0.0
                    self.forceInvalid  = False

                if self.isPaused or self.forceDnf:
                    gLong = 0.0
                    gLat  = 0.0
                    gVert = 0.0
                    speedKmh = 0
                    throttle = 0.0
                    brake    = 0.0
                    gear     = 0
                    revPct   = 0
                    drsActive = 0
                else:
                    gLong    = 1.45 * math.sin(simTime * 1.4) - 0.55 * math.cos(simTime * 2.8)
                    gLat     = 1.75 * math.sin(simTime * 0.9)
                    gVert    = 0.25 * math.sin(simTime * 7.5)
                    yawAccum = (yawAccum + 0.025 * math.sin(simTime * 0.9)) % (2.0 * math.pi)
                    speedPhase = 0.5 + 0.5 * math.sin(simTime * 1.1)
                    speedKmh   = int(105 + 210 * speedPhase)
                    throttle   = max(0.0, min(1.0, (gLong + 0.4) / 1.8))
                    brake      = max(0.0, min(1.0, (-gLong - 0.15) / 1.4)) if throttle < 0.2 else 0.0
                    gear       = max(2, min(8, 2 + int(speedPhase * 6.4)))
                    revPct     = int(35 + 65 * ((speedPhase * 6.4) % 1.0))
                    drsActive  = 1 if speedKmh > 270 else 0

                lapIdx      = max(0, (self.currentLapNum - 1) % len(simulatedLapsMs))
                targetLapMs = simulatedLapsMs[lapIdx]
                lapFrac     = max(0.0, min(1.0, lapElapsed / self._lapDurationSec))
                lapDistM    = lapFrac * 4318.0
                curLapMs    = 0 if (self.isPaused or self.forceDnf) else max(
                    0,
                    int(lapFrac * targetLapMs + 160.0 * math.sin(simTime * 1.4)),
                )
                s1Ms        = 22410 if lapFrac >= 0.33 else 0
                s2Ms        = 26180 if lapFrac >= 0.66 else 0

                # Parametric closed-circuit 2D track loop resembling Red Bull Ring corners
                theta = lapFrac * 2.0 * math.pi
                wx = 480.0 * math.cos(theta) + 120.0 * math.cos(2.0 * theta) - 65.0 * math.sin(3.0 * theta)
                wz = 310.0 * math.sin(theta) + 95.0 * math.sin(2.0 * theta)

                motionPkt = buildF1MotionPacket(
                    gLat=gLat,
                    gLong=gLong,
                    gVert=gVert,
                    yaw=yawAccum,
                    pitch=0.04 * gLong,
                    roll=0.05 * gLat,
                    sessionTime=simTime,
                    worldX=wx,
                    worldY=4.0 * math.sin(theta * 2.0),
                    worldZ=wz,
                )
                sessionPkt = buildF1SessionPacket(
                    trackId=self.trackId,
                    gamePaused=self.isPaused,
                    sessionTime=simTime,
                )
                lapPkt = buildF1LapDataPacket(
                    currentLapNum=self.currentLapNum,
                    lastLapTimeMs=self.lastLapMs,
                    currentLapTimeMs=curLapMs,
                    currentLapInvalid=self.forceInvalid,
                    resultStatus=7 if self.forceDnf else 2,
                    sector1Ms=s1Ms,
                    sector2Ms=s2Ms,
                    lapDistance=lapDistM,
                    sessionTime=simTime,
                )
                telemPkt = buildF1CarTelemetryPacket(
                    speedKmh=speedKmh,
                    throttle=throttle,
                    brake=brake,
                    gear=gear,
                    engineRpm=8000 + int(revPct * 48),
                    drs=drsActive,
                    revLightsPercent=revPct,
                    sessionTime=simTime,
                )

                dest = (self._targetIp, self._targetPort)
                sock.sendto(motionPkt, dest)
                sock.sendto(sessionPkt, dest)
                sock.sendto(lapPkt, dest)
                sock.sendto(telemPkt, dest)
                time.sleep(1.0 / 60.0)
        finally:
            sock.close()
