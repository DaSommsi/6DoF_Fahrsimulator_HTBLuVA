"""F1 23 / F1 24 Multi-Packet UDP Telemetry Module with Motion Cueing & Visualizer Mirror."""

import json
import math
import socket
import struct
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

from controller.config import (
    DEFAULT_F1_UDP_PORT,
    DEFAULT_MIRROR_UDP_PORT,
    DEFAULT_UDP_IP,
    NEUTRAL_ANGLE_RAD,
)
from controller.games.base_game import IGameTelemetrySource, TelemetrySnapshot
from controller.kinematics import PlatformPose, StewartKinematics
from controller.serial_client import EspSerialClient


F1_TRACK_ID_MAP = {
    0:  "Melbourne – Albert Park",
    2:  "Shanghai International",
    3:  "Sakhir – Bahrain",
    4:  "Catalunya – Barcelona",
    5:  "Circuit de Monaco",
    6:  "Montreal – Gilles Villeneuve",
    7:  "Silverstone Circuit",
    9:  "Hungaroring – Budapest",
    10: "Spa-Francorchamps",
    11: "Monza – Autodromo Nazionale",
    12: "Marina Bay – Singapore",
    13: "Suzuka International",
    14: "Yas Marina – Abu Dhabi",
    15: "COTA – Austin",
    16: "Interlagos – Sao Paulo",
    17: "Red Bull Ring – Spielberg",
    19: "Mexico City",
    20: "Baku City Circuit",
    26: "Zandvoort",
    27: "Imola – Enzo e Dino Ferrari",
    29: "Jeddah Corniche",
    30: "Miami International",
    31: "Las Vegas Strip",
    32: "Lusail – Qatar",
}


class F1TelemetryModule(IGameTelemetrySource):
    """
    Receives EA Sports F1 23 / F1 24 UDP packets on port 4123 (configurable):
      - Packet 0 (Motion): G-forces -> 6DoF Stewart kinematics -> ESP32 + 3D mirror UDP
      - Packet 1 (Session): Active track ID, session type, and pause flag
      - Packet 2 (LapData): Lap numbers, lap times, track-limits invalidation, DNF/retired
      - Packet 3 (Event): UDP steering wheel button bitmask ('BUTN')
    """

    HEADER_FORMAT = "<HBBBBBQfIIBB"
    HEADER_SIZE   = 29

    MOTION_CAR_SIZE = 60
    MOTION_OFFSET   = 36
    MOTION_FORMAT   = "<ffffff"

    SESSION_PREFIX_FORMAT = "<BbbBHBbBHHBB"
    SESSION_PREFIX_SIZE   = 15

    LAP_CAR_SIZE_24 = 57
    LAP_CAR_SIZE_23 = 50

    CAR_TELEMETRY_SIZE       = 60
    CAR_TELEMETRY_PREFIX_FMT = "<HfffBbHBBH"
    CAR_STATUS_SIZE          = 55

    def __init__(
        self,
        kinematics: StewartKinematics,
        serialClient: EspSerialClient,
        udpIp: str = DEFAULT_UDP_IP,
        udpPort: int = DEFAULT_F1_UDP_PORT,
        mirrorPort: int = DEFAULT_MIRROR_UDP_PORT,
    ):
        super().__init__(kinematics, serialClient)
        self._udpIp      = udpIp
        self._udpPort    = udpPort
        self._mirrorPort = mirrorPort
        self._lastYaw    = 0.0
        self._lastTime   = time.time()
        self._lastPrint  = time.time()
        self._thread: Optional[threading.Thread] = None
        self._mirrorSock: Optional[socket.socket] = None
        self._lastMirrorSentTs: float = 0.0

        self._snapshotLock = threading.Lock()
        self._buttonCallbacks: List[Callable[[int], None]] = []

        # Allow SessionEngine to temporarily gate physical motion streaming during welcome/park
        self.motionStreamingEnabled: bool = True

        self.lastGLong: float           = 0.0
        self.lastGLat: float            = 0.0
        self.lastGVert: float           = 0.0
        self.lastYawRate: float         = 0.0
        self.lastPose: PlatformPose     = PlatformPose()
        self.lastAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6
        self.packetRateHz: float        = 0.0
        self.lastPacketTs: float        = 0.0
        self.lastError: str             = ""

        self._currentLapNum: int      = 0
        self._lastLapTimeMs: int      = 0
        self._currentLapTimeMs: int   = 0
        self._bestSessionLapMs: int   = 0
        self._lapDistance: float      = 0.0
        self._trackLengthMeters: float = 4318.0
        self._currentLapDistMap: Dict[int, int] = {}
        self._bestLapDistMap: Dict[int, int]    = {}
        self._currentLapInvalid: bool = False
        self._driverStatus: int       = 0
        self._resultStatus: int       = 0
        self._pitStatus: int          = 0
        self._gamePaused: bool        = False
        self._sessionType: int        = 0
        self._trackId: int            = -1
        self._trackName: str          = ""
        self._buttonBitmask: int      = 0
        self._sessionTimeSec: float   = 0.0

        self._speedKmh: int          = 0
        self._gear: int              = 0
        self._throttle: float        = 0.0
        self._brake: float           = 0.0
        self._engineRpm: int         = 0
        self._revLightsPercent: int  = 0
        self._revLightsBitmask: int  = 0
        self._drsActive: bool        = False
        self._drsAllowed: bool       = False
        self._ersPercent: int        = 92
        self._sector1Ms: int         = 0
        self._sector2Ms: int         = 0
        self._sector3Ms: int         = 0
        self._bestSector1Ms: int     = 0
        self._bestSector2Ms: int     = 0
        self._bestSector3Ms: int     = 0
        self._deltaToBestMs: int     = 0
        self._staleLastLapMs: int    = 0
        self._bestDistMapLapMs: int  = 0
        self._smoothFallbackDeltaMs: float = 0.0
        self.lastWorldX: float       = 0.0
        self.lastWorldY: float       = 0.0
        self.lastWorldZ: float       = 0.0
        self._lastSurfaceRumble: float = 0.0

        self._packetCountWindow: int   = 0
        self._rateWindowStartTs: float = time.time()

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
        """Returns True if a valid F1 packet arrived within the last 1.0 second."""
        return self._isRunning and (time.time() - self.lastPacketTs) < 1.0

    def registerButtonCallback(self, callback: Callable[[int], None]) -> None:
        """Registers a listener invoked when UDP steering wheel buttons change."""
        if callback not in self._buttonCallbacks:
            self._buttonCallbacks.append(callback)

    def setMotionStreaming(self, enabled: bool) -> None:
        """Enables or pauses live angle transmission to the ESP32 platform."""
        self.motionStreamingEnabled = bool(enabled)
        if not self.motionStreamingEnabled:
            self._kinematics.resetFilter()

    def getSnapshot(self) -> TelemetrySnapshot:
        """Returns a thread-safe snapshot of the latest parsed F1 telemetry."""
        with self._snapshotLock:
            connected = (time.time() - self.lastPacketTs) < 2.0
            return TelemetrySnapshot(
                gameName="F1 24",
                isConnected=connected,
                packetRateHz=self.packetRateHz,
                gLong=self.lastGLong,
                gLat=self.lastGLat,
                gVert=self.lastGVert,
                yawRate=self.lastYawRate,
                currentLapNum=self._currentLapNum,
                lastLapTimeMs=self._lastLapTimeMs,
                currentLapTimeMs=self._currentLapTimeMs,
                bestSessionLapMs=self._bestSessionLapMs,
                lapDistance=self._lapDistance,
                currentLapInvalid=self._currentLapInvalid,
                driverStatus=self._driverStatus,
                resultStatus=self._resultStatus,
                pitStatus=self._pitStatus,
                gamePaused=self._gamePaused,
                sessionType=self._sessionType,
                trackId=self._trackId,
                trackName=self._trackName,
                buttonBitmask=self._buttonBitmask,
                sessionTimeSec=self._sessionTimeSec,
                lastUpdateTs=self.lastPacketTs,
                speedKmh=self._speedKmh,
                gear=self._gear,
                throttle=self._throttle,
                brake=self._brake,
                engineRpm=self._engineRpm,
                revLightsPercent=self._revLightsPercent,
                revLightsBitmask=self._revLightsBitmask,
                drsActive=self._drsActive,
                drsAllowed=self._drsAllowed,
                ersPercent=self._ersPercent,
                sector1Ms=self._sector1Ms,
                sector2Ms=self._sector2Ms,
                sector3Ms=self._sector3Ms,
                bestSector1Ms=self._bestSector1Ms,
                bestSector2Ms=self._bestSector2Ms,
                bestSector3Ms=self._bestSector3Ms,
                deltaToBestMs=self._deltaToBestMs,
                worldX=self.lastWorldX,
                worldY=self.lastWorldY,
                worldZ=self.lastWorldZ,
                normalizedTrackPos=max(0.0, min(1.0, self._lapDistance / max(100.0, self._trackLengthMeters))),
                trackLengthMeters=self._trackLengthMeters,
                isPointToPointStage=False,
                surfaceRumble=self._lastSurfaceRumble,
            )

    def _computeLiveDeltaLocked(self, refLapMs: Optional[int]) -> int:
        """Computes smooth live delta (ms) against refLapMs across distance map, sector splits, and Lap-1 pace."""
        # Tier 1: Exact 10m distance-to-time comparison from a recorded lap on this track
        if (
            self._currentLapTimeMs > 0
            and self._lapDistance > 10.0
            and self._bestLapDistMap
            and self._bestDistMapLapMs > 0
        ):
            bucket = int(self._lapDistance // 10.0)
            refBucketMs: Optional[int] = None
            for candidate in (bucket, bucket - 1, bucket + 1):
                if candidate in self._bestLapDistMap:
                    refBucketMs = self._bestLapDistMap[candidate]
                    break
            if refBucketMs is not None:
                targetRefMs = int(refLapMs) if (refLapMs is not None and refLapMs > 0) else self._bestDistMapLapMs
                expectedMs = int(refBucketMs * (float(targetRefMs) / float(self._bestDistMapLapMs)))
                return max(-9999, min(9999, int(self._currentLapTimeMs) - expectedMs))

        # Tier 2: Sector split / last-lap delta
        if self._deltaToBestMs != 0 and self._currentLapTimeMs > 0:
            if refLapMs is not None and refLapMs > 0 and self._bestSessionLapMs > 0:
                return max(-9999, min(9999, int(self._deltaToBestMs) + (self._bestSessionLapMs - int(refLapMs))))
            return int(self._deltaToBestMs)

        # Tier 3: Validated Lap-1 live pace delta before first distance map completes
        if self._currentLapTimeMs > 800 and self._lapDistance > 25.0:
            avgSpeedMps = self._lapDistance / (float(self._currentLapTimeMs) / 1000.0)
            if 22.0 <= avgSpeedMps <= 95.0:
                if refLapMs is not None and 45000 <= int(refLapMs) <= 150000 and self._trackLengthMeters > 1000.0:
                    progress = max(0.01, min(0.99, self._lapDistance / self._trackLengthMeters))
                    rawDiff = float(self._currentLapTimeMs) - (progress * float(refLapMs))
                    return max(-2500, min(2500, int(rawDiff * 0.55)))
                if abs(self._smoothFallbackDeltaMs) >= 1.0:
                    return max(-1800, min(1800, int(round(self._smoothFallbackDeltaMs))))
                if self._speedKmh > 60:
                    return max(-1800, min(1800, int((205.0 - float(self._speedKmh)) * 7.5)))

        return 0

    def computeLiveDeltaMs(self, refLapMs: Optional[int]) -> int:
        """Thread-safe computation of live timing delta in ms against any reference lap time."""
        with self._snapshotLock:
            return self._computeLiveDeltaLocked(refLapMs)

    def resetSessionCounters(self) -> None:
        """Clears session-local lap metrics while latching sticky pre-reset lastLapTimeMs."""
        with self._snapshotLock:
            if self._lastLapTimeMs > 0:
                self._staleLastLapMs = self._lastLapTimeMs
            self._currentLapNum         = 0
            self._lastLapTimeMs         = 0
            self._currentLapTimeMs      = 0
            self._bestSessionLapMs      = 0
            self._lapDistance           = 0.0
            self._currentLapDistMap     = {}
            self._currentLapInvalid     = False
            self._resultStatus          = 0
            self._sector1Ms             = 0
            self._sector2Ms             = 0
            self._sector3Ms             = 0
            self._bestSector1Ms         = 0
            self._bestSector2Ms         = 0
            self._bestSector3Ms         = 0
            self._deltaToBestMs         = 0
            self._smoothFallbackDeltaMs = 0.0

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
        """Binds the UDP socket and processes incoming F1 packets in CLI mode."""
        self._runLoop(cliPrint=True)

    def injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None:
        """Decodes a raw F1 UDP packet directly (used by socket loop and unit tests)."""
        if len(packetData) < self.HEADER_SIZE:
            return

        header         = struct.unpack_from(self.HEADER_FORMAT, packetData, 0)
        packetFormat   = int(header[0])
        packetId       = int(header[5])
        sessionTime    = float(header[7])
        playerCarIndex = int(header[10])

        nowTime = time.time()
        self.lastPacketTs = nowTime
        self._sessionTimeSec = sessionTime

        if packetId == 0:
            self._extractPlayerWorldPos(packetData, playerCarIndex)
            motionValues = self._extractPlayerMotion(packetData, playerCarIndex)
            if motionValues is not None:
                self._processMotionFrame(*motionValues, cliPrint=cliPrint)
        elif packetId == 1:
            self._parseSessionPacket(packetData)
        elif packetId == 2:
            self._parseLapDataPacket(packetData, playerCarIndex, packetFormat)
        elif packetId == 3:
            self._parseEventPacket(packetData)
        elif packetId == 6:
            self._parseCarTelemetryPacket(packetData, playerCarIndex)
        elif packetId == 7:
            self._parseCarStatusPacket(packetData, playerCarIndex)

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

        self._mirrorSock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._isRunning          = True
        self._lastTime           = time.time()
        self._rateWindowStartTs  = time.time()
        self._packetCountWindow  = 0

        try:
            while self._isRunning:
                try:
                    data, _ = sock.recvfrom(4096)
                except socket.timeout:
                    if time.time() - self.lastPacketTs > 1.0:
                        self.packetRateHz = 0.0
                    continue
                except OSError:
                    break

                self.injectPacket(data, cliPrint=cliPrint)
        except KeyboardInterrupt:
            if cliPrint:
                print("\n\n[INFO] F1-Telemetrie durch Benutzer beendet.")
        finally:
            self._isRunning   = False
            self.packetRateHz = 0.0
            sock.close()
            if self._mirrorSock is not None:
                self._mirrorSock.close()
                self._mirrorSock = None
            self._serialClient.appendLog("UDP: F1 24 Listener gestoppt.")

    def _extractPlayerWorldPos(self, packetData: bytes, playerCarIndex: int) -> None:
        """Extracts world-space car coordinates (bytes 0..12 of CarMotionData) for 2D track mapping."""
        carOffset = self.HEADER_SIZE + (playerCarIndex * self.MOTION_CAR_SIZE)
        if len(packetData) < carOffset + 12:
            return
        wx, wy, wz = struct.unpack_from("<fff", packetData, carOffset)
        if math.isfinite(wx) and math.isfinite(wy) and math.isfinite(wz):
            self.lastWorldX = float(wx)
            self.lastWorldY = float(wy)
            self.lastWorldZ = float(wz)

    def _extractPlayerMotion(
        self, packetData: bytes, playerCarIndex: int
    ) -> Optional[Tuple[float, float, float, float, float, float]]:
        """Unpacks gLat, gLong, gVert, yaw, pitch, roll for the player's car."""
        carOffset = self.HEADER_SIZE + (playerCarIndex * self.MOTION_CAR_SIZE)
        if len(packetData) < carOffset + self.MOTION_OFFSET + 24:
            return None

        return struct.unpack_from(self.MOTION_FORMAT, packetData, carOffset + self.MOTION_OFFSET)

    def _parseSessionPacket(self, packetData: bytes) -> None:
        """Extracts track length, session type, track ID, and m_gamePaused flag from Packet 1."""
        if len(packetData) < self.HEADER_SIZE + self.SESSION_PREFIX_SIZE:
            return

        fields      = struct.unpack_from(self.SESSION_PREFIX_FORMAT, packetData, self.HEADER_SIZE)
        trackLength = int(fields[4])
        sessionType = int(fields[5])
        trackId     = int(fields[6])
        gamePaused  = bool(fields[11])
        trackName   = F1_TRACK_ID_MAP.get(trackId, "")

        with self._snapshotLock:
            if trackId >= 0 and self._trackId >= 0 and trackId != self._trackId:
                self._bestLapDistMap   = {}
                self._bestDistMapLapMs = 0
            if trackLength > 200:
                self._trackLengthMeters = float(trackLength)
            self._sessionType = sessionType
            self._trackId     = trackId
            self._trackName   = trackName
            self._gamePaused  = gamePaused

    def _parseLapDataPacket(self, packetData: bytes, playerCarIndex: int, packetFormat: int) -> None:
        """Extracts lap count, lap distance, lap times, track-limit flag, and DNF status from Packet 2."""
        isF123 = packetFormat == 2023 or len(packetData) < (self.HEADER_SIZE + 22 * self.LAP_CAR_SIZE_24)
        carSize = self.LAP_CAR_SIZE_23 if isF123 else self.LAP_CAR_SIZE_24
        carOffset = self.HEADER_SIZE + (playerCarIndex * carSize)
        if len(packetData) < carOffset + carSize:
            return

        lastLapMs, currentLapMs = struct.unpack_from("<II", packetData, carOffset)
        s1MsPart, s1Min, s2MsPart, s2Min = struct.unpack_from("<HBHB", packetData, carOffset + 8)
        s1Ms = int(s1Min) * 60000 + int(s1MsPart)
        s2Ms = int(s2Min) * 60000 + int(s2MsPart)

        if isF123:
            rawDist           = float(struct.unpack_from("<f", packetData, carOffset + 18)[0])
            lapNum, pitStatus = struct.unpack_from("<BB", packetData, carOffset + 31)
            lapInvalid        = bool(struct.unpack_from("<B", packetData, carOffset + 35)[0])
            driverStatus, resultStatus = struct.unpack_from("<BB", packetData, carOffset + 42)
        else:
            rawDist           = float(struct.unpack_from("<f", packetData, carOffset + 20)[0])
            lapNum, pitStatus = struct.unpack_from("<BB", packetData, carOffset + 33)
            lapInvalid        = bool(struct.unpack_from("<B", packetData, carOffset + 37)[0])
            driverStatus, resultStatus = struct.unpack_from("<BB", packetData, carOffset + 44)

        lapDistance = max(0.0, rawDist) if math.isfinite(rawDist) else 0.0

        with self._snapshotLock:
            prevLapNum       = self._currentLapNum
            prevLastLapMs    = self._lastLapTimeMs
            prevCurrentLapMs = self._currentLapTimeMs
            prevBestLap      = self._bestSessionLapMs
            prevDist         = self._lapDistance
            prevS1           = self._sector1Ms
            prevS2           = self._sector2Ms

            rawLastLapMs = int(lastLapMs)
            lapAdvanced  = int(lapNum) > prevLapNum and prevLapNum > 0
            if (
                self._staleLastLapMs > 0
                and rawLastLapMs == self._staleLastLapMs
                and not (lapAdvanced and prevCurrentLapMs > 15000)
            ):
                effectiveLastLapMs = 0
            else:
                if rawLastLapMs != self._staleLastLapMs:
                    self._staleLastLapMs = 0
                effectiveLastLapMs = rawLastLapMs

            # Clear in-progress telemetry buckets when Time Trial resets back to Lap 1 or Start/Finish
            if (int(lapNum) < prevLapNum and prevLapNum > 0) or (
                int(lapNum) == prevLapNum and prevDist > 1000.0 and lapDistance < 100.0 and int(currentLapMs) < 5000
            ):
                self._currentLapDistMap     = {}
                self._sector1Ms             = 0
                self._sector2Ms             = 0
                self._sector3Ms             = 0
                self._smoothFallbackDeltaMs = 0.0

            self._lastLapTimeMs     = effectiveLastLapMs
            self._currentLapTimeMs  = int(currentLapMs)
            self._currentLapNum     = int(lapNum)
            self._pitStatus         = int(pitStatus)
            self._lapDistance       = lapDistance
            self._currentLapInvalid = lapInvalid
            self._driverStatus      = int(driverStatus)
            self._resultStatus      = int(resultStatus)

            lapFinishedEdge = lapAdvanced or (effectiveLastLapMs > 0 and effectiveLastLapMs != prevLastLapMs)
            if lapFinishedEdge:
                if prevDist > 1000.0 and prevDist > self._trackLengthMeters:
                    self._trackLengthMeters = prevDist
                if prevS1 > 0 and prevS2 > 0 and effectiveLastLapMs > (prevS1 + prevS2):
                    s3Ms = effectiveLastLapMs - prevS1 - prevS2
                    self._sector3Ms = s3Ms
                    if not lapInvalid and (self._bestSector3Ms == 0 or s3Ms < self._bestSector3Ms):
                        self._bestSector3Ms = s3Ms
                if prevBestLap > 0 and effectiveLastLapMs > 0:
                    self._deltaToBestMs = max(-9999, min(9999, effectiveLastLapMs - prevBestLap))
                if effectiveLastLapMs > 0 and self._currentLapDistMap and (
                    self._bestDistMapLapMs == 0 or (not lapInvalid and effectiveLastLapMs < self._bestDistMapLapMs)
                ):
                    self._bestLapDistMap   = dict(self._currentLapDistMap)
                    self._bestDistMapLapMs = effectiveLastLapMs
                if int(lapNum) > prevLapNum:
                    self._currentLapDistMap = {}
                if s1Ms == 0:
                    self._sector1Ms = 0
                if s2Ms == 0:
                    self._sector2Ms = 0

            if int(currentLapMs) > 0 and lapDistance > 0.0:
                self._currentLapDistMap[int(lapDistance // 10.0)] = int(currentLapMs)
                if int(currentLapMs) > 800 and lapDistance > 25.0 and self._speedKmh > 60:
                    avgSpeedMps = lapDistance / (float(currentLapMs) / 1000.0)
                    if 22.0 <= avgSpeedMps <= 95.0:
                        instPaceDelta = max(-1800.0, min(1800.0, (205.0 - float(self._speedKmh)) * 7.5))
                        self._smoothFallbackDeltaMs = (0.92 * self._smoothFallbackDeltaMs) + (0.08 * instPaceDelta)

            if s1Ms > 0 and s1Ms != prevS1:
                self._sector1Ms = s1Ms
                self._sector3Ms = 0
                if self._bestSector1Ms > 0:
                    self._deltaToBestMs = max(-9999, min(9999, s1Ms - self._bestSector1Ms))
                if not lapInvalid and (self._bestSector1Ms == 0 or s1Ms < self._bestSector1Ms):
                    self._bestSector1Ms = s1Ms

            if s2Ms > 0 and s2Ms != prevS2:
                self._sector2Ms = s2Ms
                if self._bestSector1Ms > 0 and self._bestSector2Ms > 0 and self._sector1Ms > 0:
                    self._deltaToBestMs = max(
                        -9999,
                        min(9999, (self._sector1Ms + s2Ms) - (self._bestSector1Ms + self._bestSector2Ms)),
                    )
                if not lapInvalid and (self._bestSector2Ms == 0 or s2Ms < self._bestSector2Ms):
                    self._bestSector2Ms = s2Ms

            if effectiveLastLapMs > 0 and (self._bestSessionLapMs == 0 or effectiveLastLapMs < self._bestSessionLapMs):
                self._bestSessionLapMs = effectiveLastLapMs

            if self._bestLapDistMap and self._bestDistMapLapMs > 0 and self._currentLapTimeMs > 0 and lapDistance > 10.0:
                self._deltaToBestMs = self._computeLiveDeltaLocked(self._bestSessionLapMs or self._bestDistMapLapMs)

    def _parseCarTelemetryPacket(self, packetData: bytes, playerCarIndex: int) -> None:
        """Extracts speed, pedals, gear, RPM LEDs, and active DRS from Packet 6."""
        carOffset = self.HEADER_SIZE + (playerCarIndex * self.CAR_TELEMETRY_SIZE)
        if len(packetData) < carOffset + 22:
            return

        speed, throttle, _steer, brake, _clutch, gear, rpm, drs, revPct, revMask = struct.unpack_from(
            self.CAR_TELEMETRY_PREFIX_FMT, packetData, carOffset
        )
        with self._snapshotLock:
            self._speedKmh         = int(speed)
            self._throttle         = max(0.0, min(1.0, float(throttle)))
            self._brake            = max(0.0, min(1.0, float(brake)))
            self._gear             = int(gear)
            self._engineRpm        = int(rpm)
            self._drsActive        = bool(drs)
            self._revLightsPercent = max(0, min(100, int(revPct)))
            self._revLightsBitmask = int(revMask)

    def _parseCarStatusPacket(self, packetData: bytes, playerCarIndex: int) -> None:
        """Extracts DRS availability and ERS store energy percentage from Packet 7."""
        carOffset = self.HEADER_SIZE + (playerCarIndex * self.CAR_STATUS_SIZE)
        if len(packetData) < carOffset + 41:
            return

        drsAllowed = bool(struct.unpack_from("<B", packetData, carOffset + 22)[0])
        ersEnergyJ = float(struct.unpack_from("<f", packetData, carOffset + 37)[0])
        ersPct     = max(0, min(100, int(round((ersEnergyJ / 4_000_000.0) * 100.0))))
        with self._snapshotLock:
            self._drsAllowed = drsAllowed
            self._ersPercent = ersPct

    def _parseEventPacket(self, packetData: bytes) -> None:
        """Extracts the button bitmask from F1 Event packets ('BUTN')."""
        if len(packetData) < self.HEADER_SIZE + 8:
            return

        eventCode = packetData[self.HEADER_SIZE : self.HEADER_SIZE + 4]
        if eventCode != b"BUTN":
            return

        bitmask = int(struct.unpack_from("<I", packetData, self.HEADER_SIZE + 4)[0])
        with self._snapshotLock:
            self._buttonBitmask = bitmask

        for callback in list(self._buttonCallbacks):
            try:
                callback(bitmask)
            except Exception:
                pass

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
        """Calculates yaw rate, converts G-forces to servo angles, and streams to ESP32."""
        nowTime = time.time()
        dt      = max(0.002, min(0.1, nowTime - self._lastTime))
        self._lastTime = nowTime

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
        rumble = max(0.0, min(1.0, abs(gVert) / 2.2))
        if hasattr(self._kinematics, "updateDynamicContext"):
            self._kinematics.updateDynamicContext(
                speedKmh=self._speedKmh,
                surfaceRumble=rumble,
                revLightsPercent=self._revLightsPercent,
            )
        pose      = self._kinematics.convertTelemetryToPose(gLong, gLat, gVert, roll, pitch, yawRate)
        anglesRad = self._kinematics.calculateServoAnglesRad(pose)

        packetStr = ""
        if self.motionStreamingEnabled and self._serialClient is not None:
            if hasattr(self._serialClient, "sendAnglesRad"):
                packetStr = self._serialClient.sendAnglesRad(anglesRad)
            if getattr(self._serialClient, "isCsvRecording", False) and hasattr(self._serialClient, "logTelemetrySample"):
                self._serialClient.logTelemetrySample(gLong, gLat, gVert, pose, anglesRad)

        with self._snapshotLock:
            self.lastGLong     = gLong
            self.lastGLat      = gLat
            self.lastGVert     = gVert
            self.lastYawRate   = yawRate
            self.lastPose      = pose
            self.lastAnglesRad = anglesRad
            self._lastSurfaceRumble = rumble

        self._sendMirrorVisualizerPacket(pose, anglesRad, gLong, gLat, gVert, nowTime)

        if cliPrint and (nowTime - self._lastPrint > 0.15):
            print(
                f"G_Long:{gLong:+5.2f}G | G_Lat:{gLat:+5.2f}G | "
                f"Pitch:{pose.pitchDeg:+5.1f}deg | Roll:{pose.rollDeg:+5.1f}deg -> {packetStr}   ",
                end="\r",
            )
            self._lastPrint = nowTime

    def _sendMirrorVisualizerPacket(
        self,
        pose: PlatformPose,
        anglesRad: List[float],
        gLong: float,
        gLat: float,
        gVert: float,
        nowTime: float,
    ) -> None:
        """Broadcasts throttled JSON pose snapshots on UDP 4124 for Python/MATLAB 3D visualizers."""
        if self._mirrorSock is None or (nowTime - self._lastMirrorSentTs) < 0.03:
            return

        self._lastMirrorSentTs = nowTime
        payload = json.dumps({
            "ts": nowTime,
            "surgeCm": round(pose.surgeCm, 3),
            "swayCm": round(pose.swayCm, 3),
            "heaveCm": round(pose.heaveCm, 3),
            "rollDeg": round(pose.rollDeg, 3),
            "pitchDeg": round(pose.pitchDeg, 3),
            "yawDeg": round(pose.yawDeg, 3),
            "anglesRad": [round(a, 4) for a in anglesRad],
            "gLong": round(gLong, 3),
            "gLat": round(gLat, 3),
            "gVert": round(gVert, 3),
            "lapNum": self._currentLapNum,
        }).encode("utf-8")

        try:
            self._mirrorSock.sendto(payload, ("127.0.0.1", self._mirrorPort))
        except OSError:
            pass
