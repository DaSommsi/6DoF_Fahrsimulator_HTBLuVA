"""Bidirectional serial communication client for the ESP32 6DoF controller."""

from collections import deque
import csv
from datetime import datetime
import threading
import time
from typing import Callable, Deque, List, Optional, Tuple
import serial
import serial.tools.list_ports

from controller.config import (
    DEFAULT_BAUD_RATE,
    DEFAULT_SERIAL_PORT,
    HardwareConfig,
    MAX_SERVO_ANGLE_RAD,
    MIN_SERVO_ANGLE_RAD,
    NEUTRAL_ANGLE_RAD,
)

ESP_STATE_NAMES = {
    0: "WARTET (Bereit)",
    1: "START -> NULLUNG",
    2: "NULLUNG (Sensoren oben)",
    3: "START -> NORMALPOSITION",
    4: "FAHRT -> NORMALPOSITION",
    5: "AKTIV (RUNNING)",
    6: "START -> EINSTIEG (UNTEN)",
    7: "FAHRT -> EINSTIEG (UNTEN)",
    8: "EINSTIEGSPOSITION (UNTEN)",
    9: "NOT-AUS / E-STOP AKTIV!",
}


class EspHardwareStatus:
    """Represents the live telemetry reported back by the ESP32 firmware."""

    def __init__(self):
        self.stateId: int                = 0
        self.stateName: str              = ESP_STATE_NAMES[0]
        self.isHomed: bool               = False
        self.eStopActive: bool           = False
        self.sensorStates: List[bool]    = [False] * 6
        self.actualAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6
        self.lastUpdateTs: float         = 0.0


class EspSerialClient:
    """
    Manages the UART connection to the ESP32, sends 6-axis radian angle packets,
    transmits live speed/position configurations and Start/Stop commands,
    parses incoming STAT: telemetry, and handles CSV data recording.
    """

    def __init__(
        self,
        port: str = DEFAULT_SERIAL_PORT,
        baudRate: int = DEFAULT_BAUD_RATE,
        allowDryRun: bool = True,
    ):
        self._port = port
        self._baudRate = baudRate
        self._allowDryRun = allowDryRun
        self._serial: Optional[serial.Serial] = None
        self._virtualWriteHook: Optional[Callable[[str], None]] = None
        self._virtualConnected: bool = False
        self._lock = threading.Lock()

        self._lastPacketStr: str = ""
        self._lastAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6
        self._rxBuffer: str = ""

        self.hardwareStatus = EspHardwareStatus()
        self._logLines: Deque[str] = deque(maxlen=400)
        self._logPacketTx: bool = False

        self._csvFile = None
        self._csvWriter = None
        self._csvFilePath: str = ""
        self._csvRowCount: int = 0

    @staticmethod
    def listAvailablePorts() -> List[Tuple[str, str]]:
        """Returns a list of (portName, description) tuples for all detected COM ports."""
        ports = serial.tools.list_ports.comports()
        return [(p.device, f"{p.device} - {p.description}") for p in sorted(ports, key=lambda x: x.device)]

    @property
    def port(self) -> str:
        """Returns the currently configured serial port name."""
        return self._port

    @port.setter
    def port(self, value: str) -> None:
        self._port = value.strip()

    @property
    def baudRate(self) -> int:
        """Returns the configured baud rate."""
        return self._baudRate

    @baudRate.setter
    def baudRate(self, value: int) -> None:
        self._baudRate = int(value)

    @property
    def isConnected(self) -> bool:
        """Returns True if an active physical serial port or virtual emulator bridge is open."""
        return bool(self._virtualConnected or (self._serial is not None and self._serial.is_open))

    def attachVirtualEmulator(self, writeHook: Optional[Callable[[str], None]], connected: bool = True) -> None:
        """Connects or detaches an in-process VirtualESP32 emulator callback."""
        with self._lock:
            self._virtualWriteHook = writeHook if connected else None
            self._virtualConnected = bool(connected and writeHook is not None)

    def injectVirtualLine(self, line: str) -> None:
        """Processes a telemetry or status line emitted by an attached VirtualESP32 emulator."""
        cleanedLine = str(line or "").strip()
        if not cleanedLine:
            return
        if cleanedLine.startswith("STAT:"):
            self._parseStatusLine(cleanedLine[5:])
        else:
            self.appendLog(f"ESP32 <- {cleanedLine}")

    @property
    def lastPacketStr(self) -> str:
        """Returns the most recently formatted angle packet string."""
        return self._lastPacketStr

    @property
    def lastAnglesRad(self) -> List[float]:
        """Returns the most recently sent 6 servo angles in radians."""
        return list(self._lastAnglesRad)

    @property
    def logPacketTx(self) -> bool:
        """Controls whether high-rate angle packets ('A...X') are logged in the console."""
        return self._logPacketTx

    @logPacketTx.setter
    def logPacketTx(self, enabled: bool) -> None:
        self._logPacketTx = bool(enabled)

    @property
    def isCsvRecording(self) -> bool:
        """Returns True if CSV telemetry logging is currently active."""
        return self._csvWriter is not None

    @property
    def csvFilePath(self) -> str:
        """Returns the active CSV file path."""
        return self._csvFilePath

    @property
    def csvRowCount(self) -> int:
        """Returns the number of rows written to the active CSV file."""
        return self._csvRowCount

    def appendLog(self, message: str) -> None:
        """Adds a timestamped entry to the serial console ring buffer."""
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self._logLines.append(f"[{timestamp}] {message}")

    def getLogLines(self) -> List[str]:
        """Returns a snapshot of all buffered serial log lines."""
        return list(self._logLines)

    def clearLogs(self) -> None:
        """Clears the serial console buffer."""
        self._logLines.clear()

    def connect(self, port: Optional[str] = None, baudRate: Optional[int] = None) -> bool:
        """Opens the configured COM port or falls back to dry-run mode if permitted."""
        if port:
            self._port = port.strip()
        if baudRate:
            self._baudRate = int(baudRate)

        self.disconnect()

        try:
            with self._lock:
                self._serial = serial.Serial(
                    self._port,
                    self._baudRate,
                    timeout=0.005,
                    write_timeout=0.02,
                )
                self._rxBuffer = ""

            msg = f"Verbunden mit ESP32 auf {self._port} @ {self._baudRate} Baud."
            print(f"[OK] {msg}")
            self.appendLog(f"INFO: {msg}")
            self.requestStatus()
            return True
        except Exception as exc:
            self._serial = None
            msg = f"{self._port} nicht verfuegbar ({exc}). Dry-Run-Modus aktiv."
            self.appendLog(f"WARN: {msg}")
            if self._allowDryRun:
                print(f"[INFO] {msg}")
                return False
            raise RuntimeError(f"COM-Port {self._port} konnte nicht geoeffnet werden: {exc}") from exc

    def disconnect(self) -> None:
        """Closes the active serial connection without blocking."""
        with self._lock:
            if self._serial is not None:
                try:
                    if self._serial.is_open:
                        self._serial.close()
                        self.appendLog(f"INFO: Verbindung zu {self._port} getrennt.")
                except Exception:
                    pass
                finally:
                    self._serial = None

    def _writeRawPacket(self, packetStr: str, isHighRateAngle: bool = False) -> bool:
        """Writes an ASCII command packet to the serial port or virtual emulator in a thread-safe manner."""
        if not isHighRateAngle or self._logPacketTx:
            self.appendLog(f"TX -> {packetStr}")

        virtualHook = None
        with self._lock:
            if self._serial is not None and self._serial.is_open:
                try:
                    self._serial.write(packetStr.encode("ascii"))
                    return True
                except Exception as exc:
                    self.appendLog(f"ERR: Schreibfehler auf {self._port}: {exc}")
                    try:
                        self._serial.close()
                    except Exception:
                        pass
                    self._serial = None
                    return False

            if self._virtualConnected and self._virtualWriteHook is not None:
                virtualHook = self._virtualWriteHook

        if virtualHook is not None:
            try:
                virtualHook(packetStr)
                return True
            except Exception as exc:
                self.appendLog(f"ERR: VirtualESP32 Schreibfehler: {exc}")
                return False

        return False

    def sendAnglesRad(self, anglesRad: List[float]) -> str:
        """Formats and sends 6 target servo angles in radians to the ESP32."""
        if len(anglesRad) != 6:
            raise ValueError("anglesRad must contain exactly 6 values.")

        clampedAngles = [
            max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(angle)))
            for angle in anglesRad
        ]

        self._lastAnglesRad = clampedAngles
        self._lastPacketStr = (
            f"A{clampedAngles[0]:.4f},{clampedAngles[1]:.4f},{clampedAngles[2]:.4f},"
            f"{clampedAngles[3]:.4f},{clampedAngles[4]:.4f},{clampedAngles[5]:.4f}X"
        )

        self._writeRawPacket(self._lastPacketStr, isHighRateAngle=True)
        return self._lastPacketStr

    def sendNeutral(self, normalAngleRad: float = NEUTRAL_ANGLE_RAD) -> str:
        """Sends the horizontal neutral position to all 6 servos."""
        return self.sendAnglesRad([normalAngleRad] * 6)

    def sendSpeedConfig(self, runningUs: int, transitUs: int, homeUs: int) -> str:
        """Sends live step interval configuration (in microseconds) to the ESP32."""
        runVal  = max(1000, min(30000, int(runningUs)))
        tranVal = max(1200, min(30000, int(transitUs)))
        homeVal = max(2000, min(30000, int(homeUs)))

        packet = f"S{runVal},{tranVal},{homeVal}X"
        self._writeRawPacket(packet)
        return packet

    def sendPositionConfig(self, normalRad: float, baseRad: float) -> str:
        """Sends live Normal and Base (entry/exit) positions in radians to the ESP32."""
        normVal = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(normalRad)))
        baseVal = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(baseRad)))

        packet = f"P{normVal:.4f},{baseVal:.4f}X"
        self._writeRawPacket(packet)
        return packet

    def applyHardwareConfig(self, hwConfig: HardwareConfig) -> None:
        """Transmits both speed and position settings from HardwareConfig to the ESP32."""
        self.sendSpeedConfig(
            hwConfig.runningIntervalUs,
            hwConfig.transitIntervalUs,
            hwConfig.homeIntervalUs,
        )
        self.sendPositionConfig(
            hwConfig.normalPositionRad,
            hwConfig.basePositionRad,
        )

    def sendRemoteStart(self) -> str:
        """Triggers the ESP32 Start sequence (Homing -> Normal -> Running)."""
        packet = "CSTARTX"
        self._writeRawPacket(packet)
        return packet

    def sendRemoteStop(self) -> str:
        """Triggers the ESP32 Stop sequence (Homing if needed -> Base entry position)."""
        packet = "CSTOPX"
        self._writeRawPacket(packet)
        return packet

    def requestStatus(self) -> str:
        """Requests an immediate STAT: telemetry line from the ESP32."""
        packet = "CSTATX"
        self._writeRawPacket(packet, isHighRateAngle=True)
        return packet

    def pollIncoming(self) -> None:
        """Reads available bytes from the ESP32 and parses STAT: telemetry or debug messages."""
        rawChunk = b""

        with self._lock:
            if self._serial is None or not self._serial.is_open:
                return

            try:
                waiting = self._serial.in_waiting
                if waiting > 0:
                    rawChunk = self._serial.read(waiting)
            except Exception as exc:
                self.appendLog(f"ERR: Lesefehler auf {self._port}: {exc}")
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
                return

        if not rawChunk:
            return

        self._rxBuffer += rawChunk.decode("ascii", errors="ignore")

        while "\n" in self._rxBuffer:
            line, self._rxBuffer = self._rxBuffer.split("\n", 1)
            cleanedLine = line.strip()
            if not cleanedLine:
                continue

            if cleanedLine.startswith("STAT:"):
                self._parseStatusLine(cleanedLine[5:])
            else:
                self.appendLog(f"ESP32 <- {cleanedLine}")

    def _parseStatusLine(self, payload: str) -> None:
        """Parses STAT:<state>,<homed>,<estop>,<s0..s5>,<m0>,<m1>,<m2>,<m3>,<m4>,<m5>."""
        parts = payload.split(",")
        if len(parts) < 10:
            return

        try:
            stateId     = int(parts[0])
            isHomed     = bool(int(parts[1]))
            eStopActive = bool(int(parts[2]))
            sensorBits  = parts[3].strip()

            sensors = [False] * 6
            for i in range(min(6, len(sensorBits))):
                sensors[i] = (sensorBits[i] == "1")

            angles = [float(parts[4 + i]) for i in range(6)]

            prevState = self.hardwareStatus.stateId
            self.hardwareStatus.stateId         = stateId
            self.hardwareStatus.stateName       = ESP_STATE_NAMES.get(stateId, f"UNBEKANNT ({stateId})")
            self.hardwareStatus.isHomed         = isHomed
            self.hardwareStatus.eStopActive     = eStopActive
            self.hardwareStatus.sensorStates    = sensors
            self.hardwareStatus.actualAnglesRad = angles
            self.hardwareStatus.lastUpdateTs    = time.time()

            if stateId != prevState:
                self.appendLog(f"STATUS -> {self.hardwareStatus.stateName} (Homed={isHomed})")
        except ValueError:
            pass

    def startCsvLogging(self, filePath: str) -> bool:
        """Starts recording telemetry and motor angles to a CSV file."""
        self.stopCsvLogging()

        try:
            self._csvFile = open(filePath, "w", newline="", encoding="utf-8")
            self._csvWriter = csv.writer(self._csvFile)
            self._csvWriter.writerow([
                "timestamp",
                "gLong",
                "gLat",
                "gVert",
                "surgeCm",
                "swayCm",
                "heaveCm",
                "rollDeg",
                "pitchDeg",
                "yawDeg",
                "cmdM1Rad",
                "cmdM2Rad",
                "cmdM3Rad",
                "cmdM4Rad",
                "cmdM5Rad",
                "cmdM6Rad",
                "actM1Rad",
                "actM2Rad",
                "actM3Rad",
                "actM4Rad",
                "actM5Rad",
                "actM6Rad",
            ])
            self._csvFilePath = filePath
            self._csvRowCount = 0
            self.appendLog(f"CSV: Aufnahme gestartet -> {filePath}")
            return True
        except OSError as exc:
            self.appendLog(f"CSV-Fehler: {exc}")
            self._csvFile = None
            self._csvWriter = None
            return False

    def logTelemetrySample(
        self,
        gLong: float,
        gLat: float,
        gVert: float,
        pose,
        cmdAnglesRad: List[float],
    ) -> None:
        """Writes one telemetry and motor angle snapshot row to the active CSV file."""
        if self._csvWriter is None:
            return

        actAngles = self.hardwareStatus.actualAnglesRad
        try:
            self._csvWriter.writerow([
                f"{time.time():.4f}",
                f"{gLong:.4f}",
                f"{gLat:.4f}",
                f"{gVert:.4f}",
                f"{pose.surgeCm:.3f}",
                f"{pose.swayCm:.3f}",
                f"{pose.heaveCm:.3f}",
                f"{pose.rollDeg:.3f}",
                f"{pose.pitchDeg:.3f}",
                f"{pose.yawDeg:.3f}",
                *[f"{a:.4f}" for a in cmdAnglesRad],
                *[f"{a:.4f}" for a in actAngles],
            ])
            self._csvRowCount += 1
        except Exception:
            pass

    def stopCsvLogging(self) -> None:
        """Flushes and closes the active CSV recording file."""
        if self._csvFile is not None:
            try:
                self._csvFile.flush()
                self._csvFile.close()
                self.appendLog(f"CSV: Aufnahme beendet ({self._csvRowCount} Zeilen) -> {self._csvFilePath}")
            except Exception:
                pass
            finally:
                self._csvFile = None
                self._csvWriter = None

    def close(self) -> None:
        """Stops CSV recording and closes the serial connection."""
        self.stopCsvLogging()
        self.disconnect()
