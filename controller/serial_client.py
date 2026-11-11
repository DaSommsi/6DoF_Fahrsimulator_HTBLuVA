"""Serial communication client for sending target servo angles to the ESP32."""

import time
from typing import List, Optional
import serial
from controller.config import (
    DEFAULT_BAUD_RATE,
    DEFAULT_SERIAL_PORT,
    MAX_SERVO_ANGLE_RAD,
    MIN_SERVO_ANGLE_RAD,
    NEUTRAL_ANGLE_RAD,
)


class EspSerialClient:
    """
    Manages the UART serial connection to the ESP32 and transmits
    6-axis radian angle packets in the format 'A<w0>,<w1>,<w2>,<w3>,<w4>,<w5>X'.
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
        self._lastPacketStr: str = ""
        self._lastAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6

    @property
    def isConnected(self) -> bool:
        """Returns True if an active physical serial port is open."""
        return self._serial is not None and self._serial.is_open

    @property
    def lastPacketStr(self) -> str:
        """Returns the most recently formatted angle packet string."""
        return self._lastPacketStr

    @property
    def lastAnglesRad(self) -> List[float]:
        """Returns the most recently sent 6 servo angles in radians."""
        return list(self._lastAnglesRad)

    def connect(self) -> bool:
        """Opens the configured COM port or falls back to dry-run mode if permitted."""
        try:
            self._serial = serial.Serial(self._port, self._baudRate, timeout=0.01, write_timeout=0.02)
            print(f"[OK] Verbunden mit ESP32 auf {self._port} @ {self._baudRate} Baud.")
            return True
        except Exception as exc:
            if self._allowDryRun:
                print(f"[INFO] {self._port} nicht verfuegbar ({exc}). Starte im Simulations-/Dry-Run-Modus.")
                self._serial = None
                return False
            raise RuntimeError(f"COM-Port {self._port} konnte nicht geoeffnet werden: {exc}") from exc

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

        if self._serial is not None and self._serial.is_open:
            try:
                self._serial.write(self._lastPacketStr.encode("ascii"))
            except Exception as exc:
                print(f"\n[WARNUNG] Schreibfehler auf {self._port}: {exc}")

        return self._lastPacketStr

    def sendNeutral(self) -> str:
        """Sends the horizontal neutral position (0.1 rad) to all 6 servos."""
        return self.sendAnglesRad([NEUTRAL_ANGLE_RAD] * 6)

    def close(self) -> None:
        """Safely moves the platform to neutral and closes the serial connection."""
        if self._serial is not None and self._serial.is_open:
            try:
                self.sendNeutral()
                time.sleep(0.05)
                self._serial.close()
            except Exception:
                pass
            finally:
                self._serial = None
