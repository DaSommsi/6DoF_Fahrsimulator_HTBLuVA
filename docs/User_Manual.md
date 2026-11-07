# User Manual (Operating Instructions)

This guide provides instructions for the daily operation and software setup of the 6DoF Fahrsimulator.

## 1. Safety First
- **Never** enter the simulator while it is powered on and not in `STATE_AT_BASE`.
- Ensure the **E-Stop** is within reach of the operator at all times.

## 2. Startup Procedure
1. Power on the PC and the AC Servo Drivers.
2. Connect the ESP32 via USB.
3. Ensure the E-Stop is released (twist to pop out).
4. Press the **START** button.
    - The system will enter `STATE_GOTO_HOME` to calibrate the axes.
    - Once finished, it will move to `STATE_AT_BASE` for boarding.
5. Once the occupant is seated, press **START** again to enter `STATE_RUNNING`.

## 3. SimTools Configuration
To transmit telemetry data to the simulator, configure SimTools v3 as follows:
- **Interface Type:** Serial
- **ComPort:** Select the ESP32 port (e.g., `COM4`)
- **Baudrate:** `115200`
- **Output Bit Range:** `12 Bit` (0-4095)
- **Interface Output String:** `<Axis1a>,<Axis2a>,<Axis3a>,<Axis4a>,<Axis5a>,<Axis6a>X`

## 4. Shutdown Procedure
1. Press the **STOP** button to return the platform to `STATE_AT_BASE`.
2. Exit the simulator.
3. Disconnect power from the servo drivers first, then the PC.
