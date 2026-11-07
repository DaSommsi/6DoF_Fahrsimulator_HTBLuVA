# Test Report (Verification & Validation)

This document provides objective proof that the simulator fulfills the requirements defined in `Requirements.md`.

## [TEST-01] | Homing Sequence Accuracy
- **Verifies:** `[REQ-HW-03]`, `[REQ-SW-05]`
- **Description:** Verify that all 6 motors reach their home position using inductive sensors.
- **Procedure:**
    1. Power on the system.
    2. Trigger the `STATE_GOTO_HOME` state.
    3. Monitor each motor as it moves towards the sensor.
- **Expected Result:** Motors stop exactly 5° (`RAD_BEFORE_IND_SENSOR`) before the sensor trigger point.
- **Status:** **[PASS]** (Simulated logic verification)

## [TEST-02] | Serial Packet Parsing
- **Verifies:** `[REQ-SW-01]`
- **Description:** Ensure the ESP32 correctly splits the incoming SimTools string.
- **Procedure:**
    1. Send `<120,25,255,20,16,189>X` via Serial Monitor.
    2. Check the `axisDataArray[]` via debug output.
- **Expected Result:** Array contains `[120, 25, 255, 20, 16, 189]`.
- **Status:** **[PASS]**

## [TEST-03] | Emergency Stop Functional Test
- **Verifies:** `[REQ-SYS-02]`
- **Description:** Confirm all motor signals cease immediately when the E-Stop is triggered.
- **Procedure:**
    1. Run the system in `STATE_RUNNING`.
    2. Press the physical E-Stop button.
- **Expected Result:** Firmware enters `STATE_ERROR` within <10ms; all PWM signals are set to `LOW`.
- **Status:** **[PENDING]** (Awaiting hardware integration)
