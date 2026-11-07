# Risk Assessment & Mitigation

This document tracks potential failures and defines strategies to prevent or minimize their impact.

| Risk Description | Probability | Impact | Mitigation Strategy | Status |
| --- | --- | --- | --- | --- |
| **EMF Interference:** Motor power cables may induce noise in control/sensor lines. | High | High | Use shielded cables, ground the simulator frame, and add ferrite beads to logic lines. | *Active* |
| **Mechanical Collision:** Mathematical errors in IK could cause arms to exceed physical limits. | Medium | High | Implement firmware limiters (`MAX_STEP_CHANGE`) and physical end-stops. | *Active* |
| **E-Stop Latency:** Software delay in processing the stop signal could cause injury/damage. | Low | High | Use hardware interrupts for the E-Stop pin to bypass the main loop. | *Planned* |
| **Serial Buffer Overflow:** Rapid data from SimTools might crash the ESP32 parser. | Medium | Medium | Implement circular buffers and use `Serial.readStringUntil('X')` for clean packet separation. | *Resolved* |
| **MCU Pin Count:** ESP32 lacks enough native pins for 12+ motor control signals. | High | Medium | Integrate MCP23S17 SPI I/O expander to handle motor signaling (`[REQ-HW-02]`). | *Resolved* |
