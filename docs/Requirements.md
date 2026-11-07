# System Specifications & Goals (Requirements)

This document defines the core boundaries and expectations for the 6DoF Fahrsimulator project.

| Requirement ID | Description | Priority |
| --- | --- | --- |
| `[REQ-SYS-01]` | The system must provide movement in all six degrees of freedom (6DoF). | Must |
| `[REQ-SYS-02]` | The system must include a physical Emergency Stop (E-Stop) to immediately halt all motors. | Must |
| `[REQ-HW-01]` | The central control unit must be an ESP32 microcontroller. | Must |
| `[REQ-HW-02]` | I/O expansion for motor control must be handled via an MCP23S17 (SPI). | Must |
| `[REQ-HW-03]` | Homing detection must utilize inductive sensors for all six axes. | Must |
| `[REQ-HW-04]` | Mitigate electromagnetic interference (EMI) and optimize system architecture to reduce overall complexity. | Must |
| `[REQ-SW-01]` | The firmware must parse serial data from SimTools using the `<Axis>,...X` protocol. | Must |
| `[REQ-SW-02]` | Platform movements must be calculated using Inverse Kinematics (IK) for Stewart Platforms. | Must |
| `[REQ-SW-03]` | The firmware must implement a non-blocking PWM generation for motor speed control. | Must |
| `[REQ-SW-04]` | The system must implement a safety limiter (`MAX_STEP_CHANGE`) to prevent erratic movements. | Should |
| `[REQ-SW-05]` | The system must support at least three states: Homing, Running, and Base (Entry position). | Must |
