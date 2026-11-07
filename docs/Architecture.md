# System Design & Architecture

This document bridges the gap between hardware and software, documenting the interface control and technology stack.

## 1. System Block Diagram
`Game (Telemetry)` → `SimTools v3` → `USB/Serial` → `ESP32` → `SPI Bus` → `MCP23S17` → `Servo Drivers` → `6x AC Motors`

## 2. Interface Control (Pinout Mapping)

### 2.1. ESP32 Main Interface
| MCU Pin | Signal Name | Function | Connected Component |
| --- | --- | --- | --- |
| GPIO 12 | `MISO` | SPI Master In Slave Out | MCP23S17 |
| GPIO 13 | `MOSI` | SPI Master Out Slave In | MCP23S17 |
| GPIO 14 | `SCK` | SPI Serial Clock | MCP23S17 |
| GPIO 15 | `CS` | SPI Chip Select | MCP23S17 |
| GPIO 21 | `E-STOP` | Emergency Stop (Input) | Physical Stop Button |
| GPIO 23 | `START` | Start System (Input) | UI Button |
| GPIO 22 | `STOP` | Stop System (Input) | UI Button |

### 2.2. MCP23S17 Expansion (Motor Control)
| MCP Pin | Signal Name | Function | Motor Index |
| --- | --- | --- | --- |
| GPA 0-5 | `PWM_0-5` | Step/Pulse Signal | Motor 1-6 |
| GPA 6-7, GPB 0-3 | `DIR_0-5` | Direction Signal | Motor 1-6 |

### 2.3. Homing Sensors (Inductive)
| MCU Pin | Signal Name | Function | Motor Index |
| --- | --- | --- | --- |
| GPIO 33 | `IND_0` | Home Sensor | Motor 1 |
| GPIO 32 | `IND_1` | Home Sensor | Motor 2 |
| GPIO 35 | `IND_2` | Home Sensor | Motor 3 |
| GPIO 34 | `IND_3` | Home Sensor | Motor 4 |
| GPIO 39 | `IND_4` | Home Sensor | Motor 5 |
| GPIO 36 | `IND_5` | Home Sensor | Motor 6 |

## 3. Technology Stack & Rationale
- **ESP32**: Chosen for high processing speed and built-in hardware timers required for precise IK calculations (`[REQ-HW-01]`).
- **MCP23S17**: Utilized to overcome ESP32 pin limitations, providing 16 high-speed digital I/Os via SPI for motor step/dir signals (`[REQ-HW-02]`).
- **PlatformIO**: Used as the development environment to ensure reproducible builds and easy library management.

4\. EMI Mitigation Strategies
-----------------------------

To minimize electromagnetic interference (EMI), we implemented a structural redesign that prioritizes physical separation and signal integrity. By streamlining the base electronics and relocating components, we achieved an optimal layout with the following improvements:

-   **Physical Isolation:** All high-current power cables were rerouted beneath the base, creating a natural spatial separation from the low-current control circuitry. This significantly reduces crosstalk and inductive coupling.

-   **Reduced Trace and Cable Lengths:** The fuse box was relocated to the underside of the base, allowing for much shorter cable runs. This reduction in wiring length minimizes the surface area of potential antenna loops, further suppressing EMI.

-   **System Simplification:** By reducing the total number of peripheral features and modular electronics within the base, we lowered the overall noise floor, ensuring the system operates at an absolute minimum level of interference.