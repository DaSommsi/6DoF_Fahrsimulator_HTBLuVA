# 🎮 6DoF Fahrsimulator – HTBLuVA Salzburg

A professional engineering project dedicated to the revitalization and advancement of a 6-axis motion platform. The project was a continuation of previous diploma work; however, it required substantial remediation due to critical EMI and software failures

## 🚀 Project Overview
This repository contains the firmware and documentation for a Stewart-Platform simulator. The system translates real-time racing telemetry into physical motion using an ESP32 microcontroller and high-precision AC Servo Motors.

## 📚 Project Documentation
The project follows a "System Engineering Light" framework for maximum traceability and clarity.

- **[Requirements](./Requirements.md)**: System goals and functional specifications.
- **[Architecture](./Architecture.md)**: Hardware pinouts, SPI expansion, and logic flow.
- **[Journal](./Journal.md)**: Detailed development log and technical decisions. (Note: The Journal was wirting much later)
- **[Test Report](./Test_Report.md)**: Objective verification of system functionality.
- **[BOM](./BOM.md)**: Complete list of hardware components.
- **[Risks](./Risks.md)**: Risk assessment and mitigation strategies (EMF, Safety).
- **[User Manual](./User_Manual.md)**: Operational guide and software setup.

## 🛠️ Quick Start
1. Clone the repository.
2. Open the project in **Visual Studio Code** with **PlatformIO**.
3. Review the **Architecture** document for correct wiring.
4. Flash the firmware to your ESP32 and configure **SimTools** as per the User Manual.

---
*Developed by David Sommerer @ HTBLuVA Salzburg*
