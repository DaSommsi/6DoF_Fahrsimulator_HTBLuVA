# Development Journal (Engineering Log)

This document tracks technical decisions, challenges, and milestones throughout the development process.

## 2025-05-09 | Project Initialization
- **Activity:** Project setup and infrastructure creation.
- **Related Tags:** `[REQ-HW-01]`, `[REQ-SW-05]`
- **Problems Encountered:** Original software was lost; hardware documentation was incomplete.
- **Solutions/Decisions:** Set up a clean GitHub repository and used PlatformIO for a modern firmware development workflow. Defined the initial state machine logic.

## 2025-05-10 | Serial Protocol & Motor Drivers
- **Activity:** Understanding SimTools communication and AC Servo Driver configuration.
- **Related Tags:** `[REQ-SW-01]`, `[REQ-SW-03]`
- **Problems Encountered:** Parsing multi-axis data strings efficiently without blocking the main loop.
- **Solutions/Decisions:** Developed the `<Axis>,...X` parsing routine. Investigated AC Servo parameters (`Pn002`, `Pn098`) to calculate step resolution (0.36° per pulse).

## 2025-05-12 | Kinematics Implementation
- **Activity:** Implementing Stewart Platform Inverse Kinematics.
- **Related Tags:** `[REQ-SW-02]`, `[REQ-SW-04]`
- **Problems Encountered:** Rotational matrices for 6DoF movement are mathematically complex and prone to sign errors.
- **Solutions/Decisions:** Implemented a full rotational matrix calculation (Yaw/Pitch/Roll). Added `MAX_STEP_CHANGE` limiter to protect mechanical components from sudden mathematical jumps.

2025-09-08 to 2025-11-20 | Kinematics & System Optimization
-   **Activity:** Firmware optimization and EMI remediation.
-   **Related Tags:** `[REQ-HW-04]`, `[REQ-SW-04]`, `[REQ-SW-05]`
-   **Challenges:** Identified signal integrity and packet loss issues during serial data transmission between the SimTools interface and the ESP32 microcontroller.
-   **Resolution:** Conducted an iterative troubleshooting process to isolate communication bottlenecks and noise-induced errors, resulting in a more robust parsing implementation and improved data stability.

## 2026-04-22 | Documentation Migration
- **Activity:** Refactoring project notes into a professional documentation suite.
- **Related Tags:** `[N/A]`
- **Problems Encountered:** Disorganized notes made traceability difficult.
- **Solutions/Decisions:** Adopted the "System Engineering Light" framework. Migrated all previous notes to `Journal.md` and created structured specification files.
