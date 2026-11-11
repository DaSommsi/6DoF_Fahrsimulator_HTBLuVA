#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <Arduino.h>
#include <SPI.h>
#include "Adafruit_MCP23X17.h"
#include "Config.h"

/**
 * Manages the 6 AC servo motor drivers via the MCP23S17 SPI port expander.
 * Ensures drift-free pulse generation and direction setup timing.
 */
class MotorController {
public:
  MotorController();

  /**
   * Initializes SPI, MCP23S17 GPIO pins, and inductive home sensor inputs.
   */
  bool begin();

  /**
   * Immediately cuts all STEP and DIR signals on the MCP23S17 for E-Stop safety.
   */
  void emergencyStop();

  /**
   * Starts the homing movement towards the top inductive sensors.
   */
  void startHoming();

  /**
   * Checks all 6 inductive sensors and stops individual motors as they reach Home.
   */
  bool checkHomingComplete();

  /**
   * Sets a uniform target position for all motors without step-jump rate limiting
   * (used for clean transitions to Normal or Base positions).
   */
  void setFixedTargets(const float localAnglesRad[MOTOR_COUNT], unsigned long intervalUs);

  /**
   * Sets dynamic target positions from serial telemetry with rate limiting and sync scaling.
   */
  void setDynamicTargets(const float localAnglesRad[MOTOR_COUNT]);

  /**
   * Returns true if any of the 6 motors is still actively stepping towards its target.
   */
  bool isAnyMotorMoving() const;

  /**
   * Generates non-blocking STEP pulses and tracks motor positions accurately.
   */
  void updatePulses(SystemState currentState);

  /**
   * Sets the step interval for all 6 motors.
   */
  void setAllIntervals(unsigned long intervalUs);

private:
  Adafruit_MCP23X17 _mcp;

  bool _motorActive[MOTOR_COUNT];
  int _motorDirection[MOTOR_COUNT];
  bool _pwmState[MOTOR_COUNT];

  unsigned long _lastToggleUs[MOTOR_COUNT];
  unsigned long _currentIntervalUs[MOTOR_COUNT];

  float _currentPositionRad[MOTOR_COUNT];
  float _targetPositionRad[MOTOR_COUNT];
  float _lastValidTargetRad[MOTOR_COUNT];

  void calculateDirectionAndTarget();
  void updateSyncIntervals();
  bool isMotorAtPosition(int index) const;
  void writePortState();
};

#endif // MOTOR_CONTROLLER_H
