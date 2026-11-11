#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

#include <Arduino.h>
#include <SPI.h>
#include "Adafruit_MCP23X17.h"
#include "Config.h"

/**
 * Manages the 6 AC servo motor drivers via the MCP23S17 SPI port expander.
 * Supports live configuration of speeds and positions from the PC GUI.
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
   * Moves all 6 motors to the configured Normal position at transit speed.
   */
  void moveToNormalPosition();

  /**
   * Moves all 6 motors to the configured Base (entry/exit) position at transit speed.
   */
  void moveToBasePosition();

  /**
   * Sets a uniform target position array for all motors at the given interval.
   */
  void setFixedTargets(const float localAnglesRad[MOTOR_COUNT], unsigned long intervalUs);

  /**
   * Sets dynamic target positions from serial telemetry with workspace clamping and sync scaling.
   */
  void setDynamicTargets(const float localAnglesRad[MOTOR_COUNT]);

  /**
   * Updates the step intervals (in microseconds) live without reflashing.
   */
  void setSpeedConfig(unsigned long runningUs, unsigned long transitUs, unsigned long homeUs);

  /**
   * Updates the Normal and Base (entry/exit) target angles live without reflashing.
   */
  void setPositionConfig(float normalAngleRad, float baseAngleRad);

  /**
   * Applies the configured running interval to all motors.
   */
  void activateRunningSpeed();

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

  /**
   * Fills outLocalAnglesRad with the current motor positions in local servo radians.
   */
  void getLocalPositionsRad(float outLocalAnglesRad[MOTOR_COUNT]) const;

  /**
   * Reads the 6 inductive home sensors (true = triggered/at home, false = open).
   */
  void getSensorStates(bool outSensorStates[MOTOR_COUNT]) const;

private:
  Adafruit_MCP23X17 _mcp;

  bool _motorActive[MOTOR_COUNT];
  int _motorDirection[MOTOR_COUNT];
  bool _pwmState[MOTOR_COUNT];

  unsigned long _lastToggleUs[MOTOR_COUNT];
  unsigned long _currentIntervalUs[MOTOR_COUNT];

  unsigned long _runningIntervalUs;
  unsigned long _transitIntervalUs;
  unsigned long _homeIntervalUs;

  float _normalPositionsRad[MOTOR_COUNT];
  float _basePositionsRad[MOTOR_COUNT];

  float _currentPositionRad[MOTOR_COUNT];
  float _targetPositionRad[MOTOR_COUNT];
  float _lastValidTargetRad[MOTOR_COUNT];

  void calculateDirectionAndTarget();
  void updateSyncIntervals();
  bool isMotorAtPosition(int index) const;
  void writePortState();
};

#endif // MOTOR_CONTROLLER_H
