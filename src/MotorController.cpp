#include "MotorController.h"
#include <math.h>

/**
 * Initializes motor state arrays to safe default values.
 */
MotorController::MotorController() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    _motorActive[i]        = false;
    _motorDirection[i]     = 0;
    _pwmState[i]           = false;
    _lastToggleUs[i]       = 0UL;
    _currentIntervalUs[i]  = MOTOR_INTERVAL_HOME_US;
    _currentPositionRad[i] = 0.0f;
    _targetPositionRad[i]  = NORMAL_MOTOR_POSITIONS[i];
    _lastValidTargetRad[i] = NORMAL_MOTOR_POSITIONS[i];
  }
}

/**
 * Configures SPI bus, MCP23S17 port expander, and inductive sensor pins.
 */
bool MotorController::begin() {
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  if (!_mcp.begin_SPI(PIN_CS)) {
    return false;
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    _mcp.pinMode(PWM_PINS[i], OUTPUT);
    _mcp.pinMode(DIRECTION_PINS[i], OUTPUT);
    pinMode(INDUCTION_SENSOR_PINS[i], INPUT);
  }

  _mcp.writeGPIOAB(0x0000);
  setAllIntervals(MOTOR_INTERVAL_HOME_US);
  return true;
}

/**
 * Cuts all outputs immediately on emergency stop.
 */
void MotorController::emergencyStop() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    _motorActive[i] = false;
    _pwmState[i]    = false;
  }

  _mcp.writeGPIOAB(0x0000);
}

/**
 * Prepares all 6 motors to drive upwards towards the inductive home sensors.
 */
void MotorController::startHoming() {
  setAllIntervals(MOTOR_INTERVAL_HOME_US);

  uint16_t dirMask = 0;

  for (int i = 0; i < MOTOR_COUNT; i++) {
    _motorActive[i]  = true;
    _pwmState[i]     = false;
    _lastToggleUs[i] = micros();

    if (ODD_MOTOR[i]) {
      _motorDirection[i]     = 1;
      _currentPositionRad[i] = (PI / 2.0f) + RAD_BEFORE_IND_SENSOR;
    } else {
      _motorDirection[i]     = 0;
      _currentPositionRad[i] = (PI / 2.0f) - RAD_BEFORE_IND_SENSOR;
    }

    if (_motorDirection[i]) {
      dirMask |= (1U << DIRECTION_PINS[i]);
    }
  }

  // Apply direction bits before the first step pulse
  _mcp.writeGPIOAB(dirMask);
}

/**
 * Polls inductive sensors and halts each motor as soon as its sensor triggers.
 */
bool MotorController::checkHomingComplete() {
  bool allAtHome   = true;
  bool stateChange = false;

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!_motorActive[i]) {
      continue;
    }

    if (digitalRead(INDUCTION_SENSOR_PINS[i])) {
      allAtHome = false;
    } else {
      _motorActive[i] = false;
      _pwmState[i]    = false;
      stateChange     = true;

      if (ODD_MOTOR[i]) {
        _currentPositionRad[i] = (PI / 2.0f) + RAD_BEFORE_IND_SENSOR;
      } else {
        _currentPositionRad[i] = (PI / 2.0f) - RAD_BEFORE_IND_SENSOR;
      }
    }
  }

  if (stateChange) {
    writePortState();
  }

  return allAtHome;
}

/**
 * Sets fixed transit targets (e.g. Normal or Base entry position).
 */
void MotorController::setFixedTargets(const float localAnglesRad[MOTOR_COUNT], unsigned long intervalUs) {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float clampedAngle     = constrain(localAnglesRad[i], MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
    _targetPositionRad[i]  = clampedAngle;
    _lastValidTargetRad[i] = clampedAngle;
  }

  calculateDirectionAndTarget();
  setAllIntervals(intervalUs);

  for (int i = 0; i < MOTOR_COUNT; i++) {
    _motorActive[i] = !isMotorAtPosition(i);
  }
}

/**
 * Sets dynamic targets from Python telemetry with step-change clamping and axis sync.
 */
void MotorController::setDynamicTargets(const float localAnglesRad[MOTOR_COUNT]) {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float targetAngle = constrain(localAnglesRad[i], MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
    float diff        = targetAngle - _lastValidTargetRad[i];

    if (fabsf(diff) > MAX_STEP_CHANGE_RAD) {
      targetAngle = _lastValidTargetRad[i] + (diff > 0.0f ? MAX_STEP_CHANGE_RAD : -MAX_STEP_CHANGE_RAD);
    }

    _lastValidTargetRad[i] = targetAngle;
    _targetPositionRad[i]  = targetAngle;
  }

  calculateDirectionAndTarget();
  updateSyncIntervals();

  for (int i = 0; i < MOTOR_COUNT; i++) {
    _motorActive[i] = !isMotorAtPosition(i);
  }
}

/**
 * Checks whether any motor is still actively moving towards its target.
 */
bool MotorController::isAnyMotorMoving() const {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (_motorActive[i]) {
      return true;
    }
  }

  return false;
}

/**
 * Sets all motor step intervals to a uniform value in microseconds.
 */
void MotorController::setAllIntervals(unsigned long intervalUs) {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    _currentIntervalUs[i] = intervalUs;
  }
}

/**
 * Non-blocking pulse generator. Deactivates motors only on the falling edge
 * so every counted step pulse is physically transmitted in full.
 */
void MotorController::updatePulses(SystemState currentState) {
  if (digitalRead(E_STOP_GPIO) == HIGH) {
    emergencyStop();
    return;
  }

  unsigned long nowUs = micros();
  bool portChanged    = false;
  bool countSteps     = (currentState == STATE_RUNNING ||
                         currentState == STATE_GOING_NORMAL ||
                         currentState == STATE_GOING_BASE);

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!_motorActive[i]) {
      if (_pwmState[i]) {
        _pwmState[i] = false;
        portChanged  = true;
      }
      continue;
    }

    if (nowUs - _lastToggleUs[i] >= _currentIntervalUs[i]) {
      _lastToggleUs[i] = nowUs;
      _pwmState[i]     = !_pwmState[i];
      portChanged      = true;

      if (_pwmState[i]) {
        if (countSteps) {
          _currentPositionRad[i] += _motorDirection[i] ? +RAD_PER_SIGNAL : -RAD_PER_SIGNAL;
        }
      } else {
        if (countSteps && isMotorAtPosition(i)) {
          _motorActive[i] = false;
        }
      }
    }
  }

  if (portChanged) {
    writePortState();
  }
}

/**
 * Transforms local servo angles into encoder coordinates and pre-sets DIR pins.
 */
void MotorController::calculateDirectionAndTarget() {
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float target = _targetPositionRad[i];

    if (!ODD_MOTOR[i]) {
      target                = PI - target;
      _targetPositionRad[i] = target;
    }

    _motorDirection[i] = (_currentPositionRad[i] < target) ? 1 : 0;
  }

  // Pre-write DIR signals before the next STEP edge to respect optocoupler setup time
  writePortState();
}

/**
 * Scales motor intervals so all active axes reach their target simultaneously.
 */
void MotorController::updateSyncIntervals() {
  float maxDelta = 0.0f;
  float deltas[MOTOR_COUNT];

  for (int i = 0; i < MOTOR_COUNT; i++) {
    deltas[i] = fabsf(_targetPositionRad[i] - _currentPositionRad[i]);
    if (deltas[i] > maxDelta) {
      maxDelta = deltas[i];
    }
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (deltas[i] > MOTOR_RAD_OFFSET_TOLERANCE && maxDelta > 0.001f) {
      unsigned long scaled  = static_cast<unsigned long>(MOTOR_INTERVAL_RUNNING_US * (maxDelta / deltas[i]));
      _currentIntervalUs[i] = (scaled > MAX_SYNC_INTERVAL_US) ? MAX_SYNC_INTERVAL_US : scaled;
    } else {
      _currentIntervalUs[i] = MOTOR_INTERVAL_RUNNING_US;
    }
  }
}

/**
 * Checks if a motor is within the angular tolerance of its target.
 */
bool MotorController::isMotorAtPosition(int index) const {
  return fabsf(_currentPositionRad[index] - _targetPositionRad[index]) <= MOTOR_RAD_OFFSET_TOLERANCE;
}

/**
 * Writes all 16 DIR and STEP bits atomically to the MCP23S17 over SPI.
 */
void MotorController::writePortState() {
  uint16_t gpioState = 0;

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (_motorDirection[i]) {
      gpioState |= (1U << DIRECTION_PINS[i]);
    }
    if (_pwmState[i] && _motorActive[i]) {
      gpioState |= (1U << PWM_PINS[i]);
    }
  }

  _mcp.writeGPIOAB(gpioState);
}
