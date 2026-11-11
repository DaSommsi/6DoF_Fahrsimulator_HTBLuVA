#include <Arduino.h>
#include <stdio.h>
#include "Config.h"
#include "MotorController.h"
#include "SerialProtocol.h"

MotorController motorController;
SerialProtocol serialProtocol;

SystemState systemState     = STATE_WAITING;
SystemState lastStatusState = STATE_WAITING;

bool isHomed           = false;
bool goToBaseAfterHome = false;

volatile bool eStopInterruptTriggered = false;

unsigned long lastDebounceStart = 0UL;
unsigned long lastDebounceStop  = 0UL;
unsigned long lastStatusSentMs  = 0UL;

static constexpr unsigned long STATUS_REPORT_INTERVAL_MS = 250UL;

bool lastStartState  = HIGH;
bool lastStopState   = HIGH;
int buttonStateStart = HIGH;
int buttonStateStop  = HIGH;

SerialCommandEvents serialEvents;

/**
 * Hardware interrupt handler for immediate E-Stop detection.
 */
void IRAM_ATTR onEStopInterrupt() {
  if (digitalRead(E_STOP_GPIO) == HIGH) {
    eStopInterruptTriggered = true;
  }
}

/**
 * Emits a non-blocking status telemetry line to the PC GUI if UART TX buffer space is available.
 * Format: STAT:<state>,<homed>,<estop>,<s0..s5>,<m0>,<m1>,<m2>,<m3>,<m4>,<m5>
 */
void sendStatusTelemetry(bool forceSend) {
  unsigned long nowMs = millis();
  bool stateChanged   = (systemState != lastStatusState);

  if (!forceSend && !stateChanged && (nowMs - lastStatusSentMs < STATUS_REPORT_INTERVAL_MS)) {
    return;
  }

  if (Serial.availableForWrite() < 80) {
    return;
  }

  lastStatusSentMs = nowMs;
  lastStatusState  = systemState;

  bool sensorStates[MOTOR_COUNT];
  float localAnglesRad[MOTOR_COUNT];

  motorController.getSensorStates(sensorStates);
  motorController.getLocalPositionsRad(localAnglesRad);

  int eStopActive = (digitalRead(E_STOP_GPIO) == HIGH) ? 1 : 0;

  char statusLine[112];
  snprintf(
      statusLine,
      sizeof(statusLine),
      "STAT:%d,%d,%d,%d%d%d%d%d%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f",
      static_cast<int>(systemState),
      isHomed ? 1 : 0,
      eStopActive,
      sensorStates[0] ? 1 : 0,
      sensorStates[1] ? 1 : 0,
      sensorStates[2] ? 1 : 0,
      sensorStates[3] ? 1 : 0,
      sensorStates[4] ? 1 : 0,
      sensorStates[5] ? 1 : 0,
      localAnglesRad[0],
      localAnglesRad[1],
      localAnglesRad[2],
      localAnglesRad[3],
      localAnglesRad[4],
      localAnglesRad[5]);

  Serial.println(statusLine);
}

/**
 * Checks E-Stop state with highest priority and halts all motors immediately.
 */
bool handleEmergencyStop() {
  if (eStopInterruptTriggered || digitalRead(E_STOP_GPIO) == HIGH) {
    eStopInterruptTriggered = false;
    motorController.emergencyStop();

    if (systemState != STATE_ERROR) {
      Serial.println("!!! E-STOP AUSGELOEST !!!");
      systemState       = STATE_ERROR;
      isHomed           = false;
      goToBaseAfterHome = false;
      sendStatusTelemetry(true);
    } else {
      sendStatusTelemetry(false);
    }

    return true;
  }

  return false;
}

/**
 * Executes the Start action (triggered either by hardware Start button or GUI command).
 */
void triggerStartAction() {
  if (digitalRead(E_STOP_GPIO) == HIGH) {
    return;
  }

  if (systemState == STATE_WAITING ||
      systemState == STATE_AT_BASE ||
      systemState == STATE_GOING_BASE ||
      systemState == STATE_ERROR) {
    DEBUG_PRINTLN("Start -> Go Home -> Normal -> Running");
    goToBaseAfterHome = false;
    systemState       = STATE_GOTO_HOME;
  } else if (systemState == STATE_WAIT_FOR_HOME) {
    goToBaseAfterHome = false;
  }
}

/**
 * Executes the Stop action (triggered either by hardware Stop button or GUI command).
 */
void triggerStopAction() {
  if (digitalRead(E_STOP_GPIO) == HIGH) {
    return;
  }

  if (!isHomed || systemState == STATE_WAIT_FOR_HOME || systemState == STATE_GOTO_HOME) {
    DEBUG_PRINTLN("Stop -> Erst Nullen, dann ganz runter (Einstieg)");
    goToBaseAfterHome = true;
    if (systemState != STATE_WAIT_FOR_HOME) {
      systemState = STATE_GOTO_HOME;
    }
  } else if (systemState != STATE_AT_BASE && systemState != STATE_GOING_BASE) {
    DEBUG_PRINTLN("Stop -> Fahre ganz runter zum Einsteigen (Base)");
    systemState = STATE_GOTO_BASE;
  }
}

/**
 * Processes Start button debounce and state transitions.
 */
void handleStartButton() {
  int readingStart = digitalRead(START_BUTTON_GPIO);

  if (readingStart != lastStartState) {
    lastDebounceStart = millis();
  }

  if ((millis() - lastDebounceStart) > DEBOUNCE_DELAY_MS) {
    if (readingStart != buttonStateStart) {
      buttonStateStart = readingStart;

      if (buttonStateStart == LOW) {
        triggerStartAction();
      }
    }
  }

  lastStartState = readingStart;
}

/**
 * Processes Stop button debounce and state transitions.
 */
void handleStopButton() {
  int readingStop = digitalRead(STOP_BUTTON_GPIO);

  if (readingStop != lastStopState) {
    lastDebounceStop = millis();
  }

  if ((millis() - lastDebounceStop) > DEBOUNCE_DELAY_MS) {
    if (readingStop != buttonStateStop) {
      buttonStateStop = readingStop;

      if (buttonStateStop == HIGH) {
        triggerStopAction();
      }
    }
  }

  lastStopState = readingStop;
}

/**
 * Polls incoming serial commands for live config updates, remote Start/Stop, and angle targets.
 */
void handleSerialCommands() {
  serialProtocol.pollIncoming(serialEvents);

  if (serialEvents.hasSpeedConfig) {
    motorController.setSpeedConfig(
        serialEvents.runningIntervalUs,
        serialEvents.transitIntervalUs,
        serialEvents.homeIntervalUs);
    DEBUG_PRINTLN("Live-Speed-Config aktualisiert.");
  }

  if (serialEvents.hasPositionConfig) {
    motorController.setPositionConfig(
        serialEvents.normalAngleRad,
        serialEvents.baseAngleRad);
    DEBUG_PRINTLN("Live-Position-Config aktualisiert.");
  }

  if (serialEvents.remoteStopRequested) {
    triggerStopAction();
  } else if (serialEvents.remoteStartRequested) {
    triggerStartAction();
  }

  if (systemState == STATE_RUNNING && serialEvents.hasTargetAngles) {
    motorController.setDynamicTargets(serialEvents.targetAnglesRad);
  }

  if (serialEvents.statusRequested) {
    sendStatusTelemetry(true);
  }
}

/**
 * Executes the current state of the platform state machine.
 */
void updateStateMachine() {
  switch (systemState) {
    case STATE_GOTO_HOME:
      motorController.startHoming();
      systemState = STATE_WAIT_FOR_HOME;
      break;

    case STATE_WAIT_FOR_HOME:
      if (motorController.checkHomingComplete()) {
        isHomed = true;
        serialProtocol.clearBuffer();

        if (goToBaseAfterHome) {
          goToBaseAfterHome = false;
          DEBUG_PRINTLN("Home erreicht -> Fahre in Einstiegsposition (Base)");
          systemState = STATE_GOTO_BASE;
        } else {
          DEBUG_PRINTLN("Home erreicht -> Fahre in Normalposition");
          systemState = STATE_GOTO_NORMAL;
        }
      }
      break;

    case STATE_GOTO_NORMAL:
      motorController.moveToNormalPosition();
      systemState = STATE_GOING_NORMAL;
      break;

    case STATE_GOING_NORMAL:
      if (!motorController.isAnyMotorMoving()) {
        serialProtocol.clearBuffer();
        motorController.activateRunningSpeed();
        systemState = STATE_RUNNING;
        DEBUG_PRINTLN("Normalposition erreicht -> Running.");
      }
      break;

    case STATE_RUNNING:
      break;

    case STATE_GOTO_BASE:
      motorController.moveToBasePosition();
      systemState = STATE_GOING_BASE;
      break;

    case STATE_GOING_BASE:
      if (!motorController.isAnyMotorMoving()) {
        systemState = STATE_AT_BASE;
        DEBUG_PRINTLN("Einstiegsposition (Base) erreicht.");
      }
      break;

    case STATE_AT_BASE:
    case STATE_WAITING:
      break;

    case STATE_ERROR:
      motorController.emergencyStop();
      break;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD_RATE);
  while (!Serial) {
    delay(10);
  }

  if (!motorController.begin()) {
    DEBUG_PRINTLN("Fehler: MCP23S17 nicht gefunden!");
    while (true) {
      delay(100);
    }
  }

  pinMode(E_STOP_GPIO, INPUT_PULLUP);
  pinMode(START_BUTTON_GPIO, INPUT_PULLUP);
  pinMode(STOP_BUTTON_GPIO, INPUT_PULLUP);

  lastStartState   = digitalRead(START_BUTTON_GPIO);
  buttonStateStart = lastStartState;
  lastStopState    = digitalRead(STOP_BUTTON_GPIO);
  buttonStateStop  = lastStopState;

  attachInterrupt(digitalPinToInterrupt(E_STOP_GPIO), onEStopInterrupt, RISING);

  pinMode(STATUS_LED_GPIO, OUTPUT);
  digitalWrite(STATUS_LED_GPIO, HIGH);
}

void loop() {
  // E-Stop always has highest priority
  if (handleEmergencyStop()) {
    return;
  }

  handleStartButton();
  handleStopButton();
  handleSerialCommands();

  updateStateMachine();

  if (systemState != STATE_ERROR && systemState != STATE_WAITING) {
    motorController.updatePulses(systemState);
  }

  sendStatusTelemetry(false);
}
