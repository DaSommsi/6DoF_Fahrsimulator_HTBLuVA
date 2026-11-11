#include <Arduino.h>
#include "Config.h"
#include "MotorController.h"
#include "SerialProtocol.h"

MotorController motorController;
SerialProtocol serialProtocol;

SystemState systemState = STATE_WAITING;

bool isHomed           = false;
bool goToBaseAfterHome = false;

volatile bool eStopInterruptTriggered = false;

unsigned long lastDebounceStart = 0UL;
unsigned long lastDebounceStop  = 0UL;

bool lastStartState  = HIGH;
bool lastStopState   = HIGH;
int buttonStateStart = HIGH;
int buttonStateStop  = HIGH;

float incomingTargetAnglesRad[MOTOR_COUNT] = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f};

/**
 * Hardware interrupt handler for immediate E-Stop detection.
 */
void IRAM_ATTR onEStopInterrupt() {
  if (digitalRead(E_STOP_GPIO) == HIGH) {
    eStopInterruptTriggered = true;
  }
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
    }

    return true;
  }

  return false;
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
        if (systemState == STATE_WAITING ||
            systemState == STATE_AT_BASE ||
            systemState == STATE_GOING_BASE ||
            (systemState == STATE_ERROR && digitalRead(E_STOP_GPIO) == LOW)) {
          DEBUG_PRINTLN("Start -> Go Home -> Normal -> Running");
          goToBaseAfterHome = false;
          systemState       = STATE_GOTO_HOME;
        } else if (systemState == STATE_WAIT_FOR_HOME) {
          goToBaseAfterHome = false;
        }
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
        if (systemState != STATE_ERROR || digitalRead(E_STOP_GPIO) == LOW) {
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
      }
    }
  }

  lastStopState = readingStop;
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
      motorController.setFixedTargets(NORMAL_MOTOR_POSITIONS, MOTOR_INTERVAL_TRANSIT_US);
      systemState = STATE_GOING_NORMAL;
      break;

    case STATE_GOING_NORMAL:
      if (!motorController.isAnyMotorMoving()) {
        serialProtocol.clearBuffer();
        motorController.setAllIntervals(MOTOR_INTERVAL_RUNNING_US);
        systemState = STATE_RUNNING;
        DEBUG_PRINTLN("Normalposition erreicht -> Running.");
      }
      break;

    case STATE_RUNNING:
      if (serialProtocol.readTargetAngles(incomingTargetAnglesRad)) {
        motorController.setDynamicTargets(incomingTargetAnglesRad);
      }
      break;

    case STATE_GOTO_BASE:
      motorController.setFixedTargets(BASE_MOTOR_POSITIONS, MOTOR_INTERVAL_TRANSIT_US);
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

  updateStateMachine();

  if (systemState != STATE_ERROR && systemState != STATE_WAITING) {
    motorController.updatePulses(systemState);
  }
}
