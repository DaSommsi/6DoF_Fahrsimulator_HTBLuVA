#include <Arduino.h>
#include <math.h>
#include <SPI.h>
#include "Adafruit_MCP23X17.h"

Adafruit_MCP23X17 mcp;

// #define DEBUG_MODE 1

#ifdef DEBUG_MODE
  #define DEBUG_PRINT(x) Serial.print(x)
  #define DEBUG_PRINTLN(x) Serial.println(x)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
#endif

// SPI Pins
#define PIN_MISO 12
#define PIN_MOSI 13
#define PIN_SCK  14
#define PIN_CS   15

// ######## Globale Variablen ########

float rawAxisDataArray[6]        = {2048.0f, 2048.0f, 2048.0f, 2048.0f, 2048.0f, 2048.0f};
float normalizedAxisDataArray[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
float calculatedRotationMatrix[3][3];

// #### Motoren ####
const int motorCount = 6;

const int pwmPins[motorCount]             = {0, 1, 2, 3, 4, 5};     // GPA0–GPA5
const int directionPins[motorCount]       = {6, 7, 8, 9, 10, 11};   // GPA6–GPB3
const int inductionSensorPins[motorCount] = {33, 32, 35, 34, 39, 36};

const int oddMotor[motorCount]  = {1, 0, 1, 0, 1, 0};
bool motorActive[motorCount]    = {false, false, false, false, false, false};

// Timing in Mikrosekunden (micros) für präzise Schritte
// Kleinerer Wert = Schneller! (z.B. 2500 = schnell, 6000 = mittel, 15000 = langsam)
const unsigned long MOTOR_INTERVAL_HOME_US    = 6000UL;  // Homing / Nullen an den Sensoren (vorher 15000, jetzt 2.5x schneller)
const unsigned long MOTOR_INTERVAL_TRANSIT_US = 3000UL;  // Anfahrgeschwindigkeit für Einstiegs- & Normalposition (vorher 15000, jetzt 5x schneller!)
const unsigned long MOTOR_INTERVAL_RUNNING_US = 2500UL;  // Fahrbetrieb / SimTools (200 Hz)
const unsigned long MAX_SYNC_INTERVAL_US      = 25000UL; // Deckelung gegen Einfrieren einzelner Achsen

int motorDirection[motorCount]                = {0, 0, 0, 0, 0, 0};
bool pwmState[motorCount]                     = {false, false, false, false, false, false};
unsigned long lastToggleUs[motorCount]        = {0, 0, 0, 0, 0, 0};
unsigned long currentMotorIntervalUs[motorCount] = {
    MOTOR_INTERVAL_HOME_US, MOTOR_INTERVAL_HOME_US, MOTOR_INTERVAL_HOME_US,
    MOTOR_INTERVAL_HOME_US, MOTOR_INTERVAL_HOME_US, MOTOR_INTERVAL_HOME_US
};

// Positionen in Rad
float motorCurrentPosition[motorCount];
float motorTargetPosition[motorCount];

// Taster
const int eStopGPIO       = 21;
const int startTasterGPIO = 23;
const int stopTasterGPIO  = 22;

unsigned long lastDebounceStart = 0;
unsigned long lastDebounceStop  = 0;
const unsigned long debounceDelay = 50;

bool lastStartState  = HIGH;
bool lastStopState   = HIGH;
int buttonStateStart = HIGH;
int buttonStateStop  = HIGH;

bool isHomed           = false;
bool goToBaseAfterHome = false;

// Safety
float lastValidTarget[6] = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f};
const float MAX_STEP_CHANGE = 0.15f; // Max. Änderung pro Paket in Rad

// ######## Globale Konstanten (in cm) ########
// Koordinatensystem der Geometrie:
// X = Rechts (+) / Links (-)
// Y = Vorne (+) / Hinten (-)
// Z = Oben (+) / Unten (-)

constexpr float PLATFORM_TO_BASE_DISPLACMENT[3] = {0.0f, 0.0f, 70.0f};

constexpr float PLATFORM_JOINT_COORDINATES[6][3] = {
    { 15.0f, -56.8f, 0.0f}, // Index 0: Servo 1 (Rechts Hinten)
    { 54.5f,  22.2f, 0.0f}, // Index 1: Servo 2 (Rechts Mitte)
    { 40.0f,  34.7f, 0.0f}, // Index 2: Servo 3 (Rechts Vorne)
    {-40.0f,  34.7f, 0.0f}, // Index 3: Servo 4 (Links Vorne)
    {-54.5f,  22.2f, 0.0f}, // Index 4: Servo 5 (Links Mitte)
    {-15.0f, -56.8f, 0.0f}  // Index 5: Servo 6 (Links Hinten)
};

constexpr float BASE_SERVO_COORDINATES[6][3] = {
    { 23.0f, -38.7f, 0.0f}, // Servo 1 (Rechts unten)
    { 45.0f,   0.0f, 0.0f}, // Servo 2 (Rechts mitte)
    { 23.0f,  38.7f, 0.0f}, // Servo 3 (Rechts oben)
    {-23.0f,  38.7f, 0.0f}, // Servo 4 (Links oben)
    {-45.0f,   0.0f, 0.0f}, // Servo 5 (Links mitte)
    {-23.0f, -38.7f, 0.0f}  // Servo 6 (Links unten)
};

const float SERVOARM_ARM_LENGHT = 72.0f; // Schubstange (Rod)
const float SERVOARM_LENGHT     = 37.5f; // Servohebel (Horn)

// Basis-Tangentialwinkel der Motorachsen in Grad
const float SERVO_BETA[6] = {30.0f, 90.0f, 150.0f, 210.0f, 270.0f, 330.0f};

const float MOTOR_MAX_STEP_RESULTION   = 500000.0f;
const float MOTOR_STEPS_PER_SIGNAL     = 250.0f;
const float RAD_PER_SIGNAL             = (MOTOR_STEPS_PER_SIGNAL / MOTOR_MAX_STEP_RESULTION) * 2.0f * PI;
const float MOTOR_RAD_OFFSET_TOLERANCE = 1.0f * PI / 180.0f;
const float RAD_BEFORE_IND_SENSOR      = 5.0f * PI / 180.0f;

// ######## POSITIONEN (in Radiant) ########
// 0.0 rad = Waagerecht, +1.57 rad = 90 Grad oben (Sensoren), negative Werte = nach unten geneigt
const float NORMAL_MOTOR_POSITIONS[6] = { 0.1f,  0.1f,  0.1f,  0.1f,  0.1f,  0.1f}; // Waagerechte Mittelposition (Betriebsbereit)
const float BASE_MOTOR_POSITIONS[6]   = {-0.7f, -0.7f, -0.7f, -0.7f, -0.7f, -0.7f}; // Tiefe Einstiegsposition (vorher -0.5, jetzt ca. -40 Grad tiefer)

enum SystemState {
  STATE_GOTO_HOME,
  STATE_WAIT_FOR_HOME,
  STATE_GOTO_NORMAL,
  STATE_GOING_NORMAL,
  STATE_RUNNING,
  STATE_GOTO_BASE,
  STATE_GOING_BASE,
  STATE_AT_BASE,
  STATE_WAITING,
  STATE_ERROR
};

SystemState systemState = STATE_WAITING;

// Nicht-blockierender Serieller Puffer für SimTools v3
char serialBuffer[128];
size_t serialBufferIdx = 0;

// Funktionsprototypen
bool ProcessIncomingDataFromSimTools(float rawDataArray[], float normalizedDataArray[]);
float MapFloat(float inputValue, float inputMin, float inputMax, float outputMin, float outputMax);
void ParsePacketToFloatArray(float axisData[], const char* packet);
void CalculateServoAlpha(float normalizedDataArray[], float rotationMatrix[3][3]);
void CalculateRotationMatrix(float normalizedDataArray[], float rotationMatrix[3][3]);
void SetAllMotorIntervals(unsigned long intervalUs);
void UpdateSyncIntervals();
void GoToHomePosition();
bool CheckIfAtHome();
void CalculateMotorDirectionAndPosition();
bool CheckIfMotorIsAtPosition(int index);
void UpdatePWM();

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  if (!mcp.begin_SPI(PIN_CS)) {
    DEBUG_PRINTLN("Fehler: MCP23S17 nicht gefunden!");
    while (1);
  }

  for (int i = 0; i < motorCount; i++) {
    mcp.pinMode(pwmPins[i], OUTPUT);
    mcp.pinMode(directionPins[i], OUTPUT);
    pinMode(inductionSensorPins[i], INPUT);
  }
  mcp.writeGPIOAB(0x0000);

  pinMode(eStopGPIO, INPUT_PULLUP);
  pinMode(startTasterGPIO, INPUT_PULLUP);
  pinMode(stopTasterGPIO, INPUT_PULLUP);

  lastStartState   = digitalRead(startTasterGPIO);
  buttonStateStart = lastStartState;
  lastStopState    = digitalRead(stopTasterGPIO);
  buttonStateStop  = lastStopState;

  pinMode(25, OUTPUT);
  digitalWrite(25, HIGH);

  SetAllMotorIntervals(MOTOR_INTERVAL_HOME_US);
}

void loop() {
  // --- NOT-AUS (E-STOP) ---
  if (digitalRead(eStopGPIO) == HIGH) {
    if (systemState != STATE_ERROR) {
      Serial.println("!!! E-STOP AUSGELOEST !!!");
      systemState       = STATE_ERROR;
      isHomed           = false;
      goToBaseAfterHome = false;
      mcp.writeGPIOAB(0x0000);
    }
  }

  // --- START TASTER ---
  int readingStart = digitalRead(startTasterGPIO);
  if (readingStart != lastStartState) lastDebounceStart = millis();
  if ((millis() - lastDebounceStart) > debounceDelay) {
    if (readingStart != buttonStateStart) {
      buttonStateStart = readingStart;
      if (buttonStateStart == LOW) {
        if (systemState == STATE_WAITING ||
            systemState == STATE_AT_BASE ||
            systemState == STATE_GOING_BASE ||
            (systemState == STATE_ERROR && digitalRead(eStopGPIO) == LOW)) {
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

  // --- STOP TASTER ---
  int readingStop = digitalRead(stopTasterGPIO);
  if (readingStop != lastStopState) lastDebounceStop = millis();
  if ((millis() - lastDebounceStop) > debounceDelay) {
    if (readingStop != buttonStateStop) {
      buttonStateStop = readingStop;
      if (buttonStateStop == HIGH) {
        if (systemState != STATE_ERROR || digitalRead(eStopGPIO) == LOW) {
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

  switch (systemState) {
    case STATE_GOTO_HOME:
      SetAllMotorIntervals(MOTOR_INTERVAL_HOME_US);
      GoToHomePosition();
      systemState = STATE_WAIT_FOR_HOME;
      break;

    case STATE_WAIT_FOR_HOME:
      if (CheckIfAtHome()) {
        isHomed = true;
        while (Serial.available() > 0) Serial.read();
        serialBufferIdx = 0;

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
      for (int i = 0; i < motorCount; i++) {
        motorTargetPosition[i]     = NORMAL_MOTOR_POSITIONS[i];
        lastValidTarget[i]         = NORMAL_MOTOR_POSITIONS[i];
        rawAxisDataArray[i]        = 2048.0f;
        normalizedAxisDataArray[i] = 0.0f;
      }
      CalculateMotorDirectionAndPosition();
      SetAllMotorIntervals(MOTOR_INTERVAL_TRANSIT_US);
      for (int i = 0; i < motorCount; i++) {
        motorActive[i] = !CheckIfMotorIsAtPosition(i);
      }
      systemState = STATE_GOING_NORMAL;
      break;

    case STATE_GOING_NORMAL: {
      bool stillMoving = false;
      for (int i = 0; i < motorCount; i++) {
        if (motorActive[i]) stillMoving = true;
      }
      if (!stillMoving) {
        while (Serial.available() > 0) Serial.read();
        serialBufferIdx = 0;
        SetAllMotorIntervals(MOTOR_INTERVAL_RUNNING_US);
        systemState = STATE_RUNNING;
        DEBUG_PRINTLN("Normalposition erreicht -> Running.");
      }
      break;
    }

    case STATE_RUNNING:
      if (ProcessIncomingDataFromSimTools(rawAxisDataArray, normalizedAxisDataArray)) {
        CalculateServoAlpha(normalizedAxisDataArray, calculatedRotationMatrix);
        CalculateMotorDirectionAndPosition();
        UpdateSyncIntervals();

        for (int i = 0; i < motorCount; i++) {
          motorActive[i] = !CheckIfMotorIsAtPosition(i);
        }
      }
      break;

    case STATE_GOTO_BASE:
      for (int i = 0; i < motorCount; i++) {
        motorTargetPosition[i] = BASE_MOTOR_POSITIONS[i];
        lastValidTarget[i]     = BASE_MOTOR_POSITIONS[i];
      }
      CalculateMotorDirectionAndPosition();
      SetAllMotorIntervals(MOTOR_INTERVAL_TRANSIT_US);
      for (int i = 0; i < motorCount; i++) {
        motorActive[i] = !CheckIfMotorIsAtPosition(i);
      }
      systemState = STATE_GOING_BASE;
      break;

    case STATE_GOING_BASE: {
      bool stillMoving = false;
      for (int i = 0; i < motorCount; i++) {
        if (motorActive[i]) stillMoving = true;
      }
      if (!stillMoving) {
        systemState = STATE_AT_BASE;
        DEBUG_PRINTLN("Einstiegsposition (Base) erreicht.");
      }
      break;
    }

    case STATE_AT_BASE:
    case STATE_WAITING:
      break;

    case STATE_ERROR:
      for (int i = 0; i < motorCount; i++) {
        motorActive[i] = false;
        pwmState[i]    = false;
      }
      break;
  }

  if (systemState != STATE_ERROR && systemState != STATE_WAITING) {
    UpdatePWM();
  }
}

void SetAllMotorIntervals(unsigned long intervalUs) {
  for (int i = 0; i < motorCount; i++) {
    currentMotorIntervalUs[i] = intervalUs;
  }
}

void UpdateSyncIntervals() {
  float maxDelta = 0.0f;
  float deltas[motorCount];

  for (int i = 0; i < motorCount; i++) {
    deltas[i] = fabsf(motorTargetPosition[i] - motorCurrentPosition[i]);
    if (deltas[i] > maxDelta) {
      maxDelta = deltas[i];
    }
  }

  for (int i = 0; i < motorCount; i++) {
    if (deltas[i] > MOTOR_RAD_OFFSET_TOLERANCE && maxDelta > 0.001f) {
      unsigned long scaled = (unsigned long)(MOTOR_INTERVAL_RUNNING_US * (maxDelta / deltas[i]));
      currentMotorIntervalUs[i] = (scaled > MAX_SYNC_INTERVAL_US) ? MAX_SYNC_INTERVAL_US : scaled;
    } else {
      currentMotorIntervalUs[i] = MOTOR_INTERVAL_RUNNING_US;
    }
  }
}

// Nicht-blockierendes Auslesen des neuesten SimTools-Pakets
bool ProcessIncomingDataFromSimTools(float rawDataArray[], float normalizedDataArray[]) {
  bool newPacketReceived = false;

  // Alle verfügbaren Bytes lesen, sodass immer das aktuellste Paket ausgewertet wird (kein Buffer-Lag)
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'X') {
      serialBuffer[serialBufferIdx] = '\0';
      if (serialBufferIdx > 0) {
        ParsePacketToFloatArray(rawDataArray, serialBuffer);
        newPacketReceived = true;
      }
      serialBufferIdx = 0;
    } else if (serialBufferIdx < sizeof(serialBuffer) - 1) {
      serialBuffer[serialBufferIdx++] = c;
    } else {
      serialBufferIdx = 0; // Überlauf-Schutz
    }
  }

  if (!newPacketReceived) return false;

  // --- Korrektes Mapping auf das Geometrie-Koordinatensystem (X=Rechts, Y=Vorne, Z=Oben) ---
  // Axis 1 (Surge: Vor/Zurück) -> Y-Achse [1]
  normalizedDataArray[1] = MapFloat(rawDataArray[0], 0.0f, 4095.0f, -8.0f, 8.0f);

  // Axis 2 (Sway: Rechts/Links) -> X-Achse [0]
  normalizedDataArray[0] = MapFloat(rawDataArray[1], 0.0f, 4095.0f, -8.0f, 8.0f);

  // Axis 3 (Heave: Oben/Unten) -> Z-Achse [2]
  normalizedDataArray[2] = MapFloat(rawDataArray[2], 0.0f, 4095.0f, -7.0f, 7.0f);

  // Axis 4 (Roll: Drehung um Längsachse Y) -> [3]
  normalizedDataArray[3] = MapFloat(rawDataArray[3], 0.0f, 4095.0f, -20.0f, 20.0f) * PI / 180.0f;

  // Axis 5 (Pitch: Drehung um Querachse X) -> [4]
  normalizedDataArray[4] = MapFloat(rawDataArray[4], 0.0f, 4095.0f, -20.0f, 20.0f) * PI / 180.0f;

  // Axis 6 (Yaw: Drehung um Hochachse Z) -> [5]
  normalizedDataArray[5] = MapFloat(rawDataArray[5], 0.0f, 4095.0f, -20.0f, 20.0f) * PI / 180.0f;

  return true;
}

void ParsePacketToFloatArray(float axisData[], const char* packet) {
  int axisIndex = 0;
  const char* ptr = packet;

  while (*ptr != '\0' && axisIndex < 6) {
    if ((*ptr >= '0' && *ptr <= '9') || *ptr == '-' || *ptr == '.') {
      char* endPtr;
      axisData[axisIndex++] = strtof(ptr, &endPtr);
      ptr = endPtr;
    } else {
      ptr++;
    }
  }
  while (axisIndex < 6) {
    axisData[axisIndex++] = 2048.0f;
  }
}

float MapFloat(float inputValue, float inputMin, float inputMax, float outputMin, float outputMax) {
  return outputMin + ((inputValue - inputMin) / (inputMax - inputMin)) * (outputMax - outputMin);
}

// Rotationsmatrix passend zum Geometrie-Koordinatensystem (X=Rechts, Y=Vorne, Z=Oben):
// Roll (phi) dreht um die Y-Achse (Vorne), Pitch (theta) dreht um die X-Achse (Rechts), Yaw (psi) dreht um Z
void CalculateRotationMatrix(float normalizedDataArray[], float rotationMatrix[3][3]) {
  float roll  = normalizedDataArray[3]; // Drehung um Y
  float pitch = normalizedDataArray[4]; // Drehung um X
  float yaw   = normalizedDataArray[5]; // Drehung um Z

  float cy = cosf(yaw),   sy = sinf(yaw);
  float cp = cosf(pitch), sp = sinf(pitch);
  float cr = cosf(roll),  sr = sinf(roll);

  // R = Rz(yaw) * Rx(pitch) * Ry(roll)
  rotationMatrix[0][0] = cy * cr - sy * sp * sr;
  rotationMatrix[0][1] = -sy * cp;
  rotationMatrix[0][2] = cy * sr + sy * sp * cp;

  rotationMatrix[1][0] = sy * cr + cy * sp * sr;
  rotationMatrix[1][1] = cy * cp;
  rotationMatrix[1][2] = sy * sr - cy * sp * cr;

  rotationMatrix[2][0] = -cp * sr;
  rotationMatrix[2][1] = sp;
  rotationMatrix[2][2] = cp * cr;
}

void CalculateServoAlpha(float normalizedDataArray[], float rotationMatrix[3][3]) {
  CalculateRotationMatrix(normalizedDataArray, rotationMatrix);
  const float _2a = 2.0f * SERVOARM_LENGHT;
  const float rodLenSqDiff = (SERVOARM_ARM_LENGHT * SERVOARM_ARM_LENGHT) - (SERVOARM_LENGHT * SERVOARM_LENGHT);

  for (int i = 0; i < 6; i++) {
    // Für gespiegelte Motoren zeigt der Hebel in die entgegengesetzte Tangentialrichtung (+180°)
    float betaRad = SERVO_BETA[i] * PI / 180.0f;
    if (oddMotor[i]) {
      betaRad += PI; // 180° Drehung für die gegensinnig montierten Motoren
    }
    float cosBeta = cosf(betaRad);
    float sinBeta = sinf(betaRad);

    // Transformierter Plattformpunkt (Z-Koordinate der Plattform ist 0)
    float platX = PLATFORM_TO_BASE_DISPLACMENT[0] + normalizedDataArray[0]
                + rotationMatrix[0][0] * PLATFORM_JOINT_COORDINATES[i][0]
                + rotationMatrix[0][1] * PLATFORM_JOINT_COORDINATES[i][1];
    float platY = PLATFORM_TO_BASE_DISPLACMENT[1] + normalizedDataArray[1]
                + rotationMatrix[1][0] * PLATFORM_JOINT_COORDINATES[i][0]
                + rotationMatrix[1][1] * PLATFORM_JOINT_COORDINATES[i][1];
    float platZ = PLATFORM_TO_BASE_DISPLACMENT[2] + normalizedDataArray[2]
                + rotationMatrix[2][0] * PLATFORM_JOINT_COORDINATES[i][0]
                + rotationMatrix[2][1] * PLATFORM_JOINT_COORDINATES[i][1];

    float dx = platX - BASE_SERVO_COORDINATES[i][0];
    float dy = platY - BASE_SERVO_COORDINATES[i][1];
    float dz = platZ - BASE_SERVO_COORDINATES[i][2];

    float segmentLengthSq = dx * dx + dy * dy + dz * dz;

    float ax = _2a * dz;
    float ay = _2a * (cosBeta * dx + sinBeta * dy);
    float r  = sqrtf(ax * ax + ay * ay);

    if (r < 0.0001f) {
      systemState = STATE_ERROR;
      return;
    }

    float x = (segmentLengthSq - rodLenSqDiff) / r;

    // Erreichbarkeitsprüfung VOR dem Clamping
    if (x < -1.05f || x > 1.05f) {
      DEBUG_PRINTLN("WARNUNG: Zielposition ausserhalb Arbeitsraum auf Motor " + String(i));
    }
    x = constrain(x, -1.0f, 1.0f);

    // Lokaler Winkel relativ zur Horizontalen (-PI/2 bis +PI/2, wobei +PI/2 = Oben/Home)
    float servoAlpha = asinf(x) - atan2f(ay, ax);

    float diff = servoAlpha - lastValidTarget[i];
    if (fabsf(diff) > MAX_STEP_CHANGE) {
      servoAlpha = lastValidTarget[i] + (diff > 0.0f ? MAX_STEP_CHANGE : -MAX_STEP_CHANGE);
    }
    lastValidTarget[i]     = servoAlpha;
    motorTargetPosition[i] = servoAlpha;
  }
}

void UpdatePWM() {
  unsigned long nowUs = micros();
  bool portChanged = false;

  for (int i = 0; i < motorCount; i++) {
    if (!motorActive[i]) {
      if (pwmState[i]) {
        pwmState[i] = false;
        portChanged = true;
      }
      continue;
    }

    if (nowUs - lastToggleUs[i] >= currentMotorIntervalUs[i]) {
      lastToggleUs[i] = nowUs;
      pwmState[i] = !pwmState[i];
      portChanged = true;

      if (pwmState[i]) { // Steigende Flanke zählt den Schritt (Puls bleibt voll erhalten)
        if (systemState == STATE_RUNNING || systemState == STATE_GOING_NORMAL || systemState == STATE_GOING_BASE) {
          motorCurrentPosition[i] += motorDirection[i] ? +RAD_PER_SIGNAL : -RAD_PER_SIGNAL;
        }
      } else { // Fallende Flanke: Erst nach vollständig gesendetem HIGH-Puls deaktivieren
        if (systemState == STATE_RUNNING || systemState == STATE_GOING_NORMAL || systemState == STATE_GOING_BASE) {
          if (CheckIfMotorIsAtPosition(i)) {
            motorActive[i] = false;
          }
        }
      }
    }
  }

  // Alle 16 Pins (DIR + STEP) synchron über SPI schreiben (DIR liegt immer vor/mit STEP an)
  if (portChanged) {
    uint16_t gpioState = 0;
    for (int i = 0; i < motorCount; i++) {
      if (motorDirection[i]) {
        gpioState |= (1U << directionPins[i]);
      }
    }
    // Zuerst DIR-Bits sicherstellen, dann STEP-Bits setzen
    for (int i = 0; i < motorCount; i++) {
      if (pwmState[i] && motorActive[i]) {
        gpioState |= (1U << pwmPins[i]);
      }
    }
    mcp.writeGPIOAB(gpioState);
  }
}

void GoToHomePosition() {
  for (int i = 0; i < motorCount; i++) {
    motorActive[i] = true;
    pwmState[i]    = false;

    if (oddMotor[i]) {
      motorDirection[i]       = 1;
      motorCurrentPosition[i] = (PI / 2.0f) + RAD_BEFORE_IND_SENSOR;
    } else {
      motorDirection[i]       = 0;
      motorCurrentPosition[i] = (PI / 2.0f) - RAD_BEFORE_IND_SENSOR;
    }
  }
  // Richtungs-Pins vorab an den Treibern anlegen
  uint16_t dirMask = 0;
  for (int i = 0; i < motorCount; i++) {
    if (motorDirection[i]) dirMask |= (1U << directionPins[i]);
  }
  mcp.writeGPIOAB(dirMask);
}

bool CheckIfAtHome() {
  bool allAtHome = true;

  for (int i = 0; i < motorCount; i++) {
    if (!motorActive[i]) continue;

    if (digitalRead(inductionSensorPins[i])) {
      allAtHome = false;
    } else {
      motorActive[i] = false;
      pwmState[i]    = false;
    }
  }
  return allAtHome;
}

void CalculateMotorDirectionAndPosition() {
  uint16_t gpioState = 0;

  for (int i = 0; i < motorCount; i++) {
    float target = motorTargetPosition[i];

    // Da oddMotor bereits in CalculateServoAlpha über betaRad + PI berücksichtigt wurde,
    // ist target für alle Motoren einheitlich im lokalen Winkelbereich (~0 rad = horizontal, PI/2 = oben).
    // Für !oddMotor transformieren wir lediglich in das Zähl-Koordinatensystem des Encoders/Steppers:
    if (!oddMotor[i]) {
      target = PI - target;
      motorTargetPosition[i] = target;
    }

    if (motorCurrentPosition[i] < target) {
      motorDirection[i] = 1;
    } else {
      motorDirection[i] = 0;
    }

    if (motorDirection[i]) {
      gpioState |= (1U << directionPins[i]);
    }
    if (pwmState[i] && motorActive[i]) {
      gpioState |= (1U << pwmPins[i]);
    }
  }

  // Richtungs-Pins vorab anlegen, damit DIR vor der nächsten STEP-Flanke stabil ist
  mcp.writeGPIOAB(gpioState);
}

bool CheckIfMotorIsAtPosition(int index) {
  return fabsf(motorCurrentPosition[index] - motorTargetPosition[index]) <= MOTOR_RAD_OFFSET_TOLERANCE;
}