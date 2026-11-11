#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// Uncomment to enable serial debug output
// #define DEBUG_MODE 1

#ifdef DEBUG_MODE
  #define DEBUG_PRINT(x) Serial.print(x)
  #define DEBUG_PRINTLN(x) Serial.println(x)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
#endif

// ============================================================================
// SPI & HARDWARE PINS
// ============================================================================
constexpr int PIN_MISO = 12;
constexpr int PIN_MOSI = 13;
constexpr int PIN_SCK  = 14;
constexpr int PIN_CS   = 15;

constexpr int E_STOP_GPIO       = 21;
constexpr int STOP_BUTTON_GPIO  = 22;
constexpr int START_BUTTON_GPIO = 23;
constexpr int STATUS_LED_GPIO   = 25;

constexpr unsigned long DEBOUNCE_DELAY_MS = 50UL;
constexpr unsigned long SERIAL_BAUD_RATE  = 115200UL;

// ============================================================================
// MOTOR CONFIGURATION
// ============================================================================
constexpr int MOTOR_COUNT = 6;

constexpr int PWM_PINS[MOTOR_COUNT]              = {0, 1, 2, 3, 4, 5};     // MCP23S17 GPA0-GPA5
constexpr int DIRECTION_PINS[MOTOR_COUNT]        = {6, 7, 8, 9, 10, 11};   // MCP23S17 GPA6-GPB3
constexpr int INDUCTION_SENSOR_PINS[MOTOR_COUNT] = {33, 32, 35, 34, 39, 36};
constexpr int ODD_MOTOR[MOTOR_COUNT]             = {1, 0, 1, 0, 1, 0};

// ============================================================================
// SPEED SETTINGS (in microseconds - smaller value = faster movement)
// ============================================================================
constexpr unsigned long MOTOR_INTERVAL_HOME_US    = 6000UL;  // Homing speed towards sensors
constexpr unsigned long MOTOR_INTERVAL_TRANSIT_US = 3000UL;  // Transit speed to Normal & Base positions
constexpr unsigned long MOTOR_INTERVAL_RUNNING_US = 2500UL;  // Base running interval (200 Hz)
constexpr unsigned long MAX_SYNC_INTERVAL_US      = 25000UL; // Max interval cap for synchronized axes

// ============================================================================
// STEP RESOLUTION & SAFETY LIMITS (in radians)
// ============================================================================
constexpr float MOTOR_MAX_STEP_RESOLUTION  = 500000.0f;
constexpr float MOTOR_STEPS_PER_SIGNAL     = 250.0f;
constexpr float RAD_PER_SIGNAL             = (MOTOR_STEPS_PER_SIGNAL / MOTOR_MAX_STEP_RESOLUTION) * 2.0f * PI;
constexpr float MOTOR_RAD_OFFSET_TOLERANCE = 1.0f * PI / 180.0f;
constexpr float RAD_BEFORE_IND_SENSOR      = 5.0f * PI / 180.0f;

constexpr float MAX_STEP_CHANGE_RAD = 0.20f;  // Max target jump per packet in radians
constexpr float MIN_SAFE_ANGLE_RAD  = -0.95f; // Lower mechanical limit in local servo frame
constexpr float MAX_SAFE_ANGLE_RAD  = 1.55f;  // Upper mechanical limit in local servo frame

// ============================================================================
// PLATFORM POSITIONS (in radians, local servo angle: 0.0 = horizontal)
// ============================================================================
constexpr float NORMAL_MOTOR_POSITIONS[MOTOR_COUNT] = { 0.1f,  0.1f,  0.1f,  0.1f,  0.1f,  0.1f};
constexpr float BASE_MOTOR_POSITIONS[MOTOR_COUNT]   = {-0.7f, -0.7f, -0.7f, -0.7f, -0.7f, -0.7f};

/**
 * Operating states of the 6DoF platform state machine.
 */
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

#endif // CONFIG_H
