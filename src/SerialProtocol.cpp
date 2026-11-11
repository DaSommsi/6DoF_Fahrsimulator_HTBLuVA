#include "SerialProtocol.h"
#include <math.h>
#include <stdlib.h>

/**
 * Initializes the non-blocking serial protocol parser.
 */
SerialProtocol::SerialProtocol() : _bufferIndex(0) {
  _buffer[0] = '\0';
}

/**
 * Flushes all unread bytes from the UART hardware buffer to prevent motion lag.
 */
void SerialProtocol::clearBuffer() {
  while (Serial.available() > 0) {
    Serial.read();
  }

  _bufferIndex = 0;
  _buffer[0]   = '\0';
}

/**
 * Drains the UART buffer and extracts the most recent complete angle packet.
 */
bool SerialProtocol::readTargetAngles(float targetAnglesRad[MOTOR_COUNT]) {
  bool hasValidPacket = false;

  while (Serial.available() > 0) {
    char incomingChar = static_cast<char>(Serial.read());

    if (incomingChar == 'X' || incomingChar == '\n') {
      _buffer[_bufferIndex] = '\0';

      if (_bufferIndex > 0) {
        if (parseAnglePacket(_buffer, targetAnglesRad)) {
          hasValidPacket = true;
        }
      }

      _bufferIndex = 0;
    } else if (_bufferIndex < BUFFER_SIZE - 1) {
      _buffer[_bufferIndex++] = incomingChar;
    } else {
      // Reset on overflow to prevent corrupted frame parsing
      _bufferIndex = 0;
    }
  }

  return hasValidPacket;
}

/**
 * Parses 6 comma-separated radian values and clamps them to safe mechanical bounds.
 */
bool SerialProtocol::parseAnglePacket(const char* packet, float targetAnglesRad[MOTOR_COUNT]) {
  const char* cursor = packet;

  // Skip optional 'A' packet header and leading whitespace
  while (*cursor == ' ' || *cursor == '\r' || *cursor == '\t' || *cursor == 'A' || *cursor == 'a') {
    cursor++;
  }

  float parsedValues[MOTOR_COUNT];
  int axisIndex = 0;

  while (*cursor != '\0' && axisIndex < MOTOR_COUNT) {
    if ((*cursor >= '0' && *cursor <= '9') || *cursor == '-' || *cursor == '+' || *cursor == '.') {
      char* endPtr = nullptr;
      float value  = strtof(cursor, &endPtr);

      if (endPtr == cursor || isnan(value) || isinf(value)) {
        return false;
      }

      parsedValues[axisIndex++] = constrain(value, MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
      cursor = endPtr;
    } else {
      cursor++;
    }
  }

  if (axisIndex != MOTOR_COUNT) {
    return false;
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    targetAnglesRad[i] = parsedValues[i];
  }

  return true;
}
