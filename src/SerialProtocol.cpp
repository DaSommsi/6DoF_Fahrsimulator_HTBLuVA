#include "SerialProtocol.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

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
 * Drains the UART buffer and extracts all complete packets received since the last call.
 */
void SerialProtocol::pollIncoming(SerialCommandEvents& outEvents) {
  outEvents.hasTargetAngles      = false;
  outEvents.hasSpeedConfig       = false;
  outEvents.hasPositionConfig    = false;
  outEvents.remoteStartRequested = false;
  outEvents.remoteStopRequested  = false;
  outEvents.statusRequested      = false;

  while (Serial.available() > 0) {
    char incomingChar = static_cast<char>(Serial.read());

    if (incomingChar == 'X' || incomingChar == '\n') {
      _buffer[_bufferIndex] = '\0';

      if (_bufferIndex > 0) {
        dispatchPacket(_buffer, outEvents);
      }

      _bufferIndex = 0;
    } else if (_bufferIndex < BUFFER_SIZE - 1) {
      _buffer[_bufferIndex++] = incomingChar;
    } else {
      // Reset on overflow to prevent corrupted frame parsing
      _bufferIndex = 0;
    }
  }
}

/**
 * Routes a null-terminated packet string to the corresponding handler based on its prefix.
 */
void SerialProtocol::dispatchPacket(const char* packet, SerialCommandEvents& outEvents) {
  const char* cursor = packet;

  while (*cursor == ' ' || *cursor == '\r' || *cursor == '\t') {
    cursor++;
  }

  if (*cursor == '\0') {
    return;
  }

  char prefix = *cursor;

  if (prefix == 'C' || prefix == 'c') {
    cursor++;
    if (strncmp(cursor, "START", 5) == 0) {
      outEvents.remoteStartRequested = true;
    } else if (strncmp(cursor, "STOP", 4) == 0) {
      outEvents.remoteStopRequested = true;
    } else if (strncmp(cursor, "STAT", 4) == 0) {
      outEvents.statusRequested = true;
    }
    return;
  }

  if (prefix == 'S' || prefix == 's') {
    float speedValues[3];
    if (parseFloatList(cursor + 1, speedValues, 3)) {
      outEvents.hasSpeedConfig    = true;
      outEvents.runningIntervalUs = static_cast<unsigned long>(constrain(speedValues[0], 1000.0f, 30000.0f));
      outEvents.transitIntervalUs = static_cast<unsigned long>(constrain(speedValues[1], 1200.0f, 30000.0f));
      outEvents.homeIntervalUs    = static_cast<unsigned long>(constrain(speedValues[2], 2000.0f, 30000.0f));
    }
    return;
  }

  if (prefix == 'P' || prefix == 'p') {
    float posValues[2];
    if (parseFloatList(cursor + 1, posValues, 2)) {
      outEvents.hasPositionConfig = true;
      outEvents.normalAngleRad    = constrain(posValues[0], MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
      outEvents.baseAngleRad      = constrain(posValues[1], MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
    }
    return;
  }

  if (prefix == 'A' || prefix == 'a') {
    cursor++;
  }

  float parsedAngles[MOTOR_COUNT];
  if (parseFloatList(cursor, parsedAngles, MOTOR_COUNT)) {
    for (int i = 0; i < MOTOR_COUNT; i++) {
      outEvents.targetAnglesRad[i] = constrain(parsedAngles[i], MIN_SAFE_ANGLE_RAD, MAX_SAFE_ANGLE_RAD);
    }
    outEvents.hasTargetAngles = true;
  }
}

/**
 * Parses a fixed number of comma-separated floating-point numbers from cursor.
 */
bool SerialProtocol::parseFloatList(const char* cursor, float* outValues, int expectedCount) {
  int parsedCount = 0;

  while (*cursor != '\0' && parsedCount < expectedCount) {
    if ((*cursor >= '0' && *cursor <= '9') || *cursor == '-' || *cursor == '+' || *cursor == '.') {
      char* endPtr = nullptr;
      float value  = strtof(cursor, &endPtr);

      if (endPtr == cursor || isnan(value) || isinf(value)) {
        return false;
      }

      outValues[parsedCount++] = value;
      cursor = endPtr;
    } else {
      cursor++;
    }
  }

  return (parsedCount == expectedCount);
}
