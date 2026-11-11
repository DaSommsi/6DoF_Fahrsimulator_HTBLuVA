#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <Arduino.h>
#include "Config.h"

/**
 * Holds parsed commands and configuration updates received from the PC GUI in a single poll cycle.
 */
struct SerialCommandEvents {
  bool hasTargetAngles;
  float targetAnglesRad[MOTOR_COUNT];

  bool hasSpeedConfig;
  unsigned long runningIntervalUs;
  unsigned long transitIntervalUs;
  unsigned long homeIntervalUs;

  bool hasPositionConfig;
  float normalAngleRad;
  float baseAngleRad;

  bool remoteStartRequested;
  bool remoteStopRequested;
  bool statusRequested;
};

/**
 * Non-blocking serial parser for receiving 6 target motor angles, live speed/position
 * configurations, and remote Start/Stop commands from the PC GUI.
 *
 * Supported packet formats (terminated by 'X' or '\n'):
 * - "A<w0>,<w1>,<w2>,<w3>,<w4>,<w5>X" : 6 target angles in radians
 * - "S<runningUs>,<transitUs>,<homeUs>X" : Step intervals in microseconds
 * - "P<normalRad>,<baseRad>X" : Normal and Base (entry/exit) positions in radians
 * - "CSTARTX" : Trigger Start sequence
 * - "CSTOPX"  : Trigger Stop (go to Base) sequence
 * - "CSTATX"  : Request immediate status telemetry frame
 */
class SerialProtocol {
public:
  SerialProtocol();

  /**
   * Clears both the hardware UART receive buffer and the internal line buffer.
   */
  void clearBuffer();

  /**
   * Reads available serial bytes and parses all complete packets into outEvents.
   */
  void pollIncoming(SerialCommandEvents& outEvents);

private:
  static constexpr size_t BUFFER_SIZE = 128;

  char _buffer[BUFFER_SIZE];
  size_t _bufferIndex;

  void dispatchPacket(const char* packet, SerialCommandEvents& outEvents);
  bool parseFloatList(const char* cursor, float* outValues, int expectedCount);
};

#endif // SERIAL_PROTOCOL_H
