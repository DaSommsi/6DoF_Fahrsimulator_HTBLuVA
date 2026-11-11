#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H

#include <Arduino.h>
#include "Config.h"

/**
 * Non-blocking serial parser for receiving 6 target motor angles in radians.
 * Expected packet format: "A<w0>,<w1>,<w2>,<w3>,<w4>,<w5>X"
 */
class SerialProtocol {
public:
  SerialProtocol();

  /**
   * Clears both the hardware UART receive buffer and the internal line buffer.
   */
  void clearBuffer();

  /**
   * Reads available serial bytes and parses the latest complete angle packet.
   */
  bool readTargetAngles(float targetAnglesRad[MOTOR_COUNT]);

private:
  static constexpr size_t BUFFER_SIZE = 128;

  char _buffer[BUFFER_SIZE];
  size_t _bufferIndex;

  bool parseAnglePacket(const char* packet, float targetAnglesRad[MOTOR_COUNT]);
};

#endif // SERIAL_PROTOCOL_H
