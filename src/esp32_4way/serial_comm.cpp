#include <Arduino.h>
#include "Global.h"
#include "serial_comm.h"
#include "MSP.h"
#include "4Way.h"

bool process_serial(bool (*admit)()) {
  static uint16_t used = 0, expected = 0;
  static uint32_t last = 0;
  if (used && uint32_t(micros() - last) > 250000u) used = expected = 0;
  // Bound work on the DShot core, including with a continuously noisy host.
  for (unsigned budget = 64; budget && Serial.available(); --budget) {
    const uint8_t b = Serial.read();
    if (!used && b != (Enable4Way ? '/' : '$')) continue;
    if (!Enable4Way && ((used == 1 && b != 'M') || (used == 2 && b != '<'))) {
      used = expected = 0;
      if (b != '$') continue;
    }
    last = micros();
    serial_rx[used++] = b;
    if (Enable4Way && used == 5) expected = 7 + (b ? b : 256);
    if (!Enable4Way && used == 4) expected = 6 + b;
    if (!expected || used < expected) continue;
    const uint16_t length = used;
    used = expected = 0;
    uint16_t reply = 0;
    if (Enable4Way) {
      reply = Check_4Way(serial_rx);
    } else {
      uint8_t checksum = 0;
      for (unsigned i=3; i<length; ++i) checksum ^= serial_rx[i];
      if (checksum) return true;
      const bool request = serial_rx[4] == MSP_SET_4WAY_IF;
      const bool legacy = length == 6;
      const bool fourWay = request && length == 8 && serial_rx[5] == 0xff;
      if ((!legacy && !fourWay) || (request && admit && !admit())) {
        serial_rx[2] = '!';
        serial_rx[3] = 0;
        serial_rx[5] = serial_rx[4];
        reply = 6;
      } else {
        serial_rx[3] = 0;
        serial_rx[5] = serial_rx[4];
        reply = MSP_Check(serial_rx, 6);
      }
    }
    if (reply) Serial.write(serial_rx, reply);
    return true;
  }
  return used != 0;
}
