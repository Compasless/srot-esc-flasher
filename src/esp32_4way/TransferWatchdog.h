#pragma once
#include <Arduino.h>

#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350)
#include "hardware/watchdog.h"
#define SROT_4WAY_PICO 1
#else
#define SROT_4WAY_PICO 0
#endif

// A frame or discard can span hundreds of short byte polls. Keep one
// elapsed-time budget across the whole operation, outside bit sampling.
class TransferWatchdog {
#if SROT_4WAY_PICO
  uint32_t fed = micros();
#endif
public:
  void poll() {
#if SROT_4WAY_PICO
    const uint32_t now = micros();
    if (now - fed >= 20000u) {
      watchdog_update();
      fed = now;
    }
#endif
  }
};
