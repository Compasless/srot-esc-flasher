#pragma once
#include <stdint.h>

#ifndef SROT_ESC_PINS
#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350)
#define SROT_ESC_PINS 6,7,8,9,10,11,12
#else
#define SROT_ESC_PINS 16,17,18,19
#endif
#endif
static constexpr uint8_t ESC_PIN[] = { SROT_ESC_PINS };
static constexpr uint8_t NUM_ESC = sizeof(ESC_PIN);
static_assert(NUM_ESC > 0 && NUM_ESC <= 8, "MSP exposes 1..8 motors");
constexpr bool uniqueEscPins(unsigned a, unsigned b) {
  return a >= NUM_ESC ? true : b >= NUM_ESC ? uniqueEscPins(a+1, a+2) :
    ESC_PIN[a] != ESC_PIN[b] && uniqueEscPins(a, b+1);
}
static_assert(uniqueEscPins(0,1), "Duplicate ESC pins");
extern uint8_t g_cur_pin;
extern uint8_t serial_rx[300];
extern bool Enable4Way;
