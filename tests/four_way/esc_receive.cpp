#include <array>
#include <cassert>
#include <cstdio>
#include <deque>

#include "Arduino.h"
#include "BitBangSerial.h"
#include "ESC_Serial.h"
#include "Global.h"

static_assert(NUM_ESC == 4 && ESC_PIN[0] == 16, "ESP32 defaults");
uint8_t g_cur_pin = ESC_PIN[0];
bool Enable4Way = true;

static constexpr int16_t idle = BB_RX_TIMEOUT;
static constexpr int16_t framingError = BB_RX_FRAMING_ERROR;
static std::deque<int16_t> input;
static uint32_t clockUs = 0;

uint32_t micros() { return clockUs; }
void bbInit(uint8_t) {}
void bbSetOutput(uint8_t) {}
void bbSetInput(uint8_t) {}
void bbWriteByte(uint8_t, uint8_t) {}

int16_t bbReadByte(uint8_t pin, uint32_t timeoutUs) {
  assert(pin == ESC_PIN[0]);
  if (input.empty()) {
    clockUs += timeoutUs;
    return idle;
  }
  const auto result = input.front();
  input.pop_front();
  clockUs += result == idle ? timeoutUs : 10 * BB_BIT_TIME_US;
  return result;
}

int main() {
  std::array<uint8_t, 260> reply{};
  input = {0x30, idle};
  assert(GetESC(reply.data(), 20, reply.size()) == 1 && reply[0] == 0x30);

  // Reject a corrupted reply even if its decoded prefix looks like success.
  // Its unread tail cannot be mistaken for the next command's ACK.
  input = {0x30, framingError, 0x30, idle, 0xc1, idle};
  assert(GetESC(reply.data(), 20, reply.size()) == 0);
  assert(GetESC(reply.data(), 20, reply.size()) == 1 && reply[0] == 0xc1);

  input = {framingError, 0x30, idle, 0x42, idle};
  assert(GetESC(reply.data(), 20, reply.size()) == 0);
  assert(GetESC(reply.data(), 20, reply.size()) == 1 && reply[0] == 0x42);

  input.assign(1000, framingError);
  const uint32_t startUs = micros();
  assert(GetESC(reply.data(), 20, reply.size()) == 0);
  assert(micros() - startUs < 150000);
  assert(!input.empty());

  input.assign(259, 0x42);
  input.push_back(idle);
  assert(GetESC(reply.data(), 50, reply.size()) == 259);

  std::puts("ESC frame reception tests passed");
}
