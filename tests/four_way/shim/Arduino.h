#pragma once

#include <cstddef>
#include <cstdint>

inline void delay(unsigned long) {}
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t, uint8_t) {}

constexpr uint8_t LOW = 0;
constexpr uint8_t HIGH = 1;
constexpr uint8_t OUTPUT = 1;

uint32_t micros();

#ifdef SROT_MSP_SERIAL_TEST
#include <deque>
#include <vector>
struct HostSerial {
  std::deque<uint8_t> input;
  std::vector<uint8_t> output;
  size_t available() const { return input.size(); }
  uint8_t read() { const auto byte = input.front(); input.pop_front(); return byte; }
  void write(const uint8_t* b, size_t n) { output.insert(output.end(), b, b+n); }
};
extern HostSerial Serial;
#endif
