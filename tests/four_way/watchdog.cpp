#include <algorithm>
#include <cassert>
#include <cstdio>
#include "Arduino.h"
#include "BitBangSerial.h"
#include "ESC_Serial.h"
#include "Global.h"
#include "serial_comm.h"
#include <deque>
#include <vector>

static uint32_t now, previous, worst, feeds;
enum Line { Idle, Low, Data };
static Line line = Idle;
static int bit;
uint32_t micros() { return now += 3; }
void delay(unsigned long ms) { now += 1000u * ms; }
void watchdog_update() {
  worst = std::max(worst, now - previous);
  previous = now;
  ++feeds;
}
int digitalRead(uint8_t) {
  if (line == Data) return (++bit % 11) == 0; // start edge, start, eight zero bits, stop
  return line == Idle;
}
static void start(uint32_t t = 0) {
  now = previous = t;
  worst = feeds = bit = 0;
}
static bool check(const char* name) {
  worst = std::max(worst, now - previous); // include both ends of the wait
  std::printf("%s: %u feeds, worst gap %u us\n", name, feeds, worst);
  return feeds > 0 && worst <= 50000;
}
UsbHost Serial;
static std::deque<uint8_t> input;
static std::vector<uint8_t> output;
static uint32_t stalledUntil;
size_t UsbHost::available() { return input.size(); }
uint8_t UsbHost::read() {
  const uint8_t b = input.front();
  input.pop_front();
  return b;
}
int UsbHost::availableForWrite() { return now < stalledUntil ? 0 : 13; }
size_t UsbHost::write(const uint8_t* bytes, size_t count) {
  assert(count <= size_t(availableForWrite()));
  const size_t n = std::min<size_t>(count, 7); // Short write after availability check.
  output.insert(output.end(), bytes, bytes + n);
  return n;
}
uint8_t MSP_Check(uint8_t*, uint8_t) { return 6; }
uint16_t Check_4Way(uint8_t* data) {
  for (unsigned i=0; i<264; ++i) data[i] = uint8_t(i);
  return 264;
}

int main() {
  for (uint32_t initial : {0u, UINT32_MAX - 5000u}) {
    start(initial);
    assert(bbReadByte(6, 600000) == BB_RX_TIMEOUT);
    assert(now - initial >= 600000 && now - initial < 600020);
    if (!check("600 ms, 3 us ticks")) return 1;
  }
  start();
  escResetPulse();
  assert(now >= 302000);
  if (!check("reset pulse")) return 1;
  uint8_t bytes[259]{};
  start();
  SendESC(bytes, 256);
  if (!check("full transmit")) return 1;
  start();
  line = Data;
  assert(GetESC(bytes, 50, sizeof(bytes)) == sizeof(bytes));
  if (!check("full receive")) return 1;
  start();
  line = Low;
  assert(GetESC(bytes, 50, sizeof(bytes)) == 0);
  if (!check("stuck-low discard")) return 1;
  start();
  Enable4Way = true;
  stalledUntil = 150000;
  input = {'/', 0x3a, 0, 0, 1, 0, 0, 0};
  assert(process_serial() && output.size() == 264);
  for (unsigned i=0; i<264; ++i) assert(output[i] == uint8_t(i));
  if (!check("USB backpressure")) return 1;
  start();
  output.clear();
  stalledUntil = 500000;
  input = {'/', 0x3a, 0, 0, 1, 0, 0, 0};
  assert(process_serial() && output.empty() && now < 252000);
  if (!check("USB disconnected")) return 1;
  start();
  Enable4Way = false;
  input = {'$', 'M', '<', 0, 1, 1};
  assert(process_serial() && output.empty() && now < 1000);

}
