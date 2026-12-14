#include <array>
#include <cassert>
#include <cstdio>
#include "Arduino.h"
#include "MSP.h"
#include "serial_comm.h"

HostSerial Serial;
bool Enable4Way = false;
uint32_t micros() {return 1;}
uint8_t serial_rx[300]{};
static unsigned starts = 0;
void InitSerialOutput() { ++starts; }
uint16_t Check_4Way(uint8_t*) { assert(false); return 0; }

static std::array<uint8_t, 300> request(uint8_t command) {
  std::array<uint8_t, 300> bytes{};
  bytes[0] = '$'; bytes[1] = 'M'; bytes[2] = '<';
  bytes[4] = bytes[5] = command;
  return bytes;
}

static void checkReply(const uint8_t* bytes, unsigned size, uint8_t direction, uint8_t command) {
  assert(size >= 6 && size == unsigned(bytes[3]) + 6);
  assert(bytes[0] == '$' && bytes[1] == 'M' && bytes[2] == direction && bytes[4] == command);
  uint8_t checksum = 0;
  for (unsigned i = 3; i < size; ++i) checksum ^= bytes[i];
  assert(checksum == 0);
}

int main() {
  for (uint8_t command : {MSP_API_VERSION, MSP_FC_VARIANT, MSP_MOTOR_CONFIG, MSP_SET_4WAY_IF}) {
    auto bytes = request(command);
    const auto size = MSP_Check(bytes.data(), 6);
    checkReply(bytes.data(), size, '>', command);
  }
  assert(starts == 1);
  auto bytes = request(0x7f);
  assert(MSP_Check(bytes.data(), 6) == 6);
  checkReply(bytes.data(), 6, '!', 0x7f);
  for (uint8_t size = 0; size < 6; ++size) {
    bytes = request(MSP_SET_4WAY_IF);
    const auto before = bytes;
    assert(MSP_Check(bytes.data(), size) == 0 && bytes == before);
  }
  bytes = request(MSP_SET_4WAY_IF);
  bytes[5] ^= 1;
  assert(MSP_Check(bytes.data(), 6) == 0 && starts == 1);
  bytes = request(MSP_SET_4WAY_IF);
  bytes[2] = '>';
  assert(MSP_Check(bytes.data(), 6) == 0 && starts == 1);

  // The normal serial entry point retains a fragmented request until its CRC arrives.
  bytes = request(MSP_SET_4WAY_IF);
  Serial.input.insert(Serial.input.end(), bytes.begin(), bytes.begin() + 5);
  process_serial();
  assert(Serial.output.empty() && starts == 1);
  Serial.input.push_back(bytes[5]);
  process_serial();
  checkReply(Serial.output.data(), Serial.output.size(), '>', MSP_SET_4WAY_IF);
  assert(starts == 2);
  Serial.output.clear();
  bytes = request(0x7f);
  Serial.input.insert(Serial.input.end(), bytes.begin(), bytes.begin() + 6);
  process_serial();
  checkReply(Serial.output.data(), Serial.output.size(), '!', 0x7f);
  Serial.output.clear();
  bytes = request(MSP_SET_4WAY_IF);
  Serial.input.insert(Serial.input.end(), bytes.begin(), bytes.begin()+6);
  process_serial([] {return false;});
  checkReply(Serial.output.data(), Serial.output.size(), '!', MSP_SET_4WAY_IF);
  assert(starts==2);
  Serial.output.clear();
  Serial.input = {'/',0x37,0,0,1,0,1,1};
  process_serial(); // no raw 4-way dispatch before entry
  assert(Serial.output.empty());
  Serial.input = {'$', 'M', '<', 2, 245, 255, 0, 2^245^255};
  process_serial([] {return true;});
  checkReply(Serial.output.data(), Serial.output.size(), '>', MSP_SET_4WAY_IF);
  assert(starts==3 && Serial.output[5]==4);
  std::puts("MSP request validation, error framing and fragmented serial entry PASS");
}
