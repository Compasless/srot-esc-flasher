#include <algorithm>
#include <array>
#include <cassert>
#include <cstdio>
#include <vector>

#include "Arduino.h"
#include "4Way.h"
#include "ESC_Serial.h"
#include "Global.h"

bool Enable4Way = true;

using Bytes = std::vector<uint8_t>;

static std::vector<Bytes> sent;
static std::vector<Bytes> scriptedReplies;
static std::vector<uint16_t> receiveWaits;

void InitSerialOutput() {}
static unsigned deinits = 0;
static std::vector<uint8_t> selected;
void DeinitSerialOutput() { ++deinits; }
void selectEsc(uint8_t idx) { selected.push_back(idx); }

uint16_t SendESC(uint8_t data[], uint16_t size, bool) {
  const uint16_t length = size == 0 ? 256 : size;
  sent.emplace_back(data, data + length);
  return 0;
}

uint16_t SendESC(uint8_t data[], uint16_t size) {
  return SendESC(data, size, true);
}

uint16_t GetESC(uint8_t data[], uint16_t wait, uint16_t capacity) {
  const auto index = receiveWaits.size();
  receiveWaits.push_back(wait);
  if (index == scriptedReplies.size()) return 0;
  assert(index < scriptedReplies.size());
  const auto& reply = scriptedReplies[index];
  assert(reply.size() <= capacity);
  std::copy(reply.begin(), reply.end(), data);
  return static_cast<uint16_t>(reply.size());
}

uint16_t ByteCrc(uint8_t, uint16_t crc) {
  return crc;
}

static uint16_t crcOf(const uint8_t* bytes, size_t size) {
  uint16_t crc = 0;
  for (size_t index = 0; index < size; ++index) {
    crc = _crc_xmodem_update(crc, bytes[index]);
  }
  return crc;
}

static uint8_t request(uint8_t command, uint16_t address, const Bytes& payload,
                       const std::vector<Bytes>& replies, bool corruptCrc = false) {
  assert(!payload.empty() && payload.size() <= 256);
  sent.clear();
  receiveWaits.clear();
  scriptedReplies = replies;

  std::array<uint8_t, 320> packet{};
  packet[0] = cmd_Local_Escape;
  packet[1] = command;
  packet[2] = address >> 8;
  packet[3] = address & 0xff;
  packet[4] = static_cast<uint8_t>(payload.size());
  std::copy(payload.begin(), payload.end(), packet.begin() + 5);
  const size_t frameLength = 5 + payload.size();
  const uint16_t requestCrc = crcOf(packet.data(), frameLength) ^ (corruptCrc ? 1 : 0);
  packet[frameLength] = requestCrc >> 8;
  packet[frameLength + 1] = requestCrc & 0xff;

  assert(Check_4Way(packet.data()) == 9);
  assert(packet[0] == cmd_Remote_Escape && packet[1] == command);
  assert(packet[4] == 1 && crcOf(packet.data(), 9) == 0);
  return packet[6];
}

int main() {
  const Bytes ok{brSUCCESS};
  const Bytes nack{brERRORCOMMAND};
  const Bytes malformed{brSUCCESS, brSUCCESS};
  const Bytes eraseAddress{CMD_SET_ADDRESS, 0, 0x02, 0};
  const Bytes writeAddress{CMD_SET_ADDRESS, 0, 0x18, 0x40};
  const Bytes erase{CMD_ERASE_FLASH, 1};
  const Bytes program{CMD_PROG_FLASH, 1};
  const Bytes data{0xaa, 0x78};
  const Bytes buffer{CMD_SET_BUFFER, 0, 0, 2};

  assert(request(cmd_InterfaceSetMode, 0, {imSIL_BLB}, {}) == ACK_OK);
  for (const auto& rejected : {Bytes{}, nack, malformed}) {
    assert(request(cmd_DevicePageErase, 0, {1}, {rejected}) == ACK_D_GENERAL_ERROR);
    assert((sent == std::vector<Bytes>{eraseAddress}));
    assert((receiveWaits == std::vector<uint16_t>{20}));

    assert(request(cmd_DeviceWrite, 0x1840, data, {rejected}) == ACK_D_GENERAL_ERROR);
    assert((sent == std::vector<Bytes>{writeAddress}));
    assert((receiveWaits == std::vector<uint16_t>{20}));

    assert(request(cmd_DeviceWrite, 0x1840, data, {ok, rejected}) == ACK_D_GENERAL_ERROR);
    assert((sent == std::vector<Bytes>{writeAddress, buffer, data}));
    assert((receiveWaits == std::vector<uint16_t>{20, 150}));
  }

  assert(request(cmd_DevicePageErase, 0, {1}, {ok, ok}) == ACK_OK);
  assert((sent == std::vector<Bytes>{eraseAddress, erase}));
  assert((receiveWaits == std::vector<uint16_t>{20, 600}));
  assert(request(cmd_DevicePageErase, 0, {1}, {ok, nack}) == ACK_D_GENERAL_ERROR);

  assert(request(cmd_DeviceWrite, 0x1840, data, {ok, ok, ok}) == ACK_OK);
  assert((sent == std::vector<Bytes>{writeAddress, buffer, data, program}));
  assert((receiveWaits == std::vector<uint16_t>{20, 150, 600}));
  assert(request(cmd_DeviceWrite, 0x1840, data, {ok, ok, nack}) == ACK_D_GENERAL_ERROR);

  const Bytes fullPage(256, 0x5a);
  assert(request(cmd_DeviceWrite, 0x1840, fullPage, {ok, ok, ok}) == ACK_OK);
  assert((sent == std::vector<Bytes>{writeAddress, {CMD_SET_BUFFER, 0, 1, 0}, fullPage, program}));

  assert(request(cmd_InterfaceSetMode, 0, {imARM_BLB}, {}) == ACK_OK);
  assert(request(cmd_DevicePageErase, 0, {1}, {ok, ok}) == ACK_OK);
  assert((sent == std::vector<Bytes>{{CMD_SET_ADDRESS, 0, 0x04, 0}, erase}));

  const Bytes keepAlive{CMD_KEEP_ALIVE, 0};
  for (const auto& rejected : {Bytes{}, ok, Bytes{brERRORCRC}, Bytes{brERRORCOMMAND, brSUCCESS}}) {
    assert(request(cmd_InterfaceTestAlive, 0, {0}, {rejected}) == ACK_D_GENERAL_ERROR);
    assert((sent == std::vector<Bytes>{keepAlive}));
    assert((receiveWaits == std::vector<uint16_t>{20}));
  }
  assert(request(cmd_InterfaceTestAlive, 0, {0}, {nack}) == ACK_OK);
  assert((sent == std::vector<Bytes>{keepAlive}));
  Enable4Way = false;
  assert(request(cmd_InterfaceTestAlive, 0, {0}, {nack}) == ACK_D_GENERAL_ERROR);
  assert(sent.empty() && receiveWaits.empty());

  Enable4Way = true;
  for (uint8_t mode : {imARM_BLB, imSIL_BLB, imATM_BLB}) {
    assert(request(cmd_InterfaceSetMode, 0, {mode}, {}) == ACK_OK);
    assert(request(cmd_DeviceVerify, 0x1840, data, {}) == ACK_I_INVALID_CMD);
    assert(sent.empty() && receiveWaits.empty());
  }

  for (uint8_t command : {cmd_DevicePageErase, cmd_DeviceWrite, 0x50}) {
    const uint16_t address = 0x1840;
    assert(request(command, address, data, {}, true) == ACK_I_INVALID_CRC);
    assert(sent.empty() && receiveWaits.empty());
  }

  // A host that leaves without a DeviceReset per ESC must not strand them in
  // their bootloaders: the exit itself restarts every one.
  selected.clear();
  assert(request(cmd_InterfaceExit, 0, {0}, {}) == ACK_OK);
  assert(selected.size() == NUM_ESC);
  for (uint8_t esc = 0; esc < NUM_ESC; ++esc) assert(selected[esc] == esc);
  assert((sent == std::vector<Bytes>(NUM_ESC, Bytes{RestartBootloader, 0})));
  assert(receiveWaits.empty() && deinits == 1);

  std::puts("4-way flash ACK tests passed");
}
