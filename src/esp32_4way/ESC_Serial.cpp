#include <Arduino.h>
#include "TransferWatchdog.h"
#include "Global.h"             // Global variables
#include "ESC_Serial.h"         // ESC Serial Header
#include "BitBangSerial.h"      // single-pin half-duplex bit-bang UART

//#define _DEBUG_

// ---------------------------------------------------------------------------
// One-wire (single signal wire) link to the ESC bootloader — a hand-written
// single-pin bit-bang half-duplex UART (BitBangSerial.*), modeled directly on
// Betaflight/INAV's own serial_4way_avrootloader.c: the pin's MODE is switched
// between INPUT_PULLUP (idle/RX) and push-pull OUTPUT (TX) around each direction
// change. No resistor, no shared-pin hardware UART, no EspSoftwareSerial — those
// all have documented ESP32-specific bugs (see docs/ESC_FLASHING.md).
// ---------------------------------------------------------------------------

uint16_t esc_crc = 0;

void InitSerialOutput() {
  Enable4Way = true;
  for (uint8_t i = 0; i < NUM_ESC; i++) bbInit(ESC_PIN[i]);   // all 4 wires idle
  g_cur_pin = ESC_PIN[0];                                     // default to ESC 1
#ifdef _DEBUG_
  Serial.println("Init ESC Serial (bit-bang one-wire)");
#endif
}

// Route to one of the 4 ESC pins (called by the 4-Way DeviceInitFlash/Reset with the
// ESC index). The 4 wires are independent GPIOs — no shared state to re-attach.
void selectEsc(uint8_t idx) {
  if (idx >= NUM_ESC) return;
  g_cur_pin = ESC_PIN[idx];
}

void DeinitSerialOutput() {
  Enable4Way = false;
}

// Best-effort reset-to-bootloader pulse. Only helps ESC/board designs that wire the
// signal line to a hardware reset (most standalone BLHeli_S ESCs don't) — the real
// bootloader entry is the RestartBootloader command sent over the (now-working) one-
// wire link, see 4Way.cpp's cmd_DeviceReset. Kept for reference; not called by default.
void escResetPulse() {
  uint8_t pin = g_cur_pin;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  TransferWatchdog feed;
  for (unsigned i = 0; i < 15; ++i) {
    delay(20);
    feed.poll();
  }
  digitalWrite(pin, HIGH);
  delay(2);
  bbInit(pin);   // back to idle INPUT_PULLUP
}

static uint16_t sendFrame(uint8_t tx_buf[], uint16_t buf_size, bool appendCrc) {
  esc_crc = 0;
  if (buf_size == 0) buf_size = 256;
  for (uint16_t i = 0; i < buf_size; i++) {
    esc_crc = ByteCrc(tx_buf[i], esc_crc);
  }

  TransferWatchdog feed;
  bbSetOutput(g_cur_pin);
  for (uint16_t i = 0; i < buf_size; i++) {
    bbWriteByte(g_cur_pin, tx_buf[i]);
    feed.poll();
  }
  if (appendCrc) {
    bbWriteByte(g_cur_pin, (uint8_t)(esc_crc & 0xff));
    bbWriteByte(g_cur_pin, (uint8_t)((esc_crc >> 8) & 0xff));
  }
  bbSetInput(g_cur_pin);   // release the line so the ESC can drive its reply
#ifdef _DEBUG_
  Serial.println("SendESC done");
#endif
  return 0;
}

uint16_t SendESC(uint8_t tx_buf[], uint16_t buf_size) {
  return sendFrame(tx_buf, buf_size, true);
}

uint16_t SendESC(uint8_t tx_buf[], uint16_t buf_size, bool CRC) {
  return sendFrame(tx_buf, buf_size, CRC);
}

static constexpr uint32_t REPLY_GAP_US = 2000;
// Allow a full maximum-size reply on the wire, plus the idle gap. A line
// held low can keep reporting framing errors, so there must be a time limit.
static constexpr uint32_t DISCARD_LIMIT_US = 260u * 10u * BB_BIT_TIME_US + REPLY_GAP_US;

static void discardEscReply(TransferWatchdog& feed) {
  const uint32_t started = micros();
  for (uint32_t elapsed = 0; elapsed < DISCARD_LIMIT_US; elapsed = micros() - started) {
    feed.poll();
    const uint32_t remaining = DISCARD_LIMIT_US - elapsed;
    const uint32_t waitUs = remaining < REPLY_GAP_US ? remaining : REPLY_GAP_US;
    if (bbReadByte(g_cur_pin, waitUs) == BB_RX_TIMEOUT) return;
  }
}

// Read until the ESC goes idle or the caller's buffer is full. A framing
// error invalidates the entire reply, including any decoded prefix.
uint16_t GetESC(uint8_t rx_buf[], uint16_t wait_ms, uint16_t max_len) {
  uint16_t total = 0;
  uint32_t waitUs = uint32_t(wait_ms) * 1000u;
  TransferWatchdog feed;
  while (total < max_len) {
    const int16_t byte = bbReadByte(g_cur_pin, waitUs);
    if (byte == BB_RX_TIMEOUT) break;
    if (byte == BB_RX_FRAMING_ERROR) {
      discardEscReply(feed);
      return 0;
    }
    rx_buf[total++] = uint8_t(byte);
    feed.poll();
    waitUs = REPLY_GAP_US;
  }
#ifdef _DEBUG_
  Serial.print("ESC Read: ");
  for (uint16_t i = 0; i < total; i++) { Serial.print(rx_buf[i], HEX); Serial.print(' '); }
  Serial.println("done");
#endif
  return total;
}

uint16_t GetESC(uint8_t rx_buf[], uint16_t wait_ms) {
  return GetESC(rx_buf, wait_ms, 250);
}

uint16_t ByteCrc(uint8_t data, uint16_t crc) {
  uint8_t xb = data;
  for (uint8_t i = 0; i < 8; i++) {
    if (((xb & 0x01) ^ (crc & 0x0001)) != 0 ) {
      crc = crc >> 1;
      crc = crc ^ 0xA001;
    } else {
      crc = crc >> 1;
    }
    xb = xb >> 1;
  }
  return crc;
}
