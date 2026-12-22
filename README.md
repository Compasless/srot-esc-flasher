# SROT — ESC Flasher / 4-Way Debug Interface

Turns a spare **ESP32 DevKit V1** into a **BLHeli 4-way interface** so
[esc-configurator.com](https://esc-configurator.com) can read, configure and **flash Bluejay** onto
BLHeli_S ESCs — exactly like a Betaflight flight controller's passthrough, and **up to 4 ESCs at
once**.

Part of the **SROT** AUV control-board suite:

| Repo | What it is |
|---|---|
| [srot-control-board](https://github.com/RakibulIslam1/srot-control-board) | ESP32 flight controller + RP2350 thruster co-processor |
| [srot-ground-station](https://github.com/RakibulIslam1/srot-ground-station) | Bondor desktop GCS + ESP32-C3 LoRa bridge |
| **srot-esc-flasher** *(this repo)* | ESC flashing / 4-way debug |

---

## Why you need it

SROT drives the thrusters with **bidirectional DShot** to read each ESC's **RPM** back — that RPM is
supports thruster health detection and the optional RPM controller. Stock **BLHeli_S**
does not support bidirectional DShot. **Bluejay** is a drop-in successor that adds it to the same
hardware. This board is how you flash it.

## Build & flash

```bash
pio run -e esp32_4way -t upload          # the flasher
pio run -e esp32_4way_diag -t upload -t monitor   # bench diagnostics (see below)
```

One `platformio.ini`, two envs. No external libraries, no shared headers — this project is
self-contained.

## Wiring

| ESP32 DevKit | ESC | Notes |
|---|---|---|
| **GP16 / GP17 / GP18 / GP19** | ESC 1–4 **signal** | one wire each, **no resistor** |
| **GND** | ESC **GND** | **common ground is required** |
| — | ESC **power** | from a LiPo/BEC — **never** from the ESP32 |

**Props off.** Wire 1–4 ESCs; esc-configurator shows 4 slots and detects whichever answer.

## Diagnostic build

If esc-configurator won't connect, flash `esp32_4way_diag` and open the serial monitor at 115200.
Press `h` for the menu. The important one is **`i`** — it sends the BLHeli BootInit handshake and
decodes the reply:

```
Got 9 bytes: 34 37 31 64 E8 B2 06 01 30
  -> bootloader "471d"  sig=0xE8B2 (EFM8BB21x)
     family: SiLabs BLHeli_S (Bluejay-compatible)
     bootver=6 pages=1  ACK=brSUCCESS
```

That confirms the physical link before you trust the full protocol stack. Also: `b` bit-timing
self-check, `r` raw line monitor, `t` keep-alive, `f` full 4-way self-test (which prints your ESC's
**LAYOUT** string and the matching Bluejay hex filename).

## Docs

- [`docs/ESC_FLASHING.md`](docs/ESC_FLASHING.md) — full workflow, plus a troubleshooting ladder for
  "the motor only wobbles and won't spin"
- [`src/esp32_4way/README.md`](src/esp32_4way/README.md) — pin config and usage notes

## Implementation note

The ESC link is a **hand-written single-pin bit-bang half-duplex UART**
([`BitBangSerial.cpp`](src/esp32_4way/BitBangSerial.cpp)) that switches the GPIO's *mode* between
input-pullup and push-pull output around each direction change — the same technique Betaflight/INAV
use (`serial_4way_avrootloader.c`). Two earlier approaches were tried and abandoned:
`EspSoftwareSerial` on a shared pin, and the ESP-IDF hardware UART with TX and RX on one GPIO. Both
have documented ESP32-specific bugs (see esp-idf#14787 and arduino-esp32#12729) and neither worked
reliably.

Two maintainer rules, both learned the hard way:
- **Never put a `delay()` between `SendESC()` and `GetESC()`** — the receiver is unbuffered and
  polling-only, so anything the ESC sends while the code sleeps is lost.
- **Never add `yield()` to `bbReadByte()`'s start-edge poll** — a task switch there shifts every
  sample by one bit and silently corrupts the first byte.

## Flash acknowledgements

Page erase and programming require a successful address acknowledgement. Programming
also requires acknowledgement of the buffered data. A missing, negative or malformed
reply stops the operation and returns a device error to the configurator.

The 4-way liveness command reports success only when an enabled interface receives
the expected reply from the selected ESC. A silent ESC returns a device error.

The bootloader-side verify command is unsupported. The configurator verifies
flash by reading the programmed bytes back and comparing them with the image.

A request with an invalid CRC receives a CRC-valid error reply and is discarded.
A framing error on the ESC serial line discards that entire reply and drains its
remaining bytes up to an idle gap, with a bounded wait.

The host regression uses the production 4-way dispatcher and a simulated ESC. Run it
from the repository root without connecting hardware.

```sh
g++ -std=c++17 -Itests/four_way/shim -Isrc/esp32_4way tests/four_way/flash_ack.cpp src/esp32_4way/4Way.cpp -o /tmp/srot-flash-ack
/tmp/srot-flash-ack
g++ -std=c++17 -Itests/four_way/shim -Isrc/esp32_4way tests/four_way/esc_receive.cpp src/esp32_4way/ESC_Serial.cpp -o /tmp/srot-esc-receive
/tmp/srot-esc-receive
```

MSP queries are validated before dispatch. Unsupported empty requests receive a
complete `$M!` error frame. Partial requests wait for their remaining bytes,
and invalid headers or checksums cannot enter passthrough mode.

The GitHub workflow runs the protocol regressions and builds both firmware profiles.
To run the MSP serial-entry regression locally:

```sh
g++ -std=c++17 -DSROT_MSP_SERIAL_TEST -Itests/four_way/shim -Isrc/esp32_4way tests/four_way/msp_requests.cpp src/esp32_4way/MSP.cpp src/esp32_4way/serial_comm.cpp -o /tmp/srot-msp
/tmp/srot-msp
```

## Licence

[GPL-3.0](LICENSE), because this is built on GPL code. Our additions are Copyright 2026 Rakibul Islam and Muhammad Fahim Faisal (Compasless).

Use it, change it, sell it. If you pass it on, pass on the source under the same licence and keep the copyright notices. It comes with no warranty: what you do with it is your responsibility and not ours.

`src/esp32_4way/` is vendored from
[BrushlessPower/BlHeli-Passthrough](https://github.com/BrushlessPower/BlHeli-Passthrough) (ESP32
folder) — see [`src/esp32_4way/LICENSE`](src/esp32_4way/LICENSE). The 4-ESC routing, the bit-bang
transport, the SiLabs/ARM interface-mode detection and the diagnostic build are SROT additions.

## Pico 2 and vehicle USB passthrough

Build the standalone flasher with `pio run -e pico2_4way`. The pin list in
`SROT_ESC_PINS` sets the channel count and order (GP6 through GP12 by default).
Use common ground and supply the ESCs separately. Remove propellers before
servicing. Never override MCU or layout matching in ESC Configurator.

The root PlatformIO library exports the same sources through `serial_comm.h`
without the standalone sketch. The caller supplies an admission function to
`process_serial` for live controllers. Only a checksum-valid MSP command 245
(empty or 0xff plus argument) may claim the signal pins. The controller must
release DShot before returning true. InterfaceExit releases the session.
The SROT controller reboots the Pico on exit. **ESCs can stay in the bootloader.**
Follow [the recovery check](#after-passthrough) even after a read-only backup.

During passthrough the RP2350 services its watchdog at elapsed 20 ms intervals
during long waits and between bytes of bulk transfers. USB service replies
are bounded to 250 ms if the host stops reading. A timed-out or incomplete
reply is a failed transfer and must not be treated as an acknowledgement. Reconnect USB after it returns.

### Read-only backup on Kutum

With the seven-output vehicle disarmed, propellers removed, the manager
stopped and the kill switch attended, run `python3 tools/esc_backup.py` with
pyserial installed. The Pico checks disarm before granting access. The tool
requests MSP 245 on `/dev/srot_pico`, then allows only device identification,
flash reads and interface exit. The Pico reboots on exit.

Each run uses a new UTC directory under `~/arati/esc-backup/`. Keep the JSON,
full flash and complete emulated EEPROM page for every output. A partial
file or nonzero exit means the backup is incomplete. Never use a partial
image for recovery. `--motors 2 5` limits a retry to specific motor numbers.
The inventory reports raw configuration codes. Validate both signature and
layout against a released target before considering any update.

### After passthrough

Keep SROT disarmed, propellers off, the manager stopped and the kill switch
attended. `InterfaceExit` reboots the vehicle Pico. An ESC can still be in
its bootloader and stop replying to DShot even when the Pico is back.

1. Wait for the Pico link to return. Check several fresh `RPM_VALID` samples.
   For the seven-output vehicle, **127 (0x7F)** means M1–M7 all have valid RPM.
   Zero RPM is expected at rest. Presence alone or a reset acknowledgement
   cannot confirm fresh speed replies. If all seven are valid, skip recovery.
2. If any channel is missing, try **one** non-writing recovery pass if the
   4-way client supports it. For each missing channel, select it with
   `DeviceInitFlash` and then issue `DeviceReset` on that same channel.
   Exit passthrough and check fresh RPM again. The read-only
   `tools/esc_backup.py` does not perform this reset.
3. If the reset is unavailable or any channel is still missing, **stop
   resetting**. Ask the operator to switch the thruster supply off for
   **5 seconds**, then back on. Keep SROT logic powered and disarmed.
4. Before any motor test, require fresh valid RPM from all seven channels
   with the motors stopped. If any are still missing, leave SROT disarmed
   and report the missing channels. Do not arm to check for recovery.
