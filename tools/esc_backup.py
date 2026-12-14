#!/usr/bin/env python3
"""Read-only MSP / BLHeli 4-way backup. Requires pyserial on Linux."""
import argparse
import binascii
import datetime
import hashlib
import json
import re
from pathlib import Path
import time

# MCU, flash extent including loader, emulated EEPROM origin and page size.
GEOMETRY = {
    0xE8B1: ('EFM8BB10', 0x2000, 0x1A00, 512),
    0xE8B2: ('EFM8BB21', 0x2000, 0x1A00, 512),
    0xE8B5: ('EFM8BB51', 0xF800, 0x3000, 2048),
}
# SROT src/storage/eeprom_image.inc and the Bluejay configurator layout.
BLUEJAY = {
    4: 'STARTUP_POWER_MIN', 5: 'STARTUP_BEEP', 6: 'DITHERING',
    7: 'STARTUP_POWER_MAX', 9: 'RPM_POWER_SLOPE', 10: 'PWM_FREQUENCY',
    11: 'MOTOR_DIRECTION', 16: 'BRAKING_STRENGTH', 21: 'COMM_TIMING',
    27: 'BEEP_STRENGTH', 28: 'BEACON_STRENGTH', 29: 'BEACON_DELAY',
    31: 'DEMAG', 35: 'TEMPERATURE_PROTECTION', 36: 'LOW_RPM_POWER_PROTECTION',
    39: 'BRAKE_ON_STOP', 40: 'LED_CONTROL', 41: 'POWER_RATING', 42: 'FORCE_EDT_ARM',
    43: 'THRESHOLD_48_TO_24', 44: 'THRESHOLD_96_TO_48',
}
BLHELI = {9: 'STARTUP_POWER', 10: 'PWM_CODE', 11: 'MOTOR_DIRECTION',
          21: 'COMM_TIMING', 31: 'DEMAG', 35: 'TEMPERATURE_PROTECTION',
          36: 'LOW_RPM_POWER_PROTECTION', 39: 'BRAKE_ON_STOP'}
INIT, READ, EXIT = 0x37, 0x3A, 0x34


def exact(port, n):
    data = port.read(n)
    if len(data) != n:
        raise IOError(f'short response {len(data)}/{n}')
    return data


def enter(port):
    port.reset_input_buffer()
    port.write(b'$M<\x00\xf5\xf5')
    if not port.read_until(b'$M>', size=2048).endswith(b'$M>'):
        raise IOError('MSP passthrough denied or missing')
    if exact(port, 4) != bytes([1, 245, 7, 1 ^ 245 ^ 7]):
        raise IOError('invalid MSP 245 reply')


def request(port, command, addr=0, param=0):
    if command not in (INIT, READ, EXIT):
        raise ValueError('operation outside read-only allowlist')
    if command == INIT and not 0 <= param < 7:
        raise ValueError('invalid ESC index')
    frame = bytes([47, command]) + addr.to_bytes(2, 'big') + bytes([1, param])
    port.write(frame + binascii.crc_hqx(frame, 0).to_bytes(2, 'big'))
    head = exact(port, 5)
    body = exact(port, (head[4] or 256) + 3)
    if head[:4] != b'.' + frame[1:4] or binascii.crc_hqx(head + body, 0):
        raise IOError('mismatched response or CRC')
    if body[-3]:
        raise IOError(f'cmd {command:02X} addr {addr:04X} NACK {body[-3]:02X}')
    expected = {READ: param or 256, INIT: 4, EXIT: 1}[command]
    if len(body) != expected + 3:
        raise IOError('incorrect reply length')
    return body[:-3]


def retry(port, command, addr, param):
    for attempt in range(4):
        try:
            return request(port, command, addr, param)
        except IOError as exc:
            if attempt == 3:
                raise
            print(f'Retry {attempt+1} at {addr:04X}: {exc}', flush=True)
            time.sleep(0.3 if command == INIT else 0.04)
            port.reset_input_buffer()


def decode(page):
    def tag(offset):
        return page[offset:offset+16].strip(b'\xff\x00 ').decode('ascii', 'replace')
    name = tag(96)
    blue = name.lower().startswith(('bluejay', 'compasless', 'srot'))
    fields = BLUEJAY if blue else BLHELI if page[0] == 16 else {}
    settings = {key: page[offset] for offset, key in fields.items()}
    firmware = name or ('BLHeli_S' if page[0] == 16 else 'unknown')
    version = f'{page[0]}.{page[1]}'
    patch = re.fullmatch(r'Bluejay \((\.\d+)\)', name)
    if patch:
        firmware = 'Bluejay'
        version += patch[1]
    return dict(layout=tag(64), mcu_tag=tag(80), firmware=firmware, raw_name=name,
                version=version, revision=page[2],
                pwm_khz=page[10] if blue and page[10] in (24, 48, 96) else None,
                settings=settings, initialized=page[13:15] == b'\x55\xaa')


def save(path, data):
    with path.open('xb') as f:
        f.write(data)
    if path.read_bytes() != data:
        raise IOError('file read-back mismatch')
    return hashlib.sha256(data).hexdigest()


def capture(port, root, motor):
    row = dict(motor=motor, complete=False)
    prefix = root / f'M{motor}'
    try:
        sig = retry(port, INIT, 0, motor-1)
        code = int.from_bytes(sig[:2], 'little')
        row.update(signature=f'{code:04X}', bootloader=sig.hex(), interface_mode=sig[3])
        if code not in GEOMETRY or sig[3] != 1:
            raise IOError('unsupported signature or interface')
        mcu, size, offset, page_size = GEOMETRY[code]
        row.update(mcu=mcu, flash_size=size, eeprom_offset=offset)
        page = b''.join(retry(port, READ, pos, 0) for pos in range(offset, offset+page_size, 256))
        row.update(decode(page))
        row['eeprom_sha256'] = save(prefix.with_suffix('.eeprom.bin'), page)
        # Reuse the settings pages already received. Denied reads stay partial.
        partial = prefix.with_suffix('.partial')
        with partial.open('xb') as out:
            for addr in range(0, size, 256):
                if offset <= addr < offset+page_size:
                    block = page[addr-offset:addr-offset+256]
                else:
                    block = retry(port, READ, addr, 0)
                out.write(block)
        image = partial.read_bytes()
        if len(image) != size or image[offset:offset+page_size] != page or len(set(image)) < 2:
            raise IOError('incomplete or blank flash dump')
        partial.rename(prefix.with_suffix('.flash.bin'))
        row.update(complete=True, sha256=hashlib.sha256(image).hexdigest())
    except IOError as error:
        row['error'] = str(error)
    save(prefix.with_suffix('.json'), json.dumps(row, indent=2).encode()+b'\n')
    print(json.dumps(row), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/srot_pico')
    parser.add_argument('--dest', type=Path)
    parser.add_argument('--motors', type=int, nargs='+', choices=range(1, 8), default=list(range(1, 8)))
    args = parser.parse_args()
    if len(set(args.motors)) != len(args.motors):
        parser.error('duplicate motor')
    import serial
    now = datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H%M%SZ')
    root = args.dest or Path.home()/'mongla'/'esc-backup'/now
    root.mkdir(parents=True, exist_ok=False)
    print('Backup', root, flush=True)
    with serial.Serial(args.port, 115200, timeout=2, write_timeout=2, exclusive=True) as port:
        enter(port)
        try:
            time.sleep(2)
            rows = [capture(port, root, motor) for motor in args.motors]
            save(root/'inventory.json', json.dumps(rows, indent=2).encode()+b'\n')
        finally:
            request(port, EXIT)
    return 0 if all(row['complete'] for row in rows) else 1


if __name__ == '__main__':
    raise SystemExit(main())
