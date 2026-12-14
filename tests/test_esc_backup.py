import binascii
import contextlib
import io
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import esc_backup as esc


class Port:
    fault = None
    flash = bytes(range(256))*32

    def write(self, req):
        assert binascii.crc_hqx(req, 0) == 0
        cmd = req[1]
        assert cmd in (0x37, 0x3A, 0x34)
        addr = int.from_bytes(req[2:4], 'big')
        data = b'\xb2\xe8d\x01' if cmd == 0x37 else self.flash[addr:addr+256]
        reply = b'.'+req[1:4]+bytes([len(data) % 256])+data+b'\x00'
        self.rx = reply+binascii.crc_hqx(reply, 0).to_bytes(2, 'big')
        if self.fault == 'corrupt':
            self.rx = self.rx[:-1]+bytes([self.rx[-1]^1])
        if self.fault == 'short':
            self.rx = self.rx[:-2]

    def read(self, n):
        data, self.rx = self.rx[:n], self.rx[n:]
        return data


class ReadOnly(unittest.TestCase):
    def test_image(self):
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            result = esc.capture(Port(), Path(d), 7)
            self.assertTrue(result['complete'])
            self.assertEqual((Path(d)/'M7.flash.bin').read_bytes(), Port.flash)
            self.assertEqual((Path(d)/'M7.eeprom.bin').read_bytes(), Port.flash[0x1a00:0x1c00])

    def test_read_only(self):
        for cmd in set(range(256)) - {0x37, 0x3a, 0x34}:
            with self.assertRaises(ValueError):
                esc.request(None, cmd)
        with self.assertRaises(ValueError):
            esc.request(None, esc.INIT, param=7)

    def test_bad_reply(self):
        port = Port()
        for port.fault in ('corrupt', 'short'):
            with self.assertRaises(IOError):
                esc.request(port, esc.READ)

    def test_layout(self):
        page = bytearray(512)
        page[96:108] = b'Bluejay (.0)'
        page[1] = 21
        page[9:11] = bytes([9, 48])
        page[41] = 2
        decoded = esc.decode(page)
        self.assertEqual(decoded['version'], '0.21.0')
        self.assertEqual(decoded['pwm_khz'], 48)
        self.assertEqual(decoded['settings']['RPM_POWER_SLOPE'], 9)
        self.assertEqual(decoded['settings']['POWER_RATING'], 2)


if __name__ == '__main__':
    unittest.main()
