"""Host unit tests for SG2002 host utilities (tools/sg2002_fip.py, tools/sg2002_usb_boot.py)."""

import os
import struct
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tools'))

import sg2002_fip
import sg2002_usb_boot


class TestSG2002Fip(unittest.TestCase):
    def test_bl2_only_roundtrip(self):
        fip = sg2002_fip.make_fip(b'\x13\x00\x00\x00' * 16)
        rows = sg2002_fip.inspect(fip)
        self.assertEqual([r for r in rows if r[2] is not None], [])

    def test_param2_with_stub_roundtrip(self):
        stub = sg2002_fip.loader_2nd_stub(0x80100000)
        fip = sg2002_fip.make_fip(b'\x13\x00\x00\x00' * 16, monitor=b'\x00' * 64,
                                  monitor_runaddr=0x80000000, loader_2nd=stub)
        rows = sg2002_fip.inspect(fip)
        self.assertEqual([r for r in rows if r[2] is not None], [])

    def test_truncated_loader_2nd_header_reported_cleanly(self):
        stub = sg2002_fip.loader_2nd_stub(0x80100000)
        fip = sg2002_fip.make_fip(b'\x13\x00\x00\x00' * 16, monitor=b'\x00' * 64,
                                  monitor_runaddr=0x80000000, loader_2nd=stub)
        # Truncate mid-way through LOADER_2ND header: inspect() must return an error row, not crash.
        rows = sg2002_fip.inspect(fip[:-len(stub) + 10])
        loader_rows = [r for r in rows if r[0] == 'LOADER_2ND']
        self.assertEqual(len(loader_rows), 1)
        self.assertIsNotNone(loader_rows[0][2])

    def test_truncated_loader_2nd_body_reported_cleanly(self):
        stub = sg2002_fip.loader_2nd_stub(0x80100000)
        fip = sg2002_fip.make_fip(b'\x13\x00\x00\x00' * 16, monitor=b'\x00' * 64,
                                  monitor_runaddr=0x80000000, loader_2nd=stub)
        rows = sg2002_fip.inspect(fip[:-16])
        loader_rows = [r for r in rows if r[0] == 'LOADER_2ND']
        self.assertEqual(len(loader_rows), 1)
        self.assertIsNotNone(loader_rows[0][2])


class TestSG2002UsbBoot(unittest.TestCase):
    def test_port_read_returns_immediately_on_eof(self):
        r_fd, w_fd = os.pipe()
        os.close(w_fd)
        port = sg2002_usb_boot.Port.__new__(sg2002_usb_boot.Port)
        port.fd = r_fd
        try:
            self.assertEqual(port.read(16, 2.0), b'')
        finally:
            port.close()

    def test_keep_crc_and_packet_format(self):
        pkt = sg2002_usb_boot.packet(sg2002_usb_boot.MAGIC, sg2002_usb_boot.NO_ADDRESS,
                                     sg2002_usb_boot.KEEP)
        self.assertEqual(len(pkt), 8 + 128)
        self.assertEqual(struct.unpack('>BH', pkt[:3]), (sg2002_usb_boot.MAGIC, 136))


if __name__ == '__main__':
    unittest.main()
