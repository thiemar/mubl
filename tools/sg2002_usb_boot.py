#!/usr/bin/env python3
"""Load a fip.bin image over the Sophgo SG2002 (CV181x) boot ROM USB download protocol.

    sg2002_usb_boot.py fip.bin [--port /dev/cu.usbmodem...] [--until 0483:5740] [--timeout 30]

With no bootable medium (or download strap asserted), the ROM enumerates as CDC-ACM 3346:1000
("CVITEK USB Com Port"). This tool sends param1 and then serves subsequent (offset, size) requests
from the ROM or FSBL, each over a fresh USB connection. It exits once a device matching --until
appears (default: µBL at 0483:5740), or if the ROM does not reconnect within --timeout seconds.
Supports macOS and Linux without pyserial.

Packet format (big-endian header, max 256 bytes total):
  [token, length_hi, length_lo, address[39:0] (5 bytes)] + payload
    0 DATA   Write payload at load_buffer + address (acknowledged)
    1 FLAG   Write 4 bytes to boot-source flag (0x0E000004); "1NGM" selects USB download
    2 BREAK  End current transfer session so the ROM/FSBL continues
    3 MAGIC  Hold ROM in download mode; payload CRC-16/XMODEM must equal 0xC283 (acknowledged)
  ACK (16 bytes): [crc_hi, crc_lo, crc_hi, crc_lo, 0, 0, token, n, offset (u32 BE), size (u32 BE)]
  echoing the CRC-16/XMODEM of the received packet and the next (offset, size) request.

--report logs requests beyond len(fip) as diagnostic reports and answers them with zeros.
"""

import argparse
import binascii
import errno
import glob
import os
import re
import select
import subprocess
import sys
import termios
import time

ROM_ID = (0x3346, 0x1000)
DATA, FLAG, BREAK, MAGIC = 0, 1, 2, 3
PACKET = 256
HEADER = 8
NO_ADDRESS = 0xFF
FLAG_ADDRESS = 0x0E000004
USB_DOWNLOAD = b'1NGM'                                 # 0x4D474E31 little-endian
FIRST = 0x1000                                         # param1: the ROM's first request

# 128-byte MAGIC payload whose CRC-16/XMODEM equals 0xC283 (required by the boot ROM).
_TEXT = b'uBL SG2002 USB boot: keep the boot ROM in download mode. '
KEEP = (_TEXT * 3)[:126] + bytes.fromhex('b6f7')
assert len(KEEP) == 128 and binascii.crc_hqx(KEEP, 0) == 0xC283


def crc16(data):
    return binascii.crc_hqx(bytes(data), 0)


def packet(token, address, payload=b'', length=None):
    if length is None:
        length = HEADER + len(payload)
    return bytes([token, length >> 8 & 0xFF, length & 0xFF]) + address.to_bytes(5, 'big') + payload


def usb_serial_ports():
    """Return [(vid, pid, device_path)] for attached USB serial ports."""
    found = []
    if sys.platform == 'darwin':
        out = subprocess.run(['ioreg', '-r', '-c', 'IOUSBHostDevice', '-l', '-w0'],
                             capture_output=True, text=True).stdout
        vid = pid = None
        for line in out.splitlines():
            if '+-o ' in line and 'IOUSBHostDevice' in line:
                vid = pid = None
                continue
            m = re.search(r'"(idVendor|idProduct|IOCalloutDevice)" = (\S+)', line)
            if not m:
                continue
            key, value = m.groups()
            if key == 'idVendor':
                vid = int(value)
            elif key == 'idProduct':
                pid = int(value)
            elif vid is not None and pid is not None:
                found.append((vid, pid, value.strip('"')))
    else:
        for tty in glob.glob('/sys/class/tty/ttyACM*') + glob.glob('/sys/class/tty/ttyUSB*'):
            dev = os.path.realpath(os.path.join(tty, 'device'))
            for d in (os.path.dirname(dev), os.path.dirname(os.path.dirname(dev))):
                try:
                    with open(os.path.join(d, 'idVendor')) as f:
                        vid = int(f.read(), 16)
                    with open(os.path.join(d, 'idProduct')) as f:
                        pid = int(f.read(), 16)
                except OSError:
                    continue
                found.append((vid, pid, '/dev/' + os.path.basename(tty)))
                break
    return found


def find(ids):
    for vid, pid, dev in usb_serial_ports():
        if (vid, pid) in ids:
            return (vid, pid), dev
    return None, None


def wait_for(ids, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ident, dev = find(ids)
        if dev:
            return ident, dev
        time.sleep(0.05)
    return None, None


def wait_gone(dev, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if dev not in [p for _, _, p in usb_serial_ports()]:
            return True
        time.sleep(0.02)
    return False


class Port:
    def __init__(self, path, retries=40):
        for i in range(retries):                     # device node creation may lag USB enumeration
            try:
                self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
                break
            except OSError as e:
                if e.errno not in (errno.ENOENT, errno.EBUSY, errno.EACCES, errno.ENXIO) or i == retries - 1:
                    raise
                time.sleep(0.05)
        a = termios.tcgetattr(self.fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = termios.B115200
        a[6][termios.VMIN] = 0
        a[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def write(self, data, timeout=2.0):
        end = time.monotonic() + timeout
        while data:
            if time.monotonic() > end:
                raise TimeoutError('write timed out')
            select.select([], [self.fd], [], 0.05)
            try:
                n = os.write(self.fd, data)
            except BlockingIOError:
                continue
            data = data[n:]

    def read(self, count, timeout):
        out = b''
        end = time.monotonic() + timeout
        while len(out) < count:
            left = end - time.monotonic()
            if left <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], left)
            if r:
                try:
                    chunk = os.read(self.fd, count - len(out))
                except BlockingIOError:
                    continue
                if not chunk:
                    break
                out += chunk
        return out

    def send(self, pkt, ack=True, timeout=1.0, tries=3):
        """Send a packet; if ack is True, verify the CRC echo and return the (offset, size) request."""
        reply = b''
        for _ in range(tries):
            self.write(pkt)
            if not ack:
                return None
            reply = self.read(16, timeout)
            if len(reply) == 16 and int.from_bytes(reply[2:4], 'big') == crc16(pkt):
                self.last_ack = reply
                return int.from_bytes(reply[8:12], 'big'), int.from_bytes(reply[12:16], 'big')
        raise IOError('no acknowledgement for token %d (last reply %r)' % (pkt[0], reply.hex()))

    def keep(self):
        return self.send(packet(MAGIC, NO_ADDRESS, KEEP))

    def data(self, payload):
        address = 0
        for i in range(0, len(payload), PACKET - HEADER):
            chunk = payload[i:i + PACKET - HEADER]
            self.send(packet(DATA, address, chunk))
            address += len(chunk)

    def finish(self):
        # Unacknowledged control packets; space them so the ROM receives each in its own transfer.
        self.send(packet(FLAG, FLAG_ADDRESS, USB_DOWNLOAD, length=12), ack=False)
        time.sleep(0.05)
        self.send(packet(BREAK, NO_ADDRESS, length=0), ack=False)
        time.sleep(0.05)


def boot(fip, until, timeout, port=None, report=False, stop=None, once=False, log=print):
    """Serve fip.bin to the boot ROM and return (matched_until_port_or_None, requests).

    State transitions across USB reconnections:
      wait   -> send MAGIC to keep the ROM in download mode
      param1 -> transfer the initial 4 KiB param1 block
      load   -> serve subsequent (offset, size) requests; size == 0 indicates a board reset back
                into the ROM (restarts from param1 unless `once` is True). If `stop` matches an
                offset, exit after serving that request.
    """
    wait, param1, load = 'wait', 'param1', 'load'
    step, requests = wait, []
    while True:
        ids = [ROM_ID] + (until if step == load else [])
        ident, dev = (ROM_ID, port) if port and step == wait else wait_for(ids, timeout)
        if not dev:
            if step == wait:
                raise IOError('no SG2002 boot ROM (%04x:%04x) found' % ROM_ID)
            log('the ROM did not come back within %g s' % timeout)
            return None, requests
        if ident != ROM_ID:
            log('%04x:%04x at %s' % (ident + (dev,)))
            return dev, requests
        try:
            with Port(dev) as p:
                if step == wait:
                    p.keep()
                    log('ROM at %s: download mode' % dev)
                    step = param1
                elif step == param1:
                    p.data(fip[:FIRST])
                    p.finish()
                    log('sent param1 (%d bytes)' % FIRST)
                    step = load
                else:
                    offset, size = p.keep()
                    if size == 0:
                        log('the board has reset into the ROM' + ('' if once else ': booting it again'))
                        if once:
                            return None, requests
                        step = param1
                    else:
                        requests.append((offset, size))
                        if report and offset >= len(fip):
                            log('report %#010x (size %#x)' % (offset, size))
                        else:
                            log('request %#x + %#x' % (offset, size))
                        chunk = fip[offset:offset + size]
                        p.data(chunk + bytes(size - len(chunk)))
                        p.finish()
                        if stop is not None and offset == stop:
                            return None, requests
        except (IOError, OSError) as e:
            log('%s: %s; waiting for the next connection' % (dev, e))
            if step == param1:
                step = wait
        port = None
        wait_gone(dev, 3.0)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('fip')
    ap.add_argument('--port', help='the ROM\'s serial port (default: find 3346:1000)')
    ap.add_argument('--until', action='append', default=[], metavar='VID:PID',
                    help='stop when this device appears (default 0483:5740, µBL)')
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--report', action='store_true', help='print requests past the end of fip.bin')
    ap.add_argument('--stop', type=lambda s: int(s, 0), metavar='OFFSET',
                    help='end after a request at this offset (a probe\'s last report)')
    ap.add_argument('--once', action='store_true', help='end when the board resets into the ROM')
    args = ap.parse_args(argv)
    until = [tuple(int(x, 16) for x in u.split(':')) for u in (args.until or ['0483:5740'])]
    with open(args.fip, 'rb') as f:
        fip = f.read()
    dev, _ = boot(fip, until, args.timeout, args.port, args.report, args.stop, args.once)
    if dev:
        print(dev)
    return 0


if __name__ == '__main__':
    sys.exit(main())
