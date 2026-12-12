#!/usr/bin/env python3
"""Boot a Sophgo SG2002 (CV181x) from its boot ROM's USB download mode.

    sg2002_usb_boot.py fip.bin [--port /dev/cu.usbmodem...] [--until 0483:5740] [--timeout 30]

With no bootable medium (or the download strap) the ROM enumerates as a CDC-ACM port, 3346:1000
"CVITEK USB Com Port".  This feeds it fip.bin (tools/sg2002_fip.py): first param1, then whatever
the ROM, and after it the FSBL through the ROM's loader, asks for: each request is a fresh USB
connection in which the device names the offset and size of fip.bin it wants.  It stops when a
device of the --until IDs appears (µBL's own USB port), or when the ROM port has gone and nothing
came back within --timeout seconds.  macOS and Linux; no pyserial.

Protocol (big-endian header, every packet at most 256 bytes):
  [token, length hi, length lo, address bits 39..0 (5 bytes)] + payload
    0 DATA  write the payload at load buffer + address        acknowledged
    1 FLAG  write 4 bytes to the boot-source flag (0x0E000004); "1NGM" = USB download
    2 BREAK end this connection: the ROM (or FSBL) goes on with what it received
    3 MAGIC keep the ROM in download mode; the payload's CRC-16/XMODEM must be 0xC283
                                                              acknowledged
  Acknowledgement, 16 bytes: [crc hi, crc lo, crc hi, crc lo, 0, 0, token, n, offset (u32 BE),
  size (u32 BE)]: the CRC-16/XMODEM of the whole packet it answers, and the request of this
  connection.

--report treats requests that lie past the end of fip.bin as data from a program on the board
(a probe calling the ROM's loader with a value as the offset) and prints them; such requests are
answered with zeros.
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

# Any payload whose CRC-16/XMODEM is 0xC283 keeps the ROM in download mode; this one says so.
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
    """[(vid, pid, port)] for the USB serial ports present."""
    found = []
    if sys.platform == 'darwin':
        out = subprocess.run(['ioreg', '-r', '-c', 'IOUSBHostDevice', '-l', '-w0'],
                             capture_output=True, text=True).stdout
        vid = pid = None
        for line in out.splitlines():
            m = re.search(r'"(idVendor|idProduct|IOCalloutDevice)" = (\S+)', line)
            if not m:
                continue
            key, value = m.groups()
            if key == 'idVendor':
                vid = int(value)
            elif key == 'idProduct':
                pid = int(value)
            else:
                found.append((vid, pid, value.strip('"')))
    else:
        for tty in glob.glob('/sys/class/tty/ttyACM*') + glob.glob('/sys/class/tty/ttyUSB*'):
            dev = os.path.realpath(os.path.join(tty, 'device'))
            for d in (os.path.dirname(dev), os.path.dirname(os.path.dirname(dev))):
                try:
                    vid = int(open(os.path.join(d, 'idVendor')).read(), 16)
                    pid = int(open(os.path.join(d, 'idProduct')).read(), 16)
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
        for i in range(retries):                     # the node can lag the enumeration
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
                    out += os.read(self.fd, count - len(out))
                except BlockingIOError:
                    pass
        return out

    def send(self, pkt, ack=True, timeout=1.0, tries=3):
        """Send a packet; with ack, wait for the acknowledgement that names it and return the
        (offset, size) request it carries."""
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
        # Neither is acknowledged; the ROM takes one packet per USB transfer, so they are spaced
        # out rather than sent together (it then misses the BREAK and waits on).
        self.send(packet(FLAG, FLAG_ADDRESS, USB_DOWNLOAD, length=12), ack=False)
        time.sleep(0.05)
        self.send(packet(BREAK, NO_ADDRESS, length=0), ack=False)
        time.sleep(0.05)


def boot(fip, until, timeout, port=None, report=False, stop=None, once=False, log=print):
    """Serve fip.bin to the ROM; returns (the port of the first `until` device or None, every
    (offset, size) request after param1, in order).

    Each USB connection is one step.  WAIT: the ROM is waiting for a host (it gives up and
    reconnects every few seconds): the magic makes it reconnect in download mode.  PARAM1: it
    takes the first 4 KiB.  LOAD: from then on every connection is one call of the ROM's loader
    (the ROM loading BL2, then BL2 loading the rest): the magic's acknowledgement names the part
    of fip.bin it wants.  An acknowledgement asking for nothing means the board has reset into
    the ROM's wait (the magic has just put it in download mode again): it is booted again, or
    with `once` the run ends there.  `stop` ends the run after a request at that offset (a
    probe's last report)."""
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
