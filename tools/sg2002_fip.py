#!/usr/bin/env python3
"""Build and inspect boot images (fip.bin) for the Sophgo SG2002 (CV181x) boot ROM.

    sg2002_fip.py make -o fip.bin --bl2 mubl.bin [--app app.bin]      BL2-only image (µBL in SRAM)
    sg2002_fip.py make -o fip.bin --bl2 fsbl.bin --monitor m.bin --monitor-runaddr 0x80000000
                       [--loader-2nd u.bin | --loader-2nd-stub 0x80100000] [--blcp-2nd b.bin ...]
    sg2002_fip.py info fip.bin                                        inspect and verify fields

The boot ROM reads param1, then loads BL2 into TPU SRAM at 0x0C000000 and executes it in machine
mode on the big C906 (its first word jumps past a 32-byte header). With µBL as BL2, --app appends
an application image at --app-offset (default MUBL_BL_SIZE, 32 KiB). Applications linked for SRAM
run in place; applications linked for DDR (licheervnano) reside in the 160 KiB SRAM staging window
and are copied to DDR by µBL's big core after DDR training succeeds. On Sipeed's stock SD image,
BL2 is Sophgo's FSBL, which initializes DDR, reads param2, loads secondary stages via the ROM
loader, and jumps to MONITOR in machine mode.

Layout (little-endian; images 512-byte aligned; offsets relative to start of fip.bin):
  param1 (4 KiB at 0) "CVBL01\\n\\0", MAGIC2, PARAM_CKSUM, NAND_INFO[128], NOR_INFO[36],
                      FIP_FLAGS[8], CHIP_CONF_SIZE, BLCP {cksum, size, runaddr, param loadaddr,
                      param size}, BL2 {cksum, size}, BLD_IMG_SIZE, PARAM2_LOADADDR, reserved,
                      CHIP_CONF[760] ((address, value) ROM register writes before BL2), BL_EK[32],
                      and six 512-byte key/signature slots (zero when secure boot is disabled).
                      PARAM_CKSUM covers NAND_INFO through offset 0x800.
  body1               Optional BLCP followed by BL2, each padded to 512 bytes.
  param2 (4 KiB)      "CVLD02\\n\\0", PARAM2_CKSUM (over remainder of param2), reserved, then
                      {cksum, offset, size, runaddr} for DDR_PARAM, BLCP_2ND, and MONITOR,
                      LOADER_2ND {-, offset, -, -}, LOADER_2ND_B {-, offset, size, -},
                      ALIOS_BOOT_SIZE.
  body2               Images referenced by param2.
  LOADER_2ND          Starts with a 32-byte header: jump over header, "BL33", CKSUM (covering
                      bytes after CKSUM), SIZE, RUNADDR (u64), and two reserved words; FSBL loads
                      it to RUNADDR and passes RUNADDR + 32 to MONITOR.

Checksums use CRC-16/XMODEM stored as 0xCAFE0000 | crc.
"""

import argparse
import binascii
import struct
import sys

ALIGN = 512
PARAM1_SIZE = 0x1000
PARAM1_CHECKED_END = 0x800
PARAM2_SIZE = 0x1000
PARAM1_MAGIC = b'CVBL01\n\0'
PARAM2_MAGIC = b'CVLD02\n\0'
LOADER_2ND_MAGIC = b'BL33'
LOADER_2ND_HEADER = 32
BLCP_RUNADDR_DEFAULT = 0x05200200

# (name, size); integer fields are 4 bytes.
PARAM1 = [('MAGIC1', 8), ('MAGIC2', 4), ('PARAM_CKSUM', 4), ('NAND_INFO', 128), ('NOR_INFO', 36),
          ('FIP_FLAGS', 8), ('CHIP_CONF_SIZE', 4), ('BLCP_IMG_CKSUM', 4), ('BLCP_IMG_SIZE', 4),
          ('BLCP_IMG_RUNADDR', 4), ('BLCP_PARAM_LOADADDR', 4), ('BLCP_PARAM_SIZE', 4),
          ('BL2_IMG_CKSUM', 4), ('BL2_IMG_SIZE', 4), ('BLD_IMG_SIZE', 4), ('PARAM2_LOADADDR', 4),
          ('RESERVED1', 4), ('CHIP_CONF', 760), ('BL_EK', 32), ('ROOT_PK', 512), ('BL_PK', 512),
          ('BL_PK_SIG', 512), ('CHIP_CONF_SIG', 512), ('BL2_IMG_SIG', 512), ('BLCP_IMG_SIG', 512)]
PARAM2 = [('MAGIC1', 8), ('PARAM2_CKSUM', 4), ('RESERVED1', 4),
          ('DDR_PARAM_CKSUM', 4), ('DDR_PARAM_LOADADDR', 4), ('DDR_PARAM_SIZE', 4), ('DDR_PARAM_RESERVED', 4),
          ('BLCP_2ND_CKSUM', 4), ('BLCP_2ND_LOADADDR', 4), ('BLCP_2ND_SIZE', 4), ('BLCP_2ND_RUNADDR', 4),
          ('MONITOR_CKSUM', 4), ('MONITOR_LOADADDR', 4), ('MONITOR_SIZE', 4), ('MONITOR_RUNADDR', 4),
          ('LOADER_2ND_RESERVED0', 4), ('LOADER_2ND_LOADADDR', 4), ('LOADER_2ND_RESERVED1', 4),
          ('LOADER_2ND_RESERVED2', 4), ('LOADER_2ND_B_RESERVED0', 4), ('LOADER_2ND_B_LOADADDR', 4),
          ('LOADER_2ND_B_SIZE', 4), ('LOADER_2ND_B_RESERVED2', 4), ('ALIOS_BOOT_SIZE', 4),
          ('RESERVED_LAST', PARAM2_SIZE - 0x64)]

# Default chip_conf writes matching Sophgo tooling (AXI SRAM debug register + end marker).
CHIP_CONF_DEFAULT = [(0x0E00000C, 0xA0000001), (0x0E00000C, 0xA0000002), (0xFFFFFFA0, 0xFFFFFFFF)]


def _layout(fields):
    out, offset = {}, 0
    for name, size in fields:
        out[name] = (offset, size)
        offset += size
    return out, offset


P1, _p1_size = _layout(PARAM1)
P2, _p2_size = _layout(PARAM2)
assert _p1_size == PARAM1_SIZE and P1['BL_PK_SIG'][0] == PARAM1_CHECKED_END
assert _p2_size == PARAM2_SIZE


def check(data):
    """Compute ROM checksum: 0xCAFE0000 | CRC-16/XMODEM (poly 0x1021, init 0)."""
    return 0xCAFE0000 | binascii.crc_hqx(bytes(data), 0)


def pad(data, align=ALIGN, fill=b'\0'):
    data = bytes(data)
    return data + fill * (-len(data) % align)


def _put(buf, layout, name, value):
    off, size = layout[name]
    if isinstance(value, int):
        value = value.to_bytes(size, 'little')
    if len(value) > size:
        raise ValueError('%s: %d bytes > %d' % (name, len(value), size))
    buf[off:off + size] = bytes(value) + b'\0' * (size - len(value))


def _get(buf, layout, name):
    off, size = layout[name]
    return bytes(buf[off:off + size])


def _int(buf, layout, name):
    return int.from_bytes(_get(buf, layout, name), 'little')


def chip_conf(writes):
    return b''.join(struct.pack('<II', a, v) for a, v in writes)


def loader_2nd_stub(runaddr):
    """Return a minimal LOADER_2ND stub (`j .`) to satisfy FSBL when MONITOR never chains to it."""
    jump = 0x0200006f.to_bytes(4, 'little')      # jal x0, +32
    body = 0x0000006f.to_bytes(4, 'little')      # jal x0, 0
    return finish_loader_2nd(jump + LOADER_2ND_MAGIC + bytes(24) + body, runaddr)


def finish_loader_2nd(image, runaddr=None):
    """Pad a LOADER_2ND to 512 bytes and fill its SIZE, RUNADDR (if given) and CKSUM."""
    image = bytearray(pad(image))
    if image[4:8] != LOADER_2ND_MAGIC:
        raise ValueError('LOADER_2ND must carry the %r magic at offset 4' % LOADER_2ND_MAGIC)
    image[12:16] = struct.pack('<I', len(image))
    if runaddr is not None:
        image[16:24] = struct.pack('<Q', runaddr)
    image[8:12] = struct.pack('<I', check(image[12:]))
    return bytes(image)


def make_param1(bl2, blcp=b'', blcp_runaddr=BLCP_RUNADDR_DEFAULT, conf=None, param2_loadaddr=0):
    p = bytearray(PARAM1_SIZE)
    _put(p, P1, 'MAGIC1', PARAM1_MAGIC)
    _put(p, P1, 'NOR_INFO', b'\xff' * 36)
    conf = chip_conf(CHIP_CONF_DEFAULT if conf is None else conf)
    _put(p, P1, 'CHIP_CONF', conf)
    _put(p, P1, 'CHIP_CONF_SIZE', P1['CHIP_CONF'][1])   # the whole field, as Sophgo's tools write it
    _put(p, P1, 'BLCP_IMG_CKSUM', check(blcp))
    _put(p, P1, 'BLCP_IMG_SIZE', len(blcp))
    _put(p, P1, 'BLCP_IMG_RUNADDR', blcp_runaddr)
    _put(p, P1, 'BL2_IMG_CKSUM', check(bl2))
    _put(p, P1, 'BL2_IMG_SIZE', len(bl2))
    _put(p, P1, 'PARAM2_LOADADDR', param2_loadaddr)
    _put(p, P1, 'PARAM_CKSUM', check(p[P1['NAND_INFO'][0]:PARAM1_CHECKED_END]))
    return p


def make_fip(bl2, blcp=b'', monitor=None, monitor_runaddr=None, loader_2nd=None, blcp_2nd=None,
             blcp_2nd_runaddr=None, ddr_param=None, conf=None):
    """Build fip.bin bytes with 512-byte padded images and ROM checksums. Omits param2 when no
    second-stage image is provided."""
    bl2, blcp = pad(bl2), pad(blcp)
    body1 = blcp + bl2
    second = [x for x in (monitor, loader_2nd, blcp_2nd, ddr_param) if x is not None]
    if not second:
        return bytes(make_param1(bl2, blcp, conf=conf)) + body1
    param2_at = PARAM1_SIZE + len(body1)
    out = bytearray(make_param1(bl2, blcp, conf=conf, param2_loadaddr=param2_at)) + body1
    p2 = bytearray(PARAM2_SIZE)
    _put(p2, P2, 'MAGIC1', PARAM2_MAGIC)
    out += bytes(PARAM2_SIZE)

    def append(image):
        nonlocal out
        out = bytearray(pad(out))
        at = len(out)
        out += pad(image)
        return at

    if ddr_param is not None:
        image = pad(ddr_param)
        _put(p2, P2, 'DDR_PARAM_LOADADDR', append(image))
        _put(p2, P2, 'DDR_PARAM_SIZE', len(image))
        _put(p2, P2, 'DDR_PARAM_CKSUM', check(image))
    if blcp_2nd is not None:
        if blcp_2nd_runaddr is None:
            raise ValueError('BLCP_2ND needs a run address')
        image = pad(blcp_2nd)
        _put(p2, P2, 'BLCP_2ND_LOADADDR', append(image))
        _put(p2, P2, 'BLCP_2ND_SIZE', len(image))
        _put(p2, P2, 'BLCP_2ND_CKSUM', check(image))
        _put(p2, P2, 'BLCP_2ND_RUNADDR', blcp_2nd_runaddr)
    if monitor is not None:
        if monitor_runaddr is None:
            raise ValueError('MONITOR needs a run address')
        image = pad(monitor)
        _put(p2, P2, 'MONITOR_LOADADDR', append(image))
        _put(p2, P2, 'MONITOR_SIZE', len(image))
        _put(p2, P2, 'MONITOR_CKSUM', check(image))
        _put(p2, P2, 'MONITOR_RUNADDR', monitor_runaddr)
    if loader_2nd is not None:
        _put(p2, P2, 'LOADER_2ND_LOADADDR', append(finish_loader_2nd(loader_2nd)))
    _put(p2, P2, 'PARAM2_CKSUM', check(p2[P2['RESERVED1'][0]:]))
    out[param2_at:param2_at + PARAM2_SIZE] = p2
    return bytes(out)


def inspect(fip):
    """Validate a fip.bin image and return [(field, summary, error_or_None), ...]."""
    rows = []

    def row(name, value, ok=True, why=''):
        rows.append((name, value, None if ok else why))

    p1 = fip[:PARAM1_SIZE]
    if len(p1) < PARAM1_SIZE or _get(p1, P1, 'MAGIC1') != PARAM1_MAGIC:
        return [('param1', fip[:8], 'no "CVBL01" magic')]
    want = _int(p1, P1, 'PARAM_CKSUM')
    got = check(p1[P1['NAND_INFO'][0]:PARAM1_CHECKED_END])
    row('PARAM_CKSUM', '%#010x' % want, want == got, 'computed %#010x' % got)
    at = PARAM1_SIZE
    for part in ('BLCP', 'BL2'):
        size = _int(p1, P1, part + '_IMG_SIZE')
        want = _int(p1, P1, part + '_IMG_CKSUM')
        got = check(fip[at:at + size])
        row(part, 'at %#x size %#x cksum %#010x' % (at, size, want),
            want == got and at + size <= len(fip), 'computed %#010x (file %#x bytes)' % (got, len(fip)))
        at += size
    row('BLCP_IMG_RUNADDR', '%#x' % _int(p1, P1, 'BLCP_IMG_RUNADDR'))
    row('CHIP_CONF_SIZE', '%d' % _int(p1, P1, 'CHIP_CONF_SIZE'))
    conf = _get(p1, P1, 'CHIP_CONF')
    writes = []
    for i in range(0, len(conf), 8):
        a, v = struct.unpack_from('<II', conf, i)
        if a == 0 and v == 0:
            break
        writes.append('%#010x=%#010x' % (a, v))
    row('CHIP_CONF', ' '.join(writes))
    flags = _get(p1, P1, 'FIP_FLAGS')
    row('FIP_FLAGS', flags.hex(), flags == bytes(8), 'secure boot or encryption flags set')
    p2_at = _int(p1, P1, 'PARAM2_LOADADDR')
    row('PARAM2_LOADADDR', '%#x' % p2_at)
    if not p2_at:
        return rows
    p2 = fip[p2_at:p2_at + PARAM2_SIZE]
    if len(p2) < PARAM2_SIZE or _get(p2, P2, 'MAGIC1') != PARAM2_MAGIC:
        row('param2', '', False, 'no "CVLD02" magic at %#x' % p2_at)
        return rows
    want = _int(p2, P2, 'PARAM2_CKSUM')
    got = check(p2[P2['RESERVED1'][0]:])
    row('PARAM2_CKSUM', '%#010x' % want, want == got, 'computed %#010x' % got)
    for part, has_run in (('DDR_PARAM', False), ('BLCP_2ND', True), ('MONITOR', True)):
        at, size = _int(p2, P2, part + '_LOADADDR'), _int(p2, P2, part + '_SIZE')
        if not size:
            row(part, 'none')
            continue
        want = _int(p2, P2, part + '_CKSUM')
        got = check(fip[at:at + size])
        run = ' run %#x' % _int(p2, P2, part + '_RUNADDR') if has_run else ''
        row(part, 'at %#x size %#x cksum %#010x%s' % (at, size, want, run),
            want == got and at + size <= len(fip), 'computed %#010x' % got)
    at = _int(p2, P2, 'LOADER_2ND_LOADADDR')
    if at:
        if at + LOADER_2ND_HEADER > len(fip):
            row('LOADER_2ND', 'at %#x' % at, False, 'truncated header (file %#x bytes)' % len(fip))
        else:
            hdr = fip[at:at + LOADER_2ND_HEADER]
            magic = hdr[4:8]
            cksum, size, runaddr = struct.unpack_from('<IIQ', hdr, 8)
            if size < LOADER_2ND_HEADER or at + size > len(fip):
                row('LOADER_2ND', 'at %#x magic %r size %#x run %#x' % (at, magic, size, runaddr),
                    False, 'invalid or truncated size (file %#x bytes)' % len(fip))
            else:
                got = check(fip[at + 12:at + size])
                row('LOADER_2ND', 'at %#x magic %r size %#x run %#x entry %#x' %
                    (at, magic, size, runaddr, runaddr + 32),
                    got == cksum and magic in (b'BL33', b'B3MA', b'B3Z4'),
                    'cksum %#010x computed %#010x' % (cksum, got))
    else:
        row('LOADER_2ND', 'none', False, 'the FSBL panics without one')
    return rows


def _auto_int(s):
    return int(s, 0)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    mk = sub.add_parser('make', help='build fip.bin')
    mk.add_argument('-o', '--output', required=True)
    mk.add_argument('--bl2', required=True, help='first-stage loader (FSBL, or a program for SRAM)')
    mk.add_argument('--blcp', help='image for the 8051/small core the ROM loads with BL2')
    mk.add_argument('--monitor', help='machine-mode image the FSBL jumps to (µBL)')
    mk.add_argument('--monitor-runaddr', type=_auto_int)
    mk.add_argument('--loader-2nd', help='LOADER_2ND image (with its 32-byte header)')
    mk.add_argument('--loader-2nd-stub', type=_auto_int, metavar='RUNADDR',
                    help='a placeholder LOADER_2ND loaded at RUNADDR')
    mk.add_argument('--blcp-2nd', help='image for the small C906 core')
    mk.add_argument('--blcp-2nd-runaddr', type=_auto_int)
    mk.add_argument('--ddr-param', help='DDR parameter block (the CV181x FSBL does not read one)')
    mk.add_argument('--app', help='application image to load after BL2 (µBL), at --app-offset '
                    '(in the SRAM; µBL copies one linked for the DDR there at a cold start)')
    mk.add_argument('--app-end', type=_auto_int, default=0x30000,
                    help='where the SRAM the application may fill ends, from the start of BL2 '
                    '(default 0x30000: µBL\'s RAM starts there)')
    mk.add_argument('--app-offset', type=_auto_int, default=0x8000,
                    help='where the application starts, from the start of BL2 (default 0x8000)')
    info = sub.add_parser('info', help='print and check fip.bin')
    info.add_argument('fip')
    args = ap.parse_args(argv)

    def read(path):
        if path is None:
            return None
        with open(path, 'rb') as f:
            return f.read()

    if args.cmd == 'info':
        rows = inspect(read(args.fip))
        bad = 0
        for name, value, problem in rows:
            print('%-18s %s%s' % (name, value, '' if problem is None else '   <-- ' + problem))
            bad += problem is not None
        return 1 if bad else 0
    loader_2nd = read(args.loader_2nd)
    if args.loader_2nd_stub is not None:
        loader_2nd = loader_2nd_stub(args.loader_2nd_stub)
    bl2 = read(args.bl2)
    if args.app is not None:
        if len(bl2) > args.app_offset:
            ap.error('BL2 is %d bytes, longer than --app-offset 0x%x' % (len(bl2), args.app_offset))
        bl2 = bl2 + b'\xff' * (args.app_offset - len(bl2)) + read(args.app)
        if len(bl2) > args.app_end:
            ap.error('the application ends at 0x%x, past --app-end 0x%x' % (len(bl2), args.app_end))
    fip = make_fip(bl2, read(args.blcp) or b'', monitor=read(args.monitor),
                   monitor_runaddr=args.monitor_runaddr, loader_2nd=loader_2nd,
                   blcp_2nd=read(args.blcp_2nd), blcp_2nd_runaddr=args.blcp_2nd_runaddr,
                   ddr_param=read(args.ddr_param))
    with open(args.output, 'wb') as f:
        f.write(fip)
    print('%s: %d bytes' % (args.output, len(fip)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
