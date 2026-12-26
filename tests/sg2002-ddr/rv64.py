#!/usr/bin/env python3
"""Emulate a linked licheervnano BL2 image in Unicorn using reference DDR read traces.

Usage: python3 rv64.py build/licheervnano /path/to/DDR-handoff [--profile 181-auto]
Assumes the licheervnano 256 MiB expected-size check. Requires unicorn >= 2.1 and pyelftools.
Verifies RV64 execution, 32-bit MMIO width and ordering, park-block publication, and conditional
copying of staged applications. Does not physically model DRAM, caches, clocks, or resets.

Execution phases: boot -> clocks -> ddr -> parked (stops when PARK_MAGIC is written).
By default the staging window starts with 0xFF (no staged application). For each profile, one
READY boot and one failed boot are re-run with a staged image to confirm that only READY copies
it into the DDR application region.
"""
import argparse
import csv
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import (Uc, UC_ARCH_RISCV, UC_MODE_RISCV64, UC_HOOK_CODE, UC_HOOK_MEM_READ,
                     UC_HOOK_MEM_WRITE, UC_MEM_READ, UC_PROT_READ, UC_PROT_EXEC)
from unicorn.riscv_const import UC_RISCV_REG_X0, UC_RISCV_REG_PC

BASE, PARK, RESET = 0x0C000000, 0x0C03F000, 0x03003024
STAGE, STAGE_SIZE = 0x0C008000, 160 * 1024
APP, APP_SIZE = 0x80000000, 1024 * 1024
SEC, BYPASS = 0x020B0000, 0x03002030
TIMER = 0x03000088
DDR_MAGIC, PARK_MAGIC = 0x31524444, 0x4B524150
READY, TYPE_ERROR, SIZE_ERROR, TEST_ERROR = 1, 2, 3, 5
PROFILES = {f"{family}-{name}": build
            for family in ("180", "181")
            for name, build in [("none", 0), ("auto", 1), ("1333", 1333), ("1600", 1600),
                                ("1866", 1866), ("2133", 2133)]
            if not (family == "180" and build == 1600)}


def read_rows(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def image(build):
    blob = (build / "mubl.bin").read_bytes()
    assert 0 < len(blob) <= 32768
    with (build / "mubl.elf").open("rb") as f:
        elf = ELFFile(f)
        assert elf.header.e_entry == BASE
        for segment in elf.iter_segments():
            if segment.header.p_type == "PT_LOAD":
                start = segment.header.p_paddr - BASE
                assert blob[start:start+segment.header.p_filesz] == segment.data()
        little = elf.get_section_by_name(".symtab").get_symbol_by_name("mubl_little_entry")[0]["st_value"]
    return blob, little


def staged_image():
    """Construct a synthetic staged application header (initial SP, entry, AP descriptor magic)
    and payload."""
    ap_sig = struct.pack("<II", 0xF1E4A240, 0x06916864)
    body = bytes((i * 37 + (i >> 8)) & 0xFF for i in range(STAGE_SIZE - 16))
    return struct.pack("<II", 0x80200000, APP + 0x100) + ap_sig + body


def boot(blob, little, words, staged=None):
    """Run one cold boot with ordered read stimuli. Return the 10-word DDR record (and, when
    `staged` is provided, whether the application region matches the staged image)."""
    reads = iter((addr, data) for op, addr, data in words if op == "R")
    observed, resets = [], []
    phase = "boot"
    cpu = Uc(UC_ARCH_RISCV, UC_MODE_RISCV64)
    # Only map the 32 KiB BL2, the 4 KiB park block and the staging window's first page. Any use
    # of µBL's RAM, .data/.bss or an actual DRAM address during cold boot fails on an unmapped
    # access, unless a staged image maps the whole window and the application region.
    regions = [(BASE, 0x8000), (PARK, 0x1000), (SEC, 0x1000), (0x03000000, 0x4000),
               (0x03050000, 0x1000), (0x08000000, 0x11000)]
    regions += [(STAGE, STAGE_SIZE), (APP, APP_SIZE)] if staged else [(STAGE, 0x1000)]
    for base, size in regions:
        cpu.mem_map(base, size)
    cpu.mem_write(BASE, blob)
    if staged:
        cpu.mem_write(STAGE, staged)
        cpu.mem_write(APP, b"\x5A" * APP_SIZE)
    else:
        cpu.mem_write(STAGE, b"\xFF" * 0x1000)
    cpu.mem_protect(BASE, 0x8000, UC_PROT_READ | UC_PROT_EXEC)
    cpu.mem_write(PARK, b"\xAA" * 4096)
    cpu.mem_write(RESET, struct.pack("<I", 0x7f))
    cpu.mem_write(0x03002804, struct.pack("<I", 0x001F0000))
    cpu.mem_write(0x03002904, struct.pack("<I", 0x00070000))
    ticks = 0
    started = requested = None

    def emulate(uc, pc, size, op):
        nonlocal ticks, started, requested
        if op & 0xFFFFF07F == 0xC0102073:
            ticks += 200
            uc.reg_write(UC_RISCV_REG_X0 + ((op >> 7) & 31), ticks)
            # Only the DDR's own delays sample the counter between its first and last access
            # (the training time is sampled just outside them).
            if phase == "ddr" and observed and len(observed) < len(words):
                if started is None:
                    started = ticks
                else:
                    assert requested is not None
                    if ticks - started >= requested:
                        started = requested = None
        elif (op & 0x7F) == 0x73 and ((op >> 7) & 31) != 0:
            uc.reg_write(UC_RISCV_REG_X0 + ((op >> 7) & 31), 0)
        uc.reg_write(UC_RISCV_REG_PC, pc + 4)

    # Substitute in the emulator only. T-Head custom-0 cache/sync instructions (opcode 0x0b) and
    # T-Head vendor CSR accesses (mxstatus/mhcr/mcor/mhint, 0x7c0..0x7c5) are ignored in this
    # cacheless model (reads return 0). rdtime gets a deterministic clock.
    for offset in range(0, len(blob)-3, 2):
        op, = struct.unpack_from("<I", blob, offset)
        is_thead_cmo = (op & 0x7F) == 0x0B
        is_thead_csr = (op & 0x7F) == 0x73 and ((op >> 12) & 7) != 0 and 0x7C0 <= (op >> 20) <= 0x7C5
        if is_thead_cmo or is_thead_csr or op & 0xFFFFF07F == 0xC0102073:
            pc = BASE + offset
            cpu.hook_add(UC_HOOK_CODE, emulate, op, pc, pc)

    def mmio(uc, access, addr, size, value, _):
        nonlocal phase, ticks, requested
        assert size == 4 and addr % 4 == 0, (addr, size)
        read = access == UC_MEM_READ
        if addr == TIMER:
            assert phase == "ddr" and not read and started is not None and requested is None
            requested = value
        else:
            assert started is None, "DDR delay missing a counter sample or returning too soon"
        if phase == "boot":
            assert addr == BYPASS and not read, ("the clocks come first", hex(addr))
            phase = "clocks"
        if phase == "clocks":
            if addr == RESET:
                if not read:
                    resets.append(value)
                    if len(resets) == 2:
                        phase = "ddr"     # the small core runs from here on
                return
            # System clocks and little-core entry programming are outside the DDR range.
            assert SEC <= addr < SEC + 0x100 or (0x03002000 <= addr < 0x03003000
                and not 0x03002950 <= addr <= 0x0300295C), hex(addr)
            return
        assert phase == "ddr" and addr != RESET and addr != BYPASS, hex(addr)
        if not observed:
            # Put the low half of the counter just short of a wrap, which then falls in the
            # DDR's own delays (forward only, as the time CSR runs).
            ticks = ((ticks + 0x400) | 0xFFFFFFFF) - 0x3FF
        if read:
            expected_addr, value = next(reads)
            assert addr == expected_addr, (len(observed), hex(addr), hex(expected_addr))
            uc.mem_write(addr, struct.pack("<I", value))
        observed.append(("R" if read else "W", addr, value & 0xFFFFFFFF))

    def parked(uc, access, addr, size, value, _):
        if addr == PARK and size == 4 and value == PARK_MAGIC:
            uc.emu_stop()

    cpu.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE, mmio, None, SEC, BASE-1)
    cpu.hook_add(UC_HOOK_MEM_WRITE, parked, None, PARK, PARK + 3)
    try:
        cpu.emu_start(BASE, BASE + 0x8000, count=400000 + (STAGE_SIZE // 8) * 8 if staged else 400000)
    except Exception:
        print("Error at", hex(cpu.reg_read(UC_RISCV_REG_PC)), "after", len(observed), "DDR events")
        raise
    assert next(reads, None) is None
    assert observed == words, next(((idx, a, b) for idx, (a, b) in enumerate(zip(observed, words), 1) if a != b),
                                  (len(observed), len(words)))
    if words and words[-1] == ("W", 0x08010000, 0x00050000):
        # A failed final test: BIST off, and no monitor was started.
        assert not any(0x08008000 <= addr < 0x08008600 for _, addr, _ in observed)
    assert resets == [0x3F, 0x7F] and phase == "ddr", (resets, phase)
    assert struct.unpack("<Q", cpu.mem_read(SEC + 0x20, 8))[0] == little
    assert struct.unpack("<I", cpu.mem_read(SEC + 4, 4))[0] & 0x2000
    # Stopped as the magic was written: the state is already IDLE, the magic is not yet stored.
    assert bytes(cpu.mem_read(PARK + 4, 4)) == b"IDLE"
    record = struct.unpack("<10I", cpu.mem_read(PARK + 88, 40))
    if not staged:
        return record
    region = bytes(cpu.mem_read(APP, APP_SIZE))
    if region == staged + b"\x5A" * (APP_SIZE - STAGE_SIZE):
        return record, True
    assert region == b"\x5A" * APP_SIZE, "a partial or misplaced copy"
    return record, False


def check(blob, little, build_id, trace, row, vec, staged_runs):
    words = [(e["op"], int(e["address"], 0), int(e["value"], 0)) for e in read_rows(trace)]
    rejected = vec["type_check"] != "consistent"
    if rejected:
        words = words[:3]  # checked entry stops immediately after publishing the chip ID
    actual = boot(blob, little, words)
    size = 0 if rejected else int(row["size_word"], 0)
    if rejected:
        status = TYPE_ERROR
    elif row["outcome"] == "halt":
        status = TEST_ERROR  # where the reference halts, µBL reports and parks
    else:
        status = READY if size == 8 else SIZE_ERROR
    vendor = int(vec["vendor"]) if vec["vendor"] != "unlisted" else 0
    expected = (DDR_MAGIC, status, int(row["conf"], 0), int(row["efuse"], 0),
                int(row["chip_id"], 0), vendor, build_id, int(vec["pll_rate"]), size)
    assert actual[:9] == expected and actual[9] != 0, (actual, expected)
    result = {READY: "ready", TYPE_ERROR: "type error", SIZE_ERROR: "size error",
              TEST_ERROR: "test error"}[status]
    ready = status == READY
    if ready not in staged_runs:
        record, copied = boot(blob, little, words, staged_image())
        assert record[:9] == expected and copied == ready, (record, copied, ready)
        staged_runs.add(ready)
        result += ", staged image " + ("copied" if copied else "left in the SRAM")
    print(f'{row["trace"]:22} {len(words):4} ordered 32-bit DDR accesses, {result}')
    return len(words)


def main():
    if not __debug__:
        raise SystemExit("Use Python without -O to enable assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument("handoff", type=Path)
    parser.add_argument("--profile", choices=sorted(PROFILES), default="181-1866")
    args = parser.parse_args()
    blob, little = image(args.build)
    build_id = PROFILES[args.profile]
    if build_id == 0:
        assert boot(blob, little, []) == (DDR_MAGIC,) + (0,) * 9
        print(f"{args.profile} stub, no DDR accesses, small core released with DDR off")
        return
    vectors = {v["case"]: v for v in read_rows(args.handoff / "vectors/index.csv")}
    traces = args.handoff / "traces"
    cases = [r for r in read_rows(traces / "index.csv") if r["case"].startswith(args.profile + "-")]
    assert cases
    staged_runs = set()
    total = sum(check(blob, little, build_id, traces / (r["trace"] + ".csv"), r, vectors[r["case"]],
                      staged_runs)
                for r in cases)
    print(f"{args.profile} passed {len(cases)} boots, {total} transactions, "
          f"staged copies checked for {', '.join(sorted('ready' if r else 'failed' for r in staged_runs))}")


if __name__ == "__main__":
    main()
