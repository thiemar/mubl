#!/usr/bin/env python3
"""Compile the SG2002 DDR driver for the host and verify its register access stream against traces.

    python3 tests/sg2002-ddr/run.py /path/to/DDR-handoff
    python3 tests/sg2002-ddr/run.py /path/to/DDR-handoff 181-auto-v03 --opt s --capture build/ddr

The C runner receives read stimuli only. A timeout passes only for expected permanent halts, with
a matching capture. Stalled polls are tested with edited traces and a low DDR_POLL_LIMIT.
"""

import argparse
import csv
import hashlib
from itertools import zip_longest
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
DDR = HERE.parents[1] / 'src/hal/sg2002/ddr'
BUILDS = {'ddr_auto_x16': 1, 'ddr2_1333_x16': 1333, 'ddr3_1600_x16': 1600,
          'ddr3_1866_x16': 1866, 'ddr3_2133_x16': 2133}
FAMILIES = {'cv180x': 180, 'cv181x': 181}
POLL_LIMIT = 64                         # for the stalled polls; the driver's own is far higher


def compile_host(cc, opt, family, build, poll_limit, folder):
    binary = folder / f'ddr-{family}-{build}-{poll_limit}'
    sources = sorted(DDR.glob('*.c')) if build else [DDR / 'init.c']
    subprocess.run([cc, '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wundef', '-Wshadow',
                    '-O' + opt, '-DDDR_HOST_TEST', f'-DDDR_FAMILY={family}', f'-DDDR_BUILD={build}',
                    *([f'-DDDR_POLL_LIMIT={poll_limit}U'] if poll_limit else []),
                    '-I', DDR, HERE / 'runner.c', *sources, '-o', binary], check=True)
    return binary


def compare(binary, name, events, outcome, capture, boot=None):
    stimuli = 'address,value\n' + ''.join(e[2:] + '\n' for e in events if e.startswith('R,'))
    command = [binary]
    if boot is not None:
        command.append('--boot')
    try:
        result = subprocess.run(command, input=stimuli.encode(), capture_output=True,
                                timeout=2 if outcome == 'return' else 0.3)
        data = result.stdout
        observed = 'return' if result.returncode == 0 else f'exit {result.returncode}'
        error = result.stderr
    except subprocess.TimeoutExpired as exc:
        data = exc.output or b''
        observed = 'deadline'
        error = exc.stderr or b''
    if capture:
        (capture / (name + '.csv')).write_bytes(data)
    lines = data.decode().splitlines()
    if not lines or lines[0] != 'op,address,value':
        raise ValueError(f'{name} missing capture ({observed})')
    for i, (expected, actual) in enumerate(zip_longest(events, lines[1:]), 1):
        if actual != expected:
            raise ValueError(f'{name} event {i}, expected {expected}, got {actual}. '
                             f'{error.decode().strip()}')
    terminal = 'return' if outcome == 'return' else 'deadline'
    if observed != terminal:
        raise ValueError(f'{name} expected {outcome}, got {observed}. {error.decode().strip()}')
    if boot is not None and observed == 'return':
        observed_boot = tuple(map(int, error.split()))
        if observed_boot != boot:
            raise ValueError(f'{name} expected status and info {boot}, got {observed_boot}')


def check_boot(binary, profile, trace, stream, capture):
    # sg2002_ddr_boot() rejects incompatible memory types immediately after identification,
    # returns a geometry error for unsupported x16 timings, and returns test-failed where the
    # reference halts permanently.
    size = int(trace['size_word'], 16)
    status = 0
    if profile['type_check'] != 'consistent':
        status, size, stream = 1, 0, stream[:3]
    elif trace['outcome'] == 'halt':
        status = 3
    else:
        master, = (int(e.split(',')[2], 16) for e in stream if e.startswith('R,0x08004000,'))
        if master & 0xC0003000 != 0x80001000 or not 6 <= size <= 10:
            status = 2
    vendor = 0 if profile['vendor'] == 'unlisted' else int(profile['vendor'])
    boot = (status, int(trace['conf'], 16), int(trace['efuse'], 16), int(trace['chip_id'], 16),
            vendor, int(profile['pll_rate']), size)
    compare(binary, 'boot-' + trace['trace'], stream, 'return', capture, boot)
    return status


def run(args):
    # Check the handoff data before using it. No code from the handoff is executed.
    manifest = (args.handoff / 'SHA256SUMS').read_text().splitlines()
    hashes = {name: digest for digest, name in (line.split() for line in manifest)}

    def rows(name):
        data = (args.handoff / name).read_bytes()
        if hashlib.sha256(data).hexdigest() != hashes[name]:
            raise ValueError(f'{name} failed handoff checksum')
        return list(csv.DictReader(data.decode().splitlines()))

    profiles = {r['case']: r for r in rows('vectors/index.csv')}
    traces = {r['trace']: r for r in rows('traces/index.csv')}
    selection = args.trace or list(traces)
    unknown = set(selection) - traces.keys()
    if unknown:
        raise ValueError(f'unknown traces: {sorted(unknown)}')

    def events(name):
        trace = traces[name]
        result = [f"{r['op']},{r['address']},{r['value']}" for r in rows(f'traces/{name}.csv')]
        if len(result) != int(trace['reads']) + int(trace['writes']):
            raise ValueError(f'{name} wrong length in index')
        return result

    for opt in args.opt or ('0', 's'):
        capture = args.capture and args.capture / ('O' + opt)
        if capture:
            capture.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory() as tmp:
            binaries = {}

            def host(family, build, poll_limit=None):
                key = family, build, poll_limit
                if key not in binaries:
                    binaries[key] = compile_host(args.cc, opt, *key, Path(tmp))
                return binaries[key]

            total = halts = 0
            guarded = [0, 0, 0, 0]
            for name in selection:
                trace = traces[name]
                stream = events(name)
                if trace['outcome'] == 'halt':
                    if stream[-1] != 'W,0x08010000,0x00050000':
                        raise ValueError(f'{name} missing BIST cleanup')
                    halts += 1
                elif trace['outcome'] != 'return':
                    raise ValueError(f'{name} unknown outcome')
                profile = profiles[trace['case']]
                binary = host(FAMILIES[profile['family']], BUILDS[profile['build']])
                compare(binary, name, stream, trace['outcome'], capture)
                guarded[check_boot(binary, profile, trace, stream, capture)] += 1
                total += len(stream)

            for family in (180, 181):
                compare(host(family, 0), f'{family}-none', [], 'return', capture)
                compare(host(family, 0), f'boot-{family}-none', [], 'return', capture, (0,) * 7)

            # Never lock the PLL, keeping all non-status bits intact: the poll gives up after
            # exactly POLL_LIMIT reads and the rest of the sequence follows.
            stream = events('test-181-clock-2')
            if stream[18:20] != ['R,0x08006010,0x6f404200', 'R,0x08006010,0x6f40c200']:
                raise ValueError('missing first PLL poll')
            compare(host(181, 1, POLL_LIMIT), 'stuck-pll',
                    stream[:18] + [stream[18]] * POLL_LIMIT + stream[20:], 'return', capture)
            # Never finish one of the two final tests: the DDR must not pass for usable, and BIST
            # is disabled as after an error.
            for name in ('180-1866-v01', '181-1866-v01'):
                stream = events(name)
                trace = traces[name]
                profile = profiles[trace['case']]
                binary = host(FAMILIES[profile['family']], BUILDS[profile['build']], POLL_LIMIT)
                starts = [i for i, e in enumerate(stream) if e == 'W,0x08010000,0x00030003']
                for test, start in zip(('prbs', 'sram'), starts[-2:]):
                    errors = [f'R,0x080100{i:02x},0x00000000' for i in range(0x88, 0x98, 4)]
                    hung = (stream[:start + 1] + ['R,0x08010080,0x00000000'] * POLL_LIMIT +
                            errors + ['W,0x08010000,0x00050000'])
                    check_boot(binary, profile, {**trace, 'trace': f'hung-{test}-{name}',
                                                 'outcome': 'halt'}, hung, capture)
            print(f'-O{opt} passed {len(selection)} traces, {total} events, '
                  f'{len(selection) - halts} returns and {halts} halts. '
                  f'Boot entry passed {guarded[0]} successes, {guarded[1]} unsupported, '
                  f'{guarded[2]} geometry errors and {guarded[3]} failed final tests. '
                  'Both stubs, stuck PLL and hung final tests passed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('handoff', type=Path, help='extracted DDR-handoff directory')
    parser.add_argument('trace', nargs='*', help='trace IDs, default all')
    parser.add_argument('--opt', action='append', choices=['0', 's'], help='optimization, default both')
    parser.add_argument('--cc', default=os.environ.get('HOSTCC', 'cc'))
    parser.add_argument('--capture', type=Path, help='save captures by optimization and trace')
    try:
        run(parser.parse_args())
    except (ValueError, OSError, KeyError, subprocess.CalledProcessError) as exc:
        sys.exit(f'DDR test failed: {exc}')
