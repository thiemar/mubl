#!/usr/bin/env python3
"""Compile the reference DDR register CSVs and profile index into read-only C tables (vectors.inc).

    python3 tools/sg2002_ddr_vectors.py /path/to/DDR-handoff/vectors [--check]

Normal firmware builds use the checked-in vectors.inc; the CSVs are needed only for regeneration
or verification.
"""

import argparse
import csv
from pathlib import Path

OUT = Path(__file__).resolve().parents[1] / 'src/hal/sg2002/ddr/vectors.inc'
BUILDS = {'ddr_auto_x16': 1, 'ddr2_1333_x16': 1333, 'ddr3_1600_x16': 1600,
          'ddr3_1866_x16': 1866, 'ddr3_2133_x16': 2133}
FAMILIES = {'cv180x': 180, 'cv181x': 181}
COUNTS = {'controller': 13, 'phy': 6, 'patches': 7, 'pins': 20}


def rows(path):
    with path.open(encoding='ascii', newline='') as stream:
        yield from csv.DictReader(stream)


def read_vector(path, kind):
    steps = []
    valid_ops = {'controller': ('W', 'ADD'), 'phy': ('W',), 'patches': ('MASK',), 'pins': ('W',)}
    lo, hi = (0x4000, 0x4600) if kind == 'controller' else (0, 0xB54)
    for i, row in enumerate(rows(path), 1):
        op = row['op']
        off = int(row['address'], 0) - 0x08000000
        word = int(row['value'], 0)
        mask = int(row['mask'], 0) if row['mask'] else None
        if (int(row['step']) != i or op not in valid_ops[kind] or off % 4 or not lo <= off <= hi
                or not 0 <= word <= 0xFFFFFFFF or (kind == 'pins' and off != 4 * (i - 1))
                or mask != (0xFFFFFFFF if op == 'MASK' else None)):
            raise ValueError(f'{path.name} step {i} is invalid or needs a new vector encoding')
        steps.append((off, op, word))
    required = {'phy': 170, 'pins': 12}
    if not steps or (kind in required and len(steps) != required[kind]):
        raise ValueError(f'{path.name} has an invalid length')
    return steps


def read_index(path, names):
    profiles = {}
    uses = {name: set() for name in names}
    for row in rows(path):
        key = FAMILIES[row['family']], BUILDS[row['build']]
        routes = profiles.setdefault(key, {})
        vendor = row['vendor']
        match = row['package_match']
        if vendor != 'unlisted' and not 1 <= int(vendor) <= 31:
            raise ValueError(f'Invalid vendor in {row["case"]}')
        if match == 'all':
            v = 0 if vendor == 'unlisted' else int(vendor)
        elif key[0] == 181 and vendor == '12' and match in ('P1', 'other'):
            v = 32 if match == 'P1' else 12
        else:
            raise ValueError(f'Unsupported package match in {row["case"]}')
        if v in routes:
            raise ValueError(f'Duplicate index entry for {key}, vendor slot {v}')
        for kind in COUNTS:
            name = row[kind]
            if name == '-' and kind in ('patches', 'pins'):
                continue
            if name not in names or not name.startswith(kind + '-'):
                raise ValueError(f'Invalid {kind} in {row["case"]}')
            uses[name].add(key)
        routes[v] = row
    if len(profiles) != 9 or not all(uses.values()):
        raise ValueError('Expected all 9 builds and all 46 vectors')
    for (family, build), routes in profiles.items():
        required = set(range(17))
        if family == 181:
            required.update((17, 29, 30, 31, 32))
        if set(routes) != required or (family == 180 and build == 1600):
            raise ValueError(f'Invalid index coverage for {family}/{build}')
        # All other codes use the unlisted row. CV180x has one route for vendor 12.
        routes.setdefault(32, routes[12])
        for v in range(32):
            routes.setdefault(v, routes[0])
    return profiles, uses


def lines(items, width, indent='    '):
    for i in range(0, len(items), width):
        yield indent + ', '.join(items[i:i + width]) + ','


def symbol(name):
    return name[:-4].replace('-', '_') if name != '-' else '0'


def generate(directory):
    vectors = {}
    for kind, count in COUNTS.items():
        for n in range(1, count + 1):
            name = f'{kind}-{n:02}.csv'
            vectors[name] = read_vector(directory / name, kind)
    profiles, uses = read_index(directory / 'index.csv', vectors)
    pool = {}
    sequences = []
    pins = []
    for name, steps in vectors.items():
        if name.startswith('pins-'):
            pins.append('    {   /* ' + name + ' */')
            pins.extend(lines([f'0x{value:08X}U' for _, _, value in steps], 6, '        '))
            pins.append('    },')
            continue
        # Keep only the vectors reachable in this build. Preserve every repeated address.
        where = [f'(DDR_FAMILY == {f} && DDR_BUILD == {b})' for f, b in sorted(uses[name])]
        sequences.append('#if ' + ' || '.join(where))
        sequences.append(f'static const struct step {symbol(name)}[] = {{')
        items = []
        for off, op, word in steps:
            ref = pool.setdefault(word, len(pool))
            items.append(f'{{0x{off:04X}, OP_{op}, {ref}}}')
        sequences.extend(lines(items + ['{0, OP_END, 0}'], 4))
        sequences.extend(['};', '#endif', ''])
    if len(pool) > 256:
        raise ValueError('Operand indices no longer fit in uint8_t')

    out = ['/* Generated by tools/sg2002_ddr_vectors.py from DDR-handoff/vectors. */', '',
           'static const uint32_t operands[] = {']
    out.extend(lines([f'0x{value:08X}U' for value in pool], 6))
    out.extend(['};', '', 'static const uint32_t pin_maps[][12] = {', *pins, '};', '', *sequences])
    for (family, build), rows_by_vendor in sorted(profiles.items()):
        out.append(f'#if DDR_FAMILY == {family} && DDR_BUILD == {build}')
        setups = {}
        routes = []
        for v in range(33):
            row = rows_by_vendor[v]
            trio = tuple(symbol(row[key]) for key in ('controller', 'phy', 'patches'))
            setup = setups.setdefault(trio, len(setups))
            pin = int(row['pins'][5:7]) if row['pins'] != '-' else 0
            routes.append(f'{{{setup}, {pin}}}')
        out.append('static const struct setup setups[] = {')
        out.extend('    {' + ', '.join(s) + '},' for s in setups)
        out.extend(['};', '/* Vendor slots 0..31, then vendor 12 for package 1. */',
                    'static const struct route routes[] = {'])
        out.extend(lines(routes, 8))
        out.extend(['};', '#endif', ''])
    return '\n'.join(out).encode('ascii')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('vectors', type=Path)
    ap.add_argument('--check', action='store_true', help='fail if the checked-in tables differ')
    args = ap.parse_args()
    data = generate(args.vectors)
    if args.check:
        if not OUT.exists() or OUT.read_bytes() != data:
            ap.error(f'{OUT} is missing or stale')
        print('DDR vector tables match the handoff.')
    else:
        OUT.write_bytes(data)


if __name__ == '__main__':
    main()
