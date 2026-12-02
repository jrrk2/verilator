#!/usr/bin/env python3
# DESCRIPTION: Verilator: Verilog Test driver/expect definition
#
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0

import json

import vltest_bootstrap

test.scenarios('vlt')

mapped = test.obj_dir + '/mapped.json'
verilog = test.obj_dir + '/mapped.v'
test.compile(verilator_flags2=[
    '--map-only-output', mapped, '--map-only-verilog', verilog, '--map-only-no-iobuf',
    '--map-only-no-wide-lut', '--struct-only-report'
],
             verilator_make_gmake=False,
             make_top_shell=False,
             make_main=False)

test.file_grep(test.compile_log_filename, r'map-chains: 11 chains of gates rebuilt')

# LUT levels on the deepest path: 4, where the chains as written take 13
with open(mapped, encoding='utf-8') as fh:
    cells = next(iter(json.load(fh)['modules'].values()))['cells'].values()
driver = {}
for cell in cells:
    for bit in cell['connections']['O']:
        driver[bit] = cell
levels = {}


def level(cell):
    if id(cell) not in levels:
        levels[id(cell)] = 1 + max((level(driver[b])
                                    for p, bits in cell['connections'].items() if p != 'O'
                                    for b in bits if b in driver),
                                   default=0)
    return levels[id(cell)]


depth = max(level(cell) for cell in cells)
if depth != 4:
    test.error('mapped logic is ' + str(depth) + ' LUTs deep, expected 4')

# and it computes what the source does
test.compile(top_filename='t/t_synth_map_chains_tb.v',
             verilator_flags2=['--binary', '--top-module', 'tb', verilog])

test.execute()

test.passes()
