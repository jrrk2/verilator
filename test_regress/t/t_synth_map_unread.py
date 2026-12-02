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
    '--map-only-output', mapped, '--map-only-verilog', verilog, '--struct-only-report'
],
             verilator_make_gmake=False,
             make_top_shell=False,
             make_main=False)

# before mapping: the counter (31 bits), the tree's register (7), the unread bits of part (11),
# the counter's carry chain and the memory never read
test.file_grep(
    test.compile_log_filename,
    r'map-unread: 49 register bits, 1 carry chains and 1 memories nothing reads removed')
# after: the distributed RAM's bits no one reads
test.file_grep(test.compile_log_filename, r'map-sweep: removed 4 cells nothing reads: 4 RAM64X1D')

# nextpnr's packer finds nothing to remove: every cell of plain logic is read by a cell that
# is not, or by one that is itself read, or drives an output
with open(mapped, encoding='utf-8') as fh:
    module = next(iter(json.load(fh)['modules'].values()))
cells = module['cells']
plain = {'LUT1', 'LUT2', 'LUT3', 'LUT4', 'LUT5', 'LUT6', 'FDRE', 'MUXF7', 'MUXF8', 'CARRY4'}
driver = {}
for name, cell in cells.items():
    for port, bits in cell['connections'].items():
        if cell['port_directions'][port] == 'output':
            for bit in bits:
                driver[bit] = name
live = {name for name, cell in cells.items() if cell['type'] not in plain}
work = list(live)
work += [
    driver[b] for p in module['ports'].values() if p['direction'] != 'input' for b in p['bits']
    if b in driver
]
while work:
    name = work.pop()
    live.add(name)
    cell = cells[name]
    for port, bits in cell['connections'].items():
        if cell['port_directions'][port] == 'input':
            work += [driver[b] for b in bits if b in driver and driver[b] not in live]
dead = sorted(set(cells) - live)
if dead:
    test.error(str(len(dead)) + ' cells nothing reads, the first ' + dead[0])
# the pads of input c, which only the tree read, stay: an IBUF is not plain logic
test.file_grep_count(mapped, r'"ibuf_c_[0-6]": \{', 7)

# and what is left computes what the source does
test.compile(top_filename='t/t_synth_map_unread_tb.v',
             verilator_flags2=['--binary', '--top-module', 'tb', verilog])

test.execute()

test.passes()
