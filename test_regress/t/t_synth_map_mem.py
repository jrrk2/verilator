#!/usr/bin/env python3
# DESCRIPTION: Verilator: Verilog Test driver/expect definition
#
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0

import vltest_bootstrap

test.scenarios('vlt')

mapped = test.obj_dir + '/mapped.json'
verilog = test.obj_dir + '/mapped.v'
test.compile(verilator_flags2=[
    '--map-only-output', mapped, '--map-only-verilog', verilog, '--map-only-no-iobuf',
    '--struct-only-report'
],
             verilator_make_gmake=False,
             make_top_shell=False,
             make_main=False)

# the FIFO never written is no block RAM, the one written is
test.file_grep_count(mapped, r'"u_idle_[^"]*": \{[^\n]*"type": "RAMB36E1"', 0)
test.file_grep_count(mapped, r'"u_live_[^"]*": \{[^\n]*"type": "RAMB36E1"', 1)
# byte arrays read into one register: a block RAM each
test.file_grep_count(mapped, r'"m[0-3]_inst[^"]*": \{[^\n]*"type": "RAMB36E1"', 4)
test.file_grep_not(mapped, r'"type": "RAM64X1D"')
# 2048 words in four byte lanes: two x18 tiles
test.file_grep_count(mapped, r'"deep_tile[^"]*": \{[^\n]*"type": "RAMB36E1"', 2)

test.compile(top_filename='t/t_synth_map_mem_tb.v',
             verilator_flags2=['--binary', '--top-module', 'tb', verilog])

test.execute()

test.passes()
