#!/usr/bin/env python3
# DESCRIPTION: Verilator: Verilog Test driver/expect definition
#
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0

import vltest_bootstrap

test.scenarios('vlt')

LUT_LIMIT = 300

mapped = test.obj_dir + '/mapped.v'
test.compile(verilator_flags2=[
    '--map-only-output', test.obj_dir + '/mapped.json', '--map-only-verilog', mapped,
    '--map-only-partition-min', '1', '--map-only-no-iobuf', '--struct-only-report'
],
             verilator_make_gmake=False,
             make_top_shell=False,
             make_main=False)

test.compile(top_filename='t/t_synth_map_index_tb.v',
             verilator_flags2=['--binary', '--top-module', 'tb', mapped])

test.execute()

# A case for each value of the variable: some hundreds of LUTs. A case for each bit of the
# vectors would be thousands.
luts = sum(1 for line in open(mapped, encoding='utf8') if line.lstrip().startswith('LUT'))
if luts > LUT_LIMIT:
    test.error("mapped to " + str(luts) + " LUTs, more than " + str(LUT_LIMIT))

test.passes()
