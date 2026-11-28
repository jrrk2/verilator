#!/usr/bin/env python3
# DESCRIPTION: Verilator: Verilog Test driver/expect definition
#
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0

import vltest_bootstrap

test.scenarios('vlt')
test.top_filename = 't/t_synth_map_unread.v'

mapped = test.obj_dir + '/mapped.json'
test.compile(verilator_flags2=[
    '--map-only-output', mapped, '--map-only-keep-unread', '--struct-only-report'
],
             verilator_make_gmake=False,
             make_top_shell=False,
             make_main=False)

# everything nothing reads is still there
test.file_grep_not(test.compile_log_filename, r'map-unread|map-sweep')
test.file_grep_count(mapped, r'"type": "RAM64X1D"', 14)
test.file_grep_count(mapped, r'"type": "FD', 68)

test.passes()
