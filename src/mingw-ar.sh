#!/bin/sh
# SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
# SPDX-License-Identifier: LGPL-3.0-only OR Artistic-2.0
# ar with the member list in a response file: MinGW's ar.exe is a native program, and
# libabc.a has more objects than fit in a Windows command line (32 KiB)
# (the first argument is the ar to run: ar, or x86_64-w64-mingw32-ar cross-compiling)
ar=$1 op=$2 lib=$3
shift 3
rsp=$(mktemp)
printf '%s\n' "$@" > "$rsp"
"$ar" "$op" "$lib" @"$rsp"
status=$?
rm -f "$rsp"
exit $status
