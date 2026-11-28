// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Priority selects written as loops: a leading-zero count (the highest set
// bit wins) and a select of data by the lowest set condition.  Each
// elaborates to a chain of gates, one per case, that the mapper rebuilds as
// a tree.
module t(input [63:0] x, input [31:0] c, input [127:0] d, output reg [6:0] n,
         output reg [3:0] y);
  always_comb begin
    n = 64;
    for (int i = 0; i < 64; i++) if (x[i]) n = 7'(63 - i);
    y = 4'ha;
    for (int i = 31; i >= 0; i--) if (c[i]) y = d[4 * i +: 4];
  end
endmodule
