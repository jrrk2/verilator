// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Block RAM reads under an enable, each into its own slice of one register
module t(input clk, input we, input re, input [1:0] be, input [8:0] wa, input [8:0] ra,
         input [14:0] d, output logic [14:0] q);
  (* ram_style = "block" *) logic [6:0] m0[0:511];
  (* ram_style = "block" *) logic [7:0] m1[0:511];
  always_ff @(posedge clk) begin
    if (we & be[0]) m0[wa] <= d[6:0];
    if (we & be[1]) m1[wa] <= d[14:7];
  end
  always_ff @(posedge clk) if (re) q[6:0] <= m0[ra];
  always_ff @(posedge clk) if (re) q[14:7] <= m1[ra];
endmodule
