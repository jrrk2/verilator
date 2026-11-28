// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// An input port's default value (IEEE 1800-2023 23.2.2.4) is its value only
// where an instance leaves the port unconnected
module sub(input logic clk, input logic [2:0] a = 3'd5, input [1:0] b = 2'd2,
           output logic [4:0] q);
  always_ff @(posedge clk) q <= {a, b};
endmodule
module t(input clk, input [2:0] d, input [1:0] e, output [4:0] q, output [4:0] q2);
  sub u(.clk(clk), .a(d), .b(e), .q(q));
  sub u2(.clk(clk), .q(q2));
endmodule
