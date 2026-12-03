// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Selects at a place a variable chooses, where the place is a constant times the variable plus
// a constant: one case for each value of the variable, not one for each bit of the vector.

module t (
    input clk,
    input [1:0] lane,
    input [3:0] strb,
    input [31:0] d,
    input [1:0] sel,
    input we,
    input [7:0] a,
    input [15:0] b,
    input signed [31:0] n,
    input [2:0] p,
    output logic [127:0] line,
    output [99:0] q,
    output logic [47:0] w,
    output logic [63:0] ring,
    output [7:0] ra,
    output [24:0] re,
    output [31:0] rl
);
  typedef struct packed {
    logic valid;
    logic [7:0] a;
    logic [15:0] b;
  } e_t;
  e_t [3:0] r;
  assign q = r;

  always_ff @(posedge clk) begin
    // a part-select whose base is a multiple of the variable and a loop's constant
    for (int i = 0; i < 4; i++) if (strb[i]) line[32*lane+8*i+:8] <= d[8*i+:8];
    // fields of an element of a packed array of structs
    if (we) begin
      r[sel].a <= a;
      r[sel].b <= b;
      r[sel].valid <= 1'b1;
    end
    // an int for the variable
    if (we) w[n*12+4+:4] <= a[3:0];
    // a sum that is meant to wrap
    if (we) ring[8*3'(p+3'd1)+:8] <= a;
  end

  // the same forms read
  assign ra = r[sel].a;
  assign re = r[sel];
  assign rl = line[32*lane+:32];
endmodule
