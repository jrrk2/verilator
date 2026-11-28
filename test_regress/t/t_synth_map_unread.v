// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Logic nothing reads, beside logic that is read.  Each submodule's output is
// left open by the parent.

// A counter: its flip-flops and its carry chain
module counter(input clk, output reg [30:0] count);
  initial count = 0;
  always @(posedge clk) count <= count + 31'd1;
endmodule

// A register behind a tree of LUTs, the only reader of input c
module tree(input clk, input [14:0] a, input [14:0] b, input [6:0] c, output reg [6:0] o);
  initial o = 0;
  always @(posedge clk) o <= {7{^(a & b)}} ^ (a[6:0] | b[13:7]) ^ c;
endmodule

module t(input clk, input [14:0] a, input [14:0] b, input [6:0] c, input we,
         output reg [14:0] q, output [6:0] y);
  counter u_counter(.clk(clk), .count());
  tree u_tree(.clk(clk), .a(a), .b(b), .c(c), .o());

  // A register of which four bits are read
  reg [14:0] part = 0;
  always @(posedge clk) part <= a ^ {b[7:0], b[14:8]};

  // A distributed RAM of which three bits are read
  reg [6:0] mem[64];
  always @(posedge clk) if (we) mem[a[5:0]] <= b[6:0];
  wire [6:0] mem_rd = mem[b[13:8]];

  // A distributed RAM whose reads go nowhere
  reg [6:0] dead_mem[64];
  always @(posedge clk) if (we) dead_mem[b[5:0]] <= a[6:0];
  wire [6:0] dead_rd = dead_mem[a[13:8]];

  always @(posedge clk) q <= a + b;
  assign y = a[6:0] ^ b[6:0] ^ {3'b0, part[3:0]} ^ {mem_rd[2:0], 4'b0};
endmodule
