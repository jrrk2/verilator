// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Memories the mapper must see through the hierarchy and the read registers
module fifo(input clk, input w_valid, input [9:0] wa, input [9:0] ra, input [31:0] wd,
            output reg [31:0] rd);
  reg [31:0] mem[1024];
  always @(posedge clk) begin
    if (w_valid && wa != ra) mem[wa] <= wd;  // the enable a function of the tied-off input
    rd <= mem[ra];
  end
endmodule
module t(input clk, input we, input re, input [3:0] be, input [10:0] wa, input [10:0] ra,
         input [31:0] wd, output [31:0] idle_q, output [31:0] live_q, output reg [31:0] cat_q,
         output reg [31:0] deep_q, output reg [31:0] deep_wq);
  // Written nowhere in this instance: no block RAM, every read 0
  fifo u_idle(.clk(clk), .w_valid(1'b0), .wa(wa[9:0]), .ra(ra[9:0]), .wd(wd), .rd(idle_q));
  fifo u_live(.clk(clk), .w_valid(we), .wa(wa[9:0]), .ra(ra[9:0]), .wd(wd), .rd(live_q));

  // Byte arrays read together into one register: each a synchronous read, a block RAM
  reg [7:0] m0[512];
  reg [7:0] m1[512];
  reg [7:0] m2[512];
  reg [7:0] m3[512];
  always @(posedge clk) begin
    if (we & be[0]) m0[wa[8:0]] <= wd[7:0];
    if (we & be[1]) m1[wa[8:0]] <= wd[15:8];
    if (we & be[2]) m2[wa[8:0]] <= wd[23:16];
    if (we & be[3]) m3[wa[8:0]] <= wd[31:24];
    if (re) cat_q <= {m3[ra[8:0]], m2[ra[8:0]], m1[ra[8:0]], m0[ra[8:0]]};
  end

  // 2048 words written in bytes: two byte lanes to a tile (x18)
  reg [31:0] deep[2048];
  always @(posedge clk) deep_q <= deep[ra];
  always @(posedge clk) begin
    for (int b = 0; b < 4; ++b) if (we & be[b]) deep[wa][8*b+:8] <= wd[8*b+:8];
    deep_wq <= deep[wa];
  end
endmodule
