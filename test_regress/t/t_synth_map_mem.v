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
module t(input clk, input we, input [10:0] wa, input [10:0] ra, input [31:0] wd,
         output [31:0] idle_q, output [31:0] live_q);
  // Written nowhere in this instance: no block RAM, every read 0
  fifo u_idle(.clk(clk), .w_valid(1'b0), .wa(wa[9:0]), .ra(ra[9:0]), .wd(wd), .rd(idle_q));
  fifo u_live(.clk(clk), .w_valid(we), .wa(wa[9:0]), .ra(ra[9:0]), .wd(wd), .rd(live_q));
endmodule
