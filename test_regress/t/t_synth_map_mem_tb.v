// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_mem.v against its behaviour, with
// models of the cells it is made of

module LUT1 #(parameter [1:0] INIT = 0) (input I0, output O);
  assign O = INIT[I0];
endmodule
module LUT2 #(parameter [3:0] INIT = 0) (input I0, input I1, output O);
  assign O = INIT[{I1, I0}];
endmodule
module LUT3 #(parameter [7:0] INIT = 0) (input I0, input I1, input I2, output O);
  assign O = INIT[{I2, I1, I0}];
endmodule
module LUT4 #(parameter [15:0] INIT = 0) (input I0, input I1, input I2, input I3, output O);
  assign O = INIT[{I3, I2, I1, I0}];
endmodule
module LUT5 #(parameter [31:0] INIT = 0) (input I0, input I1, input I2, input I3, input I4, output O);
  assign O = INIT[{I4, I3, I2, I1, I0}];
endmodule
module LUT6 #(parameter [63:0] INIT = 0)
  (input I0, input I1, input I2, input I3, input I4, input I5, output O);
  assign O = INIT[{I5, I4, I3, I2, I1, I0}];
endmodule
module MUXF7(input I0, input I1, input S, output O);
  assign O = S ? I1 : I0;
endmodule
// RAMB36E1 in TDP mode, READ_FIRST, no output registers, both ports on one clock: the x36 /
// x18 / x9 / x1 shapes, byte write enables WEA[j] / WEBWE[j] (x18: [j % 2]), parity not kept
module RAMB36E1 #(parameter RAM_MODE = "TDP", parameter WRITE_MODE_A = "READ_FIRST",
                  parameter WRITE_MODE_B = "READ_FIRST", parameter integer READ_WIDTH_A = 0,
                  parameter integer WRITE_WIDTH_A = 0, parameter integer READ_WIDTH_B = 0,
                  parameter integer WRITE_WIDTH_B = 0, parameter integer DOA_REG = 0,
                  parameter integer DOB_REG = 0)
  (input CLKARDCLK, input CLKBWRCLK, input ENARDEN, input ENBWREN, input REGCEAREGCE,
   input REGCEB, input RSTRAMARSTRAM, input RSTRAMB, input RSTREGARSTREG, input RSTREGB,
   input [3:0] WEA, input [7:0] WEBWE, input [15:0] ADDRARDADDR, input [15:0] ADDRBWRADDR,
   input [31:0] DIADI, input [31:0] DIBDI, input [3:0] DIPADIP, input [3:0] DIPBDIP,
   output reg [31:0] DOADO, output reg [31:0] DOBDO, output [3:0] DOPADOP,
   output [3:0] DOPBDOP);
  function automatic integer dataBits(integer w);
    return w == 36 ? 32 : w == 18 ? 16 : w == 9 ? 8 : w;
  endfunction
  localparam integer RA = dataBits(READ_WIDTH_A), WA = dataBits(WRITE_WIDTH_A);
  localparam integer RB = dataBits(READ_WIDTH_B), WB = dataBits(WRITE_WIDTH_B);
  reg mem[32768];
  initial for (int i = 0; i < 32768; ++i) mem[i] = 0;
  assign DOPADOP = 0;
  assign DOPBDOP = 0;
  function automatic bit en(input [7:0] we, integer w, integer i);
    return w >= 32 ? we[i / 8] : w == 16 ? we[i / 8] && we[i / 8 + 2] : we[0];
  endfunction
  // the first bit of the word a port of `w` data bits addresses
  function automatic int base(input [15:0] addr, int w);
    return int'(addr[14:0]) / w * w;
  endfunction
  always @(posedge CLKARDCLK) begin
    if (ENARDEN)
      for (int i = 0; i < 32; ++i) DOADO[i] <= i < RA && mem[base(ADDRARDADDR, RA) + i];
    if (ENBWREN)
      for (int i = 0; i < 32; ++i) DOBDO[i] <= i < RB && mem[base(ADDRBWRADDR, RB) + i];
    if (ENARDEN)
      for (int i = 0; i < WA; ++i)
        if (en({4'b0, WEA}, WA, i)) mem[base(ADDRARDADDR, WA) + i] <= DIADI[i];
    if (ENBWREN)
      for (int i = 0; i < WB; ++i)
        if (en(WEBWE, WB, i)) mem[base(ADDRBWRADDR, WB) + i] <= DIBDI[i];
  end
endmodule

module tb;
  reg clk = 0, we = 0, re = 0;
  reg [3:0] be = 0;
  reg [10:0] wa = 0, ra = 0;
  reg [31:0] wd = 0;
  wire [31:0] idle_q, live_q, cat_q, deep_q, deep_wq;
  t dut(.clk(clk), .we(we), .re(re), .be(be), .wa(wa), .ra(ra), .wd(wd), .idle_q(idle_q),
        .live_q(live_q), .cat_q(cat_q), .deep_q(deep_q), .deep_wq(deep_wq));
  // the behaviour, from memories that start 0 as the block RAMs do
  reg [31:0] fifo[1024];
  reg [31:0] cat[512];
  reg [31:0] deep[2048];
  reg [31:0] live_e = 0, cat_e = 0, deep_e = 0, deep_we = 0;
  initial begin
    for (int i = 0; i < 1024; ++i) fifo[i] = 0;
    for (int i = 0; i < 512; ++i) cat[i] = 0;
    for (int i = 0; i < 2048; ++i) deep[i] = 0;
  end
  always @(posedge clk) begin
    live_e <= fifo[ra[9:0]];
    if (re) cat_e <= cat[ra[8:0]];
    deep_e <= deep[ra];
    deep_we <= deep[wa];
    if (we && wa[9:0] != ra[9:0]) fifo[wa[9:0]] <= wd;
    for (int b = 0; b < 4; ++b) begin
      if (we & be[b]) cat[wa[8:0]][8*b+:8] <= wd[8*b+:8];
      if (we & be[b]) deep[wa][8*b+:8] <= wd[8*b+:8];
    end
  end
  reg [63:0] lfsr = 64'h5aef0c8d_d70a4497;
  initial begin
    for (int i = 0; i < 20000; ++i) begin
      lfsr = {lfsr[62:0], lfsr[63] ^ lfsr[62] ^ lfsr[60] ^ lfsr[59]};
      {we, re, be} = lfsr[5:0];
      // a few addresses often, so reads find what was written; all of them now and then
      wa = lfsr[6] ? lfsr[17:7] : {8'(lfsr[17:7] >> 8), 3'(lfsr[20:18])};
      ra = lfsr[21] ? lfsr[32:22] : {8'(lfsr[32:22] >> 8), 3'(lfsr[35:33])};
      wd = lfsr[63:32] ^ lfsr[31:0];
      #1 clk = 1;
      #1 clk = 0;
      if (idle_q !== 0 || live_q !== live_e || cat_q !== cat_e || deep_q !== deep_e
          || deep_wq !== deep_we) begin
        $write("%%Error: step %0d: idle %h, live %h/%h, cat %h/%h, deep %h/%h %h/%h\n", i,
               idle_q, live_q, live_e, cat_q, cat_e, deep_q, deep_e, deep_wq, deep_we);
        $stop;
      end
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
