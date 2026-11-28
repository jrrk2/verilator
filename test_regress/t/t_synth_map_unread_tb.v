// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_unread.v against its behaviour, with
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
module MUXF8(input I0, input I1, input S, output O);
  assign O = S ? I1 : I0;
endmodule
module FDRE #(parameter [0:0] INIT = 0) (input C, input CE, input D, input R, output reg Q = INIT);
  always @(posedge C) if (R) Q <= 0; else if (CE) Q <= D;
endmodule
module CARRY4(input CI, input CYINIT, input [3:0] DI, input [3:0] S, output reg [3:0] CO,
              output reg [3:0] O);
  always_comb begin
    reg carry;
    carry = CI | CYINIT;
    for (int i = 0; i < 4; ++i) begin
      O[i] = S[i] ^ carry;
      CO[i] = S[i] ? carry : DI[i];
      carry = CO[i];
    end
  end
endmodule
module RAM64X1D #(parameter [63:0] INIT = 0)
  (input WCLK, input WE, input D, input A0, input A1, input A2, input A3, input A4, input A5,
   input DPRA0, input DPRA1, input DPRA2, input DPRA3, input DPRA4, input DPRA5, output SPO,
   output DPO);
  reg [63:0] mem = INIT;
  assign SPO = mem[{A5, A4, A3, A2, A1, A0}];
  assign DPO = mem[{DPRA5, DPRA4, DPRA3, DPRA2, DPRA1, DPRA0}];
  always @(posedge WCLK) if (WE) mem[{A5, A4, A3, A2, A1, A0}] <= D;
endmodule
module IBUF(input I, output O);
  assign O = I;
endmodule
module OBUF(input I, output O);
  assign O = I;
endmodule
module BUFG(input I, output O);
  assign O = I;
endmodule

module tb;
  reg clk = 0, we = 0;
  reg [14:0] a = 0, b = 0;
  reg [6:0] c = 0;
  wire [14:0] q;
  wire [6:0] y;
  t dut(.clk(clk), .a(a), .b(b), .c(c), .we(we), .q(q), .y(y));
  // the behaviour of what is read
  reg [14:0] q_e = 0, part_e = 0;
  reg [6:0] mem_e[64];
  initial for (int i = 0; i < 64; ++i) mem_e[i] = 0;
  wire [6:0] rd_e = mem_e[b[13:8]];
  wire [6:0] y_e = a[6:0] ^ b[6:0] ^ {3'b0, part_e[3:0]} ^ {rd_e[2:0], 4'b0};
  reg [63:0] lfsr = 64'h5aef0c8d_d70a4497;
  initial begin
    for (int i = 0; i < 2000; ++i) begin
      lfsr = {lfsr[62:0], lfsr[63] ^ lfsr[62] ^ lfsr[60] ^ lfsr[59]};
      {we, c, b, a} = lfsr[37:0];
      #1;
      if (y !== y_e) begin
        $write("%%Error: step %0d: y %h, expected %h\n", i, y, y_e);
        $stop;
      end
      clk = 1;
      q_e = a + b;
      part_e = a ^ {b[7:0], b[14:8]};
      if (we) mem_e[a[5:0]] = b[6:0];
      #1 clk = 0;
      if (q !== q_e) begin
        $write("%%Error: step %0d: q %h, expected %h\n", i, q, q_e);
        $stop;
      end
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
