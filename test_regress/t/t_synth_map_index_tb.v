// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_index.v against the same statements here, with models
// of the cells it is made of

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
module tb;
  logic clk = 0, we = 0;
  logic [1:0] lane = 0, sel = 0;
  logic [3:0] strb = 0;
  logic [31:0] d = 0;
  logic [7:0] a = 0;
  logic [15:0] b = 0;
  logic signed [31:0] n = 0;
  logic [2:0] p = 0;
  wire [63:0] ring;
  logic [63:0] ring_x = 0;
  wire [127:0] line;
  wire [99:0] q;
  wire [47:0] w;
  wire [7:0] ra;
  wire [24:0] re;
  wire [31:0] rl;
  logic [127:0] line_x = 0;
  logic [99:0] q_x = 0;
  logic [47:0] w_x = 0;

  t dut (.*);

  initial begin
    for (int i = 0; i < 4000; ++i) begin
      lane = 2'($urandom());
      sel = 2'($urandom());
      strb = 4'($urandom());
      d = $urandom();
      we = $urandom() % 2 != 0;
      a = 8'($urandom());
      b = 16'($urandom());
      n = 32'($urandom() % 4);
      p = 3'($urandom());
      #1;
      // what is read, where the registers have been written
      if ((ra ^ q[25*sel+16+:8]) !== 0 || (re ^ q[25*sel+:25]) !== 0 || (rl ^ line[32*lane+:32]) !== 0) begin
        $write("%%Error: cycle %0d sel=%0d lane=%0d reads ra=%h re=%h rl=%h of q=%h line=%h\n", i, sel,
               lane, ra, re, rl, q, line);
        $stop;
      end
      // the same statements, on a copy that starts from what the cells powered up with
      if (i == 0) begin
        line_x = line;
        q_x = q;
        w_x = w;
        ring_x = ring;
      end
      for (int j = 0; j < 4; j++) if (strb[j]) line_x[32*lane+8*j+:8] = d[8*j+:8];
      if (we) begin
        q_x[25*sel+16+:8] = a;
        q_x[25*sel+:16] = b;
        q_x[25*sel+24] = 1'b1;
        w_x[n*12+4+:4] = a[3:0];
        ring_x[8*3'(p+3'd1)+:8] = a;
      end
      clk = 1;
      #1;
      if (line !== line_x || q !== q_x || w !== w_x || ring !== ring_x) begin
        $write("%%Error: cycle %0d line=%h (%h) q=%h (%h) w=%h (%h) ring=%h (%h), n=%0d p=%0d\n", i, line,
               line_x, q, q_x, w, w_x, ring, ring_x, n, p);
        $stop;
      end
      clk = 0;
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
