// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_chains.v against its behaviour, with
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

module tb;
  reg [63:0] x;
  reg [31:0] c;
  reg [127:0] d;
  wire [6:0] n;
  wire [3:0] y;
  reg [6:0] en;
  reg [3:0] ey;
  t dut(.x(x), .c(c), .d(d), .n(n), .y(y));
  initial begin
    for (int i = 0; i < 2000; ++i) begin
      // sparse inputs, so every position is the first set one in some step
      x = {$urandom, $urandom} >> (i % 65);
      c = $urandom >> (i % 33);
      if (i % 3 == 0) begin
        x = x & {$urandom, $urandom};
        c = c & $urandom;
      end
      d = {$urandom, $urandom, $urandom, $urandom};
      #1;
      en = 64;
      for (int k = 0; k < 64; ++k) if (x[k]) en = 7'(63 - k);
      ey = 4'ha;
      for (int k = 31; k >= 0; --k) if (c[k]) ey = d[4 * k +: 4];
      if (n !== en || y !== ey) begin
        $write("%%Error: x=%h c=%h d=%h gives n=%0d y=%h, expected %0d %h\n", x, c, d, n, y,
               en, ey);
        $stop;
      end
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
