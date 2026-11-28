// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_portdflt.v against its behaviour, with
// models of the cells it is made of

module FDRE #(parameter [0:0] INIT = 0) (input C, input CE, input D, input R, output reg Q = INIT);
  always @(posedge C) if (R) Q <= 1'b0; else if (CE) Q <= D;
endmodule

module tb;
  reg clk = 0;
  reg [2:0] d = 0;
  reg [1:0] e = 0;
  wire [4:0] q, q2;
  t dut(.clk(clk), .d(d), .e(e), .q(q), .q2(q2));
  initial begin
    for (int i = 0; i < 32; ++i) begin
      {d, e} = 5'(i * 7);
      clk = 1;
      #1 clk = 0;
      #1;
      if (q !== {d, e} || q2 !== {3'd5, 2'd2}) begin
        $write("%%Error: step %0d: d=%h e=%h gives q=%h q2=%h\n", i, d, e, q, q2);
        $stop;
      end
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
