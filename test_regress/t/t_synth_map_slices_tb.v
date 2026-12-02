// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// The mapped netlist of t_synth_map_slices.v against the same statements here, with models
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
  logic clk = 0, rst = 1, en = 0, v = 0, c = 0, dev = 0;
  logic [15:0] m = 0;
  logic [31:0] k = 0;
  logic [5:0] n = 0;
  logic [7:0] d = 0;
  logic [4:0] s = 0;
  logic pop = 0, push = 0;
  logic [1:0] head = 0, tail = 0;
  wire [3:0] live;
  logic [3:0] live_x = 0;
  wire [56:0] q;
  wire z;
  wire [14:0] p;
  wire [2:0] ones;
  wire [3:0] ones4;
  t dut (.*);

  // {valid, x, a, m, k, n}
  logic [56:0] q_x = 0;
  logic z_x = 0;
  always_ff @(posedge clk) begin
    if (rst) begin
      q_x[56] <= 1'b0;
      q_x[54] <= 1'b0;
      q_x[5:0] <= 6'd0;
      z_x <= 1'b0;
    end
    else begin
      q_x[56] <= 1'b0;
      q_x[54] <= 1'b0;
      q_x[5:0] <= 6'd0;
      if (en) begin
        q_x <= {v, !v, |m, m, k, n};
        if (c) z_x <= !z_x;
      end
    end
  end
  always_ff @(posedge clk) begin
    if (rst) live_x <= '0;
    else begin
      if (pop) live_x[head] <= 1'b0;
      if (push) live_x[tail] <= 1'b1;
    end
  end
  // {data, device, canceled, counted, fault}
  logic [14:0] p_x;
  always_comb begin
    p_x = {d, dev, 1'b0, 1'b0, 4'd0};
    if (s[0]) p_x[6:5] = 2'b01;
    else if (s[1]) p_x[6] = s[2];
    else p_x[6:5] = {s[4], s[3]};
    p_x[3:0] = d[3:0] + 4'd1;
  end

  int unsigned seed = 1;
  initial begin
    for (int i = 0; i < 4000; ++i) begin
      rst = i < 2 || ($urandom(seed) % 64) == 0;
      en = $urandom() % 4 != 0;
      v = $urandom() % 2 != 0;
      c = $urandom() % 2 != 0;
      dev = $urandom() % 2 != 0;
      m = 16'($urandom());
      k = $urandom();
      n = 6'($urandom());
      d = 8'($urandom());
      s = 5'($urandom());
      pop = $urandom() % 2 != 0;
      push = $urandom() % 2 != 0;
      head = 2'($urandom());
      tail = 2'($urandom());
      #1;
      if (p !== p_x || ones !== 3'($countones(n)) || ones4 !== 4'($countones({v, c, en, n, dev}))) begin
        $write("%%Error: d=%h dev=%b s=%b n=%b gives p=%h (%h) ones=%0d ones4=%0d\n", d, dev, s, n,
               p, p_x, ones, ones4);
        $stop;
      end
      clk = 1;
      #1;
      // the register of the first two cycles' reset holds what the cells powered up with
      if (i >= 2 && live !== live_x) begin
        $write("%%Error: cycle %0d live=%b (%b)\n", i, live, live_x);
        $stop;
      end
      if (i >= 2 && (q[56] !== q_x[56] || q[54] !== q_x[54] || q[5:0] !== q_x[5:0] || z !== z_x
                     || (i > 60 && q !== q_x))) begin
        $write("%%Error: cycle %0d q=%h (%h) z=%b (%b)\n", i, q, q_x, z, z_x);
        $stop;
      end
      clk = 0;
    end
    $write("*-* All Finished *-*\n");
    $finish;
  end
endmodule
