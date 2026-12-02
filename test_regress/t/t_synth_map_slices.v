// DESCRIPTION: Verilator: Verilog Test module
//
// This file ONLY is placed under the Creative Commons Public Domain.
// SPDX-FileCopyrightText: 2026 Jonathan Kimmitt
// SPDX-License-Identifier: CC0-1.0

// Fields of a packed struct written through if statements, where the writes of adjacent
// fields reach the mapper as one slice that overlaps the slices written before, and
// $countones of a signal, and bits of a register chosen by variables written twice in a clock

typedef struct packed {
  logic valid;
  logic x;
  logic a;
  logic [15:0] m;
  logic [31:0] k;
  logic [5:0] n;
} reg_t;

typedef struct packed {
  logic v;
  logic p;
  logic [4:0] count;
  logic [7:0] base;
  logic [15:0] m;
  logic z;
} line_t;

typedef struct packed {
  line_t [1:0] lines;
  logic [7:0] addr;
  logic held;
} state_t;

typedef struct packed {
  logic [7:0] data;
  logic device;
  logic canceled;
  logic counted;
  logic [3:0] fault;
} pay_t;

module t (
    input logic clk,
    input logic rst,
    input logic en,
    input logic v,
    input logic c,
    input logic [15:0] m,
    input logic [31:0] k,
    input logic [5:0] n,
    output reg_t q,
    output logic z,
    input logic [7:0] d,
    input logic dev,
    input logic [4:0] s,
    output pay_t p,
    output logic [2:0] ones,
    output logic [3:0] ones4,
    input logic pop,
    input logic push,
    input logic [1:0] head,
    input logic [1:0] tail,
    output logic [3:0] live,
    input state_t sa,
    input state_t sb,
    input logic [3:0] sc,
    input logic sslot,
    input logic [15:0] sx,
    output state_t sd,
    input logic [31:0] mbase,
    input logic [31:0] mdata,
    input logic [3:0] mmask,
    output logic [31:0] mo
);
  // Fields with a default, then more of them under an if that holds another if: the slice
  // that takes the place of the defaults' slices leaves nothing of them behind for the merge
  // of the inner if to write back
  reg_t q_q;
  always_ff @(posedge clk) begin
    if (rst) begin
      q_q.valid <= 1'b0;
      q_q.a <= 1'b0;
      q_q.n <= 6'd0;
      z <= 1'b0;
    end
    else begin
      q_q.valid <= 1'b0;
      q_q.a <= 1'b0;
      q_q.n <= 6'd0;
      if (en) begin
        q_q.valid <= v;
        q_q.x <= !v;
        q_q.a <= |m;
        q_q.m <= m;
        q_q.k <= k;
        q_q.n <= n;
        if (c) z <= !z;
      end
    end
  end
  assign q = q_q;

  // A field written before an if; one arm writes it together with its neighbour, the other
  // ends as the whole variable (its own arms cut it differently): the field's slice from
  // before the if is not the variable's any more
  always_comb begin
    p = '0;
    p.data = d;
    p.device = dev;
    if (s[0]) begin
      p.canceled = 1'b1;
      p.device = 1'b0;
    end
    else begin
      if (s[1]) p.device = s[2];
      else begin
        p.canceled = s[3];
        p.device = s[4];
      end
    end
    p.fault = d[3:0] + 4'd1;
  end

  // Two nonblocking writes to bits chosen by variables: the second keeps what the first left
  // of the bits it does not write, not what the register held
  always_ff @(posedge clk) begin
    if (rst) live <= '0;
    else begin
      if (pop) live[head] <= 1'b0;
      if (push) live[tail] <= 1'b1;
    end
  end

  // An array of structs in a struct. Fields of an element chosen by a variable, written after
  // fields of fixed elements: the bits a later write leaves alone are what the earlier writes
  // made them, read out of slices of another cut. And a write of the whole variable in a
  // branch, after such slices: they are gone, and a merge of branches does not bring them back.
  always_comb begin
    sd = sa;
    if (!sc[0]) begin
      if (sc[1]) begin
        sd.lines[0].m = sx;
        sd.lines[0].z = 1'b1;
      end
      if (sc[2]) begin
        sd.held = 1'b1;
        sd.lines[sslot].m = '0;
        sd.lines[sslot].z = 1'b0;
        sd.lines[sslot].p = 1'b1;
      end
    end
    if (sc[0]) begin
      sd = sb;
      if (sc[3]) begin
        sd.held = 1'b1;
        for (int line = 0; line < 2; line++) begin
          if (line == int'(sslot)) begin
            sd.lines[line] = '0;
            sd.lines[line].p = 1'b1;
            sd.lines[line].base = sx[7:0];
          end
        end
      end
    end
  end

  // A function that assigns its own input: the argument's value is where the local starts
  function automatic logic [31:0] merge(input logic [31:0] base, input logic [31:0] data,
                                        input logic [3:0] mask);
    for (int b = 0; b < 4; b++) if (mask[b]) base[b*8+:8] = data[b*8+:8];
    return base;
  endfunction
  always_comb mo = merge(mbase, mdata, mmask);

  always_comb ones = 3'($countones(n));
  assign ones4 = 4'($countones({v, c, en, n, dev}));
endmodule
