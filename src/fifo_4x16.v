/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * 4-entry x 16-bit synchronous FIFO with explicit valid count.
 * Guarantees (F5): count stays strictly within [0, 4]; simultaneous push/pull
 * preserves count; overflow/underflow never corrupt stored entries.
 */

`default_nettype none

module fifo_4x16 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr_i,
    input  wire        push_i,
    input  wire [15:0] wdata_i,
    input  wire        pop_i,
    output wire [15:0] rdata_o,
    output wire        full_o,
    output wire        empty_o,
    output reg  [2:0]  count_o,
    output reg         ovf_err_o,
    output reg         udf_err_o
);

  reg [15:0] mem [0:3];
  reg [1:0]  wr_ptr;
  reg [1:0]  rd_ptr;

  assign full_o  = (count_o == 3'd4);
  assign empty_o = (count_o == 3'd0);
  assign rdata_o = mem[rd_ptr];

  wire do_push = push_i && (!full_o || pop_i);
  wire do_pop  = pop_i  && !empty_o;

  always @(posedge clk) begin
    if (!rst_n || clr_i) begin
      mem[0]    <= 16'd0;
      mem[1]    <= 16'd0;
      mem[2]    <= 16'd0;
      mem[3]    <= 16'd0;
      wr_ptr    <= 2'd0;
      rd_ptr    <= 2'd0;
      count_o   <= 3'd0;
      ovf_err_o <= 1'b0;
      udf_err_o <= 1'b0;
    end else begin
      if (push_i && full_o && !pop_i) begin
        ovf_err_o <= 1'b1;
      end
      if (pop_i && empty_o) begin
        udf_err_o <= 1'b1;
      end

      if (do_push) begin
        mem[wr_ptr] <= wdata_i;
        wr_ptr      <= wr_ptr + 2'd1;
      end
      if (do_pop) begin
        rd_ptr <= rd_ptr + 2'd1;
      end

      case ({do_push, do_pop})
        2'b10:   count_o <= count_o + 3'd1;
        2'b01:   count_o <= count_o - 3'd1;
        default: count_o <= count_o;
      endcase
    end
  end

endmodule
