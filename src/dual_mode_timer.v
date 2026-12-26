/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Dual-mode protocol timer:
 *   mode_frac_i == 0: Exact integer divider (emits tick every div_i cycles;
 *                     e.g. div_i=40 -> 1.5 Mb/s USB LS, div_i=15 -> 2 Mb/s
 *                     UART 2x half-bit at 60 MHz, 0.000% error, zero jitter).
 *   mode_frac_i == 1: 16-bit fractional phase accumulator (adds delta_i each
 *                     clock mod 2^16; emits tick on carry-out).
 */

`default_nettype none

module dual_mode_timer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en_i,
    input  wire        clr_i,
    input  wire        mode_frac_i,
    input  wire [15:0] div_i,
    input  wire [15:0] delta_i,
    output reg         tick_o
);

  reg [15:0] int_cnt;
  reg [15:0] phase_acc;

  wire [16:0] phase_sum = {1'b0, phase_acc} + {1'b0, delta_i};
  wire [15:0] div_m1    = (div_i == 16'd0) ? 16'd0 : (div_i - 16'd1);

  always @(posedge clk) begin
    if (!rst_n || clr_i) begin
      int_cnt   <= 16'd0;
      phase_acc <= 16'd0;
      tick_o    <= 1'b0;
    end else if (en_i) begin
      if (!mode_frac_i) begin
        phase_acc <= 16'd0;
        if (int_cnt >= div_m1) begin
          int_cnt <= 16'd0;
          tick_o  <= 1'b1;
        end else begin
          int_cnt <= int_cnt + 16'd1;
          tick_o  <= 1'b0;
        end
      end else begin
        int_cnt   <= 16'd0;
        phase_acc <= phase_sum[15:0];
        tick_o    <= phase_sum[16];
      end
    end else begin
      tick_o <= 1'b0;
    end
  end

endmodule
