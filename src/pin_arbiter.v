/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Static two-engine pin arbiter for uio[7:0].
 * Guarantee (F4): Engine A and Engine B can NEVER actively drive the same pin.
 * Priority: if both owner masks claim pin i, Engine A wins deterministically
 * and sticky conflict_fault_o asserts.
 */

`default_nettype none

module pin_arbiter #(
    parameter integer WIDTH = 8
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             clr_fault_i,
    input  wire [WIDTH-1:0] owner_a_i,
    input  wire [WIDTH-1:0] owner_b_i,
    input  wire [WIDTH-1:0] out_a_i,
    input  wire [WIDTH-1:0] oe_a_i,
    input  wire [WIDTH-1:0] out_b_i,
    input  wire [WIDTH-1:0] oe_b_i,
    output wire [WIDTH-1:0] out_req_o,
    output wire [WIDTH-1:0] oe_req_o,
    output reg              conflict_fault_o
);

  wire [WIDTH-1:0] overlap   = owner_a_i & owner_b_i;
  wire [WIDTH-1:0] eff_b     = owner_b_i & ~owner_a_i;
  wire [WIDTH-1:0] drv_a     = owner_a_i & oe_a_i;
  wire [WIDTH-1:0] drv_b     = eff_b     & oe_b_i;

  assign oe_req_o  = drv_a | drv_b;
  assign out_req_o = (owner_a_i & out_a_i) | (eff_b & out_b_i);

  always @(posedge clk) begin
    if (!rst_n) begin
      conflict_fault_o <= 1'b0;
    end else if (clr_fault_i) begin
      conflict_fault_o <= |overlap;
    end else if (|overlap) begin
      conflict_fault_o <= 1'b1;
    end
  end

endmodule
