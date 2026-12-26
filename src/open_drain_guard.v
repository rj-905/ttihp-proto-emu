/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Hardware open-drain safety guard for uio[7:0].
 * Scope: enforces open-drain semantics ONLY for pins where od_mask[i] == 1.
 *   if od_mask[i] == 1:
 *     uio_out[i] = 0
 *     uio_oe[i]  = oe_req[i] & ~out_req[i]
 *     violation[i] = oe_req[i] & out_req[i] (latched sticky into od_fault_o)
 */

`default_nettype none

module open_drain_guard #(
    parameter integer WIDTH = 8
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire             clr_fault_i,
    input  wire [WIDTH-1:0] od_mask_i,
    input  wire [WIDTH-1:0] out_req_i,
    input  wire [WIDTH-1:0] oe_req_i,
    output wire [WIDTH-1:0] out_o,
    output wire [WIDTH-1:0] oe_o,
    output reg              od_fault_o
);

  wire [WIDTH-1:0] violation = od_mask_i & oe_req_i & out_req_i;

  assign out_o = out_req_i & ~od_mask_i;
  assign oe_o  = oe_req_i  & ~(od_mask_i & out_req_i);

  always @(posedge clk) begin
    if (!rst_n) begin
      od_fault_o <= 1'b0;
    end else if (clr_fault_i) begin
      od_fault_o <= |violation;
    end else if (|violation) begin
      od_fault_o <= 1'b1;
    end
  end

endmodule
