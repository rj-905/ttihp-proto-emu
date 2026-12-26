/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * 2-FF synchronizer + 1-FF edge detector for all external inputs.
 * Total edge-detection latency: ~3 core clock cycles (no unsynced bypass).
 */

`default_nettype none

module input_sync_edge #(
    parameter integer WIDTH = 13
) (
    input  wire             clk,
    input  wire             rst_n,
    input  wire [WIDTH-1:0] async_in_i,
    output wire [WIDTH-1:0] sync_o,
    output wire [WIDTH-1:0] rise_o,
    output wire [WIDTH-1:0] fall_o
);

  reg [WIDTH-1:0] ff1;
  reg [WIDTH-1:0] ff2;
  reg [WIDTH-1:0] prev;

  always @(posedge clk) begin
    if (!rst_n) begin
      ff1  <= {WIDTH{1'b0}};
      ff2  <= {WIDTH{1'b0}};
      prev <= {WIDTH{1'b0}};
    end else begin
      ff1  <= async_in_i;
      ff2  <= ff1;
      prev <= ff2;
    end
  end

  assign sync_o = ff2;
  assign rise_o =  ff2 & ~prev;
  assign fall_o = ~ff2 &  prev;

endmodule
