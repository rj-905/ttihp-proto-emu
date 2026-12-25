/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Realistic Day-1 IMEM & Mux Calibration Build for Polywire (8x4 tiles, 60 MHz):
 *   - 2 x (128 x 16) DFF instruction memories = 4,096 flip-flops
 *   - 2 x 128:1 16-bit combinational read muxes (true random-access fetch path)
 *   - 1 x (64 x 16) DFF control/FIFO proxy bank = 1,024 flip-flops
 *   - Total explicit storage: 5,120 flip-flops + registered mux-output timing path
 *
 * Purpose: Measure real sg13cmos5l utilization % and 60 MHz STA slack in
 * LibreLane before locking D=128 DFF vs. 2x RM_IHPSG13_1P_256x16 SRAM macros.
 */

`default_nettype none

module tt_um_rj905_polywire (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when powered
    input  wire       clk,      // clock (60 MHz target)
    input  wire       rst_n     // reset_n - low to reset
);

  reg [15:0] imem_a    [0:127];
  reg [15:0] imem_b    [0:127];
  reg [15:0] ctrl_bank [0:63];

  reg [6:0]  wr_addr;
  reg [15:0] fetch_q;

  integer i;

  // True random-access read muxes (cannot be folded into shift registers)
  wire [6:0]  pc_a = ui_in[6:0];
  wire [6:0]  pc_b = uio_in[6:0];
  wire [5:0]  pc_c = ui_in[5:0] ^ uio_in[5:0];

  wire [15:0] rdata_a = imem_a[pc_a];
  wire [15:0] rdata_b = imem_b[pc_b];
  wire [15:0] rdata_c = ctrl_bank[pc_c];

  always @(posedge clk) begin
    if (!rst_n) begin
      wr_addr <= 7'd0;
      fetch_q <= 16'd0;
      for (i = 0; i < 128; i = i + 1) begin
        imem_a[i] <= 16'd0;
        imem_b[i] <= 16'd0;
      end
      for (i = 0; i < 64; i = i + 1) begin
        ctrl_bank[i] <= 16'd0;
      end
    end else begin
      // Write-enable controls prevent pruning of any array word
      if (ui_in[7]) begin
        imem_a[wr_addr] <= {ui_in, uio_in};
        wr_addr         <= wr_addr + 7'd1;
      end else if (uio_in[7]) begin
        imem_b[wr_addr]         <= {uio_in, ui_in};
        ctrl_bank[wr_addr[5:0]] <= {ui_in ^ 8'h55, uio_in ^ 8'hAA};
        wr_addr                 <= wr_addr + 7'd1;
      end

      // Registered fetch path measures real DFF -> 128:1 mux -> XOR -> DFF timing
      fetch_q <= rdata_a ^ rdata_b ^ rdata_c;
    end
  end

  assign uo_out  = fetch_q[7:0];
  assign uio_out = fetch_q[15:8];
  assign uio_oe  = 8'h00;

  wire _unused = &{ena, 1'b0};

endmodule
