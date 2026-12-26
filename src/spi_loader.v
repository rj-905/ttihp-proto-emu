/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Rev 1.0 Framed SPI host/loader slave for Polywire (tt_um_rj905_polywire).
 *
 * Dedicated host port on ui_in[2:0] / uo_out[0] — always available while
 * engines run, leaving uio[7:0] 100% for protocol engines.
 *
 * Frame format (7 bytes = 56 bits, MSB-first, SPI Mode 0: CPOL=0, CPHA=0):
 *   Byte 0: sync   = 8'hA5
 *   Byte 1: hdr    = {engine[1:0], 2'b00, opcode[3:0]}
 *   Byte 2: addr   = 8-bit target address
 *   Byte 3: pay_hi = payload[15:8]
 *   Byte 4: pay_lo = payload[7:0]
 *   Byte 5: crc_hi = CRC-16-CCITT[15:8] (poly 0x1021, init 0xFFFF over bytes 0..4)
 *   Byte 6: crc_lo = CRC-16-CCITT[7:0]
 *
 * Opcodes:
 *   4'h0 OP_NOP          — no-op (reads out tx_shift[15:0])
 *   4'h1 OP_WRITE_IMEM   — halted-only; increments wr_cnt[8:0]
 *   4'h2 OP_WRITE_SIDE   — halted-only (addr < 8); increments wr_cnt[8:0]
 *   4'h3 OP_WRITE_CONFIG — halted-only (addr < 16); increments wr_cnt[8:0]
 *   4'h4 OP_READ_STATUS  — loads live status_o into tx_shift[15:0]
 *   4'h5 OP_COMMIT       — halted-only; verifies payload == wr_cnt (whole-image check!)
 *   4'h6 OP_START        — halted-only & ready-required
 *   4'h7 OP_STOP         — halts engine (allowed while running)
 *   4'h8 OP_PUSH_TX      — RUNTIME-ALLOWED; pushes payload to engine TX FIFO
 *   4'h9 OP_PULL_RX      — RUNTIME-ALLOWED; pops engine RX FIFO into tx_shift
 */

`default_nettype none

module spi_loader #(
    parameter integer IMEM_DEPTH = 128
) (
    input  wire        clk,
    input  wire        rst_n,

    // Synchronized or async SPI pins (2-FF synced internally)
    input  wire        spi_cs_n,
    input  wire        spi_sck,
    input  wire        spi_mosi,
    output wire        spi_miso,
    output wire        spi_miso_oe,

    // External engine busy feedback (OR'd with internal eng_run_o)
    input  wire [1:0]  eng_busy_i,

    // Runtime FIFO interface (Engine 0 and Engine 1)
    input  wire [1:0]  tx_full_i,
    input  wire [1:0]  rx_empty_i,
    input  wire [15:0] rx_rdata_a_i,
    input  wire [15:0] rx_rdata_b_i,
    output reg  [1:0]  tx_push_o,
    output reg  [1:0]  rx_pop_o,
    output reg  [15:0] tx_wdata_o,

    // Memory / config write ports (single-cycle strobes, halted-only)
    output reg         imem_we_o,
    output reg         side_we_o,
    output reg         cfg_we_o,
    output reg         eng_sel_o,
    output reg  [7:0]  addr_o,
    output reg  [15:0] wdata_o,

    // Engine lifecycle control
    output reg  [1:0]  eng_ready_o,
    output reg  [1:0]  eng_run_o,
    output reg  [1:0]  start_pulse_o,
    output reg  [1:0]  stop_pulse_o,

    // Status & diagnostics
    output wire [15:0] status_o,
    output reg         cmd_valid_o,
    output reg         err_running_o,
    output reg         err_crc_o,
    output reg         err_sync_o,
    output reg         err_bound_o,
    output reg         err_img_cnt_o,
    output reg         err_fifo_o
);

  localparam [7:0] SYNC_BYTE       = 8'hA5;
  localparam [3:0] OP_NOP          = 4'h0;
  localparam [3:0] OP_WRITE_IMEM   = 4'h1;
  localparam [3:0] OP_WRITE_SIDE   = 4'h2;
  localparam [3:0] OP_WRITE_CONFIG = 4'h3;
  localparam [3:0] OP_READ_STATUS  = 4'h4;
  localparam [3:0] OP_COMMIT       = 4'h5;
  localparam [3:0] OP_START        = 4'h6;
  localparam [3:0] OP_STOP         = 4'h7;
  localparam [3:0] OP_PUSH_TX      = 4'h8;
  localparam [3:0] OP_PULL_RX      = 4'h9;

  // 2-FF input synchronizers + 1-FF edge history
  reg [1:0] cs_sync;
  reg [1:0] sck_sync;
  reg [1:0] mosi_sync;
  reg       cs_prev;
  reg       sck_prev;

  always @(posedge clk) begin
    if (!rst_n) begin
      cs_sync   <= 2'b11;
      sck_sync  <= 2'b00;
      mosi_sync <= 2'b00;
      cs_prev   <= 1'b1;
      sck_prev  <= 1'b0;
    end else begin
      cs_sync   <= {cs_sync[0], spi_cs_n};
      sck_sync  <= {sck_sync[0], spi_sck};
      mosi_sync <= {mosi_sync[0], spi_mosi};
      cs_prev   <= cs_sync[1];
      sck_prev  <= sck_sync[1];
    end
  end

  wire cs_active = ~cs_sync[1];
  wire cs_fall   = ~cs_sync[1] & cs_prev;
  wire sck_rise  =  sck_sync[1] & ~sck_prev;
  wire sck_fall  = ~sck_sync[1] &  sck_prev;
  wire mosi_bit  =  mosi_sync[1];

  reg [5:0]  bit_cnt;
  reg [39:0] rx_body;
  reg [15:0] rx_crc;
  reg [15:0] crc_reg;
  reg        frame_done;
  reg [15:0] tx_shift;
  reg        tx_hold_valid; // keeps popped RX word for next frame's MISO
  reg [3:0]  last_op;
  reg [8:0]  wr_cnt;

  wire crc_fb = crc_reg[15] ^ mosi_bit;
  wire [15:0] crc_next = crc_fb ? ({crc_reg[14:0], 1'b0} ^ 16'h1021)
                                :  {crc_reg[14:0], 1'b0};

  assign status_o = {
      err_running_o,
      err_crc_o,
      err_sync_o,
      err_bound_o,
      err_img_cnt_o,
      err_fifo_o,
      eng_ready_o,
      eng_run_o,
      last_op,
      2'b00
  };

  assign spi_miso    = tx_shift[15];
  assign spi_miso_oe = cs_active;

  wire [7:0]  f_sync    = rx_body[39:32];
  wire [1:0]  f_eng     = rx_body[31:30];
  wire [3:0]  f_op      = rx_body[27:24];
  wire [7:0]  f_addr    = rx_body[23:16];
  wire [15:0] f_payload = rx_body[15:0];

  wire [1:0] eng_is_running  = eng_run_o | eng_busy_i;
  wire       eng_valid       = (f_eng == 2'd0) || (f_eng == 2'd1);
  wire       eng_running_sel = eng_valid ? eng_is_running[f_eng[0]] : 1'b0;
  wire       eng_ready_sel   = eng_valid ? eng_ready_o[f_eng[0]]    : 1'b0;

  wire sync_ok      = (f_sync == SYNC_BYTE);
  wire crc_ok       = (crc_reg == rx_crc);
  wire imem_addr_ok = ({24'd0, f_addr} < IMEM_DEPTH);
  wire side_addr_ok = (f_addr < 8'd8);
  wire cfg_addr_ok  = (f_addr < 8'd16);
  wire img_cnt_ok   = (f_payload == {7'd0, wr_cnt});

  always @(posedge clk) begin
    if (!rst_n) begin
      bit_cnt       <= 6'd0;
      rx_body       <= 40'd0;
      rx_crc        <= 16'd0;
      crc_reg       <= 16'hFFFF;
      frame_done    <= 1'b0;
      tx_shift      <= 16'd0;
      tx_hold_valid <= 1'b0;
      last_op       <= 4'd0;
      wr_cnt        <= 9'd0;
      tx_push_o     <= 2'b00;
      rx_pop_o      <= 2'b00;
      tx_wdata_o    <= 16'd0;
      imem_we_o     <= 1'b0;
      side_we_o     <= 1'b0;
      cfg_we_o      <= 1'b0;
      eng_sel_o     <= 1'b0;
      addr_o        <= 8'd0;
      wdata_o       <= 16'd0;
      eng_ready_o   <= 2'b00;
      eng_run_o     <= 2'b00;
      start_pulse_o <= 2'b00;
      stop_pulse_o  <= 2'b00;
      cmd_valid_o   <= 1'b0;
      err_running_o <= 1'b0;
      err_crc_o     <= 1'b0;
      err_sync_o    <= 1'b0;
      err_bound_o   <= 1'b0;
      err_img_cnt_o <= 1'b0;
      err_fifo_o    <= 1'b0;
    end else begin
      imem_we_o     <= 1'b0;
      side_we_o     <= 1'b0;
      cfg_we_o      <= 1'b0;
      tx_push_o     <= 2'b00;
      rx_pop_o      <= 2'b00;
      start_pulse_o <= 2'b00;
      stop_pulse_o  <= 2'b00;
      cmd_valid_o   <= 1'b0;
      frame_done    <= 1'b0;

      if (cs_fall) begin
        bit_cnt <= 6'd0;
        crc_reg <= 16'hFFFF;
        if (!tx_hold_valid) begin
          tx_shift <= status_o;
        end
        tx_hold_valid <= 1'b0;
      end else if (cs_active) begin
        if (sck_rise && (bit_cnt < 6'd56)) begin
          if (bit_cnt < 6'd40) begin
            rx_body <= {rx_body[38:0], mosi_bit};
            crc_reg <= crc_next;
          end else begin
            rx_crc <= {rx_crc[14:0], mosi_bit};
          end
          if (bit_cnt == 6'd55) begin
            frame_done <= 1'b1;
          end
          bit_cnt <= bit_cnt + 6'd1;
        end
        if (sck_fall) begin
          tx_shift <= {tx_shift[14:0], 1'b0};
        end
      end

      if (frame_done) begin
        if (!sync_ok) begin
          err_sync_o <= 1'b1;
        end else if (!crc_ok) begin
          err_crc_o <= 1'b1;
        end else begin
          last_op     <= f_op;
          cmd_valid_o <= 1'b1;
          eng_sel_o   <= f_eng[0];
          addr_o      <= f_addr;
          wdata_o     <= f_payload;

          case (f_op)
            OP_NOP: begin
              // Read-only NOP
            end

            OP_WRITE_IMEM: begin
              if (!eng_valid || !imem_addr_ok) begin
                err_bound_o <= 1'b1;
              end else if (eng_running_sel) begin
                err_running_o <= 1'b1;
              end else begin
                imem_we_o             <= 1'b1;
                eng_ready_o[f_eng[0]] <= 1'b0;
                wr_cnt                <= wr_cnt + 9'd1;
              end
            end

            OP_WRITE_SIDE: begin
              if (!eng_valid || !side_addr_ok) begin
                err_bound_o <= 1'b1;
              end else if (eng_running_sel) begin
                err_running_o <= 1'b1;
              end else begin
                side_we_o             <= 1'b1;
                eng_ready_o[f_eng[0]] <= 1'b0;
                wr_cnt                <= wr_cnt + 9'd1;
              end
            end

            OP_WRITE_CONFIG: begin
              if (!eng_valid || !cfg_addr_ok) begin
                err_bound_o <= 1'b1;
              end else if (eng_running_sel) begin
                err_running_o <= 1'b1;
              end else begin
                cfg_we_o              <= 1'b1;
                eng_ready_o[f_eng[0]] <= 1'b0;
                wr_cnt                <= wr_cnt + 9'd1;
              end
            end

            OP_READ_STATUS: begin
              tx_shift      <= status_o;
              tx_hold_valid <= 1'b1;
            end

            OP_COMMIT: begin
              if (!eng_valid) begin
                err_bound_o <= 1'b1;
              end else if (eng_running_sel) begin
                err_running_o <= 1'b1;
              end else if (!img_cnt_ok) begin
                err_img_cnt_o <= 1'b1;
              end else begin
                eng_ready_o[f_eng[0]] <= 1'b1;
                wr_cnt                <= 9'd0;
                err_running_o         <= 1'b0;
                err_crc_o             <= 1'b0;
                err_sync_o            <= 1'b0;
                err_bound_o           <= 1'b0;
                err_img_cnt_o         <= 1'b0;
                err_fifo_o            <= 1'b0;
              end
            end

            OP_START: begin
              if (!eng_valid) begin
                err_bound_o <= 1'b1;
              end else if (eng_running_sel) begin
                err_running_o <= 1'b1;
              end else if (!eng_ready_sel) begin
                err_bound_o <= 1'b1;
              end else begin
                eng_run_o[f_eng[0]]     <= 1'b1;
                start_pulse_o[f_eng[0]] <= 1'b1;
              end
            end

            OP_STOP: begin
              if (!eng_valid) begin
                err_bound_o <= 1'b1;
              end else begin
                eng_run_o[f_eng[0]]    <= 1'b0;
                stop_pulse_o[f_eng[0]] <= 1'b1;
              end
            end

            OP_PUSH_TX: begin
              if (!eng_valid) begin
                err_bound_o <= 1'b1;
              end else if (tx_full_i[f_eng[0]]) begin
                err_fifo_o <= 1'b1;
              end else begin
                tx_wdata_o          <= f_payload;
                tx_push_o[f_eng[0]] <= 1'b1;
              end
            end

            OP_PULL_RX: begin
              if (!eng_valid) begin
                err_bound_o <= 1'b1;
              end else if (rx_empty_i[f_eng[0]]) begin
                err_fifo_o <= 1'b1;
              end else begin
                rx_pop_o[f_eng[0]] <= 1'b1;
                tx_shift           <= f_eng[0] ? rx_rdata_b_i : rx_rdata_a_i;
                tx_hold_valid      <= 1'b1;
              end
            end

            default: begin
              err_bound_o <= 1'b1;
            end
          endcase
        end
      end
    end
  end

endmodule
