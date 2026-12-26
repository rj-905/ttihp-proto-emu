/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polywire Top-Level Wrapper (tt_um_rj905_polywire)
 * Tiny Tapeout IHP 130 nm CMOS5L (sg13cmos5l), 8x4 tiles, 60 MHz target.
 *
 * Integrates:
 *   - 2 x pio_engine (IMEM_DEPTH = 128 DFF words/engine, Format I/J, F9 timeout)
 *   - 2 x dual_mode_timer (exact int /N + 16-bit fractional phase accumulator)
 *   - 4 x fifo_4x16 (TX/RX for Engine A and Engine B)
 *   - 1 x spi_loader (dedicated host SPI on ui_in[2:0] / uo_out[0], CRC-16, wr_cnt)
 *   - 1 x input_sync_edge (2-FF sync + 1-FF edge detect on 13 protocol inputs)
 *   - 1 x pin_arbiter (static ownership mask, F4)
 *   - 1 x open_drain_guard (hardware OD enforcement on od_mask, F3)
 */

`default_nettype none

module tt_um_rj905_polywire (
    input  wire [7:0] ui_in,    // [2:0]=host SPI (CS_N,SCK,MOSI), [7:3]=aux protocol inputs
    output wire [7:0] uo_out,   // [0]=MISO,[1]=IRQ_RX,[2]=IRQ_TX,[3]=FAULT,[5:4]=READY,[7:6]=RUN
    input  wire [7:0] uio_in,   // Protocol inputs
    output wire [7:0] uio_out,  // Protocol outputs (guarded)
    output wire [7:0] uio_oe,   // Protocol OE (active high, 0 in reset)
    input  wire       ena,      // always 1 when powered
    input  wire       clk,      // core clock (60 MHz target)
    input  wire       rst_n     // active-low synchronous reset
);

  localparam integer IMEM_DEPTH = 128;

  // -------------------------------------------------------------------------
  // 1. Synchronize all 13 external protocol inputs ({ui_in[7:3], uio_in[7:0]})
  // -------------------------------------------------------------------------
  wire [12:0] proto_sync;
  wire [12:0] proto_rise;
  wire [12:0] proto_fall;

  input_sync_edge #(.WIDTH(13)) u_sync (
      .clk       (clk),
      .rst_n     (rst_n),
      .async_in_i({ui_in[7:3], uio_in[7:0]}),
      .sync_o    (proto_sync),
      .rise_o    (proto_rise),
      .fall_o    (proto_fall)
  );

  // -------------------------------------------------------------------------
  // 2. Host SPI loader + runtime FIFO access (dedicated ui_in[2:0]/uo_out[0])
  // -------------------------------------------------------------------------
  wire        host_miso;
  wire        host_miso_oe;
  wire        imem_we, side_we, cfg_we, eng_sel;
  wire [7:0]  ld_addr;
  wire [15:0] ld_wdata;
  wire [1:0]  ld_ready, ld_run, ld_start, ld_stop;
  wire [1:0]  tx_push_host, rx_pop_host;
  wire [15:0] tx_wdata_host;
  wire [15:0] ld_status;
  wire        ld_cmd_valid;
  wire        ld_err_running, ld_err_crc, ld_err_sync, ld_err_bound;
  wire        ld_err_img_cnt, ld_err_fifo;

  wire        eng_run_a, eng_run_b;
  wire [1:0]  tx_full, rx_empty;
  wire [15:0] rx_rdata_a, rx_rdata_b;

  spi_loader #(.IMEM_DEPTH(IMEM_DEPTH)) u_loader (
      .clk          (clk),
      .rst_n        (rst_n),
      .spi_cs_n     (ui_in[0]),
      .spi_sck      (ui_in[1]),
      .spi_mosi     (ui_in[2]),
      .spi_miso     (host_miso),
      .spi_miso_oe  (host_miso_oe),
      .eng_busy_i   ({eng_run_b, eng_run_a}),
      .tx_full_i    (tx_full),
      .rx_empty_i   (rx_empty),
      .rx_rdata_a_i (rx_rdata_a),
      .rx_rdata_b_i (rx_rdata_b),
      .tx_push_o    (tx_push_host),
      .rx_pop_o     (rx_pop_host),
      .tx_wdata_o   (tx_wdata_host),
      .imem_we_o    (imem_we),
      .side_we_o    (side_we),
      .cfg_we_o     (cfg_we),
      .eng_sel_o    (eng_sel),
      .addr_o       (ld_addr),
      .wdata_o      (ld_wdata),
      .eng_ready_o  (ld_ready),
      .eng_run_o    (ld_run),
      .start_pulse_o(ld_start),
      .stop_pulse_o (ld_stop),
      .status_o     (ld_status),
      .cmd_valid_o  (ld_cmd_valid),
      .err_running_o(ld_err_running),
      .err_crc_o    (ld_err_crc),
      .err_sync_o   (ld_err_sync),
      .err_bound_o  (ld_err_bound),
      .err_img_cnt_o(ld_err_img_cnt),
      .err_fifo_o   (ld_err_fifo)
  );

  // -------------------------------------------------------------------------
  // 3. Engine A: Timer + TX/RX FIFOs + PIO core
  // -------------------------------------------------------------------------
  wire        tim_en_a, tim_clr_a, tim_mode_a, tim_tick_a;
  wire [15:0] tim_div_a, tim_delta_a;
  wire        tx_empty_a, tx_full_a, tx_pop_a, tx_ovf_a, tx_udf_a;
  wire [15:0] tx_rdata_a;
  wire [2:0]  tx_cnt_a;
  wire        rx_empty_a, rx_full_a, rx_push_a, rx_ovf_a, rx_udf_a;
  wire [15:0] rx_wdata_a;
  wire [2:0]  rx_cnt_a;
  wire        flt_to_a, flt_prog_a, irq_a;
  wire [7:0]  own_a, od_a, out_req_a, oe_req_a;

  dual_mode_timer u_tim_a (
      .clk        (clk),
      .rst_n      (rst_n),
      .en_i       (tim_en_a),
      .clr_i      (tim_clr_a),
      .mode_frac_i(tim_mode_a),
      .div_i      (tim_div_a),
      .delta_i    (tim_delta_a),
      .tick_o     (tim_tick_a)
  );

  fifo_4x16 u_tx_a (
      .clk      (clk),
      .rst_n    (rst_n),
      .clr_i    (ld_stop[0]),
      .push_i   (tx_push_host[0]),
      .wdata_i  (tx_wdata_host),
      .pop_i    (tx_pop_a),
      .rdata_o  (tx_rdata_a),
      .full_o   (tx_full_a),
      .empty_o  (tx_empty_a),
      .count_o  (tx_cnt_a),
      .ovf_err_o(tx_ovf_a),
      .udf_err_o(tx_udf_a)
  );

  fifo_4x16 u_rx_a (
      .clk      (clk),
      .rst_n    (rst_n),
      .clr_i    (ld_stop[0]),
      .push_i   (rx_push_a),
      .wdata_i  (rx_wdata_a),
      .pop_i    (rx_pop_host[0]),
      .rdata_o  (rx_rdata_a),
      .full_o   (rx_full_a),
      .empty_o  (rx_empty_a),
      .count_o  (rx_cnt_a),
      .ovf_err_o(rx_ovf_a),
      .udf_err_o(rx_udf_a)
  );

  pio_engine #(.IMEM_DEPTH(IMEM_DEPTH)) u_eng_a (
      .clk              (clk),
      .rst_n            (rst_n),
      .start_i          (ld_start[0]),
      .stop_i           (ld_stop[0]),
      .imem_we_i        (imem_we && !eng_sel),
      .side_we_i        (side_we && !eng_sel),
      .cfg_we_i         (cfg_we  && !eng_sel),
      .addr_i           (ld_addr),
      .wdata_i          (ld_wdata),
      .running_o        (eng_run_a),
      .fault_timeout_o  (flt_to_a),
      .fault_prog_o     (flt_prog_a),
      .irq_o            (irq_a),
      .owner_mask_o     (own_a),
      .od_mask_o        (od_a),
      .in_sync_i        (proto_sync),
      .in_rise_i        (proto_rise),
      .in_fall_i        (proto_fall),
      .timer_en_o       (tim_en_a),
      .timer_clr_o      (tim_clr_a),
      .timer_mode_frac_o(tim_mode_a),
      .timer_div_o      (tim_div_a),
      .timer_delta_o    (tim_delta_a),
      .timer_tick_i     (tim_tick_a),
      .tx_empty_i       (tx_empty_a),
      .tx_rdata_i       (tx_rdata_a),
      .tx_pop_o         (tx_pop_a),
      .rx_full_i        (rx_full_a),
      .rx_push_o        (rx_push_a),
      .rx_wdata_o       (rx_wdata_a),
      .out_req_o        (out_req_a),
      .oe_req_o         (oe_req_a)
  );

  // -------------------------------------------------------------------------
  // 4. Engine B: Timer + TX/RX FIFOs + PIO core
  // -------------------------------------------------------------------------
  wire        tim_en_b, tim_clr_b, tim_mode_b, tim_tick_b;
  wire [15:0] tim_div_b, tim_delta_b;
  wire        tx_empty_b, tx_full_b, tx_pop_b, tx_ovf_b, tx_udf_b;
  wire [15:0] tx_rdata_b;
  wire [2:0]  tx_cnt_b;
  wire        rx_empty_b, rx_full_b, rx_push_b, rx_ovf_b, rx_udf_b;
  wire [15:0] rx_wdata_b;
  wire [2:0]  rx_cnt_b;
  wire        flt_to_b, flt_prog_b, irq_b;
  wire [7:0]  own_b, od_b, out_req_b, oe_req_b;

  dual_mode_timer u_tim_b (
      .clk        (clk),
      .rst_n      (rst_n),
      .en_i       (tim_en_b),
      .clr_i      (tim_clr_b),
      .mode_frac_i(tim_mode_b),
      .div_i      (tim_div_b),
      .delta_i    (tim_delta_b),
      .tick_o     (tim_tick_b)
  );

  fifo_4x16 u_tx_b (
      .clk      (clk),
      .rst_n    (rst_n),
      .clr_i    (ld_stop[1]),
      .push_i   (tx_push_host[1]),
      .wdata_i  (tx_wdata_host),
      .pop_i    (tx_pop_b),
      .rdata_o  (tx_rdata_b),
      .full_o   (tx_full_b),
      .empty_o  (tx_empty_b),
      .count_o  (tx_cnt_b),
      .ovf_err_o(tx_ovf_b),
      .udf_err_o(tx_udf_b)
  );

  fifo_4x16 u_rx_b (
      .clk      (clk),
      .rst_n    (rst_n),
      .clr_i    (ld_stop[1]),
      .push_i   (rx_push_b),
      .wdata_i  (rx_wdata_b),
      .pop_i    (rx_pop_host[1]),
      .rdata_o  (rx_rdata_b),
      .full_o   (rx_full_b),
      .empty_o  (rx_empty_b),
      .count_o  (rx_cnt_b),
      .ovf_err_o(rx_ovf_b),
      .udf_err_o(rx_udf_b)
  );

  pio_engine #(.IMEM_DEPTH(IMEM_DEPTH)) u_eng_b (
      .clk              (clk),
      .rst_n            (rst_n),
      .start_i          (ld_start[1]),
      .stop_i           (ld_stop[1]),
      .imem_we_i        (imem_we && eng_sel),
      .side_we_i        (side_we && eng_sel),
      .cfg_we_i         (cfg_we  && eng_sel),
      .addr_i           (ld_addr),
      .wdata_i          (ld_wdata),
      .running_o        (eng_run_b),
      .fault_timeout_o  (flt_to_b),
      .fault_prog_o     (flt_prog_b),
      .irq_o            (irq_b),
      .owner_mask_o     (own_b),
      .od_mask_o        (od_b),
      .in_sync_i        (proto_sync),
      .in_rise_i        (proto_rise),
      .in_fall_i        (proto_fall),
      .timer_en_o       (tim_en_b),
      .timer_clr_o      (tim_clr_b),
      .timer_mode_frac_o(tim_mode_b),
      .timer_div_o      (tim_div_b),
      .timer_delta_o    (tim_delta_b),
      .timer_tick_i     (tim_tick_b),
      .tx_empty_i       (tx_empty_b),
      .tx_rdata_i       (tx_rdata_b),
      .tx_pop_o         (tx_pop_b),
      .rx_full_i        (rx_full_b),
      .rx_push_o        (rx_push_b),
      .rx_wdata_o       (rx_wdata_b),
      .out_req_o        (out_req_b),
      .oe_req_o         (oe_req_b)
  );

  assign tx_full  = {tx_full_b,  tx_full_a};
  assign rx_empty = {rx_empty_b, rx_empty_a};

  // -------------------------------------------------------------------------
  // 5. Pin arbiter (F4) -> Open-drain safety guard (F3)
  // -------------------------------------------------------------------------
  wire [7:0] arb_out_req, arb_oe_req;
  wire       arb_conflict_fault;
  wire       od_fault;

  pin_arbiter #(.WIDTH(8)) u_arb (
      .clk             (clk),
      .rst_n           (rst_n),
      .clr_fault_i     (|ld_start),
      .owner_a_i       (own_a),
      .owner_b_i       (own_b),
      .out_a_i         (out_req_a),
      .oe_a_i          (oe_req_a),
      .out_b_i         (out_req_b),
      .oe_b_i          (oe_req_b),
      .out_req_o       (arb_out_req),
      .oe_req_o        (arb_oe_req),
      .conflict_fault_o(arb_conflict_fault)
  );

  open_drain_guard #(.WIDTH(8)) u_od (
      .clk        (clk),
      .rst_n      (rst_n),
      .clr_fault_i(|ld_start),
      .od_mask_i  (od_a | od_b),
      .out_req_i  (arb_out_req),
      .oe_req_i   (arb_oe_req),
      .out_o      (uio_out),
      .oe_o       (uio_oe),
      .od_fault_o (od_fault)
  );

  // -------------------------------------------------------------------------
  // 6. Dedicated host outputs & status
  // -------------------------------------------------------------------------
  wire irq_rx_nempty = (~rx_empty_a) | (~rx_empty_b) | irq_a | irq_b;
  wire irq_tx_nfull  = (~tx_full_a)  | (~tx_full_b);
  wire fault_any     = ld_err_running | ld_err_crc | ld_err_sync | ld_err_bound |
                       ld_err_img_cnt | ld_err_fifo |
                       arb_conflict_fault | od_fault |
                       flt_to_a | flt_to_b | flt_prog_a | flt_prog_b |
                       tx_ovf_a | tx_udf_a | rx_ovf_a | rx_udf_a |
                       tx_ovf_b | tx_udf_b | rx_ovf_b | rx_udf_b;

  assign uo_out = {
      eng_run_b,
      eng_run_a,
      ld_ready[1],
      ld_ready[0],
      fault_any,
      irq_tx_nfull,
      irq_rx_nempty,
      host_miso
  };

  // Prevent unused-signal lint warnings
  wire _unused = &{
      ena, host_miso_oe, ld_run, ld_status, ld_cmd_valid,
      tx_cnt_a, rx_cnt_a, tx_cnt_b, rx_cnt_b, 1'b0
  };

endmodule
