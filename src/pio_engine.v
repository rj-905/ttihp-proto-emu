/*
 * Copyright (c) 2026 Rajbeer Singh
 * SPDX-License-Identifier: Apache-2.0
 *
 * Polywire PIO Protocol Engine (Rev 1.0, pure Verilog-2001, default_nettype none).
 *
 * Supports Format I / Format J 16-bit instructions:
 *   Format I (WAIT, IN, OUT, MOV, SET, XFER, CTRL):
 *     [op:4][a:3][b:5][side:3][d:1]
 *   Format J (JMP — NO side-pattern field):
 *     [0000][cond:3][target:8][d:1]
 *
 * Key safety invariants:
 *   F1: PC < IMEM_DEPTH (branch targets clamped/checked)
 *   F3/F4: outputs pass through external pin_arbiter + open_drain_guard
 *   F7: WAIT ignores SIDE (never alters pad outputs while stalling)
 *   F9: WAIT timeout watchdog halts engine, releases oe_o=0, sets fault_timeout_o
 *   OUT > SIDE deterministic override on out_mask bits.
 */

`default_nettype none

module pio_engine #(
    parameter integer IMEM_DEPTH = 128,
    parameter integer IMEM_AW    = 7
) (
    input  wire        clk,
    input  wire        rst_n,

    // Lifecycle & loader interface (writes allowed only when !running_o)
    input  wire        start_i,
    input  wire        stop_i,
    input  wire        imem_we_i,
    input  wire        side_we_i,
    input  wire        cfg_we_i,
    input  wire [7:0]  addr_i,
    input  wire [15:0] wdata_i,
    output reg         running_o,
    output reg         fault_timeout_o,
    output reg         fault_prog_o,
    output reg         irq_o,

    // Exported pin policy masks for pin_arbiter + open_drain_guard
    output wire [7:0]  owner_mask_o,
    output wire [7:0]  od_mask_o,

    // Synchronized external inputs: {aux_in[4:0], uio_in[7:0]} (13 bits)
    input  wire [12:0] in_sync_i,
    input  wire [12:0] in_rise_i,
    input  wire [12:0] in_fall_i,

    // Dual-mode timer interface
    output wire        timer_en_o,
    output wire        timer_clr_o,
    output wire        timer_mode_frac_o,
    output wire [15:0] timer_div_o,
    output wire [15:0] timer_delta_o,
    input  wire        timer_tick_i,

    // Host FIFO interface (4x16 TX and RX)
    input  wire        tx_empty_i,
    input  wire [15:0] tx_rdata_i,
    output reg         tx_pop_o,
    input  wire        rx_full_i,
    output reg         rx_push_o,
    output reg  [15:0] rx_wdata_o,

    // Requested pin outputs (fed to pin_arbiter -> open_drain_guard)
    output reg  [7:0]  out_req_o,
    output reg  [7:0]  oe_req_o
);

  // Opcodes
  localparam [3:0] OP_JMP  = 4'h0;
  localparam [3:0] OP_WAIT = 4'h1;
  localparam [3:0] OP_IN   = 4'h2;
  localparam [3:0] OP_OUT  = 4'h3;
  localparam [3:0] OP_MOV  = 4'h4;
  localparam [3:0] OP_SET  = 4'h5;
  localparam [3:0] OP_XFER = 4'h6;
  localparam [3:0] OP_CTRL = 4'h7;

  // Memories & config registers
  reg [15:0] imem [0:IMEM_DEPTH-1];
  reg [15:0] side_tbl [0:7];

  reg [7:0]  cfg_out_mask;
  reg [7:0]  cfg_side_mask;
  reg [7:0]  cfg_od_mask;
  reg [7:0]  cfg_owner_mask;
  reg [15:0] cfg_timer_div;
  reg [15:0] cfg_timer_delta;
  reg [15:0] cfg_timeout;
  reg [3:0]  cfg_jmp_pin;
  reg        cfg_shift_dir_in;
  reg        cfg_timer_mode;
  reg        timer_en_r;
  reg        timer_clr_r;

  assign owner_mask_o      = cfg_owner_mask;
  assign od_mask_o         = cfg_od_mask;
  assign timer_en_o        = running_o & timer_en_r;
  assign timer_clr_o       = timer_clr_r;
  assign timer_mode_frac_o = cfg_timer_mode;
  assign timer_div_o       = cfg_timer_div;
  assign timer_delta_o     = cfg_timer_delta;

  // Execution state
  reg [7:0]  pc;
  reg [15:0] osr;
  reg [15:0] isr;
  reg [7:0]  reg_x;
  reg [7:0]  reg_y;
  reg        delay_active;
  reg [15:0] wait_cnt;
  reg [4:0]  tick_rem;
  reg        tick_waiting;

  // Instruction fetch (zero-latency combinational DFF read mux)
  wire [IMEM_AW-1:0] pc_safe  = ({24'd0, pc} < IMEM_DEPTH) ? pc[IMEM_AW-1:0] : {IMEM_AW{1'b0}};
  wire [15:0]        instr    = imem[pc_safe];
  wire [3:0]  op       = instr[15:12];
  wire [2:0]  f_a      = instr[11:9];
  wire [4:0]  f_b      = instr[8:4];
  wire [2:0]  f_side   = instr[3:1];
  wire [7:0]  f_target = instr[8:1];
  wire        f_d      = instr[0];

  // Side pattern lookup ({out[7:0], oe[7:0]})
  wire [15:0] side_pat = side_tbl[f_side];
  wire [7:0]  side_out = side_pat[15:8];
  wire [7:0]  side_oe  = side_pat[7:0];

  // Safe pin indexing (0..12)
  wire [3:0] in_idx     = (f_b[3:0] < 4'd13) ? f_b[3:0] : 4'd0;
  wire [3:0] jmp_pin_i  = (cfg_jmp_pin < 4'd13) ? cfg_jmp_pin : 4'd0;
  wire       pin_val    = in_sync_i[in_idx];
  wire       pin_rise   = in_rise_i[in_idx];
  wire       pin_fall   = in_fall_i[in_idx];
  wire       jmp_pin_v  = in_sync_i[jmp_pin_i];

  // Next PC helper (wraps within IMEM_DEPTH)
  wire [7:0] pc_plus1 = ({24'd0, pc} + 32'd1 < IMEM_DEPTH) ? (pc + 8'd1) : 8'd0;
  wire [7:0] jmp_tgt  = ({24'd0, f_target} < IMEM_DEPTH) ? f_target : 8'd0;

  // 16-bit bit-reversal helper for MOV
  function [15:0] bitrev16;
    input [15:0] v;
    integer k;
    begin
      for (k = 0; k < 16; k = k + 1) begin
        bitrev16[k] = v[15 - k];
      end
    end
  endfunction

  // Next-register MOV source mux
  reg [15:0] mov_src_val;
  always @(*) begin
    case (f_b[2:0])
      3'd0:    mov_src_val = {8'd0, reg_x};
      3'd1:    mov_src_val = {8'd0, reg_y};
      3'd2:    mov_src_val = osr;
      3'd3:    mov_src_val = isr;
      default: mov_src_val = 16'd0;
    endcase
    case (f_b[4:3])
      2'd1:    mov_src_val = ~mov_src_val;
      2'd2:    mov_src_val = bitrev16(mov_src_val);
      default: mov_src_val = mov_src_val;
    endcase
  end

  // Shift count helper (0 means 16)
  wire [4:0] sh_cnt = (f_b == 5'd0) ? 5'd16 : f_b;

  // Apply side pattern only on non-WAIT Format I instructions
  task apply_side;
    begin
      out_req_o <= (out_req_o & ~cfg_side_mask) | (side_out & cfg_side_mask);
      oe_req_o  <= (oe_req_o  & ~cfg_side_mask) | (side_oe  & cfg_side_mask);
    end
  endtask

  integer i;

  always @(posedge clk) begin
    if (!rst_n) begin
      running_o        <= 1'b0;
      fault_timeout_o  <= 1'b0;
      fault_prog_o     <= 1'b0;
      irq_o            <= 1'b0;
      pc               <= 8'd0;
      osr              <= 16'd0;
      isr              <= 16'd0;
      reg_x            <= 8'd0;
      reg_y            <= 8'd0;
      delay_active     <= 1'b0;
      wait_cnt         <= 16'd0;
      tick_rem         <= 5'd0;
      tick_waiting     <= 1'b0;
      tx_pop_o         <= 1'b0;
      rx_push_o        <= 1'b0;
      rx_wdata_o       <= 16'd0;
      out_req_o        <= 8'd0;
      oe_req_o         <= 8'd0;
      cfg_out_mask     <= 8'd0;
      cfg_side_mask    <= 8'd0;
      cfg_od_mask      <= 8'd0;
      cfg_owner_mask   <= 8'd0;
      cfg_timer_div    <= 16'd15;
      cfg_timer_delta  <= 16'd0;
      cfg_timeout      <= 16'd0;
      cfg_jmp_pin      <= 4'd0;
      cfg_shift_dir_in <= 1'b0;
      cfg_timer_mode   <= 1'b0;
      timer_en_r       <= 1'b1;
      timer_clr_r      <= 1'b0;
      for (i = 0; i < IMEM_DEPTH; i = i + 1) begin
        imem[i] <= 16'd0;
      end
      for (i = 0; i < 8; i = i + 1) begin
        side_tbl[i] <= 16'd0;
      end
    end else begin
      // Single-cycle pulse defaults
      tx_pop_o    <= 1'b0;
      rx_push_o   <= 1'b0;
      timer_clr_r <= 1'b0;

      // Halted-only loader writes (F6)
      if (!running_o) begin
        if (imem_we_i && ({24'd0, addr_i} < IMEM_DEPTH)) begin
          imem[addr_i[IMEM_AW-1:0]] <= wdata_i;
        end
        if (side_we_i && (addr_i < 8'd8)) begin
          side_tbl[addr_i[2:0]] <= wdata_i;
        end
        if (cfg_we_i) begin
          case (addr_i[3:0])
            4'd0: begin
              cfg_out_mask  <= wdata_i[15:8];
              cfg_side_mask <= wdata_i[7:0];
            end
            4'd1: begin
              cfg_od_mask    <= wdata_i[15:8];
              cfg_owner_mask <= wdata_i[7:0];
            end
            4'd2: cfg_timer_div   <= wdata_i;
            4'd3: cfg_timer_delta <= wdata_i;
            4'd4: cfg_timeout     <= wdata_i;
            4'd5: begin
              cfg_jmp_pin      <= wdata_i[5:2];
              cfg_shift_dir_in <= wdata_i[1];
              cfg_timer_mode   <= wdata_i[0];
            end
            default: begin
            end
          endcase
        end
      end

      // Lifecycle control
      if (stop_i) begin
        running_o    <= 1'b0;
        oe_req_o     <= 8'd0;
        delay_active <= 1'b0;
        wait_cnt     <= 16'd0;
        tick_waiting <= 1'b0;
      end else if (start_i && !running_o) begin
        running_o       <= 1'b1;
        pc              <= 8'd0;
        delay_active    <= 1'b0;
        wait_cnt        <= 16'd0;
        tick_waiting    <= 1'b0;
        fault_timeout_o <= 1'b0;
        fault_prog_o    <= 1'b0;
        irq_o           <= 1'b0;
        timer_clr_r     <= 1'b1;
        timer_en_r      <= 1'b1;
      end else if (running_o) begin
        if (delay_active) begin
          delay_active <= 1'b0;
          pc           <= pc_plus1;
        end else begin
          case (op)
            // Format J: JMP (NO side pattern!)
            OP_JMP: begin
              wait_cnt <= 16'd0;
              case (f_a)
                3'd0: pc <= jmp_tgt;
                3'd1: begin
                  if (reg_x != 8'd0) begin
                    reg_x <= reg_x - 8'd1;
                    pc    <= jmp_tgt;
                  end else begin
                    pc <= pc_plus1;
                  end
                end
                3'd2: begin
                  if (reg_y != 8'd0) begin
                    reg_y <= reg_y - 8'd1;
                    pc    <= jmp_tgt;
                  end else begin
                    pc <= pc_plus1;
                  end
                end
                3'd3: pc <= jmp_pin_v ? jmp_tgt : pc_plus1;
                3'd4: pc <= (!jmp_pin_v) ? jmp_tgt : pc_plus1;
                3'd5: pc <= rx_full_i ? jmp_tgt : pc_plus1;
                3'd6: pc <= tx_empty_i ? jmp_tgt : pc_plus1;
                default: pc <= pc_plus1;
              endcase
            end

            // WAIT: PURE (F7 — ignores SIDE) + F9 timeout watchdog
            OP_WAIT: begin
              if ((cfg_timeout != 16'd0) && (wait_cnt >= (cfg_timeout - 16'd1))) begin
                running_o       <= 1'b0;
                oe_req_o        <= 8'd0;
                fault_timeout_o <= 1'b1;
                wait_cnt        <= 16'd0;
                tick_waiting    <= 1'b0;
              end else begin
                case (f_a)
                  3'd0: begin // pin_h
                    if (pin_val) begin
                      wait_cnt <= 16'd0;
                      if (f_d) delay_active <= 1'b1;
                      else     pc <= pc_plus1;
                    end else begin
                      wait_cnt <= wait_cnt + 16'd1;
                    end
                  end
                  3'd1: begin // pin_l
                    if (!pin_val) begin
                      wait_cnt <= 16'd0;
                      if (f_d) delay_active <= 1'b1;
                      else     pc <= pc_plus1;
                    end else begin
                      wait_cnt <= wait_cnt + 16'd1;
                    end
                  end
                  3'd2: begin // edge_rise
                    if (pin_rise) begin
                      wait_cnt <= 16'd0;
                      if (f_d) delay_active <= 1'b1;
                      else     pc <= pc_plus1;
                    end else begin
                      wait_cnt <= wait_cnt + 16'd1;
                    end
                  end
                  3'd3: begin // edge_fall
                    if (pin_fall) begin
                      wait_cnt <= 16'd0;
                      if (f_d) delay_active <= 1'b1;
                      else     pc <= pc_plus1;
                    end else begin
                      wait_cnt <= wait_cnt + 16'd1;
                    end
                  end
                  3'd4: begin // timer_tick (count = f_b==0 ? 1 : f_b)
                    if (!tick_waiting) begin
                      tick_waiting <= 1'b1;
                      tick_rem     <= (f_b == 5'd0) ? 5'd0 : (f_b - 5'd1);
                      if (timer_tick_i && (f_b <= 5'd1)) begin
                        tick_waiting <= 1'b0;
                        wait_cnt     <= 16'd0;
                        if (f_d) delay_active <= 1'b1;
                        else     pc <= pc_plus1;
                      end else begin
                        wait_cnt <= wait_cnt + 16'd1;
                      end
                    end else if (timer_tick_i) begin
                      if (tick_rem == 5'd0) begin
                        tick_waiting <= 1'b0;
                        wait_cnt     <= 16'd0;
                        if (f_d) delay_active <= 1'b1;
                        else     pc <= pc_plus1;
                      end else begin
                        tick_rem <= tick_rem - 5'd1;
                        wait_cnt <= wait_cnt + 16'd1;
                      end
                    end else begin
                      wait_cnt <= wait_cnt + 16'd1;
                    end
                  end
                  default: begin
                    wait_cnt <= 16'd0;
                    pc       <= pc_plus1;
                  end
                endcase
              end
            end

            // IN: shift pin / X / Y / OSR into ISR
            OP_IN: begin
              wait_cnt <= 16'd0;
              apply_side;
              case (f_a)
                3'd0: begin
                  if (cfg_shift_dir_in)
                    isr <= {pin_val, isr[15:1]};
                  else
                    isr <= {isr[14:0], pin_val};
                end
                3'd1: isr <= {8'd0, reg_x};
                3'd2: isr <= {8'd0, reg_y};
                3'd3: isr <= osr;
                default: isr <= isr;
              endcase
              if (f_d) delay_active <= 1'b1;
              else     pc <= pc_plus1;
            end

            // OUT: shift OSR to out_mask pins / X / Y / ISR / null (OUT > SIDE!)
            OP_OUT: begin
              wait_cnt <= 16'd0;
              // Apply SIDE first, then override out_mask bits deterministically
              case (f_a)
                3'd0: begin
                  out_req_o <= (((out_req_o & ~cfg_side_mask) | (side_out & cfg_side_mask)) & ~cfg_out_mask)
                             | (osr[7:0] & cfg_out_mask);
                  oe_req_o  <= (((oe_req_o  & ~cfg_side_mask) | (side_oe  & cfg_side_mask)) & ~cfg_out_mask)
                             | cfg_out_mask;
                end
                3'd1: begin
                  apply_side;
                  reg_x <= osr[7:0];
                end
                3'd2: begin
                  apply_side;
                  reg_y <= osr[7:0];
                end
                3'd3: begin
                  apply_side;
                  isr <= osr;
                end
                default: apply_side;
              endcase
              osr <= osr >> sh_cnt;
              if (f_d) delay_active <= 1'b1;
              else     pc <= pc_plus1;
            end

            // MOV: copy / inv / bitrev
            OP_MOV: begin
              wait_cnt <= 16'd0;
              apply_side;
              case (f_a)
                3'd0: reg_x <= mov_src_val[7:0];
                3'd1: reg_y <= mov_src_val[7:0];
                3'd2: osr   <= mov_src_val;
                3'd3: isr   <= mov_src_val;
                default: begin
                end
              endcase
              if (f_d) delay_active <= 1'b1;
              else     pc <= pc_plus1;
            end

            // SET: load immediate / apply side / timer enable
            OP_SET: begin
              wait_cnt <= 16'd0;
              apply_side;
              case (f_a)
                3'd0: reg_x      <= {3'd0, f_b};
                3'd1: reg_y      <= {3'd0, f_b};
                3'd2: begin
                  // side_apply already executed above
                end
                3'd3: timer_en_r <= f_b[0];
                default: begin
                end
              endcase
              if (f_d) delay_active <= 1'b1;
              else     pc <= pc_plus1;
            end

            // XFER: TX/RX FIFO push/pull
            OP_XFER: begin
              wait_cnt <= 16'd0;
              apply_side;
              case (f_a)
                3'd0: begin // PUSH (blocking when f_b[0]==1)
                  if (!rx_full_i) begin
                    rx_push_o  <= 1'b1;
                    rx_wdata_o <= isr;
                    if (f_d) delay_active <= 1'b1;
                    else     pc <= pc_plus1;
                  end else if (!f_b[0]) begin
                    if (f_d) delay_active <= 1'b1;
                    else     pc <= pc_plus1;
                  end
                end
                3'd1: begin // PULL (blocking when f_b[0]==1)
                  if (!tx_empty_i) begin
                    tx_pop_o <= 1'b1;
                    osr      <= tx_rdata_i;
                    if (f_d) delay_active <= 1'b1;
                    else     pc <= pc_plus1;
                  end else if (!f_b[0]) begin
                    if (f_d) delay_active <= 1'b1;
                    else     pc <= pc_plus1;
                  end
                end
                3'd2: begin // PUSH_NB
                  if (!rx_full_i) begin
                    rx_push_o  <= 1'b1;
                    rx_wdata_o <= isr;
                  end
                  if (f_d) delay_active <= 1'b1;
                  else     pc <= pc_plus1;
                end
                3'd3: begin // PULL_NB
                  if (!tx_empty_i) begin
                    tx_pop_o <= 1'b1;
                    osr      <= tx_rdata_i;
                  end
                  if (f_d) delay_active <= 1'b1;
                  else     pc <= pc_plus1;
                end
                default: pc <= pc_plus1;
              endcase
            end

            // CTRL: NOP / HALT / FLAG_ERR / CLR_TIMER / IRQ_SET
            OP_CTRL: begin
              wait_cnt <= 16'd0;
              apply_side;
              case (f_a)
                3'd0: begin // NOP
                end
                3'd1: begin // HALT
                  running_o <= 1'b0;
                  oe_req_o  <= 8'd0;
                end
                3'd2: fault_prog_o <= 1'b1;
                3'd3: timer_clr_r  <= 1'b1;
                3'd4: irq_o        <= 1'b1;
                default: begin
                end
              endcase
              if (f_a != 3'd1) begin
                if (f_d) delay_active <= 1'b1;
                else     pc <= pc_plus1;
              end
            end

            default: begin
              pc <= pc_plus1;
            end
          endcase
        end
      end
    end
  end

endmodule
