# Polywire Frozen ISA & Hardware Interface Specification (Rev. 1.0)

**Top Module:** `tt_um_rj905_polywire`  
**Target:** Tiny Tapeout IHP 130 nm CMOS5L (`sg13cmos5l`), `8 × 4` tiles, `60 MHz` core clock target  
**Scope:** Digital protocol emulation (UART, SPI modes 0–3, open-drain I²C, 1-Wire, JTAG, and unseen post-freeze digital serial protocols). *10BASE-T is out of scope.*

---

## 1. Top-Level Pinout (Dedicated Host Port + Full `uio` Protocol Bus)

| Pin | Name | Dir | Function |
|---|---|---|---|
| `ui_in[0]` | `host_cs_n` | In | SPI loader/runtime chip select (active low, 2-FF synced) |
| `ui_in[1]` | `host_sck` | In | SPI clock (Mode 0, 2-FF synced; safe ≤ `6 MHz` @ `60 MHz` clk) |
| `ui_in[2]` | `host_mosi` | In | SPI data in (2-FF synced) |
| `ui_in[7:3]` | `aux_in[4:0]` | In | Dedicated protocol inputs (2-FF synced; e.g., UART RX, ext CS) |
| `uo_out[0]` | `host_miso` | Out | SPI data out (dedicated pad; zero `uio` turnaround conflict) |
| `uo_out[1]` | `irq_rx_nempty` | Out | High when any engine RX FIFO is non-empty |
| `uo_out[2]` | `irq_tx_nfull` | Out | High when any engine TX FIFO is not full |
| `uo_out[3]` | `fault_any` | Out | Sticky fault (OD violation, `WAIT` timeout, CRC/sync/bound/FIFO) |
| `uo_out[5:4]` | `eng_ready[1:0]` | Out | Engine committed & ready to start |
| `uo_out[7:6]` | `eng_run[1:0]` | Out | Engine currently executing |
| `uio[7:0]` | `proto_io[7:0]` | Bidir | 100% dedicated to Engines A & B via `pin_arbiter` + `open_drain_guard` |

---

## 2. 16-Bit Instruction Set (Exact Bit Widths)

```text
Format I (WAIT, IN, OUT, MOV, SET, XFER, CTRL):
  15  12  11  9   8    4   3  1  0
 [op:4]  [a:3]   [b:5]   [side:3][d:1]   ->  4 + 3 + 5 + 3 + 1 = 16 bits

Format J (JMP):
  15  12  11  9   8       1  0
 [0000]  [cond:3][target:8][d:1]         ->  4 + 3 + 8 + 1 = 16 bits
```

**Global rules:**
1. **`JMP` carries NO `side[2:0]` field.** Side patterns execute on Format I instructions only.
2. **`OUT > SIDE` precedence:** `OUT` overrides `SIDE` on pins in `out_mask`. `polyasm` flags overlaps.
3. **`WAIT` purity (F7):** `WAIT` ignores `SIDE` (stalling never changes pad outputs).
4. **Delay bit `d`:** When `d == 1`, inserts one extra hold cycle after executing the instruction.

### Opcodes (`op[3:0]`)
| `op[3:0]` | Mnemonic | Format | `a[2:0]` / `cond[2:0]` | `b[4:0]` / `target[7:0]` | Semantics |
|---|---|---|---|---|---|
| `4'h0` | `JMP` | J | `0`: always, `1`: `X--!=0`, `2`: `Y--!=0`, `3`: `pin_h`, `4`: `pin_l`, `5`: `rx_full`, `6`: `tx_empty`, `7`: `reserved` | `target[7:0]` (`0..IMEM_DEPTH-1`) | Branch to `target`; `cond=3,4` test configured `jmp_pin` |
| `4'h1` | `WAIT` | I | `0`: `pin_h`, `1`: `pin_l`, `2`: `edge_rise`, `3`: `edge_fall`, `4`: `timer_tick`, `5`: `reserved` | pin index `b[3:0]` (or tick count `b[4:0]` when `a==4`) | Stall PC until condition met or `WAIT` timeout (`F9`) fires |
| `4'h2` | `IN` | I | source (`0`: pin `b[3:0]`, `1`: `X`, `2`: `Y`, `3`: `OSR`) | shift bit count `b[4:0]` (`1..16`, `0`=16) | Shift left/right into `ISR` (direction from config) |
| `4'h3` | `OUT` | I | dest (`0`: `out_mask` pins, `1`: `X`, `2`: `Y`, `3`: `ISR`, `4`: `null`) | shift bit count `b[4:0]` (`1..16`, `0`=16) | Shift out of `OSR`; `OUT > SIDE` on `out_mask` |
| `4'h4` | `MOV` | I | dest (`0`: `X`, `1`: `Y`, `2`: `OSR`, `3`: `ISR`) | `{op_mod[1:0], src[2:0]}` (`0`: copy, `1`: inv, `2`: bitrev) | Register move |
| `4'h5` | `SET` | I | dest (`0`: `X`, `1`: `Y`, `2`: `side_apply`, `3`: `timer_en`) | 5-bit immediate `b[4:0]` | Load small immediate; `side` applies atomically |
| `4'h6` | `XFER` | I | `0`: `PUSH` (`ISR -> RX FIFO`), `1`: `PULL` (`TX FIFO -> OSR`), `2`: `PUSH_NB`, `3`: `PULL_NB` | flags (`b[0]`: block if full/empty) | Host FIFO transfer |
| `4'h7` | `CTRL` | I | `0`: `NOP`, `1`: `HALT`, `2`: `FLAG_ERR`, `3`: `CLR_TIMER`, `4`: `IRQ_SET` | `b[4:0]` arg | Control / status |

---

## 3. Host SPI Frame & Opcodes (7 Bytes = 56 Bits, MSB-First, Mode 0)

`[sync:8=0xA5] [eng:2, rsv:2, op:4] [addr:8] [payload:16] [crc16_ccitt:16]`

* `OP_NOP` (`4'h0`): no-op (reads back `tx_shift[15:0]`).
* `OP_WRITE_IMEM` (`4'h1`): **halted-only**; increments `wr_cnt[8:0]`.
* `OP_WRITE_SIDE` (`4'h2`): **halted-only** (`addr < 8`); increments `wr_cnt[8:0]`.
* `OP_WRITE_CONFIG` (`4'h3`): **halted-only** (`addr < 16`); increments `wr_cnt[8:0]`.
* `OP_READ_STATUS` (`4'h4`): loads live status word into `tx_shift[15:0]`.
* `OP_COMMIT` (`4'h5`): **halted-only**; checks `payload == {7'd0, wr_cnt}` (whole-image integrity!). Resets `wr_cnt <= 0` and sets `eng_ready[eng] <= 1` on match; else sets `err_img_cnt`.
* `OP_START` (`4'h6`): **halted-only & ready-required**.
* `OP_STOP` (`4'h7`): halts engine cleanly (allowed while running).
* `OP_PUSH_TX` (`4'h8`): **runtime-allowed**; pushes `payload[15:0]` to engine `TX FIFO` (sets `err_fifo` if full).
* `OP_PULL_RX` (`4'h9`): **runtime-allowed**; pops head of engine `RX FIFO` into `tx_shift[15:0]` for readback on next frame (sets `err_fifo` if empty).

---

## 4. Config Register Map (`WRITE_CONFIG`, `addr[3:0]`)
* `addr 0`: `{out_mask[7:0], side_mask[7:0]}`
* `addr 1`: `{od_mask[7:0], pin_owner[7:0]}`
* `addr 2`: `timer_div[15:0]` (integer divider when `timer_mode == 0`)
* `addr 3`: `timer_delta[15:0]` (16-bit fractional phase increment when `timer_mode == 1`)
* `addr 4`: `timeout_cfg[15:0]` (`WAIT` timeout watchdog cycles; `0` = disabled)
* `addr 5`: `{10'd0, jmp_pin[3:0], shift_dir_in, timer_mode}`

---

## 5. Formal Safety Invariants (`F1–F9`)
* **F1:** `PC < IMEM_DEPTH` for every enabled engine.
* **F2:** Reset forces `uio_oe == 0`.
* **F3:** For every `od_mask[i] == 1`: `uio_oe[i] -> uio_out[i] == 0`.
* **F4:** At most one engine actively drives any `uio[i]`.
* **F5:** FIFO count stays within `[0, 4]` with no silent corruption.
* **F6:** `WRITE_IMEM`, `WRITE_SIDE`, `WRITE_CONFIG`, `COMMIT`, `START` never fire while engine runs.
* **F7:** `WAIT` alters no pad outputs or register state (except timer/edge history).
* **F8:** Conditional progress on I²C clock stretch under fair `SCL` release.
* **F9:** `WAIT` timeout halts the stalled engine, releases owned pins (`oe == 0`), and raises `fault_timeout[eng]`.
