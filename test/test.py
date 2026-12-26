# SPDX-FileCopyrightText: © 2026 Rajbeer Singh
# SPDX-License-Identifier: Apache-2.0
#
# Full-chip integration smoke test for Polywire (tt_um_rj905_polywire):
#   1. Safe reset (uio_oe == 0, engines halted, no faults)
#   2. Load Engine A over dedicated host SPI (ui_in[2:0] / uo_out[0])
#   3. Verify OP_COMMIT rejects wrong wr_cnt (whole-image integrity!)
#   4. Verify valid OP_COMMIT + OP_START launches Engine A
#   5. Verify F9 WAIT timeout watchdog halts Engine A, releases uio_oe=0, raises FAULT
#   6. Re-start with WAIT condition met + runtime OP_PUSH_TX drives uio_out[0]

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

SYNC_BYTE       = 0xA5
OP_NOP          = 0x0
OP_WRITE_IMEM   = 0x1
OP_WRITE_SIDE   = 0x2
OP_WRITE_CONFIG = 0x3
OP_READ_STATUS  = 0x4
OP_COMMIT       = 0x5
OP_START        = 0x6
OP_STOP         = 0x7
OP_PUSH_TX      = 0x8
OP_PULL_RX      = 0x9

# Format I helper: [op:4][a:3][b:5][side:3][d:1]
def fmt_i(op, a=0, b=0, side=0, d=0):
    return ((op & 0xF) << 12) | ((a & 0x7) << 9) | ((b & 0x1F) << 4) | ((side & 0x7) << 1) | (d & 0x1)

# Format J helper: [0000][cond:3][target:8][d:1] (NO side field)
def fmt_j(cond, target, d=0):
    return ((cond & 0x7) << 9) | ((target & 0xFF) << 1) | (d & 0x1)

def crc16_ccitt(body_int):
    c = 0xFFFF
    for k in range(39, -1, -1):
        bit = (body_int >> k) & 1
        fb = ((c >> 15) & 1) ^ bit
        c = ((c << 1) & 0xFFFF) ^ (0x1021 if fb else 0)
    return c

async def spi_send_frame(dut, eng, op, addr, payload, aux=0, crc_xor=0):
    body = ((SYNC_BYTE & 0xFF) << 32) | ((eng & 0x3) << 30) | ((op & 0xF) << 24) | ((addr & 0xFF) << 16) | (payload & 0xFFFF)
    crc = crc16_ccitt(body) ^ crc_xor
    frame = (body << 16) | crc

    aux_bits = (aux & 0x1F) << 3
    miso_word = 0

    # CS_N low
    dut.ui_in.value = aux_bits | 0b000
    await ClockCycles(dut.clk, 4)

    for b in range(55, -1, -1):
        mosi = (frame >> b) & 1
        dut.ui_in.value = aux_bits | (mosi << 2) | 0b000  # SCK=0
        await ClockCycles(dut.clk, 4)
        if b >= 40:
            miso_word = (miso_word << 1) | (int(dut.uo_out.value) & 1)
        dut.ui_in.value = aux_bits | (mosi << 2) | 0b010  # SCK=1
        await ClockCycles(dut.clk, 4)
        dut.ui_in.value = aux_bits | (mosi << 2) | 0b000  # SCK=0
        await ClockCycles(dut.clk, 4)

    # CS_N high
    dut.ui_in.value = aux_bits | 0b001
    await ClockCycles(dut.clk, 6)
    return miso_word


@cocotb.test()
async def test_polywire_smoke(dut):
    dut._log.info("Start Polywire full-chip integration smoke test")
    clock = Clock(dut.clk, 16, unit="ns")  # ~60 MHz
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x01  # CS_N high
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)

    # F2: reset forces uio_oe == 0 and engines halted
    assert int(dut.uio_oe.value) == 0, "Reset must release all uio_oe"
    assert (int(dut.uo_out.value) >> 6) == 0, "Engines must be halted in reset"

    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)

    # Program Engine A:
    #   0: SET side_apply, SIDE 0 (drives uio[0]=1 via side_mask=0x01)
    #   1: WAIT pin_h, uio[1] (idx=1) — triggers F9 timeout if uio[1] stays 0
    #   2: XFER PULL blocking (TX FIFO -> OSR)
    #   3: OUT pins, 1 (overrides uio[0] with OSR[0])
    #   4: JMP always, 4 (hold output so TB can sample cleanly)
    wr_cnt = 0
    prog = [
        fmt_i(5, a=2, side=0),      # 0: SET side_apply, side 0
        fmt_i(1, a=0, b=1),         # 1: WAIT pin_h, uio[1]
        fmt_i(6, a=1, b=1),         # 2: XFER PULL blocking
        fmt_i(3, a=0, b=1),         # 3: OUT pins, 1
        fmt_j(cond=0, target=4),    # 4: JMP always, 4
    ]
    for idx, word in enumerate(prog):
        await spi_send_frame(dut, 0, OP_WRITE_IMEM, idx, word)
        wr_cnt += 1

    # Side pattern 0: out=0x01, oe=0x01
    await spi_send_frame(dut, 0, OP_WRITE_SIDE, 0, 0x0101)
    wr_cnt += 1

    # Config:
    #   addr 0: {out_mask=0x01, side_mask=0x01}
    #   addr 1: {od_mask=0x00,  owner_mask=0x01}
    #   addr 4: timeout_cfg = 40 cycles (fast sim test for F9)
    await spi_send_frame(dut, 0, OP_WRITE_CONFIG, 0, 0x0101)
    wr_cnt += 1
    await spi_send_frame(dut, 0, OP_WRITE_CONFIG, 1, 0x0001)
    wr_cnt += 1
    await spi_send_frame(dut, 0, OP_WRITE_CONFIG, 4, 40)
    wr_cnt += 1

    # Wrong wr_cnt at COMMIT must be rejected (whole-image integrity!)
    await spi_send_frame(dut, 0, OP_COMMIT, 0, wr_cnt - 1)
    assert ((int(dut.uo_out.value) >> 4) & 1) == 0, "COMMIT with wrong wr_cnt must NOT set ready"
    assert ((int(dut.uo_out.value) >> 3) & 1) == 1, "FAULT_ANY must assert on wrong wr_cnt"

    # Valid COMMIT clears errors and marks Engine 0 ready
    await spi_send_frame(dut, 0, OP_COMMIT, 0, wr_cnt)
    assert ((int(dut.uo_out.value) >> 4) & 1) == 1, "COMMIT with exact wr_cnt must set ready"
    assert ((int(dut.uo_out.value) >> 3) & 1) == 0, "COMMIT must clear FAULT_ANY"

    # Test F9: Start Engine A with uio[1]=0 -> must timeout, halt, release uio_oe=0, raise FAULT
    dut.uio_in.value = 0x00
    await spi_send_frame(dut, 0, OP_START, 0, 0)
    await ClockCycles(dut.clk, 60)
    assert ((int(dut.uo_out.value) >> 6) & 1) == 0, "Engine 0 must halt after F9 WAIT timeout"
    assert int(dut.uio_oe.value) == 0, "F9 timeout must release all owned pins (oe=0)"
    assert ((int(dut.uo_out.value) >> 3) & 1) == 1, "F9 timeout must assert FAULT_ANY"

    # Stop, push TX data while idle (or runtime!), restart with uio[1]=1
    await spi_send_frame(dut, 0, OP_STOP, 0, 0)
    await spi_send_frame(dut, 0, OP_PUSH_TX, 0, 0x0000)  # drive uio[0]=0 after pull
    await spi_send_frame(dut, 0, OP_COMMIT, 0, 0)        # 0 new writes since last COMMIT
    dut.uio_in.value = 0x02                              # satisfy WAIT pin_h, uio[1]
    await spi_send_frame(dut, 0, OP_START, 0, 0)
    await ClockCycles(dut.clk, 20)

    assert ((int(dut.uo_out.value) >> 6) & 1) == 1, "Engine 0 must be running"
    assert (int(dut.uio_oe.value) & 1) == 1, "Engine 0 must drive uio[0]"
    assert (int(dut.uio_out.value) & 1) == 0, "OUT must override uio[0] to 0 from TX FIFO"

    # Clean STOP releases pins
    await spi_send_frame(dut, 0, OP_STOP, 0, 0)
    await ClockCycles(dut.clk, 2)
    assert int(dut.uio_oe.value) == 0, "STOP must release uio_oe"

    dut._log.info("PASS: Polywire full-chip smoke test passed!")
