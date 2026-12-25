# SPDX-FileCopyrightText: © 2026 Rajbeer Singh
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_imem_mux_calibration(dut):
    dut._log.info("Start IMEM + 128:1 read-mux calibration test")

    # 60 MHz clock -> ~16.666 ns period (use 16 ns for clean integer sim)
    clock = Clock(dut.clk, 16, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)

    # After reset, all arrays are 0 so fetch_q must be 0
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_out.value) == 0

    # Write imem_a[0] = {0x80, 0x3C} (ui_in[7]=1 writes imem_a[wr_addr], wr_addr=0->1)
    dut.ui_in.value = 0x80
    dut.uio_in.value = 0x3C
    await ClockCycles(dut.clk, 1)

    # Read imem_a[0] back via pc_a=0, pc_b=0, pc_c=0 (imem_b[0]=0, ctrl_bank[0]=0)
    dut.ui_in.value = 0x00
    dut.uio_in.value = 0x00
    await ClockCycles(dut.clk, 2)

    assert int(dut.uo_out.value) == 0x3C, f"Expected uo_out=0x3C, got {hex(int(dut.uo_out.value))}"
    assert int(dut.uio_out.value) == 0x80, f"Expected uio_out=0x80, got {hex(int(dut.uio_out.value))}"

    dut._log.info("PASS: IMEM + 128:1 read-mux calibration verified")
