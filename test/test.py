# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")

    # Set the clock period to 10 us (100 KHz)
    clock = Clock(dut.clk, 10, unit="us")
    cocotb.start_soon(clock.start())

    # Reset
    dut._log.info("Reset")
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1

    dut._log.info("Test project behavior")

    # Set the input values you want to test
    dut.ui_in.value = 20
    dut.uio_in.value = 30

    # Wait for two clock cycles so the registered pipe[0] update settles in cocotb
    await ClockCycles(dut.clk, 2)

    assert dut.uo_out.value == 50

    # Verify the end of the 512-stage (4,096 FF) chain is live and shifting
    await ClockCycles(dut.clk, 511)
    dut.ui_in.value = 0x80
    await ClockCycles(dut.clk, 1)
    assert dut.uo_out.value == (50 ^ 0xA5)

    # Keep testing the module by changing the input values, waiting for
    # one or more clock cycles, and asserting the expected output values.
