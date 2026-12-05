# SPDX-FileCopyrightText: © 2026 cider
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")

    # 10 MHz clock (100 ns period)
    clock = Clock(dut.clk, 100, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset
    dut._log.info("Reset")
    dut.ena.value = 1
    dut.ui_in.value = 0x80  # TEXT mode
    dut.uio_in.value = 0x00  # KEY=0, BUSY=0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    # Check reset pin directions and idle outputs
    assert int(dut.uio_oe.value) == 0b1011_1011, f"uio_oe={dut.uio_oe.value}"
    assert int(dut.uo_out.value) == 0x00, f"uo_out during reset={dut.uo_out.value}"
    # ECS=1 (bit 0), SCK=0 (bit 3), SRCS=1 (bit 4), RSTB=1 (bit 5)
    uio_rst = int(dut.uio_out.value)
    assert (uio_rst & 0x01) == 0x01, "ECS should be high during reset"
    assert (uio_rst & 0x08) == 0x00, "SCK should be low during reset"
    assert (uio_rst & 0x10) == 0x10, "SRCS should be held high"
    assert (uio_rst & 0x20) == 0x20, "RSTB should be high during reset"

    # Release reset: initial redraw should begin automatically with RSTB low
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    assert int(dut.uio_oe.value) == 0b1011_1011
    uo = int(dut.uo_out.value)
    assert (uo & 0xF0) == 0x00, "uo[7:4] must be 0"
    assert (uo & 0x08) == 0x08, "PANEL_BUSY (uo[3]) must assert after reset"
    assert (uo & 0x07) == 0x00, "buzzer/timer_run/alarm must be 0 after reset"

    uio = int(dut.uio_out.value)
    assert (uio & 0x01) == 0x01, "ECS should stay high during HW reset pulse"
    assert (uio & 0x08) == 0x00, "SCK should stay low during HW reset pulse"
    assert (uio & 0x10) == 0x10, "SRCS must remain high"
    assert (uio & 0x20) == 0x00, "RSTB must pulse low at start of redraw"

    await ClockCycles(dut.clk, 20)
    dut._log.info("Basic cocotb checks passed")
