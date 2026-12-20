# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
#
# Layer 1 tests: the mini engine runs a hard-coded program that sends the
# letter 'A' (0x41) over UART on uo_out[0] at 434 clock cycles per bit.
# The tests act like a UART receiver on the other end of the wire.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

BIT_CYCLES = 434          # 50 MHz / 115200 baud
CLK_PERIOD_NS = 20        # 50 MHz


def tx(dut):
    return int(dut.uo_out.value) & 1


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1


async def wait_for_tx(dut, level, max_cycles):
    """Wait until tx == level. Returns the number of cycles waited."""
    for n in range(max_cycles):
        if tx(dut) == level:
            return n
        await ClockCycles(dut.clk, 1)
    raise AssertionError(f"tx never became {level} within {max_cycles} cycles")


async def receive_byte(dut):
    """Behave like a UART receiver: find the start bit, sample each bit in its middle."""
    await wait_for_tx(dut, 1, 5000)               # line must be idle (high) first
    await wait_for_tx(dut, 0, 5000)               # falling edge = start bit begins
    await ClockCycles(dut.clk, BIT_CYCLES // 2)   # move to the middle of the start bit
    assert tx(dut) == 0, "start bit must still be low in its middle"
    value = 0
    for i in range(8):
        await ClockCycles(dut.clk, BIT_CYCLES)
        value |= tx(dut) << i                     # UART sends lowest bit first
    await ClockCycles(dut.clk, BIT_CYCLES)
    assert tx(dut) == 1, "stop bit must be high"
    return value


@cocotb.test()
async def test_reset_state(dut):
    """During reset the outputs idle high and the bidirectional pins are inputs."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    assert tx(dut) == 1, "UART line must idle high in reset"
    assert int(dut.uio_oe.value) == 0


@cocotb.test()
async def test_sends_letter_A(dut):
    """A UART receiver on uo_out[0] decodes 'A' (0x41), twice in a row."""
    await start(dut)
    for _ in range(2):
        byte = await receive_byte(dut)
        dut._log.info(f"received 0x{byte:02X} ({chr(byte)!r})")
        assert byte == 0x41, f"expected 0x41 'A', got 0x{byte:02X}"


@cocotb.test()
async def test_bit_time_is_exact(dut):
    """Start bit lasts exactly 434 cycles: SET (1) + WAIT 432 (1 + 432)."""
    await start(dut)
    await wait_for_tx(dut, 1, 5000)
    await wait_for_tx(dut, 0, 5000)               # start bit begins
    low_cycles = await wait_for_tx(dut, 1, 5000)  # bit 0 of 'A' is 1: line rises
    assert low_cycles == BIT_CYCLES, f"start bit lasted {low_cycles} cycles, expected {BIT_CYCLES}"


@cocotb.test()
async def test_ena_low_freezes_engine(dut):
    """While ena = 0 the engine must not advance: pausing for 100 cycles in the
    middle of the start bit makes that bit exactly 100 cycles longer.
    (Checks only top-level pins, so it also runs on the gate-level netlist.)"""
    await start(dut)
    await wait_for_tx(dut, 1, 5000)
    await wait_for_tx(dut, 0, 5000)               # start bit begins
    await ClockCycles(dut.clk, 100)
    dut.ena.value = 0
    await ClockCycles(dut.clk, 100)               # paused
    assert tx(dut) == 0, "pin must hold its value while paused"
    dut.ena.value = 1
    rest = await wait_for_tx(dut, 1, 5000)
    total = 100 + 100 + rest
    assert total == BIT_CYCLES + 100, f"start bit lasted {total} cycles, expected {BIT_CYCLES + 100}"
