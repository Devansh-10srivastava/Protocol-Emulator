# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
#
# Layer 2+3 tests: the host loads a program over the 3-wire loader
# (ui_in[7]=cs_n, ui_in[6]=sck, ui_in[5]=mosi), starts the engine, and a
# UART receiver model on uo_out[0] checks what comes out.
# All checks use top-level pins only, so they also run on the gate-level netlist.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from isa import (ADDR_CONTROL, ADDR_DIVIDER, ADDR_MAILBOX, SET,
                 uart_tx_program, uart_tx_mailbox_program, spi_tx_program)

BIT_CYCLES = 434          # 50 MHz / 115200 baud
CLK_PERIOD_NS = 20        # 50 MHz

CS_N, SCK, MOSI = 7, 6, 5
HOST_HALF_PERIOD = 4      # host SCK half period in clk cycles (8x slower than clk)


# ---------------------------------------------------------------- host side
class Host:
    """Drives the loader pins like the RP2350 would."""

    def __init__(self, dut):
        self.dut = dut
        self.ui = 1 << CS_N   # cs_n high = not selected
        dut.ui_in.value = self.ui

    def _set(self, bit, level):
        if level:
            self.ui |= 1 << bit
        else:
            self.ui &= ~(1 << bit)
        self.dut.ui_in.value = self.ui

    async def select(self):
        self._set(CS_N, 0)
        await ClockCycles(self.dut.clk, HOST_HALF_PERIOD)

    async def deselect(self):
        self._set(CS_N, 1)
        await ClockCycles(self.dut.clk, HOST_HALF_PERIOD)

    async def write(self, addr, data):
        """One 24-bit frame: 8-bit address + 16-bit data, MSB first."""
        frame = (addr << 16) | data
        for i in range(23, -1, -1):
            self._set(MOSI, (frame >> i) & 1)
            self._set(SCK, 0)
            await ClockCycles(self.dut.clk, HOST_HALF_PERIOD)
            self._set(SCK, 1)                     # loader samples on this edge
            await ClockCycles(self.dut.clk, HOST_HALF_PERIOD)
        self._set(SCK, 0)

    async def load_and_run(self, program, divider=0):
        await self.select()
        await self.write(ADDR_CONTROL, 0)         # stop (program writes need a stopped engine)
        for line, word in enumerate(program):
            await self.write(line, word)
        await self.write(ADDR_DIVIDER, divider)
        await self.write(ADDR_CONTROL, 1)         # run, from line 0
        await self.deselect()

    async def send_byte(self, byte):
        """Put one byte in the mailbox for the next PULL."""
        await self.select()
        await self.write(ADDR_MAILBOX, byte)
        await self.deselect()


# ---------------------------------------------------------------- helpers
def tx(dut):
    return int(dut.uo_out.value) & 1


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    dut.ena.value = 1
    dut.uio_in.value = 0
    host = Host(dut)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    return host


async def wait_for_tx(dut, level, max_cycles):
    """Wait until tx == level. Returns the number of cycles waited."""
    for n in range(max_cycles):
        if tx(dut) == level:
            return n
        await ClockCycles(dut.clk, 1)
    raise AssertionError(f"tx never became {level} within {max_cycles} cycles")


async def receive_byte(dut, bit_cycles=BIT_CYCLES, min_idle=0):
    """UART receiver: find the start bit, sample each bit in its middle.
    min_idle: require the line to be high this many cycles before a start bit,
    so a receiver that starts listening mid-byte can't lock onto a data edge."""
    await wait_for_tx(dut, 1, 20 * bit_cycles)
    high = 0
    while high < min_idle:
        await ClockCycles(dut.clk, 1)
        high = high + 1 if tx(dut) == 1 else 0
    await wait_for_tx(dut, 0, 20 * bit_cycles)
    await ClockCycles(dut.clk, bit_cycles // 2)
    assert tx(dut) == 0, "start bit must still be low in its middle"
    value = 0
    for i in range(8):
        await ClockCycles(dut.clk, bit_cycles)
        value |= tx(dut) << i
    await ClockCycles(dut.clk, bit_cycles)
    assert tx(dut) == 1, "stop bit must be high"
    return value


# ---------------------------------------------------------------- tests
@cocotb.test()
async def test_reset_state(dut):
    """After reset: UART line idles high, bidirectional pins are inputs,
    and nothing runs until the host starts the engine."""
    await start(dut)
    assert tx(dut) == 1
    assert int(dut.uio_oe.value) == 0
    for _ in range(3000):
        await ClockCycles(dut.clk, 1)
        assert tx(dut) == 1, "engine must not run before the host starts it"


@cocotb.test()
async def test_load_and_send_A(dut):
    """Host loads the 'A' program; a UART receiver decodes 'A' twice."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A")))
    for _ in range(2):
        byte = await receive_byte(dut)
        dut._log.info(f"received 0x{byte:02X} ({chr(byte)!r})")
        assert byte == 0x41


@cocotb.test()
async def test_bit_time_is_exact(dut):
    """Start bit lasts exactly 434 cycles: SET (1) + WAIT 432 (1 + 432)."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A")))
    await wait_for_tx(dut, 0, 5000)
    low = await wait_for_tx(dut, 1, 5000)        # bit 0 of 'A' is 1
    assert low == BIT_CYCLES, f"start bit lasted {low} cycles, expected {BIT_CYCLES}"


@cocotb.test()
async def test_reprogram_without_reset(dut):
    """Reprogrammability: load 'A', then load a different program ('Z')
    on the fly. No reset in between, no hardware change."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A")))
    assert await receive_byte(dut) == ord("A")
    await host.load_and_run(uart_tx_program(ord("Z")))
    byte = await receive_byte(dut)
    dut._log.info(f"after reprogram received {chr(byte)!r}")
    assert byte == ord("Z")


@cocotb.test()
async def test_clock_divider_9600_baud(dut):
    """Same program, divider = 11: every tick takes 12 cycles, so a bit is
    434 x 12 = 5208 cycles = 9600 baud at 50 MHz."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A"), idle_ticks=10), divider=11)
    await wait_for_tx(dut, 0, 20000)
    low = await wait_for_tx(dut, 1, 20000)
    assert low == BIT_CYCLES * 12, f"start bit lasted {low} cycles, expected {BIT_CYCLES * 12}"


@cocotb.test()
async def test_ena_low_freezes_engine(dut):
    """While ena = 0 the engine must not advance: pausing 100 cycles in the
    middle of the start bit makes that bit exactly 100 cycles longer."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A")))
    await wait_for_tx(dut, 0, 5000)
    await ClockCycles(dut.clk, 100)
    dut.ena.value = 0
    await ClockCycles(dut.clk, 100)
    assert tx(dut) == 0, "pin must hold its value while paused"
    dut.ena.value = 1
    rest = await wait_for_tx(dut, 1, 5000)
    total = 200 + rest
    assert total == BIT_CYCLES + 100, f"start bit lasted {total} cycles, expected {BIT_CYCLES + 100}"


@cocotb.test()
async def test_program_writes_ignored_while_running(dut):
    """Safety: writing program memory while the engine runs has no effect.
    The 'A' program keeps running even though the host tries to overwrite it."""
    host = await start(dut)
    await host.load_and_run(uart_tx_program(ord("A")))
    await host.select()
    for line in range(23):                       # try to replace every line ...
        await host.write(line, SET(0x00))        # ... with "drive all pins low"
    await host.deselect()
    for _ in range(2):
        # The engine kept running during the writes, so we may be mid-byte:
        # sync on the idle gap (>= 2 bit times high) before the next start bit.
        assert await receive_byte(dut, min_idle=2 * BIT_CYCLES) == ord("A")


@cocotb.test()
async def test_mailbox_uart_sends_any_bytes(dut):
    """Layer 3: a 10-line program sends whatever bytes the host puts in the mailbox."""
    host = await start(dut)
    prog = uart_tx_mailbox_program()
    assert len(prog) == 10
    await host.load_and_run(prog)
    for ch in "Hi!":
        rx = cocotb.start_soon(receive_byte(dut))   # listen BEFORE sending: the start
        await host.send_byte(ord(ch))               # bit begins as soon as the byte lands
        byte = await rx
        dut._log.info(f"mailbox UART received {chr(byte)!r}")
        assert byte == ord(ch)


@cocotb.test()
async def test_mailbox_write_keeps_exact_timing(dut):
    """The host writes the next byte while the current one is being sent.
    Bit timing must stay exact: 'H' = 0x48 sends 0,0,0 for bits 0-2, so the line
    stays low for start + 3 bits = 4 x 434 = 1736 cycles."""
    host = await start(dut)
    await host.load_and_run(uart_tx_mailbox_program())

    async def measure_low():
        await wait_for_tx(dut, 0, 20000)          # start bit of 'H'
        return await wait_for_tx(dut, 1, 5000)

    meas = cocotb.start_soon(measure_low())        # listen before sending
    await host.send_byte(ord("H"))
    await host.send_byte(ord("i"))                 # written while 'H' is being sent
    low = await meas
    assert low == 4 * BIT_CYCLES, f"line low for {low} cycles, expected {4 * BIT_CYCLES}"
    await ClockCycles(dut.clk, 5 * BIT_CYCLES + BIT_CYCLES // 2)   # skip to the middle of 'H's stop bit
    assert await receive_byte(dut) == ord("i")


async def spi_device(dut, n_bytes, mosi=1, sck=2, cs=3):
    """SPI device model (mode 0): samples MOSI on each SCK rising edge while CS is low."""
    got = []
    value, bits = 0, 0
    prev_sck = (int(dut.uo_out.value) >> sck) & 1
    while len(got) < n_bytes:
        await ClockCycles(dut.clk, 1)
        pins = int(dut.uo_out.value)
        now_sck = (pins >> sck) & 1
        if not (pins >> cs) & 1 and now_sck and not prev_sck:   # rising edge, selected
            value = (value << 1) | ((pins >> mosi) & 1)         # MSB first
            bits += 1
            if bits == 8:
                got.append(value)
                value, bits = 0, 0
        prev_sck = now_sck
    return got


@cocotb.test()
async def test_spi_same_hardware(dut):
    """Reprogrammability: the same hardware, loaded with a 12-line SPI program,
    sends bytes MSB first with OUT + side-set on the clock pin."""
    host = await start(dut)
    await host.load_and_run(spi_tx_program())
    device = cocotb.start_soon(spi_device(dut, 2))
    await host.send_byte(0xA5)
    await ClockCycles(dut.clk, 200)
    await host.send_byte(0x3C)
    got = await device
    dut._log.info(f"SPI device received {[hex(b) for b in got]}")
    assert got == [0xA5, 0x3C]
    await ClockCycles(dut.clk, 50)
    assert (int(dut.uo_out.value) >> 3) & 1 == 1, "CS must be released after the byte"
