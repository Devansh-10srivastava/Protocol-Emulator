# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
#
# Layer 2-6 tests: the host loads a program over the 3-wire loader
# (ui_in[7]=cs_n, ui_in[6]=sck, ui_in[5]=mosi), starts the engine, and a
# UART receiver model on uo_out[0] checks what comes out.
# All checks use top-level pins only, so they also run on the gate-level netlist.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

from isa import (ADDR_LEVELS, FIFO_DEPTH, CAPTURE_DEPTH, JMP, JCOND, UI, ADDR_CONTROL, ADDR_DIVIDER, ADDR_MAILBOX, ADDR_STATUS, ADDR_RX, SET,
                 ADDR_CAPTURE, ADDR_CAP_DIV, ADDR_CAP_INFO, ADDR_CAP_TIME,
                 SETP, WAIT, HALT, UIO,
                 uart_tx_program, uart_tx_mailbox_program, spi_tx_program,
                 uart_rx_program, spi_xfer_program, mirror_program, i2c_write_program,
                 ADDR_TIMEOUT, ADDR_DBG0, ADDR_DBG1, ADDR_PROG_BURST, ADDR_MBOX_BURST,
                 ADDR_RX_BURST, TIMED_OUT, OSR_BIT0, CAP_START, CAP_STOP, MARK,
                 LOOP, DJNZ, IN, OUT, PULL, PUSH, WAITPIN, spi_fast_tx_program,
                 ADDR_STEP, ADDR_BREAK, ADDR_RESUME, ADDR_AUTO, auto_config, BREAK_AT)

BIT_CYCLES = 434          # 50 MHz / 115200 baud
CLK_PERIOD_NS = 20        # 50 MHz

CS_N, SCK, MOSI = 7, 6, 5
HOST_HALF_PERIOD = 4      # host SCK half period in clk cycles for writes
HOST_READ_HALF = 6        # read frames: MISO needs a bit more time (see loader.v)
MISO = 7                  # uio_out[7]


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

    async def read(self, addr):
        """One read frame: send the 8-bit address, then sample 16 bits of MISO
        just before each of the last 16 SCK rising edges."""
        await self.select()
        value = 0
        for i in range(23, -1, -1):
            bit = (addr >> (i - 16)) & 1 if i >= 16 else 0
            self._set(MOSI, bit)
            self._set(SCK, 0)
            await ClockCycles(self.dut.clk, HOST_READ_HALF)
            if i < 16:
                value = (value << 1) | ((int(self.dut.uio_out.value) >> MISO) & 1)
            self._set(SCK, 1)
            await ClockCycles(self.dut.clk, HOST_READ_HALF)
        self._set(SCK, 0)
        await self.deselect()
        return value

    async def shift(self, value, nbits, half=HOST_READ_HALF, sample=False):
        """Clock nbits of value out on MOSI (MSB first); optionally sample MISO
        just before each rising edge. Returns the sampled bits."""
        got = 0
        for i in range(nbits - 1, -1, -1):
            self._set(MOSI, (value >> i) & 1)
            self._set(SCK, 0)
            await ClockCycles(self.dut.clk, half)
            if sample:
                got = (got << 1) | ((int(self.dut.uio_out.value) >> MISO) & 1)
            self._set(SCK, 1)
            await ClockCycles(self.dut.clk, half)
        self._set(SCK, 0)
        return got

    async def load_burst_and_run(self, program, divider=0):
        """Batch A: load the whole program in ONE program-burst transfer."""
        await self.select()
        await self.write(ADDR_CONTROL, 0)
        await self.deselect()
        await self.select()
        await self.shift(ADDR_PROG_BURST + 0, 8)
        for word in program:
            await self.shift(word, 16)
        await self.deselect()
        await self.select()
        await self.write(ADDR_DIVIDER, divider)
        await self.write(ADDR_CONTROL, 1)
        await self.deselect()

    async def mailbox_burst(self, data):
        """Batch A: send several bytes into the TX FIFO after one address."""
        await self.select()
        await self.shift(ADDR_MBOX_BURST, 8)
        for b in data:
            await self.shift(b, 8)
        await self.deselect()

    async def rx_burst(self, n):
        """Batch A: read n bytes from the RX FIFO after one address."""
        await self.select()
        await self.shift(ADDR_RX_BURST, 8)
        out = [await self.shift(0, 8, sample=True) for _ in range(n)]
        await self.deselect()
        return out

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
    assert int(dut.uio_oe.value) == 0x80, "only uio[7] (MISO) is an output"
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
    assert (await host.read(ADDR_STATUS) >> 5) & 1 == 1, "STATUS flags the dropped program writes"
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



# ---------------------------------------------------------------- Layer 4
async def uart_send_to_chip(dut, host, byte, pin=0, bit_cycles=BIT_CYCLES):
    """Act as a UART transmitter driving ui_in[pin] (8N1, LSB first)."""
    bits = [0] + [(byte >> i) & 1 for i in range(8)] + [1]
    for b in bits:
        host._set(pin, b)
        await ClockCycles(dut.clk, bit_cycles)


@cocotb.test()
async def test_status_readback(dut):
    """Host read frames: STATUS after reset is 0. Mailbox writes while stopped
    fill the 4-byte TX FIFO (LEVELS counts them); the 4th sets 'TX full', a 5th
    is dropped and sets 'TX overflow'. A CONTROL write clears FIFOs and flags."""
    host = await start(dut)
    assert await host.read(ADDR_STATUS) == 0
    await host.send_byte(0x42)
    assert (await host.read(ADDR_LEVELS)) & 0x7 == 1, "1 byte in TX FIFO"
    for b in (0x43, 0x44, 0x45):
        await host.send_byte(b)
    st = await host.read(ADDR_STATUS)
    assert st & 0x1 == 1 and (st >> 4) & 1 == 0, f"TX full, no overflow yet (0x{st:04X})"
    await host.send_byte(0x46)
    assert (await host.read(ADDR_STATUS) >> 4) & 1 == 1, "5th byte dropped: TX overflow"
    await host.load_and_run(mirror_program())
    st = await host.read(ADDR_STATUS)
    assert (st >> 2) & 1 == 1, "run bit set"
    assert st & 0x11 == 0, "CONTROL write cleared the TX FIFO and the overflow flag"
    assert (await host.read(ADDR_LEVELS)) & 0x7 == 0


@cocotb.test()
async def test_jcond_mirror(dut):
    """JCOND reads an input pin: a 5-line program copies ui_in[2] to uo_out[0]."""
    host = await start(dut)
    await host.load_and_run(mirror_program())
    for level in (1, 0, 1, 1, 0):
        host._set(2, level)
        await ClockCycles(dut.clk, 10)     # 2 sync cycles + a few instructions
        assert tx(dut) == level


@cocotb.test()
async def test_uart_rx(dut):
    """Layer 4: a 9-line program receives UART bytes on ui_in[0] and pushes
    each to the host, which polls STATUS and reads RX."""
    host = await start(dut)
    host._set(0, 1)                                  # RX line idles high
    await host.load_and_run(uart_rx_program())
    for ch in b"OK?":
        await uart_send_to_chip(dut, host, ch)
        for _ in range(20):                          # poll for RX full
            if (await host.read(ADDR_STATUS)) & 0x2:
                break
        else:
            raise AssertionError("RX never became full")
        got = await host.read(ADDR_RX)
        dut._log.info(f"chip received {chr(got)!r}")
        assert got == ch
    assert (await host.read(ADDR_STATUS)) & 0x2 == 0, "reading RX clears RX full"


@cocotb.test()
async def test_uart_rx_fifo_and_overflow(dut):
    """The 4-byte RX FIFO holds bytes until the host reads them. Five bytes
    arrive with no reads: the first four are kept in order, the fifth is
    dropped and 'RX overflow' is set. PUSH never stalls, so receive timing
    stays exact."""
    host = await start(dut)
    host._set(0, 1)
    await host.load_and_run(uart_rx_program())
    for b in (0x11, 0x22, 0x33, 0x44, 0x55):
        await uart_send_to_chip(dut, host, b)
    await ClockCycles(dut.clk, BIT_CYCLES)
    status = await host.read(ADDR_STATUS)
    assert status & 0x2 and status & 0x8, f"expected RX data + overflow, status=0x{status:04X}"
    assert (await host.read(ADDR_LEVELS) >> 4) & 0x7 == FIFO_DEPTH
    got = [await host.read(ADDR_RX) for _ in range(FIFO_DEPTH)]
    dut._log.info(f"RX FIFO gave {[hex(g) for g in got]}")
    assert got == [0x11, 0x22, 0x33, 0x44]
    assert (await host.read(ADDR_STATUS)) & 0x2 == 0, "RX FIFO empty after 4 reads"


async def spi_device_duplex(dut, host, replies, mosi=1, sck=2, cs=3, miso=1):
    """SPI device (mode 0): samples MOSI on SCK rise, drives MISO (ui_in[miso])
    MSB first, changing on SCK fall. Returns the bytes it received."""
    got, value, bits = [], 0, 0
    out_byte, out_bits = 0, 0
    pins = int(dut.uo_out.value)
    prev_sck, prev_cs = (pins >> sck) & 1, (pins >> cs) & 1
    while len(got) < len(replies):
        await ClockCycles(dut.clk, 1)
        pins = int(dut.uo_out.value)
        now_sck, now_cs = (pins >> sck) & 1, (pins >> cs) & 1
        if prev_cs and not now_cs:                   # selected: present MSB
            out_byte, out_bits = replies[len(got)], 0
            host._set(miso, (out_byte >> 7) & 1)
        if not now_cs and now_sck and not prev_sck:  # rising edge: sample MOSI
            value = (value << 1) | ((pins >> mosi) & 1)
            bits += 1
            if bits == 8:
                got.append(value)
                value, bits = 0, 0
        if not now_cs and prev_sck and not now_sck:  # falling edge: next MISO bit
            out_bits += 1
            if out_bits < 8:
                host._set(miso, (out_byte >> (7 - out_bits)) & 1)
        prev_sck, prev_cs = now_sck, now_cs
    return got


@cocotb.test()
async def test_spi_full_duplex(dut):
    """Layer 4: one 14-line program sends 0xA5, 0x3C on MOSI while reading the
    device's replies 0x5A, 0xC3 on MISO (ui_in[1]); the host reads them back."""
    host = await start(dut)
    await host.load_and_run(spi_xfer_program())
    device = cocotb.start_soon(spi_device_duplex(dut, host, [0x5A, 0xC3]))
    replies = []
    for b in (0xA5, 0x3C):
        await host.send_byte(b)
        for _ in range(20):
            if (await host.read(ADDR_STATUS)) & 0x2:
                break
        replies.append(await host.read(ADDR_RX))
    sent = await device
    dut._log.info(f"device got {[hex(x) for x in sent]}, chip read {[hex(x) for x in replies]}")
    assert sent == [0xA5, 0x3C]
    assert replies == [0x5A, 0xC3]



# ---------------------------------------------------------------- Layer 5
@cocotb.test()
async def test_open_drain_pin(dut):
    """SETP on pin index 8-14 controls uio[0..6] as open-drain:
    value 0 = pull low (output enabled, driving 0), value 1 = release (input)."""
    host = await start(dut)
    await host.load_and_run([SETP(UIO(2), 0), WAIT(50), SETP(UIO(2), 1), HALT()])
    await ClockCycles(dut.clk, 10)
    assert (int(dut.uio_oe.value) >> 2) & 1 == 1, "pulled low: driver enabled"
    assert (int(dut.uio_out.value) >> 2) & 1 == 0, "pulled low: drives 0"
    await ClockCycles(dut.clk, 100)
    assert (int(dut.uio_oe.value) >> 2) & 1 == 0, "released: driver off"
    assert int(dut.uio_oe.value) == 0x80


class I2CTarget:
    """I2C bus with pull-ups plus a target device at `addr`.
    Lines are wired-AND: low if the chip OR the device pulls them low.
    Optionally holds SCL low (clock stretching) after the first ACK."""

    def __init__(self, dut, addr, stretch_cycles=0):
        self.dut, self.addr, self.stretch_cycles = dut, addr, stretch_cycles
        self.transactions, self.stretch_len = [], 0
        self.dev_sda_low = self.dev_scl_low = 0

    def lines(self):
        oe = int(self.dut.uio_oe.value)
        sda = 0 if (oe & 1) or self.dev_sda_low else 1
        scl = 0 if (oe >> 1) & 1 or self.dev_scl_low else 1
        return sda, scl

    async def run(self):
        state, phase, bits, byte, selected, cur = "idle", "bits", 0, 0, False, []
        stretch_left, stretched = 0, False
        psda, pscl = 1, 1
        while True:
            if stretch_left:                       # count down the stretch first,
                stretch_left -= 1                  # so SCL is held low for exactly
                if stretch_left == 0:              # stretch_cycles cycles
                    self.dev_scl_low = 0
            sda, scl = self.lines()
            self.dut.uio_in.value = sda | (scl << 1)
            if scl and pscl and psda and not sda:                  # START
                state, phase, bits, byte, cur = "addr", "bits", 0, 0, []
            elif scl and pscl and not psda and sda:                # STOP
                if state != "idle":
                    self.transactions.append(cur)
                state = "idle"
            elif state != "idle" and scl and not pscl and phase == "bits":   # SCL rise
                byte, bits = (byte << 1) | sda, bits + 1
            elif state != "idle" and pscl and not scl:             # SCL fall
                if phase == "bits" and bits == 8:
                    if state == "addr":
                        selected = (byte >> 1) == self.addr
                    cur.append(byte)
                    self.dev_sda_low = 1 if selected else 0        # ACK = pull SDA low
                    phase = "ack"
                elif phase == "ack":
                    self.dev_sda_low = 0
                    phase, bits, byte, state = "bits", 0, 0, "data"
                    if self.stretch_cycles and not stretched:      # clock stretching
                        self.dev_scl_low, stretch_left, stretched = 1, self.stretch_cycles, True
            psda, pscl = sda, scl
            await ClockCycles(self.dut.clk, 1)


I2C_HALF = 40   # ticks per SCL half period (~600 kHz at 50 MHz)


async def i2c_write(dut, host, data):
    """Host side: queue each byte once the mailbox is free, then wait for the
    pushed ACK bits. (The mailbox holds one byte; writing a second one before the
    engine has taken the first would overwrite it.)"""
    for i, b in enumerate(data):
        if i:
            for _ in range(50):
                if (await host.read(ADDR_STATUS)) & 0x1 == 0:
                    break
        await host.send_byte(b)
    for _ in range(100):
        if (await host.read(ADDR_STATUS)) & 0x2:
            return await host.read(ADDR_RX)
    raise AssertionError("I2C transfer never finished")


@cocotb.test()
async def test_i2c_write(dut):
    """Layer 5: a 31-line program writes [address 0x50 + W, 0x3C, 0x81] to an I2C
    target over open-drain SDA/SCL (uio[0]/uio[1]); all three bytes are ACKed."""
    host = await start(dut)
    target = I2CTarget(dut, 0x50)
    cocotb.start_soon(target.run())
    await host.load_and_run(i2c_write_program(half_ticks=I2C_HALF))
    acks = await i2c_write(dut, host, [0x50 << 1, 0x3C, 0x81])
    await ClockCycles(dut.clk, 200)
    dut._log.info(f"target saw {[[hex(b) for b in t] for t in target.transactions]}, acks=0b{acks & 7:03b}")
    assert target.transactions == [[0xA0, 0x3C, 0x81]]
    assert acks & 0b111 == 0, "all bytes ACKed (0 = ACK)"


@cocotb.test()
async def test_i2c_nack(dut):
    """Wrong address: nobody pulls SDA low in the ACK slot, so the chip reads 1 (NACK)."""
    host = await start(dut)
    target = I2CTarget(dut, 0x50)
    cocotb.start_soon(target.run())
    await host.load_and_run(i2c_write_program(half_ticks=I2C_HALF))
    acks = await i2c_write(dut, host, [0x51 << 1])
    assert acks & 1 == 1, "NACK expected"


@cocotb.test()
async def test_i2c_clock_stretching(dut):
    """The target holds SCL low for 400 cycles after the first ACK. WAITPIN on SCL
    makes the chip wait instead of running ahead, and the transfer still succeeds."""
    host = await start(dut)
    target = I2CTarget(dut, 0x50, stretch_cycles=400)
    cocotb.start_soon(target.run())
    await host.load_and_run(i2c_write_program(half_ticks=I2C_HALF))

    async def longest_scl_low():
        longest = run = 0
        for _ in range(6000):
            await ClockCycles(dut.clk, 1)
            run = run + 1 if not target.lines()[1] else 0
            longest = max(longest, run)
        return longest

    meas = cocotb.start_soon(longest_scl_low())
    acks = await i2c_write(dut, host, [0x50 << 1, 0x99])
    longest = await meas
    dut._log.info(f"longest SCL low = {longest} cycles, acks=0b{acks & 3:02b}")
    assert target.transactions == [[0xA0, 0x99]]
    assert acks & 0b11 == 0
    assert longest >= 400, "the chip must have waited for the stretched clock"



# ---------------------------------------------------------------- Layer 6
async def capture_start(host, divider=0):
    await host.select()
    await host.write(ADDR_CAP_DIV, divider)
    await host.write(ADDR_CAPTURE, 1)
    await host.deselect()


async def capture_read_all(host):
    """Read every stored entry: returns (entries [(value, time)], overflow)."""
    entries, overflow = [], 0
    while True:
        info = await host.read(ADDR_CAP_INFO)
        overflow |= (info >> 6) & 1
        if info & 0x3F == 0:
            return entries, overflow
        t = await host.read(ADDR_CAP_TIME)          # also removes the entry
        entries.append((info >> 8, t))


@cocotb.test()
async def test_capture_uart_edges(dut):
    """Layer 6: capture records every change on ui_in[0] with a timestamp.
    UART byte 0x0F = start 0, data 1111 0000, stop 1 -> edges 434, 1736, 1736
    cycles apart, to the exact cycle."""
    host = await start(dut)
    host._set(0, 1)
    await ClockCycles(dut.clk, 10)
    await capture_start(host)
    await ClockCycles(dut.clk, 100)
    await uart_send_to_chip(dut, host, 0x0F)
    entries, overflow = await capture_read_all(host)
    dut._log.info(f"captured {[(hex(v), t) for v, t in entries]}")
    assert not overflow
    values = [v for v, _ in entries]
    assert values == [1, 0, 1, 0, 1], "idle, start, bit0 rise, bit4 fall, stop rise"
    times = [t for _, t in entries]
    gaps = [b - a for a, b in zip(times[1:], times[2:])]
    assert gaps == [BIT_CYCLES, 4 * BIT_CYCLES, 4 * BIT_CYCLES], f"gaps {gaps}"


@cocotb.test()
async def test_capture_overflow_and_divider(dut):
    """Four 0x55 bytes make 40 edges: only 32 entries fit (incl. the starting
    value), so overflow is set. With CAP_DIV = 9 the timestamp ticks every
    10 cycles: gaps of ~43.4 ticks."""
    host = await start(dut)
    host._set(0, 1)
    await ClockCycles(dut.clk, 10)
    await capture_start(host, divider=9)
    for _ in range(4):
        await uart_send_to_chip(dut, host, 0x55)
    entries, overflow = await capture_read_all(host)
    dut._log.info(f"captured {len(entries)} entries, overflow={overflow}")
    assert len(entries) == CAPTURE_DEPTH and overflow == 1
    gaps = [b - a for (_, a), (_, b) in zip(entries[1:], entries[2:])]
    assert all(g in (43, 44) for g in gaps[:9]), f"gaps {gaps[:9]}"   # within the first byte


@cocotb.test()
async def test_capture_own_i2c_bus(dut):
    """The chip runs an I2C write AND records its own bus at the same time:
    the first edges show START (SDA falls while SCL stays high), then SCL falls."""
    host = await start(dut)
    target = I2CTarget(dut, 0x50)
    cocotb.start_soon(target.run())
    await host.load_and_run(i2c_write_program(half_ticks=I2C_HALF))
    await ClockCycles(dut.clk, 20)
    await capture_start(host)
    acks = await i2c_write(dut, host, [0x50 << 1])
    assert acks & 1 == 0
    entries, _ = await capture_read_all(host)
    sda_scl = [((v >> 1) & 1, (v >> 2) & 1) for v, _ in entries]   # watch[1]=SDA, watch[2]=SCL
    dut._log.info(f"(SDA, SCL) sequence: {sda_scl}")
    assert sda_scl[:3] == [(1, 1), (0, 1), (0, 0)], "idle, START, first SCL low"
    start_to_scl = entries[2][1] - entries[1][1]
    assert start_to_scl == I2C_HALF + 2, f"START hold = {start_to_scl} cycles"  # SETP + WAIT(h-1) + LOOP



# ---------------------------------------------------------------- headroom
@cocotb.test()
async def test_program_uses_lines_above_32(dut):
    """64-line program memory: JMP and JCOND reach lines 40-44 (6-bit addresses).
    The mirror program lives at line 40; line 0 jumps there."""
    host = await start(dut)
    prog = [JMP(40)] + [HALT()] * 39 + [
        JCOND(43, UI(2), 1),          # 40
        SETP(0, 0),                   # 41
        JMP(40),                      # 42
        SETP(0, 1),                   # 43
        JMP(40),                      # 44
    ]
    await host.load_and_run(prog)
    for level in (1, 0, 1):
        host._set(2, level)
        await ClockCycles(dut.clk, 10)
        assert tx(dut) == level
    pc = (await host.read(ADDR_STATUS) >> 8) & 0x3F
    assert 40 <= pc <= 44, f"PC = {pc}, expected 40-44"



# ---------------------------------------------------------------- FIFOs
@cocotb.test()
async def test_tx_fifo_burst(dut):
    """The host writes 4 bytes back-to-back without checking STATUS; the 4-byte
    TX FIFO holds them and the UART program sends all four in order."""
    host = await start(dut)
    await host.load_and_run(uart_tx_mailbox_program())

    async def receive_n(n):
        return [await receive_byte(dut) for _ in range(n)]

    rx = cocotb.start_soon(receive_n(4))
    for ch in b"WXYZ":
        await host.send_byte(ch)
    got = await rx
    dut._log.info(f"burst received {bytes(got)!r}")
    assert bytes(got) == b"WXYZ"
    assert (await host.read(ADDR_STATUS) >> 4) & 1 == 0, "no TX overflow"



# ---------------------------------------------------------------- Batch A
@cocotb.test()
async def test_burst_program_load(dut):
    """Batch A: the whole UART program is loaded in one program-burst transfer
    (address once, then 16 bits per line), and it runs correctly."""
    host = await start(dut)
    await host.load_burst_and_run(uart_tx_mailbox_program())
    rx = cocotb.start_soon(receive_byte(dut))
    await host.send_byte(ord("B"))
    assert await rx == ord("B")


@cocotb.test()
async def test_mailbox_burst(dut):
    """Batch A: four bytes sent in one mailbox burst (8 bits each) all go out."""
    host = await start(dut)
    await host.load_and_run(uart_tx_mailbox_program())

    async def receive_n(n):
        return [await receive_byte(dut) for _ in range(n)]

    rx = cocotb.start_soon(receive_n(4))
    await host.mailbox_burst(b"ABCD")
    got = await rx
    dut._log.info(f"mailbox burst received {bytes(got)!r}")
    assert bytes(got) == b"ABCD"


@cocotb.test()
async def test_rx_burst_read(dut):
    """Batch A: the chip receives 3 UART bytes; the host reads all 3 in one
    RX-burst transfer (address once, then 8 bits per byte)."""
    host = await start(dut)
    host._set(0, 1)
    await host.load_and_run(uart_rx_program())
    for b in (0x12, 0x34, 0x56):
        await uart_send_to_chip(dut, host, b)
    await ClockCycles(dut.clk, BIT_CYCLES)
    got = await host.rx_burst(3)
    dut._log.info(f"RX burst read {[hex(g) for g in got]}")
    assert got == [0x12, 0x34, 0x56]
    assert (await host.read(ADDR_STATUS)) & 0x2 == 0, "RX FIFO empty after the burst"


@cocotb.test()
async def test_spi_two_ticks_per_bit(dut):
    """Batch A: side-set on DJNZ makes the SPI send loop 2 ticks per bit:
    SCK rising edges are exactly 2 cycles apart inside a byte, data correct."""
    host = await start(dut)
    await host.load_and_run(spi_fast_tx_program())
    rises = []

    async def watch_sck():
        prev = (int(dut.uo_out.value) >> 2) & 1
        for n in range(3000):
            await ClockCycles(dut.clk, 1)
            now = (int(dut.uo_out.value) >> 2) & 1
            if now and not prev:
                rises.append(n)
            prev = now

    w = cocotb.start_soon(watch_sck())
    device = cocotb.start_soon(spi_device(dut, 2))
    await host.send_byte(0xA5)
    await ClockCycles(dut.clk, 100)
    await host.send_byte(0x3C)
    got = await device
    await w
    gaps = [b - a for a, b in zip(rises[:8], rises[1:8])]
    dut._log.info(f"SPI fast: got {[hex(g) for g in got]}, SCK rise gaps {gaps}")
    assert got == [0xA5, 0x3C]
    assert gaps == [2] * 7, f"expected 2-cycle bit period, got {gaps}"


@cocotb.test()
async def test_in_side_set(dut):
    """Batch A: IN with side-set reads MISO and raises SCK in the same tick
    (full-duplex SPI with one instruction fewer per bit)."""
    host = await start(dut)
    mosi, sck, cs = 1, 2, 3
    prog = [
        SET(1 << cs), PULL(), SETP(cs, 0), LOOP(8),
        OUT(mosi, msb_first=True, side=(sck, 0)),   # 4
        WAIT(3),                                    # 5
        IN(UI(1), msb_first=True, side=(sck, 1)),   # 6: read MISO + SCK high
        DJNZ(4, side=(sck, 1)),                     # 7
        SETP(sck, 0), SETP(cs, 1), PUSH(), JMP(1),
    ]
    await host.load_and_run(prog)
    device = cocotb.start_soon(spi_device_duplex(dut, host, [0x6B]))
    await host.send_byte(0x9D)
    for _ in range(20):
        if (await host.read(ADDR_STATUS)) & 0x2:
            break
    reply = await host.read(ADDR_RX)
    sent = await device
    assert sent == [0x9D] and reply == 0x6B, f"sent {sent}, reply 0x{reply:02X}"


@cocotb.test()
async def test_cap_mark_timeline(dut):
    """Batch A: the program starts capture (mask = ui_in[0] only), writes MARK
    bookmarks around two WAITPINs, and stops capture. The host gets one timeline
    mixing line changes (kind 0) and bookmarks (kind 1), in time order.
    A change on a uio line (not in the mask) creates no entry."""
    host = await start(dut)
    host._set(0, 1)
    prog = [
        CAP_START(0x01),        # 0
        MARK(0x11),             # 1
        WAITPIN(UI(0), 0),      # 2
        MARK(0x22),             # 3
        WAITPIN(UI(0), 1),      # 4
        MARK(0x33),             # 5
        CAP_STOP(),             # 6
        HALT(),                 # 7
    ]
    await host.load_and_run(prog)
    await ClockCycles(dut.clk, 50)
    dut.uio_in.value = 0x04                 # not in the mask: ignored
    await ClockCycles(dut.clk, 50)
    host._set(0, 0)
    await ClockCycles(dut.clk, 200)
    host._set(0, 1)
    await ClockCycles(dut.clk, 200)
    entries = []
    while True:
        info = await host.read(ADDR_CAP_INFO)
        if info & 0x3F == 0:
            break
        t = await host.read(ADDR_CAP_TIME)
        entries.append(((info >> 7) & 1, info >> 8, t))
    dut._log.info("timeline (kind, value, time): " + str([(k, hex(v), t) for k, v, t in entries]))
    kinds_vals = [(k, v & 0x01 if k == 0 else v) for k, v, _ in entries]
    assert kinds_vals == [(0, 1), (1, 0x11), (0, 0), (1, 0x22), (0, 1), (1, 0x33)], kinds_vals
    times = [t for _, _, t in entries]
    assert times == sorted(times)
    assert times[2] - times[0] >= 95 and times[4] - times[2] >= 195


@cocotb.test()
async def test_waitpin_timeout(dut):
    """Batch A: TIMEOUT = 100 ticks. A WAITPIN for a pin that never changes gives
    up, JCOND on input 7 takes the error path, and STATUS bit 6 is set. When the
    pin does arrive in time, the normal path runs."""
    host = await start(dut)
    prog = [
        WAITPIN(UI(1), 1),          # 0: wait for ui_in[1] high
        JCOND(4, TIMED_OUT, 1),     # 1: timed out? -> 4
        SETP(0, 1),                 # 2: normal path: pin 0 high
        HALT(),                     # 3
        SETP(0, 0),                 # 4: error path: pin 0 low
        HALT(),                     # 5
    ]
    await host.select()
    await host.write(ADDR_TIMEOUT, 100)
    await host.deselect()
    await host.load_and_run(prog)
    await ClockCycles(dut.clk, 200)
    assert tx(dut) == 0, "error path taken after the timeout"
    assert (await host.read(ADDR_STATUS) >> 6) & 1 == 1, "STATUS timeout flag"
    # Pin arrives in time: normal path, flag cleared by the CONTROL write in load_and_run
    host._set(1, 1)
    await host.load_and_run(prog)
    await ClockCycles(dut.clk, 50)
    assert tx(dut) == 1, "normal path"
    assert (await host.read(ADDR_STATUS) >> 6) & 1 == 0


@cocotb.test()
async def test_branch_on_data_and_debug_readback(dut):
    """Batch A: JCOND on input 15 (OSR bit 0) branches on the data byte the host
    sent; debug registers show OSR, ISR and the loop counter."""
    host = await start(dut)
    prog = [
        LOOP(5),                    # 0
        PULL(),                     # 1
        JCOND(5, OSR_BIT0, 1),      # 2: data bit 0 == 1 -> 5
        SETP(0, 0),                 # 3
        HALT(),                     # 4
        SETP(0, 1),                 # 5
        HALT(),                     # 6
    ]
    for byte, expect in ((0x81, 1), (0x80, 0)):
        await host.load_and_run(prog)
        await host.send_byte(byte)
        await ClockCycles(dut.clk, 20)
        assert tx(dut) == expect, f"byte 0x{byte:02X}: pin {tx(dut)}, expected {expect}"
        assert (await host.read(ADDR_DBG0)) >> 8 == byte, "DBG0 shows OSR"
        assert (await host.read(ADDR_DBG1)) & 0xFF == 5, "DBG1 shows the loop counter"


@cocotb.test()
async def test_status_capture_overflow(dut):
    """Batch A: STATUS bit 7 shows a capture overflow, so one STATUS read tells
    the host about every error (TX/RX overflow, write dropped, timeout, capture)."""
    host = await start(dut)
    assert (await host.read(ADDR_STATUS) >> 7) & 1 == 0
    await host.select()
    await host.write(ADDR_CAPTURE, 1)
    await host.deselect()
    for n in range(CAPTURE_DEPTH + 2):          # more changes than the buffer holds
        host._set(0, n & 1 ^ 1)
        await ClockCycles(dut.clk, 6)
    assert (await host.read(ADDR_STATUS) >> 7) & 1 == 1, "capture overflow in STATUS"



# ---------------------------------------------------------------- Batch B
async def sck_rises(dut, rises, cycles, sck=2):
    """Record the cycle number of every rising edge on uo_out[sck]."""
    prev = (int(dut.uo_out.value) >> sck) & 1
    for n in range(cycles):
        await ClockCycles(dut.clk, 1)
        now = (int(dut.uo_out.value) >> sck) & 1
        if now and not prev:
            rises.append(n)
        prev = now


async def write_regs(host, *pairs):
    await host.select()
    for addr, value in pairs:
        await host.write(addr, value)
    await host.deselect()


async def load_stopped(host, program, divider=0):
    """Load a program but leave the engine stopped (PC = 0)."""
    await host.select()
    await host.write(ADDR_CONTROL, 0)
    for n, word in enumerate(program):
        await host.write(n, word)
    await host.write(ADDR_DIVIDER, divider)
    await host.deselect()


@cocotb.test()
async def test_autopull_wrap_spi_stream(dut):
    """Batch B: auto-pull + wrap. A 2-line loop (OUT, SETP) streams 3 bytes with
    no PULL, no JMP and NO gap between bytes: all 24 SCK rises are evenly spaced."""
    host = await start(dut)
    mosi, sck, cs = 1, 2, 3
    prog = [
        SET(0),                                     # 0: CS low, SCK low
        OUT(mosi, msb_first=True, side=(sck, 0)),   # 1: data bit, SCK low (auto-pull)
        SETP(sck, 1),                               # 2: SCK high; wrap -> 1
    ]
    await write_regs(host, (ADDR_AUTO, auto_config(autopull=True, wrap=(1, 2))))
    await host.load_and_run(prog, divider=7)        # 8 clk per tick, 16 per bit
    rises = []
    w = cocotb.start_soon(sck_rises(dut, rises, 1200))
    device = cocotb.start_soon(spi_device(dut, 3))
    await host.mailbox_burst(bytes([0xA5, 0x3C, 0x96]))
    got = await device
    await w
    gaps = [b - a for a, b in zip(rises[:24], rises[1:24])]
    dut._log.info(f"auto-pull stream: got {[hex(g) for g in got]}, gaps {sorted(set(gaps))}")
    assert got == [0xA5, 0x3C, 0x96]
    assert gaps == [16] * 23, f"expected a constant 16-cycle bit period, got {gaps}"


@cocotb.test()
async def test_autopush_full_duplex(dut):
    """Batch B: auto-pull + auto-push + wrap. Full-duplex SPI in a 2-line loop
    (OUT, IN with side-set): 2 ticks per bit, bytes in and out with no PULL/PUSH."""
    host = await start(dut)
    mosi, sck, cs, miso = 1, 2, 3, 1
    prog = [
        SET(0),                                           # 0: CS low, SCK low
        OUT(mosi, msb_first=True, side=(sck, 0)),         # 1: data out, SCK low
        IN(UI(miso), msb_first=True, side=(sck, 1)),      # 2: data in, SCK high; wrap -> 1
    ]
    replies = [0x5A, 0xC3]
    stream = [(b >> (7 - i)) & 1 for b in replies for i in range(8)]
    sent = []

    async def device():
        # SPI mode 0 device holding CS low for several bytes: MISO changes on
        # SCK falling edges, MOSI is sampled on rising edges.
        idx, value, bits = 0, 0, 0
        host._set(miso, stream[0])
        while (int(dut.uo_out.value) >> cs) & 1 or (int(dut.uo_out.value) >> sck) & 1:
            await ClockCycles(dut.clk, 1)            # wait until SET(0) has run
        prev = 0
        while len(sent) < len(replies):
            await ClockCycles(dut.clk, 1)
            pins = int(dut.uo_out.value)
            now = (pins >> sck) & 1
            if now and not prev:
                value, bits = (value << 1) | ((pins >> mosi) & 1), bits + 1
                if bits == 8:
                    sent.append(value)
                    value, bits = 0, 0
            if prev and not now:
                idx += 1
                host._set(miso, stream[idx] if idx < len(stream) else 1)
            prev = now

    await write_regs(host, (ADDR_AUTO, auto_config(autopull=True, autopush=True, wrap=(1, 2))))
    await host.load_and_run(prog, divider=3)
    d = cocotb.start_soon(device())
    await host.mailbox_burst(bytes([0x81, 0x7E]))
    await d
    await ClockCycles(dut.clk, 50)
    got = await host.rx_burst(2)
    dut._log.info(f"full duplex: sent {[hex(x) for x in sent]}, received {[hex(x) for x in got]}")
    assert sent == [0x81, 0x7E]
    assert got == replies


@cocotb.test()
async def test_single_step(dut):
    """Batch B: with the engine stopped, each STEP write runs exactly one
    instruction: the pin and the PC change one line at a time."""
    host = await start(dut)
    await load_stopped(host, [SETP(0, 0), SETP(0, 1), SETP(0, 0), HALT()], divider=5)
    for expect_pin, expect_pc in ((0, 1), (1, 2), (0, 3)):
        await write_regs(host, (ADDR_STEP, 1))
        await ClockCycles(dut.clk, 20)
        st = await host.read(ADDR_STATUS)
        dut._log.info(f"after STEP: pin {tx(dut)}, PC {(st >> 8) & 0x3F}, run {(st >> 2) & 1}")
        assert tx(dut) == expect_pin and (st >> 8) & 0x3F == expect_pc and (st >> 2) & 1 == 0


@cocotb.test()
async def test_breakpoint_resume(dut):
    """Batch B: BREAK at line 2 stops the program before that line, every loop
    round (STATUS halted bit 14, PC = 2). RESUME continues from there.
    With the breakpoint off, RESUME runs to the end."""
    host = await start(dut)
    prog = [LOOP(3), SETP(0, 0), SETP(0, 1), DJNZ(1), HALT()]
    await write_regs(host, (ADDR_BREAK, BREAK_AT(2)))
    await host.load_and_run(prog)
    for rounds_left in (3, 2):
        await ClockCycles(dut.clk, 30)
        st = await host.read(ADDR_STATUS)
        loop = (await host.read(ADDR_DBG1)) & 0xFF
        dut._log.info(f"halted: STATUS 0x{st:04X}, PC {(st >> 8) & 0x3F}, loop {loop}, pin {tx(dut)}")
        assert (st >> 14) & 1 == 1 and (st >> 8) & 0x3F == 2 and (st >> 2) & 1 == 0
        assert tx(dut) == 0 and loop == rounds_left
        await write_regs(host, (ADDR_RESUME, 1))
    await ClockCycles(dut.clk, 30)
    await write_regs(host, (ADDR_BREAK, 0), (ADDR_RESUME, 1))
    await ClockCycles(dut.clk, 30)
    st = await host.read(ADDR_STATUS)
    assert (st >> 14) & 1 == 0 and (st >> 8) & 0x3F == 4 and tx(dut) == 1, f"STATUS 0x{st:04X}"


@cocotb.test()
async def test_wait_and_shift_spi_target(dut):
    """Batch B: the chip as an SPI TARGET. WAITPIN with an IN action samples MOSI
    on the SCK rising edge itself; auto-push + wrap make the loop 2 lines.
    An external controller sends 2 bytes; the host reads them back."""
    host = await start(dut)
    MOSI_IN, SCK_IN, CS_IN = 1, 2, 3          # ui_in pins driven by the controller
    host._set(CS_IN, 1)
    host._set(SCK_IN, 0)
    prog = [
        WAITPIN(UI(CS_IN), 0),                                        # 0: selected
        WAITPIN(UI(SCK_IN), 1, action="in", data=UI(MOSI_IN), msb_first=True),  # 1
        WAITPIN(UI(SCK_IN), 0),                                       # 2: wrap -> 1
    ]
    await write_regs(host, (ADDR_AUTO, auto_config(autopush=True, wrap=(1, 2))))
    await host.load_and_run(prog)
    await ClockCycles(dut.clk, 10)
    host._set(CS_IN, 0)
    half = 8                                   # 16 clk per bit (~4 MHz SCK at 66.7 MHz)
    for byte in (0xC3, 0x5A):
        for i in range(7, -1, -1):
            host._set(MOSI_IN, (byte >> i) & 1)
            await ClockCycles(dut.clk, half)
            host._set(SCK_IN, 1)
            await ClockCycles(dut.clk, half)
            host._set(SCK_IN, 0)
    await ClockCycles(dut.clk, 20)
    host._set(CS_IN, 1)
    got = await host.rx_burst(2)
    dut._log.info(f"SPI target received {[hex(g) for g in got]}")
    assert got == [0xC3, 0x5A]
