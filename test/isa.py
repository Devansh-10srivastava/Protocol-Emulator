# SPDX-License-Identifier: Apache-2.0
#
# Instruction encoders and example programs for the protocol engine.
# Each function returns one 16-bit program line (the seed of the assembler).

OP = dict(HALT=0x0, SET=0x1, WAIT=0x2, JMP=0x3, SETP=0x4,
          LOOP=0x5, DJNZ=0x6, PULL=0x7, OUT=0x8,
          IN=0x9, PUSH=0xA, WAITPIN=0xB, JCOND=0xC, CAP=0xD)

ADDR_CONTROL = 0x80
ADDR_DIVIDER = 0x81
ADDR_MAILBOX = 0x82
ADDR_CAPTURE = 0x83    # write: [0] enable; every write clears the capture buffer
ADDR_CAP_DIV = 0x84    # write: timestamp counts once every (value + 1) clocks
ADDR_CAP_INFO = 0xC2   # read: [5:0] entries (0-32), [6] overflow, [15:8] oldest value
ADDR_CAP_TIME = 0xC3   # read: oldest timestamp, and remove that entry
ADDR_STATUS = 0xC0     # read: [0] TX FIFO full, [1] RX data available, [2] run, [3] RX overflow,
                       #       [4] TX overflow, [5] program write dropped, [13:8] PC
ADDR_RX = 0xC1         # read: [7:0] oldest received byte (removes it from the RX FIFO)
ADDR_LEVELS = 0xC4     # read: [2:0] bytes in TX FIFO, [6:4] bytes in RX FIFO
FIFO_DEPTH = 4
ADDR_TIMEOUT = 0x85    # write: [11:0] max ticks a WAITPIN waits (0 = forever)
ADDR_DBG0 = 0xC5       # read: [15:8] OSR, [7:0] ISR
ADDR_DBG1 = 0xC6       # read: [7:0] loop counter
ADDR_DBG2 = 0xC7       # read: [11:0] wait counter
ADDR_DBG3 = 0xC8       # read: divider counter
ADDR_STEP = 0x87       # write (while stopped): run exactly one tick
ADDR_BREAK = 0x88      # write: [5:0] line, [6] enable
ADDR_RESUME = 0x89     # write (while stopped): continue from the current PC
ADDR_AUTO = 0x8A       # write: [0] auto-pull, [1] auto-push, [2] wrap, [8:3] bottom, [14:9] top
# Burst addresses (loader)
ADDR_PROG_BURST = 0x40 # + start line: 16 bits per line, auto-increment
ADDR_MBOX_BURST = 0x86 # 8 bits per byte into the TX FIFO
ADDR_RX_BURST = 0xD1   # chip sends 8 bits per RX byte
PROGRAM_LINES = 64

# Input indexes for IN / WAITPIN / JCOND
def UI(n):             # ui_in[0..4]
    assert 0 <= n <= 4
    return n
TX_READY = 5           # TX FIFO has at least one byte from the host
RX_FULL = 6            # RX FIFO is full (a PUSH now would drop the byte)
TIMED_OUT = 7          # the last WAITPIN gave up after TIMEOUT ticks
OSR_BIT0 = 15          # bit 0 of the output shift register (branch on data)
def UIO(n):            # uio[0..6] (same index for input and open-drain output)
    assert 0 <= n <= 6
    return 8 + n


def _enc(op, arg=0):
    assert 0 <= arg <= 0xFFF
    return (OP[op] << 12) | arg


def HALT():
    return _enc("HALT")


def SET(value):
    """Drive all 8 output pins to `value`."""
    assert 0 <= value <= 0xFF
    return _enc("SET", value)


def WAIT(n):
    """Hold for n extra ticks (instruction takes 1 + n ticks)."""
    return _enc("WAIT", n)


def JMP(addr):
    assert 0 <= addr < PROGRAM_LINES
    return _enc("JMP", addr)


def SETP(pin, value):
    """Drive one pin, leave the others unchanged.
    pin 0-7 = uo_out (push-pull); pin 8-14 = uio[0..6] open-drain (0 = pull low, 1 = release)."""
    assert 0 <= pin <= 15 and value in (0, 1)
    return _enc("SETP", (value << 4) | pin)


def LOOP(n):
    """Loop counter = n (1..255; 0 means 256 rounds)."""
    assert 0 <= n <= 0xFF
    return _enc("LOOP", n)


def _side(side, en_bit, pin_lsb, val_bit):
    if side is None:
        return 0
    pin, val = side
    assert 0 <= pin <= 15 and val in (0, 1)
    return (1 << en_bit) | (pin << pin_lsb) | (val << val_bit)


def DJNZ(addr, side=None):
    """Counter - 1; jump to addr if the result is not zero.
    side=(pin, value) also drives a pin in the same tick."""
    assert 0 <= addr < PROGRAM_LINES
    return _enc("DJNZ", addr | _side(side, 6, 7, 11))


def PULL():
    """Take the next byte from the host mailbox into the shift register (stall until one arrives)."""
    return _enc("PULL")


def OUT(pin, msb_first=False, side=None):
    """Put the next shift-register bit on `pin` and shift.
    side=(side_pin, side_value) also drives a second pin in the same tick."""
    assert 0 <= pin <= 15
    arg = pin
    if side is not None:
        side_pin, side_val = side
        assert 0 <= side_pin <= 15 and side_val in (0, 1)
        arg |= (side_pin << 4) | (1 << 8) | (side_val << 9)
    if msb_first:
        arg |= 1 << 10
    return _enc("OUT", arg)


def IN(src, msb_first=False, side=None):
    """Shift one input bit into the input shift register (ISR).
    side=(pin, value) also drives a pin in the same tick."""
    assert 0 <= src <= 15
    return _enc("IN", ((1 if msb_first else 0) << 4) | src | _side(side, 5, 6, 10))


def PUSH():
    """RX mailbox = ISR, for the host to read (never stalls)."""
    return _enc("PUSH")


def WAITPIN(src, level, action=None, data=0, msb_first=False):
    """Stall until input `src` == level.
    Batch B wait-and-shift: action="in" also shifts input `data` into the ISR on
    that edge; action="out" also shifts the next OSR bit onto pin `data`."""
    assert 0 <= src <= 15 and level in (0, 1) and 0 <= data <= 15
    act = {None: 0, "in": 1, "out": 2}[action]
    return _enc("WAITPIN", ((1 if msb_first else 0) << 11) | (data << 7) | (act << 5)
                | (level << 4) | src)


def JCOND(addr, src, level):
    """Go to addr if input `src` == level, else continue."""
    assert 0 <= addr < PROGRAM_LINES and 0 <= src <= 15 and level in (0, 1)
    return _enc("JCOND", (level << 10) | (src << 6) | addr)


def auto_config(autopull=False, autopush=False, wrap=None):
    """Value for the AUTO register. wrap=(bottom, top): after line `top` the
    next line is `bottom`, for free (no JMP)."""
    v = (1 if autopull else 0) | ((1 if autopush else 0) << 1)
    if wrap is not None:
        bottom, top = wrap
        assert 0 <= bottom < PROGRAM_LINES and 0 <= top < PROGRAM_LINES
        v |= (1 << 2) | (bottom << 3) | (top << 9)
    return v


def BREAK_AT(line):
    """Value for the BREAK register: stop before executing `line`."""
    assert 0 <= line < PROGRAM_LINES
    return (1 << 6) | line


def CAP_START(mask=0):
    """Start capture (clears the buffer). mask = lines that create entries (0 = all)."""
    assert 0 <= mask <= 0xFF
    return _enc("CAP", (0b01 << 10) | mask)


def CAP_STOP():
    """Stop capture (keeps what was recorded)."""
    return _enc("CAP", 0)


def MARK(value):
    """Store a bookmark (0-255) in the capture timeline."""
    assert 0 <= value <= 0xFF
    return _enc("CAP", (0b10 << 10) | value)


# ------------------------------------------------------------------ programs
def uart_tx_program(byte, bit_ticks=434, idle_ticks=1000, pin_mask=0x01):
    """Layer 1/2 style: one fixed byte, written out with SET + WAIT per bit (23 lines)."""
    w = bit_ticks - 2
    prog = [SET(pin_mask), WAIT(idle_ticks)]
    prog += [SET(0), WAIT(w)]
    for i in range(8):
        prog += [SET(pin_mask if (byte >> i) & 1 else 0), WAIT(w)]
    prog += [SET(pin_mask), WAIT(w)]
    prog += [JMP(1)]
    assert len(prog) <= PROGRAM_LINES
    return prog


def uart_tx_mailbox_program(tx_pin=0, bit_ticks=434):
    """Layer 3: send every byte the host puts in the mailbox, 8N1, LSB first (10 lines).

    Timing per bit is exactly bit_ticks:
      start: SETP(1) + WAIT(bit-3)(bit-2) + LOOP(1)      = bit
      data : OUT(1)  + WAIT(bit-3)(bit-2) + DJNZ(1)      = bit
      stop : SETP(1) + WAIT(bit-2)(bit-1) + JMP + PULL   >= bit
    """
    return [
        PULL(),                       # 0: wait for a byte from the host
        SETP(tx_pin, 0),              # 1: start bit
        WAIT(bit_ticks - 3),          # 2
        LOOP(8),                      # 3
        OUT(tx_pin),                  # 4: data bit, LSB first
        WAIT(bit_ticks - 3),          # 5
        DJNZ(4),                      # 6
        SETP(tx_pin, 1),              # 7: stop bit
        WAIT(bit_ticks - 2),          # 8
        JMP(0),                       # 9
    ]


def spi_tx_program(mosi=1, sck=2, cs=3, half_ticks=4):
    """Layer 3: SPI mode 0 controller, MSB first. One byte per mailbox write (12 lines).
    OUT puts the data bit on MOSI and pulls SCK low in the same tick (side-set);
    SETP raises SCK half a period later, which is when the device samples."""
    return [
        SET(1 << cs),                 # 0: CS high, SCK low, MOSI low
        PULL(),                       # 1: wait for a byte
        SETP(cs, 0),                  # 2: select the device
        LOOP(8),                      # 3
        OUT(mosi, msb_first=True, side=(sck, 0)),   # 4: data out, SCK low
        WAIT(half_ticks - 1),         # 5
        SETP(sck, 1),                 # 6: SCK rising edge
        WAIT(half_ticks - 2),         # 7
        DJNZ(4),                      # 8
        SETP(sck, 0),                 # 9
        SETP(cs, 1),                  # 10: deselect
        JMP(1),                       # 11
    ]


def uart_rx_program(rx=UI(0), bit_ticks=434):
    """Layer 4: receive UART bytes (8N1, LSB first) and push each to the host (9 lines).
    After the start-bit edge, wait 1.5 bits so each IN samples the middle of a bit."""
    first = bit_ticks + bit_ticks // 2       # edge -> middle of data bit 0
    return [
        WAITPIN(rx, 0),               # 0: wait for the start bit's falling edge
        WAIT(first - 3),              # 1: WAITPIN(1) + WAIT(first-2) + LOOP(1) = first
        LOOP(8),                      # 2
        IN(rx),                       # 3: sample, LSB first
        WAIT(bit_ticks - 3),          # 4: IN(1) + WAIT(bit-2) + DJNZ(1) = bit
        DJNZ(3),                      # 5
        PUSH(),                       # 6: byte -> host (we're in the stop bit)
        WAITPIN(rx, 1),               # 7: make sure the line is idle again
        JMP(0),                       # 8
    ]


def spi_xfer_program(mosi=1, sck=2, cs=3, miso=UI(1), half_ticks=4):
    """Layer 4: SPI mode 0 full duplex, MSB first (14 lines).
    Sends each mailbox byte on MOSI and pushes the byte read on MISO to the host."""
    return [
        SET(1 << cs),                 # 0: CS high, SCK low
        PULL(),                       # 1
        SETP(cs, 0),                  # 2
        LOOP(8),                      # 3
        OUT(mosi, msb_first=True, side=(sck, 0)),   # 4: data out, SCK low
        WAIT(half_ticks - 1),         # 5
        SETP(sck, 1),                 # 6: SCK rising edge
        IN(miso, msb_first=True),     # 7: read MISO
        WAIT(half_ticks - 3),         # 8
        DJNZ(4),                      # 9
        SETP(sck, 0),                 # 10
        SETP(cs, 1),                  # 11
        PUSH(),                       # 12: received byte -> host
        JMP(1),                       # 13
    ]


def mirror_program(src=UI(2), pin=0):
    """Layer 4: copy an input pin to an output pin, using JCOND (5 lines)."""
    return [
        JCOND(3, src, 1),             # 0
        SETP(pin, 0),                 # 1
        JMP(0),                       # 2
        SETP(pin, 1),                 # 3
        JMP(0),                       # 4
    ]


def i2c_write_program(sda=UIO(0), scl=UIO(1), half_ticks=20):
    """Layer 5: I2C controller write (31 lines). Open-drain SDA/SCL on uio[0]/uio[1].
    Host puts the address byte, then data bytes, in the mailbox. The program sends
    START, each byte MSB first, reads the ACK bit, keeps going while the host has
    queued another byte (JCOND on TX_READY), then pushes the ACK bits (0 = ACK,
    last byte in bit 0) and sends STOP. WAITPIN on SCL supports clock stretching."""
    h = half_ticks
    return [
        PULL(),                       # 0: address byte
        SETP(sda, 0),                 # 1: START = SDA falls while SCL high
        WAIT(h - 1),                  # 2
        LOOP(8),                      # 3: byte:
        SETP(scl, 0),                 # 4:   SCL low
        OUT(sda, msb_first=True),     # 5:   data changes only while SCL is low
        WAIT(h - 2),                  # 6
        SETP(scl, 1),                 # 7:   release SCL
        WAITPIN(scl, 1),              # 8:   clock stretching: wait until it is really high
        WAIT(h - 2),                  # 9
        DJNZ(4),                      # 10
        SETP(scl, 0),                 # 11: 9th clock (ACK)
        SETP(sda, 1),                 # 12: release SDA: the target pulls it low to ACK
        WAIT(h - 2),                  # 13
        SETP(scl, 1),                 # 14
        WAITPIN(scl, 1),              # 15
        IN(sda, msb_first=True),      # 16: ACK bit (0 = ACK)
        WAIT(h - 3),                  # 17
        JCOND(21, TX_READY, 1),       # 18: another byte queued?
        SETP(scl, 0),                 # 19
        JMP(24),                      # 20: no: finish
        SETP(scl, 0),                 # 21: yes:
        PULL(),                       # 22
        JMP(3),                       # 23
        PUSH(),                       # 24: ACK bits -> host
        SETP(sda, 0),                 # 25: STOP = SDA rises while SCL high
        WAIT(h - 1),                  # 26
        SETP(scl, 1),                 # 27
        WAIT(h - 1),                  # 28
        SETP(sda, 1),                 # 29
        JMP(0),                       # 30
    ]


CAPTURE_DEPTH = 32


def spi_fast_tx_program(mosi=1, sck=2, cs=3):
    """Batch A: SPI mode 0 send at 2 ticks per bit (side-set on DJNZ), 10 lines.
    OUT drives the data bit and SCK low; DJNZ loops and raises SCK in the same tick."""
    return [
        SET(1 << cs),                                   # 0: CS high, SCK low
        PULL(),                                         # 1
        SETP(cs, 0),                                    # 2
        LOOP(8),                                        # 3
        OUT(mosi, msb_first=True, side=(sck, 0)),       # 4: data, SCK low
        DJNZ(4, side=(sck, 1)),                         # 5: SCK high + loop
        SETP(sck, 0),                                   # 6
        SETP(cs, 1),                                    # 7
        JMP(1),                                         # 8
    ]
