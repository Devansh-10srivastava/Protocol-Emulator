# SPDX-License-Identifier: Apache-2.0
#
# Instruction encoders and example programs for the protocol engine.
# Each function returns one 16-bit program line (the seed of the assembler).

OP = dict(HALT=0x0, SET=0x1, WAIT=0x2, JMP=0x3, SETP=0x4,
          LOOP=0x5, DJNZ=0x6, PULL=0x7, OUT=0x8)

ADDR_CONTROL = 0x80
ADDR_DIVIDER = 0x81
ADDR_MAILBOX = 0x82
PROGRAM_LINES = 32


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
    """Drive one pin, leave the others unchanged."""
    assert 0 <= pin <= 7 and value in (0, 1)
    return _enc("SETP", (value << 3) | pin)


def LOOP(n):
    """Loop counter = n (1..255; 0 means 256 rounds)."""
    assert 0 <= n <= 0xFF
    return _enc("LOOP", n)


def DJNZ(addr):
    """Counter - 1; jump to addr if the result is not zero."""
    assert 0 <= addr < PROGRAM_LINES
    return _enc("DJNZ", addr)


def PULL():
    """Take the next byte from the host mailbox into the shift register (stall until one arrives)."""
    return _enc("PULL")


def OUT(pin, msb_first=False, side=None):
    """Put the next shift-register bit on `pin` and shift.
    side=(side_pin, side_value) also drives a second pin in the same tick."""
    arg = pin & 7
    if side is not None:
        side_pin, side_val = side
        arg |= (1 << 3) | ((side_pin & 7) << 4) | ((side_val & 1) << 7)
    if msb_first:
        arg |= 1 << 8
    return _enc("OUT", arg)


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
