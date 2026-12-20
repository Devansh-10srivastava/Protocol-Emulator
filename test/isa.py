# SPDX-License-Identifier: Apache-2.0
#
# Instruction encoders and example programs for the protocol engine.
# This is the seed of the assembler: each function returns one 16-bit line.

HALT_OP, SET_OP, WAIT_OP, JMP_OP = 0x0, 0x1, 0x2, 0x3

ADDR_CONTROL = 0x80
ADDR_DIVIDER = 0x81
PROGRAM_LINES = 32


def HALT():
    return HALT_OP << 12


def SET(value):
    assert 0 <= value <= 0xFF
    return (SET_OP << 12) | value


def WAIT(n):
    assert 0 <= n <= 0xFFF
    return (WAIT_OP << 12) | n


def JMP(addr):
    assert 0 <= addr < PROGRAM_LINES
    return (JMP_OP << 12) | addr


def uart_tx_program(byte, bit_ticks=434, idle_ticks=1000, pin_mask=0x01):
    """Send `byte` over UART (8N1) on the pin in pin_mask, then repeat.

    Each bit = SET (1 tick) + WAIT (bit_ticks - 2) (1 + n ticks) = bit_ticks.
    """
    w = bit_ticks - 2
    prog = [SET(pin_mask), WAIT(idle_ticks)]          # line 0, 1: idle high
    prog += [SET(0), WAIT(w)]                          # start bit
    for i in range(8):                                 # data, LSB first
        prog += [SET(pin_mask if (byte >> i) & 1 else 0), WAIT(w)]
    prog += [SET(pin_mask), WAIT(w)]                   # stop bit
    prog += [JMP(1)]                                   # repeat from idle
    assert len(prog) <= PROGRAM_LINES
    return prog
