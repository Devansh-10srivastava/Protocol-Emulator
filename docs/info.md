<!---
Project datasheet. Updated as the design evolves.
-->

## How it works

A small programmable protocol engine. A program counter (PC) steps through a list of 16-bit
instructions; a decoder executes each one; a wait counter makes exact delays. Every instruction
takes exactly one clock cycle (`WAIT n` takes 1 + n), so pin timing is cycle-exact.

Layer 1 (current): the program is hard-coded and sends the letter `A` (0x41) over UART on
`uo_out[0]` at 434 clock cycles per bit (115200 baud at 50 MHz), then repeats. Instructions:
`SET` (drive all output pins), `WAIT n`, `JMP`, `HALT`. See `docs/isa.md`.

Next layers make the program loadable by a host, so UART, SPI, I2C and other protocols run as firmware.

## How to test

1. Apply a 50 MHz clock on `clk`.
2. Hold `rst_n` low for a few cycles, then release it.
3. Connect a UART receiver (115200 baud, 8N1) to `uo_out[0]`: it receives `A` repeatedly.

## External hardware

None for the current version. The final design will use Pmods for protocol peripherals.
