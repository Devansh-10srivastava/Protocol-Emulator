<!---
Project datasheet. Updated as the design evolves.
-->

## How it works

A small programmable protocol engine. A program counter (PC) steps through a list of 16-bit
instructions held in program memory; a decoder executes each one; a wait counter makes exact delays.
Every instruction takes exactly one tick (`WAIT n` takes 1 + n), and a programmable clock divider sets
the tick length, so pin timing is cycle-exact.

A host loads the program and settings over a 3-wire serial port on `ui_in[7:5]` (cs_n, sck, mosi),
then starts the engine. Instructions so far: `SET` (drive all output pins), `WAIT n`, `JMP`, `HALT`.
See `docs/isa.md` for the instruction set and the loader protocol.

## How to test

1. Apply a 50 MHz clock and reset the chip (`rst_n` low, then high).
2. From the host, pull `ui_in[7]` low and clock in 24-bit frames (address + data, MSB first) on
   `ui_in[6]` (clock) and `ui_in[5]` (data): the program lines, then divider = 0, then control = 1.
   Release `ui_in[7]`.
3. With the example UART program from `test/isa.py`, a UART receiver (115200 baud, 8N1) on
   `uo_out[0]` receives the loaded byte repeatedly.

## External hardware

None for the current version. The final design will use Pmods for protocol peripherals.
