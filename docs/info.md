<!---
Project datasheet. Updated as the design evolves.
-->

## How it works

A small programmable protocol engine. A program counter (PC) steps through a list of 16-bit
instructions in program memory (32 lines); a decoder executes each one. Every instruction takes an exact
number of ticks, and a programmable clock divider sets the tick length, so pin timing is cycle-exact.

Instructions: `SET`/`SETP` (drive pins), `WAIT n`, `JMP`, `LOOP`/`DJNZ` (loops), `PULL` (take a byte from
the host mailbox into a shift register), `OUT` (shift the next bit onto a pin, optionally toggling a
second pin such as a clock in the same tick). UART and SPI are just different programs. See `docs/isa.md`.

A host loads programs and sends data bytes over a 3-wire serial port on `ui_in[7:5]` (cs_n, sck, mosi).

## How to test

1. Apply a 50 MHz clock and reset the chip (`rst_n` low, then high).
2. From the host, pull `ui_in[7]` low and clock in 24-bit frames (8-bit address + 16-bit data, MSB first)
   on `ui_in[6]` (clock) and `ui_in[5]` (data): CONTROL = 0, the program lines, DIVIDER = 0, CONTROL = 1.
   Release `ui_in[7]`.
3. Load the UART program from `test/isa.py` (`uart_tx_mailbox_program`), then write bytes to the MAILBOX
   (address 0x82): a UART receiver at 115200 baud, 8N1, on `uo_out[0]` receives them.

## External hardware

None for the current version. The final design will use Pmods for protocol peripherals.
