<!---
Project datasheet. Updated as the design evolves.
-->

## How it works

A small programmable protocol engine. A program counter (PC) steps through a list of 16-bit
instructions in program memory (64 lines); a decoder executes each one. Every instruction takes an exact
number of ticks, and a programmable clock divider sets the tick length, so pin timing is cycle-exact.

Instructions: `SET`/`SETP` (drive pins), `WAIT n`, `JMP`, `LOOP`/`DJNZ` (loops), `PULL` (take a byte from
the host mailbox into a shift register), `OUT` (shift the next bit onto a pin, optionally toggling a
second pin such as a clock in the same tick). UART and SPI are just different programs. See `docs/isa.md`.

Inputs (`IN`, `WAITPIN`, `JCOND`) read `ui_in[4:0]` and `uio[6:0]`; `uio[6:0]` can also be pulled low as
open-drain pins, so UART (TX/RX), SPI (full duplex) and I2C (with ACK and clock stretching) are all just programs.

A timestamped capture unit records every change on `ui_in[0]` and `uio[6:0]` with a cycle-accurate timestamp,
so the chip can also observe a bus, including while it is driving it. The program itself can start/stop the
capture (with a line mask) and drop bookmarks (`MARK`) into the timeline.

Robustness and debug: `WAITPIN` can time out (a dead device does not hang the engine; the program branches to an
error path), all error flags are in one STATUS register, and debug registers read back the shift registers and counters.
Single-step and a breakpoint let the host walk through a program on the real chip. Auto-pull/auto-push and
program wrap stream bytes with no gaps; WAITPIN can shift data on the edge it waits for (SPI target in 2 lines).

A host loads programs, sends and receives data bytes, and reads status and captures over a 4-wire SPI-style port:
`ui_in[7:5]` (cs_n, sck, mosi) and `uio[7]` (miso). Burst transfers load a whole program, or stream data bytes,
after a single address (8 bits per data byte). Target clock: 60 MHz (16.67 ns).

## How to test

1. Apply a 50 MHz clock and reset the chip (`rst_n` low, then high).
2. From the host, pull `ui_in[7]` low and clock in 24-bit frames (8-bit address + 16-bit data, MSB first)
   on `ui_in[6]` (clock) and `ui_in[5]` (data): CONTROL = 0, the program lines, DIVIDER = 0, CONTROL = 1.
   Release `ui_in[7]`.
3. Load the UART program from `test/isa.py` (`uart_tx_mailbox_program`), then write bytes to the MAILBOX
   (address 0x82): a UART receiver at 115200 baud, 8N1, on `uo_out[0]` receives them.

## External hardware

None for the current version. The final design will use Pmods for protocol peripherals.
