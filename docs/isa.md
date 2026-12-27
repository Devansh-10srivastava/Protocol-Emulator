# Instruction set and host interface (Layer 6 + headroom + FIFOs + Batch A + Batch B)

## Instructions
16-bit instructions: `[15:12]` opcode, `[11:0]` argument.
Every instruction takes exactly 1 tick, except `WAIT n` (1 + n ticks), `PULL` (stalls while the mailbox is empty)
and `WAITPIN` (stalls until the pin has the requested level).
One tick = `divider + 1` clock cycles.

| Op | Name | Argument | Action | Ticks |
|---|---|---|---|---|
| 0x0 | HALT | — | Stay on this line | forever |
| 0x1 | SET | `[7:0]` value | Drive all 8 output pins | 1 |
| 0x2 | WAIT | `[11:0]` n | Hold n extra ticks (PC frozen) | 1 + n |
| 0x3 | JMP | `[5:0]` addr | Go to line addr | 1 |
| 0x4 | SETP | `[3:0]` pin, `[4]` value | Drive one pin, others unchanged | 1 |
| 0x5 | LOOP | `[7:0]` n | Loop counter = n (0 = 256) | 1 |
| 0x6 | DJNZ | `[5:0]` addr, `[6]` side_en, `[10:7]` side_pin, `[11]` side_val | Counter − 1; jump to addr if result ≠ 0. Optional side-set in the same tick | 1 |
| 0x7 | PULL | — | Shift register (OSR) = next byte from the 4-byte TX FIFO; stall until one is there | 1 (+ stall) |
| 0x8 | OUT | `[3:0]` pin, `[7:4]` side_pin, `[8]` side_en, `[9]` side_val, `[10]` msb_first | pin = next OSR bit, shift OSR. If side_en, side_pin = side_val in the same tick | 1 |
| 0x9 | IN | `[3:0]` input, `[4]` msb_first, `[5]` side_en, `[9:6]` side_pin, `[10]` side_val | Shift one input bit into the input shift register (ISR). Optional side-set in the same tick | 1 |
| 0xA | PUSH | — | ISR → 4-byte RX FIFO for the host. Never stalls; if the FIFO is full the byte is dropped and RX overflow is set | 1 |
| 0xB | WAITPIN | `[3:0]` input, `[4]` level, `[6:5]` action (01 IN, 10 OUT), `[10:7]` data input/pin, `[11]` msb_first | Stall until input == level. With an action, the same tick also does an IN (from input `[10:7]`) or an OUT (to pin `[10:7]`): wait-and-shift. If TIMEOUT ≠ 0, give up after TIMEOUT ticks: continue to the next line with input 7 = 1 and STATUS bit 6 set (no shift) | 1 (+ stall) |
| 0xC | JCOND | `[5:0]` addr, `[9:6]` input, `[10]` level | Go to addr if input == level, else next line | 1 |
| 0xD | CAP | `[11:10]` op, `[7:0]` value | op 01 = start capture (clears the buffer; value = line mask, 0 = all 8); op 00 = stop (keeps the buffer); op 10 = MARK (stores a bookmark entry with this value) | 1 |

Side-set (OUT, DJNZ, IN) is applied after the instruction's own pin, so it wins if both name the same pin.
With side-set on DJNZ, a send loop is `OUT` (data, clock low) + `DJNZ` (clock high): 2 ticks per bit.

### Output pin index (SET is uo_out only; SETP, OUT, side-set use this index)
| Index | Pin | Type | Value 0 | Value 1 |
|---|---|---|---|---|
| 0–7 | `uo_out[0..7]` | push-pull | drive low | drive high |
| 8–14 | `uio[0..6]` | open-drain | pull low | release (external pull-up → 1) |
| 15 | — | none | — | — |

Open-drain pins are also inputs with the same index, so a program can release a pin and read who is pulling it
(I2C ACK, clock stretching).

### Input index (IN, WAITPIN, JCOND)
| Index | Source |
|---|---|
| 0–4 | `ui_in[0..4]` |
| 5 | TX FIFO has data (host has queued at least one byte) |
| 6 | RX FIFO full (a PUSH now would drop the byte; `WAITPIN 6, 0` waits for room) |
| 7 | last WAITPIN timed out (cleared when a WAITPIN completes normally) |
| 8–14 | `uio[0..6]` |
| 15 | OSR bit 0 — branch on the data byte (`JCOND` on input 15) |

Pin inputs pass through 2-flop synchronizers: the engine sees them 2 clock cycles late (a fixed, known delay).

### Example: UART TX, any byte from the host (10 lines, 434 ticks per bit)
```
0: PULL              ; wait for a byte
1: SETP 0, 0         ; start bit
2: WAIT 431
3: LOOP 8
4: OUT  0            ; next bit, LSB first
5: WAIT 431
6: DJNZ 4
7: SETP 0, 1         ; stop bit
8: WAIT 432
9: JMP  0
```

### Example: UART RX (9 lines)
`WAITPIN` finds the start bit, `WAIT` moves to the middle of bit 0, then `IN` samples each bit; `PUSH` hands the
byte to the host. See `uart_rx_program()` in `test/isa.py`.

### Example: SPI mode 0 controller, MSB first (12 lines; 14 lines full duplex)
`OUT` puts the data bit on MOSI and drives SCK low in the same tick (side-set); `SETP` raises SCK half a period later.
See `spi_tx_program()` in `test/isa.py`.

### Example: I2C controller write (31 lines)
Open-drain SDA = `uio[0]` (index 8), SCL = `uio[1]` (index 9). START, address + data bytes MSB first, ACK bit read
after each byte, `JCOND` on TX-full to continue while the host queues bytes, then `PUSH` of the ACK bits and STOP.
`WAITPIN` on SCL after releasing it supports clock stretching. See `i2c_write_program()` in `test/isa.py`.

## Host port (SPI-style)
| Pin | Signal |
|---|---|
| `ui_in[7]` | `load_cs_n` — low while the host sends frames |
| `ui_in[6]` | `load_sck` — rising edge; each half-period ≥ 6 clk cycles |
| `ui_in[5]` | `load_mosi` — host → chip, MSB first |
| `uio[7]` | `load_miso` — chip → host, MSB first (always an output) |

Frame = 24 bits: 8-bit address + 16 data bits. Several frames per select.

Burst transfers (Batch A) send the address once and then repeat until `load_cs_n` goes high:

| Address | Burst | Bits per item |
|---|---|---|
| 0x40 + n | Program lines n, n+1, … (auto-increment) | 16 per line |
| 0x86 | Bytes into the TX FIFO (same as MAILBOX) | 8 per byte |
| 0xD1 (read) | Bytes from the RX FIFO (each one is removed after it is read) | 8 per byte |

A mailbox byte costs 8 bits in a burst instead of 24 in a frame (3× the host throughput).
Write frame (address < 0xC0): the host sends the data. Read frame (address ≥ 0xC0): the host sends zeros and
samples MISO just before each of the last 16 SCK rising edges.
The engine keeps running while the host talks to it.

| Address | Register |
|---|---|
| 0x00–0x3F | Program memory, lines 0–63 (writes ignored while running) |
| 0x80 | CONTROL: bit 0 = run. Any write restarts at line 0 and clears both FIFOs and the error flags |
| 0x81 | DIVIDER: one tick every (value + 1) clocks |
| 0x82 | MAILBOX: `[7:0]` = byte into the 4-byte TX FIFO (for `PULL`) |
| 0x85 | TIMEOUT: `[11:0]` the most ticks a WAITPIN waits (0 = wait forever) |
| 0x87 | STEP: while stopped, run exactly one tick from the current PC (no reset) |
| 0x88 | BREAK: `[5:0]` line, `[6]` enable. The engine stops BEFORE executing that line (STATUS bit 14) |
| 0x89 | RESUME: while stopped, continue from the current PC; the breakpoint is skipped once |
| 0x8A | AUTO: `[0]` auto-pull, `[1]` auto-push, `[2]` wrap enable, `[8:3]` wrap bottom, `[14:9]` wrap top |
| 0xC0 (read) | STATUS: `[0]` TX FIFO full, `[1]` RX data available, `[2]` run, `[3]` RX overflow, `[4]` TX overflow, `[5]` program write dropped (written while running), `[6]` WAITPIN timed out, `[7]` capture overflow, `[13:8]` PC, `[14]` halted at breakpoint |
| 0xC1 (read) | RX: `[7:0]` oldest received byte; reading removes it from the RX FIFO |
| 0xC4 (read) | LEVELS: `[2:0]` bytes in TX FIFO, `[6:4]` bytes in RX FIFO |
| 0xC5 (read) | DBG0: `[15:8]` OSR, `[7:0]` ISR |
| 0xC6 (read) | DBG1: `[7:0]` loop counter, `[10:8]` ISR bit count, `[15:12]` OSR bits left |
| 0xC7 (read) | DBG2: `[11:0]` wait counter |
| 0xC8 (read) | DBG3: divider counter |

| 0x83 | CAPTURE: `[0]` enable, `[15:8]` line mask (0 = all 8). Every write clears the capture buffer, overflow and timestamp |
| 0x84 | CAP_DIV: capture timestamp counts once every (value + 1) clocks |
| 0xC2 (read) | CAP_INFO: `[5:0]` entries stored (0–32), `[6]` overflow, `[7]` kind of the oldest entry (0 = lines, 1 = MARK), `[15:8]` value of the oldest entry |
| 0xC3 (read) | CAP_TIME: timestamp of the oldest entry; reading it removes that entry |

Load sequence: select → CONTROL = 0 (stop) → program lines → DIVIDER → CONTROL = 1 → deselect.
Send data: write up to 4 bytes to MAILBOX; before more, check STATUS TX full = 0. Receive data: read STATUS until RX data available = 1, then read RX (up to 4 bytes are buffered). Error flags (overflows, dropped program write, WAITPIN timeout) stay set until the next CONTROL write. Capture overflow clears on the next CAPTURE write or CAP start.

After reset: program memory = all HALT, run = 0, outputs idle high.

## Timestamped capture (Layer 6)
A small logic analyzer that runs alongside the engine. It watches 8 lines — `ui_in[0]` (bit 0) and `uio[0..6]`
(bits 1–7) — and every time any of them changes, stores the new 8-bit value and a 16-bit timestamp in an
32-entry buffer. The first entry after enabling is the starting value at time 0. When the buffer is full, further
changes are dropped and overflow is set. Timestamps wrap at 65,536.

Because the engine drives the same pins it watches, the chip can run a protocol and record the bus at the same time,
including the other device's responses (I2C ACK, clock stretching), to the clock cycle.

### Program-controlled capture (Batch A)
The program can start and stop the capture itself (`CAP` instruction), so the recording covers exactly the
transaction of interest. The start mask selects which lines create entries (each entry still stores all 8 lines).
`MARK v` writes a bookmark (kind = 1, value = v) into the same timeline, e.g. "address phase done". If a MARK and a
line change happen in the same cycle, the MARK is stored first and the change one cycle later.

## Streaming and debug (Batch B)
- **Auto-pull**: when the OSR has no bits left, `OUT` takes the next TX FIFO byte in the same tick (no `PULL`
  line, no gap between bytes). If the FIFO is empty, `OUT` stalls (its side-set waits too).
- **Auto-push**: the 8th `IN` bit sends the ISR to the RX FIFO in the same tick (no `PUSH` line).
- **Wrap**: after line `top`, the next line is `bottom`, for free. With auto-pull, `OUT` + `SETP` is a complete
  2-line, 2-ticks-per-bit SPI stream; with auto-push, `OUT` + `IN` is full duplex.
- **Wait-and-shift**: `WAITPIN SCK, 1, IN MOSI` samples the data on the clock edge itself: an SPI target in 2 lines.
- **Single-step / breakpoint**: STEP, BREAK and RESUME let the host walk through a program on the real chip;
  program lines can be rewritten while halted. A breakpoint re-arms once the PC leaves its line.
