# Instruction set and host interface (Layer 6 + headroom + FIFOs)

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
| 0x6 | DJNZ | `[5:0]` addr | Counter − 1; jump to addr if result ≠ 0 | 1 |
| 0x7 | PULL | — | Shift register (OSR) = next byte from the 4-byte TX FIFO; stall until one is there | 1 (+ stall) |
| 0x8 | OUT | `[3:0]` pin, `[7:4]` side_pin, `[8]` side_en, `[9]` side_val, `[10]` msb_first | pin = next OSR bit, shift OSR. If side_en, side_pin = side_val in the same tick | 1 |
| 0x9 | IN | `[3:0]` input, `[4]` msb_first | Shift one input bit into the input shift register (ISR) | 1 |
| 0xA | PUSH | — | ISR → 4-byte RX FIFO for the host. Never stalls; if the FIFO is full the byte is dropped and RX overflow is set | 1 |
| 0xB | WAITPIN | `[3:0]` input, `[4]` level | Stall until input == level | 1 (+ stall) |
| 0xC | JCOND | `[5:0]` addr, `[9:6]` input, `[10]` level | Go to addr if input == level, else next line | 1 |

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
| 7 | constant 0 |
| 8–14 | `uio[0..6]` |
| 15 | constant 0 |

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
Write frame (address < 0xC0): the host sends the data. Read frame (address ≥ 0xC0): the host sends zeros and
samples MISO just before each of the last 16 SCK rising edges.
The engine keeps running while the host talks to it.

| Address | Register |
|---|---|
| 0x00–0x3F | Program memory, lines 0–63 (writes ignored while running) |
| 0x80 | CONTROL: bit 0 = run. Any write restarts at line 0 and clears both FIFOs and the error flags |
| 0x81 | DIVIDER: one tick every (value + 1) clocks |
| 0x82 | MAILBOX: `[7:0]` = byte into the 4-byte TX FIFO (for `PULL`) |
| 0xC0 (read) | STATUS: `[0]` TX FIFO full, `[1]` RX data available, `[2]` run, `[3]` RX overflow, `[4]` TX overflow, `[5]` program write dropped (written while running), `[13:8]` PC |
| 0xC1 (read) | RX: `[7:0]` oldest received byte; reading removes it from the RX FIFO |
| 0xC4 (read) | LEVELS: `[2:0]` bytes in TX FIFO, `[6:4]` bytes in RX FIFO |

| 0x83 | CAPTURE: `[0]` enable. Every write clears the capture buffer, overflow and timestamp |
| 0x84 | CAP_DIV: capture timestamp counts once every (value + 1) clocks |
| 0xC2 (read) | CAP_INFO: `[5:0]` entries stored (0–32), `[6]` overflow, `[15:8]` value of the oldest entry |
| 0xC3 (read) | CAP_TIME: timestamp of the oldest entry; reading it removes that entry |

Load sequence: select → CONTROL = 0 (stop) → program lines → DIVIDER → CONTROL = 1 → deselect.
Send data: write up to 4 bytes to MAILBOX; before more, check STATUS TX full = 0. Receive data: read STATUS until RX data available = 1, then read RX (up to 4 bytes are buffered). Error flags (overflows, dropped program write) stay set until the next CONTROL write.

After reset: program memory = all HALT, run = 0, outputs idle high.

## Timestamped capture (Layer 6)
A small logic analyzer that runs alongside the engine. It watches 8 lines — `ui_in[0]` (bit 0) and `uio[0..6]`
(bits 1–7) — and every time any of them changes, stores the new 8-bit value and a 16-bit timestamp in an
32-entry buffer. The first entry after enabling is the starting value at time 0. When the buffer is full, further
changes are dropped and overflow is set. Timestamps wrap at 65,536.

Because the engine drives the same pins it watches, the chip can run a protocol and record the bus at the same time,
including the other device's responses (I2C ACK, clock stretching), to the clock cycle.
