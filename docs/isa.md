# Instruction set and host interface (Layer 3)

## Instructions
16-bit instructions: `[15:12]` opcode, `[11:0]` argument.
Every instruction takes exactly 1 tick, except `WAIT n` (1 + n ticks) and `PULL` (stalls while the mailbox is empty).
One tick = `divider + 1` clock cycles.

| Op | Name | Argument | Action | Ticks |
|---|---|---|---|---|
| 0x0 | HALT | — | Stay on this line | forever |
| 0x1 | SET | `[7:0]` value | Drive all 8 output pins | 1 |
| 0x2 | WAIT | `[11:0]` n | Hold n extra ticks (PC frozen) | 1 + n |
| 0x3 | JMP | `[4:0]` addr | Go to line addr | 1 |
| 0x4 | SETP | `[2:0]` pin, `[3]` value | Drive one pin, others unchanged | 1 |
| 0x5 | LOOP | `[7:0]` n | Loop counter = n (0 = 256) | 1 |
| 0x6 | DJNZ | `[4:0]` addr | Counter − 1; jump to addr if result ≠ 0 | 1 |
| 0x7 | PULL | — | Shift register (OSR) = mailbox byte; stall until one is there | 1 (+ stall) |
| 0x8 | OUT | `[2:0]` pin, `[3]` side_en, `[6:4]` side_pin, `[7]` side_val, `[8]` msb_first | pin = next OSR bit, shift OSR. If side_en, side_pin = side_val in the same tick | 1 |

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

### Example: SPI mode 0 controller, MSB first (12 lines)
`OUT` puts the data bit on MOSI and drives SCK low in the same tick (side-set); `SETP` raises SCK half a period later.
See `spi_tx_program()` in `test/isa.py`.

## Host loader (write-only, SPI-style)
| Pin | Signal |
|---|---|
| `ui_in[7]` | `load_cs_n` — low while the host sends frames |
| `ui_in[6]` | `load_sck` — data taken on rising edge; keep ≤ clk/4 |
| `ui_in[5]` | `load_mosi` — MSB first |

Frame = 24 bits: 8-bit address + 16-bit data. Several frames per select.
The engine keeps running while the host talks to it.

| Address | Register |
|---|---|
| 0x00–0x1F | Program memory, lines 0–31 (writes ignored while running) |
| 0x80 | CONTROL: bit 0 = run. Any write restarts at line 0 |
| 0x81 | DIVIDER: one tick every (value + 1) clocks |
| 0x82 | MAILBOX: `[7:0]` = byte for the next `PULL` |

Load sequence: select → CONTROL = 0 (stop) → program lines → DIVIDER → CONTROL = 1 → deselect.
Send data: select → MAILBOX = byte → deselect. One byte is buffered; the host must not write a new byte
before the engine has pulled the previous one (status read-back comes in Layer 4).

After reset: program memory = all HALT, run = 0, outputs idle high.
