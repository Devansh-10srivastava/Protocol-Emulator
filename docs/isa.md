# Instruction set and host interface (Layer 2)

## Instructions
16-bit instructions: `[15:12]` opcode, `[11:0]` argument.
Every instruction takes exactly 1 tick, except `WAIT n` which takes `1 + n` ticks.
One tick = `divider + 1` clock cycles (divider = 0 → one tick per clock).

| Opcode | Name | Argument | Action | Ticks |
|---|---|---|---|---|
| 0x0 | HALT | — | Stay on this line | forever |
| 0x1 | SET | `[7:0]` value | Drive all 8 output pins (`uo_out`) to `value` at once | 1 |
| 0x2 | WAIT | `[11:0]` n | Hold for n extra ticks (PC frozen) | 1 + n |
| 0x3 | JMP | `[4:0]` address | Continue at program line `address` | 1 |

Example: one UART bit at 115200 baud, 50 MHz clock = `SET` + `WAIT 432` = 434 ticks (divider 0).
Same program with divider 11 → 434 × 12 = 5208 cycles per bit = 9600 baud.

## Host loader (write-only, SPI-style)
| Pin | Signal |
|---|---|
| `ui_in[7]` | `load_cs_n` — low while the host is loading (engine pauses) |
| `ui_in[6]` | `load_sck` — data taken on rising edge; keep ≤ clk/4 |
| `ui_in[5]` | `load_mosi` — MSB first |

Frame = 24 bits: 8-bit address + 16-bit data. Several frames per select.

| Address | Register |
|---|---|
| 0x00–0x1F | Program memory, lines 0–31 |
| 0x80 | CONTROL: bit 0 = run. Any write restarts at line 0 |
| 0x81 | DIVIDER: one tick every (value + 1) clocks |

Typical load: select → write lines 0..N → write DIVIDER → write CONTROL = 1 → deselect.
After reset: program memory = all HALT, run = 0, outputs idle high.

Next layers: OUT/IN shift instructions + loop counter (DJNZ), data mailbox to/from host, wait-for-pin, open-drain pins.
