# Instruction set (Layer 1, draft)

16-bit instructions: `[15:12]` opcode, `[11:0]` argument.
Every instruction takes exactly 1 clock cycle, except `WAIT n` which takes `1 + n`.

| Opcode | Name | Argument | Action | Cycles |
|---|---|---|---|---|
| 0x0 | HALT | — | Stay on this line | forever |
| 0x1 | SET | `[7:0]` value | Drive all 8 output pins to `value` at once | 1 |
| 0x2 | WAIT | `[11:0]` n | Hold for n extra cycles (PC frozen) | 1 + n |
| 0x3 | JMP | `[4:0]` address | Continue at program line `address` | 1 |

Example: one UART bit at 115200 baud, 50 MHz clock = `SET` + `WAIT 432` = 434 cycles.

Layer 2+ will add: host-loadable program memory, OUT/IN shift instructions, loop counter (DJNZ), wait-for-pin, open-drain pins, clock divider.
