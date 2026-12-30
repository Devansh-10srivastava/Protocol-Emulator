# AI tool usage log

Required by the competition rules. One row per AI-assisted change.

| Date | Tool | Task | Outcome (accepted / modified / rejected) | Bugs caught / notes |
|---|---|---|---|---|
| 2026-11-26 | Claude (claude.ai) | Project plan against official rules | Accepted | Corrected 50-day assumption to ~35 working days |
| 2026-11-26 | Claude (claude.ai) | Day 1 counter RTL + cocotb test (PR #1) | Accepted after CI green | — |
| 2026-11-28 | Claude (claude.ai) | CLAUDE.md project rules, this log | Accepted | — |
| 2026-11-28 | Claude (claude.ai) | docs/info.md datasheet sections (PR #3) | Pending review | Fixed failing docs job |
| 2026-12-17 | Claude (claude.ai) | Layer 1 mini engine (engine.v, ROM program, tests, isa.md) | Pending review | — |
| 2026-12-17 | Claude (claude.ai) | Layer 2: loader, loadable program memory, clock divider, host-model tests, isa.py | Pending review | — |
| 2026-12-20 | Claude (claude.ai) | Layer 3: SETP, LOOP/DJNZ, PULL/OUT + mailbox, side-set, write-protect while running; UART mailbox + SPI programs/tests | Pending review | Removed engine pause on host select (would disturb timing of mailbox writes) |
| 2026-12-20 | Claude (claude.ai) | Layer 4: input sync, IN/PUSH/WAITPIN/JCOND, RX mailbox, host read frames (MISO on uio[7]); UART RX, SPI full duplex, mirror programs + tests | Pending review | — |
| 2026-12-20 | Claude (claude.ai) | Layer 5: open-drain uio[0..6], 4-bit pin index in SETP/OUT, I2C write program + I2C target model tests (ACK, NACK, clock stretching) | Pending review | Test model off-by-one in stretch timing fixed |
| 2026-12-20 | Claude (claude.ai) | Layer 6: timestamped capture unit (capture.v), CAPTURE/CAP_DIV/CAP_INFO/CAP_TIME registers, tests (UART edges, overflow + divider, capturing own I2C bus) | Pending review — novelty feature choice is the owner decision | — |
| 2026-12-24 | Claude (claude.ai) | Headroom (owner decision): program memory 32→64 lines (6-bit PC/jumps, JCOND re-encoded), capture buffer 8→32 entries; tests updated + test for lines above 32 | Pending review | — |
| 2026-12-25 | Claude (claude.ai) | FIFOs (owner decision): 4-byte TX/RX FIFOs replace 1-byte mailboxes; program-write-dropped + TX overflow flags; LEVELS register; tests updated + burst tests | Pending review | — |
| 2026-12-27 | Claude (claude.ai) | Batch A (owner decision): 66.7 MHz target; side-set on DJNZ/IN; loader burst modes (program, mailbox, RX read); CAP instruction (start+mask/stop/MARK); WAITPIN timeout; branch on data; STATUS timeout + capture-overflow bits; debug read-back registers; 9 new tests | Pending review | — |
| 2026-12-27 | Claude (claude.ai) | Batch B (owner decision): auto-pull/auto-push, program wrap, single-step, breakpoint + resume, wait-and-shift (WAITPIN action); shared shift unit; 5 new tests | Pending review | Found while building: breakpoint must also block PULL/PUSH/CAP side effects (all now gated by one `exec` signal) |
