/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Protocol engine, Layer 3.
 *   Layer 1: PC + decoder + wait counter          (SET, WAIT, JMP, HALT)
 *   Layer 2: loadable program memory + divider
 *   Layer 3: single-pin set, loop counter, shift register (OSR) fed by a
 *            host mailbox, OUT with optional side-set.
 *   Layer 4: reading pins: IN (input shift register, ISR), PUSH (ISR -> host),
 *            WAITPIN (wait for a pin level), JCOND (jump on a pin level),
 *            host read-back of STATUS and RX.
 *   Layer 5: open-drain pins uio[0..6] (pull low or release) for I2C;
 *            pin index widened to 4 bits so SETP/OUT reach them.
 *   Headroom: program memory 64 lines (6-bit PC and jump addresses).
 *   FIFOs: 4-byte TX and RX FIFOs replace the 1-byte mailboxes;
 *          program-write-dropped flag.
 *   Batch A: side-set on DJNZ and IN; CAP instruction (capture start with
 *          line mask / stop / MARK); WAITPIN timeout; branch on data
 *          (input 15 = OSR bit 0); more error flags; debug read-back.
 *
 * Instruction format (16 bits):  [15:12] opcode   [11:0] argument
 *
 *  op   name  argument                                   action                                    ticks
 *  0x0  HALT  -                                          stay on this line                         forever
 *  0x1  SET   [7:0] value                                drive all 8 output pins                   1
 *  0x2  WAIT  [11:0] n                                   hold n extra ticks                        1 + n
 *  0x3  JMP   [5:0] addr                                 go to line addr                           1
 *  0x4  SETP  [3:0] pin, [4] value                       drive ONE pin, others unchanged           1
 *  0x5  LOOP  [7:0] n                                    loop counter = n                          1
 *  0x6  DJNZ  [5:0] addr, [6] side_en, [10:7] side_pin,  counter - 1; if result != 0 go to addr;   1
 *             [11] side_val                              optional side-set in the same tick
 *  0x7  PULL  -                                          OSR = next TX FIFO byte; stall until one  1 (+ stall)
 *                                                        is available
 *  0x8  OUT   [3:0] pin, [7:4] side_pin, [8] side_en,    pin = next OSR bit, shift OSR;            1
 *             [9] side_val, [10] msb_first               if side_en: side_pin = side_val in the
 *                                                        SAME tick (e.g. a clock pin)
 *  0x9  IN    [3:0] input, [4] msb_first, [5] side_en,   shift one input bit into the ISR;         1
 *             [9:6] side_pin, [10] side_val              optional side-set in the same tick
 *  0xA  PUSH  -                                          ISR -> RX FIFO (never stalls; if full,    1
 *                                                        the byte is dropped + RX overflow set)
 *  0xB  WAITPIN [3:0] input, [4] level                   stall until input == level; gives up      1 (+ stall)
 *                                                        after TIMEOUT ticks (if TIMEOUT != 0)
 *  0xC  JCOND [5:0] addr, [9:6] input, [10] level         go to addr if input == level, else next   1
 *  0xD  CAP   [11:10] op, [7:0] value                    op 01: start capture, value = line mask   1
 *                                                        op 00: stop capture
 *                                                        op 10: MARK (bookmark = value)
 *
 * Output pins (index for SETP / OUT / side-set):
 *   0-7  uo_out[0..7], push-pull: value 0 = drive low, 1 = drive high
 *   8-14 uio[0..6], open-drain:  value 0 = pull low,  1 = release (the
 *        line is pulled high by an external resistor unless someone else
 *        pulls it low). Index 15: no pin.
 *
 * Inputs (index for IN / WAITPIN / JCOND), all synchronized (2-cycle delay):
 *   0-4  ui_in[0..4]      5  TX FIFO has data    6  RX FIFO full
 *   7    last WAITPIN timed out                 8-14 uio[0..6]
 *   15   OSR bit 0 (branch on data)
 *
 * One tick = (divider + 1) clock cycles. Every instruction has an exact duration.
 *
 * Host-writable addresses (through the loader):
 *   0x00-0x3F  program memory, 64 lines (ignored while running: stop first)
 *   0x80       CONTROL: bit0 = run. Any write restarts at line 0 and clears
 *              both FIFOs and the error flags.
 *   0x81       DIVIDER: one tick every (value + 1) clocks
 *   0x82       MAILBOX: [7:0] = byte into the 4-byte TX FIFO (for PULL)
 *   0x85       TIMEOUT: [11:0] max ticks a WAITPIN waits (0 = forever)
 *
 * Host-readable addresses (read frames):
 *   0xC0       STATUS: [0] TX FIFO full, [1] RX data available, [2] run,
 *                      [3] RX overflow, [4] TX overflow, [5] program write
 *                      dropped (written while running), [6] WAITPIN timed
 *                      out, [7] capture overflow, [13:8] PC
 *   0xC1       RX: [7:0] oldest received byte. Reading it removes it.
 *   0xC4       LEVELS: [2:0] bytes in TX FIFO, [6:4] bytes in RX FIFO
 *   0xC5       DBG0: [15:8] OSR, [7:0] ISR       0xC6  DBG1: [7:0] loop counter
 *   0xC7       DBG2: [11:0] wait counter          0xC8  DBG3: divider counter
 *   (error flags are cleared by any CONTROL write)
 */

`default_nettype none

module engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,    // external pause (ena pin)
    input  wire        wr_en,     // write from the loader
    input  wire [7:0]  wr_addr,
    input  wire [15:0] wr_data,
    input  wire [15:0] in_bus,    // synchronized inputs (see index table)
    input  wire [7:0]  rd_addr,   // host read
    input  wire        rd_done,
    output reg  [15:0] rd_data,
    input  wire        cap_overflow,  // from the capture unit (for STATUS)
    output wire        cap_fire,      // CAP instruction executed this cycle
    output wire [1:0]  cap_op,        // 01 start, 00 stop, 10 mark
    output wire [7:0]  cap_val,       // line mask (start) or bookmark (mark)
    output reg  [7:0]  pins_out,
    output reg  [6:0]  od_low,    // open-drain uio[6:0]: 1 = pull low, 0 = released
    output reg  [5:0]  pc
);

  localparam OP_HALT = 4'h0;
  localparam OP_SET  = 4'h1;
  localparam OP_WAIT = 4'h2;
  localparam OP_JMP  = 4'h3;
  localparam OP_SETP = 4'h4;
  localparam OP_LOOP = 4'h5;
  localparam OP_DJNZ = 4'h6;
  localparam OP_PULL = 4'h7;
  localparam OP_OUT  = 4'h8;
  localparam OP_IN   = 4'h9;
  localparam OP_PUSH = 4'hA;
  localparam OP_WPIN = 4'hB;
  localparam OP_JCND = 4'hC;
  localparam OP_CAP  = 4'hD;

  localparam ADDR_CONTROL = 8'h80;
  localparam ADDR_DIVIDER = 8'h81;
  localparam ADDR_MAILBOX = 8'h82;
  localparam ADDR_STATUS  = 8'hC0;
  localparam ADDR_RX      = 8'hC1;
  localparam ADDR_TIMEOUT = 8'h85;
  localparam ADDR_LEVELS  = 8'hC4;
  localparam ADDR_DBG0    = 8'hC5;
  localparam ADDR_DBG1    = 8'hC6;
  localparam ADDR_DBG2    = 8'hC7;
  localparam ADDR_DBG3    = 8'hC8;

  reg run;

  // ---------------------------------------------------------------
  // Program memory: 64 lines x 16 bits, flip-flops, reset to HALT.
  // Writes are only accepted while the engine is stopped, so a running
  // program can never be half-overwritten.
  // ---------------------------------------------------------------
  reg [15:0] mem [0:63];
  integer i;

  wire mem_write = wr_en & ~wr_addr[7] & ~run;

  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < 64; i = i + 1)
        mem[i] <= 16'h0000;
    end else if (mem_write) begin
      mem[wr_addr[5:0]] <= wr_data;
    end
  end

  wire [15:0] instr  = mem[pc];
  wire [3:0]  opcode = instr[15:12];
  wire [11:0] arg    = instr[11:0];

  // ---------------------------------------------------------------
  // Core state
  // ---------------------------------------------------------------
  reg [15:0] div;
  reg [15:0] div_cnt;
  reg [11:0] wait_cnt;
  reg [7:0]  loop_cnt;
  reg [7:0]  osr;            // output shift register
  reg [7:0]  isr;            // input shift register
  reg [11:0] tmo_cnt;        // ticks spent in the current WAITPIN
  reg        timed_out;      // last WAITPIN gave up (input 7)
  reg        timeout_flag;   // sticky: a WAITPIN timed out (STATUS bit 6)

  wire active = run & enable;
  wire tick   = active & (div_cnt == div);

  // ---------------------------------------------------------------
  // TX FIFO (host -> engine), 4 bytes. Filled by MAILBOX writes, emptied
  // by PULL. Kept in its own block so a host write never steals an engine
  // tick: the engine keeps exact timing while the host sends more bytes.
  // ---------------------------------------------------------------
  wire ctrl_write = wr_en & (wr_addr == ADDR_CONTROL);   // also clears FIFOs + flags

  reg [7:0] txq [0:3];
  reg [1:0] tx_wp, tx_rp;
  reg [2:0] tx_cnt;              // 0..4 bytes waiting
  reg       tx_overflow;         // host wrote while the FIFO was full (byte dropped)

  wire       tx_avail   = (tx_cnt != 3'd0);
  wire       tx_full    = (tx_cnt == 3'd4);
  wire [7:0] tx_head    = txq[tx_rp];
  wire       mbox_write = wr_en & (wr_addr == ADDR_MAILBOX);
  wire       tx_store   = mbox_write & ~tx_full;
  wire       pull_fire  = tick & (wait_cnt == 12'd0) & (opcode == OP_PULL) & tx_avail;

  integer k;
  always @(posedge clk) begin
    if (!rst_n || ctrl_write) begin
      for (k = 0; k < 4; k = k + 1)
        txq[k] <= 8'd0;
      tx_wp       <= 2'd0;
      tx_rp       <= 2'd0;
      tx_cnt      <= 3'd0;
      tx_overflow <= 1'b0;
    end else begin
      if (tx_store) begin
        txq[tx_wp] <= wr_data[7:0];
        tx_wp      <= tx_wp + 2'd1;
      end else if (mbox_write) begin
        tx_overflow <= 1'b1;                 // full: byte dropped
      end
      if (pull_fire)
        tx_rp <= tx_rp + 2'd1;
      case ({tx_store, pull_fire})
        2'b10:   tx_cnt <= tx_cnt + 3'd1;
        2'b01:   tx_cnt <= tx_cnt - 3'd1;
        default: tx_cnt <= tx_cnt;           // both or neither
      endcase
    end
  end

  // ---------------------------------------------------------------
  // RX FIFO (engine -> host), 4 bytes. Filled by PUSH, emptied by host
  // reads of RX. PUSH never stalls, so receive timing stays exact; if the
  // FIFO is full the new byte is dropped and RX overflow is flagged.
  // (A program can avoid that with WAITPIN on input 6 = RX FIFO full.)
  // ---------------------------------------------------------------
  reg [7:0] rxq [0:3];
  reg [1:0] rx_wp, rx_rp;
  reg [2:0] rx_cnt;
  reg       rx_overflow;
  integer   m;

  wire       rx_avail     = (rx_cnt != 3'd0);
  wire       rx_fifo_full = (rx_cnt == 3'd4);
  wire       push_fire    = tick & (wait_cnt == 12'd0) & (opcode == OP_PUSH);
  wire       rx_store     = push_fire & ~rx_fifo_full;
  wire       rx_read      = rd_done & (rd_addr == ADDR_RX) & rx_avail;

  always @(posedge clk) begin
    if (!rst_n || ctrl_write) begin
      for (m = 0; m < 4; m = m + 1)
        rxq[m] <= 8'd0;
      rx_wp       <= 2'd0;
      rx_rp       <= 2'd0;
      rx_cnt      <= 3'd0;
      rx_overflow <= 1'b0;
    end else begin
      if (rx_store) begin
        rxq[rx_wp] <= isr;
        rx_wp      <= rx_wp + 2'd1;
      end else if (push_fire) begin
        rx_overflow <= 1'b1;                 // full: byte dropped
      end
      if (rx_read)
        rx_rp <= rx_rp + 2'd1;
      case ({rx_store, rx_read})
        2'b10:   rx_cnt <= rx_cnt + 3'd1;
        2'b01:   rx_cnt <= rx_cnt - 3'd1;
        default: rx_cnt <= rx_cnt;
      endcase
    end
  end

  // ---------------------------------------------------------------
  // "Program write dropped" flag: the host tried to write program memory
  // while the engine was running (the write was ignored).
  // ---------------------------------------------------------------
  reg write_dropped;
  always @(posedge clk) begin
    if (!rst_n || ctrl_write)
      write_dropped <= 1'b0;
    else if (wr_en & ~wr_addr[7] & run)
      write_dropped <= 1'b1;
  end

  // ---------------------------------------------------------------
  // Inputs: one 16-entry list the instructions pick from by index.
  // ---------------------------------------------------------------
  wire [15:0] inputs = {osr[0], in_bus[14:8], timed_out, rx_fifo_full, tx_avail, in_bus[4:0]};

  wire in_bit_in  = inputs[arg[3:0]];   // IN / WAITPIN input
  wire out_bit    = arg[10] ? osr[7] : osr[0];   // next OUT bit
  wire in_bit_jc  = inputs[arg[9:6]];   // JCOND input

  // ---------------------------------------------------------------
  // TIMEOUT register (own block: writing it never steals an engine tick)
  // ---------------------------------------------------------------
  reg [11:0] timeout_reg;
  always @(posedge clk) begin
    if (!rst_n)
      timeout_reg <= 12'd0;
    else if (wr_en && wr_addr == ADDR_TIMEOUT)
      timeout_reg <= wr_data[11:0];
  end

  // ---------------------------------------------------------------
  // Side-set: OUT, DJNZ and IN can also drive one pin in the same tick.
  // ---------------------------------------------------------------
  reg       side_en;
  reg [3:0] side_pin;
  reg       side_val;
  always @(*) begin
    case (opcode)
      OP_OUT:  {side_en, side_pin, side_val} = {arg[8], arg[7:4],  arg[9]};
      OP_DJNZ: {side_en, side_pin, side_val} = {arg[6], arg[10:7], arg[11]};
      OP_IN:   {side_en, side_pin, side_val} = {arg[5], arg[9:6],  arg[10]};
      default: {side_en, side_pin, side_val} = 6'd0;
    endcase
  end

  // CAP instruction -> capture unit
  assign cap_fire = tick & (wait_cnt == 12'd0) & (opcode == OP_CAP);
  assign cap_op   = arg[11:10];
  assign cap_val  = arg[7:0];

  // Host read-back
  always @(*) begin
    case (rd_addr)
      ADDR_STATUS: rd_data = {2'b00, pc, cap_overflow, timeout_flag, write_dropped,
                              tx_overflow, rx_overflow, run, rx_avail, tx_full};
      ADDR_RX:     rd_data = {8'h00, rxq[rx_rp]};
      ADDR_LEVELS: rd_data = {9'd0, rx_cnt, 1'b0, tx_cnt};
      ADDR_DBG0:   rd_data = {osr, isr};
      ADDR_DBG1:   rd_data = {8'h00, loop_cnt};
      ADDR_DBG2:   rd_data = {4'h0, wait_cnt};
      ADDR_DBG3:   rd_data = div_cnt;
      default:     rd_data = 16'h0000;
    endcase
  end

  // ---------------------------------------------------------------
  // Control registers + engine core
  // ---------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n) begin
      run      <= 1'b0;
      div      <= 16'd0;
      div_cnt  <= 16'd0;
      pc       <= 6'd0;
      wait_cnt <= 12'd0;
      loop_cnt <= 8'd0;
      osr      <= 8'd0;
      isr      <= 8'd0;
      tmo_cnt  <= 12'd0;
      timed_out    <= 1'b0;
      timeout_flag <= 1'b0;
      pins_out <= 8'hFF;              // idle high
      od_low   <= 7'd0;               // open-drain pins released
    end else if (wr_en && wr_addr == ADDR_CONTROL) begin
      run      <= wr_data[0];         // start / stop, always from line 0
      pc       <= 6'd0;
      wait_cnt <= 12'd0;
      div_cnt  <= 16'd0;
      tmo_cnt  <= 12'd0;
      timed_out    <= 1'b0;
      timeout_flag <= 1'b0;
    end else if (wr_en && wr_addr == ADDR_DIVIDER) begin
      div      <= wr_data;
      div_cnt  <= 16'd0;
    end else if (active) begin
      div_cnt <= tick ? 16'd0 : div_cnt + 16'd1;

      if (tick) begin
        if (wait_cnt != 12'd0) begin
          wait_cnt <= wait_cnt - 12'd1;
          if (wait_cnt == 12'd1)
            pc <= pc + 6'd1;
        end else begin
          case (opcode)
            OP_SET: begin
              pins_out <= arg[7:0];
              pc       <= pc + 6'd1;
            end
            OP_WAIT: begin
              if (arg == 12'd0)
                pc <= pc + 6'd1;
              else
                wait_cnt <= arg;
            end
            OP_JMP: begin
              pc <= arg[5:0];
            end
            OP_SETP: begin
              if (!arg[3])
                pins_out[arg[2:0]] <= arg[4];
              else if (arg[2:0] != 3'd7)
                od_low[arg[2:0]] <= ~arg[4];
              pc <= pc + 6'd1;
            end
            OP_LOOP: begin
              loop_cnt <= arg[7:0];
              pc       <= pc + 6'd1;
            end
            OP_DJNZ: begin
              loop_cnt <= loop_cnt - 8'd1;
              if (loop_cnt != 8'd1)
                pc <= arg[5:0];       // more rounds to go
              else
                pc <= pc + 6'd1;      // counter reached 0: fall through
            end
            OP_PULL: begin
              if (tx_avail) begin
                osr <= tx_head;
                pc  <= pc + 6'd1;
              end                     // else: stall on this line
            end
            OP_OUT: begin
              // data bit -> pin arg[3:0]
              if (!arg[3])
                pins_out[arg[2:0]] <= out_bit;
              else if (arg[2:0] != 3'd7)
                od_low[arg[2:0]] <= ~out_bit;
              osr <= arg[10] ? {osr[6:0], 1'b0}     // MSB first (SPI, I2C)
                             : {1'b0, osr[7:1]};    // LSB first (UART)
              pc <= pc + 6'd1;
            end
            OP_IN: begin
              if (arg[4])             // MSB first: new bit enters at the bottom
                isr <= {isr[6:0], in_bit_in};
              else                    // LSB first (UART): new bit enters at the top
                isr <= {in_bit_in, isr[7:1]};
              pc <= pc + 6'd1;
            end
            OP_PUSH: begin
              pc <= pc + 6'd1;        // the RX mailbox block does the copy
            end
            OP_WPIN: begin
              if (in_bit_in == arg[4]) begin
                pc        <= pc + 6'd1;
                timed_out <= 1'b0;
                tmo_cnt   <= 12'd0;
              end else if (timeout_reg != 12'd0) begin
                if (tmo_cnt == timeout_reg - 12'd1) begin
                  pc           <= pc + 6'd1;   // give up: continue
                  timed_out    <= 1'b1;
                  timeout_flag <= 1'b1;
                  tmo_cnt      <= 12'd0;
                end else begin
                  tmo_cnt <= tmo_cnt + 12'd1;
                end
              end                     // else: keep waiting
            end
            OP_CAP: begin
              pc <= pc + 6'd1;        // the capture unit acts on cap_fire
            end
            OP_JCND: begin
              if (in_bit_jc == arg[10])
                pc <= arg[5:0];
              else
                pc <= pc + 6'd1;
            end
            default: begin
              pc <= pc;               // HALT / unused opcodes
            end
          endcase
          // Side-set (OUT / DJNZ / IN): written after the case, so it wins
          // if the side pin is the same as the instruction's own pin.
          if (side_en) begin
            if (!side_pin[3])
              pins_out[side_pin[2:0]] <= side_val;
            else if (side_pin[2:0] != 3'd7)
              od_low[side_pin[2:0]] <= ~side_val;
          end
        end
      end
    end
  end

endmodule
