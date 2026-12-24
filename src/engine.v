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
 *  0x6  DJNZ  [5:0] addr                                 counter - 1; if result != 0 go to addr    1
 *  0x7  PULL  -                                          OSR = mailbox byte; stall until one       1 (+ stall)
 *                                                        is available
 *  0x8  OUT   [3:0] pin, [7:4] side_pin, [8] side_en,    pin = next OSR bit, shift OSR;            1
 *             [9] side_val, [10] msb_first               if side_en: side_pin = side_val in the
 *                                                        SAME tick (e.g. a clock pin)
 *  0x9  IN    [3:0] input, [4] msb_first                 shift one input bit into the ISR          1
 *  0xA  PUSH  -                                          RX mailbox = ISR (never stalls; sets      1
 *                                                        overflow if the host hadn't read it)
 *  0xB  WAITPIN [3:0] input, [4] level                   stall until input == level                1 (+ stall)
 *  0xC  JCOND [5:0] addr, [9:6] input, [10] level         go to addr if input == level, else next   1
 *
 * Output pins (index for SETP / OUT / side-set):
 *   0-7  uo_out[0..7], push-pull: value 0 = drive low, 1 = drive high
 *   8-14 uio[0..6], open-drain:  value 0 = pull low,  1 = release (the
 *        line is pulled high by an external resistor unless someone else
 *        pulls it low). Index 15: no pin.
 *
 * Inputs (index for IN / WAITPIN / JCOND), all synchronized (2-cycle delay):
 *   0-4  ui_in[0..4]      5  TX mailbox full     6  RX mailbox full
 *   7    constant 0       8-15 in_bus[15:8] (uio pins, from the top level)
 *
 * One tick = (divider + 1) clock cycles. Every instruction has an exact duration.
 *
 * Host-writable addresses (through the loader):
 *   0x00-0x3F  program memory, 64 lines (ignored while running: stop first)
 *   0x80       CONTROL: bit0 = run. Any write restarts at line 0.
 *   0x81       DIVIDER: one tick every (value + 1) clocks
 *   0x82       MAILBOX: [7:0] = byte for the next PULL
 *
 * Host-readable addresses (read frames):
 *   0xC0       STATUS: [0] TX mailbox full, [1] RX full, [2] run,
 *                      [3] RX overflow, [13:8] PC
 *   0xC1       RX: [7:0] last pushed byte. Reading it clears RX full and overflow.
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

  localparam ADDR_CONTROL = 8'h80;
  localparam ADDR_DIVIDER = 8'h81;
  localparam ADDR_MAILBOX = 8'h82;
  localparam ADDR_STATUS  = 8'hC0;
  localparam ADDR_RX      = 8'hC1;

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

  wire active = run & enable;
  wire tick   = active & (div_cnt == div);

  // ---------------------------------------------------------------
  // Mailbox: host -> engine, one byte + "full" flag.
  // Kept in its own block so a host write never steals an engine tick:
  // the engine keeps exact timing while the host sends the next byte.
  // ---------------------------------------------------------------
  reg [7:0] mbox;
  reg       mbox_full;

  wire mbox_write = wr_en & (wr_addr == ADDR_MAILBOX);
  wire pull_fire  = tick & (wait_cnt == 12'd0) & (opcode == OP_PULL) & mbox_full;

  always @(posedge clk) begin
    if (!rst_n) begin
      mbox      <= 8'd0;
      mbox_full <= 1'b0;
    end else if (mbox_write) begin
      mbox      <= wr_data[7:0];
      mbox_full <= 1'b1;          // (if a PULL takes the old byte in this same
                                  //  cycle, the new byte simply stays queued)
    end else if (pull_fire) begin
      mbox_full <= 1'b0;
    end
  end

  // ---------------------------------------------------------------
  // Inputs: one 16-entry list the instructions pick from by index.
  // ---------------------------------------------------------------
  reg       rx_full;
  wire [15:0] inputs = {in_bus[15:8], 1'b0, rx_full, mbox_full, in_bus[4:0]};

  wire in_bit_in  = inputs[arg[3:0]];   // IN / WAITPIN input
  wire out_bit    = arg[10] ? osr[7] : osr[0];   // next OUT bit
  wire in_bit_jc  = inputs[arg[9:6]];   // JCOND input

  // ---------------------------------------------------------------
  // RX mailbox: engine -> host, one byte + "full" + "overflow".
  // PUSH never stalls, so protocol timing stays exact; if the host was
  // too slow, the old byte is replaced and overflow is flagged.
  // ---------------------------------------------------------------
  reg [7:0] rx_mbox;
  reg       rx_overflow;

  wire push_fire = tick & (wait_cnt == 12'd0) & (opcode == OP_PUSH);
  wire rx_read   = rd_done & (rd_addr == ADDR_RX);

  always @(posedge clk) begin
    if (!rst_n) begin
      rx_mbox     <= 8'd0;
      rx_full     <= 1'b0;
      rx_overflow <= 1'b0;
    end else if (push_fire) begin
      rx_mbox     <= isr;
      rx_full     <= 1'b1;
      if (rx_full && !rx_read)
        rx_overflow <= 1'b1;
    end else if (rx_read) begin
      rx_full     <= 1'b0;
      rx_overflow <= 1'b0;
    end
  end

  // Host read-back
  always @(*) begin
    case (rd_addr)
      ADDR_STATUS: rd_data = {2'b00, pc, 4'b0000, rx_overflow, run, rx_full, mbox_full};
      ADDR_RX:     rd_data = {8'h00, rx_mbox};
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
      pins_out <= 8'hFF;              // idle high
      od_low   <= 7'd0;               // open-drain pins released
    end else if (wr_en && wr_addr == ADDR_CONTROL) begin
      run      <= wr_data[0];         // start / stop, always from line 0
      pc       <= 6'd0;
      wait_cnt <= 12'd0;
      div_cnt  <= 16'd0;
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
              if (mbox_full) begin
                osr <= mbox;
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
              // side-set: pin arg[7:4] = arg[9], same tick. Written last,
              // so it wins if side pin == data pin.
              if (arg[8]) begin
                if (!arg[7])
                  pins_out[arg[6:4]] <= arg[9];
                else if (arg[6:4] != 3'd7)
                  od_low[arg[6:4]] <= ~arg[9];
              end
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
              if (in_bit_in == arg[4])
                pc <= pc + 6'd1;      // else: stall on this line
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
        end
      end
    end
  end

endmodule
