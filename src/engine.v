/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Protocol engine, Layer 3.
 *   Layer 1: PC + decoder + wait counter          (SET, WAIT, JMP, HALT)
 *   Layer 2: loadable program memory + divider
 *   Layer 3: single-pin set, loop counter, shift register (OSR) fed by a
 *            host mailbox, OUT with optional side-set.
 *
 * Instruction format (16 bits):  [15:12] opcode   [11:0] argument
 *
 *  op   name  argument                                   action                                    ticks
 *  0x0  HALT  -                                          stay on this line                         forever
 *  0x1  SET   [7:0] value                                drive all 8 output pins                   1
 *  0x2  WAIT  [11:0] n                                   hold n extra ticks                        1 + n
 *  0x3  JMP   [4:0] addr                                 go to line addr                           1
 *  0x4  SETP  [2:0] pin, [3] value                       drive ONE pin, others unchanged           1
 *  0x5  LOOP  [7:0] n                                    loop counter = n                          1
 *  0x6  DJNZ  [4:0] addr                                 counter - 1; if result != 0 go to addr    1
 *  0x7  PULL  -                                          OSR = mailbox byte; stall until one       1 (+ stall)
 *                                                        is available
 *  0x8  OUT   [2:0] pin, [3] side_en, [6:4] side_pin,    pin = next OSR bit, shift OSR;            1
 *             [7] side_val, [8] msb_first                if side_en: side_pin = side_val in the
 *                                                        SAME tick (e.g. a clock pin)
 *
 * One tick = (divider + 1) clock cycles. Every instruction has an exact duration.
 *
 * Host-writable addresses (through the loader):
 *   0x00-0x1F  program memory (ignored while running: stop first)
 *   0x80       CONTROL: bit0 = run. Any write restarts at line 0.
 *   0x81       DIVIDER: one tick every (value + 1) clocks
 *   0x82       MAILBOX: [7:0] = byte for the next PULL
 */

`default_nettype none

module engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,    // external pause (ena pin)
    input  wire        wr_en,     // write from the loader
    input  wire [7:0]  wr_addr,
    input  wire [15:0] wr_data,
    output reg  [7:0]  pins_out,
    output reg  [4:0]  pc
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

  localparam ADDR_CONTROL = 8'h80;
  localparam ADDR_DIVIDER = 8'h81;
  localparam ADDR_MAILBOX = 8'h82;

  reg run;

  // ---------------------------------------------------------------
  // Program memory: 32 lines x 16 bits, flip-flops, reset to HALT.
  // Writes are only accepted while the engine is stopped, so a running
  // program can never be half-overwritten.
  // ---------------------------------------------------------------
  reg [15:0] mem [0:31];
  integer i;

  wire mem_write = wr_en & ~wr_addr[7] & ~run;

  always @(posedge clk) begin
    if (!rst_n) begin
      for (i = 0; i < 32; i = i + 1)
        mem[i] <= 16'h0000;
    end else if (mem_write) begin
      mem[wr_addr[4:0]] <= wr_data;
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
  // Control registers + engine core
  // ---------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n) begin
      run      <= 1'b0;
      div      <= 16'd0;
      div_cnt  <= 16'd0;
      pc       <= 5'd0;
      wait_cnt <= 12'd0;
      loop_cnt <= 8'd0;
      osr      <= 8'd0;
      pins_out <= 8'hFF;              // idle high
    end else if (wr_en && wr_addr == ADDR_CONTROL) begin
      run      <= wr_data[0];         // start / stop, always from line 0
      pc       <= 5'd0;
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
            pc <= pc + 5'd1;
        end else begin
          case (opcode)
            OP_SET: begin
              pins_out <= arg[7:0];
              pc       <= pc + 5'd1;
            end
            OP_WAIT: begin
              if (arg == 12'd0)
                pc <= pc + 5'd1;
              else
                wait_cnt <= arg;
            end
            OP_JMP: begin
              pc <= arg[4:0];
            end
            OP_SETP: begin
              pins_out[arg[2:0]] <= arg[3];
              pc <= pc + 5'd1;
            end
            OP_LOOP: begin
              loop_cnt <= arg[7:0];
              pc       <= pc + 5'd1;
            end
            OP_DJNZ: begin
              loop_cnt <= loop_cnt - 8'd1;
              if (loop_cnt != 8'd1)
                pc <= arg[4:0];       // more rounds to go
              else
                pc <= pc + 5'd1;      // counter reached 0: fall through
            end
            OP_PULL: begin
              if (mbox_full) begin
                osr <= mbox;
                pc  <= pc + 5'd1;
              end                     // else: stall on this line
            end
            OP_OUT: begin
              if (arg[8]) begin       // MSB first (SPI)
                pins_out[arg[2:0]] <= osr[7];
                osr <= {osr[6:0], 1'b0};
              end else begin          // LSB first (UART)
                pins_out[arg[2:0]] <= osr[0];
                osr <= {1'b0, osr[7:1]};
              end
              if (arg[3])             // side-set: written last, so it wins if
                pins_out[arg[6:4]] <= arg[7];   // side_pin == data pin
              pc <= pc + 5'd1;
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
