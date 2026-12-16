/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Protocol engine, Layer 2: PC + decoder + wait counter + loadable program
 * memory + clock divider.
 *
 * Instruction format (16 bits):  [15:12] opcode   [11:0] argument
 *
 *   opcode  name  argument          action                              ticks
 *   0x0     HALT  -                 stay on this line                   forever
 *   0x1     SET   [7:0] value       drive all 8 output pins at once     1
 *   0x2     WAIT  [11:0] n          hold n extra ticks (PC frozen)      1 + n
 *   0x3     JMP   [4:0] address     continue at that line               1
 *
 * A "tick" is one engine step. The clock divider makes one tick every
 * (div + 1) clock cycles, so every instruction still has an exact,
 * predictable duration: (ticks) x (div + 1) clock cycles.
 *
 * Host-writable addresses (through the loader):
 *   0x00-0x1F  program memory lines 0..31
 *   0x80       CONTROL: bit0 = run. Any write also restarts the engine
 *              at line 0 (PC = 0, wait counter cleared).
 *   0x81       DIVIDER: engine ticks every (value + 1) clock cycles
 */

`default_nettype none

module engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enable,    // external pause (ena pin, host loading)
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

  localparam ADDR_CONTROL = 8'h80;
  localparam ADDR_DIVIDER = 8'h81;

  // ---------------------------------------------------------------
  // Program memory: 32 lines x 16 bits, built from flip-flops.
  // Cleared to 0 (= HALT) on reset.
  // ---------------------------------------------------------------
  reg [15:0] mem [0:31];
  integer i;

  wire mem_write = wr_en & ~wr_addr[7];   // addresses 0x00-0x7F -> memory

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
  // Control registers, clock divider, and the engine core.
  // ---------------------------------------------------------------
  reg        run;
  reg [15:0] div;        // ticks every (div + 1) cycles
  reg [15:0] div_cnt;
  reg [11:0] wait_cnt;

  wire active = run & enable;
  wire tick   = active & (div_cnt == div);

  always @(posedge clk) begin
    if (!rst_n) begin
      run      <= 1'b0;
      div      <= 16'd0;
      div_cnt  <= 16'd0;
      pc       <= 5'd0;
      wait_cnt <= 12'd0;
      pins_out <= 8'hFF;              // idle high: UART line idles at 1
    end else if (wr_en && wr_addr == ADDR_CONTROL) begin
      run      <= wr_data[0];         // start / stop, always from line 0
      pc       <= 5'd0;
      wait_cnt <= 12'd0;
      div_cnt  <= 16'd0;
    end else if (wr_en && wr_addr == ADDR_DIVIDER) begin
      div      <= wr_data;
      div_cnt  <= 16'd0;
    end else if (active) begin
      // Clock divider: count cycles between ticks.
      div_cnt <= tick ? 16'd0 : div_cnt + 16'd1;

      if (tick) begin
        if (wait_cnt != 12'd0) begin
          // Holding a WAIT: count down, PC frozen.
          wait_cnt <= wait_cnt - 12'd1;
          if (wait_cnt == 12'd1)
            pc <= pc + 5'd1;          // last wait tick: next line
        end else begin
          case (opcode)
            OP_SET: begin
              pins_out <= arg[7:0];
              pc       <= pc + 5'd1;
            end
            OP_WAIT: begin
              if (arg == 12'd0)
                pc <= pc + 5'd1;      // WAIT 0 = 1-tick no-op
              else
                wait_cnt <= arg;      // this tick + n ticks = 1 + n
            end
            OP_JMP: begin
              pc <= arg[4:0];
            end
            default: begin
              pc <= pc;               // HALT / unused opcodes: stay
            end
          endcase
        end
      end
    end
  end

endmodule
