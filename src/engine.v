/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Layer 1 protocol engine: PC + decoder + wait counter.
 *
 * Instruction format (16 bits):
 *   [15:12] opcode
 *   [11:0]  argument
 *
 *   opcode  name  argument          what it does                       cycles
 *   0x0     HALT  -                 stop here (PC does not move)       forever
 *   0x1     SET   [7:0] = pin value drive all 8 output pins at once    1
 *   0x2     WAIT  [11:0] = n        do nothing for n extra cycles      1 + n
 *   0x3     JMP   [4:0] = address   continue at that program line      1
 *
 * Every instruction takes exactly 1 clock cycle, except WAIT which takes 1 + n.
 * That makes protocol timing exact: SET then WAIT 432 = 434 cycles = one UART
 * bit at 115200 baud with a 50 MHz clock.
 */

`default_nettype none

module engine (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       run,       // engine only advances when run = 1
    output reg  [7:0] pins_out,  // output pins, set by SET
    output reg  [4:0] pc         // program counter (exposed for debug/tests)
);

  localparam OP_HALT = 4'h0;
  localparam OP_SET  = 4'h1;
  localparam OP_WAIT = 4'h2;
  localparam OP_JMP  = 4'h3;

  // ---------------------------------------------------------------
  // Program memory (Layer 1: hard-coded ROM, 32 lines).
  // Layer 2 replaces this with memory the host can load.
  // ---------------------------------------------------------------
  wire [15:0] instr;
  program_rom rom (
      .addr (pc),
      .data (instr)
  );

  wire [3:0]  opcode = instr[15:12];
  wire [11:0] arg    = instr[11:0];

  // Wait counter: while non-zero, the engine is "holding" a WAIT.
  reg [11:0] wait_cnt;

  always @(posedge clk) begin
    if (!rst_n) begin
      pc       <= 5'd0;
      wait_cnt <= 12'd0;
      pins_out <= 8'hFF;          // idle high: UART line idles at 1
    end else if (run) begin
      if (wait_cnt != 12'd0) begin
        // Holding a WAIT: count down, PC frozen.
        wait_cnt <= wait_cnt - 12'd1;
        if (wait_cnt == 12'd1)
          pc <= pc + 5'd1;        // last wait cycle: move to next line
      end else begin
        // Decode the current line.
        case (opcode)
          OP_SET: begin
            pins_out <= arg[7:0];
            pc       <= pc + 5'd1;
          end
          OP_WAIT: begin
            if (arg == 12'd0)
              pc <= pc + 5'd1;    // WAIT 0 behaves like a 1-cycle no-op
            else
              wait_cnt <= arg;    // this cycle + n counting cycles = 1 + n
          end
          OP_JMP: begin
            pc <= arg[4:0];
          end
          default: begin
            // HALT and unused opcodes: stay on this line.
            pc <= pc;
          end
        endcase
      end
    end
  end

endmodule


// -------------------------------------------------------------------
// Hard-coded program: send the letter 'A' (0x41) over UART on pin 0,
// 115200 baud at 50 MHz (434 cycles per bit), then repeat.
// 'A' = 0100_0001, sent lowest bit first: 1,0,0,0,0,0,1,0
// -------------------------------------------------------------------
module program_rom (
    input  wire [4:0]  addr,
    output reg  [15:0] data
);
  always @(*) begin
    case (addr)
      5'd0:  data = 16'h1001;  // SET  pins=0x01  idle high (tx = pin 0)
      5'd1:  data = 16'h23E8;  // WAIT 1000       idle gap between bytes
      5'd2:  data = 16'h1000;  // SET  pins=0x00  start bit
      5'd3:  data = 16'h21B0;  // WAIT 432
      5'd4:  data = 16'h1001;  // SET  bit0 = 1
      5'd5:  data = 16'h21B0;  // WAIT 432
      5'd6:  data = 16'h1000;  // SET  bit1 = 0
      5'd7:  data = 16'h21B0;
      5'd8:  data = 16'h1000;  // SET  bit2 = 0
      5'd9:  data = 16'h21B0;
      5'd10: data = 16'h1000;  // SET  bit3 = 0
      5'd11: data = 16'h21B0;
      5'd12: data = 16'h1000;  // SET  bit4 = 0
      5'd13: data = 16'h21B0;
      5'd14: data = 16'h1000;  // SET  bit5 = 0
      5'd15: data = 16'h21B0;
      5'd16: data = 16'h1001;  // SET  bit6 = 1
      5'd17: data = 16'h21B0;
      5'd18: data = 16'h1000;  // SET  bit7 = 0
      5'd19: data = 16'h21B0;
      5'd20: data = 16'h1001;  // SET  stop bit = 1
      5'd21: data = 16'h21B0;  // WAIT 432
      5'd22: data = 16'h3001;  // JMP  1         send 'A' again
      default: data = 16'h0000; // HALT
    endcase
  end
endmodule
