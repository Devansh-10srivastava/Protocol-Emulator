/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host port: a simple SPI-style port on three input pins plus one output.
 *
 *   load_cs_n  (ui_in[7])  : low while the host is talking to us
 *   load_sck   (ui_in[6])  : host clock; we take data on its rising edge
 *   load_mosi  (ui_in[5])  : host -> chip data, MSB first
 *   load_miso  (uio[7])    : chip -> host data, MSB first (read frames)
 *
 * Every transfer starts with an 8-bit address. What follows depends on it:
 *
 *   Address        Kind                 After the address
 *   0x00-0x3F      write frame          16 data bits -> program line
 *   0x40-0x7F      PROGRAM BURST        16 bits for line (addr & 0x3F), then 16
 *                                       bits for the next line, ... (auto-increment)
 *   0x86           MAILBOX BURST        8 bits = one byte into the TX FIFO, repeated
 *   0x80-0xBF      write frame          16 data bits -> register (except 0x86)
 *   0xD1           RX READ BURST        chip sends 8 bits = oldest RX byte, repeated
 *   0xC0-0xFF      read frame           chip sends the 16-bit register value
 *
 * A plain frame is 24 bits; after it, the next 8 bits start a new address.
 * A burst continues as long as load_cs_n stays low.
 *
 * The host clock is not related to our clock, so every input goes through
 * a 2-flop synchronizer, and we act on a 0->1 change of the synchronized
 * SCK. The host must keep each SCK half-period >= 6 clk cycles so MISO is
 * ready in time (e.g. SCK <= 5.5 MHz for a 66.7 MHz clk).
 */

`default_nettype none

module loader (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        load_cs_n,
    input  wire        load_sck,
    input  wire        load_mosi,
    output wire        load_miso,
    output wire        busy,      // host is selecting us (cs low)
    // write side
    output reg         wr_en,     // 1-cycle pulse per completed write
    output reg  [7:0]  wr_addr,
    output reg  [15:0] wr_data,
    // read side
    output reg  [7:0]  rd_addr,   // register being read
    input  wire [15:0] rd_data,   // its value (from the engine / capture)
    output reg         rd_done    // 1-cycle pulse when a read completes (may pop)
);

  localparam ADDR_MAILBOX     = 8'h82;
  localparam ADDR_MBOX_BURST  = 8'h86;
  localparam ADDR_RX          = 8'hC1;
  localparam ADDR_RX_BURST    = 8'hD1;

  localparam M_ADDR  = 3'd0;   // receiving the address
  localparam M_WR    = 3'd1;   // single write frame (16 bits)
  localparam M_PBUR  = 3'd2;   // program burst (16 bits per line)
  localparam M_MBUR  = 3'd3;   // mailbox burst (8 bits per byte)
  localparam M_RD    = 3'd4;   // single read frame (16 bits)
  localparam M_RBUR  = 3'd5;   // RX read burst (8 bits per byte)

  // Synchronizers. cs resets to "not selected", the others to 0.
  reg [1:0] cs_sync;
  reg [2:0] sck_sync;   // extra bit to detect the rising edge
  reg [1:0] mosi_sync;

  always @(posedge clk) begin
    if (!rst_n) begin
      cs_sync   <= 2'b11;
      sck_sync  <= 3'b000;
      mosi_sync <= 2'b00;
    end else begin
      cs_sync   <= {cs_sync[0], load_cs_n};
      sck_sync  <= {sck_sync[1:0], load_sck};
      mosi_sync <= {mosi_sync[0], load_mosi};
    end
  end

  wire cs_active = ~cs_sync[1];
  wire sck_rise  = sck_sync[1] & ~sck_sync[2];
  wire mosi      = mosi_sync[1];

  assign busy = cs_active;

  reg [2:0]  mode;
  reg [3:0]  cnt;        // bits received in the current address / data unit
  reg [15:0] shift;      // incoming bits
  reg [5:0]  line;       // program burst: next line
  reg [1:0]  load_tx;    // countdown: copy rd_data into tx_shift when it reaches 1
  reg [15:0] tx_shift;   // outgoing bits on MISO (MSB first)

  wire [7:0]  addr_now = {shift[6:0], mosi};   // on the 8th address bit
  wire [15:0] word_now = {shift[14:0], mosi};  // on the 16th data bit
  wire [7:0]  byte_now = {shift[6:0], mosi};   // on the 8th data bit

  assign load_miso = tx_shift[15];

  always @(posedge clk) begin
    if (!rst_n) begin
      mode     <= M_ADDR;
      cnt      <= 4'd0;
      shift    <= 16'd0;
      line     <= 6'd0;
      wr_en    <= 1'b0;
      wr_addr  <= 8'd0;
      wr_data  <= 16'd0;
      rd_addr  <= 8'd0;
      rd_done  <= 1'b0;
      load_tx  <= 2'd0;
      tx_shift <= 16'd0;
    end else begin
      wr_en   <= 1'b0;
      rd_done <= 1'b0;

      // Copy the register value onto MISO (delayed so a pop has settled).
      if (load_tx != 2'd0) begin
        load_tx <= load_tx - 2'd1;
        if (load_tx == 2'd1)
          tx_shift <= (mode == M_RBUR) ? {rd_data[7:0], 8'h00} : rd_data;
      end

      if (!cs_active) begin
        mode     <= M_ADDR;            // deselect = start fresh next time
        cnt      <= 4'd0;
        tx_shift <= 16'd0;
        load_tx  <= 2'd0;
      end else if (sck_rise) begin
        shift <= {shift[14:0], mosi};
        cnt   <= cnt + 4'd1;
        if (mode == M_RD || mode == M_RBUR)
          tx_shift <= {tx_shift[14:0], 1'b0};   // host just took one bit

        case (mode)
          M_ADDR: if (cnt == 4'd7) begin
            cnt <= 4'd0;
            if (addr_now[7:6] == 2'b01) begin           // 0x40-0x7F
              mode <= M_PBUR;
              line <= addr_now[5:0];
            end else if (addr_now == ADDR_MBOX_BURST) begin
              mode <= M_MBUR;
            end else if (addr_now == ADDR_RX_BURST) begin
              mode    <= M_RBUR;
              rd_addr <= ADDR_RX;
              load_tx <= 2'd1;
            end else if (addr_now[7:6] == 2'b11) begin  // 0xC0-0xFF
              mode    <= M_RD;
              rd_addr <= addr_now;
              load_tx <= 2'd1;
            end else begin                              // 0x00-0x3F, 0x80-0xBF
              mode    <= M_WR;
              wr_addr <= addr_now;
            end
          end

          M_WR: if (cnt == 4'd15) begin
            wr_en   <= 1'b1;
            wr_data <= word_now;
            mode    <= M_ADDR;
            cnt     <= 4'd0;
          end

          M_PBUR: if (cnt == 4'd15) begin
            wr_en   <= 1'b1;
            wr_addr <= {2'b00, line};
            wr_data <= word_now;
            line    <= line + 6'd1;
            cnt     <= 4'd0;
          end

          M_MBUR: if (cnt == 4'd7) begin
            wr_en   <= 1'b1;
            wr_addr <= ADDR_MAILBOX;
            wr_data <= {8'h00, byte_now};
            cnt     <= 4'd0;
          end

          M_RD: if (cnt == 4'd15) begin
            rd_done <= 1'b1;
            mode    <= M_ADDR;
            cnt     <= 4'd0;
          end

          M_RBUR: if (cnt == 4'd7) begin
            rd_done <= 1'b1;            // pop the byte the host just read
            load_tx <= 2'd3;            // then load the next one
            cnt     <= 4'd0;
          end

          default: mode <= M_ADDR;
        endcase
      end
    end
  end

endmodule
