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
 * Every frame is 24 bits: 8-bit address, then 16 data bits.
 *   Write frame (address < 0xC0): the 16 data bits come from the host.
 *   Read frame  (address 0xC0-0xFF): after the 8 address bits, the chip
 *     sends the 16-bit register value on MISO. The host should send 0s
 *     and sample MISO on each of the last 16 SCK rising edges.
 *
 * The host clock is not related to our clock, so every input goes through
 * a 2-flop synchronizer, and we act on a 0->1 change of the synchronized
 * SCK. The host must keep each SCK half-period >= 6 clk cycles
 * (e.g. SCK <= 4 MHz for a 50 MHz clk) so MISO is ready in time.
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
    output reg         wr_en,     // 1-cycle pulse when a write frame completes
    output reg  [7:0]  wr_addr,
    output reg  [15:0] wr_data,
    // read side
    output reg  [7:0]  rd_addr,   // address of the current read frame
    input  wire [15:0] rd_data,   // value of that register (from the engine)
    output reg         rd_done    // 1-cycle pulse when a read frame completes
);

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

  reg [22:0] shift;      // first 23 bits of the frame
  reg [4:0]  bit_cnt;    // 0..23
  reg        is_read;    // current frame is a read frame
  reg        load_tx;    // copy rd_data into tx_shift on the next cycle
  reg [15:0] tx_shift;   // read data going out on MISO

  wire [7:0] addr_now = {shift[6:0], mosi};   // valid on the 8th rising edge

  assign load_miso = tx_shift[15];

  always @(posedge clk) begin
    if (!rst_n) begin
      shift    <= 23'd0;
      bit_cnt  <= 5'd0;
      wr_en    <= 1'b0;
      wr_addr  <= 8'd0;
      wr_data  <= 16'd0;
      rd_addr  <= 8'd0;
      rd_done  <= 1'b0;
      is_read  <= 1'b0;
      load_tx  <= 1'b0;
      tx_shift <= 16'd0;
    end else begin
      wr_en   <= 1'b0;
      rd_done <= 1'b0;
      load_tx <= 1'b0;

      if (load_tx)
        tx_shift <= rd_data;               // register value is ready on MISO

      if (!cs_active) begin
        bit_cnt  <= 5'd0;                  // deselect = start fresh next time
        is_read  <= 1'b0;
        tx_shift <= 16'd0;
      end else if (sck_rise) begin
        if (bit_cnt == 5'd7) begin
          // 8th bit: the address is complete. For a read, look it up.
          rd_addr <= addr_now;
          is_read <= (addr_now[7:6] == 2'b11);
          load_tx <= (addr_now[7:6] == 2'b11);
        end else if (bit_cnt >= 5'd8 && is_read) begin
          tx_shift <= {tx_shift[14:0], 1'b0};  // host just took one bit: next
        end

        if (bit_cnt == 5'd23) begin
          // 24th bit: frame complete.
          if (is_read) begin
            rd_done <= 1'b1;
          end else begin
            wr_en   <= 1'b1;
            wr_addr <= shift[22:15];
            wr_data <= {shift[14:0], mosi};
          end
          bit_cnt <= 5'd0;
        end else begin
          shift   <= {shift[21:0], mosi};
          bit_cnt <= bit_cnt + 5'd1;
        end
      end
    end
  end

endmodule
