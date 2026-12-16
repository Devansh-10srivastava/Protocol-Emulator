/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host loader: a simple SPI-style write-only port on three input pins.
 *
 *   load_cs_n  (ui_in[7]) : low while the host is talking to us
 *   load_sck   (ui_in[6]) : host clock; data is taken on its rising edge
 *   load_mosi  (ui_in[5]) : host data, most significant bit first
 *
 * Each 24-bit frame = 8-bit address + 16-bit data, MSB first.
 * Several frames can be sent while load_cs_n stays low.
 *
 * The host clock is not related to our clock, so all three pins go through
 * 2-flop synchronizers (avoids metastability), and we look for a 0->1
 * change on the synchronized SCK. The host must keep SCK at least
 * 4x slower than clk (e.g. <= 12.5 MHz for a 50 MHz clk).
 */

`default_nettype none

module loader (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        load_cs_n,
    input  wire        load_sck,
    input  wire        load_mosi,
    output wire        busy,      // host is selecting us (cs low)
    output reg         wr_en,     // 1-cycle pulse when a frame completes
    output reg  [7:0]  wr_addr,
    output reg  [15:0] wr_data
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

  always @(posedge clk) begin
    if (!rst_n) begin
      shift   <= 23'd0;
      bit_cnt <= 5'd0;
      wr_en   <= 1'b0;
      wr_addr <= 8'd0;
      wr_data <= 16'd0;
    end else begin
      wr_en <= 1'b0;
      if (!cs_active) begin
        bit_cnt <= 5'd0;                   // deselect = start fresh next time
      end else if (sck_rise) begin
        if (bit_cnt == 5'd23) begin
          // 24th bit: frame complete, issue one write.
          wr_en   <= 1'b1;
          wr_addr <= shift[22:15];
          wr_data <= {shift[14:0], mosi};
          bit_cnt <= 5'd0;
        end else begin
          shift   <= {shift[21:0], mosi};
          bit_cnt <= bit_cnt + 5'd1;
        end
      end
    end
  end

endmodule
