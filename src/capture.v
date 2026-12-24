/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Layer 6: timestamped capture ("logic analyzer").
 *
 * Watches 8 input lines and, every time any of them changes, stores the new
 * value together with a timestamp in a small buffer the host can read.
 * It runs on its own, next to the engine: the chip can drive a protocol AND
 * record exactly what happened on the bus (its own pins and the other
 * device's replies), to the clock cycle.
 *
 *   watch[0]   = ui_in[0]  (e.g. UART RX)
 *   watch[7:1] = uio[0..6] (e.g. I2C SDA, SCL), seen as inputs
 *
 * Host registers:
 *   0x83 write CAPTURE : [0] enable. Every write clears the buffer, the
 *                        overflow flag and the timestamp. The first entry
 *                        after enabling is the starting value (time 0).
 *   0x84 write CAP_DIV : timestamp counts once every (value + 1) clocks
 *   0xC2 read  CAP_INFO: [5:0] entries stored (0-32), [6] overflow,
 *                        [15:8] value of the oldest entry
 *   0xC3 read  CAP_TIME: timestamp of the oldest entry. Reading it removes
 *                        that entry (the next one becomes the oldest).
 *
 * The buffer holds 32 entries. When it is full, new changes are dropped and
 * overflow is set. Timestamps are 16 bits and wrap around.
 */

`default_nettype none

module capture (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  watch,     // synchronized inputs
    input  wire        wr_en,
    input  wire [7:0]  wr_addr,
    input  wire [15:0] wr_data,
    input  wire [7:0]  rd_addr,
    input  wire        rd_done,
    output reg  [15:0] rd_data
);

  localparam ADDR_CAPTURE  = 8'h83;
  localparam ADDR_CAP_DIV  = 8'h84;
  localparam ADDR_CAP_INFO = 8'hC2;
  localparam ADDR_CAP_TIME = 8'hC3;

  reg        enable;
  reg        first;          // record the starting value once
  reg        overflow;
  reg [7:0]  prev;
  reg [15:0] div;
  reg [15:0] div_cnt;
  reg [15:0] timestamp;

  reg [7:0]  buf_val  [0:31];
  reg [15:0] buf_time [0:31];
  reg [4:0]  wr_ptr, rd_ptr;
  reg [5:0]  count;
  integer i;

  wire cfg_write = wr_en & (wr_addr == ADDR_CAPTURE);
  wire div_write = wr_en & (wr_addr == ADDR_CAP_DIV);

  wire change = enable & (first | (watch != prev));
  wire pop    = rd_done & (rd_addr == ADDR_CAP_TIME) & (count != 6'd0);
  wire room   = (count != 6'd32) | pop;
  wire store  = change & room;

  always @(posedge clk) begin
    if (!rst_n) begin
      enable    <= 1'b0;
      first     <= 1'b0;
      overflow  <= 1'b0;
      prev      <= 8'd0;
      div       <= 16'd0;
      div_cnt   <= 16'd0;
      timestamp <= 16'd0;
      wr_ptr    <= 5'd0;
      rd_ptr    <= 5'd0;
      count     <= 6'd0;
      for (i = 0; i < 32; i = i + 1) begin
        buf_val[i]  <= 8'd0;
        buf_time[i] <= 16'd0;
      end
    end else if (cfg_write) begin
      enable    <= wr_data[0];
      first     <= wr_data[0];
      overflow  <= 1'b0;
      div_cnt   <= 16'd0;
      timestamp <= 16'd0;
      wr_ptr    <= 5'd0;
      rd_ptr    <= 5'd0;
      count     <= 6'd0;
    end else begin
      if (div_write)
        div <= wr_data;

      if (enable) begin
        // Timestamp: +1 every (div + 1) clocks
        if (div_cnt == div) begin
          div_cnt   <= 16'd0;
          timestamp <= timestamp + 16'd1;
        end else begin
          div_cnt   <= div_cnt + 16'd1;
        end
        prev  <= watch;
        first <= 1'b0;
      end

      if (store) begin
        buf_val[wr_ptr]  <= watch;
        buf_time[wr_ptr] <= timestamp;
        wr_ptr           <= wr_ptr + 5'd1;
      end else if (change) begin
        overflow <= 1'b1;               // buffer full: change dropped
      end

      if (pop)
        rd_ptr <= rd_ptr + 5'd1;

      case ({store, pop})
        2'b10:   count <= count + 6'd1;
        2'b01:   count <= count - 6'd1;
        default: count <= count;        // both or neither
      endcase
    end
  end

  always @(*) begin
    case (rd_addr)
      ADDR_CAP_INFO: rd_data = {buf_val[rd_ptr], 1'b0, overflow, count};
      ADDR_CAP_TIME: rd_data = buf_time[rd_ptr];
      default:       rd_data = 16'h0000;
    endcase
  end

endmodule
