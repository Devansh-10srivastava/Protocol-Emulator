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
 * Control (two ways):
 *   - host  0x83 write CAPTURE: [0] enable, [15:8] line mask (0 = all 8).
 *     Every write clears the buffer, the overflow flag and the timestamp.
 *   - program CAP instruction (Batch A): start (+ line mask, clears the
 *     buffer), stop (keeps the buffer), MARK (stores a bookmark entry).
 * The first entry after a start is the starting value (time 0). Only
 * changes on lines selected by the mask create entries (the stored value
 * is always all 8 lines). A MARK entry stores the bookmark value instead of
 * the lines, with kind = 1.
 *
 * Host registers:
 *   0x84 write CAP_DIV : timestamp counts once every (value + 1) clocks
 *   0xC2 read  CAP_INFO: [5:0] entries stored (0-32), [6] overflow,
 *                        [7] kind of the oldest entry (0 = lines, 1 = MARK),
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
    output reg  [15:0] rd_data,
    // from the engine's CAP instruction
    input  wire        cap_fire,
    input  wire [1:0]  cap_op,    // 01 start, 00 stop, 10 mark
    input  wire [7:0]  cap_val,
    output wire        overflow_out
);

  localparam ADDR_CAPTURE  = 8'h83;
  localparam ADDR_CAP_DIV  = 8'h84;
  localparam ADDR_CAP_INFO = 8'hC2;
  localparam ADDR_CAP_TIME = 8'hC3;

  reg        enable;
  reg        overflow;
  reg [7:0]  prev;
  reg [7:0]  mask;           // which lines create entries
  reg [15:0] div;
  reg [15:0] div_cnt;
  reg [15:0] timestamp;

  reg [7:0]  buf_val  [0:31];
  reg        buf_kind [0:31];   // 0 = line snapshot, 1 = MARK
  reg [15:0] buf_time [0:31];
  reg [4:0]  wr_ptr, rd_ptr;
  reg [5:0]  count;
  integer i;

  wire cfg_write = wr_en & (wr_addr == ADDR_CAPTURE);
  wire div_write = wr_en & (wr_addr == ADDR_CAP_DIV);

  wire prog_start = cap_fire & (cap_op == 2'b01);
  wire prog_stop  = cap_fire & (cap_op == 2'b00);
  wire mark_req   = cap_fire & (cap_op == 2'b10) & enable;
  wire start      = (cfg_write & wr_data[0]) | prog_start;
  wire [7:0] start_mask = cfg_write ? (wr_data[15:8] == 8'd0 ? 8'hFF : wr_data[15:8])
                                    : (cap_val == 8'd0 ? 8'hFF : cap_val);

  // A MARK and a line change in the same cycle: the MARK is stored first,
  // the change stays pending (prev is not updated) and is stored next cycle.
  wire change = enable & (((watch ^ prev) & mask) != 8'd0);
  wire want   = mark_req | change;
  wire pop    = rd_done & (rd_addr == ADDR_CAP_TIME) & (count != 6'd0);
  wire room   = (count != 6'd32) | pop;
  wire store  = want & room;

  assign overflow_out = overflow;

  always @(posedge clk) begin
    if (!rst_n) begin
      enable    <= 1'b0;
      overflow  <= 1'b0;
      prev      <= 8'd0;
      mask      <= 8'hFF;
      div       <= 16'd0;
      div_cnt   <= 16'd0;
      timestamp <= 16'd0;
      wr_ptr    <= 5'd0;
      rd_ptr    <= 5'd0;
      count     <= 6'd0;
      for (i = 0; i < 32; i = i + 1) begin
        buf_val[i]  <= 8'd0;
        buf_kind[i] <= 1'b0;
        buf_time[i] <= 16'd0;
      end
    end else if (cfg_write || prog_start) begin
      // Start (or host clear): empty the buffer. On a start, entry 0 is the
      // starting value of all 8 lines at time 0.
      enable    <= start;
      mask      <= start_mask;
      overflow  <= 1'b0;
      div_cnt   <= 16'd0;
      timestamp <= 16'd0;
      prev      <= watch;
      rd_ptr    <= 5'd0;
      if (start) begin
        buf_val[0]  <= watch;
        buf_kind[0] <= 1'b0;
        buf_time[0] <= 16'd0;
        wr_ptr      <= 5'd1;
        count       <= 6'd1;
      end else begin
        wr_ptr      <= 5'd0;
        count       <= 6'd0;
      end
    end else begin
      if (div_write)
        div <= wr_data;
      if (prog_stop)
        enable <= 1'b0;                 // stop, keep what was recorded

      if (enable) begin
        // Timestamp: +1 every (div + 1) clocks
        if (div_cnt == div) begin
          div_cnt   <= 16'd0;
          timestamp <= timestamp + 16'd1;
        end else begin
          div_cnt   <= div_cnt + 16'd1;
        end
        if (!mark_req)
          prev <= watch;
      end

      if (store) begin
        buf_val[wr_ptr]  <= mark_req ? cap_val : watch;
        buf_kind[wr_ptr] <= mark_req;
        buf_time[wr_ptr] <= timestamp;
        wr_ptr           <= wr_ptr + 5'd1;
      end else if (want) begin
        overflow <= 1'b1;               // buffer full: entry dropped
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
      ADDR_CAP_INFO: rd_data = {buf_val[rd_ptr], buf_kind[rd_ptr], overflow, count};
      ADDR_CAP_TIME: rd_data = buf_time[rd_ptr];
      default:       rd_data = 16'h0000;
    endcase
  end

endmodule
