/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top level: connects the host port, input synchronizers and the protocol
 * engine to the Tiny Tapeout pins.
 *
 *   ui_in[7]    : load_cs_n  (host select, active low)
 *   ui_in[6]    : load_sck   (host clock)
 *   ui_in[5]    : load_mosi  (host -> chip)
 *   ui_in[4:0]  : protocol inputs 0-4 (e.g. UART RX, SPI MISO)
 *   uo_out[7:0] : protocol outputs 0-7 (push-pull)
 *   uio[7]      : load_miso  (chip -> host), always an output
 *   uio[6:0]    : protocol pins 8-14: always readable as inputs, and the
 *                 engine can pull each one low (open-drain, e.g. I2C)
 *
 * Blocks: loader (host port), engine (protocol engine), capture
 * (timestamped logic analyzer on ui_in[0] + uio[6:0]).
 */

`default_nettype none

module tt_um_devansh10_protoemu (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // ---------------------------------------------------------------
  // Protocol inputs come from outside, unrelated to our clock:
  // 2-flop synchronizers (fixed 2-cycle delay, no metastability).
  // ---------------------------------------------------------------
  reg [11:0] in_meta, in_sync;
  always @(posedge clk) begin
    if (!rst_n) begin
      in_meta <= 12'd0;
      in_sync <= 12'd0;
    end else begin
      in_meta <= {uio_in[6:0], ui_in[4:0]};
      in_sync <= in_meta;
    end
  end

  // Engine input index: 0-4 = ui_in[0..4], 8-14 = uio[0..6]
  // (5, 6, 7 are internal flags filled in by the engine).
  wire [15:0] in_bus = {1'b0, in_sync[11:5], 3'b000, in_sync[4:0]};

  wire        busy;
  wire        wr_en;
  wire [7:0]  wr_addr;
  wire [15:0] wr_data;
  wire [7:0]  rd_addr;
  wire [15:0] rd_data;
  wire [15:0] eng_rd_data;
  wire [15:0] cap_rd_data;
  wire        rd_done;
  wire        miso;
  wire [5:0]  pc;
  wire [6:0]  od_low;
  wire        cap_fire;
  wire [1:0]  cap_op;
  wire [7:0]  cap_val;
  wire        cap_overflow;

  loader ld (
      .clk       (clk),
      .rst_n     (rst_n),
      .load_cs_n (ui_in[7]),
      .load_sck  (ui_in[6]),
      .load_mosi (ui_in[5]),
      .load_miso (miso),
      .busy      (busy),
      .wr_en     (wr_en),
      .wr_addr   (wr_addr),
      .wr_data   (wr_data),
      .rd_addr   (rd_addr),
      .rd_data   (rd_data),
      .rd_done   (rd_done)
  );

  // The engine pauses only when ena is low. Host writes never pause it:
  // program writes are ignored while running, and mailbox writes are
  // designed not to disturb engine timing.
  engine eng (
      .clk      (clk),
      .rst_n    (rst_n),
      .enable   (ena),
      .wr_en    (wr_en),
      .wr_addr  (wr_addr),
      .wr_data  (wr_data),
      .in_bus   (in_bus),
      .rd_addr  (rd_addr),
      .rd_done  (rd_done),
      .rd_data  (eng_rd_data),
      .cap_overflow (cap_overflow),
      .cap_fire (cap_fire),
      .cap_op   (cap_op),
      .cap_val  (cap_val),
      .pins_out (uo_out),
      .od_low   (od_low),
      .pc       (pc)
  );

  // Timestamped capture of ui_in[0] and uio[6:0] (synchronized).
  capture cap (
      .clk     (clk),
      .rst_n   (rst_n),
      .watch   ({in_sync[11:5], in_sync[0]}),
      .wr_en   (wr_en),
      .wr_addr (wr_addr),
      .wr_data (wr_data),
      .rd_addr (rd_addr),
      .rd_done (rd_done),
      .rd_data (cap_rd_data),
      .cap_fire (cap_fire),
      .cap_op  (cap_op),
      .cap_val (cap_val),
      .overflow_out (cap_overflow)
  );

  // Each block returns 0 for addresses it doesn't own.
  assign rd_data = eng_rd_data | cap_rd_data;

  // uio[7] = MISO, always driven. uio[6:0] = open-drain: when the engine
  // pulls a pin low, enable its output driver with value 0; otherwise the
  // pin is an input (released) and an external pull-up makes it 1.
  assign uio_out = {miso, 7'b0000000};
  assign uio_oe  = {1'b1, od_low};

  wire _unused = &{uio_in[7], pc, busy, 1'b0};

endmodule
