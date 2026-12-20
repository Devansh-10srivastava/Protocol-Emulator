/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top level: connects the loader and the protocol engine to the pins.
 *   ui_in[7]    : load_cs_n  (host select, active low)
 *   ui_in[6]    : load_sck   (host clock)
 *   ui_in[5]    : load_mosi  (host data)
 *   uo_out[7:0] : engine output pins
 *   uio         : unused for now (inputs)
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

  wire        busy;
  wire        wr_en;
  wire [7:0]  wr_addr;
  wire [15:0] wr_data;
  wire [4:0]  pc;

  loader ld (
      .clk       (clk),
      .rst_n     (rst_n),
      .load_cs_n (ui_in[7]),
      .load_sck  (ui_in[6]),
      .load_mosi (ui_in[5]),
      .busy      (busy),
      .wr_en     (wr_en),
      .wr_addr   (wr_addr),
      .wr_data   (wr_data)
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
      .pins_out (uo_out),
      .pc       (pc)
  );

  assign uio_out = 8'd0;
  assign uio_oe  = 8'd0;

  wire _unused = &{ui_in[4:0], uio_in, pc, busy, 1'b0};

endmodule
