/*
 * Copyright (c) 2026 Devansh Srivastava
 * SPDX-License-Identifier: Apache-2.0
 *
 * Top level: connects the protocol engine to the Tiny Tapeout pins.
 *   uo_out[7:0] : engine output pins (uo_out[0] = UART TX in the Layer 1 program)
 *   uio         : unused for now (inputs)
 *   ui_in       : unused for now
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

  wire [4:0] pc;

  engine eng (
      .clk      (clk),
      .rst_n    (rst_n),
      .run      (ena),
      .pins_out (uo_out),
      .pc       (pc)
  );

  assign uio_out = 8'd0;
  assign uio_oe  = 8'd0;

  wire _unused = &{ui_in, uio_in, pc, 1'b0};

endmodule
