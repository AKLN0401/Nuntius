`default_nettype none
`timescale 1ns / 1ps

/* This testbench just instantiates the module and makes some convenient wires
   that can be driven / tested by the cocotb test.py.
*/
// FIFO_DEPTH and LCT_STATES select the chip parameters (spec: FifoDepth 2 or 4, LctStates 8 or 16).
// The gate-level netlist is fixed at the defaults.
`ifdef GL_TEST
`define TB_PARAMS
`else
`ifndef FIFO_DEPTH
`define FIFO_DEPTH 4
`endif
`ifndef LCT_STATES
`define LCT_STATES 8
`endif
`define TB_PARAMS #(.FifoDepth(`FIFO_DEPTH), .LctStates(`LCT_STATES))
`endif

module tb ();

  // Dump the signals to a FST file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  // Wire up the inputs and outputs:
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // One-bit views of the pads the protocol tests use, so a waveform viewer shows each pad as its own trace.
  wire uo_0 = uo_out[0], uo_1 = uo_out[1], uo_2 = uo_out[2];
  wire uio_out_0 = uio_out[0], uio_out_1 = uio_out[1], uio_oe_0 = uio_oe[0], uio_oe_1 = uio_oe[1];
  wire uio_in_0 = uio_in[0], uio_in_1 = uio_in[1], ui_in_3 = ui_in[3];

  // Replace tt_um_akln0401_nuntius with your module name:
  tt_um_akln0401_nuntius `TB_PARAMS user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule
