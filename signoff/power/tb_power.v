`default_nettype none
`timescale 1ns / 1ps
// Gate-level bench for power: same ports as test/tb.v, dumps only the DUT to +vcd=<file>.
module tb ();
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  reg [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  tt_um_akln0401_nuntius user_project (
      .ui_in(ui_in), .uo_out(uo_out), .uio_in(uio_in), .uio_out(uio_out),
      .uio_oe(uio_oe), .ena(ena), .clk(clk), .rst_n(rst_n));
  reg [1023:0] vcdfile;
  initial begin
    if (!$value$plusargs("vcd=%s", vcdfile)) vcdfile = "tb.vcd";
    $dumpfile(vcdfile);
    $dumpvars(0, user_project);
  end
endmodule
