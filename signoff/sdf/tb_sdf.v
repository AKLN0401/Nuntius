`default_nettype none
`timescale 1ns / 1ps

// Gate-level testbench with SDF back-annotation. Same ports as test/tb.v.
// Macros: SDF_FILE (quoted path), SDF_MTM (MINIMUM|TYPICAL|MAXIMUM string).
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
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  initial begin
    $sdf_annotate(`SDF_FILE, user_project, , "sdf_annotate.log", `SDF_MTM);
`ifdef DUMP
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
`endif
  end
endmodule
