`default_nettype none

// Black box of the IHP SRAM macro for synthesis and lint; the layout comes from the PDK
// (MACROS in src/config.json). Simulation uses the IHP model in test/sram_model, so this
// declaration is skipped when SIM is defined.
`ifndef SIM
/* verilator lint_off UNDRIVEN */    // black box: outputs are driven by the macro
/* verilator lint_off UNUSEDSIGNAL */ // black box: inputs are consumed by the macro
(* blackbox *)
module RM_IHPSG13_1P_256x32_c2_bm_bist (
  input  wire        A_CLK,
  input  wire        A_MEN,
  input  wire        A_WEN,
  input  wire        A_REN,
  input  wire [7:0]  A_ADDR,
  input  wire [31:0] A_DIN,
  input  wire        A_DLY,
  output wire [31:0] A_DOUT,
  input  wire [31:0] A_BM,
  input  wire        A_BIST_CLK,
  input  wire        A_BIST_EN,
  input  wire        A_BIST_MEN,
  input  wire        A_BIST_WEN,
  input  wire        A_BIST_REN,
  input  wire [7:0]  A_BIST_ADDR,
  input  wire [31:0] A_BIST_DIN,
  input  wire [31:0] A_BIST_BM
);
endmodule
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on UNDRIVEN */
`endif
