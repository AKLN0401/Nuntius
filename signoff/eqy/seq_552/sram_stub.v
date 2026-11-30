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
  reg [10:0] pins_q;
  always @(posedge A_CLK) begin
    pins_q <= {A_MEN, A_WEN, A_REN, A_ADDR};
  end
endmodule
