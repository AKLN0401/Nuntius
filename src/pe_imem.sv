// Instruction memory wrapper: one 256x32 SRAM macro with BIST, bit mask and delay tied off.
module pe_imem (
  input  logic        clk,
  input  logic        en,     // access this cycle
  input  logic        we,     // with en: write; otherwise read
  input  logic [7:0]  addr,
  input  logic [31:0] wdata,
  output logic [31:0] rdata
);

  RM_IHPSG13_1P_256x32_c2_bm_bist u_sram (
    .A_CLK      (clk),
    .A_MEN      (en),
    .A_WEN      (en & we),
    .A_REN      (en & ~we),
    .A_ADDR     (addr),
    .A_DIN      (wdata),
    .A_DLY      (1'b1),
    .A_DOUT     (rdata),
    .A_BM       ({32{1'b1}}),
    .A_BIST_CLK (1'b0),
    .A_BIST_EN  (1'b0),
    .A_BIST_MEN (1'b0),
    .A_BIST_WEN (1'b0),
    .A_BIST_REN (1'b0),
    .A_BIST_ADDR(8'd0),
    .A_BIST_DIN (32'd0),
    .A_BIST_BM  (32'd0)
  );

endmodule
