// Negative test: LctStates = 12 is outside the spec range (8, 16) and must fail elaboration.
module bad_states (
  input logic clk,
  input logic rst_n
);
  logic [31:0] cfg_rdata, lsr, crc, rx_data;
  logic [9:0] tbl_rdata;
  logic [7:0] drv_mask, drv_val, drv_oe;
  logic [3:0] flags, lct_state;
  logic lane_cfg_set, cfg_err_set, tx_owned, rx_owned, tx_pop, rx_push, rx_overflow;

  pe_lane #(.LctStates(12)) dut (
    .clk(clk), .rst_n(rst_n),
    .cfg_we(1'b0), .cfg_off(8'h0), .cfg_wdata(32'h0), .cfg_rdata(cfg_rdata),
    .lane_cfg_set(lane_cfg_set), .cfg_err_set(cfg_err_set),
    .tbl_we(1'b0), .tbl_idx(7'h0), .tbl_wdata(10'h0), .tbl_rdata(tbl_rdata),
    .op_valid(1'b0), .op_code(4'h0), .op_arg(4'h0), .halt_dis(1'b0),
    .mov_we_lsr(1'b0), .mov_we_crc(1'b0), .mov_we_state(1'b0), .mov_wdata(32'h0),
    .flags(flags), .lct_state(lct_state), .lsr(lsr), .crc(crc),
    .tx_owned(tx_owned), .rx_owned(rx_owned),
    .lin(8'h0), .drv_mask(drv_mask), .drv_val(drv_val), .drv_oe(drv_oe),
    .tx_empty(1'b1), .tx_head(32'h0), .tx_pop(tx_pop),
    .rx_full(1'b0), .rx_push(rx_push), .rx_data(rx_data), .rx_overflow(rx_overflow)
  );
endmodule
