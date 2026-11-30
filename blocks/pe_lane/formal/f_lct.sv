// Formal wrapper for pe_lane_lct: proves L1 (host read), L2 (step read), L3 (out-of-range writes ignored)
// against a shadow table written by the same host writes, per spec R4/R12. rst_n is 0 in the first cycle, then 1.
module f_lct #(
  parameter int LctStates = 8,
  parameter int CoverSel = 0
) (
  input  logic                         clk,
  input  logic                         rst_n,
  input  logic                         active,
  input  logic                         tbl_we,
  input  logic [6:0]                   tbl_idx,
  input  logic [9:0]                   tbl_wdata,
  input  logic [$clog2(LctStates)-1:0] state,
  input  logic [2:0]                   sel
);
  localparam int TableDepth = 8 * LctStates;

  logic [9:0] tbl_rdata, entry;

  pe_lane_lct #(.LctStates(LctStates)) dut (.*);

  // Assumed reset: rst_n is 0 in the first cycle, then 1 for the whole run.
  logic started = 1'b0;
  always_ff @(posedge clk) started <= 1'b1;
  always_comb begin
    if (!started) assume (!rst_n);
    else          assume (rst_n);
  end

  // Shadow table: R4, reset to 0, whole entry stored, writes at or above TableDepth ignored.
  logic [9:0] shadow [128];
  initial for (int i = 0; i < 128; i++) shadow[i] = 10'd0;
  always_ff @(posedge clk) begin
    if (!rst_n) for (int i = 0; i < 128; i++) shadow[i] <= 10'd0;
    else if (tbl_we && int'(tbl_idx) < TableDepth) shadow[tbl_idx] <= tbl_wdata;
  end

  logic [9:0] expect_host, expect_step;
  always_comb begin
    expect_host = (int'(tbl_idx) < TableDepth) ? shadow[tbl_idx] : 10'd0;
    expect_step = shadow[{1'b0, state, sel} & 7'(TableDepth - 1)];
  end

  always_ff @(posedge clk) begin
    if (started) begin
      // L1
      a_l1_host_read:   assert (active || tbl_rdata == expect_host);
      a_l1_active_zero: assert (!active || tbl_rdata == 10'd0);
      // L2
      a_l2_step_entry:  assert (!active || entry == expect_step);
    end
  end

  // L3: an out-of-range write must leave every in-range entry as the shadow says; checked on the
  // cycle after one, for the entry that the host port reads back.
  logic oob_prev;
  always_ff @(posedge clk) oob_prev <= tbl_we && int'(tbl_idx) >= TableDepth;
  always_ff @(posedge clk) begin
    if (started && oob_prev) a_l3_oob: assert (active || tbl_rdata == expect_host);
  end

  // Covers run as refutations: CoverSel = i asserts goal i is unreachable, so a FAIL with a trace shows reachability.
  logic [4:1] cv;
  always_comb begin
    cv[1] = started && !active && tbl_rdata != 10'd0;
    cv[2] = started && active && tbl_rdata == 10'd0 && expect_host != 10'd0;
    cv[3] = started && oob_prev && !active;
    cv[4] = started && active && entry != 10'd0;
  end
  always_ff @(posedge clk) begin
    for (int i = 1; i <= 4; i++) begin
      if (CoverSel == i) assert (!cv[i]);
    end
  end
endmodule
