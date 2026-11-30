// Formal wrapper for pe_lane: proves the LCT step (spec R12-R15) against an independent table interpreter.
// With any table (host-written, mirrored in a shadow table) a step moves the LCT state to the entry's next_state,
// drives the entry's out_sym in TX (held on underrun), shifts and counts the LSR exactly when adv consumes,
// and applies event and underrun flags. Probes dut.step (tick or strobe) and dut.count_q; all else is read
// from ports. Cover goals run as refutations when CoverSel selects one (asserts the goal is unreachable).
module f_lane #(
  parameter int LctStates = 8,
  parameter int CoverSel = 0
) (
  input  logic        clk,
  input  logic        rst_n,
  input  logic        cfg_we,
  input  logic [7:0]  cfg_off,
  input  logic [31:0] cfg_wdata,
  input  logic        tbl_we,
  input  logic [6:0]  tbl_idx,
  input  logic [9:0]  tbl_wdata,
  input  logic        op_valid,
  input  logic [3:0]  op_code,
  input  logic [3:0]  op_arg,
  input  logic        halt_dis,
  input  logic        mov_we_lsr,
  input  logic        mov_we_crc,
  input  logic        mov_we_state,
  input  logic [31:0] mov_wdata,
  input  logic [7:0]  lin,
  input  logic        tx_empty,
  input  logic [31:0] tx_head,
  input  logic        rx_full
);
  localparam int TableDepth = 8 * LctStates;

  logic [31:0] cfg_rdata, lsr, crc, rx_data;
  logic [9:0]  tbl_rdata;
  logic [3:0]  flags, lct_state;
  logic [7:0]  drv_mask, drv_val, drv_oe;
  logic        lane_cfg_set, cfg_err_set, tx_owned, rx_owned, tx_pop, rx_push, rx_overflow;

  pe_lane #(.LctStates(LctStates)) dut (.*);

  // Assumed reset: rst_n is 0 in the first cycle, then 1 for the whole run.
  logic started = 1'b0;
  always_ff @(posedge clk) started <= 1'b1;
  always_comb begin
    if (!started) assume (!rst_n);
    else          assume (rst_n);
  end

  // Shadow table, LCTCFG (0x08), OUTMAP (0x0C), LSRCFG (0x18) per R1 and R4.
  logic [9:0]  shadow [128];
  logic [23:0] lctcfg_s;
  logic [11:0] outmap_s;
  logic [6:0]  lsrcfg_s;
  logic [1:0]  sym_s;
  initial begin
    for (int i = 0; i < 128; i++) shadow[i] = 10'd0;
    lctcfg_s = 24'd0;
    outmap_s = 12'd0;
    lsrcfg_s = 7'd0;
    sym_s = 2'd0;
  end

  logic [2:0] pin_a, pin_b;
  logic [1:0] src1, src2;
  logic       dir, attach;
  always_comb begin
    pin_a  = lctcfg_s[2:0];
    pin_b  = lctcfg_s[6:4];
    src1   = lctcfg_s[9:8];
    src2   = lctcfg_s[11:10];
    dir    = lsrcfg_s[5];
    attach = lsrcfg_s[6];
  end

  // Table interpreter: entry for the step happening now, from start-of-cycle values.
  logic tx, step, empty, hit, sel0, sel1, sel2;
  logic [3:0] state_now;
  logic [9:0] e;
  logic [3:0] e_ns;
  logic [1:0] e_sym, e_cop;
  logic       e_adv, e_evt;
  logic       underrun_now, consume;
  logic [31:0] lsr_exp;
  logic [5:0]  count_exp;

  always_comb begin
    tx    = (drv_mask != 8'd0);
    step  = dut.step;
    empty = flags[1];
    hit   = flags[2];
    state_now = lct_state;
    sel0  = tx ? (!empty && (dir ? lsr[31] : lsr[0])) : lin[pin_a];
    case (src1)
      2'd1:    sel1 = lin[pin_b];
      2'd2:    sel1 = hit;
      2'd3:    sel1 = empty;
      default: sel1 = 1'b0;
    endcase
    case (src2)
      2'd1:    sel2 = lin[pin_b];
      2'd2:    sel2 = hit;
      2'd3:    sel2 = empty;
      default: sel2 = 1'b0;
    endcase
    e     = shadow[{state_now, sel2, sel1, sel0}];
    e_ns  = e[9:6];
    e_sym = e[5:4];
    e_adv = e[3];
    e_cop = e[2:1];
    e_evt = e[0];
    underrun_now = tx && e_adv && empty;
    consume      = e_adv && (tx ? !empty : 1'b1);
    count_exp = consume ? ((dut.count_q == 6'd32) ? 6'd32 : dut.count_q + 6'd1) : dut.count_q;
    if (tx) lsr_exp = consume ? (dir ? {lsr[30:0], 1'b0} : {1'b0, lsr[31:1]}) : lsr;
    else    lsr_exp = consume ? (dir ? {lsr[30:0], e_sym[0]} : {e_sym[0], lsr[31:1]}) : lsr;
  end

  always_ff @(posedge clk) begin
    if (!rst_n) begin
      for (int i = 0; i < 128; i++) shadow[i] <= 10'd0;
      lctcfg_s <= 24'd0;
      outmap_s <= 12'd0;
      lsrcfg_s <= 7'd0;
      sym_s    <= 2'd0;
    end else begin
      if (tbl_we && int'(tbl_idx) < TableDepth) shadow[tbl_idx] <= tbl_wdata;
      if (cfg_we && cfg_off[7:2] == 6'd2)  lctcfg_s <= {cfg_wdata[23:16], 4'd0, cfg_wdata[11:8], 1'b0, cfg_wdata[6:4], 1'b0, cfg_wdata[2:0]};
      if (cfg_we && cfg_off[7:2] == 6'd3)  outmap_s <= cfg_wdata[11:0];
      if (cfg_we && cfg_off[7:2] == 6'd6)  lsrcfg_s <= cfg_wdata[6:0];
      if (step && tx && !underrun_now) sym_s <= e_sym;
    end
  end

  // Expectations captured at the step cycle, checked in the next cycle.
  logic       chk_state = 1'b0, chk_lsr = 1'b0, chk_event = 1'b0, chk_under = 1'b0, started_q = 1'b0;
  logic [3:0] exp_state;
  logic [31:0] exp_lsr;
  logic [5:0]  exp_count;
  logic        exp_event, exp_under;

  always_ff @(posedge clk) begin
    started_q <= started;
    chk_state <= started && step && !(op_valid && op_code == 4'd3) && !mov_we_state;
    exp_state <= e_ns & 4'(LctStates - 1);
    chk_lsr   <= started && step && !attach && !mov_we_lsr && !(op_valid && op_code == 4'd2);
    exp_lsr   <= lsr_exp;
    exp_count <= count_exp;
    chk_event <= started && step && !(op_valid && op_code == 4'd5);
    exp_event <= e_evt;
    chk_under <= started && !(op_valid && op_code == 4'd9);
    exp_under <= flags[3] || (step && underrun_now);
  end

  logic [2:0] sym_map;
  always_comb begin
    case (sym_s)
      2'd0:    sym_map = outmap_s[2:0];
      2'd1:    sym_map = outmap_s[5:3];
      2'd2:    sym_map = outmap_s[8:6];
      default: sym_map = outmap_s[11:9];
    endcase
  end

  always_ff @(posedge clk) if (started_q) begin
    a_next_state: assert (!chk_state || lct_state == exp_state);
    a_consume_lsr: assert (!chk_lsr || lsr == exp_lsr);
    a_consume_count: assert (!chk_lsr || dut.count_q == exp_count);
    a_event: assert (!(chk_event && exp_event) || flags[0]);
    a_underrun: assert (!chk_under || flags[3] == exp_under);
    // Output symbol: while TX, the pins show OUTMAP[symbol] (B wins when A equals B).
    a_sym_oe:  assert (drv_mask == 8'd0 || drv_oe[pin_b] == sym_map[2]);
    a_sym_b:   assert (drv_mask == 8'd0 || drv_val[pin_b] == sym_map[1]);
    a_sym_a:   assert (drv_mask == 8'd0 || pin_a == pin_b || drv_val[pin_a] == sym_map[0]);
  end

  // Host read while active returns 0.
  logic active;
  always_comb active = (dut.mode_q != 2'd0);
  always_ff @(posedge clk) if (started) begin
    a_read_zero: assert (!active || tbl_rdata == 10'd0);
    a_read_inactive: assert (active || tbl_rdata == (int'(tbl_idx) < TableDepth ? shadow[tbl_idx] : 10'd0));
  end

  // Covers
  logic [8:1] cv;
  always_comb begin
    cv[1] = started && step && e_ns != 4'd0 && e_ns[2:0] != state_now[2:0];
    cv[2] = started && step && tx && e_sym != 2'd0;
    cv[3] = started && step && tx && e_adv && !empty;
    cv[4] = started && step && !tx && e_adv;
    cv[5] = started && step && e_cop != 2'd0;
    cv[6] = started && step && e_evt;
    cv[7] = started && step && underrun_now;
    cv[8] = started && active && shadow[tbl_idx[5:0]] != 10'd0 && tbl_rdata == 10'd0;
  end
  always_ff @(posedge clk) begin
    for (int i = 1; i <= 8; i++) begin
      if (CoverSel == i) assert (!cv[i]);
    end
  end
endmodule
