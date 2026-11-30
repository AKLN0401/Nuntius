// tb_pe_lane: replays vectors.txt into pe_lane (LctStates 16 and 8 instantiated side by side) and compares
// every output every cycle with !==.
// Vector columns (hex): cfg16 mark | rst_n cfg_we cfg_off cfg_wdata tbl_we tbl_idx tbl_wdata op_valid op_code
//   op_arg halt_dis mov_we_lsr mov_we_crc mov_we_state mov_wdata lin tx_empty tx_head rx_full |
//   cfg_rdata lane_cfg_set cfg_err_set tbl_rdata flags lct_state lsr crc tx_owned rx_owned drv_mask drv_val
//   drv_oe tx_pop rx_push rx_data rx_overflow
// cfg16 selects which instance is checked; both instances see every input. mark is a coverage tag only.
// Timing: inputs change 1 ns after the rising edge and outputs are sampled 8 ns after it (2 ns before the
// next edge). A vector with rst_n = 0 asserts the asynchronous reset between edges and is checked before the
// next edge, so a synchronous-reset DUT fails.
// Coverage: the bench tallies a few observable events from DUT outputs (BENCH_COVER lines), and writes the
// selected instance's inputs and observed outputs to dut_trace.txt for cov_check.py, which recounts every
// cov.py bin from them (run it after vvp; it prints DUT_COVER_GAPS <n>).
// Checks: reset state at start-up and mid-run in TX and RX, register and table readback, drive pins, FIFO
// handshakes, resync timing, CRC, priority between steps, ops, attach, and MOV writes (see gen_vectors.py).
`timescale 1ns/1ps
module tb_pe_lane;
  typedef struct packed {
    logic rst_n;
    logic cfg_we;
    logic [7:0] cfg_off;
    logic [31:0] cfg_wdata;
    logic tbl_we;
    logic [6:0] tbl_idx;
    logic [9:0] tbl_wdata;
    logic op_valid;
    logic [3:0] op_code;
    logic [3:0] op_arg;
    logic halt_dis;
    logic mov_we_lsr;
    logic mov_we_crc;
    logic mov_we_state;
    logic [31:0] mov_wdata;
    logic [7:0] lin;
    logic tx_empty;
    logic [31:0] tx_head;
    logic rx_full;
  } in_t;
  typedef struct packed {
    logic [31:0] cfg_rdata;
    logic lane_cfg_set;
    logic cfg_err_set;
    logic [9:0] tbl_rdata;
    logic [3:0] flags;
    logic [3:0] lct_state;
    logic [31:0] lsr;
    logic [31:0] crc;
    logic tx_owned;
    logic rx_owned;
    logic [7:0] drv_mask;
    logic [7:0] drv_val;
    logic [7:0] drv_oe;
    logic tx_pop;
    logic rx_push;
    logic [31:0] rx_data;
    logic rx_overflow;
  } out_t;

  localparam int WinDepth = 16;
  localparam int MaxMismatch = 1000;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  in_t iv = '0;
  out_t ex;
  out_t ac;

  logic [31:0] w16_cfg_rdata;
  logic w16_lane_cfg_set;
  logic w16_cfg_err_set;
  logic [9:0] w16_tbl_rdata;
  logic [3:0] w16_flags;
  logic [3:0] w16_lct_state;
  logic [31:0] w16_lsr;
  logic [31:0] w16_crc;
  logic w16_tx_owned;
  logic w16_rx_owned;
  logic [7:0] w16_drv_mask;
  logic [7:0] w16_drv_val;
  logic [7:0] w16_drv_oe;
  logic w16_tx_pop;
  logic w16_rx_push;
  logic [31:0] w16_rx_data;
  logic w16_rx_overflow;
  logic [31:0] w8_cfg_rdata;
  logic w8_lane_cfg_set;
  logic w8_cfg_err_set;
  logic [9:0] w8_tbl_rdata;
  logic [3:0] w8_flags;
  logic [3:0] w8_lct_state;
  logic [31:0] w8_lsr;
  logic [31:0] w8_crc;
  logic w8_tx_owned;
  logic w8_rx_owned;
  logic [7:0] w8_drv_mask;
  logic [7:0] w8_drv_val;
  logic [7:0] w8_drv_oe;
  logic w8_tx_pop;
  logic w8_rx_push;
  logic [31:0] w8_rx_data;
  logic w8_rx_overflow;

  pe_lane #(.LctStates(16)) dut16 (
    .clk(clk),
    .rst_n(iv.rst_n),
    .cfg_we(iv.cfg_we),
    .cfg_off(iv.cfg_off),
    .cfg_wdata(iv.cfg_wdata),
    .tbl_we(iv.tbl_we),
    .tbl_idx(iv.tbl_idx),
    .tbl_wdata(iv.tbl_wdata),
    .op_valid(iv.op_valid),
    .op_code(iv.op_code),
    .op_arg(iv.op_arg),
    .halt_dis(iv.halt_dis),
    .mov_we_lsr(iv.mov_we_lsr),
    .mov_we_crc(iv.mov_we_crc),
    .mov_we_state(iv.mov_we_state),
    .mov_wdata(iv.mov_wdata),
    .lin(iv.lin),
    .tx_empty(iv.tx_empty),
    .tx_head(iv.tx_head),
    .rx_full(iv.rx_full),
    .cfg_rdata(w16_cfg_rdata),
    .lane_cfg_set(w16_lane_cfg_set),
    .cfg_err_set(w16_cfg_err_set),
    .tbl_rdata(w16_tbl_rdata),
    .flags(w16_flags),
    .lct_state(w16_lct_state),
    .lsr(w16_lsr),
    .crc(w16_crc),
    .tx_owned(w16_tx_owned),
    .rx_owned(w16_rx_owned),
    .drv_mask(w16_drv_mask),
    .drv_val(w16_drv_val),
    .drv_oe(w16_drv_oe),
    .tx_pop(w16_tx_pop),
    .rx_push(w16_rx_push),
    .rx_data(w16_rx_data),
    .rx_overflow(w16_rx_overflow)
  );

  pe_lane #(.LctStates(8)) dut8 (
    .clk(clk),
    .rst_n(iv.rst_n),
    .cfg_we(iv.cfg_we),
    .cfg_off(iv.cfg_off),
    .cfg_wdata(iv.cfg_wdata),
    .tbl_we(iv.tbl_we),
    .tbl_idx(iv.tbl_idx),
    .tbl_wdata(iv.tbl_wdata),
    .op_valid(iv.op_valid),
    .op_code(iv.op_code),
    .op_arg(iv.op_arg),
    .halt_dis(iv.halt_dis),
    .mov_we_lsr(iv.mov_we_lsr),
    .mov_we_crc(iv.mov_we_crc),
    .mov_we_state(iv.mov_we_state),
    .mov_wdata(iv.mov_wdata),
    .lin(iv.lin),
    .tx_empty(iv.tx_empty),
    .tx_head(iv.tx_head),
    .rx_full(iv.rx_full),
    .cfg_rdata(w8_cfg_rdata),
    .lane_cfg_set(w8_lane_cfg_set),
    .cfg_err_set(w8_cfg_err_set),
    .tbl_rdata(w8_tbl_rdata),
    .flags(w8_flags),
    .lct_state(w8_lct_state),
    .lsr(w8_lsr),
    .crc(w8_crc),
    .tx_owned(w8_tx_owned),
    .rx_owned(w8_rx_owned),
    .drv_mask(w8_drv_mask),
    .drv_val(w8_drv_val),
    .drv_oe(w8_drv_oe),
    .tx_pop(w8_tx_pop),
    .rx_push(w8_rx_push),
    .rx_data(w8_rx_data),
    .rx_overflow(w8_rx_overflow)
  );

  out_t a16;
  assign a16 = {w16_cfg_rdata, w16_lane_cfg_set, w16_cfg_err_set, w16_tbl_rdata, w16_flags, w16_lct_state, w16_lsr, w16_crc, w16_tx_owned, w16_rx_owned, w16_drv_mask, w16_drv_val, w16_drv_oe, w16_tx_pop, w16_rx_push, w16_rx_data, w16_rx_overflow};
  out_t a8;
  assign a8 = {w8_cfg_rdata, w8_lane_cfg_set, w8_cfg_err_set, w8_tbl_rdata, w8_flags, w8_lct_state, w8_lsr, w8_crc, w8_tx_owned, w8_rx_owned, w8_drv_mask, w8_drv_val, w8_drv_oe, w8_tx_pop, w8_rx_push, w8_rx_data, w8_rx_overflow};

  in_t win_i [0:WinDepth-1];
  out_t win_e [0:WinDepth-1];
  out_t win_a [0:WinDepth-1];
  int win_c [0:WinDepth-1];
  logic win_s [0:WinDepth-1];
  int fd, tfd, nread, cyc, mism, wp, filled;
  logic sel16;
  logic [31:0] mark;
  int dumped;
  int ev [0:1][0:11];
  in_t prev_i;
  out_t prev_a;
  string ev_name [0:11] = '{"tx_pop", "rx_push", "rx_overflow", "lane_cfg_set", "cfg_err_set", "tx_owned",
                           "rx_owned", "drv_mask", "underrun_flag", "event_flag", "reset_clears_tx_rx_state",
                           "reset_clears_table_read"};

  task automatic tally(input logic s, input in_t i, input out_t a, input in_t pi, input out_t pa);
    int k;
    begin
      k = s ? 1 : 0;
      if (a.tx_pop === 1'b1) ev[k][0]++;
      if (a.rx_push === 1'b1) ev[k][1]++;
      if (a.rx_overflow === 1'b1) ev[k][2]++;
      if (a.lane_cfg_set === 1'b1) ev[k][3]++;
      if (a.cfg_err_set === 1'b1) ev[k][4]++;
      if (a.tx_owned === 1'b1) ev[k][5]++;
      if (a.rx_owned === 1'b1) ev[k][6]++;
      if (a.drv_mask !== 8'h00 && a.drv_mask !== 8'hxx) ev[k][7]++;
      if (a.flags[3] === 1'b1) ev[k][8]++;
      if (a.flags[0] === 1'b1) ev[k][9]++;
      if (i.rst_n === 1'b0 && pi.rst_n === 1'b1 && (pa.lsr !== 32'h0 || pa.crc !== 32'h0 || pa.lct_state !== 4'h0)
          && a.lsr === 32'h0 && a.crc === 32'h0 && a.lct_state === 4'h0 && a.flags === 4'h6 && a.drv_mask === 8'h0)
        ev[k][10]++;
      if (i.rst_n === 1'b0 && pi.rst_n === 1'b1 && a.tbl_rdata === 10'h0 && pa.tbl_rdata !== 10'h0) ev[k][11]++;
    end
  endtask

  task automatic report_cover;
    int k, n, gaps;
    begin
      gaps = 0;
      for (k = 0; k < 2; k++)
        for (n = 0; n < 12; n++) begin
          $display("BENCH_COVER L%0d.%s %0d", k ? 16 : 8, ev_name[n], ev[k][n]);
          if (ev[k][n] == 0) gaps = gaps + 1;
        end
      $display("BENCH_COVER_GAPS %0d", gaps);
    end
  endtask

  task automatic show_diff(input out_t e, input out_t a);
    begin
      if (e.cfg_rdata !== a.cfg_rdata) $display("    cfg_rdata exp=%h act=%h", e.cfg_rdata, a.cfg_rdata);
      if (e.lane_cfg_set !== a.lane_cfg_set) $display("    lane_cfg_set exp=%h act=%h", e.lane_cfg_set, a.lane_cfg_set);
      if (e.cfg_err_set !== a.cfg_err_set) $display("    cfg_err_set exp=%h act=%h", e.cfg_err_set, a.cfg_err_set);
      if (e.tbl_rdata !== a.tbl_rdata) $display("    tbl_rdata exp=%h act=%h", e.tbl_rdata, a.tbl_rdata);
      if (e.flags !== a.flags) $display("    flags exp=%h act=%h", e.flags, a.flags);
      if (e.lct_state !== a.lct_state) $display("    lct_state exp=%h act=%h", e.lct_state, a.lct_state);
      if (e.lsr !== a.lsr) $display("    lsr exp=%h act=%h", e.lsr, a.lsr);
      if (e.crc !== a.crc) $display("    crc exp=%h act=%h", e.crc, a.crc);
      if (e.tx_owned !== a.tx_owned) $display("    tx_owned exp=%h act=%h", e.tx_owned, a.tx_owned);
      if (e.rx_owned !== a.rx_owned) $display("    rx_owned exp=%h act=%h", e.rx_owned, a.rx_owned);
      if (e.drv_mask !== a.drv_mask) $display("    drv_mask exp=%h act=%h", e.drv_mask, a.drv_mask);
      if (e.drv_val !== a.drv_val) $display("    drv_val exp=%h act=%h", e.drv_val, a.drv_val);
      if (e.drv_oe !== a.drv_oe) $display("    drv_oe exp=%h act=%h", e.drv_oe, a.drv_oe);
      if (e.tx_pop !== a.tx_pop) $display("    tx_pop exp=%h act=%h", e.tx_pop, a.tx_pop);
      if (e.rx_push !== a.rx_push) $display("    rx_push exp=%h act=%h", e.rx_push, a.rx_push);
      if (e.rx_data !== a.rx_data) $display("    rx_data exp=%h act=%h", e.rx_data, a.rx_data);
      if (e.rx_overflow !== a.rx_overflow) $display("    rx_overflow exp=%h act=%h", e.rx_overflow, a.rx_overflow);
    end
  endtask

  task automatic show_in(input in_t i);
    begin
      $display("    in : rst_n=%b cfg_we=%b cfg_off=%h cfg_wdata=%h tbl_we=%b tbl_idx=%h tbl_wdata=%h op_valid=%b op_code=%h op_arg=%h halt_dis=%b",
        i.rst_n, i.cfg_we, i.cfg_off, i.cfg_wdata, i.tbl_we, i.tbl_idx, i.tbl_wdata, i.op_valid, i.op_code, i.op_arg, i.halt_dis);
      $display("         mov_we_lsr=%b mov_we_crc=%b mov_we_state=%b mov_wdata=%h lin=%h tx_empty=%b tx_head=%h rx_full=%b",
        i.mov_we_lsr, i.mov_we_crc, i.mov_we_state, i.mov_wdata, i.lin, i.tx_empty, i.tx_head, i.rx_full);
    end
  endtask

  task automatic show_out(input string tag, input out_t o);
    begin
      $display("    %s: cfg_rdata=%h lane_cfg_set=%b cfg_err_set=%b tbl_rdata=%h flags=%h lct_state=%h lsr=%h crc=%h tx_owned=%b rx_owned=%b",
        tag, o.cfg_rdata, o.lane_cfg_set, o.cfg_err_set, o.tbl_rdata, o.flags, o.lct_state, o.lsr, o.crc, o.tx_owned, o.rx_owned);
      $display("         drv_mask=%h drv_val=%h drv_oe=%h tx_pop=%b rx_push=%b rx_data=%h rx_overflow=%b",
        o.drv_mask, o.drv_val, o.drv_oe, o.tx_pop, o.rx_push, o.rx_data, o.rx_overflow);
    end
  endtask

  task automatic dump_window;
    int k, n, p;
    begin
      $display("CHECKPOINT window: last %0d cycles up to the first mismatch (cycle numbers are vector line numbers from 0)", filled);
      for (k = 0; k < filled; k++) begin
        p = (wp + WinDepth - filled + k) % WinDepth;
        $display("  cycle %0d cfg16=%b%s", win_c[p], win_s[p], (win_e[p] !== win_a[p]) ? "  MISMATCH" : "");
        show_in(win_i[p]);
        show_out("exp", win_e[p]);
        show_out("act", win_a[p]);
      end
    end
  endtask

  logic r_sel; logic [31:0] r_mark;
  logic r_rst_n;
  logic r_cfg_we;
  logic [7:0] r_cfg_off;
  logic [31:0] r_cfg_wdata;
  logic r_tbl_we;
  logic [6:0] r_tbl_idx;
  logic [9:0] r_tbl_wdata;
  logic r_op_valid;
  logic [3:0] r_op_code;
  logic [3:0] r_op_arg;
  logic r_halt_dis;
  logic r_mov_we_lsr;
  logic r_mov_we_crc;
  logic r_mov_we_state;
  logic [31:0] r_mov_wdata;
  logic [7:0] r_lin;
  logic r_tx_empty;
  logic [31:0] r_tx_head;
  logic r_rx_full;
  logic [31:0] r_cfg_rdata;
  logic r_lane_cfg_set;
  logic r_cfg_err_set;
  logic [9:0] r_tbl_rdata;
  logic [3:0] r_flags;
  logic [3:0] r_lct_state;
  logic [31:0] r_lsr;
  logic [31:0] r_crc;
  logic r_tx_owned;
  logic r_rx_owned;
  logic [7:0] r_drv_mask;
  logic [7:0] r_drv_val;
  logic [7:0] r_drv_oe;
  logic r_tx_pop;
  logic r_rx_push;
  logic [31:0] r_rx_data;
  logic r_rx_overflow;

  task automatic read_vector;
    begin
      nread = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h", r_sel, r_mark, r_rst_n, r_cfg_we, r_cfg_off, r_cfg_wdata, r_tbl_we, r_tbl_idx, r_tbl_wdata, r_op_valid, r_op_code, r_op_arg, r_halt_dis, r_mov_we_lsr, r_mov_we_crc, r_mov_we_state, r_mov_wdata, r_lin, r_tx_empty, r_tx_head, r_rx_full, r_cfg_rdata, r_lane_cfg_set, r_cfg_err_set, r_tbl_rdata, r_flags, r_lct_state, r_lsr, r_crc, r_tx_owned, r_rx_owned, r_drv_mask, r_drv_val, r_drv_oe, r_tx_pop, r_rx_push, r_rx_data, r_rx_overflow);
    end
  endtask


  initial begin
    fd = $fopen("vectors.txt", "r");
    tfd = $fopen("dut_trace.txt", "w");
    if (fd == 0 || tfd == 0) begin
      $display("ERROR cannot open vectors.txt or dut_trace.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    mism = 0;
    cyc = 0;
    wp = 0;
    filled = 0;
    dumped = 0;
    prev_i = '0;
    prev_a = '0;
    for (cyc = 0; cyc < 24; cyc++) ev[cyc / 12][cyc % 12] = 0;
    cyc = 0;
    @(posedge clk);
    read_vector();
    while (nread == 38 && mism < MaxMismatch) begin
      #1;
      iv = {r_rst_n, r_cfg_we, r_cfg_off, r_cfg_wdata, r_tbl_we, r_tbl_idx, r_tbl_wdata, r_op_valid, r_op_code, r_op_arg, r_halt_dis, r_mov_we_lsr, r_mov_we_crc, r_mov_we_state, r_mov_wdata, r_lin, r_tx_empty, r_tx_head, r_rx_full};
      ex = {r_cfg_rdata, r_lane_cfg_set, r_cfg_err_set, r_tbl_rdata, r_flags, r_lct_state, r_lsr, r_crc, r_tx_owned, r_rx_owned, r_drv_mask, r_drv_val, r_drv_oe, r_tx_pop, r_rx_push, r_rx_data, r_rx_overflow};
      sel16 = r_sel;
      mark = r_mark;
      #7;
      ac = sel16 ? a16 : a8;
      win_i[wp] = iv;
      win_e[wp] = ex;
      win_a[wp] = ac;
      win_c[wp] = cyc;
      win_s[wp] = sel16;
      wp = (wp + 1) % WinDepth;
      if (filled < WinDepth) filled = filled + 1;
      tally(sel16, iv, ac, prev_i, prev_a);
      prev_i = iv;
      prev_a = ac;
      $fdisplay(tfd, "%h %h %h %h", sel16, mark, iv, ac);
      if (ac !== ex) begin
        mism = mism + 1;
        if (mism <= 10) begin
          $display("MISMATCH #%0d at cycle %0d (cfg16=%b)", mism, cyc, sel16);
          show_diff(ex, ac);
        end
        if (dumped == 0) begin
          dump_window();
          dumped = 1;
        end
      end
      cyc = cyc + 1;
      @(posedge clk);
      read_vector();
    end
    if (mism >= MaxMismatch) $display("ABORT mismatch cap %0d reached at cycle %0d", MaxMismatch, cyc);
    $display("CYCLES %0d", cyc);
    $fclose(fd);
    $fclose(tfd);
    report_cover();
    $display("MISMATCHES %0d", mism);
    $finish;
  end
endmodule
