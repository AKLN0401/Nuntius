// Replays vectors.txt into pe_crossbar and compares every output every cycle with !==.
// Covers: register map and reserved offsets, error flag, lin mapping, pad flop capture,
// mid-run asynchronous reset. Columns (hex):
//   in:  rst_n cfg_we cfg_off cfg_wdata pad_in val0 oe0 val1 oe1
//   out: cfg_rdata cfg_err_set lin0 lin1 uo uio_out uio_oe
// Inputs change on the falling edge; outputs are sampled 4 time units later, before the rising edge.
`timescale 1ns/1ps
module tb_pe_crossbar;
  localparam int IN_W = 1 + 1 + 12 + 32 + 13 + 32;
  localparam int OUT_W = 32 + 1 + 8 + 8 + 7 + 8 + 8;
  localparam int WIN = 8;
  localparam int MAX_MISMATCH = 10;

  logic clk = 1'b1;
  logic rst_n = 1'b1;
  logic cfg_we = 1'b0;
  logic [11:0] cfg_off = '0;
  logic [31:0] cfg_wdata = '0;
  logic [12:0] pad_in = '0;
  logic [7:0] val0 = '0, oe0 = '0, val1 = '0, oe1 = '0;
  logic [31:0] cfg_rdata;
  logic cfg_err_set;
  logic [7:0] lin0, lin1, uio_out, uio_oe;
  logic [6:0] uo;

  pe_crossbar dut (
    .clk(clk), .rst_n(rst_n), .cfg_we(cfg_we), .cfg_off(cfg_off), .cfg_wdata(cfg_wdata),
    .cfg_rdata(cfg_rdata), .cfg_err_set(cfg_err_set), .pad_in(pad_in), .lin0(lin0), .lin1(lin1),
    .val0(val0), .oe0(oe0), .val1(val1), .oe1(oe1), .uo(uo), .uio_out(uio_out), .uio_oe(uio_oe)
  );

  always #5 clk = ~clk;

  logic [IN_W-1:0] w_in [WIN];
  logic [OUT_W-1:0] w_exp [WIN];
  logic [OUT_W-1:0] w_act [WIN];
  integer w_cyc [WIN];
  integer fd, rc, cyc, n_mis, filled;

  logic [IN_W-1:0] v_in;
  logic [OUT_W-1:0] v_exp, v_act;
  logic e_rst_n, e_we;
  logic [11:0] e_off;
  logic [31:0] e_wdata, e_rdata;
  logic [12:0] e_pad;
  logic [7:0] e_v0, e_o0, e_v1, e_o1, e_lin0, e_lin1, e_uio, e_uioe;
  logic e_err;
  logic [6:0] e_uo;

  task automatic show(input integer slot);
    logic [IN_W-1:0] i;
    logic [OUT_W-1:0] x, a;
    i = w_in[slot]; x = w_exp[slot]; a = w_act[slot];
    $display("  cyc %0d in: rst_n=%h we=%h off=%03h wdata=%08h pad_in=%04h val0=%02h oe0=%02h val1=%02h oe1=%02h",
             w_cyc[slot], i[IN_W-1], i[IN_W-2], i[IN_W-3 -: 12], i[IN_W-15 -: 32], i[IN_W-47 -: 13],
             i[31:24], i[23:16], i[15:8], i[7:0]);
    $display("          exp: rdata=%08h err=%h lin0=%02h lin1=%02h uo=%02h uio=%02h uioe=%02h",
             x[OUT_W-1 -: 32], x[OUT_W-33], x[38:31], x[30:23], x[22:16], x[15:8], x[7:0]);
    $display("          act: rdata=%08h err=%h lin0=%02h lin1=%02h uo=%02h uio=%02h uioe=%02h",
             a[OUT_W-1 -: 32], a[OUT_W-33], a[38:31], a[30:23], a[22:16], a[15:8], a[7:0]);
  endtask

  task automatic dump_window;
    integer j, slot;
    for (j = (filled < WIN ? filled : WIN); j >= 1; j = j - 1) begin
      slot = (cyc - j + WIN * 4) % WIN;
      show(slot);
    end
  endtask

  initial begin
    n_mis = 0;
    cyc = 0;
    filled = 0;
    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    forever begin
      rc = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h",
                   e_rst_n, e_we, e_off, e_wdata, e_pad, e_v0, e_o0, e_v1, e_o1,
                   e_rdata, e_err, e_lin0, e_lin1, e_uo, e_uio, e_uioe);
      if (rc != 16) break;
      @(negedge clk);
      rst_n = e_rst_n; cfg_we = e_we; cfg_off = e_off; cfg_wdata = e_wdata; pad_in = e_pad;
      val0 = e_v0; oe0 = e_o0; val1 = e_v1; oe1 = e_o1;
      #4;
      v_in = {e_rst_n, e_we, e_off, e_wdata, e_pad, e_v0, e_o0, e_v1, e_o1};
      v_exp = {e_rdata, e_err, e_lin0, e_lin1, e_uo, e_uio, e_uioe};
      v_act = {cfg_rdata, cfg_err_set, lin0, lin1, uo, uio_out, uio_oe};
      // cfg_err_set is undefined by the spec during a reset cycle
      if (!e_rst_n) v_act[OUT_W-33] = v_exp[OUT_W-33];
      w_in[cyc % WIN] = v_in;
      w_exp[cyc % WIN] = v_exp;
      w_act[cyc % WIN] = v_act;
      w_cyc[cyc % WIN] = cyc;
      cyc = cyc + 1;
      if (filled < WIN) filled = filled + 1;
      if (v_act !== v_exp) begin
        n_mis = n_mis + 1;
        if (n_mis == 1) begin
          $display("FIRST MISMATCH at cycle %0d; window (oldest first):", cyc - 1);
          dump_window;
        end else begin
          $display("MISMATCH at cycle %0d", cyc - 1);
          show((cyc - 1) % WIN);
        end
        if (n_mis >= MAX_MISMATCH) begin
          $display("too many mismatches, stopping");
          break;
        end
      end
    end
    $display("CYCLES %0d", cyc);
    $display("MISMATCHES %0d", n_mis);
    $finish;
  end
endmodule
