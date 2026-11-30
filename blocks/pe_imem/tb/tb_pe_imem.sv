// Replays vectors.txt into pe_imem and compares rdata with !== every cycle, where the
// expectation is known (reads of never-written addresses are skipped). exp_valid 2 expects X:
// writes and idles after an unwritten read must leave rdata X.
// Covers read latency 1, hold across idles and writes, write-then-read, full address sweep.
// Also checks rdata stays stable right after inputs change (no combinational path).
// vectors.txt columns (hex): en we addr wdata exp_valid(0 skip,1 cmp,2 X) exp_rdata
`timescale 1ns/10ps
module tb_pe_imem;
  localparam int WIN = 8;
  localparam int CAP = 10;

  logic        clk = 1'b0;
  logic        en, we;
  logic [7:0]  addr;
  logic [31:0] wdata;
  logic [31:0] rdata;

  pe_imem dut (.clk(clk), .en(en), .we(we), .addr(addr), .wdata(wdata), .rdata(rdata));

  always #5 clk = ~clk;

  integer fd, rc, cyc, mism;
  integer v_en, v_we, v_addr, v_wdata, v_valid, v_exp;
  integer p_valid, p_exp;

  integer w_cyc   [0:WIN-1];
  integer w_kind  [0:WIN-1];   // 0 after edge, 1 stability check after inputs change
  integer w_en    [0:WIN-1];
  integer w_we    [0:WIN-1];
  integer w_addr  [0:WIN-1];
  integer w_wdata [0:WIN-1];
  integer w_valid [0:WIN-1];
  integer w_exp   [0:WIN-1];
  logic [31:0] w_act [0:WIN-1];
  integer wn;

  task automatic check(input integer kind, input integer valid, input integer expv);
    integer s, i, start;
    logic [31:0] x;
    begin
      x = expv[31:0];
      s = wn % WIN;
      w_cyc[s] = cyc; w_kind[s] = kind; w_en[s] = v_en; w_we[s] = v_we; w_addr[s] = v_addr;
      w_wdata[s] = v_wdata; w_valid[s] = valid; w_exp[s] = expv; w_act[s] = rdata;
      wn = wn + 1;
      if ((valid == 1 && rdata !== x) || (valid == 2 && rdata !== 32'bx)) begin
        mism = mism + 1;
        if (mism == 1) begin
          $display("--- checkpoint window (oldest first) ---");
          start = (wn > WIN) ? wn - WIN : 0;
          for (i = start; i < wn; i = i + 1) begin
            s = i % WIN;
            $display("cyc %0d %s en=%0d we=%0d addr=%02h wdata=%08h | exp=%08h | act=%h",
                     w_cyc[s], w_kind[s] ? "pre-edge " : "post-edge", w_en[s], w_we[s], w_addr[s],
                     w_wdata[s], w_exp[s], w_act[s]);
          end
          $display("--- end window ---");
        end else
          $display("MISMATCH cyc %0d kind %0d exp=%08h act=%h", cyc, kind, x, rdata);
        if (mism >= CAP) begin
          $display("ABORT: mismatch cap reached");
          $display("MISMATCHES %0d", mism);
          $finish;
        end
      end
    end
  endtask

  initial begin
    mism = 0; cyc = 0; wn = 0; p_valid = 0; p_exp = 0;
    en = 1'b0; we = 1'b0; addr = 8'h0; wdata = 32'h0;
    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    rc = $fscanf(fd, "%h %h %h %h %h %h", v_en, v_we, v_addr, v_wdata, v_valid, v_exp);
    while (rc == 6) begin
      @(negedge clk);
      en = v_en[0]; we = v_we[0]; addr = v_addr[7:0]; wdata = v_wdata[31:0];
      #1;
      check(1, p_valid, p_exp);
      @(posedge clk);
      #1;
      check(0, v_valid, v_exp);
      p_valid = v_valid; p_exp = v_exp;
      cyc = cyc + 1;
      rc = $fscanf(fd, "%h %h %h %h %h %h", v_en, v_we, v_addr, v_wdata, v_valid, v_exp);
    end
    $display("CYCLES %0d", cyc);
    $display("MISMATCHES %0d", mism);
    $finish;
  end
endmodule
