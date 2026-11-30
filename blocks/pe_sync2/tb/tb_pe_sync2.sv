// Replays vectors.txt into pe_sync2 (Width 1 and Width 13) and compares every cycle with !==.
// Covers two-cycle latency, reset state, held reset, and an asynchronous reset asserted
// between clock edges, checked before the next edge.
// vectors.txt columns (hex): rst_n pulse d1 d13 q1 q13 m1 m13
`timescale 1ns/10ps
module tb_pe_sync2;
  localparam int WIN = 8;
  localparam int CAP = 10;

  logic clk = 1'b0;
  logic rst_n;
  logic        d1;
  logic [12:0] d13;
  logic        q1;
  logic [12:0] q13;

  pe_sync2 #(.Width(1))  u1  (.clk(clk), .rst_n(rst_n), .d(d1),  .q(q1));
  pe_sync2 #(.Width(13)) u13 (.clk(clk), .rst_n(rst_n), .d(d13), .q(q13));

  always #5 clk = ~clk;

  integer fd, rc, cyc, mism, seed_arg;
  integer v_rst, v_pulse, v_d1, v_d13, v_q1, v_q13, v_m1, v_m13;

  // checkpoint window
  integer w_cyc  [0:WIN-1];
  integer w_kind [0:WIN-1];   // 0 after edge, 1 after async pulse
  integer w_rst  [0:WIN-1];
  integer w_d1   [0:WIN-1];
  integer w_d13  [0:WIN-1];
  integer w_e1   [0:WIN-1];
  integer w_e13  [0:WIN-1];
  logic [12:0] w_a1  [0:WIN-1];
  logic [12:0] w_a13 [0:WIN-1];
  integer wn;

  task automatic record(input integer kind, input integer e1, input integer e13);
    integer s;
    begin
      s = wn % WIN;
      w_cyc[s] = cyc; w_kind[s] = kind; w_rst[s] = (kind == 1) ? 0 : v_rst;
      w_d1[s] = v_d1; w_d13[s] = v_d13; w_e1[s] = e1; w_e13[s] = e13;
      w_a1[s] = {12'b0, q1}; w_a13[s] = q13;
      wn = wn + 1;
    end
  endtask

  task automatic dump_window;
    integer i, s, start;
    begin
      $display("--- checkpoint window (oldest first) ---");
      start = (wn > WIN) ? wn - WIN : 0;
      for (i = start; i < wn; i = i + 1) begin
        s = i % WIN;
        $display("cyc %0d %s rst_n=%0d d1=%0h d13=%04h | exp q1=%0h q13=%04h | act q1=%b q13=%b",
                 w_cyc[s], w_kind[s] ? "post-pulse" : "post-edge ", w_rst[s], w_d1[s], w_d13[s],
                 w_e1[s], w_e13[s], w_a1[s][0], w_a13[s]);
      end
      $display("--- end window ---");
    end
  endtask

  task automatic check(input integer kind, input integer e1, input integer e13);
    logic [12:0] x13;
    logic        x1;
    begin
      x1 = e1[0];
      x13 = e13[12:0];
      record(kind, e1, e13);
      if (q1 !== x1 || q13 !== x13) begin
        mism = mism + 1;
        if (mism == 1) dump_window;
        else $display("MISMATCH cyc %0d kind %0d exp %0h/%04h act %b/%b", cyc, kind, e1, e13, q1, q13);
        if (mism >= CAP) begin
          $display("ABORT: mismatch cap reached");
          $display("MISMATCHES %0d", mism);
          $finish;
        end
      end
    end
  endtask

  initial begin
    mism = 0; cyc = 0; wn = 0;
    rst_n = 1'b1; d1 = 1'b0; d13 = 13'b0;
    #2 rst_n = 1'b0;
    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    rc = $fscanf(fd, "%h %h %h %h %h %h %h %h", v_rst, v_pulse, v_d1, v_d13, v_q1, v_q13, v_m1, v_m13);
    while (rc == 8) begin
      @(negedge clk);
      rst_n = v_rst[0]; d1 = v_d1[0]; d13 = v_d13[12:0];
      @(posedge clk);
      #1;
      check(0, v_q1, v_q13);
      if (v_pulse) begin
        #1 rst_n = 1'b0;
        #1;
        check(1, v_m1, v_m13);
        #1 rst_n = v_rst[0];
      end
      cyc = cyc + 1;
      rc = $fscanf(fd, "%h %h %h %h %h %h %h %h", v_rst, v_pulse, v_d1, v_d13, v_q1, v_q13, v_m1, v_m13);
    end
    $display("CYCLES %0d", cyc);
    $display("MISMATCHES %0d", mism);
    $finish;
  end
endmodule
