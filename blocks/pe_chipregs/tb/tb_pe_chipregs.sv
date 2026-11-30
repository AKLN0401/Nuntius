// Replays vectors.txt into pe_chipregs and compares every output every cycle with !==.
// Covers: ERR sticky/clear/race, IRQ set/clear/host-pending timing, TIME, STATUS, LEVELS,
// register map and reserved offsets, mid-run asynchronous reset. Columns (hex):
//   in:  rst_n cfg_we cfg_off cfg_wdata err_set irq_set0 irq_clr0 irq_set1 irq_clr1
//        running tx_full rx_empty tx_level0 rx_level0 tx_level1 rx_level1
//   out: cfg_rdata irq status levels timestamp
// Inputs change on the falling edge; outputs are sampled 4 time units later, before the rising edge.
`timescale 1ns/1ps
module tb_pe_chipregs;
  localparam int WIN = 8;
  localparam int MAX_MISMATCH = 10;
  localparam int FifoLevelW = 3;

  logic clk = 1'b1;
  logic rst_n = 1'b1;
  logic cfg_we = 1'b0;
  logic [11:0] cfg_off = '0;
  logic [31:0] cfg_wdata = '0;
  logic [10:0] err_set = '0;
  logic [7:0] irq_set0 = '0, irq_clr0 = '0, irq_set1 = '0, irq_clr1 = '0;
  logic [1:0] running = '0, tx_full = '0, rx_empty = '0;
  logic [FifoLevelW-1:0] tx_level0 = '0, rx_level0 = '0, tx_level1 = '0, rx_level1 = '0;
  logic [31:0] cfg_rdata, timestamp;
  logic [7:0] irq, status;
  logic [15:0] levels;

  pe_chipregs #(.FifoLevelW(FifoLevelW)) dut (
    .clk(clk), .rst_n(rst_n), .cfg_we(cfg_we), .cfg_off(cfg_off), .cfg_wdata(cfg_wdata),
    .cfg_rdata(cfg_rdata), .err_set(err_set), .irq_set0(irq_set0), .irq_clr0(irq_clr0),
    .irq_set1(irq_set1), .irq_clr1(irq_clr1), .irq(irq), .running(running), .tx_full(tx_full),
    .rx_empty(rx_empty), .tx_level0(tx_level0), .rx_level0(rx_level0), .tx_level1(tx_level1),
    .rx_level1(rx_level1), .status(status), .levels(levels), .timestamp(timestamp)
  );

  always #5 clk = ~clk;

  string w_in [WIN];
  string w_exp [WIN];
  string w_act [WIN];
  integer w_cyc [WIN];
  integer fd, rc, cyc, n_mis, filled;

  logic e_rst_n, e_we;
  logic [11:0] e_off;
  logic [31:0] e_wdata, e_rdata, e_ts;
  logic [10:0] e_err;
  logic [7:0] e_s0, e_c0, e_s1, e_c1, e_irq, e_status;
  logic [3:0] e_run, e_full, e_empty, e_tl0, e_rl0, e_tl1, e_rl1;
  logic [15:0] e_levels;

  task automatic show(input integer slot);
    $display("  cyc %0d in: %s", w_cyc[slot], w_in[slot]);
    $display("          exp: %s", w_exp[slot]);
    $display("          act: %s", w_act[slot]);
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
      rc = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h",
                   e_rst_n, e_we, e_off, e_wdata, e_err, e_s0, e_c0, e_s1, e_c1,
                   e_run, e_full, e_empty, e_tl0, e_rl0, e_tl1, e_rl1,
                   e_rdata, e_irq, e_status, e_levels, e_ts);
      if (rc != 21) break;
      @(negedge clk);
      rst_n = e_rst_n; cfg_we = e_we; cfg_off = e_off; cfg_wdata = e_wdata; err_set = e_err;
      irq_set0 = e_s0; irq_clr0 = e_c0; irq_set1 = e_s1; irq_clr1 = e_c1;
      running = e_run[1:0]; tx_full = e_full[1:0]; rx_empty = e_empty[1:0];
      tx_level0 = e_tl0[FifoLevelW-1:0]; rx_level0 = e_rl0[FifoLevelW-1:0];
      tx_level1 = e_tl1[FifoLevelW-1:0]; rx_level1 = e_rl1[FifoLevelW-1:0];
      #4;
      w_in[cyc % WIN] = $sformatf("rst_n=%h we=%h off=%03h wdata=%08h err_set=%03h set0=%02h clr0=%02h set1=%02h clr1=%02h run=%h full=%h empty=%h lv=%h/%h/%h/%h",
                                  e_rst_n, e_we, e_off, e_wdata, e_err, e_s0, e_c0, e_s1, e_c1,
                                  e_run[1:0], e_full[1:0], e_empty[1:0], e_tl0[2:0], e_rl0[2:0], e_tl1[2:0], e_rl1[2:0]);
      w_exp[cyc % WIN] = $sformatf("rdata=%08h irq=%02h status=%02h levels=%04h ts=%08h",
                                   e_rdata, e_irq, e_status, e_levels, e_ts);
      w_act[cyc % WIN] = $sformatf("rdata=%08h irq=%02h status=%02h levels=%04h ts=%08h",
                                   cfg_rdata, irq, status, levels, timestamp);
      w_cyc[cyc % WIN] = cyc;
      cyc = cyc + 1;
      if (filled < WIN) filled = filled + 1;
      if (cfg_rdata !== e_rdata || irq !== e_irq || status !== e_status ||
          levels !== e_levels || timestamp !== e_ts) begin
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
