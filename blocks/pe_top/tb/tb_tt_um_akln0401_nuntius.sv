// Chip-level lockstep scoreboard for tt_um_akln0401_nuntius.
// Replays tb/vectors.txt (written by gen_vectors.py from model.py) cycle by cycle. Compared with !== every
// cycle: uo_out, uio_out, uio_oe, u_regs.err_q, u_regs.irq and the four FIFO levels. The pad rst_n changes
// asynchronously to clk at the phase given per line (0.1 to 9.5 ns after the rising edge that starts the
// cycle, so shortly after and shortly before an edge are both exercised); every output is sampled 9.8 ns after
// that edge, just before the next one.
// Parameters FIFO_DEPTH and LCT_STATES select the DUT configuration and must match gen_vectors.py.
// The file is "VECTORS <n>", n cycle lines, then "END"; a short, garbled or over-long file counts as a mismatch.
//
// vectors.txt columns (hex, one line per clock cycle):
//   rst_n rst_ph ui_in env_drv env_val env_low env_lb | uo_out uio_out uio_oe err irq levels | strobes addr wdata
//   rst_ph = time of the rst_n change in units of 0.1 ns after the rising edge starting the cycle (1..95)
//   levels = {rx1, tx1, rx0, tx0}, one hex digit each; strobes {we, re, pop, host_err} (display only)
//   uio_in per pin n: uio_out[n] if uio_oe[n], else 0 if env_low[n], else uio_out[n-1] if env_lb[n] (n >= 1),
//   else env_val[n] if env_drv[n], else 1.
`timescale 1ns/1ps
module tb_tt_um_akln0401_nuntius;
  parameter int FIFO_DEPTH = 4;
  parameter int LCT_STATES = 8;

  localparam int WINDOW = 24;
  localparam real SAMPLE_NS = 9.8;
  localparam int MAX_REPORTS = 10;

  logic        clk = 1'b0;
  logic        rst_n = 1'b0;
  logic [7:0]  ui_in = 8'h00;
  logic [7:0]  uio_in;
  logic [7:0]  uo_out, uio_out, uio_oe;
  logic [7:0]  env_drv = 8'h00, env_val = 8'h00, env_low = 8'h00, env_lb = 8'h00;

  always #5 clk = ~clk;

  tt_um_akln0401_nuntius #(.FifoDepth(FIFO_DEPTH), .LctStates(LCT_STATES)) dut (
    .ui_in(ui_in), .uo_out(uo_out), .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
    .ena(1'b1), .clk(clk), .rst_n(rst_n)
  );

  always_comb begin
    for (int n = 0; n < 8; n++) begin
      if (uio_oe[n] === 1'b1)       uio_in[n] = uio_out[n];
      else if (env_low[n])          uio_in[n] = 1'b0;
      else if (n >= 1 && env_lb[n]) uio_in[n] = uio_out[n-1];
      else if (env_drv[n])          uio_in[n] = env_val[n];
      else                          uio_in[n] = 1'b1;
    end
  end

  logic [10:0] act_err;
  logic [7:0]  act_irq;
  logic [3:0]  act_tx0, act_rx0, act_tx1, act_rx1;
  logic [15:0] act_levels;
  assign act_err = dut.u_regs.err_q;
  assign act_irq = dut.u_regs.irq;
  assign act_tx0 = dut.u_txf0.level;
  assign act_rx0 = dut.u_rxf0.level;
  assign act_tx1 = dut.u_txf1.level;
  assign act_rx1 = dut.u_rxf1.level;
  assign act_levels = {act_rx1, act_tx1, act_rx0, act_tx0};

  // checkpoint window
  int          w_cycle  [WINDOW];
  logic [7:0]  w_rst    [WINDOW];
  logic [7:0]  w_ph     [WINDOW];
  logic [7:0]  w_ui     [WINDOW];
  logic [7:0]  w_uio_in [WINDOW];
  logic [7:0]  w_e_uo   [WINDOW];
  logic [7:0]  w_a_uo   [WINDOW];
  logic [7:0]  w_e_uio  [WINDOW];
  logic [7:0]  w_a_uio  [WINDOW];
  logic [7:0]  w_e_oe   [WINDOW];
  logic [7:0]  w_a_oe   [WINDOW];
  logic [10:0] w_e_err  [WINDOW];
  logic [10:0] w_a_err  [WINDOW];
  logic [7:0]  w_e_irq  [WINDOW];
  logic [7:0]  w_a_irq  [WINDOW];
  logic [15:0] w_e_lv   [WINDOW];
  logic [15:0] w_a_lv   [WINDOW];
  logic [3:0]  w_strobe [WINDOW];
  logic [15:0] w_addr   [WINDOW];
  logic [31:0] w_wdata  [WINDOW];
  logic        w_bad    [WINDOW];

  int fd, nf, nh, cycle, expected, mismatches, reports, wpos, filled;
  int seed;
  logic [7:0]  l_rst, l_ph, l_ui, l_drv, l_val, l_low, l_lb, l_uo, l_uio, l_oe, l_irq;
  logic [15:0] l_err, l_lv, l_addr;
  logic [3:0]  l_strobe;
  logic [31:0] l_wdata;
  logic        bad;
  string       tag;

  real ph_ns;

  task automatic apply_inputs();
    ui_in = l_ui; env_drv = l_drv; env_val = l_val; env_low = l_low; env_lb = l_lb;
  endtask

  task automatic dump_window(input int n_valid);
    int idx;
    $display("---- checkpoint window (oldest first; first mismatch at cycle %0d) ----", cycle);
    for (int k = n_valid; k > 0; k--) begin
      idx = (wpos - k + 2 * WINDOW) % WINDOW;
      $display("cyc %0d %s rst_n=%b@%0d.%0dns ui_in=%02h uio_in=%02h strobes(we,re,pop,err)=%b addr=%04h wdata=%08h",
               w_cycle[idx], w_bad[idx] ? "BAD" : "ok ", w_rst[idx][0], w_ph[idx] / 10, w_ph[idx] % 10, w_ui[idx], w_uio_in[idx],
               w_strobe[idx], w_addr[idx], w_wdata[idx]);
      $display("      uo  exp=%02h act=%02h | uio_out exp=%02h act=%02h | uio_oe exp=%02h act=%02h",
               w_e_uo[idx], w_a_uo[idx], w_e_uio[idx], w_a_uio[idx], w_e_oe[idx], w_a_oe[idx]);
      $display("      err exp=%03h act=%03h | irq exp=%02h act=%02h | levels{rx1,tx1,rx0,tx0} exp=%04h act=%04h",
               w_e_err[idx], w_a_err[idx], w_e_irq[idx], w_a_irq[idx], w_e_lv[idx], w_a_lv[idx]);
    end
  endtask

  initial begin
    if (!$value$plusargs("SEED=%d", seed)) seed = -1;
    $display("SEED %0d (replay: SEED=<n> make sim) FifoDepth=%0d LctStates=%0d", seed, FIFO_DEPTH, LCT_STATES);
    if ($test$plusargs("dump")) begin
      $dumpfile("tb_tt_um_akln0401_nuntius.vcd");
      $dumpvars(0, tb_tt_um_akln0401_nuntius);
    end
    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("ERROR cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    cycle = 0; mismatches = 0; reports = 0; wpos = 0; filled = 0;
    nh = $fscanf(fd, "VECTORS %d\n", expected);
    if (nh != 1) begin
      $display("ERROR vectors.txt has no VECTORS header");
      $display("MISMATCHES 1");
      $finish;
    end
    // Every cycle starts at a rising clock edge (the first at t=5, rst_n low since t=0). Inputs change 1 ns after
    // it, rst_n at its line's phase, outputs are sampled at SAMPLE_NS.
    while (cycle < expected) begin
      nf = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h\n",
                   l_rst, l_ph, l_ui, l_drv, l_val, l_low, l_lb, l_uo, l_uio, l_oe, l_err, l_irq, l_lv,
                   l_strobe, l_addr, l_wdata);
      if (nf != 16 || l_ph < 1 || l_ph > 95) begin
        $display("ERROR vectors.txt line for cycle %0d is malformed or missing (%0d of 16 fields, rst_ph %0d)", cycle, nf, l_ph);
        mismatches++;
        break;
      end
      @(posedge clk);
      ph_ns = l_ph / 10.0;
      if (ph_ns < 1.0) begin
        #(ph_ns) rst_n = l_rst[0];
        #(1.0 - ph_ns) apply_inputs();
        #(SAMPLE_NS - 1.0);
      end else begin
        #1.0 apply_inputs();
        #(ph_ns - 1.0) rst_n = l_rst[0];
        #(SAMPLE_NS - ph_ns);
      end
      bad = (uo_out !== l_uo) || (uio_out !== l_uio) || (uio_oe !== l_oe) ||
            (act_err !== l_err[10:0]) || (act_irq !== l_irq) || (act_levels !== l_lv);
      w_cycle[wpos] = cycle;   w_rst[wpos] = l_rst;     w_ph[wpos] = l_ph;     w_ui[wpos] = l_ui;      w_uio_in[wpos] = uio_in;
      w_e_uo[wpos] = l_uo;     w_a_uo[wpos] = uo_out;   w_e_uio[wpos] = l_uio;  w_a_uio[wpos] = uio_out;
      w_e_oe[wpos] = l_oe;     w_a_oe[wpos] = uio_oe;   w_e_err[wpos] = l_err[10:0]; w_a_err[wpos] = act_err;
      w_e_irq[wpos] = l_irq;   w_a_irq[wpos] = act_irq; w_e_lv[wpos] = l_lv;    w_a_lv[wpos] = act_levels;
      w_strobe[wpos] = l_strobe; w_addr[wpos] = l_addr; w_wdata[wpos] = l_wdata; w_bad[wpos] = bad;
      wpos = (wpos + 1) % WINDOW;
      if (filled < WINDOW) filled++;
      if (bad) begin
        mismatches++;
        if (mismatches == 1) dump_window(filled);
        else if (reports < MAX_REPORTS) begin
          reports++;
          $display("MISMATCH cycle %0d uo %02h/%02h uio %02h/%02h oe %02h/%02h err %03h/%03h irq %02h/%02h lv %04h/%04h (exp/act)",
                   cycle, l_uo, uo_out, l_uio, uio_out, l_oe, uio_oe, l_err[10:0], act_err, l_irq, act_irq, l_lv, act_levels);
        end
      end
      cycle++;
      if (mismatches > 200) begin
        $display("ABORT: more than 200 mismatching cycles");
        break;
      end
    end
    if (cycle == expected) begin
      nh = $fscanf(fd, "%s", tag);
      if (nh != 1 || tag != "END") begin
        $display("ERROR vectors.txt does not end with END after %0d cycles", expected);
        mismatches++;
      end
    end
    if (cycle != expected) $display("ERROR ran %0d of %0d cycles", cycle, expected);
    if (mismatches > 1 + reports) $display("SUPPRESSED %0d further MISMATCH reports (limit MAX_REPORTS)", mismatches - 1 - reports);
    $display("CYCLES %0d", cycle);
    $display("MISMATCHES %0d", mismatches);
    $finish;
  end
endmodule
