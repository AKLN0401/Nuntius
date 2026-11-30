// Replay bench for pe_engine: reads vectors.txt (written by gen_vectors.py from model.py) and
// compares every cycle against the DUT with !==. Covers all spec corners the vectors exercise:
// every opcode and condition, stalls, delays, side-set, wait timeouts, host strobes gated on
// running_end, single step, halt, reset between clock edges at start-up and mid-run.
//
// vectors.txt line 1: "# SEED <n>", line 2: column names, then one row per cycle with hex columns.
//   inputs : rst_n reg_we reg_off reg_wdata imem_we imem_re imem_idx imem_wdata lin tx_empty
//            tx_head rx_full otx_full levels lane_flags lane_state lane_lsr lane_crc
//            lane_tx_owned lane_rx_owned irq timestamp
//   outputs: reg_rdata imem_rdata chk_imem running running_end err_imem_wr_run err_cfg
//            err_illegal err_bad_div err_fifo_own err_rx_overflow err_tx_overflow out_val out_oe
//            tx_pop rx_push rx_data otx_push otx_data lane_op_valid lane_op_code lane_op_arg
//            halt_dis mov_we_lsr mov_we_crc mov_we_state mov_wdata irq_set irq_clr pc exec_tick
//            imem_word
// Timing: inputs change at the falling clock edge (rst_n included, so reset asserts between
// clock edges); outputs are sampled 1 ns before the rising edge that ends the cycle.
// chk_imem, exec_tick, and rx_push/otx_push qualify imem_rdata, u_imem.rdata, and the data ports.
// pc is compared only when compiled with -DPE_PC=<hierarchical path of the PC register>.
`timescale 1ns/1ps

module tb_pe_engine;
  localparam int WIN = 16;
  localparam int CAP = 20;
  localparam int NB = 99;

  typedef struct packed {
    logic rst_n, reg_we;
    logic [7:0] reg_off;
    logic [31:0] reg_wdata;
    logic imem_we, imem_re;
    logic [7:0] imem_idx;
    logic [31:0] imem_wdata;
    logic [7:0] lin;
    logic tx_empty;
    logic [31:0] tx_head;
    logic rx_full, otx_full;
    logic [15:0] levels;
    logic [3:0] lane_flags, lane_state;
    logic [31:0] lane_lsr, lane_crc;
    logic lane_tx_owned, lane_rx_owned;
    logic [7:0] irq;
    logic [31:0] timestamp;
  } in_t;

  typedef struct packed {
    logic [31:0] reg_rdata, imem_rdata;
    logic chk_imem, running, running_end;
    logic err_imem_wr_run, err_cfg, err_illegal, err_bad_div, err_fifo_own, err_rx_overflow, err_tx_overflow;
    logic [7:0] out_val, out_oe;
    logic tx_pop, rx_push;
    logic [31:0] rx_data;
    logic otx_push;
    logic [31:0] otx_data;
    logic lane_op_valid;
    logic [3:0] lane_op_code, lane_op_arg;
    logic halt_dis, mov_we_lsr, mov_we_crc, mov_we_state;
    logic [31:0] mov_wdata;
    logic [7:0] irq_set, irq_clr, pc;
    logic exec_tick;
    logic [31:0] imem_word;
  } out_t;

  logic clk = 1'b1;
  always #5 clk = ~clk;

  in_t drv;

  logic [31:0] reg_rdata, imem_rdata, rx_data, otx_data, mov_wdata;
  logic running, running_end, err_imem_wr_run, err_cfg, err_illegal, err_bad_div, err_fifo_own;
  logic err_rx_overflow, err_tx_overflow, tx_pop, rx_push, otx_push, lane_op_valid, halt_dis;
  logic mov_we_lsr, mov_we_crc, mov_we_state;
  logic [7:0] out_val, out_oe, irq_set, irq_clr;
  logic [3:0] lane_op_code, lane_op_arg;

  pe_engine dut (
    .clk(clk), .rst_n(drv.rst_n),
    .reg_we(drv.reg_we), .reg_off(drv.reg_off), .reg_wdata(drv.reg_wdata), .reg_rdata(reg_rdata),
    .imem_we(drv.imem_we), .imem_re(drv.imem_re), .imem_idx(drv.imem_idx),
    .imem_wdata(drv.imem_wdata), .imem_rdata(imem_rdata),
    .running(running), .running_end(running_end),
    .err_imem_wr_run(err_imem_wr_run), .err_cfg(err_cfg), .err_illegal(err_illegal),
    .err_bad_div(err_bad_div), .err_fifo_own(err_fifo_own), .err_rx_overflow(err_rx_overflow),
    .err_tx_overflow(err_tx_overflow),
    .lin(drv.lin), .out_val(out_val), .out_oe(out_oe),
    .tx_empty(drv.tx_empty), .tx_head(drv.tx_head), .tx_pop(tx_pop),
    .rx_full(drv.rx_full), .rx_push(rx_push), .rx_data(rx_data),
    .otx_full(drv.otx_full), .otx_push(otx_push), .otx_data(otx_data),
    .levels(drv.levels),
    .lane_flags(drv.lane_flags), .lane_state(drv.lane_state), .lane_lsr(drv.lane_lsr),
    .lane_crc(drv.lane_crc), .lane_tx_owned(drv.lane_tx_owned), .lane_rx_owned(drv.lane_rx_owned),
    .lane_op_valid(lane_op_valid), .lane_op_code(lane_op_code), .lane_op_arg(lane_op_arg),
    .halt_dis(halt_dis), .mov_we_lsr(mov_we_lsr), .mov_we_crc(mov_we_crc),
    .mov_we_state(mov_we_state), .mov_wdata(mov_wdata),
    .irq(drv.irq), .irq_set(irq_set), .irq_clr(irq_clr), .timestamp(drv.timestamp)
  );

  logic [$bits(in_t)-1:0] win_in [0:WIN-1];
  logic [$bits(out_t)-1:0] win_exp [0:WIN-1];
  logic [$bits(out_t)-1:0] win_act [0:WIN-1];
  integer win_cyc [0:WIN-1];

  in_t exp_in;
  out_t exp, act, prev_act;
  logic [31:0] act_word;
  integer fd, rc, seed, cycle, mismatches, bad_cycles, last_strobe, cov_gaps, k;
  logic bad;
  logic abort = 1'b0;
  string line;
  integer cov [0:NB-1];
  string bname [0:NB-1];
  string tmp;

  task automatic hit(input integer id);
    cov[id] = cov[id] + 1;
  endtask

  function automatic integer off_idx(input logic [7:0] off);
    case (off & 8'hFC)
      8'h00: off_idx = 0;
      8'h04: off_idx = 1;
      8'h08: off_idx = 2;
      8'h0C: off_idx = 3;
      8'h20: off_idx = 4;
      8'h24: off_idx = 5;
      8'h28: off_idx = 6;
      8'h2C: off_idx = 7;
      8'h30: off_idx = 8;
      8'h34: off_idx = 9;
      default: off_idx = -1;
    endcase
  endfunction

  // Coverage recounted from the DUT's own outputs (same bins as gen_vectors.py out_bins).
  task automatic count_dut(input in_t i, input out_t a, input out_t p);
    integer b, oi;
    logic [7:0] a_set, a_clr, a_val, p_val, a_oe, p_oe;
    a_set = a.irq_set; a_clr = a.irq_clr; a_val = a.out_val; p_val = p.out_val;
    a_oe = a.out_oe; p_oe = p.out_oe;
    if (!i.rst_n) begin
      if (p.running) hit(97); else hit(98);
    end
    if (a.lane_op_valid && a.lane_op_code <= 9) hit(a.lane_op_code);
    if (a.mov_we_lsr) hit(10);
    if (a.mov_we_crc) hit(11);
    if (a.mov_we_state) hit(12);
    for (b = 0; b < 8; b++) begin
      if (a_set[b]) hit(13 + b);
      if (a_clr[b]) hit(21 + b);
    end
    if (a.tx_pop) hit(29);
    if (a.rx_push) hit(30);
    if (a.otx_push) hit(31);
    if (a.err_imem_wr_run) hit(32);
    if (a.err_cfg) hit(33);
    if (a.err_illegal) hit(34);
    if (a.err_bad_div) hit(35);
    if (a.err_fifo_own) hit(36);
    if (a.err_rx_overflow) hit(37);
    if (a.err_tx_overflow) hit(38);
    if (a.halt_dis) begin
      hit(39);
      if (a.lane_op_valid) hit(40);
      if (a.mov_we_lsr || a.mov_we_crc || a.mov_we_state) hit(41);
    end
    if (a.running && !a.running_end) hit(42);
    if (a.running && !p.running) hit(43);
    if (!a.running && p.running) hit(44);
    for (b = 0; b < 8; b++) begin
      if (!p_val[b] && a_val[b]) hit(45 + 4 * b);
      if (p_val[b] && !a_val[b]) hit(46 + 4 * b);
      if (!p_oe[b] && a_oe[b]) hit(47 + 4 * b);
      if (p_oe[b] && !a_oe[b]) hit(48 + 4 * b);
    end
    oi = off_idx(i.reg_off);
    if (i.rst_n && oi >= 0 && a.reg_rdata != 0) begin
      if (a.running) hit(77 + oi);
      else if (oi != 0) hit(87 + oi - 1);
    end
    if (a.chk_imem && a.imem_rdata != 0 && !p.running) hit(96);
  endtask

  task automatic show_slot(input integer s);
    in_t wi;
    out_t we, wa;
    wi = win_in[s];
    we = win_exp[s];
    wa = win_act[s];
    $display("  cyc %0d IN  rst_n=%b reg_we=%b reg_off=%h reg_wdata=%h imem_we=%b imem_re=%b imem_idx=%h imem_wdata=%h",
             win_cyc[s], wi.rst_n, wi.reg_we, wi.reg_off, wi.reg_wdata,
             wi.imem_we, wi.imem_re, wi.imem_idx, wi.imem_wdata);
    $display("             env lin=%h tx_empty=%b tx_head=%h rx_full=%b otx_full=%b levels=%h lflags=%h lstate=%h own=%b%b irq=%h",
             wi.lin, wi.tx_empty, wi.tx_head, wi.rx_full, wi.otx_full,
             wi.levels, wi.lane_flags, wi.lane_state, wi.lane_tx_owned,
             wi.lane_rx_owned, wi.irq);
    $display("      EXP reg_rdata=%h imem_rdata=%h chk=%b run=%b rend=%b errs=%b%b%b%b%b%b%b val=%h oe=%h pop=%b push=%b/%h opush=%b/%h",
             we.reg_rdata, we.imem_rdata, we.chk_imem, we.running,
             we.running_end, we.err_imem_wr_run, we.err_cfg, we.err_illegal,
             we.err_bad_div, we.err_fifo_own, we.err_rx_overflow,
             we.err_tx_overflow, we.out_val, we.out_oe, we.tx_pop,
             we.rx_push, we.rx_data, we.otx_push, we.otx_data);
    $display("          lane v=%b code=%h arg=%h hdis=%b mov=%b%b%b/%h iset=%h iclr=%h pc=%h exec=%b word=%h",
             we.lane_op_valid, we.lane_op_code, we.lane_op_arg, we.halt_dis,
             we.mov_we_lsr, we.mov_we_crc, we.mov_we_state, we.mov_wdata,
             we.irq_set, we.irq_clr, we.pc, we.exec_tick, we.imem_word);
    $display("      ACT reg_rdata=%h imem_rdata=%h chk=%b run=%b rend=%b errs=%b%b%b%b%b%b%b val=%h oe=%h pop=%b push=%b/%h opush=%b/%h",
             wa.reg_rdata, wa.imem_rdata, wa.chk_imem, wa.running,
             wa.running_end, wa.err_imem_wr_run, wa.err_cfg, wa.err_illegal,
             wa.err_bad_div, wa.err_fifo_own, wa.err_rx_overflow,
             wa.err_tx_overflow, wa.out_val, wa.out_oe, wa.tx_pop,
             wa.rx_push, wa.rx_data, wa.otx_push, wa.otx_data);
    $display("          lane v=%b code=%h arg=%h hdis=%b mov=%b%b%b/%h iset=%h iclr=%h pc=%h exec=%b word=%h",
             wa.lane_op_valid, wa.lane_op_code, wa.lane_op_arg, wa.halt_dis,
             wa.mov_we_lsr, wa.mov_we_crc, wa.mov_we_state, wa.mov_wdata,
             wa.irq_set, wa.irq_clr, wa.pc, wa.exec_tick, wa.imem_word);
  endtask

  task automatic dump_window(input integer upto);
    integer n, s;
    $display("CHECKPOINT WINDOW (oldest first, ending at cycle %0d)", upto);
    for (n = WIN - 1; n >= 0; n--) begin
      if (upto - n >= 0) begin
        s = (upto - n) % WIN;
        show_slot(s);
      end
    end
  endtask

`define CHK(f) if (act.f !== exp.f) begin bad = 1; if (bad_cycles < CAP) $display("  MISMATCH field f exp=%h act=%h", exp.f, act.f); end

  initial begin
    if ($test$plusargs("dump")) begin
      $dumpfile("tb_pe_engine.vcd");
      $dumpvars(0, tb_pe_engine);
    end
    for (k = 0; k < NB; k++) cov[k] = 0;
    for (k = 0; k < 10; k++) begin $sformat(tmp, "lane_op_%0d", k); bname[k] = tmp; end
    begin $sformat(tmp, "mov_we_lsr"); bname[10] = tmp; end
    begin $sformat(tmp, "mov_we_crc"); bname[11] = tmp; end
    begin $sformat(tmp, "mov_we_state"); bname[12] = tmp; end
    for (k = 0; k < 8; k++) begin
      begin $sformat(tmp, "irq_set_%0d", k); bname[13 + k] = tmp; end
      begin $sformat(tmp, "irq_clr_%0d", k); bname[21 + k] = tmp; end
      begin $sformat(tmp, "out_val_rise_%0d", k); bname[45 + 4 * k] = tmp; end
      begin $sformat(tmp, "out_val_fall_%0d", k); bname[46 + 4 * k] = tmp; end
      begin $sformat(tmp, "out_oe_rise_%0d", k); bname[47 + 4 * k] = tmp; end
      begin $sformat(tmp, "out_oe_fall_%0d", k); bname[48 + 4 * k] = tmp; end
    end
    begin $sformat(tmp, "tx_pop"); bname[29] = tmp; end
    begin $sformat(tmp, "rx_push"); bname[30] = tmp; end
    begin $sformat(tmp, "otx_push"); bname[31] = tmp; end
    begin $sformat(tmp, "err_imem_wr_run"); bname[32] = tmp; end
    begin $sformat(tmp, "err_cfg"); bname[33] = tmp; end
    begin $sformat(tmp, "err_illegal"); bname[34] = tmp; end
    begin $sformat(tmp, "err_bad_div"); bname[35] = tmp; end
    begin $sformat(tmp, "err_fifo_own"); bname[36] = tmp; end
    begin $sformat(tmp, "err_rx_overflow"); bname[37] = tmp; end
    begin $sformat(tmp, "err_tx_overflow"); bname[38] = tmp; end
    begin $sformat(tmp, "halt_dis"); bname[39] = tmp; end
    begin $sformat(tmp, "halt_dis_lane_op"); bname[40] = tmp; end
    begin $sformat(tmp, "halt_dis_mov_we"); bname[41] = tmp; end
    begin $sformat(tmp, "step_done"); bname[42] = tmp; end
    begin $sformat(tmp, "run_rise"); bname[43] = tmp; end
    begin $sformat(tmp, "run_fall"); bname[44] = tmp; end
    for (k = 0; k < 10; k++) begin $sformat(tmp, "rd_run_%02x", (k < 4) ? 4 * k : 8'h20 + 4 * (k - 4)); bname[77 + k] = tmp; end
    for (k = 1; k < 10; k++) begin $sformat(tmp, "rd_halt_%02x", (k < 4) ? 4 * k : 8'h20 + 4 * (k - 4)); bname[87 + k - 1] = tmp; end
    begin $sformat(tmp, "imem_rd_halt_nonzero"); bname[96] = tmp; end
    begin $sformat(tmp, "rst_mid_run"); bname[97] = tmp; end
    begin $sformat(tmp, "rst_halted"); bname[98] = tmp; end

    mismatches = 0;
    bad_cycles = 0;
    cycle = 0;
    last_strobe = -100;
    prev_act = '0;
    drv = '0;
    drv.rst_n = 1'b1;

    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("ERROR cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    rc = $fgets(line, fd);
    rc = $sscanf(line, "# SEED %d", seed);
    $display("SEED %0d", seed);
`ifdef PE_PC
    $display("PC_COMPARE on");
`else
    $display("PC_COMPARE off");
`endif
    rc = $fgets(line, fd);

    while (!$feof(fd) && !abort) begin
      rc = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h",
                   exp_in.rst_n, exp_in.reg_we, exp_in.reg_off, exp_in.reg_wdata, exp_in.imem_we,
                   exp_in.imem_re, exp_in.imem_idx, exp_in.imem_wdata, exp_in.lin, exp_in.tx_empty,
                   exp_in.tx_head, exp_in.rx_full, exp_in.otx_full, exp_in.levels, exp_in.lane_flags,
                   exp_in.lane_state, exp_in.lane_lsr, exp_in.lane_crc, exp_in.lane_tx_owned,
                   exp_in.lane_rx_owned, exp_in.irq, exp_in.timestamp);
      if (rc == 22) begin
        rc = $fscanf(fd, "%h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h %h\n",
                     exp.reg_rdata, exp.imem_rdata, exp.chk_imem, exp.running, exp.running_end,
                     exp.err_imem_wr_run, exp.err_cfg, exp.err_illegal, exp.err_bad_div, exp.err_fifo_own,
                     exp.err_rx_overflow, exp.err_tx_overflow, exp.out_val, exp.out_oe, exp.tx_pop,
                     exp.rx_push, exp.rx_data, exp.otx_push, exp.otx_data, exp.lane_op_valid,
                     exp.lane_op_code, exp.lane_op_arg, exp.halt_dis, exp.mov_we_lsr, exp.mov_we_crc,
                     exp.mov_we_state, exp.mov_wdata, exp.irq_set, exp.irq_clr, exp.pc, exp.exec_tick,
                     exp.imem_word);
        if (rc != 32) begin
          $display("ERROR malformed output columns at cycle %0d (rc=%0d)", cycle, rc);
          mismatches = mismatches + 1;
          abort = 1'b1;
        end else begin
          @(negedge clk);
          drv = exp_in;
          #4;
          act = '0;
          act.reg_rdata = reg_rdata;
          act.imem_rdata = imem_rdata;
          act.chk_imem = exp.chk_imem;
          act.running = running;
          act.running_end = running_end;
          act.err_imem_wr_run = err_imem_wr_run;
          act.err_cfg = err_cfg;
          act.err_illegal = err_illegal;
          act.err_bad_div = err_bad_div;
          act.err_fifo_own = err_fifo_own;
          act.err_rx_overflow = err_rx_overflow;
          act.err_tx_overflow = err_tx_overflow;
          act.out_val = out_val;
          act.out_oe = out_oe;
          act.tx_pop = tx_pop;
          act.rx_push = rx_push;
          act.rx_data = rx_data;
          act.otx_push = otx_push;
          act.otx_data = otx_data;
          act.lane_op_valid = lane_op_valid;
          act.lane_op_code = lane_op_code;
          act.lane_op_arg = lane_op_arg;
          act.halt_dis = halt_dis;
          act.mov_we_lsr = mov_we_lsr;
          act.mov_we_crc = mov_we_crc;
          act.mov_we_state = mov_we_state;
          act.mov_wdata = mov_wdata;
          act.irq_set = irq_set;
          act.irq_clr = irq_clr;
          act.exec_tick = exp.exec_tick;
          act.imem_word = dut.u_imem.rdata;
`ifdef PE_PC
          act.pc = `PE_PC;
`else
          act.pc = exp.pc;
`endif

          // qualified fields: expected value is don't-care, so mirror it
          if (!exp.chk_imem) act.imem_rdata = exp.imem_rdata;
          if (!exp.rx_push) act.rx_data = exp.rx_data;
          if (!exp.otx_push) act.otx_data = exp.otx_data;
          if (!exp.exec_tick) act.imem_word = exp.imem_word;

          win_in[cycle % WIN] = exp_in;
          win_exp[cycle % WIN] = exp;
          win_act[cycle % WIN] = act;
          win_cyc[cycle % WIN] = cycle;

          bad = 1'b0;
          `CHK(reg_rdata)
          `CHK(imem_rdata)
          `CHK(running)
          `CHK(running_end)
          `CHK(err_imem_wr_run)
          `CHK(err_cfg)
          `CHK(err_illegal)
          `CHK(err_bad_div)
          `CHK(err_fifo_own)
          `CHK(err_rx_overflow)
          `CHK(err_tx_overflow)
          `CHK(out_val)
          `CHK(out_oe)
          `CHK(tx_pop)
          `CHK(rx_push)
          `CHK(rx_data)
          `CHK(otx_push)
          `CHK(otx_data)
          `CHK(lane_op_valid)
          `CHK(lane_op_code)
          `CHK(lane_op_arg)
          `CHK(halt_dis)
          `CHK(mov_we_lsr)
          `CHK(mov_we_crc)
          `CHK(mov_we_state)
          `CHK(mov_wdata)
          `CHK(irq_set)
          `CHK(irq_clr)
          `CHK(pc)
          `CHK(imem_word)

          if (exp_in.reg_we || exp_in.imem_we || exp_in.imem_re) begin
            if (!exp_in.rst_n || cycle - last_strobe < 4) begin
              $display("PRECONDITION violated at cycle %0d: strobe spacing or strobe during reset", cycle);
              bad = 1'b1;
            end
            last_strobe = cycle;
          end

          if (bad) begin
            mismatches = mismatches + 1;
            if (bad_cycles == 0) dump_window(cycle);
            else if (bad_cycles < CAP) $display("MISMATCH cycle %0d (see field lines above)", cycle);
            bad_cycles = bad_cycles + 1;
          end

          count_dut(exp_in, act, prev_act);
          prev_act = act;
          cycle = cycle + 1;
        end
      end
    end

    cov_gaps = 0;
    for (k = 0; k < NB; k++) begin
      $display("COVER_DUT %0s %0d", bname[k], cov[k]);
      if (cov[k] == 0) cov_gaps = cov_gaps + 1;
    end
    $display("COVERGAPS_DUT %0d", cov_gaps);
    $display("CYCLES %0d", cycle);
    $display("MISMATCHES %0d", mismatches);
    $finish;
  end
endmodule
