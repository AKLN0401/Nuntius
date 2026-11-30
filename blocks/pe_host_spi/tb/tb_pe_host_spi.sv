// Testbench for pe_host_spi: replays tb/vectors.txt (written by gen_vectors.py) cycle by cycle.
//
// Covers: every output compared each cycle with !== (bus_addr only when a strobe is expected,
// bus_wdata only when bus_we is expected); asynchronous reset asserted between clock edges and
// checked before the next edge, with the pre-reset outputs also checked; host-side MISO samples
// at the SCK pad rising edges (second, independent check of the data seen by the host);
// bus_rdata driven only in the cycle after bus_re (X otherwise).
//
// vectors.txt columns (hex): i rdata status e addr wdata p h
//   i[4] rdata_valid, i[3] rst_n, i[2] cs_n, i[1] sck, i[0] mosi
//   e = {miso,we,re,pop,err}; p[5] chk_pre, p[4:0] pre-reset {miso,we,re,pop,err}
//   h[1] host sample, h[0] expected MISO bit
//
// Timing within a cycle (clock period 10, posedge at 0): inputs at +1, pre-reset check at +4,
// rst_n at +5 (between edges), output check at +8.
module tb_pe_host_spi;
  logic        clk;
  logic        rst_n;
  logic        sck;
  logic        cs_n;
  logic        mosi;
  logic        miso;
  logic [15:0] bus_addr;
  logic        bus_we;
  logic [31:0] bus_wdata;
  logic        bus_re;
  logic [31:0] bus_rdata;
  logic        bus_pop;
  logic [7:0]  status;
  logic        spi_err_set;

  pe_host_spi dut (
    .clk(clk),
    .rst_n(rst_n),
    .sck(sck),
    .cs_n(cs_n),
    .mosi(mosi),
    .miso(miso),
    .bus_addr(bus_addr),
    .bus_we(bus_we),
    .bus_wdata(bus_wdata),
    .bus_re(bus_re),
    .bus_rdata(bus_rdata),
    .bus_pop(bus_pop),
    .status(status),
    .spi_err_set(spi_err_set)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  localparam int WIN = 24;
  localparam int CAP = 50;

  int fd;
  int cycle;
  int mism;
  int wcount;
  int shown;
  logic done;

  logic [7:0]  f_i, f_status, f_e, f_p, f_h;
  logic [31:0] f_rdata, f_wdata;
  logic [15:0] f_addr;

  // checkpoint window
  int          w_cyc   [WIN];
  logic [7:0]  w_i     [WIN];
  logic [31:0] w_rdata [WIN];
  logic [7:0]  w_status[WIN];
  logic [7:0]  w_e     [WIN];
  logic [15:0] w_eaddr [WIN];
  logic [31:0] w_ewd   [WIN];
  logic [7:0]  w_a     [WIN];
  logic [15:0] w_aaddr [WIN];
  logic [31:0] w_awd   [WIN];
  logic [7:0]  w_h     [WIN];
  logic        w_bad   [WIN];

  task automatic dump_window();
    int idx;
    int n;
    n = (wcount < WIN) ? wcount : WIN;
    $display("---- checkpoint window (oldest first), %0d cycles ----", n);
    for (int k = 0; k < n; k++) begin
      idx = (wcount - n + k) % WIN;
      $display("cyc %0d %s in: rst_n=%b cs_n=%b sck=%b mosi=%b rdata=%s%h status=%02h | exp {miso,we,re,pop,err}=%05b addr=%04h wd=%08h | act %05b addr=%04h wd=%08h | host=%0h",
               w_cyc[idx], w_bad[idx] ? "<<MISMATCH" : "          ",
               w_i[idx][3], w_i[idx][2], w_i[idx][1], w_i[idx][0],
               w_i[idx][4] ? "" : "X:", w_rdata[idx], w_status[idx],
               w_e[idx][4:0], w_eaddr[idx], w_ewd[idx],
               w_a[idx][4:0], w_aaddr[idx], w_awd[idx], w_h[idx]);
    end
    $display("---- end window ----");
  endtask

  task automatic report(input string what);
    mism++;
    if (shown == 0) dump_window();
    if (shown < 30)
      $display("%s cycle %0d: exp flags=%05b addr=%04h wd=%08h act flags=%05b addr=%04h wd=%08h",
               what, cycle, f_e[4:0], f_addr, f_wdata,
               {miso, bus_we, bus_re, bus_pop, spi_err_set}, bus_addr, bus_wdata);
    shown++;
  endtask

  task automatic check_pre();
    logic [4:0] act;
    act = {miso, bus_we, bus_re, bus_pop, spi_err_set};
    if (act !== f_p[4:0]) begin
      mism++;
      if (shown == 0) dump_window();
      if (shown < 30)
        $display("PRE-RESET MISMATCH cycle %0d: exp %05b act %05b", cycle, f_p[4:0], act);
      shown++;
    end
  endtask

  task automatic check_main();
    logic bad;
    logic [4:0] act;
    int idx;
    act = {miso, bus_we, bus_re, bus_pop, spi_err_set};
    bad = (act !== f_e[4:0]);
    if ((f_e[3] | f_e[2] | f_e[1]) && (bus_addr !== f_addr)) bad = 1'b1;
    if (f_e[3] && (bus_wdata !== f_wdata)) bad = 1'b1;
    idx = wcount % WIN;
    w_cyc[idx] = cycle;
    w_i[idx] = f_i;
    w_rdata[idx] = f_rdata;
    w_status[idx] = f_status;
    w_e[idx] = f_e;
    w_eaddr[idx] = f_addr;
    w_ewd[idx] = f_wdata;
    w_a[idx] = {3'b000, act};
    w_aaddr[idx] = bus_addr;
    w_awd[idx] = bus_wdata;
    w_h[idx] = f_h;
    w_bad[idx] = bad;
    wcount++;
    if (bad) report("MISMATCH");
    if (f_h[1] && (miso !== f_h[0])) begin
      w_bad[idx] = 1'b1;
      report("HOST-SAMPLE MISMATCH");
    end
  endtask

  initial begin
    rst_n = 1'b1;
    cs_n = 1'b1;
    sck = 1'b0;
    mosi = 1'b0;
    status = 8'h00;
    bus_rdata = 32'hx;
    mism = 0;
    wcount = 0;
    shown = 0;
    cycle = 0;
    done = 1'b0;
    if ($test$plusargs("vcd")) begin
      $dumpfile("tb_pe_host_spi.vcd");
      $dumpvars(0, tb_pe_host_spi);
    end
    fd = $fopen("vectors.txt", "r");
    if (fd == 0) begin
      $display("ERROR: cannot open vectors.txt");
      $display("MISMATCHES 1");
      $finish;
    end
    #2 rst_n = 1'b0;
    while (!done && $fscanf(fd, "%h %h %h %h %h %h %h %h",
                            f_i, f_rdata, f_status, f_e, f_addr, f_wdata, f_p, f_h) == 8) begin
      @(posedge clk);
      #1;
      cs_n = f_i[2];
      sck = f_i[1];
      mosi = f_i[0];
      status = f_status;
      bus_rdata = f_i[4] ? f_rdata : 32'hx;
      #3;
      if (f_p[5]) check_pre();
      #1;
      rst_n = f_i[3];
      #3;
      check_main();
      cycle++;
      if (mism >= CAP) begin
        $display("ABORT: mismatch cap %0d reached", CAP);
        done = 1'b1;
      end
    end
    $display("CYCLES %0d", cycle);
    $display("MISMATCHES %0d", mism);
    $finish;
  end
endmodule
