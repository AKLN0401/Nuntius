// Nuntius chip top: reset and pad synchronizers, block instances, host-bus
// decode, TX staging, RX peek flags, lane override merge, and error collection.
// Port order is fixed by the Tiny Tapeout template.
module tt_um_akln0401_nuntius #(
  parameter int FifoDepth = 4,  // words per TX and RX FIFO (2 or 4)
  parameter int LctStates = 8   // line-code table states per lane (8 or 16)
) (
  // ui_in[2:0] host SPI SCK, CS_n, MOSI; ui_in[7:3] protocol inputs 0-4
  input  logic [7:0] ui_in,
  // uo_out[6:0] protocol outputs 0-6; uo_out[7] host MISO
  output logic [7:0] uo_out,
  // Protocol pins 7-14, each also crossbar input 5-12 (read back from the pad)
  input  logic [7:0] uio_in,
  output logic [7:0] uio_out,
  output logic [7:0] uio_oe,
  // Clock, active-low asynchronous reset, and the unused TT enable
  input  logic       ena,
  input  logic       clk,
  input  logic       rst_n
);

  localparam int FifoLevelW = $clog2(FifoDepth + 1);

  typedef enum logic [1:0] {RdReg, RdImem0, RdImem1} rd_sel_e;

  logic unused_ok;
  assign unused_ok = &{1'b0, ena};

  // Reset synchronizer: asynchronous assertion, two-flop release
  logic rst_sync1_q, rst_sync_n;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) {rst_sync1_q, rst_sync_n} <= 2'b00;
    else        {rst_sync1_q, rst_sync_n} <= {1'b1, rst_sync1_q};
  end

  // Pads in
  logic [15:0] pad_sync;
  logic [7:0]  ui_sync, uio_sync;

  pe_sync2 #(.Width(16)) u_sync (
    .clk   (clk),
    .rst_n (rst_sync_n),
    .d     ({uio_in, ui_in}),
    .q     (pad_sync)
  );

  assign ui_sync  = pad_sync[7:0];
  assign uio_sync = pad_sync[15:8];

  // Host bus
  logic [15:0] bus_addr;
  logic        bus_we, bus_re, bus_pop;
  logic [31:0] bus_wdata, bus_rdata;
  logic [7:0]  status;
  logic        spi_err_set, miso;

  pe_host_spi u_host (
    .clk         (clk),
    .rst_n       (rst_sync_n),
    .sck         (ui_sync[0]),
    .cs_n        (ui_sync[1]),
    .mosi        (ui_sync[2]),
    .miso        (miso),
    .bus_addr    (bus_addr),
    .bus_we      (bus_we),
    .bus_wdata   (bus_wdata),
    .bus_re      (bus_re),
    .bus_rdata   (bus_rdata),
    .bus_pop     (bus_pop),
    .status      (status),
    .spi_err_set (spi_err_set)
  );

  // Decode
  logic [3:0] region, sub;
  assign region = bus_addr[15:12];
  assign sub    = bus_addr[11:8];

  logic [1:0] running, running_end;
  logic [1:0] imem_we, imem_re, lct_hit, tbl_we, lct_wr_run;
  logic [1:0] reg_we, lane_hit, lane_cfg_we, lane_wr_run;
  logic       xbar_hit, xbar_cfg_we, xbar_wr_run, chip_cfg_we;
  logic       fifo_pg;
  logic [1:0] tx_port, rx_port, tx_wr, rx_rd, rx_pop;

  assign fifo_pg = (region == 4'h7) & (sub == 4'h0);

  always_comb begin
    for (int e = 0; e < 2; e++) begin
      imem_we[e]     = bus_we & (region == 4'(e));
      imem_re[e]     = bus_re & (region == 4'(e));
      lct_hit[e]     = bus_we & (region == 4'(e + 2));
      tbl_we[e]      = lct_hit[e] & ~running_end[e];
      lct_wr_run[e]  = lct_hit[e] & running_end[e];
      reg_we[e]      = bus_we & (region == 4'h4) & (sub == 4'(e));
      lane_hit[e]    = bus_we & (region == 4'h5) & (sub == 4'(e));
      lane_cfg_we[e] = lane_hit[e] & ~running_end[e];
      lane_wr_run[e] = lane_hit[e] & running_end[e];
      tx_port[e]     = fifo_pg & (bus_addr[7:4] == 4'(e)) & (bus_addr[3:0] == 4'h0);
      rx_port[e]     = fifo_pg & (bus_addr[7:4] == 4'(e)) & (bus_addr[3:0] == 4'h4);
    end
    xbar_hit    = bus_we & (region == 4'h6);
    xbar_cfg_we = xbar_hit & ~(|running_end);
    xbar_wr_run = xbar_hit & (|running_end);
    chip_cfg_we = bus_we & (region == 4'h8);
    tx_wr       = {2{bus_we}} & tx_port;
    rx_rd       = {2{bus_re}} & rx_port;
    rx_pop      = {2{bus_pop}} & rx_port;
  end

  // Engine, lane, FIFO signals
  logic [1:0][31:0] reg_rdata, imem_rdata, cfg_rdata, lane_lsr, lane_crc;
  logic [1:0][9:0]  tbl_rdata;
  logic [1:0]       err_imem_wr_run, err_cfg, err_illegal, err_bad_div, err_fifo_own;
  logic [1:0]       err_rx_overflow, err_tx_overflow;
  logic [1:0][7:0]  out_val, out_oe, lin;
  logic [1:0]       eng_tx_pop, eng_rx_push, otx_push, otx_full;
  logic [1:0][31:0] eng_rx_data, otx_data;
  logic [1:0]       lane_op_valid, halt_dis, mov_we_lsr, mov_we_crc, mov_we_state;
  logic [1:0][3:0]  lane_op_code, lane_op_arg, lane_flags, lane_state;
  logic [1:0][31:0] mov_wdata;
  logic [1:0][7:0]  irq_set, irq_clr;
  logic [1:0]       lane_tx_owned, lane_rx_owned;
  logic [1:0]       lane_cfg_set, lane_cfg_err, lane_tx_pop, lane_rx_push, lane_rx_overflow;
  logic [1:0][31:0] lane_rx_data;
  logic [1:0][7:0]  drv_mask, drv_val, drv_oe;
  logic [1:0][31:0] tx_head, rxf_head;
  logic [1:0]       tx_empty, tx_full, rx_empty, rx_full;
  logic [1:0][FifoLevelW-1:0] tx_level, rx_level;
  logic [15:0]      levels;
  logic [7:0]       irq;
  logic [31:0]      timestamp;
  logic [31:0]      xbar_rdata, chip_rdata;
  logic             xbar_cfg_err;
  logic [7:0]       lin0, lin1;
  logic [10:0]      err_set;

  assign lin = {lin1, lin0};

  pe_engine u_engine0 (
    .clk             (clk),
    .rst_n           (rst_sync_n),
    .reg_we          (reg_we[0]),
    .reg_off         (bus_addr[7:0]),
    .reg_wdata       (bus_wdata),
    .reg_rdata       (reg_rdata[0]),
    .imem_we         (imem_we[0]),
    .imem_re         (imem_re[0]),
    .imem_idx        (bus_addr[9:2]),
    .imem_wdata      (bus_wdata),
    .imem_rdata      (imem_rdata[0]),
    .running         (running[0]),
    .running_end     (running_end[0]),
    .err_imem_wr_run (err_imem_wr_run[0]),
    .err_cfg         (err_cfg[0]),
    .err_illegal     (err_illegal[0]),
    .err_bad_div     (err_bad_div[0]),
    .err_fifo_own    (err_fifo_own[0]),
    .err_rx_overflow (err_rx_overflow[0]),
    .err_tx_overflow (err_tx_overflow[0]),
    .lin             (lin[0]),
    .out_val         (out_val[0]),
    .out_oe          (out_oe[0]),
    .tx_empty        (tx_empty[0]),
    .tx_head         (tx_head[0]),
    .tx_pop          (eng_tx_pop[0]),
    .rx_full         (rx_full[0]),
    .rx_push         (eng_rx_push[0]),
    .rx_data         (eng_rx_data[0]),
    .otx_full        (otx_full[0]),
    .otx_push        (otx_push[0]),
    .otx_data        (otx_data[0]),
    .levels          (levels),
    .lane_flags      (lane_flags[0]),
    .lane_state      (lane_state[0]),
    .lane_lsr        (lane_lsr[0]),
    .lane_crc        (lane_crc[0]),
    .lane_tx_owned   (lane_tx_owned[0]),
    .lane_rx_owned   (lane_rx_owned[0]),
    .lane_op_valid   (lane_op_valid[0]),
    .lane_op_code    (lane_op_code[0]),
    .lane_op_arg     (lane_op_arg[0]),
    .halt_dis        (halt_dis[0]),
    .mov_we_lsr      (mov_we_lsr[0]),
    .mov_we_crc      (mov_we_crc[0]),
    .mov_we_state    (mov_we_state[0]),
    .mov_wdata       (mov_wdata[0]),
    .irq             (irq),
    .irq_set         (irq_set[0]),
    .irq_clr         (irq_clr[0]),
    .timestamp       (timestamp)
  );

  pe_engine u_engine1 (
    .clk             (clk),
    .rst_n           (rst_sync_n),
    .reg_we          (reg_we[1]),
    .reg_off         (bus_addr[7:0]),
    .reg_wdata       (bus_wdata),
    .reg_rdata       (reg_rdata[1]),
    .imem_we         (imem_we[1]),
    .imem_re         (imem_re[1]),
    .imem_idx        (bus_addr[9:2]),
    .imem_wdata      (bus_wdata),
    .imem_rdata      (imem_rdata[1]),
    .running         (running[1]),
    .running_end     (running_end[1]),
    .err_imem_wr_run (err_imem_wr_run[1]),
    .err_cfg         (err_cfg[1]),
    .err_illegal     (err_illegal[1]),
    .err_bad_div     (err_bad_div[1]),
    .err_fifo_own    (err_fifo_own[1]),
    .err_rx_overflow (err_rx_overflow[1]),
    .err_tx_overflow (err_tx_overflow[1]),
    .lin             (lin[1]),
    .out_val         (out_val[1]),
    .out_oe          (out_oe[1]),
    .tx_empty        (tx_empty[1]),
    .tx_head         (tx_head[1]),
    .tx_pop          (eng_tx_pop[1]),
    .rx_full         (rx_full[1]),
    .rx_push         (eng_rx_push[1]),
    .rx_data         (eng_rx_data[1]),
    .otx_full        (otx_full[1]),
    .otx_push        (otx_push[1]),
    .otx_data        (otx_data[1]),
    .levels          (levels),
    .lane_flags      (lane_flags[1]),
    .lane_state      (lane_state[1]),
    .lane_lsr        (lane_lsr[1]),
    .lane_crc        (lane_crc[1]),
    .lane_tx_owned   (lane_tx_owned[1]),
    .lane_rx_owned   (lane_rx_owned[1]),
    .lane_op_valid   (lane_op_valid[1]),
    .lane_op_code    (lane_op_code[1]),
    .lane_op_arg     (lane_op_arg[1]),
    .halt_dis        (halt_dis[1]),
    .mov_we_lsr      (mov_we_lsr[1]),
    .mov_we_crc      (mov_we_crc[1]),
    .mov_we_state    (mov_we_state[1]),
    .mov_wdata       (mov_wdata[1]),
    .irq             (irq),
    .irq_set         (irq_set[1]),
    .irq_clr         (irq_clr[1]),
    .timestamp       (timestamp)
  );

  pe_lane #(.LctStates(LctStates)) u_lane0 (
    .clk          (clk),
    .rst_n        (rst_sync_n),
    .cfg_we       (lane_cfg_we[0]),
    .cfg_off      (bus_addr[7:0]),
    .cfg_wdata    (bus_wdata),
    .cfg_rdata    (cfg_rdata[0]),
    .lane_cfg_set (lane_cfg_set[0]),
    .cfg_err_set  (lane_cfg_err[0]),
    .tbl_we       (tbl_we[0]),
    .tbl_idx      (bus_addr[8:2]),
    .tbl_wdata    (bus_wdata[9:0]),
    .tbl_rdata    (tbl_rdata[0]),
    .op_valid     (lane_op_valid[0]),
    .op_code      (lane_op_code[0]),
    .op_arg       (lane_op_arg[0]),
    .halt_dis     (halt_dis[0]),
    .mov_we_lsr   (mov_we_lsr[0]),
    .mov_we_crc   (mov_we_crc[0]),
    .mov_we_state (mov_we_state[0]),
    .mov_wdata    (mov_wdata[0]),
    .flags        (lane_flags[0]),
    .lct_state    (lane_state[0]),
    .lsr          (lane_lsr[0]),
    .crc          (lane_crc[0]),
    .tx_owned     (lane_tx_owned[0]),
    .rx_owned     (lane_rx_owned[0]),
    .lin          (lin[0]),
    .drv_mask     (drv_mask[0]),
    .drv_val      (drv_val[0]),
    .drv_oe       (drv_oe[0]),
    .tx_empty     (tx_empty[0]),
    .tx_head      (tx_head[0]),
    .tx_pop       (lane_tx_pop[0]),
    .rx_full      (rx_full[0]),
    .rx_push      (lane_rx_push[0]),
    .rx_data      (lane_rx_data[0]),
    .rx_overflow  (lane_rx_overflow[0])
  );

  pe_lane #(.LctStates(LctStates)) u_lane1 (
    .clk          (clk),
    .rst_n        (rst_sync_n),
    .cfg_we       (lane_cfg_we[1]),
    .cfg_off      (bus_addr[7:0]),
    .cfg_wdata    (bus_wdata),
    .cfg_rdata    (cfg_rdata[1]),
    .lane_cfg_set (lane_cfg_set[1]),
    .cfg_err_set  (lane_cfg_err[1]),
    .tbl_we       (tbl_we[1]),
    .tbl_idx      (bus_addr[8:2]),
    .tbl_wdata    (bus_wdata[9:0]),
    .tbl_rdata    (tbl_rdata[1]),
    .op_valid     (lane_op_valid[1]),
    .op_code      (lane_op_code[1]),
    .op_arg       (lane_op_arg[1]),
    .halt_dis     (halt_dis[1]),
    .mov_we_lsr   (mov_we_lsr[1]),
    .mov_we_crc   (mov_we_crc[1]),
    .mov_we_state (mov_we_state[1]),
    .mov_wdata    (mov_wdata[1]),
    .flags        (lane_flags[1]),
    .lct_state    (lane_state[1]),
    .lsr          (lane_lsr[1]),
    .crc          (lane_crc[1]),
    .tx_owned     (lane_tx_owned[1]),
    .rx_owned     (lane_rx_owned[1]),
    .lin          (lin[1]),
    .drv_mask     (drv_mask[1]),
    .drv_val      (drv_val[1]),
    .drv_oe       (drv_oe[1]),
    .tx_empty     (tx_empty[1]),
    .tx_head      (tx_head[1]),
    .tx_pop       (lane_tx_pop[1]),
    .rx_full      (rx_full[1]),
    .rx_push      (lane_rx_push[1]),
    .rx_data      (lane_rx_data[1]),
    .rx_overflow  (lane_rx_overflow[1])
  );

  // TX FIFO producers: engine (1 - e) push or the host staging register
  logic [1:0]       stg_valid_q, stg_valid_d, stg_hold, stg_commit, stg_drop, tx_wr_drop;
  logic [1:0][31:0] stg_word_q, stg_word_d;
  logic [1:0]       txf_push, txf_pop;
  logic [1:0][31:0] txf_push_data;

  always_comb begin
    for (int e = 0; e < 2; e++) begin
      stg_hold[e]      = stg_valid_q[e] & otx_push[1 - e];
      stg_commit[e]    = stg_valid_q[e] & ~otx_push[1 - e];
      stg_drop[e]      = stg_commit[e] & tx_full[e];
      tx_wr_drop[e]    = tx_wr[e] & stg_hold[e];
      stg_valid_d[e]   = stg_hold[e] | tx_wr[e];
      stg_word_d[e]    = (tx_wr[e] & ~stg_hold[e]) ? bus_wdata : stg_word_q[e];
      txf_push[e]      = otx_push[1 - e] | stg_valid_q[e];
      txf_push_data[e] = otx_push[1 - e] ? otx_data[1 - e] : stg_word_q[e];
      txf_pop[e]       = eng_tx_pop[e] | lane_tx_pop[e];
      otx_full[1 - e]  = tx_full[e];
    end
  end

  always_ff @(posedge clk or negedge rst_sync_n) begin
    if (!rst_sync_n) begin
      stg_valid_q <= '0;
      stg_word_q  <= '0;
    end else begin
      stg_valid_q <= stg_valid_d;
      stg_word_q  <= stg_word_d;
    end
  end

  // RX FIFO producers and peek flags
  logic [1:0]       rxf_push, rxf_pop, rx_underflow, peek_q, peek_d;
  logic [1:0][31:0] rxf_push_data;

  always_comb begin
    for (int e = 0; e < 2; e++) begin
      rxf_push[e]      = eng_rx_push[e] | lane_rx_push[e];
      rxf_push_data[e] = lane_rx_owned[e] ? lane_rx_data[e] : eng_rx_data[e];
      peek_d[e]        = rx_rd[e] ? ~rx_empty[e] : (rx_pop[e] ? 1'b0 : peek_q[e]);
      rxf_pop[e]       = rx_pop[e] & peek_q[e];
      rx_underflow[e]  = rx_pop[e] & ~peek_q[e];
    end
  end

  always_ff @(posedge clk or negedge rst_sync_n) begin
    if (!rst_sync_n) peek_q <= '0;
    else             peek_q <= peek_d;
  end

  pe_fifo #(.Depth(FifoDepth)) u_txf0 (
    .clk       (clk),
    .rst_n     (rst_sync_n),
    .push      (txf_push[0]),
    .push_data (txf_push_data[0]),
    .pop       (txf_pop[0]),
    .head      (tx_head[0]),
    .full      (tx_full[0]),
    .empty     (tx_empty[0]),
    .level     (tx_level[0])
  );

  pe_fifo #(.Depth(FifoDepth)) u_txf1 (
    .clk       (clk),
    .rst_n     (rst_sync_n),
    .push      (txf_push[1]),
    .push_data (txf_push_data[1]),
    .pop       (txf_pop[1]),
    .head      (tx_head[1]),
    .full      (tx_full[1]),
    .empty     (tx_empty[1]),
    .level     (tx_level[1])
  );

  pe_fifo #(.Depth(FifoDepth)) u_rxf0 (
    .clk       (clk),
    .rst_n     (rst_sync_n),
    .push      (rxf_push[0]),
    .push_data (rxf_push_data[0]),
    .pop       (rxf_pop[0]),
    .head      (rxf_head[0]),
    .full      (rx_full[0]),
    .empty     (rx_empty[0]),
    .level     (rx_level[0])
  );

  pe_fifo #(.Depth(FifoDepth)) u_rxf1 (
    .clk       (clk),
    .rst_n     (rst_sync_n),
    .push      (rxf_push[1]),
    .push_data (rxf_push_data[1]),
    .pop       (rxf_pop[1]),
    .head      (rxf_head[1]),
    .full      (rx_full[1]),
    .empty     (rx_empty[1]),
    .level     (rx_level[1])
  );

  // Lane override merge
  logic [7:0] val0, oe0, val1, oe1;
  assign val0 = (out_val[0] & ~drv_mask[0]) | drv_val[0];
  assign oe0  = (out_oe[0]  & ~drv_mask[0]) | drv_oe[0];
  assign val1 = (out_val[1] & ~drv_mask[1]) | drv_val[1];
  assign oe1  = (out_oe[1]  & ~drv_mask[1]) | drv_oe[1];

  logic [6:0] xbar_uo;

  pe_crossbar u_xbar (
    .clk         (clk),
    .rst_n       (rst_sync_n),
    .cfg_we      (xbar_cfg_we),
    .cfg_off     (bus_addr[11:0]),
    .cfg_wdata   (bus_wdata),
    .cfg_rdata   (xbar_rdata),
    .cfg_err_set (xbar_cfg_err),
    .pad_in      ({uio_sync, ui_sync[7:3]}),
    .lin0        (lin0),
    .lin1        (lin1),
    .val0        (val0),
    .oe0         (oe0),
    .val1        (val1),
    .oe1         (oe1),
    .uo          (xbar_uo),
    .uio_out     (uio_out),
    .uio_oe      (uio_oe)
  );

  assign uo_out = {miso, xbar_uo};

  // Error collection
  assign err_set[0]  = |err_imem_wr_run;
  assign err_set[1]  = |lct_wr_run;
  assign err_set[2]  = (|err_cfg) | (|lane_cfg_err) | xbar_cfg_err | (|lane_wr_run) | xbar_wr_run;
  assign err_set[3]  = |err_illegal;
  assign err_set[4]  = |err_bad_div;
  assign err_set[5]  = |lane_cfg_set;
  assign err_set[6]  = (|err_rx_overflow) | (|lane_rx_overflow);
  assign err_set[7]  = (|err_tx_overflow) | (|stg_drop) | (|tx_wr_drop);
  assign err_set[8]  = |rx_underflow;
  assign err_set[9]  = spi_err_set;
  assign err_set[10] = |err_fifo_own;

  pe_chipregs #(.FifoLevelW(FifoLevelW)) u_regs (
    .clk       (clk),
    .rst_n     (rst_sync_n),
    .cfg_we    (chip_cfg_we),
    .cfg_off   (bus_addr[11:0]),
    .cfg_wdata (bus_wdata),
    .cfg_rdata (chip_rdata),
    .err_set   (err_set),
    .irq_set0  (irq_set[0]),
    .irq_clr0  (irq_clr[0]),
    .irq_set1  (irq_set[1]),
    .irq_clr1  (irq_clr[1]),
    .irq       (irq),
    .running   (running),
    .tx_full   (tx_full),
    .rx_empty  (rx_empty),
    .tx_level0 (tx_level[0]),
    .rx_level0 (rx_level[0]),
    .tx_level1 (tx_level[1]),
    .rx_level1 (rx_level[1]),
    .status    (status),
    .levels    (levels),
    .timestamp (timestamp)
  );

  // Read path
  logic [31:0] rd_val, rd_data_q;
  rd_sel_e     rd_sel_d, rd_sel_q;

  always_comb begin
    rd_val = '0;
    unique case (region)
      4'h2:    rd_val = {22'd0, tbl_rdata[0]};
      4'h3:    rd_val = {22'd0, tbl_rdata[1]};
      4'h4:    rd_val = (sub == 4'h0) ? reg_rdata[0] : (sub == 4'h1) ? reg_rdata[1] : 32'd0;
      4'h5:    rd_val = (sub == 4'h0) ? cfg_rdata[0] : (sub == 4'h1) ? cfg_rdata[1] : 32'd0;
      4'h6:    rd_val = xbar_rdata;
      4'h7:    rd_val = rx_port[0] ? rxf_head[0] : rx_port[1] ? rxf_head[1] : 32'd0;
      4'h8:    rd_val = chip_rdata;
      default: rd_val = '0;
    endcase
  end

  always_comb begin
    rd_sel_d = RdReg;
    if (region == 4'h0)      rd_sel_d = RdImem0;
    else if (region == 4'h1) rd_sel_d = RdImem1;
  end

  always_ff @(posedge clk or negedge rst_sync_n) begin
    if (!rst_sync_n) begin
      rd_data_q <= '0;
      rd_sel_q  <= RdReg;
    end else if (bus_re) begin
      rd_data_q <= rd_val;
      rd_sel_q  <= rd_sel_d;
    end
  end

  always_comb begin
    unique case (rd_sel_q)
      RdImem0: bus_rdata = imem_rdata[0];
      RdImem1: bus_rdata = imem_rdata[1];
      default: bus_rdata = rd_data_q;
    endcase
  end

  // Die art; keep stops synthesis from removing the port-less instances.
  (* keep *) nuntius_art u_art ();
  (* keep *) nuntius_cat u_cat ();

endmodule
