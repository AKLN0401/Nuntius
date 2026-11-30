// Nuntius engine: divider and run control, PC and fetch, host register port,
// and the instruction memory. Instruction decode and datapath are in
// pe_engine_exec.
module pe_engine (
  input  logic        clk,
  input  logic        rst_n,
  // Host register port
  input  logic        reg_we,
  input  logic [7:0]  reg_off,
  input  logic [31:0] reg_wdata,
  output logic [31:0] reg_rdata,
  // Host instruction-memory port
  input  logic        imem_we,
  input  logic        imem_re,
  input  logic [7:0]  imem_idx,
  input  logic [31:0] imem_wdata,
  output logic [31:0] imem_rdata,
  // Status and errors
  output logic        running,
  output logic        running_end,
  output logic        err_imem_wr_run,
  output logic        err_cfg,
  output logic        err_illegal,
  output logic        err_bad_div,
  output logic        err_fifo_own,
  output logic        err_rx_overflow,
  output logic        err_tx_overflow,
  // Pins
  input  logic [7:0]  lin,
  output logic [7:0]  out_val,
  output logic [7:0]  out_oe,
  // Own TX FIFO
  input  logic        tx_empty,
  input  logic [31:0] tx_head,
  output logic        tx_pop,
  // Own RX FIFO
  input  logic        rx_full,
  output logic        rx_push,
  output logic [31:0] rx_data,
  // Other engine's TX FIFO
  input  logic        otx_full,
  output logic        otx_push,
  output logic [31:0] otx_data,
  input  logic [15:0] levels,
  // Lane
  input  logic [3:0]  lane_flags,
  input  logic [3:0]  lane_state,
  input  logic [31:0] lane_lsr,
  input  logic [31:0] lane_crc,
  input  logic        lane_tx_owned,
  input  logic        lane_rx_owned,
  output logic        lane_op_valid,
  output logic [3:0]  lane_op_code,
  output logic [3:0]  lane_op_arg,
  output logic        halt_dis,
  output logic        mov_we_lsr,
  output logic        mov_we_crc,
  output logic        mov_we_state,
  output logic [31:0] mov_wdata,
  // Shared
  input  logic [7:0]  irq,
  output logic [7:0]  irq_set,
  output logic [7:0]  irq_clr,
  input  logic [31:0] timestamp
);

  // Control state
  logic        running_q, running_d;
  logic        stepping_q, stepping_d;
  logic        halt_pend_q, halt_pend_d;
  logic        reload_q, reload_d;
  logic        imem_rz_q, imem_rz_d;
  logic        effects_done_q, effects_done_d;
  logic [15:0] div_q, div_d;
  logic [15:0] div_cnt_q, div_cnt_d;
  logic [13:0] shiftcfg_q, shiftcfg_d;
  logic [7:0]  pc_q, pc_d;
  logic [4:0]  delay_q, delay_d;

  // Exec interface
  logic [31:0] ir;
  logic        stall, jump;
  logic [7:0]  target;
  logic [31:0] dbg_x, dbg_y, dbg_osr, dbg_isr;
  logic [15:0] dbg_t;
  logic        dbg_to;
  logic [5:0]  dbg_osr_cnt, dbg_isr_cnt;

  // Cycle decode from flops
  logic tick, exec, delay_tick, step_done;
  assign tick       = running_q & (div_cnt_q[15:1] == 15'd0);
  assign exec       = tick & (delay_q == 5'd0);
  assign delay_tick = tick & (delay_q != 5'd0);
  assign step_done  = stepping_q & tick;
  assign running_end = running_q & ~step_done;
  assign halt_dis   = halt_pend_q & running_end;
  assign running    = running_q;

  // Shift configuration fields (SHIFTCFG bits 6:0 and 14:8 are stored)
  logic [5:0] osr_thr, isr_thr;
  assign osr_thr = (shiftcfg_q[4:0] == 5'd0) ? 6'd32 : {1'b0, shiftcfg_q[4:0]};
  assign isr_thr = (shiftcfg_q[11:7] == 5'd0) ? 6'd32 : {1'b0, shiftcfg_q[11:7]};

  // Host register writes
  logic [5:0] idx;
  logic [2:0] bits;
  logic       ctrl_sel, ctrl_bad, run_acc, halt_acc, step_acc;
  logic       pc_wr, div_wr, cfg_wr;
  assign idx      = reg_off[7:2];
  assign bits     = reg_wdata[2:0];
  assign ctrl_sel = reg_we & (idx == 6'd0);
  assign ctrl_bad = ctrl_sel & (bits != 3'd0)
                  & ((bits != 3'b001 & bits != 3'b010 & bits != 3'b100) | (bits == 3'b100 & running_end));
  assign run_acc  = ctrl_sel & (bits == 3'b001) & ~running_end;
  assign halt_acc = ctrl_sel & (bits == 3'b010) & running_end;
  assign step_acc = ctrl_sel & (bits == 3'b100) & ~running_end;
  assign pc_wr    = reg_we & (idx == 6'd1) & ~running_end;
  assign div_wr   = reg_we & (idx == 6'd2) & ~running_end;
  assign cfg_wr   = reg_we & (idx == 6'd3) & ~running_end;
  assign err_cfg     = ctrl_bad | (reg_we & (idx != 6'd0) & running_end);
  assign err_bad_div = div_wr & (reg_wdata[15:0] == 16'd0);

  // Next-state logic
  always_comb begin
    running_d  = running_q;
    stepping_d = stepping_q;
    if (step_done | halt_dis) begin
      running_d  = 1'b0;
      stepping_d = 1'b0;
    end
    if (run_acc | step_acc) running_d  = 1'b1;
    if (step_acc)           stepping_d = 1'b1;
  end

  assign halt_pend_d = halt_acc;

  always_comb begin
    div_cnt_d = div_cnt_q;
    if (running_q) div_cnt_d = tick ? div_q : div_cnt_q - 16'd1;
    if (run_acc | step_acc) div_cnt_d = div_q;
  end

  always_comb begin
    div_d = div_q;
    if (div_wr) div_d = reg_wdata[15:0];
  end

  always_comb begin
    shiftcfg_d = shiftcfg_q;
    if (cfg_wr) shiftcfg_d = {reg_wdata[14:8], reg_wdata[6:0]};
  end

  always_comb begin
    delay_d = delay_q;
    if (delay_tick)          delay_d = delay_q - 5'd1;
    if (exec & ~stall)       delay_d = ir[26:22];
    if (step_done | halt_dis | pc_wr) delay_d = 5'd0;
  end

  always_comb begin
    effects_done_d = effects_done_q;
    if (exec)  effects_done_d = stall;
    if (pc_wr) effects_done_d = 1'b0;
  end

  always_comb begin
    pc_d = pc_q;
    if (exec & ~stall) pc_d = jump ? target : (pc_q + 8'd1);
    if (pc_wr)         pc_d = reg_wdata[7:0];
  end

  // Fetch and SRAM port
  logic imem_we_acc, imem_re_acc, host_acc;
  logic [31:0] imem_rd;
  assign imem_we_acc     = imem_we & ~running_end;
  assign imem_re_acc     = imem_re & ~running_q;
  assign host_acc        = imem_we_acc | imem_re_acc;
  assign err_imem_wr_run = imem_we & running_end;
  assign reload_d        = host_acc | pc_wr;
  assign imem_rz_d       = imem_re & running_q;
  assign imem_rdata      = imem_rz_q ? 32'd0 : imem_rd;
  assign ir              = imem_rd;

  pe_imem u_imem (
    .clk  (clk),
    .en   (running_q | reload_q | host_acc),
    .we   (imem_we_acc),
    .addr (host_acc ? imem_idx : pc_d),
    .wdata(imem_wdata),
    .rdata(imem_rd)
  );

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      running_q      <= 1'b0;
      stepping_q     <= 1'b0;
      halt_pend_q    <= 1'b0;
      reload_q       <= 1'b1;
      imem_rz_q      <= 1'b0;
      effects_done_q <= 1'b0;
      div_q          <= 16'd1;
      div_cnt_q      <= 16'd0;
      shiftcfg_q     <= 14'd0;
      pc_q           <= 8'd0;
      delay_q        <= 5'd0;
    end else begin
      running_q      <= running_d;
      stepping_q     <= stepping_d;
      halt_pend_q    <= halt_pend_d;
      reload_q       <= reload_d;
      imem_rz_q      <= imem_rz_d;
      effects_done_q <= effects_done_d;
      div_q          <= div_d;
      div_cnt_q      <= div_cnt_d;
      shiftcfg_q     <= shiftcfg_d;
      pc_q           <= pc_d;
      delay_q        <= delay_d;
    end
  end

  pe_engine_exec u_exec (
    .clk            (clk),
    .rst_n          (rst_n),
    .ir             (ir),
    .exec           (exec),
    .first          (~effects_done_q),
    .osr_thr        (osr_thr),
    .isr_thr        (isr_thr),
    .osr_dir        (shiftcfg_q[5]),
    .isr_dir        (shiftcfg_q[12]),
    .autopull       (shiftcfg_q[6]),
    .autopush       (shiftcfg_q[13]),
    .lin            (lin),
    .tx_empty       (tx_empty),
    .tx_head        (tx_head),
    .rx_full        (rx_full),
    .otx_full       (otx_full),
    .levels         (levels),
    .lane_flags     (lane_flags),
    .lane_state     (lane_state),
    .lane_lsr       (lane_lsr),
    .lane_crc       (lane_crc),
    .lane_tx_owned  (lane_tx_owned),
    .lane_rx_owned  (lane_rx_owned),
    .irq            (irq),
    .timestamp      (timestamp),
    .stall          (stall),
    .jump           (jump),
    .target         (target),
    .tx_pop         (tx_pop),
    .rx_push        (rx_push),
    .rx_data        (rx_data),
    .otx_push       (otx_push),
    .otx_data       (otx_data),
    .lane_op_valid  (lane_op_valid),
    .lane_op_code   (lane_op_code),
    .lane_op_arg    (lane_op_arg),
    .mov_we_lsr     (mov_we_lsr),
    .mov_we_crc     (mov_we_crc),
    .mov_we_state   (mov_we_state),
    .mov_wdata      (mov_wdata),
    .irq_set        (irq_set),
    .irq_clr        (irq_clr),
    .err_illegal    (err_illegal),
    .err_fifo_own   (err_fifo_own),
    .err_rx_overflow(err_rx_overflow),
    .err_tx_overflow(err_tx_overflow),
    .out_val        (out_val),
    .out_oe         (out_oe),
    .x              (dbg_x),
    .y              (dbg_y),
    .t              (dbg_t),
    .osr            (dbg_osr),
    .isr            (dbg_isr),
    .to             (dbg_to),
    .osr_cnt        (dbg_osr_cnt),
    .isr_cnt        (dbg_isr_cnt)
  );

  // Register reads
  always_comb begin
    reg_rdata = 32'd0;
    unique case (idx)
      6'd0:    reg_rdata = {31'd0, running_q};
      6'd1:    reg_rdata = {24'd0, pc_q};
      6'd2:    reg_rdata = {16'd0, div_q};
      6'd3:    reg_rdata = {17'd0, shiftcfg_q[13:7], 1'b0, shiftcfg_q[6:0]};
      6'd8:    reg_rdata = dbg_x;
      6'd9:    reg_rdata = dbg_y;
      6'd10:   reg_rdata = {16'd0, dbg_t};
      6'd11:   reg_rdata = dbg_osr;
      6'd12:   reg_rdata = dbg_isr;
      6'd13:   reg_rdata = {19'd0, dbg_to, dbg_osr_cnt, dbg_isr_cnt};
      default: reg_rdata = 32'd0;
    endcase
  end

  // reg_off[1:0] is ignored by the register map; reg_wdata[31:16] is not used by any register.
  logic unused_ok;
  assign unused_ok = &{1'b0, reg_off[1:0], reg_wdata[31:16]};

endmodule
