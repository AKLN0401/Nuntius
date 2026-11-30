// Nuntius lane: mode, LCT step execution, LSR, CRC, counter, flags, FIFO attach, and pin drive.
module pe_lane #(
  parameter int LctStates = 16
) (
  input  logic        clk,
  input  logic        rst_n,
  // Host register port
  input  logic        cfg_we,
  input  logic [7:0]  cfg_off,
  input  logic [31:0] cfg_wdata,
  output logic [31:0] cfg_rdata,
  output logic        lane_cfg_set,
  output logic        cfg_err_set,
  // Host table port
  input  logic        tbl_we,
  input  logic [6:0]  tbl_idx,
  input  logic [9:0]  tbl_wdata,
  output logic [9:0]  tbl_rdata,
  // Engine control
  input  logic        op_valid,
  input  logic [3:0]  op_code,
  input  logic [3:0]  op_arg,
  input  logic        halt_dis,
  input  logic        mov_we_lsr,
  input  logic        mov_we_crc,
  input  logic        mov_we_state,
  input  logic [31:0] mov_wdata,
  // Engine status
  output logic [3:0]  flags,
  output logic [3:0]  lct_state,
  output logic [31:0] lsr,
  output logic [31:0] crc,
  output logic        tx_owned,
  output logic        rx_owned,
  // Pins
  input  logic [7:0]  lin,
  output logic [7:0]  drv_mask,
  output logic [7:0]  drv_val,
  output logic [7:0]  drv_oe,
  // FIFOs
  input  logic        tx_empty,
  input  logic [31:0] tx_head,
  output logic        tx_pop,
  input  logic        rx_full,
  output logic        rx_push,
  output logic [31:0] rx_data,
  output logic        rx_overflow
);
  localparam int StateW = $clog2(LctStates);

  if (LctStates != 8 && LctStates != 16) begin : g_bad_lct_states
    $error("pe_lane: LctStates must be 8 or 16");
  end

  typedef enum logic [1:0] {ModeDis = 2'd0, ModeTx = 2'd1, ModeRx = 2'd2} mode_e;

  localparam logic [3:0] OpDisable    = 4'd0;
  localparam logic [3:0] OpEnableTx   = 4'd1;
  localparam logic [3:0] OpEnableRx   = 4'd2;
  localparam logic [3:0] OpSetState   = 4'd3;
  localparam logic [3:0] OpClrCounter = 4'd4;
  localparam logic [3:0] OpClrEvent   = 4'd5;
  localparam logic [3:0] OpFeedOn     = 4'd6;
  localparam logic [3:0] OpFeedOff    = 4'd7;
  localparam logic [3:0] OpClrCrc     = 4'd8;
  localparam logic [3:0] OpClrUnder   = 4'd9;

  // State
  mode_e             mode_q, mode_d;
  logic [StateW-1:0] state_q, state_d;
  logic [7:0]        counter_q, counter_d;
  logic              event_q, event_d;
  logic              underrun_q, underrun_d;
  logic [1:0]        sym_q, sym_d;
  logic [31:0]       lsr_q, lsr_d;
  logic [5:0]        count_q, count_d;
  logic [31:0]       crc_q, crc_d;
  logic              feed_q, feed_d;

  // Configuration decode
  logic [15:0] p, s;
  logic [1:0]  sync_mode, edge_sel;
  logic [7:0]  sjw;
  logic [2:0]  pin_a, pin_b;
  logic [1:0]  sel1_src, sel2_src;
  logic [7:0]  k;
  logic [11:0] outmap;
  logic [31:0] crcpoly, crc_mask, crc_msb_sel;
  logic [5:0]  t;
  logic        dir, attach;

  // Timer and table
  logic        tick, strobe;
  logic [15:0] phase;
  logic [9:0]  entry;

  // Start-of-cycle decode
  logic        tx_mode, rx_mode;
  logic        lsr_empty, hit;
  logic [5:0]  cnt_inc;
  logic        ge_hold, ge_inc;
  logic        pin_a_val, pin_b_val;
  logic        sel0, sel1, sel2;

  // Step
  logic [3:0]  nxt_full;
  logic [StateW-1:0] nxt;
  logic [1:0]  osym, cop;
  logic        adv, evt;
  logic        step, underrun, shift_ok;
  logic        b_in;
  logic [31:0] lsr_shift, lsr_step;
  logic [5:0]  count_step;
  logic        ge_step;
  logic        crc_bit, msb, fb;
  logic [31:0] crc_fed, crc_step;

  // Attach
  logic        rx_offer;
  logic [31:0] lsr_att;
  logic [5:0]  count_att;

  // Ops
  logic        en_tx, en_rx, en, dis;
  logic        op_en_tx, op_en_rx, op_dis;
  logic        op_set_state, op_clr_counter, op_clr_event, op_feed_on, op_feed_off;
  logic        op_clr_crc, op_clr_under;

  // Pin drive
  logic [2:0]  sym_map;
  logic        av, bv, oe;

  logic        unused_ok;
  assign unused_ok = &{1'b0, nxt_full, op_arg, mov_wdata};

  pe_lane_cfg u_cfg (
    .clk          (clk),
    .rst_n        (rst_n),
    .cfg_we       (cfg_we),
    .cfg_off      (cfg_off),
    .cfg_wdata    (cfg_wdata),
    .cfg_rdata    (cfg_rdata),
    .lane_cfg_set (lane_cfg_set),
    .cfg_err_set  (cfg_err_set),
    .dbg_state    (lct_state),
    .dbg_counter  (counter_q),
    .dbg_flags    (flags),
    .dbg_lsr      (lsr_q),
    .dbg_count    (count_q),
    .dbg_crc      (crc_q),
    .dbg_phase    (phase),
    .p            (p),
    .s            (s),
    .sync_mode    (sync_mode),
    .edge_sel     (edge_sel),
    .sjw          (sjw),
    .pin_a        (pin_a),
    .pin_b        (pin_b),
    .sel1_src     (sel1_src),
    .sel2_src     (sel2_src),
    .k            (k),
    .outmap       (outmap),
    .crcpoly      (crcpoly),
    .crc_mask     (crc_mask),
    .crc_msb_sel  (crc_msb_sel),
    .t            (t),
    .dir          (dir),
    .attach       (attach)
  );

  pe_lane_timer u_timer (
    .clk       (clk),
    .rst_n     (rst_n),
    .p         (p),
    .s         (s),
    .sync_mode (sync_mode),
    .edge_sel  (edge_sel),
    .sjw       (sjw),
    .pin_a_val (pin_a_val),
    .tx_mode   (tx_mode),
    .rx_mode   (rx_mode),
    .en        (en),
    .en_rx     (en_rx),
    .tick      (tick),
    .strobe    (strobe),
    .phase     (phase)
  );

  pe_lane_lct #(
    .LctStates (LctStates)
  ) u_lct (
    .clk       (clk),
    .rst_n     (rst_n),
    .active    (mode_q != ModeDis),
    .tbl_we    (tbl_we),
    .tbl_idx   (tbl_idx),
    .tbl_wdata (tbl_wdata),
    .tbl_rdata (tbl_rdata),
    .state     (state_q),
    .sel       ({sel2, sel1, sel0}),
    .entry     (entry)
  );

  // Start-of-cycle decode
  assign tx_mode = (mode_q == ModeTx);
  assign rx_mode = (mode_q == ModeRx);

  assign lsr_empty = rx_mode ? (count_q == 6'd0) : (count_q >= t);
  assign cnt_inc   = (count_q == 6'd32) ? 6'd32 : count_q + 6'd1;
  assign ge_hold   = (count_q >= t);
  assign ge_inc    = (cnt_inc >= t);
  assign hit       = (counter_q == k);

  assign pin_a_val = lin[pin_a];
  assign pin_b_val = lin[pin_b];

  assign sel0 = tx_mode ? (~lsr_empty & (dir ? lsr_q[31] : lsr_q[0])) : pin_a_val;

  always_comb begin
    unique case (sel1_src)
      2'd1:    sel1 = pin_b_val;
      2'd2:    sel1 = hit;
      2'd3:    sel1 = lsr_empty;
      default: sel1 = 1'b0;
    endcase
    unique case (sel2_src)
      2'd1:    sel2 = pin_b_val;
      2'd2:    sel2 = hit;
      2'd3:    sel2 = lsr_empty;
      default: sel2 = 1'b0;
    endcase
  end

  // Step
  assign nxt_full = entry[9:6];
  assign nxt      = nxt_full[StateW-1:0];
  assign osym     = entry[5:4];
  assign adv      = entry[3];
  assign cop      = entry[2:1];
  assign evt      = entry[0];

  assign step     = tick | strobe;
  assign underrun = tick & adv & lsr_empty;
  assign shift_ok = step & adv & ~underrun;

  assign b_in      = rx_mode & osym[0];
  assign lsr_shift = dir ? {lsr_q[30:0], b_in} : {b_in, lsr_q[31:1]};
  assign lsr_step  = shift_ok ? lsr_shift : lsr_q;
  assign count_step = shift_ok ? cnt_inc : count_q;
  assign ge_step    = shift_ok ? ge_inc : ge_hold;

  assign crc_bit  = tx_mode ? sel0 : osym[0];
  assign msb      = |(crc_q & crc_msb_sel);
  assign fb       = crc_bit ^ msb;
  assign crc_fed  = ((crc_q << 1) & crc_mask) ^ ({32{fb}} & crcpoly & crc_mask);
  assign crc_step = (shift_ok & feed_q) ? crc_fed : crc_q;

  // Attach
  assign tx_pop      = tx_mode & attach & ge_step & ~tx_empty;
  assign rx_offer    = rx_mode & attach & ge_step;
  assign rx_push     = rx_offer & ~rx_full;
  assign rx_overflow = rx_offer & rx_full;
  assign rx_data     = {32{rx_push}} & lsr_step;

  always_comb begin
    lsr_att   = lsr_step;
    count_att = count_step;
    if (tx_pop) begin
      lsr_att   = tx_head;
      count_att = 6'd0;
    end
    if (rx_offer) begin
      lsr_att   = 32'd0;
      count_att = 6'd0;
    end
  end

  // Ops
  assign op_en_tx       = op_valid & (op_code == OpEnableTx);
  assign op_en_rx       = op_valid & (op_code == OpEnableRx);
  assign op_dis         = op_valid & (op_code == OpDisable);
  assign op_set_state   = op_valid & (op_code == OpSetState);
  assign op_clr_counter = op_valid & (op_code == OpClrCounter);
  assign op_clr_event   = op_valid & (op_code == OpClrEvent);
  assign op_feed_on     = op_valid & (op_code == OpFeedOn);
  assign op_feed_off    = op_valid & (op_code == OpFeedOff);
  assign op_clr_crc     = op_valid & (op_code == OpClrCrc);
  assign op_clr_under   = op_valid & (op_code == OpClrUnder);

  assign en_tx = op_en_tx & ~halt_dis;
  assign en_rx = op_en_rx & ~halt_dis;
  assign en    = en_tx | en_rx;
  assign dis   = op_dis | halt_dis;

  // Next state, in R19 order
  always_comb begin
    mode_d = mode_q;
    if (dis)         mode_d = ModeDis;
    else if (en_tx)  mode_d = ModeTx;
    else if (en_rx)  mode_d = ModeRx;
  end

  always_comb begin
    state_d = state_q;
    if (step)           state_d = nxt;
    if (op_set_state)   state_d = op_arg[StateW-1:0];
    if (mov_we_state)   state_d = mov_wdata[StateW-1:0];
  end

  always_comb begin
    counter_d = counter_q;
    if (step) begin
      unique case (cop)
        2'd1:    counter_d = (counter_q == 8'hFF) ? 8'hFF : counter_q + 8'd1;
        2'd2:    counter_d = 8'd0;
        2'd3:    counter_d = 8'd1;
        default: counter_d = counter_q;
      endcase
    end
    if (op_clr_counter) counter_d = 8'd0;
  end

  assign event_d    = (step & evt) | (event_q & ~op_clr_event);
  assign underrun_d = underrun | (underrun_q & ~op_clr_under);

  always_comb begin
    sym_d = sym_q;
    if (tick & ~underrun) sym_d = osym;
  end

  always_comb begin
    lsr_d   = lsr_att;
    count_d = count_att;
    if (en_rx) count_d = 6'd0;
    if (mov_we_lsr) begin
      lsr_d   = mov_wdata;
      count_d = 6'd0;
    end
  end

  always_comb begin
    crc_d = crc_step;
    if (op_clr_crc)   crc_d = 32'd0;
    if (mov_we_crc)   crc_d = mov_wdata & crc_mask;
  end

  always_comb begin
    feed_d = feed_q;
    if (op_feed_on)       feed_d = 1'b1;
    else if (op_feed_off) feed_d = 1'b0;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      mode_q     <= ModeDis;
      state_q    <= '0;
      counter_q  <= 8'd0;
      event_q    <= 1'b0;
      underrun_q <= 1'b0;
      sym_q      <= 2'd0;
      lsr_q      <= 32'd0;
      count_q    <= 6'd32;
      crc_q      <= 32'd0;
      feed_q     <= 1'b0;
    end else begin
      mode_q     <= mode_d;
      state_q    <= state_d;
      counter_q  <= counter_d;
      event_q    <= event_d;
      underrun_q <= underrun_d;
      sym_q      <= sym_d;
      lsr_q      <= lsr_d;
      count_q    <= count_d;
      crc_q      <= crc_d;
      feed_q     <= feed_d;
    end
  end

  // Pin drive (R8)
  always_comb begin
    unique case (sym_q)
      2'd0:    sym_map = outmap[2:0];
      2'd1:    sym_map = outmap[5:3];
      2'd2:    sym_map = outmap[8:6];
      default: sym_map = outmap[11:9];
    endcase
    av = sym_map[0];
    bv = sym_map[1];
    oe = sym_map[2];
    for (int i = 0; i < 8; i++) begin
      drv_mask[i] = tx_mode & ((pin_a == 3'(i)) | (pin_b == 3'(i)));
      drv_val[i]  = tx_mode & ((pin_b == 3'(i)) ? bv : ((pin_a == 3'(i)) ? av : 1'b0));
      drv_oe[i]   = drv_mask[i] & oe;
    end
  end

  // Status
  assign flags     = {underrun_q, hit, lsr_empty, event_q};
  assign lct_state = 4'(state_q);
  assign lsr       = lsr_q;
  assign crc       = crc_q;
  assign tx_owned  = tx_mode & attach;
  assign rx_owned  = rx_mode & attach;
endmodule
