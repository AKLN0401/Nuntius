// Lane configuration registers, write decode, R3 error outputs, field decode, and read mux.
module pe_lane_cfg (
  input  logic        clk,
  input  logic        rst_n,
  // Host register port
  input  logic        cfg_we,
  input  logic [7:0]  cfg_off,
  input  logic [31:0] cfg_wdata,
  output logic [31:0] cfg_rdata,
  output logic        lane_cfg_set,
  output logic        cfg_err_set,
  // Debug values for reads
  input  logic [3:0]  dbg_state,
  input  logic [7:0]  dbg_counter,
  input  logic [3:0]  dbg_flags,
  input  logic [31:0] dbg_lsr,
  input  logic [5:0]  dbg_count,
  input  logic [31:0] dbg_crc,
  input  logic [15:0] dbg_phase,
  // Decoded fields
  output logic [15:0] p,
  output logic [15:0] s,
  output logic [1:0]  sync_mode,
  output logic [1:0]  edge_sel,
  output logic [7:0]  sjw,
  output logic [2:0]  pin_a,
  output logic [2:0]  pin_b,
  output logic [1:0]  sel1_src,
  output logic [1:0]  sel2_src,
  output logic [7:0]  k,
  output logic [11:0] outmap,
  output logic [31:0] crcpoly,
  output logic [31:0] crc_mask,
  output logic [31:0] crc_msb_sel,
  output logic [5:0]  t,
  output logic        dir,
  output logic        attach
);
  logic [31:0] timer_q;
  logic [11:0] sync_q;
  logic [2:0]  lct_a_q, lct_b_q;
  logic [1:0]  lct_s1_q, lct_s2_q;
  logic [7:0]  lct_k_q;
  logic [11:0] outmap_q;
  logic [31:0] crcpoly_q;
  logic [5:0]  crcw_q;
  logic [6:0]  lsrcfg_q;

  logic [5:0]  word;
  logic        unused_off;
  logic        we_timer, we_sync, we_lct, we_outmap, we_poly, we_crcw, we_lsrcfg;
  logic        timer_err, sync_err, crcw_err;
  logic [5:0]  crc_w;
  logic [15:0] timer_lo;

  assign word       = cfg_off[7:2];
  assign unused_off = &{1'b0, cfg_off[1:0]};

  assign we_timer  = cfg_we & (word == 6'd0);
  assign we_sync   = cfg_we & (word == 6'd1);
  assign we_lct    = cfg_we & (word == 6'd2);
  assign we_outmap = cfg_we & (word == 6'd3);
  assign we_poly   = cfg_we & (word == 6'd4);
  assign we_crcw   = cfg_we & (word == 6'd5);
  assign we_lsrcfg = cfg_we & (word == 6'd6);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      timer_q   <= 32'h0000_0001;
      sync_q    <= 12'h010;
      lct_a_q   <= 3'd0;
      lct_b_q   <= 3'd0;
      lct_s1_q  <= 2'd0;
      lct_s2_q  <= 2'd0;
      lct_k_q   <= 8'd0;
      outmap_q  <= 12'd0;
      crcpoly_q <= 32'd0;
      crcw_q    <= 6'd1;
      lsrcfg_q  <= 7'd0;
    end else begin
      if (we_timer) timer_q <= cfg_wdata;
      if (we_sync)  sync_q  <= cfg_wdata[11:0];
      if (we_lct) begin
        lct_a_q  <= cfg_wdata[2:0];
        lct_b_q  <= cfg_wdata[6:4];
        lct_s1_q <= cfg_wdata[9:8];
        lct_s2_q <= cfg_wdata[11:10];
        lct_k_q  <= cfg_wdata[23:16];
      end
      if (we_outmap) outmap_q  <= cfg_wdata[11:0];
      if (we_poly)   crcpoly_q <= cfg_wdata;
      if (we_crcw)   crcw_q    <= cfg_wdata[5:0];
      if (we_lsrcfg) lsrcfg_q  <= cfg_wdata[6:0];
    end
  end

  // Errors from write data (R3)
  assign timer_err = (cfg_wdata[15:0] == 16'd0) || (cfg_wdata[31:16] >= cfg_wdata[15:0]);
  assign sync_err  = (cfg_wdata[1:0] == 2'd3) || (cfg_wdata[3:2] == 2'd3) ||
                     (cfg_wdata[11:4] == 8'd0);
  assign crcw_err  = (cfg_wdata[5:0] == 6'd0) || (cfg_wdata[5:0] > 6'd32);

  assign lane_cfg_set = (we_timer & timer_err) | (we_sync & sync_err) | (we_crcw & crcw_err);
  assign cfg_err_set  = we_lct & (cfg_wdata[2:0] == cfg_wdata[6:4]);

  // Decode (R1)
  assign timer_lo  = timer_q[15:0];
  assign p         = (timer_lo == 16'd0) ? 16'd1 : timer_lo;
  assign s         = (timer_q[31:16] < p) ? timer_q[31:16] : 16'd0;
  assign sync_mode = (sync_q[1:0] == 2'd3) ? 2'd0 : sync_q[1:0];
  assign edge_sel  = (sync_q[3:2] == 2'd3) ? 2'd0 : sync_q[3:2];
  assign sjw       = (sync_q[11:4] == 8'd0) ? 8'd1 : sync_q[11:4];
  assign pin_a     = lct_a_q;
  assign pin_b     = lct_b_q;
  assign sel1_src  = lct_s1_q;
  assign sel2_src  = lct_s2_q;
  assign k         = lct_k_q;
  assign outmap    = outmap_q;
  assign crcpoly   = crcpoly_q;
  assign crc_w     = (crcw_q == 6'd0) ? 6'd1 : (crcw_q > 6'd32) ? 6'd32 : crcw_q;
  assign t         = (lsrcfg_q[4:0] == 5'd0) ? 6'd32 : {1'b0, lsrcfg_q[4:0]};
  assign dir       = lsrcfg_q[5];
  assign attach    = lsrcfg_q[6];

  always_comb begin
    for (int i = 0; i < 32; i++) begin
      crc_mask[i] = (crc_w > 6'(i));
    end
    for (int i = 0; i < 31; i++) begin
      crc_msb_sel[i] = crc_mask[i] & ~crc_mask[i+1];
    end
    crc_msb_sel[31] = crc_mask[31];
  end

  // Read (R2)
  always_comb begin
    cfg_rdata = '0;
    unique case (word)
      6'd0:    cfg_rdata = timer_q;
      6'd1:    cfg_rdata = {20'd0, sync_q};
      6'd2:    cfg_rdata = {8'd0, lct_k_q, 4'd0, lct_s2_q, lct_s1_q, 1'b0, lct_b_q, 1'b0, lct_a_q};
      6'd3:    cfg_rdata = {20'd0, outmap_q};
      6'd4:    cfg_rdata = crcpoly_q;
      6'd5:    cfg_rdata = {26'd0, crcw_q};
      6'd6:    cfg_rdata = {25'd0, lsrcfg_q};
      6'd8:    cfg_rdata = {28'd0, dbg_state};
      6'd9:    cfg_rdata = {24'd0, dbg_counter};
      6'd10:   cfg_rdata = {28'd0, dbg_flags};
      6'd11:   cfg_rdata = dbg_lsr;
      6'd12:   cfg_rdata = {26'd0, dbg_count};
      6'd13:   cfg_rdata = dbg_crc;
      6'd14:   cfg_rdata = {16'd0, dbg_phase};
      default: cfg_rdata = '0;
    endcase
  end
endmodule
