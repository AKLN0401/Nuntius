// Bit timer: phase register, RX edge detector, and resynchronization.
module pe_lane_timer (
  input  logic        clk,
  input  logic        rst_n,
  // Decoded configuration
  input  logic [15:0] p,
  input  logic [15:0] s,
  input  logic [1:0]  sync_mode,
  input  logic [1:0]  edge_sel,
  input  logic [7:0]  sjw,
  // Lane state and pin
  input  logic        pin_a_val,
  input  logic        tx_mode,
  input  logic        rx_mode,
  input  logic        en,
  input  logic        en_rx,
  output logic        tick,
  output logic        strobe,
  output logic [15:0] phase
);
  logic [15:0] phase_q, phase_d;
  logic        prev_a_q, prev_a_d;
  logic        done_q, done_d;
  logic        first_q, first_d;

  logic [16:0] inc;
  logic        inc_eq_p, inc_gt_p;
  logic [15:0] free_running, one_mod_p, back, target;
  logic [16:0] fwd_sum;
  logic [15:0] fwd;
  logic        edge_hit, rsync, use_back;
  logic [15:0] sjw16;

  assign phase = phase_q;
  assign sjw16 = {8'd0, sjw};

  assign inc      = {1'b0, phase_q} + 17'd1;
  assign inc_eq_p = (inc == {1'b0, p});
  assign inc_gt_p = (inc > {1'b0, p});

  assign tick   = tx_mode & inc_eq_p;
  assign strobe = rx_mode & (phase_q == s);

  assign free_running = (inc_eq_p | inc_gt_p) ? 16'd0 : inc[15:0];
  assign one_mod_p    = (p == 16'd1) ? 16'd0 : 16'd1;
  assign back         = (phase_q > sjw16) ? (phase_q - sjw16 + 16'd1) : 16'd1;
  assign fwd_sum      = {1'b0, phase_q} + {9'd0, sjw} + 17'd1;
  assign fwd          = (fwd_sum < {1'b0, p}) ? fwd_sum[15:0] :
                        (fwd_sum == {1'b0, p}) ? 16'd0 : 16'd1;
  assign use_back     = (phase_q < {1'b0, p[15:1]});

  always_comb begin
    unique case (edge_sel)
      2'd1:    edge_hit = prev_a_q & ~pin_a_val;
      2'd2:    edge_hit = prev_a_q ^ pin_a_val;
      default: edge_hit = ~prev_a_q & pin_a_val;
    endcase
  end

  assign rsync = rx_mode & edge_hit & (phase_q != 16'd0) & ~done_q &
                 ((sync_mode != 2'd0) | first_q);

  assign target = (first_q | (sync_mode == 2'd1) | inc_gt_p) ? one_mod_p :
                  use_back ? back : fwd;

  always_comb begin
    phase_d = phase_q;
    if (en)                      phase_d = 16'd0;
    else if (tx_mode | rx_mode)  phase_d = rsync ? target : free_running;
  end

  always_comb begin
    prev_a_d = prev_a_q;
    if (en | rx_mode) prev_a_d = pin_a_val;
  end

  always_comb begin
    done_d = done_q;
    if (en)                         done_d = 1'b0;
    else if (rsync)                 done_d = 1'b1;
    else if (rx_mode & inc_eq_p)    done_d = 1'b0;
  end

  always_comb begin
    first_d = first_q;
    if (en_rx)                first_d = 1'b1;
    else if (!en && rsync)    first_d = 1'b0;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      phase_q  <= 16'd0;
      prev_a_q <= 1'b0;
      done_q   <= 1'b0;
      first_q  <= 1'b0;
    end else begin
      phase_q  <= phase_d;
      prev_a_q <= prev_a_d;
      done_q   <= done_d;
      first_q  <= first_d;
    end
  end
endmodule
