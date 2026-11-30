// Instruction decode, condition and stall evaluation, and the architectural
// datapath registers of one Nuntius engine. Combinational outputs are the
// effects of the instruction executing in this cycle (exec); all are 0 when
// exec is 0.
module pe_engine_exec (
  input  logic        clk,
  input  logic        rst_n,
  // Instruction word and execute qualifiers from the sequencer
  input  logic [31:0] ir,
  input  logic        exec,        // an instruction executes this cycle
  input  logic        first,       // first tick of this instruction (effects-done clear)
  // Shift configuration
  input  logic [5:0]  osr_thr,     // 1..32
  input  logic [5:0]  isr_thr,     // 1..32
  input  logic        osr_dir,
  input  logic        isr_dir,
  input  logic        autopull,
  input  logic        autopush,
  // Environment (start of cycle)
  input  logic [7:0]  lin,
  input  logic        tx_empty,
  input  logic [31:0] tx_head,
  input  logic        rx_full,
  input  logic        otx_full,
  input  logic [15:0] levels,
  input  logic [3:0]  lane_flags,
  input  logic [3:0]  lane_state,
  input  logic [31:0] lane_lsr,
  input  logic [31:0] lane_crc,
  input  logic        lane_tx_owned,
  input  logic        lane_rx_owned,
  input  logic [7:0]  irq,
  input  logic [31:0] timestamp,
  // Next-PC interface
  output logic        stall,
  output logic        jump,
  output logic [7:0]  target,
  // FIFOs
  output logic        tx_pop,
  output logic        rx_push,
  output logic [31:0] rx_data,
  output logic        otx_push,
  output logic [31:0] otx_data,
  // Lane
  output logic        lane_op_valid,
  output logic [3:0]  lane_op_code,
  output logic [3:0]  lane_op_arg,
  output logic        mov_we_lsr,
  output logic        mov_we_crc,
  output logic        mov_we_state,
  output logic [31:0] mov_wdata,
  // Shared
  output logic [7:0]  irq_set,
  output logic [7:0]  irq_clr,
  // Errors
  output logic        err_illegal,
  output logic        err_fifo_own,
  output logic        err_rx_overflow,
  output logic        err_tx_overflow,
  // Pins
  output logic [7:0]  out_val,
  output logic [7:0]  out_oe,
  // Debug view for register reads
  output logic [31:0] x,
  output logic [31:0] y,
  output logic [15:0] t,
  output logic [31:0] osr,
  output logic [31:0] isr,
  output logic        to,
  output logic [5:0]  osr_cnt,
  output logic [5:0]  isr_cnt
);

  localparam logic [4:0] OpJmp  = 5'd0;
  localparam logic [4:0] OpWait = 5'd1;
  localparam logic [4:0] OpIn   = 5'd2;
  localparam logic [4:0] OpOut  = 5'd3;
  localparam logic [4:0] OpPush = 5'd4;
  localparam logic [4:0] OpPull = 5'd5;
  localparam logic [4:0] OpMov  = 5'd6;
  localparam logic [4:0] OpSet  = 5'd7;
  localparam logic [4:0] OpAdd  = 5'd8;
  localparam logic [4:0] OpLane = 5'd9;
  localparam logic [4:0] OpIrq  = 5'd10;

  function automatic logic [31:0] bitrev(input logic [31:0] v);
    for (int i = 0; i < 32; i++) begin
      bitrev[i] = v[31 - i];
    end
  endfunction

  function automatic logic [31:0] rotl(input logic [31:0] v, input logic [4:0] s);
    rotl = v;
    if (s[0]) rotl = {rotl[30:0], rotl[31]};
    if (s[1]) rotl = {rotl[29:0], rotl[31:30]};
    if (s[2]) rotl = {rotl[27:0], rotl[31:28]};
    if (s[3]) rotl = {rotl[23:0], rotl[31:24]};
    if (s[4]) rotl = {rotl[15:0], rotl[31:16]};
  endfunction

  // Registers
  logic [31:0] x_q, x_d, y_q, y_d, osr_q, osr_d, isr_q, isr_d;
  logic [15:0] t_q, t_d;
  logic        to_q, to_d;
  logic [5:0]  osr_cnt_q, osr_cnt_d, isr_cnt_q, isr_cnt_d;
  logic [7:0]  outs_q, outs_d, oes_q, oes_d;

  // Decode
  logic [4:0]  op;
  logic        is_jmp, is_wait, is_in, is_out, is_push, is_pull, is_mov, is_set, is_add, is_lane, is_irq;
  logic        illegal;
  logic        do_jmp, do_wait, do_in, do_out, do_push, do_pull, do_mov, do_set, do_add, do_lane, do_irq;
  logic [3:0]  cond;
  logic [3:0]  mdst;
  logic [2:0]  d3;
  logic [5:0]  n;
  logic [31:0] m;

  assign op   = ir[31:27];
  assign cond = ir[11:8];
  assign mdst = ir[18:15];
  assign d3   = ir[18:16];
  assign n    = {ir[4:0] == 5'd0, ir[4:0]};
  assign m    = ~(32'hFFFF_FFFF << n);

  assign is_jmp  = (op == OpJmp);
  assign is_wait = (op == OpWait);
  assign is_in   = (op == OpIn);
  assign is_out  = (op == OpOut);
  assign is_push = (op == OpPush);
  assign is_pull = (op == OpPull);
  assign is_mov  = (op == OpMov);
  assign is_set  = (op == OpSet);
  assign is_add  = (op == OpAdd);
  assign is_lane = (op == OpLane);
  assign is_irq  = (op == OpIrq);

  always_comb begin
    illegal = 1'b0;
    unique case (op)
      OpJmp:   illegal = (cond >= 4'd10);
      OpWait:  illegal = (ir[17:16] == 2'd3) | ((ir[17:16] == 2'd2) & ir[15]);
      OpIn:    illegal = (d3 >= 3'd5);
      OpOut:   illegal = (d3 >= 3'd6);
      OpPush:  illegal = 1'b0;
      OpPull:  illegal = 1'b0;
      OpMov:   illegal = (ir[14:13] == 2'd3) | (mdst == 4'd8) | (mdst == 4'd9) | (mdst >= 4'd12)
                         | (ir[12:9] >= 4'd12);
      OpSet:   illegal = (d3 >= 3'd5);
      OpAdd:   illegal = 1'b0;
      OpLane:  illegal = (mdst >= 4'd10);
      OpIrq:   illegal = (ir[18:17] == 2'd3);
      default: illegal = 1'b1;
    endcase
  end

  assign do_jmp  = exec & is_jmp & ~illegal;
  assign do_wait = exec & is_wait & ~illegal;
  assign do_in   = exec & is_in & ~illegal;
  assign do_out  = exec & is_out & ~illegal;
  assign do_push = exec & is_push;
  assign do_pull = exec & is_pull;
  assign do_mov  = exec & is_mov & ~illegal;
  assign do_set  = exec & is_set & ~illegal;
  assign do_add  = exec & is_add;
  assign do_lane = exec & is_lane & ~illegal;
  assign do_irq  = exec & is_irq & ~illegal;

  assign err_illegal = exec & illegal;

  // Conditions from flops and inputs
  logic x_zero, y_zero, x_ne_y, t_zero, osr_ge, isr_ge;
  assign x_zero = (x_q == 32'd0);
  assign y_zero = (y_q == 32'd0);
  assign x_ne_y = (x_q != y_q);
  assign t_zero = (t_q == 16'd0);
  assign osr_ge = (osr_cnt_q >= osr_thr);
  assign isr_ge = (isr_cnt_q >= isr_thr);

  // JMP
  logic taken;
  always_comb begin
    taken = 1'b0;
    unique case (cond)
      4'd0:    taken = 1'b1;
      4'd1:    taken = x_zero;
      4'd2:    taken = ~x_zero;
      4'd3:    taken = y_zero;
      4'd4:    taken = ~y_zero;
      4'd5:    taken = x_ne_y;
      4'd6:    taken = lin[ir[14:12]];
      4'd7:    taken = ~osr_ge;
      4'd8:    taken = to_q;
      4'd9:    taken = lane_flags[0];
      default: taken = 1'b0;
    endcase
  end

  // WAIT
  logic wait_val, wait_hit, wait_tmo;
  always_comb begin
    wait_val = 1'b0;
    unique case (ir[17:16])
      2'd0:    wait_val = lin[ir[15:13]];
      2'd1:    wait_val = irq[ir[15:13]];
      2'd2:    wait_val = lane_flags[ir[14:13]];
      default: wait_val = 1'b0;
    endcase
  end
  assign wait_hit = (wait_val == ir[18]);
  assign wait_tmo = ir[12];

  // IN
  logic [31:0] in_d, in_dm, in_pre, in_rot, in_new;
  logic [6:0]  in_cnt_sum;
  logic [5:0]  in_cnt, isr_need;
  logic        ap_hit;
  always_comb begin
    in_d = 32'd0;
    unique case (d3)
      3'd0:    in_d = {24'd0, lin};
      3'd1:    in_d = x_q;
      3'd2:    in_d = y_q;
      3'd4:    in_d = timestamp;
      default: in_d = 32'd0;
    endcase
  end
  assign in_dm      = in_d & m;
  assign in_pre     = isr_dir ? isr_q : bitrev((isr_q & ~m) | in_dm);
  assign in_rot     = rotl(in_pre, ir[4:0]);
  assign in_new     = isr_dir ? ((in_rot & ~m) | in_dm) : bitrev(in_rot);
  assign in_cnt_sum = {1'b0, isr_cnt_q} + {1'b0, n};
  assign in_cnt     = (in_cnt_sum > 7'd32) ? 6'd32 : in_cnt_sum[5:0];
  assign isr_need   = isr_thr - isr_cnt_q;
  assign ap_hit     = autopush & (isr_ge | (n >= isr_need));

  // OUT
  logic        loaded, out_ge;
  logic [31:0] out_src, out_z, out_rot, out_data, out_osr;
  logic [6:0]  out_cnt_sum;
  logic [5:0]  out_cnt, out_base;
  assign loaded      = autopull & osr_ge & ~lane_tx_owned;
  assign out_src     = loaded ? tx_head : osr_q;
  assign out_z       = osr_dir ? out_src : bitrev(out_src);
  assign out_rot     = rotl(out_z, ir[4:0]);
  assign out_data    = osr_dir ? (out_rot & m) : (out_src & m);
  assign out_osr     = osr_dir ? (out_rot & ~m) : bitrev(out_rot & ~m);
  assign out_base    = loaded ? 6'd0 : osr_cnt_q;
  assign out_cnt_sum = {1'b0, out_base} + {1'b0, n};
  assign out_cnt     = (out_cnt_sum > 7'd32) ? 6'd32 : out_cnt_sum[5:0];
  assign out_ge      = (out_cnt >= osr_thr);

  // PUSH and PULL
  logic push_other, push_block, push_skip, push_own_blk, push_full, push_act;
  logic pull_block, pull_skip, pull_act;
  assign push_other   = ir[16];
  assign push_block   = ir[17];
  assign push_skip    = ir[18] & ~isr_ge;
  assign push_own_blk = ~push_other & lane_rx_owned;
  assign push_full    = push_other ? otx_full : rx_full;
  assign push_act     = do_push & ~push_skip & ~push_own_blk;
  assign pull_block   = ir[17];
  assign pull_skip    = ir[18] & ~osr_ge;

  // MOV
  logic [31:0] mov_src, mov_val;
  always_comb begin
    mov_src = 32'd0;
    unique case (ir[12:9])
      4'd0:    mov_src = x_q;
      4'd1:    mov_src = y_q;
      4'd2:    mov_src = isr_q;
      4'd3:    mov_src = osr_q;
      4'd4:    mov_src = {24'd0, lin};
      4'd5:    mov_src = {24'd0, oes_q};
      4'd6:    mov_src = {16'd0, t_q};
      4'd7:    mov_src = lane_crc;
      4'd8:    mov_src = timestamp;
      4'd9:    mov_src = {16'd0, levels};
      4'd10:   mov_src = {28'd0, lane_state};
      4'd11:   mov_src = lane_lsr;
      default: mov_src = 32'd0;
    endcase
  end
  always_comb begin
    mov_val = mov_src;
    unique case (ir[14:13])
      2'd1:    mov_val = ~mov_src;
      2'd2:    mov_val = bitrev(mov_src);
      default: mov_val = mov_src;
    endcase
  end

  // IRQ
  logic [7:0] irq_onehot;
  logic [1:0] irq_op;
  assign irq_onehot = 8'd1 << ir[2:0];
  assign irq_op     = ir[18:17];

  // Stall
  logic stall_wait, stall_in, stall_out, stall_push, stall_pull, stall_irq;
  assign stall_wait = do_wait & ~wait_hit & ~(wait_tmo & t_zero);
  assign stall_in   = do_in & ap_hit & ~lane_rx_owned & rx_full;
  assign stall_out  = do_out & autopull & osr_ge & ~lane_tx_owned & tx_empty;
  assign stall_push = push_act & push_full & push_block;
  assign stall_pull = do_pull & ~pull_skip & ~lane_tx_owned & tx_empty & pull_block;
  assign stall_irq  = do_irq & (irq_op == 2'd2) & (first | irq[ir[2:0]]);
  assign stall      = stall_wait | stall_in | stall_out | stall_push | stall_pull | stall_irq;

  logic ok;
  assign ok = ~stall;

  assign pull_act = do_pull & ~pull_skip & ~lane_tx_owned & ok;

  // Jump
  assign target = is_out ? out_data[7:0] : ir[7:0];
  assign jump   = (do_jmp & taken) | (do_out & (d3 == 3'd5) & ok);

  // FIFO outputs
  logic first_pop, second_pop, second_own;
  assign first_pop  = do_out & ok & loaded;
  assign second_pop = do_out & ok & autopull & out_ge & ~loaded & ~lane_tx_owned & ~tx_empty;
  assign second_own = do_out & autopull & out_ge & ~loaded & lane_tx_owned;
  assign tx_pop     = first_pop | second_pop | (pull_act & ~tx_empty);

  assign rx_push  = (do_in & ap_hit & ~lane_rx_owned & ~rx_full)
                  | (push_act & ~push_other & ~rx_full);
  assign rx_data  = is_in ? in_new : isr_q;
  assign otx_push = push_act & push_other & ~otx_full;
  assign otx_data = isr_q;

  // Errors
  assign err_fifo_own = (do_in & ap_hit & lane_rx_owned)
                      | (do_push & ~push_skip & push_own_blk)
                      | (do_pull & ~pull_skip & lane_tx_owned)
                      | (do_out & autopull & osr_ge & lane_tx_owned)
                      | second_own;
  assign err_rx_overflow = push_act & ~push_other & rx_full & ~push_block;
  assign err_tx_overflow = push_act & push_other & otx_full & ~push_block;

  // Lane
  assign lane_op_valid = do_lane;
  assign lane_op_code  = {4{do_lane}} & ir[18:15];
  assign lane_op_arg   = {4{do_lane}} & ir[3:0];
  assign mov_we_crc    = do_mov & (mdst == 4'd7);
  assign mov_we_state  = do_mov & (mdst == 4'd10);
  assign mov_we_lsr    = do_mov & (mdst == 4'd11);
  assign mov_wdata     = {32{mov_we_crc | mov_we_state | mov_we_lsr}} & mov_val;

  // IRQ outputs
  assign irq_set = irq_onehot & {8{do_irq & ((irq_op == 2'd0) | ((irq_op == 2'd2) & first))}};
  assign irq_clr = irq_onehot & {8{do_irq & (irq_op == 2'd1)}};

  // Shared adder for ADD and X--/Y--
  logic        sel_y, wr_x_sum, wr_y_sum;
  logic [31:0] sum, wval;
  assign sel_y    = is_jmp ? (cond == 4'd4) : ir[18];
  assign sum      = (sel_y ? y_q : x_q) + (is_jmp ? 32'hFFFF_FFFF : {{16{ir[15]}}, ir[15:0]});
  assign wr_x_sum = (do_jmp & (cond == 4'd2)) | (do_add & ~ir[18]);
  assign wr_y_sum = (do_jmp & (cond == 4'd4)) | (do_add & ir[18]);
  assign wval     = is_out ? out_data : is_set ? {16'd0, ir[15:0]} : mov_val;

  logic wr_x, wr_y, wr_t, wr_outs, wr_oes;
  assign wr_x    = (do_out & ok & (d3 == 3'd2)) | (do_set & (d3 == 3'd2)) | (do_mov & (mdst == 4'd0));
  assign wr_y    = (do_out & ok & (d3 == 3'd3)) | (do_set & (d3 == 3'd3)) | (do_mov & (mdst == 4'd1));
  assign wr_t    = (do_set & (d3 == 3'd4)) | (do_mov & (mdst == 4'd6));
  assign wr_outs = (do_out & ok & (d3 == 3'd0)) | (do_set & (d3 == 3'd0)) | (do_mov & (mdst == 4'd4));
  assign wr_oes  = (do_out & ok & (d3 == 3'd1)) | (do_set & (d3 == 3'd1)) | (do_mov & (mdst == 4'd5));

  // Next-state logic
  always_comb begin
    x_d = x_q;
    if (wr_x_sum)   x_d = sum;
    else if (wr_x)  x_d = wval;
  end

  always_comb begin
    y_d = y_q;
    if (wr_y_sum)   y_d = sum;
    else if (wr_y)  y_d = wval;
  end

  always_comb begin
    t_d  = t_q;
    to_d = to_q;
    if (do_wait) begin
      if (wait_hit) begin
        to_d = 1'b0;
      end else if (wait_tmo) begin
        if (t_zero) to_d = 1'b1;
        else        t_d  = t_q - 16'd1;
      end
    end
    if (wr_t) t_d = wval[15:0];
  end

  always_comb begin
    outs_d = outs_q;
    oes_d  = oes_q;
    if (exec & first & ir[21]) outs_d[1:0] = ir[20:19];
    if (wr_outs) outs_d = wval[7:0];
    if (wr_oes)  oes_d  = wval[7:0];
  end

  always_comb begin
    osr_d     = osr_q;
    osr_cnt_d = osr_cnt_q;
    if (do_out & ok) begin
      if (second_pop) begin
        osr_d     = tx_head;
        osr_cnt_d = 6'd0;
      end else begin
        osr_d     = out_osr;
        osr_cnt_d = out_cnt;
      end
    end else if (pull_act) begin
      osr_d     = tx_empty ? x_q : tx_head;
      osr_cnt_d = 6'd0;
    end else if (do_mov & (mdst == 4'd3)) begin
      osr_d     = mov_val;
      osr_cnt_d = 6'd0;
    end
  end

  always_comb begin
    isr_d     = isr_q;
    isr_cnt_d = isr_cnt_q;
    if (do_in & ok) begin
      if (ap_hit) begin
        isr_d     = 32'd0;
        isr_cnt_d = 6'd0;
      end else begin
        isr_d     = in_new;
        isr_cnt_d = in_cnt;
      end
    end else if (push_act & ok) begin
      isr_d     = 32'd0;
      isr_cnt_d = 6'd0;
    end else if (do_mov & (mdst == 4'd2)) begin
      isr_d     = mov_val;
      isr_cnt_d = 6'd0;
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      x_q       <= 32'd0;
      y_q       <= 32'd0;
      t_q       <= 16'd0;
      to_q      <= 1'b0;
      osr_q     <= 32'd0;
      osr_cnt_q <= 6'd32;
      isr_q     <= 32'd0;
      isr_cnt_q <= 6'd0;
      outs_q    <= 8'd0;
      oes_q     <= 8'd0;
    end else begin
      x_q       <= x_d;
      y_q       <= y_d;
      t_q       <= t_d;
      to_q      <= to_d;
      osr_q     <= osr_d;
      osr_cnt_q <= osr_cnt_d;
      isr_q     <= isr_d;
      isr_cnt_q <= isr_cnt_d;
      outs_q    <= outs_d;
      oes_q     <= oes_d;
    end
  end

  assign out_val = outs_q;
  assign out_oe  = oes_q;
  assign x       = x_q;
  assign y       = y_q;
  assign t       = t_q;
  assign osr     = osr_q;
  assign isr     = isr_q;
  assign to      = to_q;
  assign osr_cnt = osr_cnt_q;
  assign isr_cnt = isr_cnt_q;

  // The delay field is consumed by the sequencer.
  logic unused_ok;
  assign unused_ok = &{1'b0, ir[26:22]};

endmodule
