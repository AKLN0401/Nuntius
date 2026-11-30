// Formal wrapper for pe_fifo. Proves, from spec.md R1-R7: level equals accepted pushes
// minus accepted pops (P1), full pushes and empty pops are dropped (P2), first-in
// first-out integrity of an arbitrary symbolic word (P3), and head equals the oldest
// word of a shadow queue, 0 when empty (P4). rst_n may be asserted at any cycle.
module fifo_formal #(
  parameter int Depth = 4,
  parameter int Width = 32,
  parameter int CoverAsAssert = -1  // goal index g: assert(!goal[g]); a bmc FAIL means goal g is reached
) (
  input logic             clk,
  input logic             rst_n,
  input logic             push,
  input logic [Width-1:0] push_data,
  input logic             pop
);

  localparam int LevelW = $clog2(Depth + 1);
  localparam int CntW   = $clog2(Depth) + 2;

  logic [Width-1:0]   head;
  logic               full, empty;
  logic [LevelW-1:0]  level;

  pe_fifo #(.Depth(Depth), .Width(Width)) dut (
    .clk(clk), .rst_n(rst_n), .push(push), .push_data(push_data),
    .pop(pop), .head(head), .full(full), .empty(empty), .level(level)
  );

  logic past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;

  // Reset is low in the first cycle; later it is unconstrained.
  always @(*) if (!past_valid) assume (!rst_n);

  // Reference model from the spec: shadow queue, index 0 is the oldest word.
  logic [Width-1:0]  q [Depth];
  logic [LevelW-1:0] m_level = '0;
  logic              m_push_acc, m_pop_acc;

  always @(*) begin
    m_push_acc = push && (m_level != LevelW'(Depth));
    m_pop_acc  = pop && (m_level != '0);
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      m_level <= '0;
    end else begin
      if (m_pop_acc) begin
        for (int i = 0; i < Depth - 1; i++) q[i] <= q[i + 1];
      end
      if (m_push_acc) q[m_pop_acc ? m_level - LevelW'(1) : m_level] <= push_data;
      m_level <= m_level + LevelW'(m_push_acc) - LevelW'(m_pop_acc);
    end
  end

  // P3 tracking: the k-th accepted push (counted modulo 2^CntW, larger than Depth) carries data_t.
  logic [CntW-1:0] k;
  assign k = $anyconst;
  logic [CntW-1:0]  push_cnt = '0;
  logic [CntW-1:0]  pop_cnt  = '0;
  logic [Width-1:0] data_t;
  logic             tracked = 1'b0;
  logic             done    = 1'b0;

  always @(posedge clk) begin
    if (!rst_n) begin
      push_cnt <= '0;
      pop_cnt  <= '0;
      tracked  <= 1'b0;
      done     <= 1'b0;
    end else begin
      if (m_push_acc) begin
        push_cnt <= push_cnt + 1'b1;
        if (!tracked && !done && push_cnt == k) begin
          tracked <= 1'b1;
          data_t  <= push_data;
        end
      end
      if (m_pop_acc) begin
        pop_cnt <= pop_cnt + 1'b1;
        if (tracked && pop_cnt == k) begin
          tracked <= 1'b0;
          done    <= 1'b1;
        end
      end
    end
  end

  logic past_rst_n = 1'b0, past_full = 1'b0;
  logic [LevelW-1:0] past_level = '0;
  logic past_push = 1'b0, past_pop = 1'b0, past_empty = 1'b0;
  always @(posedge clk) begin
    past_rst_n <= rst_n;
    past_full  <= full;
    past_empty <= empty;
    past_level <= level;
    past_push  <= push;
    past_pop   <= pop;
  end

  always @(posedge clk) begin
    if (past_valid && rst_n) begin
      // P1
      assert (level == m_level);
      assert (level <= LevelW'(Depth));
      assert (full == (m_level == LevelW'(Depth)));
      assert (empty == (m_level == '0));
      // P2: push while full and pop while empty are dropped (R2, R4)
      if (past_rst_n && past_push && !past_pop && past_full)  assert (level == past_level);
      if (past_rst_n && past_pop && !past_push && past_empty) assert (level == past_level);
      if (past_rst_n && past_push && past_pop && past_full)   assert (level == past_level - LevelW'(1));
      if (past_rst_n && past_push && past_pop && past_empty)  assert (level == LevelW'(1));
      // R5: both accepted, level unchanged
      if (past_rst_n && past_push && past_pop && !past_full && !past_empty) assert (level == past_level);
      // P3
      if (tracked && pop_cnt == k) assert (head == data_t);
      // P4
      if (m_level != '0) assert (head == q[0]);
      else               assert (head == '0);
    end
    // Reset state: with rst_n low the outputs show empty, level 0, head 0.
    if (past_valid && !rst_n) begin
      assert (level == '0);
      assert (empty);
      assert (!full);
      assert (head == '0);
    end
  end

  logic seen_full = 1'b0;
  always @(posedge clk) begin
    if (!rst_n) seen_full <= 1'b0;
    else if (full) seen_full <= 1'b1;
  end

  logic [5:0] goal;
  always @(*) begin
    goal[0] = full;
    goal[1] = seen_full && empty;
    goal[2] = push && pop && full;
    goal[3] = push && pop && empty;
    goal[4] = push && pop && level == LevelW'(1);
    goal[5] = done;
  end

  for (genvar g = 0; g < 6; g++) begin : g_goal
    always @(posedge clk) begin
      if (past_valid && rst_n) begin
        if (CoverAsAssert == g)     assert (!goal[g]);
        else if (CoverAsAssert < 0) cover (goal[g]);
      end
    end
  end

endmodule
