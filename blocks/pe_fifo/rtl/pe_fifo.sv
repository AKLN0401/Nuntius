// Synchronous word FIFO: circular buffer, one push and one pop per cycle.
// Outputs depend on stored state only, so they show start-of-cycle values.
module pe_fifo #(
  parameter int Depth = 4,
  parameter int Width = 32
) (
  // Clock and asynchronous active-low reset
  input  logic                           clk,
  input  logic                           rst_n,
  // Write port: push is ignored when full
  input  logic                           push,
  input  logic [Width-1:0]               push_data,
  // Read port: pop is ignored when empty; head is 0 when empty
  input  logic                           pop,
  output logic [Width-1:0]               head,
  // Status, decoded from stored level only
  output logic                           full,
  output logic                           empty,
  output logic [$clog2(Depth+1)-1:0]     level
);

  localparam int PtrW   = $clog2(Depth);
  localparam int LevelW = $clog2(Depth + 1);

  logic [Width-1:0]  mem_q [Depth];
  logic [PtrW-1:0]   rd_ptr_q, rd_ptr_d;
  logic [LevelW-1:0] level_q, level_d;
  logic [PtrW-1:0]   wr_ptr;
  logic              push_ok, pop_ok;

  assign full  = (level_q == LevelW'(Depth));
  assign empty = (level_q == '0);
  assign level = level_q;

  assign push_ok = push & ~full;
  assign pop_ok  = pop & ~empty;

  assign wr_ptr = rd_ptr_q + level_q[PtrW-1:0];

  always_comb begin
    level_d = level_q;
    if (push_ok & ~pop_ok)      level_d = level_q + LevelW'(1);
    else if (pop_ok & ~push_ok) level_d = level_q - LevelW'(1);
  end

  assign rd_ptr_d = rd_ptr_q + PtrW'(pop_ok);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_ptr_q <= '0;
      level_q  <= '0;
    end else begin
      rd_ptr_q <= rd_ptr_d;
      level_q  <= level_d;
    end
  end

  for (genvar i = 0; i < Depth; i++) begin : g_entry
    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n)                                 mem_q[i] <= '0;
      else if (push_ok && wr_ptr == PtrW'(i))     mem_q[i] <= push_data;
    end
  end

  assign head = empty ? '0 : mem_q[rd_ptr_q];

endmodule
