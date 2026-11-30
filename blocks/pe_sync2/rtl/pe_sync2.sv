// Two-flop synchronizer bringing asynchronous inputs into the clk domain.
module pe_sync2 #(
  parameter int Width = 1
) (
  input  logic             clk,
  input  logic             rst_n,
  input  logic [Width-1:0] d,
  output logic [Width-1:0] q
);

  logic [Width-1:0] sync1_q;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) sync1_q <= '0;
    else        sync1_q <= d;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) q <= '0;
    else        q <= sync1_q;
  end

endmodule
