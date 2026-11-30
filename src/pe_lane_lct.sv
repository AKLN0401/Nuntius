// LCT table storage with a host write port and one read multiplexer shared by the step and the host.
module pe_lane_lct #(
  parameter int LctStates = 16
) (
  input  logic                         clk,
  input  logic                         rst_n,
  // Lane enabled: the step owns the read multiplexer and host reads return 0
  input  logic                         active,
  // Host table port
  input  logic                         tbl_we,
  input  logic [6:0]                   tbl_idx,
  input  logic [9:0]                   tbl_wdata,
  output logic [9:0]                   tbl_rdata,
  // Step read port
  input  logic [$clog2(LctStates)-1:0] state,
  input  logic [2:0]                   sel,
  output logic [9:0]                   entry
);
  localparam int StateW = $clog2(LctStates);
  localparam int IdxW = StateW + 3;
  localparam int TableDepth = 8 * LctStates;

  logic [9:0]        tbl_q [TableDepth];
  logic [9:0]        row   [8];
  logic [StateW-1:0] rd_state;
  logic [2:0]        rd_sel;
  logic              host_in_range;

  for (genvar j = 0; j < TableDepth; j++) begin : g_entry
    always_ff @(posedge clk or negedge rst_n) begin
      if (!rst_n)                              tbl_q[j] <= '0;
      else if (tbl_we && (tbl_idx == 7'(j)))   tbl_q[j] <= tbl_wdata;
    end
  end

  // The state row is selected from flops and settles early; sel arrives late from pins and the LSR.
  assign rd_state      = active ? state : tbl_idx[IdxW-1:3];
  assign rd_sel        = active ? sel   : tbl_idx[2:0];
  assign host_in_range = (int'(tbl_idx) < TableDepth);

  always_comb begin
    for (int k = 0; k < 8; k++) begin
      row[k] = tbl_q[IdxW'({rd_state, 3'(k)})];
    end
    entry = row[rd_sel];
  end

  assign tbl_rdata = (!active && host_in_range) ? entry : '0;
endmodule
