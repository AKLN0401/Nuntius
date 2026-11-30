// Static pin crossbar: maps engine logical pins to protocol pads, with a flop per output pad.
module pe_crossbar (
  input  logic        clk,
  input  logic        rst_n,
  // Host register port (page 0x6000)
  input  logic        cfg_we,
  input  logic [11:0] cfg_off,
  input  logic [31:0] cfg_wdata,
  output logic [31:0] cfg_rdata,
  output logic        cfg_err_set,
  // Input side
  input  logic [12:0] pad_in,
  output logic [7:0]  lin0,
  output logic [7:0]  lin1,
  // Output side
  input  logic [7:0]  val0,
  input  logic [7:0]  oe0,
  input  logic [7:0]  val1,
  input  logic [7:0]  oe1,
  output logic [6:0]  uo,
  output logic [7:0]  uio_out,
  output logic [7:0]  uio_oe
);

  logic [4:0] owner_q [15];
  logic [3:0] insel_q [2][8];

  logic [9:0] word;
  logic       is_owner;
  logic       is_insel;
  logic [3:0] insel_idx;

  assign word      = cfg_off[11:2];
  assign is_owner  = (word < 10'd15);
  assign is_insel  = (word[9:4] == 6'd1);
  assign insel_idx = word[3:0];

  logic unused;
  assign unused = &{1'b0, cfg_off[1:0], cfg_wdata[31:5]};

  assign cfg_err_set = cfg_we & ((is_owner & (cfg_wdata[1:0] == 2'd3)) |
                                 (is_insel & (cfg_wdata[3:0] > 4'd12)));

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int p = 0; p < 15; p++) owner_q[p] <= 5'd0;
      for (int e = 0; e < 2; e++) begin
        for (int l = 0; l < 8; l++) insel_q[e][l] <= 4'd0;
      end
    end else if (cfg_we) begin
      if (is_owner) owner_q[word[3:0]] <= cfg_wdata[4:0];
      if (is_insel) insel_q[insel_idx[3]][insel_idx[2:0]] <= cfg_wdata[3:0];
    end
  end

  always_comb begin
    cfg_rdata = 32'd0;
    if (is_owner)      cfg_rdata = {27'd0, owner_q[word[3:0]]};
    else if (is_insel) cfg_rdata = {28'd0, insel_q[insel_idx[3]][insel_idx[2:0]]};
  end

  // INSEL 13-15 select pad 0
  logic [15:0] pad_ext;
  assign pad_ext = {{3{pad_in[0]}}, pad_in};

  always_comb begin
    for (int l = 0; l < 8; l++) begin
      lin0[l] = pad_ext[insel_q[0][l]];
      lin1[l] = pad_ext[insel_q[1][l]];
    end
  end

  logic [14:0] pad_val;
  logic [14:7] pad_oe;

  always_comb begin
    pad_val = 15'd0;
    pad_oe  = 8'd0;
    for (int p = 0; p < 15; p++) begin
      if (owner_q[p][1:0] == 2'd1) begin
        pad_val[p] = val0[owner_q[p][4:2]];
        if (p >= 7) pad_oe[p] = oe0[owner_q[p][4:2]];
      end else if (owner_q[p][1:0] == 2'd2) begin
        pad_val[p] = val1[owner_q[p][4:2]];
        if (p >= 7) pad_oe[p] = oe1[owner_q[p][4:2]];
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      uo      <= 7'd0;
      uio_out <= 8'd0;
      uio_oe  <= 8'd0;
    end else begin
      uo      <= pad_val[6:0];
      uio_out <= pad_val[14:7];
      uio_oe  <= pad_oe;
    end
  end

endmodule
