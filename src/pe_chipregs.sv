// Chip-wide registers: sticky errors, shared IRQ flags, free-running timestamp, status and levels views.
module pe_chipregs #(
  parameter int FifoLevelW = 3
) (
  input  logic                  clk,
  input  logic                  rst_n,
  // Host register port (page 0x8000)
  input  logic                  cfg_we,
  input  logic [11:0]           cfg_off,
  input  logic [31:0]           cfg_wdata,
  output logic [31:0]           cfg_rdata,
  // Errors
  input  logic [10:0]           err_set,
  // IRQ
  input  logic [7:0]            irq_set0,
  input  logic [7:0]            irq_clr0,
  input  logic [7:0]            irq_set1,
  input  logic [7:0]            irq_clr1,
  output logic [7:0]            irq,
  // Status inputs
  input  logic [1:0]            running,
  input  logic [1:0]            tx_full,
  input  logic [1:0]            rx_empty,
  input  logic [FifoLevelW-1:0] tx_level0,
  input  logic [FifoLevelW-1:0] rx_level0,
  input  logic [FifoLevelW-1:0] tx_level1,
  input  logic [FifoLevelW-1:0] rx_level1,
  // Outputs
  output logic [7:0]            status,
  output logic [15:0]           levels,
  output logic [31:0]           timestamp
);

  logic [10:0] err_q;
  logic [7:0]  irq_q;
  logic [7:0]  irq_hclr_q;
  logic [31:0] time_q;

  logic [9:0] word;
  logic       wr_err;
  logic       wr_irq;

  assign word   = cfg_off[11:2];
  assign wr_err = cfg_we & (word == 10'd1);
  assign wr_irq = cfg_we & (word == 10'd2);

  logic unused;
  assign unused = &{1'b0, cfg_off[1:0], cfg_wdata[31:11]};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      err_q      <= 11'd0;
      irq_q      <= 8'd0;
      irq_hclr_q <= 8'd0;
      time_q     <= 32'd0;
    end else begin
      err_q      <= (err_q | err_set) & ~(wr_err ? cfg_wdata[10:0] : 11'd0);
      irq_hclr_q <= wr_irq ? cfg_wdata[7:0] : 8'd0;
      irq_q      <= (irq_q & ~(irq_clr0 | irq_clr1 | irq_hclr_q)) | irq_set0 | irq_set1;
      time_q     <= time_q + 32'd1;
    end
  end

  assign irq       = irq_q;
  assign timestamp = time_q;

  assign status = {~tx_full[1], ~rx_empty[1], ~tx_full[0], ~rx_empty[0],
                   (err_q != 11'd0), irq_q[7], running[1], running[0]};

  assign levels = {{(4 - FifoLevelW){1'b0}}, rx_level1,
                   {(4 - FifoLevelW){1'b0}}, tx_level1,
                   {(4 - FifoLevelW){1'b0}}, rx_level0,
                   {(4 - FifoLevelW){1'b0}}, tx_level0};

  always_comb begin
    cfg_rdata = 32'd0;
    unique case (word)
      10'd0:   cfg_rdata = {24'd0, status};
      10'd1:   cfg_rdata = {21'd0, err_q};
      10'd2:   cfg_rdata = {24'd0, irq_q};
      10'd3:   cfg_rdata = {16'd0, levels};
      10'd4:   cfg_rdata = time_q;
      default: cfg_rdata = 32'd0;
    endcase
  end

endmodule
