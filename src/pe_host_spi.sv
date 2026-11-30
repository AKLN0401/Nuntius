// Host SPI target: converts synchronized SCK/CS_n/MOSI transactions into
// word-level host bus accesses and shifts read data or STATUS out on MISO.
module pe_host_spi (
  input  logic        clk,
  input  logic        rst_n,
  // SPI pins, already synchronized to clk
  input  logic        sck,
  input  logic        cs_n,
  input  logic        mosi,
  output logic        miso,
  // Host bus
  output logic [15:0] bus_addr,
  output logic        bus_we,
  output logic [31:0] bus_wdata,
  output logic        bus_re,
  input  logic [31:0] bus_rdata,
  output logic        bus_pop,
  input  logic [7:0]  status,
  output logic        spi_err_set
);

  typedef enum logic [2:0] {
    PhIgnore,
    PhCmd,
    PhAddrHi,
    PhAddrLo,
    PhDummy,
    PhRdata,
    PhWdata,
    PhStatus
  } phase_e;

  phase_e       phase_q, phase_d;
  logic         sck_q;
  logic [3:0]   seq_q;
  logic [15:0]  addr_q;
  logic [15:0]  bus_addr_d, bus_addr_q;
  logic [31:0]  data_q;
  logic         miso_q;

  logic         rise, fall, commit, load;
  logic [1:0]   k;
  logic         fifo, carry;
  logic [15:0]  addr_inc;
  logic [7:0]   cmd;
  logic         out_bit;
  logic [1:0]   ks;

  assign rise   = ~cs_n & sck & ~sck_q;
  assign fall   = ~cs_n & ~sck & sck_q;
  assign commit = (seq_q == 4'd8);
  assign load   = (seq_q == 4'd9);
  assign cmd    = data_q[7:0];
  assign k      = addr_q[1:0];
  assign fifo   = (addr_q[15:12] == 4'h7);
  assign carry  = (addr_q[1:0] == 2'd3);
  assign addr_inc = {addr_q[15:2] + {13'd0, carry & ~fifo}, addr_q[1:0] + 2'd1};

  // Phase FSM
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) phase_q <= PhIgnore;
    else        phase_q <= phase_d;
  end

  always_comb begin
    phase_d = phase_q;
    if (cs_n) begin
      phase_d = PhCmd;
    end else if (commit) begin
      unique case (phase_q)
        PhCmd: begin
          if (cmd == 8'h02 || cmd == 8'h03) phase_d = PhAddrHi;
          else if (cmd == 8'h05)            phase_d = PhStatus;
          else                              phase_d = PhIgnore;
        end
        PhAddrHi: phase_d = PhAddrLo;
        PhAddrLo: begin
          if (cmd == 8'h03) phase_d = PhDummy;
          else        phase_d = PhWdata;
        end
        PhDummy:  phase_d = PhRdata;
        PhRdata:  phase_d = PhRdata;
        PhWdata:  phase_d = PhWdata;
        PhStatus: phase_d = PhStatus;
        PhIgnore: phase_d = PhIgnore;
        default:  phase_d = phase_q;
      endcase
    end
  end

  // Sequence counter and edge history
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_q <= 1'b0;
      seq_q <= 4'd0;
    end else begin
      sck_q <= sck;
      if (cs_n)               seq_q <= 4'd0;
      else if (seq_q == 4'd8) seq_q <= 4'd9;
      else if (seq_q == 4'd9) seq_q <= 4'd0;
      else if (rise)          seq_q <= seq_q + 4'd1;
    end
  end

  // Address register
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      addr_q <= 16'd0;
    end else if (rise && (phase_q == PhAddrHi || phase_q == PhAddrLo)) begin
      addr_q <= {addr_q[14:0], mosi};
    end else if (commit && (phase_q == PhRdata || phase_q == PhWdata)) begin
      addr_q <= addr_inc;
    end
  end

  // Shared data register
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      data_q <= 32'd0;
    end else if (load && phase_q == PhRdata && k == 2'd0) begin
      data_q <= bus_rdata;
    end else if ((commit && phase_q == PhCmd && cmd == 8'h05) ||
                 (commit && phase_q == PhStatus)) begin
      data_q[7:0] <= status;
    end else if (commit && phase_q == PhAddrLo) begin
      data_q <= 32'd0;
    end else if (rise && phase_q == PhCmd) begin
      data_q[7:0] <= {data_q[6:0], mosi};
    end else if (rise && phase_q == PhWdata) begin
      unique case (k)
        2'd0:    data_q[7:0]   <= {data_q[6:0], mosi};
        2'd1:    data_q[15:8]  <= {data_q[14:8], mosi};
        2'd2:    data_q[23:16] <= {data_q[22:16], mosi};
        2'd3:    data_q[31:24] <= {data_q[30:24], mosi};
        default: data_q[7:0]   <= {data_q[6:0], mosi};
      endcase
    end
  end

  // Strobes and bus
  assign bus_we = commit & (phase_q == PhWdata) & (k == 2'd3);
  assign bus_re = commit & (((phase_q == PhDummy) & (k == 2'd0)) |
                            ((phase_q == PhRdata) & (k == 2'd3)));
  assign bus_pop = commit & (phase_q == PhRdata) & (k == 2'd0);
  assign spi_err_set = commit & (phase_q == PhCmd) &
                       (cmd != 8'h02) & (cmd != 8'h03) & (cmd != 8'h05);

  // Registered to cut the incrementer from target timing paths. bus_addr_d last changes at least
  // one byte before any strobe (commit cycles are 7+ cycles apart), so the copy is equal at strobes.
  assign bus_addr_d = {((phase_q == PhRdata) & (k == 2'd3)) ? addr_inc[15:2] : addr_q[15:2],
                       2'b00};

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) bus_addr_q <= 16'd0;
    else        bus_addr_q <= bus_addr_d;
  end

  assign bus_addr  = bus_addr_q;
  assign bus_wdata = data_q;

  // MISO
  assign ks      = (phase_q == PhStatus) ? 2'd0 : k;
  assign out_bit = ((phase_q == PhRdata) | (phase_q == PhStatus)) ?
                   data_q[{ks, ~seq_q[2:0]}] : 1'b0;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)      miso_q <= 1'b0;
    else if (cs_n)   miso_q <= 1'b0;
    else if (fall)   miso_q <= out_bit;
  end

  assign miso = miso_q;

endmodule
