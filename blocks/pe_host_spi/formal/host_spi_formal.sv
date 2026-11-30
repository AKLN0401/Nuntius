// Formal wrapper for pe_host_spi.
// Proves (under the host assumptions below):
//   P1 strobes (bus_we, bus_re, bus_pop, spi_err_set) are at least 7 cycles apart
//   P2 bus_re and bus_pop never coincide
//   P3 bus_addr in each strobe cycle equals the word address given by a spec-derived
//      transaction model (spec R4, R4a, R5, R6, R6a); P5 adds that the strobes
//      themselves match the model, in the commit cycle only
//   P4 bus_addr[1:0] is 0 in strobe cycles
// Reset: rst_n is 0 in cycle 0 only; async2sync (sby multiclock off) models it.
// Host assumptions (spec "Host assumptions", at this block's synchronized inputs, rise cycle r):
//   sck is 0 in cycle 0 and whenever cs_n is 1; each sck level lasts at least 4 cycles;
//   cs_n and mosi hold their rise-cycle value in cycles r-2..r+2;
//   cs_n changes at least 2 cycles away from any sck edge.
// Define COV_WE, COV_RE_DUMMY, COV_RE_PRE, COV_POP or COV_ERR to turn that cover into an
// assertion, so a bmc counterexample shows the strobe is reachable.
module host_spi_formal (
  input logic        clk,
  input logic        rst_n,
  input logic        sck,
  input logic        cs_n,
  input logic        mosi,
  input logic [31:0] bus_rdata,
  input logic [7:0]  status
);

  logic [15:0] bus_addr;
  logic        bus_we, bus_re, bus_pop, spi_err_set, miso;
  logic [31:0] bus_wdata;

  pe_host_spi dut (
    .clk         (clk),
    .rst_n       (rst_n),
    .sck         (sck),
    .cs_n        (cs_n),
    .mosi        (mosi),
    .miso        (miso),
    .bus_addr    (bus_addr),
    .bus_we      (bus_we),
    .bus_wdata   (bus_wdata),
    .bus_re      (bus_re),
    .bus_rdata   (bus_rdata),
    .bus_pop     (bus_pop),
    .status      (status),
    .spi_err_set (spi_err_set)
  );

  // Input history
  reg first = 1'b1;
  reg sck_p = 1'b0, cs_p = 1'b0, cs_pp = 1'b0, mosi_p = 1'b0, mosi_pp = 1'b0;
  reg chg1 = 1'b0, cchg1 = 1'b0, rise1 = 1'b0, rise2 = 1'b0;
  reg [2:0] run = 3'd0;

  wire sck_chg = (sck != sck_p);
  wire cs_chg  = !first && (cs_n != cs_p);
  wire rise    = sck && !sck_p;

  always @(posedge clk) begin
    first   <= 1'b0;
    sck_p   <= sck;
    cs_p    <= cs_n;
    cs_pp   <= cs_p;
    mosi_p  <= mosi;
    mosi_pp <= mosi_p;
    chg1    <= sck_chg;
    cchg1   <= cs_chg;
    rise1   <= rise;
    rise2   <= rise1;
    if (sck_chg)       run <= 3'd1;
    else if (run != 4) run <= run + 3'd1;
  end

  // Assumptions
  always @(posedge clk) begin
    assume(rst_n == !first);
    if (first) assume(!sck);
    if (cs_n)  assume(!sck);
    if (sck_chg) assume(run == 3'd4);
    if (rise) begin
      assume(cs_n == cs_p && cs_n == cs_pp);
      assume(mosi == mosi_p && mosi == mosi_pp);
    end
    if (rise1) assume(cs_n == cs_p && mosi == mosi_p);
    if (rise2) assume(cs_n == cs_pp && mosi == mosi_pp);
    if (cs_chg) assume(!sck_chg && !chg1);
    if (sck_chg) assume(!cchg1);
  end

  wire strobe = bus_we | bus_re | bus_pop | spi_err_set;

  // P1: distance since the last strobe, saturating at 7
  reg [2:0] dist = 3'd7;
  always @(posedge clk) begin
    if (strobe)        dist <= 3'd1;
    else if (dist != 7) dist <= dist + 3'd1;
    if (strobe) assert(dist == 3'd7);
  end

  // P2, P4
  always @(posedge clk) begin
    assert(!(bus_re && bus_pop));
    if (strobe) assert(bus_addr[1:0] == 2'b00);
  end

  // Transaction model, written from spec R2-R6a.
  // Phases: 0 ignore, 1 command, 2 addr high, 3 addr low, 4 dummy, 5 read data, 6 write data, 7 status
  reg [2:0]  m_ph = 3'd0;
  reg [3:0]  m_bits = 4'd0;
  reg [7:0]  m_sh = 8'd0;
  reg        m_read = 1'b0, m_armed = 1'b0;
  reg [15:0] m_addr = 16'd0;
  reg        e_we = 1'b0, e_re = 1'b0, e_pop = 1'b0, e_err = 1'b0;
  reg        e_re_dummy = 1'b0;
  reg [15:0] e_addr = 16'd0;

  wire [7:0]  m_byte = {m_sh[6:0], mosi};
  wire        m_fifo = (m_addr[15:12] == 4'h7);
  wire [15:0] m_next = m_fifo ? {m_addr[15:2], m_addr[1:0] + 2'd1} : (m_addr + 16'd1);

  always @(posedge clk) begin
    e_we <= 1'b0;
    e_re <= 1'b0;
    e_pop <= 1'b0;
    e_err <= 1'b0;
    e_re_dummy <= 1'b0;
    if (first) begin
      // cs_n during the reset cycle does not arm the block
    end else if (cs_n) begin
      m_bits <= 4'd0;
      m_ph <= 3'd1;
      m_armed <= 1'b1;
    end else if (rise && m_armed) begin
      m_sh <= m_byte;
      m_bits <= m_bits + 4'd1;
      if (m_bits == 4'd7) begin
        m_bits <= 4'd0;
        case (m_ph)
          3'd1: begin
            m_read <= (m_byte == 8'h03);
            if (m_byte == 8'h02 || m_byte == 8'h03) m_ph <= 3'd2;
            else if (m_byte == 8'h05)               m_ph <= 3'd7;
            else begin
              m_ph <= 3'd0;
              e_err <= 1'b1;
            end
          end
          3'd2: begin
            m_addr[15:8] <= m_byte;
            m_ph <= 3'd3;
          end
          3'd3: begin
            m_addr[7:0] <= m_byte;
            m_ph <= m_read ? 3'd4 : 3'd6;
          end
          3'd4: begin
            m_ph <= 3'd5;
            e_re <= (m_addr[1:0] == 2'd0);
            e_re_dummy <= (m_addr[1:0] == 2'd0);
            e_addr <= {m_addr[15:2], 2'b00};
          end
          3'd5: begin
            m_addr <= m_next;
            if (m_addr[1:0] == 2'd0) begin
              e_pop <= 1'b1;
              e_addr <= {m_addr[15:2], 2'b00};
            end
            if (m_next[1:0] == 2'd0) begin
              e_re <= 1'b1;
              e_addr <= {m_next[15:2], 2'b00};
            end
          end
          3'd6: begin
            m_addr <= m_next;
            if (m_addr[1:0] == 2'd3) begin
              e_we <= 1'b1;
              e_addr <= {m_addr[15:2], 2'b00};
            end
          end
          default: ;
        endcase
      end
    end
  end

  // P3, P5
  always @(posedge clk) begin
    assert(bus_we == e_we);
    assert(bus_re == e_re);
    assert(bus_pop == e_pop);
    assert(spi_err_set == e_err);
    if (bus_we || bus_re || bus_pop) assert(bus_addr == e_addr);
  end

  // Covers
  always @(posedge clk) begin
    cover(bus_we);
    cover(bus_re && e_re_dummy);
    cover(bus_re && !e_re_dummy);
    cover(bus_pop);
    cover(spi_err_set);
`ifdef COV_WE
    assert(!bus_we);
`endif
`ifdef COV_RE_DUMMY
    assert(!(bus_re && e_re_dummy));
`endif
`ifdef COV_RE_PRE
    assert(!(bus_re && !e_re_dummy));
`endif
`ifdef COV_POP
    assert(!bus_pop);
`endif
`ifdef COV_ERR
    assert(!spi_err_set);
`endif
  end

endmodule
