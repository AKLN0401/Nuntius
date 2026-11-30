// Replays tb/vectors_<cfg>.txt into four pe_fifo configurations (Depth/Width below)
// and compares head, full, empty, level every cycle with !==.
// Vector columns (hex): rst_n push push_data pop | head full empty level
// Inputs change on the falling edge; outputs are sampled 1 time unit later, before the
// next rising edge, so they show start-of-cycle state and any asynchronous reset effect.
// meta_<cfg>.txt carries the generator's cycle count and COVER counts; the bench recounts
// every bin from DUT-observed values and fails on any disagreement or zero bin.
// Covers: R1-R7, push/pop while full/empty, mid-run resets, wrap-around.
module pe_fifo_chk #(
  parameter int Depth = 4,
  parameter int Width = 32,
  parameter string VecFile = "",
  parameter string Name = "",
  parameter string MetaFile = ""
) (
  output logic done,
  output integer mismatches
);
  localparam int LevelW = $clog2(Depth + 1);
  localparam int WinN = 16;

  logic clk;
  logic rst_n;
  logic push;
  logic pop;
  logic [Width-1:0] push_data;
  logic [Width-1:0] head;
  logic full;
  logic empty;
  logic [LevelW-1:0] level;

  pe_fifo #(.Depth(Depth), .Width(Width)) dut (
    .clk(clk), .rst_n(rst_n), .push(push), .push_data(push_data), .pop(pop),
    .head(head), .full(full), .empty(empty), .level(level)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  logic [Width-1:0] e_head;
  logic e_full;
  logic e_empty;
  logic [LevelW-1:0] e_level;
  logic v_rst;
  logic v_push;
  logic v_pop;
  logic [Width-1:0] v_data;

  integer fd;
  integer r;
  integer cyc;
  integer wi;
  integer k;
  integer idx;
  logic bad;
  localparam int NB = 5 * (Depth + 1) + 8;
  localparam int OpBase = Depth + 1;
  localparam int NamedBase = 5 * (Depth + 1);
  integer cnt [NB];
  integer exp_cnt [NB];
  integer exp_cycles;
  integer pre_l;
  integer accepted;
  integer sh_n;
  integer j;
  integer op;
  logic seen;
  logic visible;
  logic [Width-1:0] sh [Depth];
  string bname;

  integer w_cyc [WinN];
  logic [63:0] w_in [WinN];
  logic [63:0] w_exp [WinN];
  logic [63:0] w_act [WinN];

  initial begin
    done = 1'b0;
    mismatches = 0;
    cyc = 0;
    wi = 0;
    rst_n = 1'b0;
    push = 1'b0;
    pop = 1'b0;
    push_data = '0;
    for (k = 0; k < NB; k = k + 1) cnt[k] = 0;
    accepted = 0;
    sh_n = 0;
    fd = $fopen(MetaFile, "r");
    if (fd == 0) begin
      $display("%s ERROR cannot open %s", Name, MetaFile);
      exp_cycles = -1;
    end else begin
      r = $fscanf(fd, "%d", exp_cycles);
      for (k = 0; k < NB; k = k + 1) r = $fscanf(fd, "%d", exp_cnt[k]);
      $fclose(fd);
    end
    fd = $fopen(VecFile, "r");
    if (fd == 0) begin
      $display("%s ERROR cannot open %s", Name, VecFile);
      mismatches = 1;
      done = 1'b1;
    end
    while (!done) begin
      @(negedge clk);
      pre_l = level;
      r = $fscanf(fd, "%h %h %h %h %h %h %h %h",
                  v_rst, v_push, v_data, v_pop, e_head, e_full, e_empty, e_level);
      if (r != 8) begin
        done = 1'b1;
      end else begin
        rst_n = v_rst;
        push = v_push;
        push_data = v_data;
        pop = v_pop;
        #1;
        if (!$isunknown(pre_l)) count_cover();
        w_cyc[wi] = cyc;
        w_in[wi] = {v_rst, v_push, v_pop, 29'b0, 32'(v_data)};
        w_exp[wi] = {32'(e_head), 16'(e_level), 7'b0, e_full, 7'b0, e_empty};
        w_act[wi] = {32'(head), 16'(level), 7'b0, full, 7'b0, empty};
        bad = (head !== e_head) || (full !== e_full) || (empty !== e_empty) ||
              (level !== e_level);
        wi = (wi + 1) % WinN;
        if (bad) begin
          mismatches = mismatches + 1;
          if (mismatches == 1) begin
            $display("%s MISMATCH at cycle %0d; window (oldest first):", Name, cyc);
            $display("  cyc  rst push pop data     | exp head full empty level | act head full empty level");
            for (k = 0; k < WinN; k = k + 1) begin
              idx = (wi + k) % WinN;
              if (w_cyc[idx] >= 0 && w_cyc[idx] <= cyc && (cyc - w_cyc[idx]) < WinN)
                $display("  %4d  %0d   %0d    %0d  %h | %h %b %b %0d | %h %b %b %0d",
                         w_cyc[idx], w_in[idx][63], w_in[idx][62], w_in[idx][61],
                         w_in[idx][31:0],
                         w_exp[idx][63:32], w_exp[idx][8], w_exp[idx][0], w_exp[idx][31:16],
                         w_act[idx][63:32], w_act[idx][8], w_act[idx][0], w_act[idx][31:16]);
            end
          end
        end
        cyc = cyc + 1;
      end
    end
    if (cyc != exp_cycles) begin
      $display("%s ERROR cycles replayed %0d, expected %0d", Name, cyc, exp_cycles);
      mismatches = mismatches + 1;
    end
    for (k = 0; k < NB; k = k + 1) begin
      bin_name(k);
      $display("COVER %s.%s %0d", Name, bname, cnt[k]);
      if (cnt[k] == 0) begin
        $display("%s ERROR zero coverage bin %s", Name, bname);
        mismatches = mismatches + 1;
      end
      if (cnt[k] != exp_cnt[k]) begin
        $display("%s ERROR bin %s bench %0d generator %0d", Name, bname, cnt[k], exp_cnt[k]);
        mismatches = mismatches + 1;
      end
    end
    $display("%s cycles %0d mismatches %0d", Name, cyc, mismatches);
    done = 1'b1;
  end

  task automatic bin_name(input integer idx_b);
    integer rel;
    begin
      if (idx_b < OpBase) bname = $sformatf("level_%0d", idx_b);
      else if (idx_b < NamedBase) begin
        rel = idx_b - OpBase;
        case (rel % 4)
          0: bname = $sformatf("push_only_at_%0d", rel / 4);
          1: bname = $sformatf("pop_only_at_%0d", rel / 4);
          2: bname = $sformatf("both_at_%0d", rel / 4);
          default: bname = $sformatf("idle_at_%0d", rel / 4);
        endcase
      end else begin
        case (idx_b - NamedBase)
          0: bname = "push_full_no_pop";
          1: bname = "push_full_with_pop";
          2: bname = "pop_empty_no_push";
          3: bname = "pop_empty_with_push";
          4: bname = "reset_nonempty";
          5: bname = "reset_full";
          6: bname = "reset_with_push_nonempty";
          default: bname = "wrap_3xDepth";
        endcase
      end
    end
  endtask

  // Counts from the DUT level seen before this cycle's inputs, and the inputs applied.
  // sh mirrors the words the DUT accepted, to judge whether a push-while-full is observable.
  task automatic count_cover;
    begin
      if (!v_rst) begin
        if (pre_l != 0) begin
          cnt[NamedBase + 4]++;
          if (v_push && v_pop) cnt[NamedBase + 6]++;
        end
        if (pre_l == Depth) cnt[NamedBase + 5]++;
        accepted = 0;
        sh_n = 0;
      end else begin
        cnt[pre_l]++;
        visible = 1'b1;
        if (v_push && pre_l == Depth) begin
          for (j = 0; j < sh_n; j = j + 1) if (sh[j] === v_data) visible = 1'b0;
        end
        if (v_push && pre_l == 0 && v_data == 0) visible = 1'b0;
        if (visible) begin
          if (v_push && !v_pop) op = 0;
          else if (!v_push && v_pop) op = 1;
          else if (v_push && v_pop) op = 2;
          else op = 3;
          cnt[OpBase + 4 * pre_l + op]++;
          if (pre_l == Depth && v_push) cnt[NamedBase + (v_pop ? 1 : 0)]++;
          if (pre_l == 0 && v_pop) cnt[NamedBase + (v_push ? 3 : 2)]++;
        end
        if (v_pop && pre_l != 0 && sh_n > 0) begin
          for (j = 0; j < Depth - 1; j = j + 1) sh[j] = sh[j + 1];
          sh_n = sh_n - 1;
        end
        if (v_push && pre_l < Depth) begin
          accepted = accepted + 1;
          if (accepted == 3 * Depth) cnt[NamedBase + 7]++;
          if (sh_n < Depth) begin
            sh[sh_n] = v_data;
            sh_n = sh_n + 1;
          end
        end
      end
    end
  endtask

  initial begin
    for (k = 0; k < WinN; k = k + 1) w_cyc[k] = -1;
  end
endmodule

module tb_pe_fifo;
  logic [3:0] done;
  integer m0;
  integer m1;
  integer m2;
  integer m3;

  pe_fifo_chk #(.Depth(2), .Width(8),  .VecFile("vectors_d2w8.txt"),  .Name("d2w8"), .MetaFile("meta_d2w8.txt"))
    u_d2w8  (.done(done[0]), .mismatches(m0));
  pe_fifo_chk #(.Depth(2), .Width(32), .VecFile("vectors_d2w32.txt"), .Name("d2w32"), .MetaFile("meta_d2w32.txt"))
    u_d2w32 (.done(done[1]), .mismatches(m1));
  pe_fifo_chk #(.Depth(4), .Width(32), .VecFile("vectors_d4w32.txt"), .Name("d4w32"), .MetaFile("meta_d4w32.txt"))
    u_d4w32 (.done(done[2]), .mismatches(m2));
  pe_fifo_chk #(.Depth(4), .Width(8),  .VecFile("vectors_d4w8.txt"),  .Name("d4w8"), .MetaFile("meta_d4w8.txt"))
    u_d4w8  (.done(done[3]), .mismatches(m3));

  initial begin
    wait (done === 4'hF);
    #1;
    $display("MISMATCHES %0d", m0 + m1 + m2 + m3);
    $finish;
  end
endmodule
