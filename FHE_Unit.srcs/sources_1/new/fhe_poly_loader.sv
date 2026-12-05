`timescale 1ns / 1ps
// ============================================================================
// fhe_poly_loader: streams two wide polynomial ports into the load interface of
// ntt_polymul, one coefficient per cycle (first all of poly1_i, then all of poly2_i).
//
//   start_i       pulse; poly1_i / poly2_i must stay stable until done_o
//   load_*_o      same signals as the load port of ntt_polymul
//                 (poly_sel 0 = poly1_i, 1 = poly2_i), 2*MAX_DEGREE beats
//   done_o        one-cycle pulse right after the last load beat
//
// A 1024:1 multiplexer in a single cycle would not meet 250 MHz, so the read is
// split in two pipeline stages:
//   stage 1: for every group of GROUP_SIZE coefficients select the coefficient given by the
//            low index bits (and the polynomial)           -> NUM_GROUPS registers
//   stage 2: select the group given by the high index bits  -> load_data_o
// Latency from start_i to the first beat: 3 cycles; throughput 1 beat/cycle.
// ============================================================================
module fhe_poly_loader import fhe_pkg::*; (
  input  logic                         clk_i,
  input  logic                         rst_ni,

  input  logic                         start_i,
  input  polynomial_t                  poly1_i,
  input  polynomial_t                  poly2_i,

  output logic                         load_valid_o,
  output logic                         load_poly_sel_o,
  output logic [COEFF_INDEX_WIDTH-1:0] load_index_o,
  output coeff_t                       load_data_o,
  output logic                         done_o
);

  localparam int GROUP_SIZE  = 32;
  localparam int GROUP_WIDTH = $clog2(GROUP_SIZE);
  localparam int NUM_GROUPS  = MAX_DEGREE / GROUP_SIZE;
  localparam int LAST_COUNT  = 2 * MAX_DEGREE - 1;

  // ---- Stage 0: beat counter (bit COEFF_INDEX_WIDTH selects the polynomial) --
  logic                         running_q;
  logic [COEFF_INDEX_WIDTH:0]   count_q;
  logic                         count_poly_sel;
  logic [COEFF_INDEX_WIDTH-1:0] count_index;

  assign count_poly_sel = count_q[COEFF_INDEX_WIDTH];
  assign count_index    = count_q[COEFF_INDEX_WIDTH-1:0];

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      running_q <= 1'b0;
      count_q   <= '0;
    end else if (start_i) begin
      running_q <= 1'b1;
      count_q   <= '0;
    end else if (running_q) begin
      count_q <= count_q + 1'b1;
      if (count_q == (COEFF_INDEX_WIDTH+1)'(LAST_COUNT)) running_q <= 1'b0;
    end
  end

  // ---- Stage 1: select coefficient inside every group -----------------------
  coeff_t                       group_data_q [NUM_GROUPS];
  logic                         valid_q, last_q, poly_sel_q;
  logic [COEFF_INDEX_WIDTH-1:0] index_q;

  always_ff @(posedge clk_i) begin
    for (int group = 0; group < NUM_GROUPS; group++) begin
      group_data_q[group] <= count_poly_sel
          ? poly2_i[(group * GROUP_SIZE) + int'(count_index[GROUP_WIDTH-1:0])]
          : poly1_i[(group * GROUP_SIZE) + int'(count_index[GROUP_WIDTH-1:0])];
    end
    poly_sel_q <= count_poly_sel;
    index_q    <= count_index;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      valid_q <= 1'b0;
      last_q  <= 1'b0;
    end else begin
      valid_q <= running_q;
      last_q  <= running_q && (count_q == (COEFF_INDEX_WIDTH+1)'(LAST_COUNT));
    end
  end

  // ---- Stage 2: select the group, drive the load port -------------------------
  logic load_last_q;

  always_ff @(posedge clk_i) begin
    load_data_o     <= group_data_q[index_q[COEFF_INDEX_WIDTH-1:GROUP_WIDTH]];
    load_index_o    <= index_q;
    load_poly_sel_o <= poly_sel_q;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      load_valid_o <= 1'b0;
      load_last_q  <= 1'b0;
      done_o       <= 1'b0;
    end else begin
      load_valid_o <= valid_q;
      load_last_q  <= last_q;
      done_o       <= load_last_q;
    end
  end

endmodule