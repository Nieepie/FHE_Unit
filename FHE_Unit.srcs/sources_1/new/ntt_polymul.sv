`timescale 1ns / 1ps
// ============================================================================
// ntt_polymul: c = a * b  in  Z_Q[x]/(x^N+1), via NTT, one pipelined butterfly.
//
// Interface
//   1. While ready_o: write coefficients with load_valid_i / load_poly_sel_i /
//      load_index_i / load_data_i (poly 0 = a, poly 1 = b, values must be < Q).
//      One coefficient per cycle.
//   2. Pulse start_i.
//   3. The product is streamed out in natural order: result_valid_o / result_index_o /
//      result_data_o (N beats), followed by a done_o pulse.
//
// Memory organisation
//   Two banks (simple dual-port RAM, 1 read + 1 write per cycle each).
//   Element e of polynomial p lives in bank  parity(e) ^ p, address {p, e[9:1]}.
//   The butterfly pair (j, j+t) differs in exactly one address bit -> different
//   parity -> different banks, so u and v are always read (and x and y written)
//   in the same cycle without port conflicts. In the pointwise phase, A[i] and
//   B[i] are also in different banks (the "^ p" term).
//
// Datapath pipeline (cycle numbers from the controller's seq_* register):
//   s+1  issue_*      : AGU output                         (ntt_controller)
//   s+2  RA           : bank/addr mapping, RAM + ROM address registers
//   s+4  RD           : registered RAM / ROM read data (2-cycle read), bank swap -> u,v
//   s+16 butterfly    : butterfly output (BUTTERFLY_LATENCY = 12)
//   s+17 WR           : RAM write port registers (write presented; "retire" pulse)
// ============================================================================
module ntt_polymul import ntt_pkg::*; #(
  parameter bit StageBarriers = 1'b1      // see ntt_controller
) (
  input  logic                       clk_i,
  input  logic                       rst_ni,

  // coefficient load interface (valid only while ready_o)
  input  logic                       load_valid_i,
  input  logic                       load_poly_sel_i,
  input  logic [LOG2_NUM_COEFFS-1:0] load_index_i,
  input  coeff_t                     load_data_i,

  input  logic                       start_i,
  output logic                       ready_o,

  // result stream
  output logic                       result_valid_o,
  output logic [LOG2_NUM_COEFFS-1:0] result_index_o,
  output coeff_t                     result_data_o,
  output logic                       done_o
);

  // Side-band travelling with every operation
  typedef struct packed {
    ntt_op_e                    op;
    logic                       poly_sel;    // polynomial being written (hazard tracking)
    logic                       u_bank;      // bank holding u (x is written back there)
    logic [LOG2_NUM_COEFFS-1:0] u_ram_addr;  // RAM address of u / x
    logic [LOG2_NUM_COEFFS-1:0] v_ram_addr;  // RAM address of v / y
  } op_context_t;

  // --------------------------------------------------------------------------
  // Controller
  // --------------------------------------------------------------------------
  // retirement sources (see WR / RD stages)
  logic                       writeback_valid_q, writeback_poly_sel_q, result_valid_q;
  logic                       issue_valid, issue_poly_sel, issue_inverse_table;
  ntt_op_e                    issue_op;
  logic [LOG2_NUM_COEFFS-1:0] issue_u_index, issue_v_index, issue_twiddle_index;

  ntt_controller #(.StageBarriers(StageBarriers)) u_controller (
    .clk_i                  (clk_i),
    .rst_ni                 (rst_ni),
    .start_i                (start_i),
    .ready_o                (ready_o),
    .done_o                 (done_o),
    .issue_valid_o          (issue_valid),
    .issue_op_o             (issue_op),
    .issue_poly_sel_o       (issue_poly_sel),
    .issue_u_index_o        (issue_u_index),
    .issue_v_index_o        (issue_v_index),
    .issue_twiddle_index_o  (issue_twiddle_index),
    .issue_inverse_table_o  (issue_inverse_table),
    .retire_write_valid_i   (writeback_valid_q),
    .retire_write_poly_sel_i(writeback_poly_sel_q),
    .retire_readout_valid_i (result_valid_q)
  );

  // --------------------------------------------------------------------------
  // Stage RA: element index -> (bank, RAM address); drive RAM / ROM read ports
  // --------------------------------------------------------------------------
  logic                       u_poly_sel, v_poly_sel, u_bank;
  logic [LOG2_NUM_COEFFS-1:0] u_ram_addr, v_ram_addr;

  always_comb begin
    // Pointwise reads A[i] (poly 0) and B[i] (poly 1); everything else uses one poly.
    u_poly_sel = (issue_op == OpPointwise) ? 1'b0 : issue_poly_sel;
    v_poly_sel = (issue_op == OpPointwise) ? 1'b1 : issue_poly_sel;
    u_bank     = (^issue_u_index) ^ u_poly_sel;
    u_ram_addr = {u_poly_sel, issue_u_index[LOG2_NUM_COEFFS-1:1]};
    v_ram_addr = {v_poly_sel, issue_v_index[LOG2_NUM_COEFFS-1:1]};
  end

  logic [LOG2_NUM_COEFFS-1:0] bank_rd_addr_q [2];
  logic [LOG2_NUM_COEFFS:0]   twiddle_addr_q;
  op_context_t                context_pipe_q [RAM_READ_LATENCY+1];
  logic [RAM_READ_LATENCY:0]  valid_pipe_q;

  always_ff @(posedge clk_i) begin
    bank_rd_addr_q[0] <= (u_bank == 1'b0) ? u_ram_addr : v_ram_addr;
    bank_rd_addr_q[1] <= (u_bank == 1'b1) ? u_ram_addr : v_ram_addr;
    twiddle_addr_q    <= {issue_inverse_table, issue_twiddle_index};
    context_pipe_q[0] <= '{op: issue_op, poly_sel: issue_poly_sel, u_bank: u_bank,
                           u_ram_addr: u_ram_addr, v_ram_addr: v_ram_addr};
    for (int stage_idx = 1; stage_idx <= RAM_READ_LATENCY; stage_idx++) begin
      context_pipe_q[stage_idx] <= context_pipe_q[stage_idx-1];
    end
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) valid_pipe_q <= '0;
    else         valid_pipe_q <= {valid_pipe_q[RAM_READ_LATENCY-1:0], issue_valid};
  end

  // --------------------------------------------------------------------------
  // Memories
  // --------------------------------------------------------------------------
  logic                       bank_wr_en_q   [2];
  logic [LOG2_NUM_COEFFS-1:0] bank_wr_addr_q [2];
  coeff_t                     bank_wr_data_q [2];
  coeff_t                     bank_rd_data   [2];
  coeff_t                     twiddle_data;

  for (genvar bank_idx = 0; bank_idx < 2; bank_idx++) begin : gen_banks
    ntt_coeff_ram #(.Depth(NUM_COEFFS)) u_coeff_ram (
      .clk_i    (clk_i),
      .wr_en_i  (bank_wr_en_q[bank_idx]),
      .wr_addr_i(bank_wr_addr_q[bank_idx]),
      .wr_data_i(bank_wr_data_q[bank_idx]),
      .rd_addr_i(bank_rd_addr_q[bank_idx]),
      .rd_data_o(bank_rd_data[bank_idx])
    );
  end

  ntt_twiddle_rom u_twiddle_rom (
    .clk_i    (clk_i),
    .addr_i   (twiddle_addr_q),
    .twiddle_o(twiddle_data)
  );

  // --------------------------------------------------------------------------
  // Stage RD: undo the bank swap, feed butterfly / result path
  // --------------------------------------------------------------------------
  op_context_t read_context;
  logic        read_valid;
  coeff_t      operand_u, operand_v;

  assign read_context = context_pipe_q[RAM_READ_LATENCY];
  assign read_valid   = valid_pipe_q[RAM_READ_LATENCY];
  assign operand_u    = read_context.u_bank ? bank_rd_data[1] : bank_rd_data[0];
  assign operand_v    = read_context.u_bank ? bank_rd_data[0] : bank_rd_data[1];

  logic        butterfly_valid;
  coeff_t      butterfly_result_x, butterfly_result_y;
  op_context_t butterfly_context;

  ntt_butterfly #(.ContextWidth($bits(op_context_t))) u_butterfly (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .valid_i    (read_valid && (read_context.op != OpReadOut)),
    .op_i       (read_context.op),
    .operand_u_i(operand_u),
    .operand_v_i(operand_v),
    .twiddle_i  (twiddle_data),
    .context_i  (read_context),
    .valid_o    (butterfly_valid),
    .result_x_o (butterfly_result_x),
    .result_y_o (butterfly_result_y),
    .context_o  (butterfly_context)
  );

  // Result read-out path (OpReadOut bypasses the butterfly)
  coeff_t                     result_data_q;
  logic [LOG2_NUM_COEFFS-1:0] result_index_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) result_valid_q <= 1'b0;
    else         result_valid_q <= read_valid && (read_context.op == OpReadOut);
    result_data_q <= operand_u;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni || start_i)  result_index_q <= '0;
    else if (result_valid_q) result_index_q <= result_index_q + 1'b1;
  end

  assign result_valid_o = result_valid_q;
  assign result_data_o  = result_data_q;
  assign result_index_o = result_index_q;

  // --------------------------------------------------------------------------
  // Stage WR: butterfly outputs / load port -> RAM write-port registers
  // --------------------------------------------------------------------------
  // Load path: one input register, then bank decode
  logic                       load_valid_q, load_poly_sel_q;
  logic [LOG2_NUM_COEFFS-1:0] load_index_q;
  coeff_t                     load_data_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) load_valid_q <= 1'b0;
    else         load_valid_q <= load_valid_i;
    load_poly_sel_q <= load_poly_sel_i;
    load_index_q    <= load_index_i;
    load_data_q     <= load_data_i;
  end

  logic                       load_bank, butterfly_writes_both;
  logic [LOG2_NUM_COEFFS-1:0] load_ram_addr;
  assign load_bank             = (^load_index_q) ^ load_poly_sel_q;
  assign load_ram_addr         = {load_poly_sel_q, load_index_q[LOG2_NUM_COEFFS-1:1]};
  assign butterfly_writes_both = (butterfly_context.op != OpPointwise);  // PW writes x only

  always_ff @(posedge clk_i) begin
    for (int bank_idx = 0; bank_idx < 2; bank_idx++) begin
      logic x_in_this_bank, y_in_this_bank;
      x_in_this_bank = (butterfly_context.u_bank == 1'(bank_idx));
      y_in_this_bank = !x_in_this_bank && butterfly_writes_both;
      bank_wr_en_q[bank_idx]   <= (load_valid_q && (load_bank == 1'(bank_idx)))
                               || (butterfly_valid && (x_in_this_bank || y_in_this_bank));
      bank_wr_addr_q[bank_idx] <= load_valid_q ? load_ram_addr
                                : (x_in_this_bank ? butterfly_context.u_ram_addr
                                                  : butterfly_context.v_ram_addr);
      bank_wr_data_q[bank_idx] <= load_valid_q ? load_data_q
                                : (x_in_this_bank ? butterfly_result_x : butterfly_result_y);
    end
    writeback_poly_sel_q <= butterfly_context.poly_sel;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) writeback_valid_q <= 1'b0;
    else         writeback_valid_q <= butterfly_valid;
  end

  // Retirement (writeback_valid_q / writeback_poly_sel_q: write presented to RAM;
  // result_valid_q: result left the unit) is fed back to the controller's in-flight counters.

endmodule