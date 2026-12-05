`timescale 1ns / 1ps
// ============================================================================
// ntt_controller: sequencer + address-generation unit (AGU) + hazard tracker.
//
// The whole polynomial multiplication is split into 32 "blocks". A block is a
// run of back-to-back operations that cannot conflict with each other:
//
//   block  0..19 : forward NTT stage s=block/2 of poly (block%2)  (A and B interleaved)
//   block  20    : pointwise product  A[i] <- A[i]*B[i]           (1024 ops)
//   block  21..30: inverse NTT stage s=block-21 of poly A
//   block  31    : result read-out of poly A                      (1024 ops)
//
// Interleaving A and B stage by stage hides the pipeline latency of the forward
// transforms: when stage s+1 of A starts, stage s of A retired ~512 cycles ago.
// Only the inverse NTT (single polynomial) pays the drain bubble at every stage.
//
// Hazard rule (StageBarriers=1): a block may only start once nothing it depends
// on is still in flight (per-polynomial in-flight counters, +1 on issue, -1 on
// retire). The counters are always kept: they also tell StDrain when the last
// result has left the unit.
//
// Pipeline inside this module (all outputs registered, timing-friendly):
//   StIssue --> seq_* regs (op, op_idx, log2_stride) --> AGU --> issue_*_o regs
//
// AGU for NTT ops with stride = 2^log2_stride (log2_stride = 9-s forward, = s inverse),
// op_idx = 0..511:
//   u index     = insert a 0 bit into op_idx at position log2_stride
//   v index     = u index | stride        (= u index + stride, no adder needed)
//   twiddle idx = (512 >> log2_stride) | (op_idx >> log2_stride)   (= m+i fwd, = h+i inv)
// ============================================================================
module ntt_controller import ntt_pkg::*; #(
  // 1: a block starts only when everything it depends on has retired (safe for any
  //    N / latency / degree of parallelism).
  // 0: no stage barriers. Safe for THIS schedule (1 butterfly, in-order stages): the
  //    tightest read-after-write distance is 258 issue slots vs. 16 needed (proof
  //    by exhaustive schedule analysis in ntt_model.py). Saves ~204 of ~17.7k cycles.
  parameter bit StageBarriers = 1'b1
) (
  input  logic                       clk_i,
  input  logic                       rst_ni,

  input  logic                       start_i,               // pulse; accepted only while ready_o
  output logic                       ready_o,               // idle: coefficients may be loaded
  output logic                       done_o,                // pulse: last result has left the unit

  // issue port to the datapath (one op / cycle)
  output logic                       issue_valid_o,
  output ntt_op_e                    issue_op_o,
  output logic                       issue_poly_sel_o,
  output logic [LOG2_NUM_COEFFS-1:0] issue_u_index_o,         // element index of u
  output logic [LOG2_NUM_COEFFS-1:0] issue_v_index_o,         // element index of v
  output logic [LOG2_NUM_COEFFS-1:0] issue_twiddle_index_o,   // twiddle index
  output logic                       issue_inverse_table_o,   // twiddle table select

  // retirement feedback from the datapath. Two independent sources, because they
  // sit at different pipeline depths and can fire in the same cycle (tail of one
  // block overlapping the head of the next when StageBarriers = 0):
  //   write:   a butterfly / pointwise result was presented to a RAM write port
  //   readout: a read-out result left the unit (always polynomial 0)
  input  logic                       retire_write_valid_i,
  input  logic                       retire_write_poly_sel_i,
  input  logic                       retire_readout_valid_i
);

  // --------------------------------------------------------------------------
  // Block table
  // --------------------------------------------------------------------------
  localparam int NUM_BLOCKS          = 32;
  localparam int BLOCK_POINTWISE     = 20;
  localparam int BLOCK_INVERSE_FIRST = 21;
  localparam int BLOCK_READOUT       = 31;

  typedef enum logic [2:0] {
    StIdle,
    StWaitDependencies,
    StIssue,
    StNextBlock,
    StDrain
  } state_e;
  state_e                     state_q;
  logic [4:0]                 block_idx_q;
  logic [LOG2_NUM_COEFFS-1:0] op_idx_q;

  ntt_op_e                    block_op;
  logic                       block_poly_sel, block_inverse;
  logic [3:0]                 block_log2_stride;
  logic [LOG2_NUM_COEFFS-1:0] block_last_op_idx;

  always_comb begin
    block_op          = OpCooleyTukey;
    block_poly_sel    = 1'b0;
    block_inverse     = 1'b0;
    block_log2_stride = '0;
    block_last_op_idx = LOG2_NUM_COEFFS'(NUM_COEFFS/2 - 1);
    if (block_idx_q < 5'(BLOCK_POINTWISE)) begin           // forward, A/B interleaved
      block_op          = OpCooleyTukey;
      block_poly_sel    = block_idx_q[0];
      block_log2_stride = 4'd9 - block_idx_q[4:1];
    end else if (block_idx_q == 5'(BLOCK_POINTWISE)) begin // pointwise
      block_op          = OpPointwise;
      block_last_op_idx = LOG2_NUM_COEFFS'(NUM_COEFFS - 1);
    end else if (block_idx_q < 5'(BLOCK_READOUT)) begin    // inverse, poly A
      block_op          = OpGentlemanSande;
      block_inverse     = 1'b1;
      block_log2_stride = block_idx_q[3:0] - 4'(BLOCK_INVERSE_FIRST);
    end else begin                                         // read-out
      block_op          = OpReadOut;
      block_last_op_idx = LOG2_NUM_COEFFS'(NUM_COEFFS - 1);
    end
  end

  // --------------------------------------------------------------------------
  // In-flight tracking (one counter per polynomial)
  // --------------------------------------------------------------------------
  logic [7:0] inflight_count_q [2];
  logic       inflight_is_zero [2];
  logic       issue_active;

  assign issue_active = (state_q == StIssue);

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      inflight_count_q[0] <= '0;
      inflight_count_q[1] <= '0;
    end else begin
      for (int poly_idx = 0; poly_idx < 2; poly_idx++) begin
        inflight_count_q[poly_idx] <= inflight_count_q[poly_idx]
            + 8'(issue_active           && (block_poly_sel == 1'(poly_idx)))
            - 8'(retire_write_valid_i   && (retire_write_poly_sel_i == 1'(poly_idx)))
            - 8'(retire_readout_valid_i && (poly_idx == 0));
      end
    end
  end

  always_comb begin
    for (int poly_idx = 0; poly_idx < 2; poly_idx++) begin
      inflight_is_zero[poly_idx] = (inflight_count_q[poly_idx] == '0);
    end
  end

  // Can the current block start?
  logic dependencies_ok, dependencies_met;
  always_comb begin
    case (block_op)
      OpCooleyTukey, OpGentlemanSande: dependencies_met = inflight_is_zero[block_poly_sel];
      OpPointwise: dependencies_met = inflight_is_zero[0] && inflight_is_zero[1];
      default:     dependencies_met = inflight_is_zero[0];            // OpReadOut
    endcase
    dependencies_ok = !StageBarriers || dependencies_met;
  end

  // --------------------------------------------------------------------------
  // Sequencer FSM
  // --------------------------------------------------------------------------
  logic                       seq_valid_q, seq_poly_sel_q, seq_inverse_q, done_q;
  ntt_op_e                    seq_op_q;
  logic [3:0]                 seq_log2_stride_q;
  logic [LOG2_NUM_COEFFS-1:0] seq_op_idx_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      state_q     <= StIdle;
      block_idx_q <= '0;
      op_idx_q    <= '0;
      seq_valid_q <= 1'b0;
      done_q      <= 1'b0;
    end else begin
      seq_valid_q <= 1'b0;
      done_q      <= 1'b0;
      case (state_q)
        StIdle: begin
          if (start_i) begin
            block_idx_q <= '0;
            state_q     <= StWaitDependencies;
          end
        end
        StWaitDependencies: begin             // wait until dependencies have retired
          if (dependencies_ok) begin
            op_idx_q <= '0;
            state_q  <= StIssue;
          end
        end
        StIssue: begin                        // one op per cycle
          seq_valid_q <= 1'b1;
          op_idx_q    <= op_idx_q + 1'b1;
          if (op_idx_q == block_last_op_idx) state_q <= StNextBlock;
        end
        StNextBlock: begin
          if (block_idx_q == 5'(NUM_BLOCKS - 1)) begin
            state_q <= StDrain;
          end else begin
            block_idx_q <= block_idx_q + 1'b1;
            state_q     <= StWaitDependencies;
          end
        end
        StDrain: begin                        // wait for last result to leave
          if (inflight_is_zero[0] && inflight_is_zero[1]) begin
            done_q  <= 1'b1;
            state_q <= StIdle;
          end
        end
        default: state_q <= StIdle;
      endcase
    end
  end

  // sequencer payload (no reset needed)
  always_ff @(posedge clk_i) begin
    seq_op_q          <= block_op;
    seq_poly_sel_q    <= block_poly_sel;
    seq_inverse_q     <= block_inverse;
    seq_log2_stride_q <= block_log2_stride;
    seq_op_idx_q      <= op_idx_q;
  end

  assign ready_o = (state_q == StIdle);
  assign done_o  = done_q;

  // --------------------------------------------------------------------------
  // Address generation unit (registered outputs)
  // --------------------------------------------------------------------------
  logic [LOG2_NUM_COEFFS-1:0] agu_stride, agu_stride_mask, agu_op_idx, agu_high_bits,
                              agu_u_index, agu_twiddle_index;

  always_comb begin
    agu_stride        = LOG2_NUM_COEFFS'(1) << seq_log2_stride_q;       // stride = 2^log2_stride
    agu_stride_mask   = agu_stride - 1'b1;                              // stride - 1
    agu_op_idx        = {1'b0, seq_op_idx_q[LOG2_NUM_COEFFS-2:0]};      // op_idx, 9 bits wide
    agu_high_bits     = agu_op_idx & ~agu_stride_mask;
    agu_u_index       = (agu_high_bits << 1) | (agu_op_idx & agu_stride_mask);  // insert 0 at bit
    agu_twiddle_index = (LOG2_NUM_COEFFS'(NUM_COEFFS/2) >> seq_log2_stride_q)
                      | (agu_op_idx >> seq_log2_stride_q);
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) issue_valid_o <= 1'b0;
    else         issue_valid_o <= seq_valid_q;
    issue_op_o            <= seq_op_q;
    issue_poly_sel_o      <= seq_poly_sel_q;
    issue_inverse_table_o <= seq_inverse_q;
    if (seq_op_q == OpCooleyTukey || seq_op_q == OpGentlemanSande) begin
      issue_u_index_o       <= agu_u_index;
      issue_v_index_o       <= agu_u_index | agu_stride;
      issue_twiddle_index_o <= agu_twiddle_index;
    end else begin                                                      // pointwise / read-out
      issue_u_index_o       <= seq_op_idx_q;
      issue_v_index_o       <= seq_op_idx_q;
      issue_twiddle_index_o <= '0;
    end
  end

endmodule