`timescale 1ns / 1ps
// ============================================================================
// ntt_controller: sequencer + address-generation unit (AGU) + hazard tracker.
//
// The whole polynomial multiplication is split into 32 "blocks". A block is a
// run of back-to-back operations that cannot conflict with each other:
//
//   blk  0..19 : forward NTT stage s=blk/2 of poly (blk%2)   (A and B interleaved)
//   blk  20    : pointwise product  A[i] <- A[i]*B[i]        (1024 ops)
//   blk  21..30: inverse NTT stage s=blk-21 of poly A
//   blk  31    : result read-out of poly A                   (1024 ops)
//
// Interleaving A and B stage by stage hides the pipeline latency of the forward
// transforms: when stage s+1 of A starts, stage s of A retired ~512 cycles ago.
// Only the inverse NTT (single polynomial) pays the drain bubble at every stage.
//
// Hazard rule (STAGE_BARRIERS=1): a block may only start once nothing it depends
// on is still in flight (per-polynomial in-flight counters, +1 on issue, -1 on
// retire). The counters are always kept: they also tell ST_DRAIN when the last
// result has left the unit.
//
// Pipeline inside this module (all outputs registered, timing-friendly):
//   ST_ISSUE --> s0 regs (op, k, lt)  --> AGU --> iss_* regs
//
// AGU for NTT ops with t = 2^lt (lt = 9-s forward, lt = s inverse), k = 0..511:
//   j      = insert a 0 bit into k at position lt    (u address)
//   j + t  = j | t                                   (v address, no adder needed)
//   tw idx = (512 >> lt) | (k >> lt)                 (= m+i fwd, = h+i inv)
// ============================================================================
module ntt_controller import ntt_pkg::*; #(
  // 1: a block starts only when everything it depends on has retired (safe for any
  //    N / latency / degree of parallelism).
  // 0: no stage barriers. Safe for THIS schedule (1 butterfly, in-order stages): the
  //    tightest read-after-write distance is 258 issue slots vs. 16 needed (proof
  //    by exhaustive schedule analysis in ntt_model.py). Saves ~204 of ~17.7k cycles.
  parameter bit STAGE_BARRIERS = 1'b1
) (
  input  logic                clk_i,
  input  logic                rst_ni,

  input  logic                start_i,      // pulse; accepted only while ready_o
  output logic                ready_o,      // idle: coefficients may be loaded
  output logic                done_o,       // pulse: last result has left the unit

  // issue port to the datapath (one op / cycle)
  output logic                iss_valid_o,
  output op_e                 iss_op_o,
  output logic                iss_poly_o,
  output logic [LOGN-1:0]     iss_ua_o,     // element index of u
  output logic [LOGN-1:0]     iss_va_o,     // element index of v
  output logic [LOGN-1:0]     iss_tw_o,     // twiddle index
  output logic                iss_inv_o,    // twiddle table select

  // retirement feedback from the datapath. Two independent sources, because they
  // sit at different pipeline depths and can fire in the same cycle (tail of one
  // block overlapping the head of the next when STAGE_BARRIERS = 0):
  //   wr: a butterfly / pointwise result was presented to a RAM write port
  //   rd: a read-out result left the unit (always polynomial 0)
  input  logic                retire_wr_valid_i,
  input  logic                retire_wr_poly_i,
  input  logic                retire_rd_valid_i
);

  // --------------------------------------------------------------------------
  // Block table
  // --------------------------------------------------------------------------
  localparam int NUM_BLK  = 32;
  localparam int BLK_PW   = 20;
  localparam int BLK_INV0 = 21;
  localparam int BLK_RD   = 31;

  typedef enum logic [2:0] {ST_IDLE, ST_CHECK, ST_ISSUE, ST_NEXT, ST_DRAIN} state_e;
  state_e          state_q;
  logic [4:0]      blk_q;
  logic [LOGN-1:0] k_q;

  op_e             blk_op;
  logic            blk_poly, blk_inv;
  logic [3:0]      blk_lt;
  logic [LOGN-1:0] blk_last;

  always_comb begin
    blk_op   = OP_CT;
    blk_poly = 1'b0;
    blk_inv  = 1'b0;
    blk_lt   = '0;
    blk_last = LOGN'(N/2 - 1);
    if (blk_q < 5'(BLK_PW)) begin                    // forward, A/B interleaved
      blk_op   = OP_CT;
      blk_poly = blk_q[0];
      blk_lt   = 4'd9 - blk_q[4:1];
    end else if (blk_q == 5'(BLK_PW)) begin          // pointwise
      blk_op   = OP_PW;
      blk_last = LOGN'(N - 1);
    end else if (blk_q < 5'(BLK_RD)) begin           // inverse, poly A
      blk_op   = OP_GS;
      blk_inv  = 1'b1;
      blk_lt   = blk_q[3:0] - 4'(BLK_INV0);
    end else begin                                   // read-out
      blk_op   = OP_RD;
      blk_last = LOGN'(N - 1);
    end
  end

  // --------------------------------------------------------------------------
  // In-flight tracking (one counter per polynomial)
  // --------------------------------------------------------------------------
  logic [7:0] infl_q [2];
  logic       infl_zero [2];
  logic       issue_fire;

  assign issue_fire = (state_q == ST_ISSUE);

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      infl_q[0] <= '0;
      infl_q[1] <= '0;
    end else begin
      for (int p = 0; p < 2; p++) begin
        infl_q[p] <= infl_q[p]
                   + 8'(issue_fire        && (blk_poly == 1'(p)))
                   - 8'(retire_wr_valid_i && (retire_wr_poly_i == 1'(p)))
                   - 8'(retire_rd_valid_i && (p == 0));
      end
    end
  end

  always_comb begin
    for (int p = 0; p < 2; p++) infl_zero[p] = (infl_q[p] == '0);
  end

  // Can the current block start?
  logic dep_ok, dep_met;
  always_comb begin
    case (blk_op)
      OP_CT, OP_GS: dep_met = infl_zero[blk_poly];
      OP_PW:        dep_met = infl_zero[0] && infl_zero[1];
      default:      dep_met = infl_zero[0];            // OP_RD
    endcase
    dep_ok = !STAGE_BARRIERS || dep_met;
  end

  // --------------------------------------------------------------------------
  // Sequencer FSM
  // --------------------------------------------------------------------------
  logic            s0_valid_q, s0_poly_q, s0_inv_q, done_q;
  op_e             s0_op_q;
  logic [3:0]      s0_lt_q;
  logic [LOGN-1:0] s0_k_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) begin
      state_q    <= ST_IDLE;
      blk_q      <= '0;
      k_q        <= '0;
      s0_valid_q <= 1'b0;
      done_q     <= 1'b0;
    end else begin
      s0_valid_q <= 1'b0;
      done_q     <= 1'b0;
      case (state_q)
        ST_IDLE: begin
          if (start_i) begin
            blk_q   <= '0;
            state_q <= ST_CHECK;
          end
        end
        ST_CHECK: begin                      // wait until dependencies have retired
          if (dep_ok) begin
            k_q     <= '0;
            state_q <= ST_ISSUE;
          end
        end
        ST_ISSUE: begin                      // one op per cycle
          s0_valid_q <= 1'b1;
          k_q        <= k_q + 1'b1;
          if (k_q == blk_last) state_q <= ST_NEXT;
        end
        ST_NEXT: begin
          if (blk_q == 5'(NUM_BLK - 1)) begin
            state_q <= ST_DRAIN;
          end else begin
            blk_q   <= blk_q + 1'b1;
            state_q <= ST_CHECK;
          end
        end
        ST_DRAIN: begin                      // wait for last result to leave
          if (infl_zero[0] && infl_zero[1]) begin
            done_q  <= 1'b1;
            state_q <= ST_IDLE;
          end
        end
        default: state_q <= ST_IDLE;
      endcase
    end
  end

  // s0 payload (no reset needed)
  always_ff @(posedge clk_i) begin
    s0_op_q   <= blk_op;
    s0_poly_q <= blk_poly;
    s0_inv_q  <= blk_inv;
    s0_lt_q   <= blk_lt;
    s0_k_q    <= k_q;
  end

  assign ready_o = (state_q == ST_IDLE);
  assign done_o  = done_q;

  // --------------------------------------------------------------------------
  // Address generation unit (registered outputs)
  // --------------------------------------------------------------------------
  logic [LOGN-1:0] t_c, mask_c, kk_c, hi_c, j_c, tw_c;

  always_comb begin
    t_c    = LOGN'(1) << s0_lt_q;                        // t = 2^lt
    mask_c = t_c - 1'b1;                                 // t - 1
    kk_c   = {1'b0, s0_k_q[LOGN-2:0]};                   // k, 9 bits wide
    hi_c   = kk_c & ~mask_c;
    j_c    = (hi_c << 1) | (kk_c & mask_c);              // insert 0 at bit lt
    tw_c   = (LOGN'(N/2) >> s0_lt_q) | (kk_c >> s0_lt_q);
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) iss_valid_o <= 1'b0;
    else         iss_valid_o <= s0_valid_q;
    iss_op_o   <= s0_op_q;
    iss_poly_o <= s0_poly_q;
    iss_inv_o  <= s0_inv_q;
    if (s0_op_q == OP_CT || s0_op_q == OP_GS) begin
      iss_ua_o <= j_c;
      iss_va_o <= j_c | t_c;
      iss_tw_o <= tw_c;
    end else begin                                       // PW / RD: element i
      iss_ua_o <= s0_k_q;
      iss_va_o <= s0_k_q;
      iss_tw_o <= '0;
    end
  end

endmodule
