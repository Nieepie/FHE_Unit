`timescale 1ns / 1ps
// ============================================================================
// ntt_butterfly: one pipelined butterfly, 1 operation / cycle, latency BUTTERFLY_LATENCY.
//
//   OpCooleyTukey    (forward):  x = u + w*v          y = u - w*v
//   OpGentlemanSande (inverse):  x = (u + v) / 2      y = (u - v) * w   (w table has 1/2 folded in)
//   OpPointwise      (pointwise):x = u * v            (y unused)
//
// One shared modular multiplier serves all three ops; only its operands change:
//   CT: (v , w)   GS: (u-v , w)   PW: (u , v)
//
// Pipeline (cycle numbers relative to the inputs being presented in cycle 0):
//   1  input registers                                   (_q)
//   2  diff_uv = u-v mod Q, sum_uv = u+v mod Q           (_q2)
//   2..11  operand mux -> ntt_modmul (9 stages); u / (u+v)/2 / op delayed alongside
//   12 output stage: CT add/sub, GS pass-through, PW pass-through
//
// context_i is an opaque side-band (addresses, bank select, ...) delayed by BUTTERFLY_LATENCY.
// ============================================================================
module ntt_butterfly import ntt_pkg::*; #(
  parameter int ContextWidth = 1
) (
  input  logic                    clk_i,
  input  logic                    rst_ni,
  input  logic                    valid_i,
  input  ntt_op_e                 op_i,
  input  coeff_t                  operand_u_i,
  input  coeff_t                  operand_v_i,
  input  coeff_t                  twiddle_i,
  input  logic [ContextWidth-1:0] context_i,
  output logic                    valid_o,
  output coeff_t                  result_x_o,
  output coeff_t                  result_y_o,
  output logic [ContextWidth-1:0] context_o
);

  // ---- Stage 1: input registers ------------------------------------------
  coeff_t  operand_u_q, operand_v_q, twiddle_q;
  ntt_op_e op_q;
  always_ff @(posedge clk_i) begin
    operand_u_q <= operand_u_i;
    operand_v_q <= operand_v_i;
    twiddle_q   <= twiddle_i;
    op_q        <= op_i;
  end

  // ---- Stage 2: pre-add / pre-subtract ------------------------------------
  coeff_t  operand_u_q2, operand_v_q2, twiddle_q2, diff_uv_q2, sum_uv_q2;
  ntt_op_e op_q2;
  always_ff @(posedge clk_i) begin
    diff_uv_q2   <= mod_sub(operand_u_q, operand_v_q);
    sum_uv_q2    <= mod_add(operand_u_q, operand_v_q);
    operand_u_q2 <= operand_u_q;
    operand_v_q2 <= operand_v_q;
    twiddle_q2   <= twiddle_q;
    op_q2        <= op_q;
  end

  // ---- Operand selection for the shared multiplier -------------------------
  coeff_t mul_operand_a, mul_operand_b, mul_result;
  always_comb begin
    case (op_q2)
      OpCooleyTukey:    mul_operand_a = operand_v_q2;
      OpGentlemanSande: mul_operand_a = diff_uv_q2;
      default:          mul_operand_a = operand_u_q2;   // OpPointwise
    endcase
    mul_operand_b = (op_q2 == OpPointwise) ? operand_v_q2 : twiddle_q2;
  end

 // TODO: Change back if modmul2 doesnt work
  ntt_modmul2 u_modmul (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .operand_a_i(mul_operand_a),
    .operand_b_i(mul_operand_b),
    .result_o   (mul_result)
  );

  // ---- Side paths aligned to the multiplier output --------------------------
  coeff_t  operand_u_delay_q [MODMUL_LATENCY];
  coeff_t  half_sum_delay_q  [MODMUL_LATENCY];
  ntt_op_e op_delay_q        [MODMUL_LATENCY];
  always_ff @(posedge clk_i) begin
    operand_u_delay_q[0] <= operand_u_q2;
    half_sum_delay_q[0]  <= mod_halve(sum_uv_q2);
    op_delay_q[0]        <= op_q2;
    for (int stage_idx = 1; stage_idx < MODMUL_LATENCY; stage_idx++) begin
      operand_u_delay_q[stage_idx] <= operand_u_delay_q[stage_idx-1];
      half_sum_delay_q[stage_idx]  <= half_sum_delay_q[stage_idx-1];
      op_delay_q[stage_idx]        <= op_delay_q[stage_idx-1];
    end
  end

  // ---- Stage 12: output stage ---------------------------------------------
  always_ff @(posedge clk_i) begin
    case (op_delay_q[MODMUL_LATENCY-1])
      OpCooleyTukey: begin
        result_x_o <= mod_add(operand_u_delay_q[MODMUL_LATENCY-1], mul_result);
        result_y_o <= mod_sub(operand_u_delay_q[MODMUL_LATENCY-1], mul_result);
      end
      OpGentlemanSande: begin
        result_x_o <= half_sum_delay_q[MODMUL_LATENCY-1];
        result_y_o <= mul_result;
      end
      default: begin            // OpPointwise
        result_x_o <= mul_result;
        result_y_o <= mul_result;
      end
    endcase
  end

  // ---- Valid + context side-band (BUTTERFLY_LATENCY stages) -----------------
  logic [BUTTERFLY_LATENCY-1:0] valid_pipe_q;
  logic [ContextWidth-1:0]      context_pipe_q [BUTTERFLY_LATENCY];
  always_ff @(posedge clk_i) begin
    if (!rst_ni) valid_pipe_q <= '0;
    else         valid_pipe_q <= {valid_pipe_q[BUTTERFLY_LATENCY-2:0], valid_i};
  end
  always_ff @(posedge clk_i) begin
    context_pipe_q[0] <= context_i;
    for (int stage_idx = 1; stage_idx < BUTTERFLY_LATENCY; stage_idx++) begin
      context_pipe_q[stage_idx] <= context_pipe_q[stage_idx-1];
    end
  end

  assign valid_o   = valid_pipe_q[BUTTERFLY_LATENCY-1];
  assign context_o = context_pipe_q[BUTTERFLY_LATENCY-1];

endmodule