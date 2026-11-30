`timescale 1ns / 1ps
// ============================================================================
// ntt_butterfly: one pipelined butterfly, 1 operation / cycle, latency BF_LAT.
//
//   OP_CT (forward):  x = u + w*v          y = u - w*v
//   OP_GS (inverse):  x = (u + v) / 2      y = (u - v) * w      (w table has 1/2 folded in)
//   OP_PW (pointwise):x = u * v            (y unused)
//
// One shared modular multiplier serves all three ops; only its operands change:
//   CT: (v , w)   GS: (u-v , w)   PW: (u , v)
//
// Pipeline (cycle numbers relative to the inputs being presented in cycle 0):
//   1  input registers
//   2  usub = u-v mod Q, sadd = u+v mod Q   (parallel to nothing else, short path)
//   2..11  operand mux -> ntt_modmul (9 stages); u / (u+v)/2 / op delayed alongside
//   12 output stage: CT add/sub, GS pass-through, PW pass-through
//
// ctx_i is an opaque side-band (addresses, bank select, ...) delayed by BF_LAT.
// ============================================================================
module ntt_butterfly import ntt_pkg::*; #(
  parameter int CTX_W = 1
) (
  input  logic             clk_i,
  input  logic             rst_ni,
  input  logic             valid_i,
  input  op_e              op_i,
  input  coeff_t           u_i,
  input  coeff_t           v_i,
  input  coeff_t           w_i,
  input  logic [CTX_W-1:0] ctx_i,
  output logic             valid_o,
  output coeff_t           x_o,
  output coeff_t           y_o,
  output logic [CTX_W-1:0] ctx_o
);

  // ---- Stage 1: input registers ------------------------------------------
  coeff_t u1, v1, w1;
  op_e    op1;
  always_ff @(posedge clk_i) begin
    u1  <= u_i;
    v1  <= v_i;
    w1  <= w_i;
    op1 <= op_i;
  end

  // ---- Stage 2: pre-add / pre-subtract ------------------------------------
  coeff_t u2, v2, w2, usub2, sadd2;
  op_e    op2;
  always_ff @(posedge clk_i) begin
    usub2 <= mod_sub(u1, v1);
    sadd2 <= mod_add(u1, v1);
    u2    <= u1;
    v2    <= v1;
    w2    <= w1;
    op2   <= op1;
  end

  // ---- Operand selection for the shared multiplier -------------------------
  coeff_t ma, mb, mr;
  always_comb begin
    case (op2)
      OP_CT:   ma = v2;
      OP_GS:   ma = usub2;
      default: ma = u2;        // OP_PW
    endcase
    mb = (op2 == OP_PW) ? v2 : w2;
  end

  ntt_modmul u_modmul (.clk_i(clk_i), .a_i(ma), .b_i(mb), .r_o(mr));

  // ---- Side paths aligned to the multiplier output --------------------------
  coeff_t u_dly  [MODMUL_LAT];
  coeff_t hx_dly [MODMUL_LAT];
  op_e    op_dly [MODMUL_LAT];
  always_ff @(posedge clk_i) begin
    u_dly[0]  <= u2;
    hx_dly[0] <= mod_half(sadd2);
    op_dly[0] <= op2;
    for (int i = 1; i < MODMUL_LAT; i++) begin
      u_dly[i]  <= u_dly[i-1];
      hx_dly[i] <= hx_dly[i-1];
      op_dly[i] <= op_dly[i-1];
    end
  end

  // ---- Stage 12: output stage ---------------------------------------------
  always_ff @(posedge clk_i) begin
    case (op_dly[MODMUL_LAT-1])
      OP_CT: begin
        x_o <= mod_add(u_dly[MODMUL_LAT-1], mr);
        y_o <= mod_sub(u_dly[MODMUL_LAT-1], mr);
      end
      OP_GS: begin
        x_o <= hx_dly[MODMUL_LAT-1];
        y_o <= mr;
      end
      default: begin            // OP_PW
        x_o <= mr;
        y_o <= mr;
      end
    endcase
  end

  // ---- Valid + context side-band (BF_LAT stages) ----------------------------
  logic [BF_LAT-1:0]  vld_pipe;
  logic [CTX_W-1:0]   ctx_pipe [BF_LAT];
  always_ff @(posedge clk_i) begin
    if (!rst_ni) vld_pipe <= '0;
    else         vld_pipe <= {vld_pipe[BF_LAT-2:0], valid_i};
  end
  always_ff @(posedge clk_i) begin
    ctx_pipe[0] <= ctx_i;
    for (int i = 1; i < BF_LAT; i++) ctx_pipe[i] <= ctx_pipe[i-1];
  end

  assign valid_o = vld_pipe[BF_LAT-1];
  assign ctx_o   = ctx_pipe[BF_LAT-1];

endmodule
