import fhe_pkg::*;
import ntt_pkg::*;

module modulo_multiplier (
  input  logic   clk_i,
  input  coeff_t a_i, b_i,
  output coeff_t r_o
);
  // Barrett constant: floor(2^(2k)/Q), with k = 14  ->  floor(2^28 / 12289)
  localparam logic [14:0] MU = 15'(( (64'd1 << 28) / Q ));

  logic [27:0] prod_q;
  logic [14:0] qest_q;
  coeff_t      a_q;           // not needed, kept for clarity

  logic [27:0] prod_q2;
  logic [27:0] sub_q;

  // Stage 1: full product
  always_ff @(posedge clk_i) prod_q <= a_i * b_i;

  // Stage 2: quotient estimate  floor(prod * MU / 2^28)
  always_ff @(posedge clk_i) begin
    qest_q  <= (prod_q * MU) >> 28;   // 28x15 mult; truncated
    prod_q2 <= prod_q;
  end

  // Stage 3: remainder estimate (off by at most 2Q -> two corrections)
  always_ff @(posedge clk_i) sub_q <= prod_q2 - qest_q * Q;

  // Stage 4: final correction
  always_ff @(posedge clk_i) begin
    if      (sub_q >= 2*Q) r_o <= coeff_t'(sub_q - 2*Q);
    else if (sub_q >=   Q) r_o <= coeff_t'(sub_q - Q);
    else                   r_o <= coeff_t'(sub_q);
  end
endmodule