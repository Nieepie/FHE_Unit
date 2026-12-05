`timescale 1ns / 1ps
// ============================================================================
// ntt_modmul: result_o = (operand_a_i * operand_b_i) mod Q, fully pipelined, 1 result / cycle.
//
// Latency: MODMUL_LATENCY = 9 cycles (operands driven in cycle c -> result_o valid in c+9).
// No reset and no valid bit: data registers only (lets Vivado absorb the
// registers into the DSP48E1 AREG/BREG/MREG/PREG). Validity is tracked by the
// parent with a side-band shift register. Register suffixes _q .. _q8 give the
// number of cycles of latency of each pipeline stage.
//
// Each multiplier below fits one DSP48E1 (<= 25x18):
//   S2/S3 : a*b                 14 x 14
//   S5/S6 : high * BARRETT_MU   16 x 15
//   S7    : quotient * Q        14 x const
// ============================================================================
module ntt_modmul import ntt_pkg::*; (
  input  logic   clk_i,
  input  coeff_t operand_a_i,
  input  coeff_t operand_b_i,
  output coeff_t result_o
);
  localparam logic [15:0] MODULUS_16BIT    = 16'(MODULUS);
  localparam logic [15:0] BARRETT_MU_16BIT = 16'(BARRETT_MU);

  coeff_t                   operand_a_q, operand_b_q;   // S1  (DSP AREG / BREG)
  logic [2*COEFF_WIDTH-1:0] product_q2;                 // S2  (DSP MREG)
  logic [2*COEFF_WIDTH-1:0] product_q3;                 // S3  (DSP PREG)
  logic [15:0]              product_high_q4;            // S4  product[27:12]
  logic [15:0]              product_low_q4, product_low_q5, product_low_q6,
                            product_low_q7;             // product[15:0] carried alongside
  logic [30:0]              quotient_scaled_q5;         // S5  high * BARRETT_MU (DSP MREG)
  coeff_t                   quotient_estimate_q6;       // S6  quotient estimate (DSP PREG)
  logic [15:0]              quotient_times_modulus_q7;  // S7  estimate * Q (low 16 bits suffice)
  logic [15:0]              remainder_q8;               // S8  product - estimate*Q  in [0, 2Q)

  always_ff @(posedge clk_i) begin
    // S1
    operand_a_q <= operand_a_i;
    operand_b_q <= operand_b_i;
    // S2, S3: product
    product_q2 <= operand_a_q * operand_b_q;
    product_q3 <= product_q2;
    // S4: split product into quotient-estimate input and low bits
    product_high_q4 <= product_q3[2*COEFF_WIDTH-1:BARRETT_LOW_BITS];
    product_low_q4  <= product_q3[15:0];
    // S5, S6: quotient estimate = (high * BARRETT_MU) >> BARRETT_SHIFT
    quotient_scaled_q5   <= product_high_q4 * BARRETT_MU_16BIT;
    product_low_q5       <= product_low_q4;
    quotient_estimate_q6 <= quotient_scaled_q5[BARRETT_SHIFT+COEFF_WIDTH-1:BARRETT_SHIFT];
    product_low_q6       <= product_low_q5;
    // S7: estimate * Q (Q = 0x3001 -> cheap shift-add if mapped to fabric)
    quotient_times_modulus_q7 <= 16'(quotient_estimate_q6) * MODULUS_16BIT;
    product_low_q7            <= product_low_q6;
    // S8: remainder (mod 2^16 is exact because remainder < 2Q < 2^16)
    remainder_q8 <= product_low_q7 - quotient_times_modulus_q7;
    // S9: single conditional subtraction
    result_o <= (remainder_q8 >= MODULUS_16BIT) ? coeff_t'(remainder_q8 - MODULUS_16BIT)
                                                : coeff_t'(remainder_q8);
  end

endmodule