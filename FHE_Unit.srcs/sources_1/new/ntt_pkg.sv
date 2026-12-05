`timescale 1ns / 1ps
// ============================================================================
// ntt_pkg: parameters, latencies, twiddle-table generation, modular helpers
//
// Naming legend (symbols of the NTT literature -> identifiers used here):
//   N = NUM_COEFFS,  Q = MODULUS,  psi = PSI_ROOT_OF_UNITY
// ============================================================================
package ntt_pkg;

  // ---------------- Ring Z_MODULUS[x] / (x^NUM_COEFFS + 1) ----------------
  localparam int NUM_COEFFS        = 1024;
  localparam int LOG2_NUM_COEFFS   = 10;
  localparam int MODULUS           = 12289;  // prime, MODULUS = 1 (mod 2 * NUM_COEFFS)
  localparam int COEFF_WIDTH       = 14;
  localparam int PSI_ROOT_OF_UNITY = 7;      // primitive 2N-th root of unity: psi^N = -1 (mod Q)

  typedef logic [COEFF_WIDTH-1:0] coeff_t;

  // Operation carried through the pipeline
  typedef enum logic [1:0] {
    OpCooleyTukey    = 2'd0,   // Cooley-Tukey butterfly   (forward NTT)
    OpGentlemanSande = 2'd1,   // Gentleman-Sande butterfly (inverse NTT, with 1/2 scaling)
    OpPointwise      = 2'd2,   // pointwise product A[i]*B[i] -> A[i]
    OpReadOut        = 2'd3    // result read-out (bypasses the arithmetic)
  } ntt_op_e;

  // ---------------- Pipeline latencies (cycles) ----------------
  localparam int RAM_READ_LATENCY  = 2;                           // address reg -> read data reg
  localparam int MODMUL_LATENCY    = 2;                           // see ntt_modmul.sv
  localparam int BUTTERFLY_LATENCY = MODMUL_LATENCY + 3;          // in reg + pre-add reg + mul + out

  // ---------------- Barrett reduction constants ----------------
  // P = a*b < Q^2 < 2^28.  quotient = ((P >> BARRETT_LOW_BITS) * BARRETT_MU) >> BARRETT_SHIFT.
  // Exhaustively checked: 0 <= P - quotient*Q < 2*Q  => one conditional subtract.
  localparam int BARRETT_LOW_BITS = 12;
  localparam int BARRETT_SHIFT    = 16;
  localparam int BARRETT_MU       = (1 << (BARRETT_LOW_BITS + BARRETT_SHIFT)) / MODULUS;  // 21843

  // ---------------- Elaboration-time twiddle generation ----------------
  function automatic int mod_pow(int base, int exponent);
    longint result = 1;
    longint base_power = base % MODULUS;
    longint remaining_exponent = exponent;
    while (remaining_exponent > 0) begin
      if (remaining_exponent[0]) result = (result * base_power) % MODULUS;
      base_power = (base_power * base_power) % MODULUS;
      remaining_exponent = remaining_exponent >> 1;
    end
    return result;
  endfunction

  function automatic int bit_reverse(int value);
    longint reversed = 0;
    for (int bit_idx = 0; bit_idx < LOG2_NUM_COEFFS; bit_idx++) begin
      reversed = (reversed << 1) | ((value >> bit_idx) & 1);
    end
    return reversed;
  endfunction

  // Forward table:  psi^bit_reverse(index)
  function automatic coeff_t twiddle_forward(int index);
    return coeff_t'(mod_pow(PSI_ROOT_OF_UNITY, bit_reverse(index)));
  endfunction

  // Inverse table:  psi^-bit_reverse(index) * 2^-1.  The 2^-1 folds the per-stage halving
  // of the GS butterfly's multiplied output into the twiddle (10 halvings = 1/N).
  function automatic coeff_t twiddle_inverse(int index);
    longint psi_inverse = mod_pow(PSI_ROOT_OF_UNITY, 2*NUM_COEFFS - 1);
    return coeff_t'((mod_pow(psi_inverse, bit_reverse(index)) * ((MODULUS + 1) / 2)) % MODULUS);
  endfunction

  // ---------------- Single-cycle modular helpers ----------------
  // Both candidates are computed in parallel and one is selected (short path).
  function automatic coeff_t mod_add(coeff_t operand_a, coeff_t operand_b);
    logic [COEFF_WIDTH:0] sum, sum_minus_modulus;
    sum = {1'b0, operand_a} + {1'b0, operand_b};
    sum_minus_modulus = sum - (COEFF_WIDTH+1)'(MODULUS);
    return sum_minus_modulus[COEFF_WIDTH] ? sum[COEFF_WIDTH-1:0]
                                          : sum_minus_modulus[COEFF_WIDTH-1:0];
  endfunction

  function automatic coeff_t mod_sub(coeff_t operand_a, coeff_t operand_b);
    logic [COEFF_WIDTH:0] difference, difference_plus_modulus;
    difference = {1'b0, operand_a} - {1'b0, operand_b};
    difference_plus_modulus = {1'b0, operand_a} + (COEFF_WIDTH+1)'(MODULUS) - {1'b0, operand_b};
    return difference[COEFF_WIDTH] ? difference_plus_modulus[COEFF_WIDTH-1:0]
                                   : difference[COEFF_WIDTH-1:0];
  endfunction

  // operand / 2 mod Q   (operand in [0, Q-1], Q odd)
  function automatic coeff_t mod_halve(coeff_t operand);
    logic [COEFF_WIDTH:0] operand_plus_modulus;
    operand_plus_modulus = {1'b0, operand} + (COEFF_WIDTH+1)'(MODULUS);
    return operand[0] ? operand_plus_modulus[COEFF_WIDTH:1] : {1'b0, operand[COEFF_WIDTH-1:1]};
  endfunction

endpackage