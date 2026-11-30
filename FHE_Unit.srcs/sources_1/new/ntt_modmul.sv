`timescale 1ns / 1ps
// ============================================================================
// ntt_modmul: r_o = (a_i * b_i) mod Q, fully pipelined, 1 result / cycle.
//
// Latency: MODMUL_LAT = 9 cycles (a_i/b_i driven in cycle c -> r_o valid in c+9).
// No reset and no valid bit: data registers only (lets Vivado absorb the
// registers into the DSP48E1 AREG/BREG/MREG/PREG). Validity is tracked by the
// parent with a side-band shift register.
//
// Each multiplier below fits one DSP48E1 (<= 25x18):
//   S2/S3 : a*b            14 x 14
//   S5/S6 : hi * MU        16 x 15
//   S7    : qhat * Q       14 x const
// ============================================================================
module ntt_modmul import ntt_pkg::*; (
  input  logic   clk_i,
  input  coeff_t a_i,
  input  coeff_t b_i,
  output coeff_t r_o
);
  localparam logic [15:0] Q16  = 16'(Q);
  localparam logic [15:0] MU16 = 16'(BAR_MU);

  coeff_t               a_q, b_q;      // S1  (DSP AREG / BREG)
  logic [2*COEFF_W-1:0] prod_m;        // S2  (DSP MREG)
  logic [2*COEFF_W-1:0] prod_p;        // S3  (DSP PREG)
  logic [15:0]          hi_q;          // S4  P[27:12]
  logic [15:0]          lo_d4, lo_d5, lo_d6, lo_d7;  // P[15:0] carried alongside
  logic [30:0]          qm_m;          // S5  hi * MU     (DSP MREG)
  coeff_t               qh_q;          // S6  quotient estimate (DSP PREG)
  logic [15:0]          qq_q;          // S7  qhat * Q   (low 16 bits are enough)
  logic [15:0]          rem_q;         // S8  P - qhat*Q  in [0, 2Q)

  always_ff @(posedge clk_i) begin
    // S1
    a_q    <= a_i;
    b_q    <= b_i;
    // S2, S3: product
    prod_m <= a_q * b_q;
    prod_p <= prod_m;
    // S4: split product into quotient-estimate input and low bits
    hi_q   <= prod_p[2*COEFF_W-1:BAR_LO];
    lo_d4  <= prod_p[15:0];
    // S5, S6: qhat = (hi * MU) >> BAR_SH
    qm_m   <= hi_q * MU16;
    lo_d5  <= lo_d4;
    qh_q   <= qm_m[BAR_SH+COEFF_W-1:BAR_SH];
    lo_d6  <= lo_d5;
    // S7: qhat * Q (Q = 0x3001 -> cheap shift-add if mapped to fabric)
    qq_q   <= 16'(qh_q) * Q16;
    lo_d7  <= lo_d6;
    // S8: remainder (mod 2^16 is exact because remainder < 2Q < 2^16)
    rem_q  <= lo_d7 - qq_q;
    // S9: single conditional subtraction
    r_o    <= (rem_q >= Q16) ? coeff_t'(rem_q - Q16) : coeff_t'(rem_q);
  end

endmodule
