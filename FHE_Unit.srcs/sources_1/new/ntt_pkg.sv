`timescale 1ns / 1ps
// ============================================================================
// ntt_pkg: parameters, latencies, twiddle-table generation, modular helpers
// ============================================================================
package ntt_pkg;

  // ---------------- Ring Z_Q[x] / (x^N + 1) ----------------
  localparam int N       = 1024;
  localparam int LOGN    = 10;
  localparam int Q       = 12289;   // prime, Q = 1 (mod 2N)
  localparam int COEFF_W = 14;
  localparam int PSI     = 7;       // primitive 2N-th root of unity: PSI^N = -1 (mod Q)
  
  typedef logic [COEFF_W-1:0] coeff_t;


  // Operation carried through the pipeline
  typedef enum logic [1:0] {
    OP_CT = 2'd0,   // Cooley-Tukey butterfly   (forward NTT)
    OP_GS = 2'd1,   // Gentleman-Sande butterfly (inverse NTT, with 1/2 scaling)
    OP_PW = 2'd2,   // pointwise product A[i]*B[i] -> A[i]
    OP_RD = 2'd3    // result read-out (bypasses the arithmetic)
  } op_e;

  // ---------------- Pipeline latencies (cycles) ----------------
  localparam int RAM_RD_LAT = 2;                  // address reg -> registered read data
  localparam int MODMUL_LAT = 9;                  // see ntt_modmul.sv
  localparam int BF_LAT     = MODMUL_LAT + 3;     // input reg + pre-add reg + mul + output reg

  // ---------------- Barrett reduction constants ----------------
  // P = a*b < Q^2 < 2^28.  qhat = ((P >> BAR_LO) * BAR_MU) >> BAR_SH.
  // Exhaustively checked: 0 <= P - qhat*Q < 2*Q  => one conditional subtract.
  localparam int BAR_LO = 12;
  localparam int BAR_SH = 16;
  localparam int BAR_MU = (1 << (BAR_LO + BAR_SH)) / Q;   // 21843

  // ---------------- Elaboration-time twiddle generation ----------------
  function automatic int modpow(int base, int e);
    int r = 1;
    int b = base % Q;
    int x = e;
    while (x > 0) begin
      if (x[0]) r = (r * b) % Q;
      b = (b * b) % Q;
      x = x >> 1;
    end
    return r;
  endfunction

  function automatic int bitrev(int x);
    int r = 0;
    for (int i = 0; i < LOGN; i++) r = (r << 1) | ((x >> i) & 1);
    return r;
  endfunction

  // Forward table:  psi^bitrev(k)
  function automatic coeff_t tw_fwd(int k);
    return coeff_t'(modpow(PSI, bitrev(k)));
  endfunction

  // Inverse table:  psi^-bitrev(k) * 2^-1.  The 2^-1 folds the per-stage halving
  // of the GS butterfly's multiplied output into the twiddle (10 halvings = 1/N).
  function automatic coeff_t tw_inv(int k);
    int psi_inv = modpow(PSI, 2*N - 1);
    return coeff_t'((modpow(psi_inv, bitrev(k)) * ((Q + 1) / 2)) % Q);
  endfunction

  // ---------------- Single-cycle modular helpers ----------------
  // Both candidates are computed in parallel and one is selected (short path).
  function automatic coeff_t mod_add(coeff_t a, coeff_t b);
    logic [COEFF_W:0] s, d;
    s = {1'b0, a} + {1'b0, b};
    d = s - (COEFF_W+1)'(Q);
    return d[COEFF_W] ? s[COEFF_W-1:0] : d[COEFF_W-1:0];
  endfunction

  function automatic coeff_t mod_sub(coeff_t a, coeff_t b);
    logic [COEFF_W:0] d, e;
    d = {1'b0, a} - {1'b0, b};
    e = {1'b0, a} + (COEFF_W+1)'(Q) - {1'b0, b};
    return d[COEFF_W] ? e[COEFF_W-1:0] : d[COEFF_W-1:0];
  endfunction

  // a / 2 mod Q   (a in [0, Q-1], Q odd)
  function automatic coeff_t mod_half(coeff_t a);
    logic [COEFF_W:0] t;
    t = {1'b0, a} + (COEFF_W+1)'(Q);
    return a[0] ? t[COEFF_W:1] : {1'b0, a[COEFF_W-1:1]};
  endfunction

endpackage
