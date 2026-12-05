`timescale 1ns / 1ps
// ============================================================================
// ntt_twiddle_rom: 2*NUM_COEFFS entries, addr_i = {inverse, index}.
//   [0..N-1]   psi^bit_reverse(k)              (forward, Cooley-Tukey)
//   [N..2N-1]  psi^-bit_reverse(k) / 2         (inverse, Gentleman-Sande)
// Tables are generated at elaboration time from ntt_pkg - no .mem file needed.
// Read latency = RAM_READ_LATENCY (2), matching ntt_coeff_ram.
// ============================================================================
module ntt_twiddle_rom import ntt_pkg::*; (
  input  logic                     clk_i,
  input  logic [LOG2_NUM_COEFFS:0] addr_i,
  output coeff_t                   twiddle_o
);
  (* rom_style = "block" *) coeff_t twiddle_rom [2*NUM_COEFFS];
  coeff_t twiddle_q;

  initial begin
    for (int index = 0; index < NUM_COEFFS; index++) begin
      twiddle_rom[index]              = twiddle_forward(index);
      twiddle_rom[NUM_COEFFS + index] = twiddle_inverse(index);
    end
  end

  always_ff @(posedge clk_i) begin
    twiddle_q <= twiddle_rom[addr_i];
    twiddle_o <= twiddle_q;
  end
endmodule