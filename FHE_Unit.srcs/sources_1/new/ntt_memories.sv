`timescale 1ns / 1ps
// ============================================================================
// ntt_coeff_ram: simple dual-port RAM (1 read + 1 write per cycle).
// Read latency = RAM_RD_LAT (2): the BRAM itself plus its output register
// (DOREG), which is what makes 250 MHz comfortable on 7-series.
// Read/write to the same address in the same cycle never occurs by design
// (the controller's hazard tracking prevents it), so collision behaviour is
// "don't care".
// ============================================================================
module ntt_coeff_ram import ntt_pkg::*; #(
  parameter int DEPTH = 1024
) (
  input  logic                     clk_i,
  input  logic                     we_i,
  input  logic [$clog2(DEPTH)-1:0] waddr_i,
  input  coeff_t                   wdata_i,
  input  logic [$clog2(DEPTH)-1:0] raddr_i,
  output coeff_t                   rdata_o
);
  (* ram_style = "block" *) coeff_t mem [DEPTH];
  coeff_t rd_q;

  always_ff @(posedge clk_i) begin
    if (we_i) mem[waddr_i] <= wdata_i;
    rd_q    <= mem[raddr_i];      // BRAM read
    rdata_o <= rd_q;              // BRAM output register
  end
endmodule


// ============================================================================
// ntt_twiddle_rom: 2*N entries, addr = {inverse, index}.
//   [0..N-1]   psi^bitrev(k)              (forward, Cooley-Tukey)
//   [N..2N-1]  psi^-bitrev(k) / 2         (inverse, Gentleman-Sande)
// Tables are generated at elaboration time from ntt_pkg - no .mem file needed.
// Read latency = RAM_RD_LAT (2), matching ntt_coeff_ram.
// ============================================================================
module ntt_twiddle_rom import ntt_pkg::*; (
  input  logic             clk_i,
  input  logic [LOGN:0]    addr_i,
  output coeff_t           data_o
);
  (* rom_style = "block" *) coeff_t rom [2*N];
  coeff_t rd_q;

  initial begin
    for (int k = 0; k < N; k++) begin
      rom[k]     = tw_fwd(k);
      rom[N + k] = tw_inv(k);
    end
  end

  always_ff @(posedge clk_i) begin
    rd_q   <= rom[addr_i];
    data_o <= rd_q;
  end
endmodule
