`timescale 1ns / 1ps
// ============================================================================
// ntt_coeff_ram: simple dual-port RAM (1 read + 1 write per cycle).
// Read latency = RAM_READ_LATENCY (2): the BRAM itself plus its output register
// (DOREG), which is what makes 250 MHz comfortable on 7-series.
// Read/write to the same address in the same cycle never occurs by design
// (the controller's hazard tracking prevents it), so collision behaviour is
// "don't care".
// ============================================================================
module ntt_coeff_ram import ntt_pkg::*; #(
  parameter int Depth = 1024
) (
  input  logic                     clk_i,
  input  logic                     wr_en_i,
  input  logic [$clog2(Depth)-1:0] wr_addr_i,
  input  coeff_t                   wr_data_i,
  input  logic [$clog2(Depth)-1:0] rd_addr_i,
  output coeff_t                   rd_data_o
);
  (* ram_style = "block" *) coeff_t coeff_memory [Depth];
  coeff_t rd_data_q;

  always_ff @(posedge clk_i) begin
    if (wr_en_i) coeff_memory[wr_addr_i] <= wr_data_i;
    rd_data_q <= coeff_memory[rd_addr_i];  // BRAM read
    rd_data_o <= rd_data_q;                // BRAM output register
  end
endmodule
