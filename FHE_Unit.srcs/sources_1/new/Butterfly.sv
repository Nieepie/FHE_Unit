`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 24.11.2026 15:12:36
// Design Name: 
// Module Name: Butterfly
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import ntt_pkg::*;
import fhe_pkg::*;

function automatic coeff_t mod_add (coeff_t a, coeff_t b);
  logic [COEFF_W:0] s = a + b;
  return (s >= Q) ? coeff_t'(s - Q) : coeff_t'(s);
endfunction

function automatic coeff_t mod_sub(coeff_t a, coeff_t b);
  logic [COEFF_W:0] d = {1'b0, a} - {1'b0, b};
  return d[COEFF_W] ? coeff_t'(d + Q) : coeff_t'(d[COEFF_W-1:0]);
endfunction


module Butterfly (
  input  logic   clk_i,
  input  logic   mode_i,        // 0 = Cooley-Tukey (fwd), 1 = Gentleman-Sande (inv)
  input  coeff_t u_i, v_i, w_i, // w_i = twiddle
  output coeff_t x_o, y_o
);
  // CT:  x = u + w*v      y = u - w*v
  // GS:  x = u + v        y = (u - v) * w
  coeff_t mul_a, mul_b, mul_r;
  coeff_t u_d [4];               // delay u to align with ModMul latency (4)
  coeff_t v_d [4];

  always_comb begin
    mul_a = mode_i ? mod_sub(u_i, v_i) : v_i;
    mul_b = w_i;
  end

  modulo_multiplier mm (.clk_i, .a_i(mul_a), .b_i(mul_b), .r_o(mul_r));

  // Delay line for the "pass-through" operands
  always_ff @(posedge clk_i) begin
    u_d[0] <= u_i;           v_d[0] <= v_i;
    for (int k = 1; k < 4; k++) begin u_d[k] <= u_d[k-1]; v_d[k] <= v_d[k-1]; end
  end
  logic mode_d [4];  // also delay mode, omitted for brevity

  always_comb begin
    if (!mode_d[3]) begin   // CT
      x_o = mod_add(u_d[3], mul_r);
      y_o = mod_sub(u_d[3], mul_r);
    end else begin          // GS
      x_o = mod_add(u_d[3], v_d[3]);
      y_o = mul_r;
    end
  end
endmodule
