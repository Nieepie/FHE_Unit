`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 17.11.2026 14:10:09
// Design Name: 
// Module Name: CoeffAdder
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: Computes the addition of two polynomial slices, i.e. polynomials of degree LANE_SIZE. Addition is performed under modulo MODULUS.
// It is assumed that the calculation is performed within 1 clock cycle. 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import fhe_pkg::*;

module CoeffAdder #(WIDTH, MODULUS)(
    input polynomial_slice_t poly1_i,
    input polynomial_slice_t poly2_i,
    output polynomial_slice_t poly_o
    );
    
    polynomial_slice_t mod_res_poly;
    
    assign poly_o = mod_res_poly;
    
    always_comb begin : CoeffADD_MOD
        for (int coeff_idx = 0; coeff_idx < LANE_SIZE; coeff_idx++) begin 
            // Since the coefficients are between -MODULUS and MODULUS, we can reduce the Modulo operation to a conditional subtraction

            automatic logic [WIDTH:0] raw_sum;
            automatic logic [WIDTH:0] mod_diff;        // Extending to account for overflow, thus WIDTH+1 bits wide
            
            raw_sum = {1'b0, poly1_i[coeff_idx]} + {1'b0, poly2_i[coeff_idx]};
            mod_diff = raw_sum - MODULUS;

            if (raw_sum >= MODULUS) begin
                mod_res_poly[coeff_idx] = mod_diff[WIDTH - 1 : 0];
            end else begin
                mod_res_poly[coeff_idx] = raw_sum[WIDTH - 1 : 0];
            end
        end
    end 
endmodule