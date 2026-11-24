`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11.11.2026 23:26:17
// Design Name: 
// Module Name: poly_adder
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: Performs polynomial addition modulo MODULUS / 2
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import fhe_pkg::*;

module poly_adder #(MODULUSX2, MAX_DEGREE, WIDTH)(
    input polynomial_t poly1_i,
    input polynomial_t poly2_i,
    output polynomial_t res_poly_o
    );
    
    localparam MODULUS = MODULUSX2 >> 1;    // Constant Definition as per FHE Intro

    polynomial_t mod_res_poly;                // Intermediate result
    
    always_comb begin : CoeffADD_MOD
        for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin 
            // Since the coefficients are between -MODULUS and MODULUS, we can reduce the Modulo operation to a conditional subtraction

            logic [WIDTH:0] raw_sum;        // Extending to account for overflow, thus WIDTH+1 bits wide
            raw_sum = {1'b0, poly1_i[coeff_idx]} + {1'b0, poly2_i[coeff_idx]};

            if (raw_sum >= MODULUS) begin
                mod_res_poly[coeff_idx] = raw_sum[WIDTH - 1 : 0] - WIDTH;
            end else begin
                mod_res_poly[coeff_idx] = raw_sum[WIDTH - 1 : 0];
            end
        end
    end

    assign res_poly_o = mod_res_poly;
endmodule
