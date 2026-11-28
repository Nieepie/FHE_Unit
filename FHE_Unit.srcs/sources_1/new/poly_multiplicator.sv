`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11.11.2026 23:20:00
// Design Name: 
// Module Name: poly_multiplicator
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: Computes the multiplication of two polynomials. Important: Result is still within the Ring defined by the inputs. 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import fhe_pkg::*;
import ntt_pkg::*;

module poly_multiplicator #(MAX_DEGREE)(
    input logic clk_i,
    input logic rst_ni,
    input polynomial_t poly1_i, // Adjust width
    input polynomial_t poly2_i, // Adjust Width
    output polynomial_t res_poly_o, // Adjust Width
    output logic ready_o,
    input logic valid_i
    );
    
    
    
endmodule
