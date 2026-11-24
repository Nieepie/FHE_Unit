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


module poly_multiplicator #(MAX_DEGREE)(
    input logic clk_i,
    input logic rst_ni,
    input logic [0:0] poly1_i, // Adjust width
    input logic [0:0] poly2_i, // Adjust Width
    output logic [0:0] res_poly_o, // Adjust Width
    output logic ready_o,
    input logic valid_i
    );
    
    
    
endmodule
