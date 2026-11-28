`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11.11.2026 22:49:10
// Design Name: 
// Module Name: FHE_top_wrapper
// Project Name: FHE_Unit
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
import fhe_pkg::*;

module FHE_top_wrapper (
    input clk_i,
    input rst_ni,
    input logic [2:0] optype_i,
    input polynomial_t poly1_i,
    input polynomial_t poly2_i,
    output polynomial_t poly_o,
    output logic valid_o
);
    
    enum logic [2:0] {Encryption, Decryption_duplet, Decryption_triplet, Addition, Multiplication} op_e;
    
    logic addition_finished, mult_finished;     // Handshake signals

    polynomial_t addition_result, mult_result;
    polynomial_t poly_out_d, poly_out_q;
    
    // Input Assignments

    always_comb begin : NextStateOutputLogic
        case (optype_i)
            Addition: 
                if (addition_finished) begin
                    poly_out_d = addition_result;
                end
            Multiplication:
                if (mult_finished) begin
                    poly_out_d = mult_result;
                end
            default: poly_out_d = '{default: '0};
        endcase
    end

    always_ff @( posedge clk_i ) begin : OutputStateAssign
        if (!rst_ni) begin
            poly_out_q <= '{default: '0};
            valid_o <= 1'b0;
        end else begin
            poly_out_q <= poly_out_d;
            valid_o <= (optype_i == Addition) && addition_finished;
        end
    end
    
    AdderController #(.CIPHERTEXT_MODULUS(CIPHERTEXT_MODULUS), .WIDTH(COEFF_WIDTH), .MAX_DEGREE(MAX_DEGREE)) adder_cipher (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .poly1_i(poly1_i),
        .poly2_i(poly2_i),
        .poly_o(addition_result),
        .valid_o(addition_finished)
    );
    
    // Output Assignments
    assign poly_o = poly_out_q;
       
endmodule
