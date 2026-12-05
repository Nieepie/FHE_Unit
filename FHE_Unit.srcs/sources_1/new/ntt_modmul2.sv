`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 05.12.2026 11:54:17
// Design Name: 
// Module Name: ntt_modmul2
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


module ntt_modmul2 import ntt_pkg::*; (
    input   logic   clk_i,
    input   logic   rst_ni,
    input   coeff_t operand_a_i,
    input   coeff_t operand_b_i,
    output  coeff_t result_o
    );
    
    logic [2*COEFF_WIDTH - 1:0] mul_result_d, mul_result_q;
    coeff_t mod_result_d, mod_result_q;
    
    assign result_o = mod_result_q;
    
    always_comb begin : NextStateMulMod
        mul_result_d = operand_a_i * operand_b_i;
        mod_result_d = mul_result_q % MODULUS;
    end
    
    always_ff @( posedge clk_i) begin : StateAssignMod
        if (!rst_ni) begin
            mod_result_q <= '{default: '0};
        end else begin
            mod_result_q <= mod_result_d;
        end
    end
    
    always_ff @( posedge clk_i) begin : StateAssignMul
        if (!rst_ni) begin
            mul_result_q <= '{default: '0};
        end else begin
            mul_result_q <= mul_result_d;
        end
    end
endmodule
