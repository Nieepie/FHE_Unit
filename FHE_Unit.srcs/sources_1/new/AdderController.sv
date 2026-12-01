`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 17.11.2026 14:10:09
// Design Name: 
// Module Name: AdderController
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
import fhe_pkg::*;

module AdderController #(CIPHERTEXT_MODULUS, WIDTH, MAX_DEGREE)(
    input clk_i,
    input rst_ni,
    input polynomial_t poly1_i,
    input polynomial_t poly2_i,
    
    output polynomial_t poly_o,
    output valid_o
    );
    
    localparam MODULUS = CIPHERTEXT_MODULUS;
        
    logic [9:0] counter_d, counter_q;  // Counter Variables to keep track of the progress of the calculation
    logic valid;     // Whether or not the output of the addition is valid, should be held for one clock cycle
    
    polynomial_slice_t lane_1   [LANE_SIZE - 1:0];
    polynomial_slice_t lane_2   [LANE_SIZE - 1:0];
    polynomial_slice_t lane_sum [LANE_SIZE - 1:0];
    
    polynomial_slice_t slice_1, slice_2, slice_sum;
        
    polynomial_t res_polynomial;    // Result that should be returned if valid_o is high
    
    CoeffAdder #(.WIDTH(WIDTH), .MODULUS(MODULUS)) poly_slice_adder(
        .poly1_i(slice_1),
        .poly2_i(slice_2),
        .poly_o(slice_sum)
    );
    
    // Counter logic
    always_comb begin : CounterNextStateLogic    
        if (counter_q == 10'd1023) begin
            counter_d = 10'd0;
        end else begin
            counter_d = counter_q + 1;
        end
    end
    
    always_ff @( posedge clk_i ) begin : CounterStateUpdate
        if (!rst_ni) begin
            counter_q <= 0;
        end else begin
            counter_q <= counter_d;
        end
    end
    
    // Sending out the valid_o signal, whether or not the calculation is finished
    assign valid_o = valid;
    
    always_ff @( posedge clk_i) begin : ValidPulseGen   // valid_o should be 1 if the counter hits 31, i.e. when all slices have been processed
        if (!rst_ni) begin
            valid <= 1'b0;
        end else begin
            valid <= (counter_q == 10'd1023);
        end
    end
    
    // Muxing the slices from the input polynomials
    always_comb begin : NextSliceLogic
        for (int i = 0; i < 1024; i++) begin
            automatic int idx = (counter_q * LANE_SIZE) + i;
            slice_1[i] = poly1_i[idx];
            slice_2[i] = poly2_i[idx];
        end
    end
    
    // Update the polynomial output
    assign poly_o = res_polynomial;
    
    always_ff @( posedge clk_i) begin : SumUpdate
        if (!rst_ni) begin
            res_polynomial <= '{default: '0};
        end else begin 
            for (int j = 0; j < 1024; j++) begin
                res_polynomial[(counter_q * LANE_SIZE) + j] <= slice_sum[j];
            end
        end
    end
    
endmodule
