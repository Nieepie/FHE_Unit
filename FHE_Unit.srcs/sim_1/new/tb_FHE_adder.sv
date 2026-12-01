//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 17.11.2026 17:26:15
// Design Name: 
// Module Name: tb_FHE_adder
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
`timescale 1ns / 1ps
import fhe_pkg::*;
typedef logic [COEFF_WIDTH-1:0] coeff_t;

module tb_FHE_adder;

    localparam time CLK_PERIOD = 4.0ns; // 250 MHz SSD reference clock

    logic        clk_i;
    logic        rst_ni;
    logic [2:0]  optype_i;
    polynomial_t poly1;
    polynomial_t poly2;
    polynomial_t poly_o;
    logic        valid_o;

    // Instantiate DUT
    FHE_top_wrapper dut (
        .clk_i    (clk_i),
        .rst_ni   (rst_ni),
        .optype_i (optype_i),
        .poly1_i    (poly1),
        .poly2_i    (poly2),
        .poly_o   (poly_o),
        .valid_o  (valid_o)
    );

    // Clock generator
    initial begin
        clk_i = 1'b0;
        forever #(CLK_PERIOD / 2) clk_i = ~clk_i;
    end

    // Reference check task
    task automatic check_polynomial(input string test_name);
        int errors = 0;
        coeff_t expected;
        for (int i = 0; i < MAX_DEGREE; i++) begin
            expected = (int'(poly1[i]) + int'(poly2[i])) % CIPHERTEXT_MODULUS;
            if (poly_o[i] !== expected) begin
                if (errors < 10) begin
                    $error("[%s] Mismatch at coeff[%0d]: poly1=%0d, poly2=%0d | Got=%0d, Expected=%0d",
                           test_name, i, poly1[i], poly2[i], poly_o[i], expected);
                end
                errors++;
            end
        end
        if (errors == 0) begin
            $display("PASS [%s]: All %0d coefficients matched modulo %0d!", test_name, MAX_DEGREE, CIPHERTEXT_MODULUS);
        end else begin
            $fatal(1, "FAIL [%s]: %0d total coefficient mismatches.", test_name, errors);
        end
    endtask

    // Stimulus sequence
    initial begin
        // Initialize signals
        rst_ni   = 1'b0;
        optype_i = 3'd3; // Addition
        poly1    = '{default: '0};
        poly2    = '{default: '0};

        // Hold reset for 3 clock cycles
        repeat (3) @(posedge clk_i);

        // --- TEST 1: Boundary Wrap-Around (MODULUS - 1) + 1 == 0 ---
        for (int i = 0; i < MAX_DEGREE; i++) begin
            poly1[i] = coeff_t'(CIPHERTEXT_MODULUS - 1);
            poly2[i] = coeff_t'(1);
        end
        @(negedge clk_i);
        rst_ni = 1'b1; // Release reset cleanly on negedge so counter starts at 0

        // Wait for valid_o to assert (takes 32 cycles + 1 wrapper register cycle)
        @(posedge valid_o);
        @(posedge clk_i);
        #1ps;
        check_polynomial("Boundary Wrap-Around");

        // --- TEST 2: Random Coefficients Across All 1024 Indices ---
        rst_ni = 1'b0;
        @(posedge clk_i);
        for (int i = 0; i < MAX_DEGREE; i++) begin
            poly1[i] = coeff_t'($urandom_range(0, CIPHERTEXT_MODULUS - 1));
            poly2[i] = coeff_t'($urandom_range(0, CIPHERTEXT_MODULUS - 1));
        end
        @(negedge clk_i);
        rst_ni = 1'b1;

        @(posedge valid_o);
        @(posedge clk_i);
        #1ps;
        check_polynomial("Random Polynomial");

        $display("ALL TESTS PASSED SUCCESSFULLY!");
        $finish;
    end
endmodule
