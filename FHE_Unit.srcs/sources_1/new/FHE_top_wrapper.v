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
// Description: Top level of the FHE unit. Performs, on two polynomials in Z_Q[x]/(x^N+1),
//   Addition        (AdderController)  or
//   Multiplication  (ntt_polymul, NTT based)
// and returns the result as a stream - identical for both operations:
//
//   1. Present poly1_i / poly2_i. They must stay stable from start_i until done_o.
//   2. Pulse start_i for one cycle with optype_i set. It is accepted only while ready_o
//      is high and optype_i is a supported operation (Addition / Multiplication);
//      otherwise it is ignored. optype_i is latched on acceptance, so it (and start_i)
//      may change freely while the operation runs. ready_o drops the cycle after.
//   3. result_valid_o is high for N = MAX_DEGREE consecutive cycles; result_data_o
//      carries coefficient result_index_o (natural order 0 .. N-1).
//   4. done_o pulses for one cycle after the last coefficient (1 cycle later for an
//      addition, 2 cycles later for a multiplication). ready_o is high again in the
//      same cycle, so the next operation may start immediately (with new inputs and a
//      different optype_i).
//   Latency start_i -> first coefficient: 4 cycles (addition), 18710 cycles (multiplication,
//   of which 2050 are the load of the two polynomials into the NTT multiplier).
// 
// Dependencies: fhe_pkg, ntt_pkg, AdderController, CoeffAdder, fhe_poly_loader, ntt_polymul
// 
// Revision:
// Revision 0.01 - File Created
// Revision 0.02 - NTT multiplier integrated, streaming output (valid/index/data/done),
//                 start/ready handshake, latched optype
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import fhe_pkg::*;

module FHE_top_wrapper (
    input  logic                          clk_i,
    input  logic                          rst_ni,
    input  logic                          start_i,
    input  logic [2:0]                    optype_i,
    input  polynomial_t                   poly1_i,
    input  polynomial_t                   poly2_i,

    output logic                          ready_o,
    output logic                          result_valid_o,
    output logic [COEFF_INDEX_WIDTH-1:0]  result_index_o,
    output coeff_t                        result_data_o,
    output logic                          done_o
);

    typedef enum logic [1:0] {
        StIdle,         // ready for a new operation
        StAdderRun,     // AdderController is streaming its result
        StMultLoad,     // loader copies poly1_i / poly2_i into the multiplier
        StMultRun       // multiplier computes and streams its result
    } state_e;

    state_e    state_d, state_q;
    fhe_op_e   op_q;                        // operation latched at start

    // Handshake / stream signals of the two engines
    logic                          accept_addition, accept_multiplication;
    logic                          adder_valid, adder_done;
    logic [COEFF_INDEX_WIDTH-1:0]  adder_index;
    coeff_t                        adder_data;

    logic                          loader_valid, loader_poly_sel, loader_done;
    logic [COEFF_INDEX_WIDTH-1:0]  loader_index;
    coeff_t                        loader_data;
    logic                          mult_start;
    logic                          mult_valid, mult_done;
    logic [COEFF_INDEX_WIDTH-1:0]  mult_index;
    coeff_t                        mult_data;

    // A start request is taken only in idle and only for a supported operation
    assign accept_addition       = (state_q == StIdle) && start_i && (optype_i == Addition);
    assign accept_multiplication = (state_q == StIdle) && start_i && (optype_i == Multiplication);

    always_comb begin : NextStateLogic
        state_d = state_q;
        case (state_q)
            StIdle: begin
                if (accept_addition)            state_d = StAdderRun;
                else if (accept_multiplication) state_d = StMultLoad;
            end
            StAdderRun: if (adder_done)  state_d = StIdle;
            StMultLoad: if (loader_done) state_d = StMultRun;
            StMultRun:  if (mult_done)   state_d = StIdle;
            default: state_d = StIdle;
        endcase
    end

    always_ff @( posedge clk_i ) begin : StateUpdate
        if (!rst_ni) begin
            state_q <= StIdle;
            op_q    <= Addition;
        end else begin
            state_q <= state_d;
            if (accept_addition || accept_multiplication) begin
                op_q <= fhe_op_e'(optype_i);
            end
        end
    end

    assign ready_o = (state_q == StIdle);

    // ---------------------------------------------------------------------------
    // Addition engine
    // ---------------------------------------------------------------------------
    AdderController #(.CIPHERTEXT_MODULUS(CIPHERTEXT_MODULUS), .WIDTH(COEFF_WIDTH), .MAX_DEGREE(MAX_DEGREE)) adder_cipher (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .start_i(accept_addition),
        .poly1_i(poly1_i),
        .poly2_i(poly2_i),
        .ready_o(),
        .result_valid_o(adder_valid),
        .result_index_o(adder_index),
        .result_data_o(adder_data),
        .done_o(adder_done)
    );

    // ---------------------------------------------------------------------------
    // Multiplication engine: loader -> NTT multiplier
    // ---------------------------------------------------------------------------
    fhe_poly_loader mult_loader (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .start_i(accept_multiplication),
        .poly1_i(poly1_i),
        .poly2_i(poly2_i),
        .load_valid_o(loader_valid),
        .load_poly_sel_o(loader_poly_sel),
        .load_index_o(loader_index),
        .load_data_o(loader_data),
        .done_o(loader_done)
    );

    // The multiplier is started in the cycle after the last coefficient was loaded
    // (only while this FSM is actually loading: a stray loader pulse can never start it)
    assign mult_start = loader_done && (state_q == StMultLoad);

    ntt_polymul mult_cipher (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .load_valid_i(loader_valid),
        .load_poly_sel_i(loader_poly_sel),
        .load_index_i(loader_index),
        .load_data_i(loader_data),
        .start_i(mult_start),
        .ready_o(),
        .result_valid_o(mult_valid),
        .result_index_o(mult_index),
        .result_data_o(mult_data),
        .done_o(mult_done)
    );

    // ---------------------------------------------------------------------------
    // Output stage: select the active engine, register everything
    // ---------------------------------------------------------------------------
    always_ff @( posedge clk_i ) begin : OutputStateAssign
        if (!rst_ni) begin
            result_valid_o <= 1'b0;
            done_o         <= 1'b0;
        end else begin
            case (op_q)
                Addition: begin
                    result_valid_o <= adder_valid;
                    done_o         <= adder_done;
                end
                Multiplication: begin
                    result_valid_o <= mult_valid;
                    done_o         <= mult_done;
                end
                default: begin
                    result_valid_o <= 1'b0;
                    done_o         <= 1'b0;
                end
            endcase
        end
        result_index_o <= (op_q == Multiplication) ? mult_index : adder_index;
        result_data_o  <= (op_q == Multiplication) ? mult_data  : adder_data;
    end
       
endmodule