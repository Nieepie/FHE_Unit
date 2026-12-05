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
// Description: Streaming polynomial adder. Slices of LANE_SIZE coefficients are added in
// parallel by CoeffAdder, registered, and then drained one coefficient per cycle, so the
// result leaves in the same format as the NTT multiplier (ntt_polymul):
//
//   start_i          pulse, accepted only while ready_o
//   result_valid_o   high for MAX_DEGREE consecutive cycles, one coefficient per cycle
//   result_index_o   coefficient index, 0 .. MAX_DEGREE-1 in natural order
//   result_data_o    (poly1_i[index] + poly2_i[index]) mod CIPHERTEXT_MODULUS
//   done_o           one-cycle pulse right after the last coefficient
//
// poly1_i / poly2_i must be held stable from start_i until done_o.
// While one slice drains (LANE_SIZE cycles) the next one is computed, so the stream
// never stalls. Latency from start_i to the first coefficient: 3 cycles; done_o follows the
// last coefficient by one cycle.
// 
// Dependencies: fhe_pkg (LANE_SIZE, coeff_t, polynomial_t, polynomial_slice_t)
// 
// Revision:
// Revision 0.01 - File Created
// Revision 0.02 - Streaming output (valid/index/data/done) + start/ready handshake
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////
import fhe_pkg::*;

typedef logic [COEFF_WIDTH-1:0] coeff_t;

module AdderController #(CIPHERTEXT_MODULUS, WIDTH, MAX_DEGREE)(
    input  logic                          clk_i,
    input  logic                          rst_ni,
    input  logic                          start_i,
    input  polynomial_t                   poly1_i,
    input  polynomial_t                   poly2_i,

    output logic                          ready_o,
    output logic                          result_valid_o,
    output logic [$clog2(MAX_DEGREE)-1:0] result_index_o,
    output coeff_t                        result_data_o,
    output logic                          done_o
    );
    
    localparam MODULUS = CIPHERTEXT_MODULUS;

    localparam int NUM_SLICES         = MAX_DEGREE / LANE_SIZE;
    localparam int LAST_SLICE         = NUM_SLICES - 1;
    localparam int SLICE_CNT_WIDTH    = (NUM_SLICES > 1) ? $clog2(NUM_SLICES) : 1;
    localparam int COEFF_CNT_WIDTH    = $clog2(MAX_DEGREE);

    typedef enum logic [1:0] {
        StIdle,         // waiting for start_i
        StFirstFetch,   // compute and register slice 0
        StStream,       // one coefficient per cycle; next slice is fetched on the last lane
        StFinish        // last coefficient is at the output, raise done_o
    } state_e;

    state_e                       state_d, state_q;
    logic [SLICE_CNT_WIDTH-1:0]   slice_counter_d, slice_counter_q;   // next slice to fetch
    logic [COEFF_CNT_WIDTH-1:0]   coeff_counter_d, coeff_counter_q;   // coefficient being streamed

    logic                         fetch_slice;   // register the slice adder result this cycle
    logic                         stream_beat;   // a result coefficient is emitted this cycle
    int unsigned                  lane_idx;      // position inside the current slice
    logic                         last_lane, last_coeff;

    polynomial_slice_t slice_1, slice_2, slice_sum;
    polynomial_slice_t slice_result_q;           // registered sum of the slice being drained

    CoeffAdder #(.WIDTH(WIDTH), .MODULUS(MODULUS)) poly_slice_adder(
        .poly1_i(slice_1),
        .poly2_i(slice_2),
        .poly_o(slice_sum)
    );

    // Muxing the slices from the input polynomials
    always_comb begin : slice_select
        for (int lane = 0; lane < LANE_SIZE; lane++) begin
            slice_1[lane] = poly1_i[(slice_counter_q * LANE_SIZE) + lane];
            slice_2[lane] = poly2_i[(slice_counter_q * LANE_SIZE) + lane];
        end
    end

    assign lane_idx   = int'(coeff_counter_q) % LANE_SIZE;
    assign last_lane  = (lane_idx == LANE_SIZE - 1);
    assign last_coeff = (coeff_counter_q == COEFF_CNT_WIDTH'(MAX_DEGREE - 1));

    // Sequencer
    always_comb begin : next_state_logic
        state_d         = state_q;
        slice_counter_d = slice_counter_q;
        coeff_counter_d = coeff_counter_q;
        fetch_slice     = 1'b0;
        stream_beat     = 1'b0;
        case (state_q)
            StIdle: begin
                if (start_i) begin
                    slice_counter_d = '0;
                    coeff_counter_d = '0;
                    state_d         = StFirstFetch;
                end
            end
            StFirstFetch: begin
                fetch_slice = 1'b1;
                state_d     = StStream;
            end
            StStream: begin
                stream_beat     = 1'b1;
                coeff_counter_d = coeff_counter_q + 1'b1;
                if (last_lane) fetch_slice = 1'b1;     // overlap: next slice while the last lane leaves
                if (last_coeff) state_d = StFinish;
            end
            StFinish: begin
                state_d = StIdle;
            end
            default: state_d = StIdle;
        endcase
        // Advance the fetch pointer; saturates on the last slice so it never indexes past the end
        if (fetch_slice && (slice_counter_q != SLICE_CNT_WIDTH'(LAST_SLICE))) begin
            slice_counter_d = slice_counter_q + 1'b1;
        end
    end

    always_ff @( posedge clk_i ) begin : state_update
        if (!rst_ni) begin
            state_q         <= StIdle;
            slice_counter_q <= '0;
            coeff_counter_q <= '0;
        end else begin
            state_q         <= state_d;
            slice_counter_q <= slice_counter_d;
            coeff_counter_q <= coeff_counter_d;
        end
    end

    // Register the slice sum (the result polynomial is never stored as a whole)
    always_ff @( posedge clk_i ) begin : slice_result_update
        if (fetch_slice) begin
            slice_result_q <= slice_sum;
        end
    end

    // Output stage: valid / done need a reset, index and data are don't-care while invalid
    always_ff @( posedge clk_i ) begin : output_update
        if (!rst_ni) begin
            result_valid_o <= 1'b0;
            done_o         <= 1'b0;
        end else begin
            result_valid_o <= stream_beat;
            done_o         <= (state_q == StFinish);
        end
        result_index_o <= coeff_counter_q;
        result_data_o  <= slice_result_q[lane_idx];
    end

    assign ready_o = (state_q == StIdle);
    
endmodule