package fhe_pkg;
    localparam int COEFF_WIDTH = ntt_pkg::COEFF_WIDTH;
    localparam int MAX_DEGREE = ntt_pkg::NUM_COEFFS;
    localparam int CIPHERTEXT_MODULUS = ntt_pkg::MODULUS;
    localparam int LANE_SIZE = 8;
    localparam int COEFF_INDEX_WIDTH  = $clog2(MAX_DEGREE);
    
    typedef logic [COEFF_WIDTH-1:0] coeff_t2;

    typedef coeff_t2 polynomial_t [MAX_DEGREE-1:0];
    typedef coeff_t2 polynomial_slice_t [LANE_SIZE - 1:0];
    
    typedef enum logic {
        Addition       = 1'd0,
        Multiplication = 1'd1
    } fhe_op_e;
endpackage
