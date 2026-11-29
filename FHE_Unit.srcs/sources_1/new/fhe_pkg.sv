package fhe_pkg;
    localparam int COEFF_WIDTH = 32;
    localparam int MAX_DEGREE = 1024;
    localparam int CIPHERTEXT_MODULUS = 12289;
    localparam int LANE_SIZE = 16;

    typedef logic [COEFF_WIDTH-1:0] coeff_t;
    typedef coeff_t polynomial_t [MAX_DEGREE-1:0];
    typedef coeff_t polynomial_slice_t [LANE_SIZE - 1:0];
endpackage
