package ntt_pkg;
  localparam int N        = 1024;
  localparam int LOGN     = 10;
  localparam int Q        = 12289;
  localparam int COEFF_W  = 32;
  typedef logic [COEFF_W-1:0] coeff_t;
endpackage