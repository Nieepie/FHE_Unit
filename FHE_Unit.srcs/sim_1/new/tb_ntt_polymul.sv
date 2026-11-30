`timescale 1ns / 1ps
// ============================================================================
// Self-checking testbench for ntt_polymul.
//
//   Part 1  ntt_modmul alone: boundary values + random, checks result AND latency.
//   Part 2  Full multiplier vs. an independent O(N^2) schoolbook negacyclic
//           reference (no NTT, so it cannot share a bug with the DUT):
//             - zero * random              -> 0
//             - 1 * random                 -> random
//             - x * x^(N-1)                -> -1  (wrap-around sign flip)
//             - (Q-1) * (Q-1) everywhere   -> worst-case magnitudes
//             - NUM_RANDOM random pairs, run back to back (no reset in between)
//   Also checks: results arrive in order, exactly N beats, done_o after them,
//   a timeout watchdog, and reports the measured latency at 250 MHz.
// ============================================================================
module tb_ntt_polymul;
  import ntt_pkg::*;

  localparam time CLK_PERIOD = 4ns;          // 250 MHz target
  localparam int  NUM_RANDOM = 6;
  localparam int  MM_RANDOM  = 400_000;
  localparam int  TIMEOUT    = 40_000;       // cycles per multiplication
  parameter  bit  STAGE_BARRIERS = 1'b1;     // run both settings: -GSTAGE_BARRIERS=0/1

  // --------------------------------------------------------------------------
  // Clock / reset / DUT
  // --------------------------------------------------------------------------
  logic clk_i = 1'b0;
  logic rst_ni;
  initial forever #(CLK_PERIOD/2) clk_i = ~clk_i;

  logic            ld_valid, ld_poly, start, ready, done, res_valid;
  logic [LOGN-1:0] ld_idx, res_idx;
  coeff_t          ld_data, res_data;

  ntt_polymul #(.STAGE_BARRIERS(STAGE_BARRIERS)) dut (
    .clk_i      (clk_i),
    .rst_ni     (rst_ni),
    .ld_valid_i (ld_valid),
    .ld_poly_i  (ld_poly),
    .ld_idx_i   (ld_idx),
    .ld_data_i  (ld_data),
    .start_i    (start),
    .ready_o    (ready),
    .res_valid_o(res_valid),
    .res_idx_o  (res_idx),
    .res_data_o (res_data),
    .done_o     (done)
  );

  // Stand-alone modular multiplier for part 1
  coeff_t mm_a, mm_b, mm_r;
  ntt_modmul u_mm (.clk_i(clk_i), .a_i(mm_a), .b_i(mm_b), .r_o(mm_r));

  int total_errors = 0;

  // --------------------------------------------------------------------------
  // Part 1: modular multiplier
  // --------------------------------------------------------------------------
  task automatic test_modmul();
    coeff_t exp_all [];
    int     errors = 0;
    coeff_t a, b;
    // directed operands: all b against a handful of nasty a values, then random
    coeff_t special [6] = '{0, 1, 2, coeff_t'(Q-1), coeff_t'(Q-2), coeff_t'(Q/2)};
    int     total = 6 * Q + MM_RANDOM;

    exp_all = new[total];
    $display("[modmul] checking %0d products, latency %0d ...", total, MODMUL_LAT);
    // Stimulus is driven on the falling edge: an input driven at negedge k is
    // registered at posedge k+1, and the output register updates at posedge
    // k+MODMUL_LAT, so it is visible at negedge k+MODMUL_LAT.
    for (int m = 0; m < total + MODMUL_LAT; m++) begin
      @(negedge clk_i);
      if (m >= MODMUL_LAT) begin
        if (mm_r !== exp_all[m - MODMUL_LAT]) begin
          if (errors < 10)
            $error("[modmul] product #%0d: got %0d expected %0d",
                   m - MODMUL_LAT, mm_r, exp_all[m - MODMUL_LAT]);
          errors++;
        end
      end
      if (m < total) begin
        if (m < 6 * Q) begin
          a = special[m / Q];
          b = coeff_t'(m % Q);
        end else begin
          a = coeff_t'($urandom_range(Q-1, 0));
          b = coeff_t'($urandom_range(Q-1, 0));
        end
        mm_a = a;
        mm_b = b;
        exp_all[m] = coeff_t'((int'(a) * int'(b)) % Q);
      end
    end
    if (errors == 0) $display("[modmul] PASS (%0d products)", total);
    else             $display("[modmul] FAIL (%0d errors)", errors);
    total_errors += errors;
  endtask

  // --------------------------------------------------------------------------
  // Part 2: full multiplier
  // --------------------------------------------------------------------------
  coeff_t poly_a [N];
  coeff_t poly_b [N];
  coeff_t expected [N];
  coeff_t got [N];
  int     res_cnt;
  int     order_errors;

  // Independent reference: schoolbook negacyclic convolution
  task automatic golden();
    int acc [N];
    int p, k;
    for (int i = 0; i < N; i++) acc[i] = 0;
    for (int i = 0; i < N; i++) begin
      for (int j = 0; j < N; j++) begin
        p = (int'(poly_a[i]) * int'(poly_b[j])) % Q;
        k = i + j;
        if (k < N) acc[k]     = (acc[k]     + p)     % Q;
        else       acc[k - N] = (acc[k - N] + Q - p) % Q;
      end
    end
    for (int i = 0; i < N; i++) expected[i] = coeff_t'(acc[i]);
  endtask

  // Result collector: samples on the falling edge (outputs are stable there)
  always @(negedge clk_i) begin
    if (res_valid) begin
      if (int'(res_idx) != res_cnt) order_errors++;
      got[res_idx] = res_data;
      res_cnt++;
    end
  end

  task automatic load_polys();
    for (int p = 0; p < 2; p++) begin
      for (int i = 0; i < N; i++) begin
        @(negedge clk_i);
        ld_valid = 1'b1;
        ld_poly  = 1'(p);
        ld_idx   = LOGN'(i);
        ld_data  = (p == 0) ? poly_a[i] : poly_b[i];
      end
    end
    @(negedge clk_i);
    ld_valid = 1'b0;
  endtask

  task automatic run_test(input string name);
    int cycles = 0;
    int errors = 0;
    golden();
    while (!ready) @(negedge clk_i);
    load_polys();
    res_cnt      = 0;
    order_errors = 0;
    for (int i = 0; i < N; i++) got[i] = 'x;

    @(negedge clk_i); start = 1'b1;
    @(negedge clk_i); start = 1'b0;
    while (!done && cycles < TIMEOUT) begin
      @(negedge clk_i);
      cycles++;
    end

    if (!done) begin
      $display("[%s] FAIL: timeout after %0d cycles (res_cnt=%0d)", name, cycles, res_cnt);
      errors++;
    end else begin
      if (res_cnt != N) begin
        $display("[%s] FAIL: got %0d result beats, expected %0d", name, res_cnt, N);
        errors++;
      end
      if (order_errors != 0) begin
        $display("[%s] FAIL: %0d out-of-order result beats", name, order_errors);
        errors++;
      end
      for (int i = 0; i < N; i++) begin
        if (got[i] !== expected[i]) begin
          if (errors < 10)
            $display("[%s] MISMATCH c[%0d]: got %0d expected %0d", name, i, got[i], expected[i]);
          errors++;
        end
      end
    end

    if (errors == 0)
      $display("[%s] PASS   (%0d cycles = %0.1f us @ 250 MHz)", name, cycles, cycles * 0.004);
    else
      $display("[%s] FAIL   (%0d errors)", name, errors);
    total_errors += errors;
  endtask

  task automatic fill_random();
    for (int i = 0; i < N; i++) begin
      poly_a[i] = coeff_t'($urandom_range(Q-1, 0));
      poly_b[i] = coeff_t'($urandom_range(Q-1, 0));
    end
  endtask

  // Global watchdog: a stuck handshake must fail the run, never hang it
  initial begin
    #(CLK_PERIOD * 2_000_000);
    $fatal(1, "GLOBAL TIMEOUT");
  end

  // --------------------------------------------------------------------------
  // Main sequence
  // --------------------------------------------------------------------------
  initial begin
    rst_ni = 1'b0; start = 1'b0; ld_valid = 1'b0; ld_poly = 1'b0;
    ld_idx = '0; ld_data = '0; mm_a = '0; mm_b = '0;
    repeat (5) @(negedge clk_i);
    rst_ni = 1'b1;
    repeat (2) @(negedge clk_i);

    $display("STAGE_BARRIERS = %0d", STAGE_BARRIERS);
    test_modmul();

    // zero * random
    fill_random();
    for (int i = 0; i < N; i++) poly_a[i] = '0;
    run_test("zero * random");

    // 1 * random
    fill_random();
    for (int i = 0; i < N; i++) poly_a[i] = '0;
    poly_a[0] = coeff_t'(1);
    run_test("one * random");

    // x * x^(N-1) = x^N = -1
    for (int i = 0; i < N; i++) begin poly_a[i] = '0; poly_b[i] = '0; end
    poly_a[1]   = coeff_t'(1);
    poly_b[N-1] = coeff_t'(1);
    run_test("x * x^(N-1) = -1");

    // all coefficients Q-1
    for (int i = 0; i < N; i++) begin
      poly_a[i] = coeff_t'(Q-1);
      poly_b[i] = coeff_t'(Q-1);
    end
    run_test("all Q-1");

    // random, back to back
    for (int r = 0; r < NUM_RANDOM; r++) begin
      fill_random();
      run_test($sformatf("random #%0d", r));
    end

    $display("------------------------------------------------------------");
    if (total_errors == 0) $display("ALL TESTS PASSED");
    else                   $fatal(1, "TESTS FAILED: %0d errors", total_errors);
    $finish;
  end

endmodule
