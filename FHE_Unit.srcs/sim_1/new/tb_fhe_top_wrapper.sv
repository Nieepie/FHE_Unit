`timescale 1ns / 1ps
// ============================================================================
// Self-checking testbench for FHE_top_wrapper (addition + NTT multiplication).
//
// Structure
//   * A scoreboard / protocol monitor runs on every falling clock edge and only looks at
//     the pins of the DUT. It models the documented handshake:
//        a start is accepted  <=>  start_i && ready_o && optype_i is supported
//     At acceptance it computes the golden result from the inputs at that moment
//     (coefficient-wise (a+b) mod Q, or an independent O(N^2) schoolbook negacyclic
//     product - no NTT, so it cannot share a bug with the DUT) and then checks:
//        - exactly N result beats, indices 0..N-1 in order, no gaps between beats
//        - every coefficient against the golden result
//        - done_o is a single pulse after the last beat, never together with a beat
//        - ready_o is low while busy and high again together with done_o
//        - no result_valid_o / done_o while idle, ready_o stays high while idle
//        - a timeout per operation
//   * The stimulus side is free to change control and inputs as it likes. It drives
//     1 ns after the rising edge, the monitor samples on the falling edge: no races.
//
// Stimulus
//   1. noise while idle                      (optype/inputs wiggle, no start -> nothing happens)
//   2. directed additions                    (zero, wrap-around, all Q-1, mixed)
//   3. directed multiplications              (x * x^(N-1) = -1, 1 * b, (Q-1)^2, random)
//   4. alternating add/mul back to back      (start in the very cycle done_o is high,
//                                             new inputs and a different optype every time)
//   5. control changes while busy            (optype_i randomised and start_i pulsed
//                                             while the operation runs: must be ignored)
//   6. unsupported optype codes              (start ignored, unit stays ready, still usable)
//   7. reset in the middle of operations     (adder stream, multiplier load / compute / read-out)
//   8. random sequences                      (random op, random input style, random idle gaps)
// ============================================================================
module tb_fhe_top_wrapper;
  import fhe_pkg::*;

  localparam time CLK_PERIOD          = 4ns;      // 250 MHz target
  localparam time DRIVE_DELAY         = 1ns;      // stimulus changes 1 ns after the rising edge
  localparam int  ADD_TIMEOUT_CYCLES  = 5_000;
  localparam int  MULT_TIMEOUT_CYCLES = 60_000;
  localparam int  NUM_RANDOM_OPS      = 16;
  localparam int  MAX_PRINTED_ERRORS  = 20;

  // --------------------------------------------------------------------------
  // Clock and DUT
  // --------------------------------------------------------------------------
  logic clk_i  = 1'b0;
  logic rst_ni = 1'b0;
  initial forever #(CLK_PERIOD/2) clk_i = ~clk_i;

  logic                         start = 1'b0;
  logic [2:0]                   optype = '0;
  polynomial_t                  poly1, poly2;
  logic                         ready, result_valid, done;
  logic [COEFF_INDEX_WIDTH-1:0] result_index;
  coeff_t2                       result_data;

  FHE_top_wrapper u_dut (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .start_i       (start),
    .optype_i      (optype),
    .poly1_i       (poly1),
    .poly2_i       (poly2),
    .ready_o       (ready),
    .result_valid_o(result_valid),
    .result_index_o(result_index),
    .result_data_o (result_data),
    .done_o        (done)
  );

  // --------------------------------------------------------------------------
  // Scoreboard / protocol monitor
  // --------------------------------------------------------------------------
  string       test_name = "";          // name of the test the stimulus is currently in
  string       active_test_name = "";    // name captured when the active operation was accepted
  int          total_error_count = 0;
  int          printed_error_count = 0;

  bit          op_active = 1'b0;
  logic [2:0]  active_op;
  int          op_age, beat_count, first_beat_age, errors_at_accept;
  coeff_t2      expected [MAX_DEGREE];
  coeff_t2      received [MAX_DEGREE];

  int          ops_accepted = 0, ops_completed = 0, ops_aborted = 0;
  int          add_checked = 0, mult_checked = 0;
  int          min_add_latency = 1 << 30, max_add_latency = 0;
  int          min_mult_latency = 1 << 30, max_mult_latency = 0;

  function automatic string op_name(input logic [2:0] op);
    return (op == Addition) ? "ADD" : "MUL";
  endfunction

  task automatic report_error(input string message);
    total_error_count++;
    if (printed_error_count < MAX_PRINTED_ERRORS) begin
      $display("  [%s] ERROR (t=%0t): %s", op_active ? active_test_name : test_name, $time, message);
    end
    printed_error_count++;
  endtask

  // Golden models (evaluated on the inputs present when the start is accepted)
  task automatic compute_expected(input logic [2:0] op);
    longint accumulator [MAX_DEGREE];
    int target_idx;
    longint partial_product;

    if (op == Addition) begin
      for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
        expected[coeff_idx] = coeff_t2'((int'(poly1[coeff_idx]) + int'(poly2[coeff_idx]))
                                       % CIPHERTEXT_MODULUS);
      end
    end else begin
      for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) accumulator[coeff_idx] = 0;
      for (int idx_a = 0; idx_a < MAX_DEGREE; idx_a++) begin
        for (int idx_b = 0; idx_b < MAX_DEGREE; idx_b++) begin
          partial_product = (longint'(poly1[idx_a]) * longint'(poly2[idx_b])) % CIPHERTEXT_MODULUS;
          target_idx      = idx_a + idx_b;
          if (target_idx < MAX_DEGREE) begin
            accumulator[target_idx] = (accumulator[target_idx] + partial_product)
                                      % CIPHERTEXT_MODULUS;
          end else begin
            accumulator[target_idx - MAX_DEGREE] =
                (accumulator[target_idx - MAX_DEGREE] + CIPHERTEXT_MODULUS - partial_product)
                % CIPHERTEXT_MODULUS;
          end
        end
      end
      for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
        expected[coeff_idx] = coeff_t2'(accumulator[coeff_idx]);
      end
    end
  endtask

  // Called in the sample where done_o is high for the active operation
  task automatic finish_op();
    int mismatch_count = 0;
    if (beat_count != MAX_DEGREE) begin
      report_error($sformatf("%s: %0d result beats before done_o, expected %0d",
                             op_name(active_op), beat_count, MAX_DEGREE));
    end else begin
      for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
        if (received[coeff_idx] !== expected[coeff_idx]) begin
          if (mismatch_count < 5) begin
            report_error($sformatf("%s: coefficient %0d is %0d, expected %0d",
                                   op_name(active_op), coeff_idx, received[coeff_idx],
                                   expected[coeff_idx]));
          end
          mismatch_count++;
        end
      end
      if (mismatch_count > 0) begin
        report_error($sformatf("%s: %0d coefficient mismatches in total",
                               op_name(active_op), mismatch_count));
      end
    end
    ops_completed++;
    if (active_op == Addition) begin
      add_checked++;
      if (op_age < min_add_latency) min_add_latency = op_age;
      if (op_age > max_add_latency) max_add_latency = op_age;
    end else begin
      mult_checked++;
      if (op_age < min_mult_latency) min_mult_latency = op_age;
      if (op_age > max_mult_latency) max_mult_latency = op_age;
    end
    if (total_error_count == errors_at_accept) begin
      $display("  [%s] %s PASS  (first beat %0d, done %0d cycles after start)",
               active_test_name, op_name(active_op), first_beat_age, op_age);
    end else begin
      $display("  [%s] %s FAIL", active_test_name, op_name(active_op));
    end
    op_active = 1'b0;
  endtask

  always @(negedge clk_i) begin : monitor
    if (!rst_ni) begin
      // Reset: whatever was running is abandoned; outputs are not judged in reset
      if (op_active) ops_aborted++;
      op_active  = 1'b0;
      beat_count = 0;
    end else begin
      if (op_active) begin
        op_age++;
        if (result_valid) begin
          if (done) report_error("done_o together with a result beat");
          if (int'(result_index) != beat_count) begin
            report_error($sformatf("result_index_o is %0d, expected %0d", result_index, beat_count));
          end
          received[result_index] = result_data;
          if (beat_count == 0) first_beat_age = op_age;
          beat_count++;
          if (beat_count > MAX_DEGREE) report_error("more than N result beats");
        end else if (beat_count > 0 && beat_count < MAX_DEGREE && !done) begin
          report_error($sformatf("gap in the result stream after beat %0d", beat_count));
        end
        if (ready && !done) report_error("ready_o high while busy");
        if (done && !ready) report_error("ready_o not high together with done_o");
        if (done) begin
          finish_op();
        end else if (op_age > ((active_op == Addition) ? ADD_TIMEOUT_CYCLES
                                                      : MULT_TIMEOUT_CYCLES)) begin
          report_error("timeout: no done_o");
          ops_aborted++;
          op_active = 1'b0;
        end
      end else begin
        if (result_valid) report_error("result_valid_o while idle");
        if (done)         report_error("done_o while idle");
        if (!ready)       report_error("ready_o low while idle");
      end
      // Start acceptance: exactly the documented rule
      if (!op_active && start && ready && (optype == Addition || optype == Multiplication)) begin
        op_active        = 1'b1;
        active_op        = optype;
        active_test_name = test_name;
        op_age           = 0;
        beat_count       = 0;
        first_beat_age   = -1;
        errors_at_accept = total_error_count;
        ops_accepted++;
        compute_expected(optype);
        for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) received[coeff_idx] = 'x;
      end
    end
  end

  // --------------------------------------------------------------------------
  // Stimulus helpers (all run in the "drive slot" 1 ns after a rising edge)
  // --------------------------------------------------------------------------
  task automatic tick();
    @(posedge clk_i);
    #(DRIVE_DELAY);
  endtask

  task automatic tick_n(input int cycles);
    repeat (cycles) tick();
  endtask

  task automatic do_reset(input int cycles);
    rst_ni = 1'b0;
    tick_n(cycles);
    rst_ni = 1'b1;
  endtask

  task automatic wait_ready();
    int guard = 0;
    while (!ready) begin
      tick();
      guard++;
      if (guard > MULT_TIMEOUT_CYCLES) begin
        report_error("ready_o never came back");
        return;
      end
    end
  endtask

  // start_i is high for exactly the current cycle
  task automatic pulse_start(input logic [2:0] op);
    optype = op;
    start  = 1'b1;
    tick();
    start  = 1'b0;
  endtask

  // Returns in the slot in which done_o is visible. The caller may start the next
  // operation in that very cycle.
  task automatic wait_done(input int timeout_cycles);
    int cycles = 0;
    while (!done) begin
      tick();
      cycles++;
      if (cycles > timeout_cycles) begin
        report_error("driver timeout waiting for done_o");
        return;
      end
    end
  endtask

  task automatic run_op(input logic [2:0] op);
    wait_ready();
    pulse_start(op);
    wait_done((op == Addition) ? ADD_TIMEOUT_CYCLES : MULT_TIMEOUT_CYCLES);
  endtask

  // Like run_op, but the control inputs are hammered while the operation runs.
  task automatic run_op_noisy(input logic [2:0] op);
    int cycles = 0;
    int timeout_cycles = (op == Addition) ? ADD_TIMEOUT_CYCLES : MULT_TIMEOUT_CYCLES;
    wait_ready();
    pulse_start(op);
    while (!done) begin
      // random optype every cycle; random start pulses, but only while the DUT is busy
      // (a start in the done cycle would legitimately launch the next operation)
      optype = 3'($urandom);
      start  = ready ? 1'b0 : 1'($urandom_range(1, 0));
      tick();
      cycles++;
      if (cycles > timeout_cycles) begin
        report_error("driver timeout waiting for done_o (noisy)");
        break;
      end
    end
    start = 1'b0;
  endtask

  // ---- input polynomial generators -------------------------------------------
  task automatic set_poly(input int which, input int coeff_idx, input coeff_t2 value);
    if (which == 0) poly1[coeff_idx] = value;
    else            poly2[coeff_idx] = value;
  endtask

  task automatic fill_const(input int which, input int value);
    for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
      set_poly(which, coeff_idx, coeff_t2'(value));
    end
  endtask

  // style: 0 uniform, 1 small values, 2 close to Q, 3 sparse
  task automatic fill_random(input int which, input int style);
    for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
      case (style)
        1:       set_poly(which, coeff_idx, coeff_t2'($urandom_range(3, 0)));
        2:       set_poly(which, coeff_idx, coeff_t2'(CIPHERTEXT_MODULUS - 1 - $urandom_range(3, 0)));
        3:       set_poly(which, coeff_idx, ($urandom_range(15, 0) == 0)
                                            ? coeff_t2'($urandom_range(CIPHERTEXT_MODULUS-1, 0))
                                            : coeff_t2'(0));
        default: set_poly(which, coeff_idx, coeff_t2'($urandom_range(CIPHERTEXT_MODULUS-1, 0)));
      endcase
    end
  endtask

  task automatic fill_random_both();
    fill_random(0, $urandom_range(3, 0));
    fill_random(1, $urandom_range(3, 0));
  endtask

  // Reset at a chosen point of an operation, stay idle for idle_cycles (the monitor flags any
  // stray output of a half-reset unit: a leftover load or compute would need up to ~20k cycles
  // to show up), then prove the unit still works.
  task automatic reset_during(input logic [2:0] op, input int delay_cycles,
                              input int idle_cycles);
    test_name = $sformatf("reset %s after %0d cycles", op_name(op), delay_cycles);
    fill_random_both();
    wait_ready();
    pulse_start(op);
    tick_n(delay_cycles);
    do_reset(3);
    tick_n(idle_cycles);
    fill_random_both();
    run_op(op);
  endtask

  // --------------------------------------------------------------------------
  // Main sequence
  // --------------------------------------------------------------------------
  logic [2:0] random_op;
  int         random_gap;

  initial begin
    poly1 = '{default: '0};
    poly2 = '{default: '0};
    rst_ni = 1'b0;
    tick_n(5);
    rst_ni = 1'b1;
    tick_n(3);

    // ---- 1. noise while idle ------------------------------------------------
    test_name = "idle noise";
    for (int cycle = 0; cycle < 300; cycle++) begin
      optype = 3'($urandom);
      if (cycle % 25 == 0) fill_random_both();
      tick();
    end
    $display("  [%s] done: no output, no state change expected", test_name);

    // ---- 2. directed additions ----------------------------------------------
    test_name = "add: 0 + 0";
    fill_const(0, 0); fill_const(1, 0);
    run_op(Addition);

    test_name = "add: (Q-1) + 1 wraps to 0";
    fill_const(0, CIPHERTEXT_MODULUS - 1); fill_const(1, 1);
    run_op(Addition);

    test_name = "add: (Q-1) + (Q-1)";
    fill_const(0, CIPHERTEXT_MODULUS - 1); fill_const(1, CIPHERTEXT_MODULUS - 1);
    run_op(Addition);

    test_name = "add: mixed ramps";
    for (int coeff_idx = 0; coeff_idx < MAX_DEGREE; coeff_idx++) begin
      poly1[coeff_idx] = coeff_t2'(coeff_idx % CIPHERTEXT_MODULUS);
      poly2[coeff_idx] = coeff_t2'((3 * coeff_idx + 5) % CIPHERTEXT_MODULUS);
    end
    run_op(Addition);

    test_name = "add: random";
    fill_random(0, 0); fill_random(1, 0);
    run_op(Addition);

    // ---- 3. directed multiplications ----------------------------------------
    test_name = "mul: x * x^(N-1) = -1";
    fill_const(0, 0); fill_const(1, 0);
    poly1[1] = coeff_t2'(1);
    poly2[MAX_DEGREE-1] = coeff_t2'(1);
    run_op(Multiplication);

    test_name = "mul: 1 * random";
    fill_const(0, 0); poly1[0] = coeff_t2'(1);
    fill_random(1, 0);
    run_op(Multiplication);

    test_name = "mul: (Q-1) * (Q-1) everywhere";
    fill_const(0, CIPHERTEXT_MODULUS - 1); fill_const(1, CIPHERTEXT_MODULUS - 1);
    run_op(Multiplication);

    test_name = "mul: random";
    fill_random(0, 0); fill_random(1, 0);
    run_op(Multiplication);

    // ---- 4. alternating operations, back to back ----------------------------
    // Each next operation starts in the very cycle done_o of the previous one is high,
    // with new inputs and a different optype_i.
    begin
      automatic logic [2:0] sequence_ops [8] = '{Addition, Multiplication, Multiplication, Addition,
                                       Addition, Multiplication, Addition, Multiplication};
      for (int step = 0; step < 8; step++) begin
        test_name = $sformatf("back-to-back #%0d (%s)", step, op_name(sequence_ops[step]));
        fill_random_both();
        run_op(sequence_ops[step]);          // no tick between consecutive calls
      end
    end

    // ---- 5. control changes while busy ----------------------------------------
    test_name = "noisy control during ADD";
    fill_random_both();
    run_op_noisy(Addition);
    tick_n(2);
    test_name = "noisy control during MUL";
    fill_random_both();
    run_op_noisy(Multiplication);
    tick_n(2);
    test_name = "noisy control during ADD (2)";
    fill_random_both();
    run_op_noisy(Addition);

    // ---- 6. unsupported optype codes ------------------------------------------
    test_name = "unsupported optype";
    for (int code = 2; code < 8; code++) begin
      wait_ready();
      optype = 3'(code);
      start  = 1'b1;
      tick_n(3);                              // start held for 3 cycles
      start  = 1'b0;
      tick_n(40);                             // nothing may happen, unit stays ready
    end
    $display("  [%s] done: 6 codes ignored", test_name);
    test_name = "add after unsupported optype";
    fill_random_both();
    run_op(Addition);
    test_name = "mul after unsupported optype";
    fill_random_both();
    run_op(Multiplication);

    // ---- 7. reset in the middle of operations ---------------------------------
    // (delay = cycles after start until the reset, idle = quiet cycles before the next operation)
    reset_during(Addition,       100,    50);   // inside the add stream
    reset_during(Addition,      1000,    50);   // right before the last coefficients
    reset_during(Multiplication, 300,     6);   // while loading, restart right away
    reset_during(Multiplication, 300,  2300);   // restart while a stray load would still be running
    reset_during(Multiplication, 300, 21000);   // long idle: a stray compute would have finished
    reset_during(Multiplication, 2300,   50);   // loader just finished, NTT starts
    reset_during(Multiplication, 9000, 3000);   // forward NTT, restart while a stray one would be busy
    reset_during(Multiplication, 9000, 21000);  // forward NTT, long idle
    reset_during(Multiplication, 16000,  50);   // inverse NTT
    reset_during(Multiplication, 19500,  50);   // read-out / end

    // ---- 8. random sequences ----------------------------------------------------
    for (int step = 0; step < NUM_RANDOM_OPS; step++) begin
      random_op  = ($urandom_range(2, 0) == 0) ? Multiplication : Addition;
      random_gap = $urandom_range(40, 0);
      test_name  = $sformatf("random #%0d (%s, gap %0d)", step, op_name(random_op), random_gap);
      for (int cycle = 0; cycle < random_gap; cycle++) begin   // idle gap with input/optype noise
        optype = 3'($urandom);
        tick();
      end
      fill_random_both();
      if (random_gap % 2 == 0) tick();        // inputs settle a cycle before start in half the cases
      run_op(random_op);
    end

    tick_n(20);                               // let the monitor see the quiet end

    // ---- summary ---------------------------------------------------------------
    $display("------------------------------------------------------------");
    $display("operations accepted %0d, completed %0d, aborted by reset/timeout %0d",
             ops_accepted, ops_completed, ops_aborted);
    $display("additions checked %0d  (latency start->done: %0d..%0d cycles)",
             add_checked, min_add_latency, max_add_latency);
    $display("multiplications checked %0d  (latency start->done: %0d..%0d cycles = %0.1f us @ 250 MHz)",
             mult_checked, min_mult_latency, max_mult_latency, max_mult_latency * 0.004);
    if (ops_accepted != ops_completed + ops_aborted) begin
      report_error("accepted operations are unaccounted for");
    end
    if (add_checked == 0 || mult_checked == 0) report_error("test did not exercise both operations");
    if (total_error_count == 0) $display("ALL TESTS PASSED");
    else                        $fatal(1, "TESTS FAILED: %0d errors", total_error_count);
    $finish;
  end

  // Global watchdog
  initial begin
    #(CLK_PERIOD * 4_000_000);
    $fatal(1, "GLOBAL TIMEOUT");
  end

endmodule