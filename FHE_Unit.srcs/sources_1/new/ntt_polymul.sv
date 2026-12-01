`timescale 1ns / 1ps
// ============================================================================
// ntt_polymul: c = a * b  in  Z_Q[x]/(x^N+1), via NTT, one pipelined butterfly.
//
// Interface
//   1. While ready_o: write coefficients with ld_valid_i/ld_poly_i/ld_idx_i/ld_data_i
//      (poly 0 = a, poly 1 = b, values must be < Q). One coefficient per cycle.
//   2. Pulse start_i.
//   3. The product is streamed out in natural order: res_valid_o / res_idx_o /
//      res_data_o (N beats), followed by a done_o pulse.
//
// Memory organisation
//   Two banks (simple dual-port RAM, 1 read + 1 write per cycle each).
//   Element e of polynomial p lives in bank  parity(e) ^ p, address {p, e[9:1]}.
//   The butterfly pair (j, j+t) differs in exactly one address bit -> different
//   parity -> different banks, so u and v are always read (and x and y written)
//   in the same cycle without port conflicts. In the pointwise phase, A[i] and
//   B[i] are also in different banks (the "^ p" term).
//
// Datapath pipeline (cycle numbers from the controller's s0 register):
//   s+1  iss_*   : AGU output                         (ntt_controller)
//   s+2  RA      : bank/addr mapping, RAM + ROM address registers
//   s+4  RD      : registered RAM / ROM read data (2-cycle read), bank swap -> u,v
//   s+16 BF      : butterfly output (BF_LAT = 12)
//   s+17 WR      : RAM write port registers (write presented; "retire" pulse)
// ============================================================================
import fhe_pkg::*;

module ntt_polymul import ntt_pkg::*; #(
  parameter bit STAGE_BARRIERS = 1'b1      // see ntt_controller
) (
  input  logic            clk_i,
  input  logic            rst_ni,

  // coefficient load interface (valid only while ready_o)
  input  logic            ld_valid_i,
  input  logic            ld_poly_i,
  input  logic [LOGN-1:0] ld_idx_i,
  input  coeff_t          ld_data_i,

  input  logic            start_i,
  output logic            ready_o,

  // result stream
  output logic            res_valid_o,
  output logic [LOGN-1:0] res_idx_o,
  output coeff_t          res_data_o,
  output logic            done_o
);

  // Side-band travelling with every operation
  typedef struct packed {
    op_e             op;
    logic            poly;      // polynomial being written (hazard tracking)
    logic            u_bank;    // bank holding u (x is written back there)
    logic [LOGN-1:0] u_ra;      // RAM address of u / x
    logic [LOGN-1:0] v_ra;      // RAM address of v / y
  } ctx_t;

  // --------------------------------------------------------------------------
  // Controller
  // --------------------------------------------------------------------------
  logic            wr_v_q, wr_poly_q, res_valid_q;   // retirement sources (see WR / RD stages)
  logic            iss_valid, iss_poly, iss_inv;
  op_e             iss_op;
  logic [LOGN-1:0] iss_ua, iss_va, iss_tw;

  ntt_controller #(.STAGE_BARRIERS(STAGE_BARRIERS)) u_ctrl (
    .clk_i         (clk_i),
    .rst_ni        (rst_ni),
    .start_i       (start_i),
    .ready_o       (ready_o),
    .done_o        (done_o),
    .iss_valid_o   (iss_valid),
    .iss_op_o      (iss_op),
    .iss_poly_o    (iss_poly),
    .iss_ua_o      (iss_ua),
    .iss_va_o      (iss_va),
    .iss_tw_o      (iss_tw),
    .iss_inv_o     (iss_inv),
    .retire_wr_valid_i(wr_v_q),
    .retire_wr_poly_i (wr_poly_q),
    .retire_rd_valid_i(res_valid_q)
  );

  // --------------------------------------------------------------------------
  // Stage RA: element index -> (bank, RAM address); drive RAM / ROM read ports
  // --------------------------------------------------------------------------
  logic            poly_u, poly_v, u_bank_c;
  logic [LOGN-1:0] u_ra_c, v_ra_c;

  always_comb begin
    // Pointwise reads A[i] (poly 0) and B[i] (poly 1); everything else uses one poly.
    poly_u   = (iss_op == OP_PW) ? 1'b0 : iss_poly;
    poly_v   = (iss_op == OP_PW) ? 1'b1 : iss_poly;
    u_bank_c = (^iss_ua) ^ poly_u;
    u_ra_c   = {poly_u, iss_ua[LOGN-1:1]};
    v_ra_c   = {poly_v, iss_va[LOGN-1:1]};
  end

  logic [LOGN-1:0] rd_addr_q [2];
  logic [LOGN:0]   rom_addr_q;
  ctx_t            ctx_pipe [RAM_RD_LAT+1];
  logic [RAM_RD_LAT:0] vld_pipe;

  always_ff @(posedge clk_i) begin
    rd_addr_q[0] <= (u_bank_c == 1'b0) ? u_ra_c : v_ra_c;
    rd_addr_q[1] <= (u_bank_c == 1'b1) ? u_ra_c : v_ra_c;
    rom_addr_q   <= {iss_inv, iss_tw};
    ctx_pipe[0]  <= '{op: iss_op, poly: iss_poly, u_bank: u_bank_c, u_ra: u_ra_c, v_ra: v_ra_c};
    for (int i = 1; i <= RAM_RD_LAT; i++) ctx_pipe[i] <= ctx_pipe[i-1];
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) vld_pipe <= '0;
    else         vld_pipe <= {vld_pipe[RAM_RD_LAT-1:0], iss_valid};
  end

  // --------------------------------------------------------------------------
  // Memories
  // --------------------------------------------------------------------------
  logic            wr_we_q   [2];
  logic [LOGN-1:0] wr_addr_q [2];
  coeff_t          wr_data_q [2];
  coeff_t          rd_data   [2];
  coeff_t          tw_data;

  for (genvar b = 0; b < 2; b++) begin : g_bank
    ntt_coeff_ram #(.DEPTH(N)) u_ram (
      .clk_i  (clk_i),
      .we_i   (wr_we_q[b]),
      .waddr_i(wr_addr_q[b]),
      .wdata_i(wr_data_q[b]),
      .raddr_i(rd_addr_q[b]),
      .rdata_o(rd_data[b])
    );
  end

  ntt_twiddle_rom u_rom (.clk_i(clk_i), .addr_i(rom_addr_q), .data_o(tw_data));

  // --------------------------------------------------------------------------
  // Stage RD: undo the bank swap, feed butterfly / result path
  // --------------------------------------------------------------------------
  ctx_t   ctx_rd;
  logic   vld_rd;
  coeff_t u_sel, v_sel;

  assign ctx_rd = ctx_pipe[RAM_RD_LAT];
  assign vld_rd = vld_pipe[RAM_RD_LAT];
  assign u_sel  = ctx_rd.u_bank ? rd_data[1] : rd_data[0];
  assign v_sel  = ctx_rd.u_bank ? rd_data[0] : rd_data[1];

  logic   bf_valid;
  coeff_t bf_x, bf_y;
  ctx_t   bf_ctx;

  ntt_butterfly #(.CTX_W($bits(ctx_t))) u_bf (
    .clk_i  (clk_i),
    .rst_ni (rst_ni),
    .valid_i(vld_rd && (ctx_rd.op != OP_RD)),
    .op_i   (ctx_rd.op),
    .u_i    (u_sel),
    .v_i    (v_sel),
    .w_i    (tw_data),
    .ctx_i  (ctx_rd),
    .valid_o(bf_valid),
    .x_o    (bf_x),
    .y_o    (bf_y),
    .ctx_o  (bf_ctx)
  );

  // Result read-out path (OP_RD bypasses the butterfly)
  coeff_t          res_data_q;
  logic [LOGN-1:0] res_idx_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) res_valid_q <= 1'b0;
    else         res_valid_q <= vld_rd && (ctx_rd.op == OP_RD);
    res_data_q <= u_sel;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni || start_i)  res_idx_q <= '0;
    else if (res_valid_q)    res_idx_q <= res_idx_q + 1'b1;
  end

  assign res_valid_o = res_valid_q;
  assign res_data_o  = res_data_q;
  assign res_idx_o   = res_idx_q;

  // --------------------------------------------------------------------------
  // Stage WR: butterfly outputs / load port -> RAM write-port registers
  // --------------------------------------------------------------------------
  // Load path: one input register, then bank decode
  logic            ld_valid_q, ld_poly_q;
  logic [LOGN-1:0] ld_idx_q;
  coeff_t          ld_data_q;

  always_ff @(posedge clk_i) begin
    if (!rst_ni) ld_valid_q <= 1'b0;
    else         ld_valid_q <= ld_valid_i;
    ld_poly_q <= ld_poly_i;
    ld_idx_q  <= ld_idx_i;
    ld_data_q <= ld_data_i;
  end

  logic            ld_bank_c, bf_wr2;
  logic [LOGN-1:0] ld_ra_c;
  assign ld_bank_c = (^ld_idx_q) ^ ld_poly_q;
  assign ld_ra_c   = {ld_poly_q, ld_idx_q[LOGN-1:1]};
  assign bf_wr2    = (bf_ctx.op != OP_PW);          // PW writes x only

  always_ff @(posedge clk_i) begin
    for (int b = 0; b < 2; b++) begin
      logic x_here, y_here;
      x_here = (bf_ctx.u_bank == 1'(b));
      y_here = !x_here && bf_wr2;
      wr_we_q[b]   <= (ld_valid_q && (ld_bank_c == 1'(b)))
                   || (bf_valid && (x_here || y_here));
      wr_addr_q[b] <= ld_valid_q ? ld_ra_c : (x_here ? bf_ctx.u_ra : bf_ctx.v_ra);
      wr_data_q[b] <= ld_valid_q ? ld_data_q : (x_here ? bf_x : bf_y);
    end
    wr_poly_q <= bf_ctx.poly;
  end

  always_ff @(posedge clk_i) begin
    if (!rst_ni) wr_v_q <= 1'b0;
    else         wr_v_q <= bf_valid;
  end

  // Retirement (wr_v_q / wr_poly_q: write presented to RAM; res_valid_q: result
  // left the unit) is fed back to the controller's in-flight counters.

endmodule
