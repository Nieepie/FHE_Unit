import fhe_pkg::*;
import ntt_pkg::*;

module NttAGU (
  input  logic clk_i, rst_ni, start_i, inverse_i,
  output logic [LOGN-1:0] addr_u_o, addr_v_o,   // j, j+t
  output logic [LOGN-1:0] tw_idx_o,
  output logic            bf_valid_o, done_o
);
  logic [LOGN:0]   m_q, t_q;            // stage state
  logic [LOGN-1:0] i_q, off_q;          // group / offset counters
  enum logic [1:0] {IDLE, RUN, DONE} st_q;

  wire [LOGN-1:0] j = (i_q * 2 * t_q[LOGN-1:0]) + off_q;

  assign addr_u_o   = j;
  assign addr_v_o   = j + t_q[LOGN-1:0];
  assign tw_idx_o   = inverse_i ? (m_q[LOGN:1] + i_q)    // h + i, with h = m/2
                                : (m_q + i_q);
  assign bf_valid_o = (st_q == RUN);
  assign done_o     = (st_q == DONE);

  always_ff @(posedge clk_i) begin
    if (!rst_ni) st_q <= IDLE;
    else case (st_q)
      IDLE: if (start_i) begin
              st_q  <= RUN;
              i_q   <= '0; off_q <= '0;
              m_q   <= inverse_i ? N       : 1;
              t_q   <= inverse_i ? 1       : N/2;
            end
      RUN: begin
        if (off_q == t_q - 1) begin
          off_q <= '0;
          // group counter: number of groups = m (fwd) or m/2 (inv)
          if (i_q == (inverse_i ? (m_q>>1) - 1 : m_q - 1)) begin
            i_q <= '0;
            // next stage
            if (!inverse_i) begin
              if (m_q == N/2) st_q <= DONE;
              m_q <= m_q << 1;  t_q <= t_q >> 1;
            end else begin
              if (m_q == 2)   st_q <= DONE;
              m_q <= m_q >> 1;  t_q <= t_q << 1;
            end
          end else i_q <= i_q + 1;
        end else off_q <= off_q + 1;
      end
      DONE: st_q <= IDLE;
    endcase
  end
endmodule