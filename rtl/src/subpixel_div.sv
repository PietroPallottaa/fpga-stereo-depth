// =============================================================================
//  subpixel_div.sv  (report sez. 6.11, "subpixel_div")
//
//  Offset sub-pixel in unita' di 1/8 di pixel, senza divisore iterativo:
//      D     = 2*(2*best - prev - next)     (> 0 quando prev, next validi)
//      slope = next - prev
//      n     = 16*slope + D,   m = 2*D
//      q     = floor(n / m) saturato a [-4, 4]
//            = -4 + count(n >= k*m, k = -3..4)
//  (equivale a np.floor_divide seguito dal clip del modello golden).
//
//  Latenza 2 clock, un ingresso per clock.
//    S1: D, slope, n, m e i multipli k*m (shift e una somma)
//    S2: 8 comparatori in parallelo, conteggio -> q
//  Se D <= 0 (ingresso non ammesso) l'uscita e' q = 0 e d_bad = 1.
// =============================================================================
`timescale 1ns/1ps

module subpixel_div
  import zncc_pkg::*;
#(
  parameter int UW = 1
)(
  input  logic                      clk,
  input  logic                      rst,
  input  logic                      in_valid,
  input  logic signed [SCORE_W-1:0] best,
  input  logic signed [SCORE_W-1:0] prev,
  input  logic signed [SCORE_W-1:0] next,
  input  logic [UW-1:0]             in_user,
  output logic                      out_valid,
  output logic signed [3:0]         q,          // -4..4
  output logic                      d_bad,      // D <= 0: offset non definito
  output logic [UW-1:0]             out_user
);

  // larghezza interna: |best|,|prev|,|next| < 2^23 -> 4*best < 2^26, D < 2^28,
  // m < 2^29, 16*slope < 2^28, n < 2^29, 4*m < 2^31: 36 bit con margine
  localparam int AW = 36;
  typedef logic signed [AW-1:0] acc_t;

  acc_t n1, m1;
  acc_t km [-3:4];                // multipli k*m, k = -3..4
  logic v1, bad1;
  logic [UW-1:0] u1;

  // ---------------------------------------------------------------------------
  // S1
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    acc_t b, p, nx, d, slope, m;
    b     = acc_t'(best);
    p     = acc_t'(prev);
    nx    = acc_t'(next);
    d     = ((b <<< 1) - p - nx) <<< 1;        // D = 2*(2*best - prev - next)
    slope = nx - p;
    m     = d <<< 1;                           // m = 2*D
    n1   <= (slope <<< 4) + d;                 // n = 16*slope + D
    m1   <= m;
    bad1 <= (d <= 0);
    // multipli con shift e una sola somma (3m = 2m + m)
    km[-3] <= -((m <<< 1) + m);
    km[-2] <= -(m <<< 1);
    km[-1] <= -m;
    km[ 0] <= '0;
    km[ 1] <= m;
    km[ 2] <= m <<< 1;
    km[ 3] <= (m <<< 1) + m;
    km[ 4] <= m <<< 2;
    u1 <= in_user;
    if (rst) v1 <= 1'b0;
    else     v1 <= in_valid;
  end

  // ---------------------------------------------------------------------------
  // S2: conteggio dei confronti veri
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    int cnt;
    cnt = 0;
    for (int k = -3; k <= 4; k++)
      if (n1 >= km[k]) cnt++;
    q        <= bad1 ? 4'sd0 : 4'(cnt - 4);
    d_bad    <= bad1;
    out_user <= u1;
    if (rst) out_valid <= 1'b0;
    else     out_valid <= v1;
  end

endmodule : subpixel_div
