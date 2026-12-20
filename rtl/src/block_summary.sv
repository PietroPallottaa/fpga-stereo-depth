// =============================================================================
//  block_summary.sv  (report sez. 6.9)
//
//  Riduce i 16 punteggi di un blocco (16 disparita' contigue) a un record da
//  cui i blocchi si possono fondere in modo esatto (block_merge).
//
//  Pipeline (latenza fissa LATENCY = 11 clock, un blocco per clock):
//    S0        registro d'ingresso
//    S1..S4    albero 1: max con indice (a pari valore vince l'indice minore)
//              albero 3: m_mid = max lane 1..14 (in parallelo)
//    S5        maschera lane bidx-1..bidx+1, mux di prev/next,
//              max_excl_first / max_excl_last
//    S6..S9    albero 2: second = max delle lane mascherate
//    S10       registro d'uscita
//
//  Uscita: record block_rec_t + campo utente (es. fase e tag) ritardato.
// =============================================================================
`timescale 1ns/1ps

module block_summary
  import zncc_pkg::*;
#(
  parameter int UW = 8                                   // larghezza campo utente
)(
  input  logic                              clk,
  input  logic                              rst,         // sincrono, attivo alto
  input  logic                              in_valid,
  input  logic [NUM_LANES-1:0][SCORE_W-1:0] in_scores,   // lane j = disparita' 16*phi + j
  input  logic [UW-1:0]                     in_user,
  output logic                              out_valid,
  output block_rec_t                        out_rec,
  output logic [UW-1:0]                     out_user
);

  localparam int N       = NUM_LANES;       // 16
  localparam int LV      = BIDX_W;          // 4 livelli di albero
  localparam int LATENCY = 1 + LV + 1 + LV + 1;

  typedef logic signed [SCORE_W-1:0] score_t;

  // ---------------------------------------------------------------------------
  // S0: registro d'ingresso
  // ---------------------------------------------------------------------------
  score_t        sc0 [N];
  logic          v0;
  logic [UW-1:0] u0;

  always_ff @(posedge clk) begin
    if (rst) v0 <= 1'b0;
    else     v0 <= in_valid;
    u0 <= in_user;
    for (int i = 0; i < N; i++) sc0[i] <= score_t'(in_scores[i]);
  end

  // ---------------------------------------------------------------------------
  // S1..S4: albero 1 (valore + indice), albero 3 (m_mid), ritardo punteggi.
  //   Livello k (1..LV) contiene N>>k nodi; il nodo i copre [i*2^k, (i+1)*2^k).
  //   Un unico processo: ogni livello legge i registri del livello precedente.
  // ---------------------------------------------------------------------------
  score_t              t1v [1:LV][N];
  logic [BIDX_W-1:0]   t1i [1:LV][N];
  score_t              tmv [1:LV][N];
  score_t              scd [1:LV][N];
  logic                vd  [1:LV];
  logic [UW-1:0]       ud  [1:LV];

  always_ff @(posedge clk) begin
    for (int k = 1; k <= LV; k++) begin
      for (int i = 0; i < N; i++) begin
        score_t            lv, rv, lm, rm;
        logic [BIDX_W-1:0] li, ri;
        if (i < (N >> k)) begin
          if (k == 1) begin
            lv = sc0[2*i];   li = BIDX_W'(2*i);
            rv = sc0[2*i+1]; ri = BIDX_W'(2*i+1);
            // m_mid: lane 0 e 15 escluse
            lm = (2*i   == 0)   ? SENTINEL : sc0[2*i];
            rm = (2*i+1 == N-1) ? SENTINEL : sc0[2*i+1];
          end else begin
            lv = t1v[k-1][2*i];   li = t1i[k-1][2*i];
            rv = t1v[k-1][2*i+1]; ri = t1i[k-1][2*i+1];
            lm = tmv[k-1][2*i];
            rm = tmv[k-1][2*i+1];
          end
          // il figlio destro (indici maggiori) vince solo se strettamente maggiore
          if (rv > lv) begin
            t1v[k][i] <= rv; t1i[k][i] <= ri;
          end else begin
            t1v[k][i] <= lv; t1i[k][i] <= li;
          end
          tmv[k][i] <= smax(lm, rm);
        end else begin
          t1v[k][i] <= SENTINEL;
          t1i[k][i] <= '0;
          tmv[k][i] <= SENTINEL;
        end
        scd[k][i] <= (k == 1) ? sc0[i] : scd[k-1][i];
      end
      ud[k] <= (k == 1) ? u0 : ud[k-1];
      if (rst) vd[k] <= 1'b0;
      else     vd[k] <= (k == 1) ? v0 : vd[k-1];
    end
  end

  // ---------------------------------------------------------------------------
  // S5: maschera intorno al vincitore, prev/next, campi agli estremi
  // ---------------------------------------------------------------------------
  score_t            w_best, w_mmid;
  logic [BIDX_W-1:0] w_bidx;
  assign w_best = t1v[LV][0];
  assign w_bidx = t1i[LV][0];
  assign w_mmid = tmv[LV][0];

  score_t        msk [N];                     // lane mascherate per l'albero 2
  block_rec_t    r5;
  logic          v5;
  logic [UW-1:0] u5;

  always_ff @(posedge clk) begin
    for (int i = 0; i < N; i++) begin
      // lane bidx-1, bidx, bidx+1 -> sentinella
      if ((i >= int'(w_bidx) - 1) && (i <= int'(w_bidx) + 1))
        msk[i] <= SENTINEL;
      else
        msk[i] <= scd[LV][i];
    end
    r5.best           <= w_best;
    r5.bidx           <= w_bidx;
    r5.prev           <= (w_bidx == '0)           ? SENTINEL : scd[LV][w_bidx - 1'b1];
    r5.next           <= (w_bidx == BIDX_W'(N-1)) ? SENTINEL : scd[LV][w_bidx + 1'b1];
    r5.second         <= SENTINEL;                         // calcolato dall'albero 2
    r5.first          <= scd[LV][0];
    r5.last           <= scd[LV][N-1];
    r5.max_excl_first <= smax(w_mmid, scd[LV][N-1]);       // max lane 1..15
    r5.max_excl_last  <= smax(scd[LV][0], w_mmid);         // max lane 0..14
    u5 <= ud[LV];
    if (rst) v5 <= 1'b0;
    else     v5 <= vd[LV];
  end

  // ---------------------------------------------------------------------------
  // S6..S9: albero 2 (second) e ritardo del record
  // ---------------------------------------------------------------------------
  score_t        t2v [1:LV][N];
  block_rec_t    rdl [1:LV];
  logic          v2  [1:LV];
  logic [UW-1:0] u2  [1:LV];

  always_ff @(posedge clk) begin
    for (int k = 1; k <= LV; k++) begin
      for (int i = 0; i < N; i++) begin
        if (i < (N >> k)) begin
          if (k == 1) t2v[k][i] <= smax(msk[2*i], msk[2*i+1]);
          else        t2v[k][i] <= smax(t2v[k-1][2*i], t2v[k-1][2*i+1]);
        end else begin
          t2v[k][i] <= SENTINEL;
        end
      end
      rdl[k] <= (k == 1) ? r5 : rdl[k-1];
      u2[k]  <= (k == 1) ? u5 : u2[k-1];
      if (rst) v2[k] <= 1'b0;
      else     v2[k] <= (k == 1) ? v5 : v2[k-1];
    end
  end

  // ---------------------------------------------------------------------------
  // S10: registro d'uscita
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    block_rec_t r;
    r        = rdl[LV];
    r.second = t2v[LV][0];
    out_rec  <= r;
    out_user <= u2[LV];
    if (rst) out_valid <= 1'b0;
    else     out_valid <= v2[LV];
  end

endmodule : block_summary
