// =============================================================================
//  block_merge.sv  (report sez. 6.10)
//
//  Fonde in sequenza gli 8 record di blocco di un pixel (fasi 0..7, in ordine
//  crescente di disparita') nel risultato esatto di un'unica scansione su
//  d = 0..127: best, idx, prev, next, second.
//
//  Stato R sui candidati [0, a):
//    best, idx, prev, next, pending (il vincitore e' l'ultimo candidato, il
//    suo next non e' ancora noto), second, last (punteggio di a-1),
//    max_excl_last (max su [0, a-2]).
//
//  Temporizzazione: un blocco per clock; il loop e' di un clock. Le due
//  alternative (vince B / non vince B) dipendono solo da registri e dal
//  blocco: il confronto B.best > R.best pilota solo il mux finale.
//  Il risultato esce registrato 1 clock dopo il blocco di fase 7.
// =============================================================================
`timescale 1ns/1ps

module block_merge
  import zncc_pkg::*;
#(
  parameter int UW = 8                       // campo utente (es. tag), preso alla fase 7
)(
  input  logic              clk,
  input  logic              rst,
  input  logic              in_valid,
  input  logic [PH_W-1:0]   in_phase,        // phi = 0..7
  input  block_rec_t        in_rec,
  input  logic [UW-1:0]     in_user,
  output logic              out_valid,
  output merge_rec_t        out_rec,
  output logic [UW-1:0]     out_user
);

  typedef logic signed [SCORE_W-1:0] score_t;

  // ---------------------------------------------------------------------------
  // Stato
  // ---------------------------------------------------------------------------
  score_t           r_best, r_prev, r_next, r_second, r_last, r_mel;
  logic [IDX_W-1:0] r_idx;
  logic             r_pending;

  // ---------------------------------------------------------------------------
  // Prossimo stato (combinatorio)
  // ---------------------------------------------------------------------------
  score_t           n_best, n_prev, n_next, n_second, n_last, n_mel;
  logic [IDX_W-1:0] n_idx;
  logic             n_pending;

  // candidati per le due alternative, calcolati in parallelo al confronto
  score_t w_second, k_second_pend, k_second_nopend;
  logic   win_b;

  always_comb begin
    // vince B: il runner-up della parte vecchia esclude a-1 se il nuovo
    // vincitore e' la prima lane del blocco
    w_second        = smax(in_rec.second,
                           (in_rec.bidx == '0) ? r_mel : r_best);
    // non vince B, vecchio vincitore = a-1: la lane 0 del blocco e' vicina
    k_second_pend   = smax(r_second, in_rec.max_excl_first);
    k_second_nopend = smax(r_second, in_rec.best);

    win_b = ($signed(in_rec.best) > $signed(r_best));           // stretto: a pari valore vince l'indice minore

    if (in_phase == '0) begin
      // primo blocco: caricamento
      n_best    = in_rec.best;
      n_idx     = IDX_W'(in_rec.bidx);
      n_prev    = in_rec.prev;
      n_next    = in_rec.next;
      n_pending = (in_rec.bidx == BIDX_W'(NUM_LANES-1));
      n_second  = in_rec.second;
    end else if (win_b) begin
      n_best    = in_rec.best;
      n_idx     = {in_phase, in_rec.bidx};    // a + bidx, a = 16*phi
      n_prev    = (in_rec.bidx == '0) ? r_last : in_rec.prev;
      n_next    = in_rec.next;
      n_pending = (in_rec.bidx == BIDX_W'(NUM_LANES-1));
      n_second  = w_second;
    end else begin
      n_best    = r_best;
      n_idx     = r_idx;
      n_prev    = r_prev;
      if (r_pending) begin
        n_next    = in_rec.first;
        n_pending = 1'b0;
        n_second  = k_second_pend;
      end else begin
        n_next    = r_next;
        n_pending = 1'b0;
        n_second  = k_second_nopend;
      end
    end

    n_last = in_rec.last;
    n_mel  = (in_phase == '0) ? in_rec.max_excl_last
                              : smax(r_best, in_rec.max_excl_last);   // vecchio R.best
  end

  // ---------------------------------------------------------------------------
  // Registri di stato e uscita
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    if (in_valid) begin
      r_best    <= n_best;
      r_idx     <= n_idx;
      r_prev    <= n_prev;
      r_next    <= n_next;
      r_pending <= n_pending;
      r_second  <= n_second;
      r_last    <= n_last;
      r_mel     <= n_mel;
    end

    // risultato del pixel: registrato quando arriva il blocco di fase 7
    if (in_valid && in_phase == PH_W'(NUM_BLOCKS-1)) begin
      out_rec.best   <= n_best;
      out_rec.idx    <= n_idx;
      out_rec.prev   <= n_prev;
      out_rec.next   <= n_next;
      out_rec.second <= n_second;
      out_user       <= in_user;
    end

    if (rst) out_valid <= 1'b0;
    else     out_valid <= in_valid && (in_phase == PH_W'(NUM_BLOCKS-1));
  end

endmodule : block_merge
