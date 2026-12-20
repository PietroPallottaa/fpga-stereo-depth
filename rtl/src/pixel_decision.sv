// =============================================================================
//  pixel_decision.sv  (report sez. 6.11 e FSM 7.4)
//
//  Una volta per pixel trasforma il record fuso (block_merge) nella parola
//  d'uscita a 16 bit.
//
//  Pass L (mode_right_ref = 0), test in ordine di priorita':
//    1 border     !(row_ge14 && col_ge14)
//    2 texture    !texL
//    3 no_cand    best == SENTINEL
//    4 low_score  best * gL < T_score                (24x17 signed vs 32 bit)
//    5 ambiguous  second != SENTINEL && (best - second) * gL < T_margin
//    6 left-right lr_enable && (D_R == 0xFFFF || |D_R - idx| > lr_tol)
//  Qualsiasi scarto -> 0xFFFF, altrimenti idx*8 + q (q da subpixel_div,
//  0 se il sub-pixel non e' abilitato o non applicabile).
//  Pass R (mode_right_ref = 1): no_cand ? 0xFFFF : idx.
//
//  Implementazione: le fasi della FSM del report (PD_SCORE, PD_MARGIN,
//  PD_SUB, PD_LR, PD_OUT) sono realizzate come stadi di una pipeline a
//  latenza fissa (LATENCY = 5): accetta un record per clock, quindi non
//  blocca mai il flusso (il report prevede circa 12 clock sovrapposti).
//
//    c0  ingresso: flag, indirizzo D_R (lettura su dr_loader, latenza 2)
//    c1  registri d'ingresso; operandi dei prodotti; avvio subpixel_div
//    c2  prodotti (DSP); arrivo della parola D_R
//    c3  registro DSP; confronti con le soglie, test left-right, q pronto
//    c4  priorita' e parola d'uscita
//    c5  uscita registrata
// =============================================================================
`timescale 1ns/1ps

module pixel_decision
  import zncc_pkg::*;
#(
  parameter int W      = IMG_W,
  parameter int HALF   = HALF_WIN,
  parameter int DR_AW  = $clog2(W)
)(
  input  logic              clk,
  input  logic              rst,

  // record dal block_merge e dati del pixel
  input  logic              in_valid,
  input  merge_rec_t        in_rec,
  input  tag_t              in_tag,
  input  logic [G_W-1:0]    in_gL,          // codice inv-sqrt del lato sinistro
  input  logic              in_texL,

  // configurazione (registri, costanti durante una pass)
  input  logic              mode_right_ref, // 1 = pass R
  input  logic              lr_enable,
  input  logic              subpixel_en,
  input  logic [3:0]        lr_tol,
  input  logic [31:0]       t_score,
  input  logic [31:0]       t_margin,

  // lettura della mappa di pass R (dr_loader), dato valido 2 clock dopo rd_en
  output logic              dr_rd_en,
  output logic [DR_AW-1:0]  dr_rd_addr,
  input  logic [WORD_W-1:0] dr_rd_data,

  // uscita
  output logic              out_valid,
  output logic [WORD_W-1:0] out_word,
  output tag_t              out_tag,
  output fail_t             out_fail        // motivo dello scarto (debug / test)
);

  localparam int LATENCY = 5;
  typedef logic signed [SCORE_W-1:0] score_t;
  localparam int PW = SCORE_W + 1 + G_W + 1;  // prodotti: 43 bit signed con margine
  typedef logic signed [PW-1:0] prod_t;

  // ---------------------------------------------------------------------------
  // c0: indirizzo D_R = (W-1-x) + idx, x = col - HALF (centro finestra)
  // ---------------------------------------------------------------------------
  int  a0;
  logic oob0;
  always_comb begin
    a0   = (W - 1 + HALF) - int'(in_tag.col) + int'(in_rec.idx);
    oob0 = (a0 < 0) || (a0 > W - 1);
  end

  assign dr_rd_en   = in_valid && !mode_right_ref && lr_enable;
  assign dr_rd_addr = oob0 ? '0 : DR_AW'(a0);

  // ---------------------------------------------------------------------------
  // c1: registri d'ingresso e flag
  // ---------------------------------------------------------------------------
  logic        v1;
  merge_rec_t  rec1;
  tag_t        tag1;
  logic [G_W-1:0] g1;
  logic        border1, notex1, nocand1, oob1, sp_ok1, sec_sent1;

  always_ff @(posedge clk) begin
    v1        <= rst ? 1'b0 : in_valid;
    rec1      <= in_rec;
    tag1      <= in_tag;
    g1        <= in_gL;
    border1   <= !(in_tag.row_ge14 && in_tag.col_ge14);
    notex1    <= !in_texL;
    nocand1   <= ($signed(in_rec.best) == SENTINEL);
    sec_sent1 <= ($signed(in_rec.second) == SENTINEL);
    oob1      <= oob0;
    sp_ok1    <= (in_rec.idx != '0) && (in_rec.idx != IDX_W'(NUM_DISP-1)) &&
                 ($signed(in_rec.prev) != SENTINEL) && ($signed(in_rec.next) != SENTINEL);
  end

  // subpixel_div: parte da c1, risultato in c3
  logic              sp_v3, sp_bad3;
  logic signed [3:0] sp_q3;
  subpixel_div #(.UW(1)) u_sub (
    .clk      (clk),
    .rst      (rst),
    .in_valid (v1),
    .best     (rec1.best),
    .prev     (rec1.prev),
    .next     (rec1.next),
    .in_user  (1'b0),
    .out_valid(sp_v3),
    .q        (sp_q3),
    .d_bad    (sp_bad3),
    .out_user ()
  );

  // ---------------------------------------------------------------------------
  // c2: prodotti (DSP48: 24x17 signed)
  // ---------------------------------------------------------------------------
  (* use_dsp = "yes" *) prod_t p_score2, p_margin2;
  logic        v2;
  merge_rec_t  rec2;
  tag_t        tag2;
  logic        border2, notex2, nocand2, oob2, sp_ok2, sec_sent2;

  always_ff @(posedge clk) begin
    prod_t g_s, b_s, d_s;
    g_s = prod_t'({1'b0, g1});                         // g >= 0
    b_s = prod_t'($signed(rec1.best));
    d_s = prod_t'($signed(rec1.best)) - prod_t'($signed(rec1.second));
    p_score2  <= b_s * g_s;
    p_margin2 <= d_s * g_s;
    v2 <= rst ? 1'b0 : v1;
    rec2 <= rec1;  tag2 <= tag1;
    border2 <= border1; notex2 <= notex1; nocand2 <= nocand1;
    oob2 <= oob1; sp_ok2 <= sp_ok1; sec_sent2 <= sec_sent1;
  end

  // ---------------------------------------------------------------------------
  // c3: registro DSP, parola D_R (arriva in c2), confronti
  // ---------------------------------------------------------------------------
  prod_t       p_score3, p_margin3;
  logic [WORD_W-1:0] dr3;
  logic        v3;
  merge_rec_t  rec3;
  tag_t        tag3;
  logic        border3, notex3, nocand3, oob3, sp_ok3, sec_sent3;

  always_ff @(posedge clk) begin
    p_score3  <= p_score2;
    p_margin3 <= p_margin2;
    dr3       <= dr_rd_data;
    v3 <= rst ? 1'b0 : v2;
    rec3 <= rec2;  tag3 <= tag2;
    border3 <= border2; notex3 <= notex2; nocand3 <= nocand2;
    oob3 <= oob2; sp_ok3 <= sp_ok2; sec_sent3 <= sec_sent2;
  end

  // c3 -> c4
  logic        v4;
  merge_rec_t  rec4;
  tag_t        tag4;
  logic        border4, notex4, nocand4, low4, amb4, lrf4, sp_use4;
  logic signed [3:0] q4;

  always_ff @(posedge clk) begin
    int diff;
    diff = int'(dr3) - int'(rec3.idx);
    v4 <= rst ? 1'b0 : v3;
    rec4 <= rec3;  tag4 <= tag3;
    border4 <= border3; notex4 <= notex3; nocand4 <= nocand3;
    // soglie a 32 bit senza segno, estese a PW bit con segno
    low4 <= (p_score3 < prod_t'({1'b0, t_score}));
    amb4 <= !sec_sent3 && (p_margin3 < prod_t'({1'b0, t_margin}));
    lrf4 <= lr_enable && (oob3 || (dr3 == INVALID_WORD) ||
                          (diff > int'(lr_tol)) || (-diff > int'(lr_tol)));
    sp_use4 <= subpixel_en && sp_ok3 && !sp_bad3;
    q4 <= sp_q3;
  end

  // ---------------------------------------------------------------------------
  // c4 -> c5: priorita' e parola d'uscita
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    fail_t f;
    int    w;
    if (mode_right_ref) begin
      f = nocand4 ? FAIL_NO_CAND : FAIL_NONE;
      w = int'(rec4.idx);
    end else begin
      if      (border4) f = FAIL_BORDER;
      else if (notex4)  f = FAIL_TEXTURE;
      else if (nocand4) f = FAIL_NO_CAND;
      else if (low4)    f = FAIL_LOW_SCORE;
      else if (amb4)    f = FAIL_AMBIGUOUS;
      else if (lrf4)    f = FAIL_LR;
      else              f = FAIL_NONE;
      w = int'(rec4.idx) * 8 + (sp_use4 ? int'(q4) : 0);
    end
    out_valid <= rst ? 1'b0 : v4;
    out_fail  <= f;
    out_word  <= (f == FAIL_NONE) ? WORD_W'(w) : INVALID_WORD;
    out_tag   <= tag4;
  end

endmodule : pixel_decision
