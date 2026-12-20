// =============================================================================
//  zncc_pkg.sv
//  Costanti, tipi e funzioni condivise dal core Stereo ZNCC (PYNQ-Z2).
//  Riferimento: "Stereo ZNCC Core on the PYNQ-Z2: RTL Architecture Report",
//  sezioni 4.4 (larghezze), 6.9-6.13 (moduli).
// =============================================================================
`timescale 1ns/1ps

package zncc_pkg;

  // ---------------------------------------------------------------------------
  // Geometria e parallelismo (sez. 2, 6.1)
  // ---------------------------------------------------------------------------
  localparam int IMG_W      = 552;
  localparam int IMG_H      = 310;
  localparam int WIN        = 15;
  localparam int HALF_WIN   = WIN / 2;              // 7
  localparam int NUM_LANES  = 16;
  localparam int NUM_DISP   = 128;
  localparam int NUM_BLOCKS = NUM_DISP / NUM_LANES; // 8 fasi per slot

  localparam int COL_W  = 10;                       // 0..551
  localparam int ROW_W  = 9;                        // 0..309
  localparam int BIDX_W = $clog2(NUM_LANES);        // 4
  localparam int IDX_W  = $clog2(NUM_DISP);         // 7
  localparam int PH_W   = $clog2(NUM_BLOCKS);       // 3

  // ---------------------------------------------------------------------------
  // Larghezze aritmetiche (sez. 4.4)
  // ---------------------------------------------------------------------------
  localparam int SCORE_W = 24;                      // punteggio di lane (signed)
  localparam int G_W     = 17;                      // codice inv-sqrt g (unsigned)
  localparam int WORD_W  = 16;                      // parola di uscita

  // Sentinella: candidato non valido (-2^23)
  localparam logic signed [SCORE_W-1:0] SENTINEL = {1'b1, {(SCORE_W-1){1'b0}}};

  localparam logic [WORD_W-1:0] INVALID_WORD = 16'hFFFF;

  // Soglie di default (sez. 8.3)
  localparam logic [31:0] T_SCORE_DEF  = 32'hD999_999A;  // round(0.85 * 2^32)
  localparam logic [31:0] T_MARGIN_DEF = 32'h07AE_147B;  // round(0.03 * 2^32)
  localparam logic [3:0]  LR_TOL_DEF   = 4'd1;

  // ---------------------------------------------------------------------------
  // Record di block_summary (sez. 6.9): riassunto esatto di 16 candidati
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic signed [SCORE_W-1:0] best;           // massimo del blocco
    logic        [BIDX_W-1:0]  bidx;           // lane del massimo (pareggi -> indice minore)
    logic signed [SCORE_W-1:0] prev;           // lane bidx-1 (SENTINEL se bidx = 0)
    logic signed [SCORE_W-1:0] next;           // lane bidx+1 (SENTINEL se bidx = 15)
    logic signed [SCORE_W-1:0] second;         // max delle lane a distanza > 1 dal vincitore
    logic signed [SCORE_W-1:0] first;          // lane 0
    logic signed [SCORE_W-1:0] last;           // lane 15
    logic signed [SCORE_W-1:0] max_excl_first; // max lane 1..15
    logic signed [SCORE_W-1:0] max_excl_last;  // max lane 0..14
  } block_rec_t;

  // ---------------------------------------------------------------------------
  // Record finale di block_merge (sez. 6.10): risultato su d = 0..127
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic signed [SCORE_W-1:0] best;
    logic        [IDX_W-1:0]   idx;
    logic signed [SCORE_W-1:0] prev;
    logic signed [SCORE_W-1:0] next;
    logic signed [SCORE_W-1:0] second;
  } merge_rec_t;

  // ---------------------------------------------------------------------------
  // Tag che viaggia con il pixel (sez. 6.3)
  // ---------------------------------------------------------------------------
  typedef struct packed {
    logic [ROW_W-1:0] row;
    logic [COL_W-1:0] col;
    logic             slot_valid;
    logic             first_row;
    logic             old_valid;
    logic             row_ge14;
    logic             col_ge14;
    logic             last_pixel;
    logic             mode_right_ref;
  } tag_t;

  // Codici di scarto di pixel_decision (priorita' come nella status map)
  typedef enum logic [2:0] {
    FAIL_NONE      = 3'd0,
    FAIL_BORDER    = 3'd1,
    FAIL_TEXTURE   = 3'd2,
    FAIL_NO_CAND   = 3'd3,
    FAIL_LOW_SCORE = 3'd4,
    FAIL_AMBIGUOUS = 3'd5,
    FAIL_LR        = 3'd6
  } fail_t;

  // ---------------------------------------------------------------------------
  // Funzioni di supporto
  // ---------------------------------------------------------------------------
  function automatic logic signed [SCORE_W-1:0] smax (
      input logic signed [SCORE_W-1:0] a,
      input logic signed [SCORE_W-1:0] b);
    return (a > b) ? a : b;
  endfunction

endpackage : zncc_pkg
