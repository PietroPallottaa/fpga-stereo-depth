// =============================================================================
//  out_formatter.sv  (report sez. 6.13, 4.3 e FSM 7.6)
//
//  Converte il flusso di parole di decisione (una per slot) in esattamente
//  W x H parole in ordine raster, con gestione dei bordi:
//    - le prime DROP = HALF*W + HALF parole (ritardo di gruppo, 3871 per
//      552x310) vengono scartate;
//    - le parole successive vengono inoltrate;
//    - dopo l'ultima, vengono generate DROP parole 0xFFFF (una per clock,
//      rispettando TREADY), l'ultima con TLAST;
//    - poi un impulso pass_done.
//
//  Una piccola FIFO interna (FIFO_DEPTH) assorbe TREADY basso durante
//  l'inoltro; a valle il report prevede la FIFO AXIS da 512 parole con il
//  meccanismo a crediti del sequencer, per cui la FIFO interna non deve mai
//  riempirsi: se succede, err_overflow (sticky).
//
//  FSM: OF_DROP -> OF_FWD -> OF_FLUSH -> OF_DONE -> OF_DROP
// =============================================================================
`timescale 1ns/1ps

module out_formatter
  import zncc_pkg::*;
#(
  parameter int W          = IMG_W,
  parameter int H          = IMG_H,
  parameter int HALF       = HALF_WIN,
  parameter int FIFO_DEPTH = 8                // potenza di 2
)(
  input  logic              clk,
  input  logic              rst,

  input  logic              pass_start,       // azzera i contatori
  input  logic              in_valid,         // parola dal pixel_decision / depth_div
  input  logic [WORD_W-1:0] in_word,
  input  logic              seq_done,         // impulso: pipeline svuotata

  output logic [WORD_W-1:0] m_axis_tdata,
  output logic              m_axis_tvalid,
  input  logic              m_axis_tready,
  output logic              m_axis_tlast,

  output logic              pass_done,        // impulso a fine pass
  output logic              busy,
  output logic              err_overflow,     // FIFO interna piena (sticky)
  output logic              err_count         // numero di parole diverso da W*H (sticky)
);

  localparam int TOTAL = W * H;
  localparam int DROP  = HALF * W + HALF;     // 3871 per 552x310
  localparam int PW    = $clog2(TOTAL + 1);
  localparam int FW    = $clog2(FIFO_DEPTH);

  initial begin
    assert (HALF >= 1)      else $error("out_formatter: HALF deve essere >= 1");
    assert (DROP < TOTAL)   else $error("out_formatter: immagine troppo piccola");
    assert ((1 << FW) == FIFO_DEPTH) else $error("out_formatter: FIFO_DEPTH non potenza di 2");
  end

  typedef enum logic [1:0] {OF_DROP, OF_FWD, OF_FLUSH, OF_DONE} st_t;
  st_t state;

  logic [PW-1:0] pos;                         // parole ricevute nella pass
  logic [PW-1:0] flush_cnt;
  logic          seq_seen;

  // ---------------------------------------------------------------------------
  // FIFO interna
  // ---------------------------------------------------------------------------
  logic [WORD_W-1:0] fifo [FIFO_DEPTH];
  logic [FW:0]       wp, rp;
  wire  [FW:0]       f_count = wp - rp;
  wire               f_empty = (f_count == 0);
  wire               f_full  = (f_count == FIFO_DEPTH);

  wire flushing = (state == OF_FLUSH);
  wire push     = in_valid && !flushing && (pos >= PW'(DROP)) && (pos < PW'(TOTAL));
  wire pop      = !flushing && !f_empty && m_axis_tready;

  // ---------------------------------------------------------------------------
  // Uscita AXI4-Stream
  // ---------------------------------------------------------------------------
  always_comb begin
    if (flushing) begin
      m_axis_tvalid = 1'b1;
      m_axis_tdata  = INVALID_WORD;
      m_axis_tlast  = (flush_cnt == PW'(DROP - 1));
    end else begin
      m_axis_tvalid = !f_empty;
      m_axis_tdata  = fifo[rp[FW-1:0]];
      m_axis_tlast  = 1'b0;
    end
  end

  assign busy = (state != OF_DROP) || (pos != '0) || !f_empty;

  // ---------------------------------------------------------------------------
  // FSM
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    pass_done <= 1'b0;

    if (rst || pass_start) begin
      state        <= OF_DROP;
      pos          <= '0;
      flush_cnt    <= '0;
      seq_seen     <= 1'b0;
      wp           <= '0;
      rp           <= '0;
      err_overflow <= 1'b0;
      err_count    <= 1'b0;
    end else begin
      // contatore di posizione e controlli sull'ingresso
      if (in_valid) begin
        if (flushing || pos >= PW'(TOTAL)) err_count <= 1'b1;   // parole in eccesso
        else                                pos       <= pos + 1'b1;
      end
      if (seq_done) seq_seen <= 1'b1;

      // FIFO
      if (push) begin
        if (f_full && !pop) err_overflow <= 1'b1;
        else begin
          fifo[wp[FW-1:0]] <= in_word;
          wp <= wp + 1'b1;
        end
      end
      if (pop) rp <= rp + 1'b1;

      case (state)
        OF_DROP:
          if (in_valid && pos == PW'(DROP - 1)) state <= OF_FWD;

        OF_FWD:
          // tutto inoltrato: la sequenza e' finita e la FIFO e' vuota
          if ((seq_seen || seq_done) && !in_valid && !push &&
              (f_empty || (f_count == 1 && pop))) begin
            if (pos != PW'(TOTAL)) err_count <= 1'b1;
            flush_cnt <= '0;
            state     <= OF_FLUSH;
          end

        OF_FLUSH:
          if (m_axis_tready) begin
            if (flush_cnt == PW'(DROP - 1)) state <= OF_DONE;
            else                            flush_cnt <= flush_cnt + 1'b1;
          end

        OF_DONE: begin
          pass_done <= 1'b1;
          pos       <= '0;
          flush_cnt <= '0;
          seq_seen  <= 1'b0;
          state     <= OF_DROP;
        end

        default: state <= OF_DROP;
      endcase

      // fine sequenza prima di aver superato la zona scartata
      if (state == OF_DROP && (seq_seen || seq_done) && !in_valid) begin
        err_count <= 1'b1;
        flush_cnt <= '0;
        state     <= OF_FLUSH;
      end
    end
  end

endmodule : out_formatter
