// =============================================================================
//  dr_loader.sv  (report sez. 6.12 e FSM 7.5)
//
//  Fornisce a pixel_decision, durante la pass L, la mappa della pass R
//  (disparita' intere 0..127 o 0xFFFF, coordinate ribaltate).
//
//  Due banchi ping-pong da W parole x 16 bit. Lo stream AXI4-Stream da 16 bit
//  (DMA 1 MM2S) e' sequenziale, quindi il loader:
//    - scarta le righe 0..HALF-1            (sempre non valide)
//    - conserva le righe HALF..H-1-HALF     (quelle indirizzabili)
//    - scarta le ultime HALF righe fino a TLAST
//  La riga y = r - HALF deve essere pronta prima che inizi la riga d'ingresso
//  r >= 2*HALF: il loader lavora una riga avanti (row_ready verso il
//  sequencer). Il sequencer rilascia la riga con row_release (SQ_ROW_END).
//
//  Lettura: rd_en/rd_addr -> rd_data valido 2 clock dopo (indirizzo
//  registrato + uscita BRAM registrata), sempre dal banco di lettura corrente.
//
//  FSM: DL_IDLE -> DL_SKIP -> DL_FILL <-> DL_WAIT -> DL_TAIL -> DL_IDLE
//  (DL_CHECK del report e' la decisione combinatoria a fine riga.)
//  Inattivo in pass R e con lr_enable = 0 (tready = 0).
// =============================================================================
`timescale 1ns/1ps

module dr_loader
  import zncc_pkg::*;
#(
  parameter int W    = IMG_W,
  parameter int H    = IMG_H,
  parameter int HALF = HALF_WIN,
  parameter int AW   = $clog2(W)
)(
  input  logic              clk,
  input  logic              rst,

  input  logic              pass_start,      // impulso all'inizio di ogni pass
  input  logic              mode_right_ref,  // 1 = pass R (loader inattivo)
  input  logic              lr_enable,

  // stream della mappa di pass R (DMA 1 MM2S)
  input  logic [WORD_W-1:0] s_axis_tdata,
  input  logic              s_axis_tvalid,
  input  logic              s_axis_tlast,
  output logic              s_axis_tready,

  // verso slot_sequencer
  output logic              row_ready,       // la riga corrente e' nel banco di lettura
  input  logic              row_release,     // il sequencer ha finito con la riga

  // verso pixel_decision
  input  logic              rd_en,
  input  logic [AW-1:0]     rd_addr,
  output logic [WORD_W-1:0] rd_data,

  // stato
  output logic              busy,
  output logic              done,            // impulso: mappa ricevuta fino a TLAST
  output logic              err_tlast,       // TLAST mancante o fuori posizione (sticky)
  output logic              err_underrun     // lettura senza riga pronta (sticky)
);

  localparam int KEEP_ROWS = H - 2*HALF;
  localparam int SKIP_W    = HALF * W;       // parole scartate in testa e in coda
  localparam int CW        = $clog2(SKIP_W + 1);

  typedef enum logic [2:0] {DL_IDLE, DL_SKIP, DL_FILL, DL_WAIT, DL_TAIL} st_t;
  st_t state;

  // ---------------------------------------------------------------------------
  // Memoria: indirizzo = {banco, colonna} (2 x 2^AW parole, 1 BRAM36)
  // ---------------------------------------------------------------------------
  (* ram_style = "block" *) logic [WORD_W-1:0] mem [2**(AW+1)];

  logic          wr_bank, rd_bank;
  logic [1:0]    bank_full;
  logic [AW-1:0] wcol;
  logic [CW-1:0] cnt;                         // parole scartate (SKIP/TAIL)
  logic [$clog2(KEEP_ROWS+1)-1:0] rows_kept;

  wire beat = s_axis_tvalid && s_axis_tready;

  always_comb begin
    case (state)
      DL_SKIP, DL_TAIL: s_axis_tready = 1'b1;
      DL_FILL:          s_axis_tready = !bank_full[wr_bank];
      default:          s_axis_tready = 1'b0;
    endcase
  end

  assign row_ready = bank_full[rd_bank];
  assign busy      = (state != DL_IDLE);

  // ---------------------------------------------------------------------------
  // FSM di scrittura
  // ---------------------------------------------------------------------------
  always_ff @(posedge clk) begin
    done <= 1'b0;

    if (rst) begin
      state     <= DL_IDLE;
      wr_bank   <= 1'b0;
      rd_bank   <= 1'b0;
      bank_full <= '0;
      wcol      <= '0;
      cnt       <= '0;
      rows_kept <= '0;
      err_tlast <= 1'b0;
    end else if (pass_start) begin
      wr_bank   <= 1'b0;
      rd_bank   <= 1'b0;
      bank_full <= '0;
      wcol      <= '0;
      cnt       <= '0;
      rows_kept <= '0;
      err_tlast <= 1'b0;
      state     <= (!mode_right_ref && lr_enable) ? ((HALF > 0) ? DL_SKIP : DL_FILL)
                                                  : DL_IDLE;
    end else begin
      // rilascio della riga letta (lato sequencer)
      if (row_release && bank_full[rd_bank]) begin
        bank_full[rd_bank] <= 1'b0;
        rd_bank            <= !rd_bank;
      end

      case (state)
        DL_IDLE: ;

        DL_SKIP: if (beat) begin
          if (s_axis_tlast) begin                // TLAST troppo presto
            err_tlast <= 1'b1;
            state     <= DL_IDLE;
          end else if (cnt == CW'(SKIP_W - 1)) begin
            cnt   <= '0;
            state <= DL_FILL;
          end else begin
            cnt <= cnt + 1'b1;
          end
        end

        DL_FILL: if (beat) begin
          if (wcol == AW'(W - 1)) begin
            wcol               <= '0;
            bank_full[wr_bank] <= 1'b1;
            wr_bank            <= !wr_bank;
            rows_kept          <= rows_kept + 1'b1;
            if (rows_kept == KEEP_ROWS - 1) begin  // ultima riga utile
              if (HALF == 0) begin
                if (!s_axis_tlast) err_tlast <= 1'b1;
                done  <= 1'b1;
                state <= DL_IDLE;
              end else begin
                if (s_axis_tlast) err_tlast <= 1'b1;
                state <= DL_TAIL;
              end
            end else begin
              if (s_axis_tlast) begin
                err_tlast <= 1'b1;
                state     <= DL_IDLE;
              end else if (bank_full[!wr_bank] &&
                           !(row_release && rd_bank == !wr_bank)) begin
                state <= DL_WAIT;                  // entrambi i banchi pieni
              end
            end
          end else begin
            wcol <= wcol + 1'b1;
            if (s_axis_tlast) begin
              err_tlast <= 1'b1;
              state     <= DL_IDLE;
            end
          end
        end else if (bank_full[wr_bank]) begin
          state <= DL_WAIT;
        end

        DL_WAIT: if (!bank_full[wr_bank] ||
                     (row_release && rd_bank == wr_bank)) begin
          state <= DL_FILL;
        end

        DL_TAIL: if (beat) begin
          if (cnt == CW'(SKIP_W - 1)) begin
            if (!s_axis_tlast) err_tlast <= 1'b1;  // TLAST deve essere sull'ultima
            cnt   <= '0;
            done  <= 1'b1;
            state <= DL_IDLE;
          end else begin
            if (s_axis_tlast) begin
              err_tlast <= 1'b1;
              done      <= 1'b1;
              state     <= DL_IDLE;
            end
            cnt <= cnt + 1'b1;
          end
        end

        default: state <= DL_IDLE;
      endcase
    end
  end

  // ---------------------------------------------------------------------------
  // Scrittura in memoria (processo separato, senza reset: inferenza BRAM)
  // ---------------------------------------------------------------------------
  wire mem_we = (state == DL_FILL) && beat && !rst && !pass_start;

  always_ff @(posedge clk) begin
    if (mem_we) mem[{wr_bank, wcol}] <= s_axis_tdata;
  end

  // ---------------------------------------------------------------------------
  // Lettura: latenza 2 (indirizzo registrato, uscita registrata)
  // ---------------------------------------------------------------------------
  logic [AW-1:0] ra;
  logic          rbank;
  logic          ren;

  always_ff @(posedge clk) begin
    ren   <= rd_en;
    ra    <= rd_addr;
    rbank <= rd_bank;
    if (ren) rd_data <= mem[{rbank, ra}];
  end

  always_ff @(posedge clk) begin
    if (rst || pass_start)                  err_underrun <= 1'b0;
    else if (rd_en && !bank_full[rd_bank])  err_underrun <= 1'b1;
  end

endmodule : dr_loader
