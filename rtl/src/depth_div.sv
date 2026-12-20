// =============================================================================
//  depth_div.sv
//
//  Converte la mappa di disparita' in profondita' (report sez. 8.6:
//  "depth is fx*B / disparity"). Si inserisce tra pixel_decision e
//  out_formatter, quindi lavora sulle stesse parole della disparity map.
//
//  Ingresso: parola di disparita' in 1/8 di pixel (0xFFFF = non valida).
//  Poiche' disparita'[px] = word / 8:
//        depth = fx*B / (word/8) = 8*fx*B / word = K / word
//  con K = 8 * fx[px, focale scalata] * B[unita' di uscita], da registro.
//  Arrotondamento al piu' vicino: depth = floor((K + floor(word/2)) / word).
//
//  Uscita (16 bit):
//    0xFFFF              parola non valida in ingresso, o disparita' 0
//    1..0xFFFE           profondita' (saturata a 0xFFFE)
//    bypass              pass R (mappa intera per il left-right check) o
//                        depth_en = 0: la parola passa invariata
//
//  Divisore restoring completamente pipelined: un bit di quoziente per stadio,
//  un ingresso per clock, latenza fissa LATENCY = NQ + 2 = 35 clock.
// =============================================================================
`timescale 1ns/1ps

module depth_div
  import zncc_pkg::*;
#(
  parameter int UW = 1
)(
  input  logic              clk,
  input  logic              rst,

  input  logic              depth_en,        // 1 = profondita', 0 = disparita'
  input  logic              mode_right_ref,  // pass R: sempre bypass
  input  logic [31:0]       k_num,           // K = 8 * fx * B

  input  logic              in_valid,
  input  logic [WORD_W-1:0] in_word,
  input  logic [UW-1:0]     in_user,

  output logic              out_valid,
  output logic [WORD_W-1:0] out_word,
  output logic [UW-1:0]     out_user
);

  localparam int NQ      = 33;               // bit di dividendo/quoziente (K + word/2 < 2^33)
  localparam int RW      = WORD_W + 1;       // resto parziale
  localparam int LATENCY = NQ + 2;
  localparam logic [WORD_W-1:0] DEPTH_MAX = 16'hFFFE;

  // stato di ogni stadio s = 0..NQ
  logic [NQ-1:0]     num  [0:NQ];            // dividendo
  logic [NQ-1:0]     quo  [0:NQ];            // quoziente parziale
  logic [RW-1:0]     rem  [0:NQ];            // resto parziale
  logic [WORD_W-1:0] dv   [0:NQ];            // divisore
  logic [WORD_W-1:0] wrd  [0:NQ];            // parola originale (bypass)
  logic              byp  [0:NQ];
  logic              inv  [0:NQ];
  logic              vld  [0:NQ];
  logic [UW-1:0]     usr  [0:NQ];

  always_ff @(posedge clk) begin
    // -------------------------------------------------------------------------
    // stadio 0: preparazione
    // -------------------------------------------------------------------------
    begin
      logic is_inv;
      is_inv  = (in_word == INVALID_WORD) || (in_word == '0);
      num[0] <= NQ'(k_num) + NQ'(in_word >> 1);
      quo[0] <= '0;
      rem[0] <= '0;
      dv[0]  <= is_inv ? WORD_W'(1) : in_word;
      wrd[0] <= in_word;
      byp[0] <= !depth_en || mode_right_ref;
      inv[0] <= is_inv;
      usr[0] <= in_user;
      vld[0] <= rst ? 1'b0 : in_valid;
    end

    // -------------------------------------------------------------------------
    // stadi 1..NQ: un bit di quoziente ciascuno (dal piu' significativo)
    // -------------------------------------------------------------------------
    for (int s = 1; s <= NQ; s++) begin
      logic [RW-1:0] r;
      r = {rem[s-1][RW-2:0], num[s-1][NQ-s]};
      if (r >= RW'(dv[s-1])) begin
        rem[s] <= r - RW'(dv[s-1]);
        quo[s] <= quo[s-1] | (NQ'(1) << (NQ - s));
      end else begin
        rem[s] <= r;
        quo[s] <= quo[s-1];
      end
      num[s] <= num[s-1];
      dv[s]  <= dv[s-1];
      wrd[s] <= wrd[s-1];
      byp[s] <= byp[s-1];
      inv[s] <= inv[s-1];
      usr[s] <= usr[s-1];
      vld[s] <= rst ? 1'b0 : vld[s-1];
    end

    // -------------------------------------------------------------------------
    // uscita: bypass, non valido, saturazione
    // -------------------------------------------------------------------------
    if (byp[NQ])
      out_word <= wrd[NQ];
    else if (inv[NQ])
      out_word <= INVALID_WORD;
    else if (quo[NQ] > NQ'(DEPTH_MAX))
      out_word <= DEPTH_MAX;
    else
      out_word <= WORD_W'(quo[NQ]);
    out_user  <= usr[NQ];
    out_valid <= rst ? 1'b0 : vld[NQ];
  end

endmodule : depth_div
