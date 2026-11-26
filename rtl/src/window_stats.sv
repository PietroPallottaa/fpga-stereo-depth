`timescale 1ns / 1ps
// ============================================================================
// window_stats.sv
//
// Streaming 15 x 15 window statistics of one image (instantiate once for the
// left image and once for the right image).  For every input pixel position
// (row r, column c) it produces the statistics of the window CENTRED on pixel
// (r-7, c-7), i.e. the window whose last row/column is the pixel just received:
//
//     S    = sum of the 225 pixels                       (16 bit)
//     SSq  = sum of the 225 squared pixels               (24 bit, internal)
//     V    = N*SSq - S^2   (= N^2 * variance), N = 225   (30 bit)
//     tex  = (V >= cfg_t_tex)                            texture flag
//
// Golden model: ncc_golden._compute_image_statistics
//   (left_window_sum, left_scaled_variance, and the texture test).
//
// Method - column sums (one add and one subtract per pixel):
//   colsum_sum[c] += p_new - p_old          (15 rows, 12 bit)
//   colsum_sq [c] += p_new^2 - p_old^2      (15 rows, 20 bit)
// The 32-bit word {colsum_sq, colsum_sum} of every column lives in a RAM
// (one read, one write per pixel).  The horizontal window is a running sum:
//   hs += new_word(c) - new_word(c-15)
// where new_word(c-15) comes from a 15-stage shift register of the words just
// written (so no second RAM port is needed).
//
// Input conventions (supplied by slot_sequencer / line_delay_15):
//   in_col        column 0 .. IMG_W-1; pixels arrive in raster order
//   in_first_row  1 for every pixel of image row 0 (stale RAM content is ignored)
//   in_p_old      the pixel 15 rows above, and 0 for rows < 15
//
// Outputs are valid for every input pixel, but the window is complete (and the
// result equals the golden model) only when row >= 14 and col >= 14:
//   out_col_ge14 = (col >= 14); the row condition is carried in the tag.
//
// Throughput: one pixel per clock (the design uses one per 8 clocks).
// Latency   : LATENCY = 10 clocks.   All state advances only on valid pixels.
// Resources (Yosys xc7 estimate, before Vivado): 1 RAMB36E1, 3 DSP48E1,
// about 230 LUT + 52 SRL cells (the 15 x 32-bit shift register), about 360 FF.
// ============================================================================
`default_nettype none

module window_stats #(
    parameter IMG_W = 552,
    parameter TAG_W = 1
) (
    input  wire                      clk,
    input  wire                      rst_n,          // synchronous, active low
    input  wire [29:0]               cfg_t_tex,      // texture threshold on V (253125 for 5.0)

    input  wire                      in_valid,
    input  wire [$clog2(IMG_W)-1:0]  in_col,
    input  wire                      in_first_row,
    input  wire [7:0]                in_p_new,
    input  wire [7:0]                in_p_old,
    input  wire [TAG_W-1:0]          in_tag,

    output logic                     out_valid,
    output logic [15:0]              out_sum,        // S
    output logic [29:0]              out_var,        // V = N*SSq - S^2
    output logic                     out_tex,
    output logic                     out_col_ge14,
    output logic [TAG_W-1:0]         out_tag
);

    localparam AW      = $clog2(IMG_W);
    localparam WIN     = 15;
    localparam LATENCY = 10;

    // ---------------------------------------------------------------- column-sum RAM
    // word = {sum of squares[19:0], sum of pixels[11:0]}
    (* ram_style = "block" *) logic [31:0] ram [0:IMG_W-1];
    logic [31:0] ram_q;

    // stage-4 signals (write port), declared here because the RAM uses them
    logic          v4;
    logic [AW-1:0] c4;
    logic [11:0]   nsum4;
    logic [19:0]   nsq4;

    always_ff @(posedge clk) begin
        if (v4) ram[c4] <= {nsq4, nsum4};
        ram_q <= ram[in_col];                    // synchronous read: data in cycle 1
    end

    // ---------------------------------------------------------------- stage r1
    logic              v1, f1;
    logic [AW-1:0]     c1;
    logic [7:0]        pn1, po1;
    logic [TAG_W-1:0]  tg1;

    always_ff @(posedge clk) begin
        if (!rst_n) v1 <= 1'b0; else v1 <= in_valid;
        c1  <= in_col;
        f1  <= in_first_row;
        pn1 <= in_p_new;
        po1 <= in_p_old;
        tg1 <= in_tag;
    end

    // ---------------------------------------------------------------- stage r2
    // squares (DSP), pixel difference, old column word (zero for the first row)
    logic              v2;
    logic [AW-1:0]     c2;
    logic [TAG_W-1:0]  tg2;
    (* use_dsp = "yes" *) logic [15:0] sqn2, sqo2;
    logic [8:0]        dsum2;                    // signed p_new - p_old
    logic [11:0]       osum2;
    logic [19:0]       osq2;

    always_ff @(posedge clk) begin
        if (!rst_n) 
          v2 <= 1'b0; 
        else 
          v2 <= v1;
        c2    <= c1;
        tg2   <= tg1;
        sqn2  <= pn1 * pn1;
        sqo2  <= po1 * po1;
        dsum2 <= {1'b0, pn1} - {1'b0, po1};
        osum2 <= f1 ? 12'd0 : ram_q[11:0];
        osq2  <= f1 ? 20'd0 : ram_q[31:12];
    end

    // ---------------------------------------------------------------- stage r3
    logic              v3;
    logic [AW-1:0]     c3;
    logic [TAG_W-1:0]  tg3;
    logic [16:0]       dsq3;                     // signed p_new^2 - p_old^2
    logic [11:0]       nsum3;
    logic [19:0]       osq3;

    always_ff @(posedge clk) begin
        if (!rst_n) 
          v3 <= 1'b0; 
        else 
          v3 <= v2;
        c3    <= c2;
        tg3   <= tg2;
        dsq3  <= {1'b0, sqn2} - {1'b0, sqo2};
        nsum3 <= ({1'b0, osum2} + {{4{dsum2[8]}}, dsum2});     // 13 bit, result < 4096
        osq3  <= osq2;
    end

    // ---------------------------------------------------------------- stage r4
    // new column word; written back to the RAM from here
    wire [20:0] nsq_calc = {1'b0, osq3} + {{4{dsq3[16]}}, dsq3};
    logic [TAG_W-1:0]  tg4;

    always_ff @(posedge clk) begin
        if (!rst_n) v4 <= 1'b0; else v4 <= v3;
        c4    <= c3;
        tg4   <= tg3;
        nsum4 <= nsum3;
        nsq4  <= nsq_calc[19:0];
    end

    // ---------------------------------------------------------------- stage r5
    // horizontal window: subtract the column word of 15 pixels ago
    logic [31:0] dl [0:WIN-1];                   // shift register of new words
    integer k;
    always_ff @(posedge clk) begin
        if (v4) begin
            dl[0] <= {nsq4, nsum4};
            for (k = 1; k < WIN; k = k + 1) dl[k] <= dl[k-1];
        end
    end

    wire        use_sub   = (c4 >= WIN);         // column c-15 exists in this row
    wire [31:0] dl_out    = dl[WIN-1];
    wire [11:0] sub_sum_c = use_sub ? dl_out[11:0]  : 12'd0;
    wire [19:0] sub_sq_c  = use_sub ? dl_out[31:12] : 20'd0;

    logic              v5;
    logic [AW-1:0]     c5;
    logic [TAG_W-1:0]  tg5;
    logic [12:0]       dsum5;                    // signed
    logic [20:0]       dsq5;                     // signed

    always_ff @(posedge clk) begin
        if (!rst_n) v5 <= 1'b0; else v5 <= v4;
        c5    <= c4;
        tg5   <= tg4;
        dsum5 <= {1'b0, nsum4} - {1'b0, sub_sum_c};
        dsq5  <= {1'b0, nsq4}  - {1'b0, sub_sq_c};
    end

    // ---------------------------------------------------------------- stage r6
    // running horizontal sums (cleared at column 0)
    logic [15:0] hs_sum;
    logic [23:0] hs_sq;
    wire  [15:0] base_sum = (c5 == 0) ? 16'd0 : hs_sum;
    wire  [23:0] base_sq  = (c5 == 0) ? 24'd0 : hs_sq;

    logic              v6;
    logic [AW-1:0]     c6;
    logic [TAG_W-1:0]  tg6;

    always_ff @(posedge clk) begin
        if (!rst_n) v6 <= 1'b0; else v6 <= v5;
        c6  <= c5;
        tg6 <= tg5;
        if (v5) begin
            hs_sum <= base_sum + {{3{dsum5[12]}}, dsum5};
            hs_sq  <= base_sq  + {{3{dsq5[20]}},  dsq5};
        end
    end

    // ---------------------------------------------------------------- stage r7
    // 225*SSq = (SSq << 8) - (SSq << 5) + SSq   (first two terms here), and S^2
    logic              v7;
    logic [AW-1:0]     c7;
    logic [TAG_W-1:0]  tg7;
    logic [31:0]       t7;
    logic [23:0]       sq7;
    logic [15:0]       s7;
    (* use_dsp = "yes" *) logic [31:0] ss7;

    always_ff @(posedge clk) begin
        if (!rst_n) v7 <= 1'b0; else v7 <= v6;
        c7  <= c6;
        tg7 <= tg6;
        t7  <= {hs_sq, 8'b0} - {3'b0, hs_sq, 5'b0};
        sq7 <= hs_sq;
        s7  <= hs_sum;
        ss7 <= hs_sum * hs_sum;
    end

    // ---------------------------------------------------------------- stage r8
    logic              v8;
    logic [AW-1:0]     c8;
    logic [TAG_W-1:0]  tg8;
    logic [31:0]       nssq8, ss8;
    logic [15:0]       s8;

    always_ff @(posedge clk) begin
        if (!rst_n) v8 <= 1'b0; else v8 <= v7;
        c8    <= c7;
        tg8   <= tg7;
        nssq8 <= t7 + {8'b0, sq7};
        ss8   <= ss7;
        s8    <= s7;
    end

    // ---------------------------------------------------------------- stage r9
    logic              v9;
    logic [AW-1:0]     c9;
    logic [TAG_W-1:0]  tg9;
    logic [31:0]       var9;
    logic [15:0]       s9;

    always_ff @(posedge clk) begin
        if (!rst_n) v9 <= 1'b0; else v9 <= v8;
        c9   <= c8;
        tg9  <= tg8;
        var9 <= nssq8 - ss8;
        s9   <= s8;
    end

    // ---------------------------------------------------------------- stage r10 (outputs)
    always_ff @(posedge clk) begin
        if (!rst_n) out_valid <= 1'b0; else out_valid <= v9;
        out_sum      <= s9;
        out_var      <= var9[29:0];
        out_tex      <= (var9[29:0] >= cfg_t_tex);
        out_col_ge14 <= (c9 >= (WIN - 1));
        out_tag      <= tg9;
    end

endmodule

`default_nettype wire
