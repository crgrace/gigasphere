//==============================================================================
// Module: dnl_dither_gen
// Description: Synthesizable multi-tier DNL dither generator for pipelined ADCs.
//              Uses a 32-bit Galois LFSR (x^32 + x^22 + x^2 + x + 1) to produce:
//                - Uncorrelated 4-bit threshold dither for Stages 0, 1, 2
//                - 4-bit subtractive MDAC dither code (gated by sub_dither_en)
//                - 10-bit zero-mean TPDF digital rounding dither (u1 - u2)
//              Automatically forces deterministic zero outputs when cal_busy
//              is high or dither_en is low.
//==============================================================================
module dnl_dither_gen #(
    parameter logic [31:0] SEED_INIT = 32'hA5C3_F19D,
    parameter int          DATA_W    = 24,
    parameter int          OUT_W     = 14
) (
    output logic [3:0]              th_dith_s0,
    output logic [3:0]              th_dith_s1,
    output logic [3:0]              th_dith_s2,
    output logic [3:0]              sub_dith_code,
    output logic signed [OUT_W-1:0] adc_out_rounded,
    input  logic signed [DATA_W-1:0] adc_word_24b,
    input  logic                     dither_en,
    input  logic                     th_dither_en,
    input  logic                     sub_dither_en,
    input  logic                     tpdf_dither_en,
    input  logic                     cal_busy,
    input  logic                     clk,
    input  logic                     reset_n
);

    localparam int FRAC_W = DATA_W - OUT_W; // 10 fractional bits for 24b -> 14b

    logic [31:0]               lfsr_q;
    logic                      active_th;
    logic                      active_sub;
    logic                      active_tpdf;
    logic signed [FRAC_W:0]    tpdf_noise;   // [-2^(FRAC_W-1), +2^(FRAC_W-1)-1] (~1 LSBpp TPDF)
    logic signed [DATA_W:0]    sum_ext;
    logic signed [OUT_W-1:0]   shifted;
    logic signed [DATA_W:0]    max_pos_ext;
    logic signed [DATA_W:0]    min_neg_ext;

    // 32-bit maximal-length Galois LFSR
    always_ff @(posedge clk or negedge reset_n) begin : lfsr_seq
        if (!reset_n) begin
            lfsr_q <= (SEED_INIT == 32'd0) ? 32'h0000_0001 : SEED_INIT;
        end else if (dither_en && !cal_busy) begin
            if (lfsr_q[0]) begin
                lfsr_q <= (lfsr_q >> 1) ^ 32'h8020_0003;
            end else begin
                lfsr_q <= (lfsr_q >> 1);
            end
        end
    end : lfsr_seq

    always_comb begin : dither_comb
        active_th     = dither_en && th_dither_en   && !cal_busy;
        active_sub    = dither_en && sub_dither_en  && !cal_busy;
        active_tpdf   = dither_en && tpdf_dither_en && !cal_busy;

        th_dith_s0    = active_th  ? lfsr_q[3:0]   : 4'd0;
        th_dith_s1    = active_th  ? lfsr_q[7:4]   : 4'd0;
        th_dith_s2    = active_th  ? lfsr_q[11:8]  : 4'd0;
        sub_dith_code = active_sub ? lfsr_q[15:12] : 4'd0;

        // Zero-mean Triangular PDF dither spanning [-1, +1] LSB_OUT using two
        // uncorrelated FRAC_W-bit slices (u1 - u2) from upper LFSR bits.
        if (active_tpdf) begin
            tpdf_noise = signed'({1'b0, lfsr_q[25:16]}) - signed'({1'b0, {lfsr_q[31:26], lfsr_q[19:16] ^ 4'hA}});
        end else begin
            // Standard round-to-nearest (+0.5 LSB) when TPDF dither disabled
            tpdf_noise = (FRAC_W + 1)'(1 << (FRAC_W - 1));
        end

        // Saturating arithmetic right-shift down to OUT_W bits
        sum_ext     = {adc_word_24b[DATA_W-1], adc_word_24b}
                    + {{(DATA_W - FRAC_W){tpdf_noise[FRAC_W]}}, tpdf_noise};
        max_pos_ext = {2'b00, {(OUT_W - 1){1'b1}}, {FRAC_W{1'b1}}};
        min_neg_ext = {2'b11, {(OUT_W - 1){1'b0}}, {FRAC_W{1'b0}}};

        if (sum_ext > max_pos_ext) begin
            shifted = {1'b0, {(OUT_W - 1){1'b1}}};
        end else if (sum_ext < min_neg_ext) begin
            shifted = {1'b1, {(OUT_W - 1){1'b0}}};
        end else begin
            shifted = sum_ext[DATA_W-1:FRAC_W];
        end
        adc_out_rounded = shifted;
    end : dither_comb

endmodule : dnl_dither_gen
