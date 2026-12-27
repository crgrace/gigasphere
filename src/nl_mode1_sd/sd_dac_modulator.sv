//==============================================================================
// Module: sd_dac_modulator
// Description: Synthesizable 18-bit programmable 1st/2nd-order CIFB digital
//              Sigma-Delta modulator with 1-bit output, 24-bit maximal-length
//              LFSR TPDF dither, saturation guards, and overflow warning flag.
//
//              Modes (order_sel):
//                0 : 1st-order error-feedback/integrator modulator.
//                    Unconditionally stable for |u| <= 0.99999.
//                1 : Gain-scaled 2nd-order CIFB modulator (Schreier-Temes
//                    a1 = 0.5, b1 = 0.5, a2 = 1.0, b2 = 0.5). Uses 1 extra
//                    fractional bit internally (x2 scaling) so all >>> 1
//                    shifts are exact with zero truncation DC offset.
//                    Stable with low idle-tone ripple for |u| <= 0.90.
//                    (For DC targets above |u| = 0.90, use order_sel = 0.)
//
//              TPDF Dither (dither_en, dither_bits[1:0]):
//                Injected at the quantizer input so it is noise-shaped by the
//                NTF with zero DC offset. Uses two uncorrelated slices of the
//                24-bit Fibonacci LFSR (x^24 + x^23 + x^22 + x^17 + 1).
//                  2'd0 : 1-bit TPDF ([-1,  +1] code LSBs)
//                  2'd1 : 2-bit TPDF ([-3,  +3] code LSBs)
//                  2'd2 : 3-bit TPDF ([-7,  +7] code LSBs)
//                  2'd3 : 4-bit TPDF ([-15, +15] code LSBs)
//==============================================================================
module sd_dac_modulator #(
    parameter int IN_WIDTH = 18
) (
    output logic                       sd_bit_out,  // 1-bit oversampled DAC bitstream
    output logic                       ovf_warn,    // Integrator excursion warning (> 8*FS)
    input  logic                       en,          // Enable modulator (0 holds reset)
    input  logic                       clk_en = 1'b1, // Step enable (0 holds state for driver BBM/RZ)
    input  logic signed [IN_WIDTH-1:0] code_in,     // Signed DC target [-2^(W-1), +2^(W-1)-1]
    input  logic                       order_sel = 1'b0, // 0: 1st-order, 1: 2nd-order CIFB
    input  logic                       dither_en = 1'b1, // 1: enable TPDF quantizer dither
    input  logic        [1:0]          dither_bits = 2'd1, // 0..3 -> 1..4-bit TPDF difference
    input  logic                       clk,
    input  logic                       reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    // Internal x2 scaling adds 1 LSB below code_in LSB so >>> 1 is exact.
    // ACC_W = IN_WIDTH + 7 gives +/- 64 * FS accumulator span:
    //   FB_MAG     = 2^IN_WIDTH        (represents 1.0 FS)
    //   OVF_THRESH = 8 * FB_MAG        (warning threshold)
    //   SAT_LIMIT  = 16 * FB_MAG       (hard clamp, prevents wraparound)
    localparam int ACC_W = IN_WIDTH + 7;
    localparam logic signed [ACC_W-1:0] FB_POS     =  (ACC_W'(1) <<< IN_WIDTH);
    localparam logic signed [ACC_W-1:0] FB_NEG     = -(ACC_W'(1) <<< IN_WIDTH);
    localparam logic signed [ACC_W-1:0] OVF_THRESH =  (ACC_W'(1) <<< (IN_WIDTH + 3));
    localparam logic signed [ACC_W-1:0] SAT_POS    =  (ACC_W'(1) <<< (IN_WIDTH + 4));
    localparam logic signed [ACC_W-1:0] SAT_NEG    = -(ACC_W'(1) <<< (IN_WIDTH + 4));
    localparam logic        [23:0]      LFSR_SEED  = 24'hACE15A;

    logic signed [ACC_W-1:0] int1, int2;
    logic        [23:0]      lfsr;

    logic signed [ACC_W-1:0] x_ext;
    logic signed [ACC_W-1:0] tpdf_raw;
    logic signed [ACC_W-1:0] dither;
    logic signed [ACC_W-1:0] q_in;
    logic                    q_bit;
    logic signed [ACC_W-1:0] fb_val;
    logic signed [ACC_W-1:0] int1_raw, int2_raw;
    logic signed [ACC_W-1:0] int1_next, int2_next;
    logic                    ovf_next;

    // Helper: signed clamp to [SAT_NEG, SAT_POS] to guarantee no wraparound
    function automatic logic signed [ACC_W-1:0] sat_acc(
        input logic signed [ACC_W-1:0] val
    );
        if (val > SAT_POS) begin
            return SAT_POS;
        end else if (val < SAT_NEG) begin
            return SAT_NEG;
        end else begin
            return val;
        end
    endfunction

    always_comb begin : sd_comb
        // Sign-extend input and shift left by 1 (x2 internal units -> lossless >>> 1)
        x_ext = {{(ACC_W - IN_WIDTH - 1){code_in[IN_WIDTH-1]}}, code_in, 1'b0};

        // Zero-mean TPDF dither from two uncorrelated 24-bit LFSR slices
        unique case (dither_bits)
            2'd0:    tpdf_raw = ACC_W'(signed'({1'b0, lfsr[0]}))   - ACC_W'(signed'({1'b0, lfsr[12]}));
            2'd1:    tpdf_raw = ACC_W'(signed'({1'b0, lfsr[1:0]})) - ACC_W'(signed'({1'b0, lfsr[13:12]}));
            2'd2:    tpdf_raw = ACC_W'(signed'({1'b0, lfsr[2:0]})) - ACC_W'(signed'({1'b0, lfsr[14:12]}));
            default: tpdf_raw = ACC_W'(signed'({1'b0, lfsr[3:0]})) - ACC_W'(signed'({1'b0, lfsr[15:12]}));
        endcase
        dither = dither_en ? (tpdf_raw <<< 1) : '0;

        // Quantizer & feedback
        q_in   = (order_sel ? int2 : int1) + dither;
        q_bit  = ~q_in[ACC_W-1]; // 1 if >= 0, 0 if < 0
        fb_val = q_bit ? FB_POS : FB_NEG;

        // Next integrator states (exact arithmetic shifts in x2 units)
        if (!order_sel) begin
            // 1st-order: unconditionally stable across full [-1, +1) range
            int1_raw = int1 + x_ext - fb_val;
            int2_raw = '0;
        end else begin
            // Gain-scaled 2nd-order CIFB:
            //   int1[n+1] = int1[n] + 0.5*(x[n] - fb[n])
            //   int2[n+1] = int2[n] + int1[n+1] - 0.5*fb[n]
            // Unity DC STF, NTF(z) = (1-z^-1)^2 / (1 - z^-1 + 0.5*z^-2), poles |z|=0.707
            int1_raw = int1 + ((x_ext - fb_val) >>> 1);
            int2_raw = int2 + int1_raw - (fb_val >>> 1);
        end

        ovf_next  = (int1_raw > OVF_THRESH) || (int1_raw < -OVF_THRESH) ||
                    (int2_raw > OVF_THRESH) || (int2_raw < -OVF_THRESH);
        int1_next = sat_acc(int1_raw);
        int2_next = sat_acc(int2_raw);
    end : sd_comb

    always_ff @(posedge clk or negedge reset_n) begin : sd_seq
        if (!reset_n) begin
            int1       <= '0;
            int2       <= '0;
            lfsr       <= LFSR_SEED;
            sd_bit_out <= 1'b0;
            ovf_warn   <= 1'b0;
        end else if (!en) begin
            int1       <= '0;
            int2       <= '0;
            sd_bit_out <= 1'b0;
            ovf_warn   <= 1'b0;
        end else if (clk_en) begin
            int1       <= int1_next;
            int2       <= int2_next;
            sd_bit_out <= q_bit;
            ovf_warn   <= ovf_next;
            // Maximal-length 24-bit Fibonacci LFSR: x^24 + x^23 + x^22 + x^17 + 1
            lfsr       <= {lfsr[22:0], lfsr[23] ^ lfsr[22] ^ lfsr[21] ^ lfsr[16]};
        end
    end : sd_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin : sd_assert
        if (reset_n) begin
            assert (!$isunknown(sd_bit_out))
                else $error("sd_dac_modulator: X/Z detected on sd_bit_out");
            assert (!$isunknown(ovf_warn))
                else $error("sd_dac_modulator: X/Z detected on ovf_warn");
            assert (lfsr != 24'h000000)
                else $error("sd_dac_modulator: 24-bit LFSR locked at all-zero state");
            if (en) begin
                assert (int1 >= SAT_NEG && int1 <= SAT_POS)
                    else $error("sd_dac_modulator: int1 exceeded saturation bounds");
                assert (int2 >= SAT_NEG && int2 <= SAT_POS)
                    else $error("sd_dac_modulator: int2 exceeded saturation bounds");
                // Ensure no signed wraparound relative to expected adder headroom
                assert ((int1_raw >= -(ACC_W'(1) <<< (ACC_W-2))) &&
                        (int1_raw <=  (ACC_W'(1) <<< (ACC_W-2))))
                    else $error("sd_dac_modulator: int1_raw approached wraparound");
                assert ((int2_raw >= -(ACC_W'(1) <<< (ACC_W-2))) &&
                        (int2_raw <=  (ACC_W'(1) <<< (ACC_W-2))))
                    else $error("sd_dac_modulator: int2_raw approached wraparound");
            end
        end
    end : sd_assert
`endif

endmodule : sd_dac_modulator
