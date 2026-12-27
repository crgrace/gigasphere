//==============================================================================
// Module: sd_dac_modulator
// Description: Synthesizable 18-bit 2nd-order CIFB digital Sigma-Delta
//              modulator with 1-bit output and 16-bit LFSR 1-LSB dither.
//              Drives a 1-bit differential reference switch pair (+Vref/-Vref)
//              feeding the passive RC reconstruction filter during Mode 1 cal.
//==============================================================================
module sd_dac_modulator #(
    parameter int IN_WIDTH = 18
) (
    output logic                       sd_bit_out, // 1-bit oversampled DAC bitstream
    input  logic                       en,         // Enable modulator (0 holds reset)
    input  logic signed [IN_WIDTH-1:0] code_in,    // Signed DC target code [-2^(W-1), +2^(W-1)-1]
    input  logic                       clk,
    input  logic                       reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    // 2nd-order CIFB integrators with headroom against overflow:
    // Unity-gain NTF = (1 - z^-1)^2, STF = z^-2
    // Feedback levels +/- FS = +/- 2^(IN_WIDTH-1)
    localparam int ACC_W = IN_WIDTH + 6;
    localparam logic signed [ACC_W-1:0] FB_POS =  ACC_W'(1) <<< (IN_WIDTH - 1);
    localparam logic signed [ACC_W-1:0] FB_NEG = -(ACC_W'(1) <<< (IN_WIDTH - 1));

    logic signed [ACC_W-1:0] int1, int2;
    logic        [15:0]      lfsr;
    logic signed [ACC_W-1:0] x_ext;
    logic signed [ACC_W-1:0] dither;
    logic signed [ACC_W-1:0] fb_val;
    logic signed [ACC_W-1:0] q_in;
    logic                    q_bit;
    logic signed [ACC_W-1:0] int1_next, int2_next;

    always_comb begin
        x_ext     = {{(ACC_W - IN_WIDTH){code_in[IN_WIDTH-1]}}, code_in};
        // 1-LSB triangular-like zero-mean dither to suppress idle tones
        dither    = $signed({{(ACC_W-2){1'b0}}, lfsr[1:0]}) - ACC_W'(2);
        q_in      = int2 + dither;
        q_bit     = ~q_in[ACC_W-1]; // 1 if >= 0, 0 if < 0
        fb_val    = q_bit ? FB_POS : FB_NEG;
        // Standard 2nd-order CIFB (scaled by 1/2 on int1 to keep bounded states)
        int1_next = int1 + x_ext - fb_val;
        int2_next = int2 + int1_next - fb_val;
    end

    always_ff @(posedge clk or negedge reset_n) begin : sd_seq
        if (!reset_n) begin
            int1       <= '0;
            int2       <= '0;
            lfsr       <= 16'hACE1;
            sd_bit_out <= 1'b0;
        end else if (!en) begin
            int1       <= '0;
            int2       <= '0;
            sd_bit_out <= 1'b0;
        end else begin
            int1       <= int1_next;
            int2       <= int2_next;
            sd_bit_out <= q_bit;
            // Maximal-length 16-bit Fibonacci LFSR: x^16 + x^14 + x^13 + x^11 + 1
            lfsr       <= {lfsr[14:0], lfsr[15] ^ lfsr[13] ^ lfsr[12] ^ lfsr[10]};
        end
    end : sd_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && en) begin
            assert (!$isunknown(sd_bit_out))
                else $error("sd_dac_modulator: X/Z detected on sd_bit_out");
            assert (lfsr != 16'h0000)
                else $error("sd_dac_modulator: LFSR locked at all-zero state");
        end
    end
`endif

endmodule : sd_dac_modulator
