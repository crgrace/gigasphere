//==============================================================================
// Module: pwl_nl_corr
// Description: Synthesizable Mode 0 per-channel odd-polynomial nonlinear
//              correction block (3-stage pipelined):
//                y = clamp(d_lin / 2^22, -1, +1)  in sQ1.11
//                delta = (c3*y^3 + c5*y^5 + c7*y^7) scaled to 24-bit d_lin
//                d_corr = d_lin_d3 + delta
//              Exact combinational bypass when en == 0.
//==============================================================================
module pwl_nl_corr #(
    parameter int DATA_WIDTH = 24
) (
    output logic signed [DATA_WIDTH-1:0] d_corr,
    input  logic                         en,
    input  logic        [3:0]            nl_cal_stages,
    input  logic signed [15:0]           c3_q14,   // sQ1.14 coeff (LSB_14 scale)
    input  logic signed [15:0]           c5_q14,
    input  logic signed [15:0]           c7_q14,
    input  logic signed [DATA_WIDTH-1:0] d_lin,
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    // Normalize d_lin (full scale = +/-2^22) to sQ1.11 y in [-2048, +2047]
    logic signed [11:0]           y_q11;
    logic signed [11:0]           y2_comb;
    logic signed [11:0]           y2_d1, y3_d1;
    logic signed [11:0]           y5_comb, y7_comb;
    logic signed [DATA_WIDTH-1:0] d_d1, d_d2, d_d3;
    logic signed [31:0]           poly_q14;
    logic signed [DATA_WIDTH-1:0] delta_dlin;
    logic signed [DATA_WIDTH-1:0] corr_reg;

    always_comb begin
        logic signed [DATA_WIDTH-1:0] shifted;
        shifted = d_lin >>> 11; // 2^22 / 2^11 = 2^11 (2048)
        if (shifted > 24'sd2047)       y_q11 =  12'sd2047;
        else if (shifted < -24'sd2048) y_q11 = -12'sd2048;
        else                           y_q11 = shifted[11:0];

        y2_comb = 12'((24'(y_q11) * 24'(y_q11)) >>> 11);
        y5_comb = 12'((24'(y3_d1) * 24'(y2_d1)) >>> 11);
        y7_comb = 12'((24'(y5_comb) * 24'(y2_d1)) >>> 11);

        // Scale poly_q14 (units of LSB_14 * 2^14) to DATA_WIDTH (1 LSB_14 = 2^9 counts):
        // shift right by (14 - 9) = 5 bits
        delta_dlin = DATA_WIDTH'(poly_q14 >>> 5);
        d_corr     = (en && (nl_cal_stages != 4'd0)) ? corr_reg : d_lin;
    end

    always_ff @(posedge clk or negedge reset_n) begin : pipe_seq
        if (!reset_n) begin
            y2_d1    <= 12'sd0;
            y3_d1    <= 12'sd0;
            d_d1     <= '0;
            d_d2     <= '0;
            d_d3     <= '0;
            poly_q14 <= 32'sd0;
            corr_reg <= '0;
        end else if (en && (nl_cal_stages != 4'd0)) begin
            // Pipe stage 1: capture y^2, y^3, d_lin
            y2_d1    <= y2_comb;
            y3_d1    <= 12'((24'(y2_comb) * 24'(y_q11)) >>> 11);
            d_d1     <= d_lin;
            // Pipe stage 2: evaluate odd polynomial sum at aligned d_d1
            d_d2     <= d_d1;
            poly_q14 <= ((32'(c3_q14) * 32'(y3_d1))   >>> 11)
                      + ((32'(c5_q14) * 32'(y5_comb)) >>> 11)
                      + ((32'(c7_q14) * 32'(y7_comb)) >>> 11);
            // Pipe stage 3: add delta to aligned d_d2
            d_d3     <= d_d2;
            corr_reg <= d_d2 + delta_dlin;
        end else begin
            corr_reg <= d_lin;
        end
    end : pipe_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && (!en || (nl_cal_stages == 4'd0))) begin
            assert (d_corr === d_lin)
                else $error("pwl_nl_corr: bypass identity violated");
        end
    end
`endif

endmodule : pwl_nl_corr
