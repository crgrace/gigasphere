//==============================================================================
// Module: nl_poly_corrector
// Description: Sample-rate parallel odd-polynomial (c3*y^3 + c5*y^5 + c7*y^7)
//              nonlinear OTA compression corrector for front-end Stages 0..3.
//              Aligns per-stage selected weights w(s, d_s) with the end of the
//              correction_logic pipeline, computes partial backend sums B_s,
//              normalizes by scale_{s+1} = w2[s+1] - w0[s+1], and adds
//              delta_0 + delta_1 + delta_2 + delta_3 to sum_lin.
//==============================================================================
module nl_poly_corrector #(
    parameter int NUM_STAGES = 18,
    parameter int DATA_WIDTH = 24,
    parameter int NL_STAGES  = 4
) (
    output logic [DATA_WIDTH-1:0] sum_corr,
    input  logic [DATA_WIDTH-1:0] sum_lin,
    input  var logic [DATA_WIDTH-1:0] w0 [0:NUM_STAGES-1],
    input  var logic [DATA_WIDTH-1:0] w2 [0:NUM_STAGES-1],
    input  logic [0:NUM_STAGES-1] msb,
    input  logic [0:NUM_STAGES-1] lsb,
    input  logic                  nl_corr_en,
    input  logic [3:0]            nl_stage_en,
    input  logic [47:0]           nl_c3_pk,
    input  logic [47:0]           nl_c5_pk,
    input  logic [47:0]           nl_c7_pk,
    input  logic                  clk1,
    input  logic                  clk2,
    input  logic                  reset_n
);

    // Track per-stage selected weights through the exact alternating clk2/clk1
    // pipeline registers used by correction_logic so w_aligned[s] matches sum_lin.
    logic [DATA_WIDTH-1:0] w_pipe [0:NL_STAGES-1][0:NUM_STAGES-1];

    genvar s, p;
    generate
        for (s = 0; s < NL_STAGES; s++) begin : gen_w_delay
            if (s < NUM_STAGES) begin : gen_active_s
                for (p = s; p < NUM_STAGES; p++) begin : gen_pipe
                    logic pclk;
                    assign pclk = (p % 2 == 0) ? clk2 : clk1;

                    if (p == s) begin : gen_tap0
                        always_ff @(posedge pclk or negedge reset_n) begin
                            if (!reset_n) begin
                                w_pipe[s][p] <= '0;
                            end else begin
                                unique case ({msb[s], lsb[s]})
                                    2'b00:   w_pipe[s][p] <= w0[s];
                                    2'b10:   w_pipe[s][p] <= w2[s];
                                    default: w_pipe[s][p] <= '0;
                                endcase
                            end
                        end
                    end else begin : gen_tapn
                        always_ff @(posedge pclk or negedge reset_n) begin
                            if (!reset_n) begin
                                w_pipe[s][p] <= '0;
                            end else begin
                                w_pipe[s][p] <= w_pipe[s][p-1];
                            end
                        end
                    end
                end
            end
        end
    endgenerate

    // Parallel odd-polynomial evaluation (Q0.14 coefficients, exact integer math)
    always_comb begin : poly_eval
        logic signed [DATA_WIDTH-1:0] total_delta;
        logic signed [DATA_WIDTH-1:0] b_sum;
        logic signed [DATA_WIDTH:0]   scale_s;
        logic signed [63:0]           y_q14, y2, y3, y5, y7;
        logic [11:0]                  c3_s, c5_s, c7_s;
        logic signed [63:0]           poly_q14, delta_s;

        total_delta = '0;
        b_sum       = signed'(sum_lin);

        if (nl_corr_en) begin
            for (int k = 0; k < NL_STAGES; k++) begin
                if ((k + 1) < NUM_STAGES) begin
                    b_sum = b_sum - signed'(w_pipe[k][NUM_STAGES-1]);
                    c3_s  = nl_c3_pk[k*12 +: 12];
                    c5_s  = nl_c5_pk[k*12 +: 12];
                    c7_s  = nl_c7_pk[k*12 +: 12];
                    if (nl_stage_en[k] && ((c3_s != 12'd0) || (c5_s != 12'd0) || (c7_s != 12'd0))) begin
                        scale_s = signed'({w2[k+1][DATA_WIDTH-1], w2[k+1]})
                                - signed'({w0[k+1][DATA_WIDTH-1], w0[k+1]});
                        if (scale_s > 0) begin
                            // y in Q1.14 signed clamped to [-1.0, +1.0]
                            y_q14 = (64'(b_sum) <<< 14) / 64'(scale_s);
                            if (y_q14 >  64'sd16384) y_q14 =  64'sd16384;
                            if (y_q14 < -64'sd16384) y_q14 = -64'sd16384;
                            y2 = (y_q14 * y_q14) >>> 14;
                            y3 = (y2    * y_q14) >>> 14;
                            y5 = (y3    * y2)    >>> 14;
                            y7 = (y5    * y2)    >>> 14;
                            // c3, c5, c7 are Q0.14 unsigned
                            poly_q14 = ((64'(c3_s) * y3)
                                      + (64'(c5_s) * y5)
                                      + (64'(c7_s) * y7)) >>> 14;
                            delta_s = (poly_q14 * 64'(scale_s)) >>> 14;
                            total_delta = total_delta + DATA_WIDTH'(delta_s);
                        end
                    end
                end
            end
        end

        sum_corr = sum_lin + total_delta;
    end : poly_eval

endmodule : nl_poly_corrector
