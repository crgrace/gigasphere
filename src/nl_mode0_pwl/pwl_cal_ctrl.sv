//==============================================================================
// Module: pwl_cal_ctrl
// Description: Synthesizable Mode 0 calibration controller that steps through
//              enabled channels, computes the normalized compression observable
//              rho = (j_qtr - j_zero) / j_qtr via seq_div_64_32, queries
//              pwl_ml_lut, and stores per-channel (c3, c5, c7) coefficients.
//==============================================================================
module pwl_cal_ctrl #(
    parameter int NUM_CHANNELS = 16
) (
    output logic               busy,
    output logic               done,
    output logic               sat_warn,
    output logic signed [15:0] ch_c3 [0:NUM_CHANNELS-1],
    output logic signed [15:0] ch_c5 [0:NUM_CHANNELS-1],
    output logic signed [15:0] ch_c7 [0:NUM_CHANNELS-1],
    input  logic               start,
    input  logic [NUM_CHANNELS-1:0] ch_mask,
    input  logic [15:0]        rho_clamp_hi,
    // Per-channel 2-swing jump measurements (provided by Phase B or bench)
    input  var logic signed [23:0] j_qtr  [0:NUM_CHANNELS-1],
    input  var logic signed [23:0] j_zero [0:NUM_CHANNELS-1],
    // LUT write port passthrough
    input  logic               lut_wr_en,
    input  logic        [3:0]  lut_wr_idx,
    input  logic        [15:0] lut_wr_rho,
    input  logic signed [15:0] lut_wr_c3,
    input  logic signed [15:0] lut_wr_c5,
    input  logic signed [15:0] lut_wr_c7,
    input  logic               clk,
    input  logic               reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    typedef enum logic [2:0] {
        ST_IDLE      = 3'd0,
        ST_CH_SEL    = 3'd1,
        ST_DIV_START = 3'd2,
        ST_DIV_WAIT  = 3'd3,
        ST_LUT_START = 3'd4,
        ST_LUT_WAIT  = 3'd5,
        ST_DONE      = 3'd6
    } state_t;

    state_t state;
    logic [4:0]  ch_idx;
    logic [15:0] rho_q16;

    logic               div_start;
    logic signed [63:0] div_dividend;
    logic signed [31:0] div_divisor;
    logic signed [31:0] div_quotient;
    logic               div_zero, div_busy, div_done;

    logic               lut_start, lut_busy, lut_done, lut_sat;
    logic signed [15:0] lut_c3, lut_c5, lut_c7;

    seq_div_64_32 u_rho_div (
        .quotient (div_quotient),
        .div_zero (div_zero),
        .busy     (div_busy),
        .done     (div_done),
        .start    (div_start),
        .dividend (div_dividend),
        .divisor  (div_divisor),
        .clk      (clk),
        .reset_n  (reset_n)
    );

    pwl_ml_lut u_lut (
        .busy         (lut_busy),
        .done         (lut_done),
        .c3_out       (lut_c3),
        .c5_out       (lut_c5),
        .c7_out       (lut_c7),
        .sat_warn     (lut_sat),
        .start        (lut_start),
        .rho_in       (rho_q16),
        .rho_clamp_hi (rho_clamp_hi),
        .lut_wr_en    (lut_wr_en),
        .lut_wr_idx   (lut_wr_idx),
        .lut_wr_rho   (lut_wr_rho),
        .lut_wr_c3    (lut_wr_c3),
        .lut_wr_c5    (lut_wr_c5),
        .lut_wr_c7    (lut_wr_c7),
        .clk          (clk),
        .reset_n      (reset_n)
    );

    always_comb begin
        div_start = (state == ST_DIV_START);
        lut_start = (state == ST_LUT_START);
        if (int'(ch_idx) < NUM_CHANNELS) begin
            div_dividend = 64'(j_qtr[int'(ch_idx)] - j_zero[int'(ch_idx)]) <<< 16;
            div_divisor  = (j_qtr[int'(ch_idx)] > 24'sd0)
                         ? 32'(j_qtr[int'(ch_idx)])
                         : 32'sd1;
        end else begin
            div_dividend = 64'sd0;
            div_divisor  = 32'sd1;
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin : ctrl_seq
        if (!reset_n) begin
            state    <= ST_IDLE;
            busy     <= 1'b0;
            done     <= 1'b0;
            sat_warn <= 1'b0;
            ch_idx   <= 5'd0;
            rho_q16  <= 16'd0;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                ch_c3[c] <= 16'sd0;
                ch_c5[c] <= 16'sd0;
                ch_c7[c] <= 16'sd0;
            end
        end else begin
            unique case (state)
                ST_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy     <= 1'b1;
                        done     <= 1'b0;
                        sat_warn <= 1'b0;
                        ch_idx   <= 5'd0;
                        state    <= ST_CH_SEL;
                    end
                end

                ST_CH_SEL: begin
                    if (int'(ch_idx) >= NUM_CHANNELS) begin
                        state <= ST_DONE;
                    end else if (ch_mask[int'(ch_idx)]) begin
                        if (j_qtr[int'(ch_idx)] > 24'sd0) begin
                            state <= ST_DIV_START;
                        end else begin
                            // No swing measurement provided -> leave zeroed (safe default)
                            rho_q16 <= 16'd0;
                            state   <= ST_LUT_START;
                        end
                    end else begin
                        ch_idx <= ch_idx + 5'd1;
                    end
                end

                ST_DIV_START: state <= ST_DIV_WAIT;
                ST_DIV_WAIT: begin
                    if (div_done) begin
                        if (div_quotient < 32'sd0)        rho_q16 <= 16'd0;
                        else if (div_quotient > 32'd65535) rho_q16 <= 16'd65535;
                        else                              rho_q16 <= div_quotient[15:0];
                        state <= ST_LUT_START;
                    end
                end

                ST_LUT_START: state <= ST_LUT_WAIT;
                ST_LUT_WAIT: begin
                    if (lut_done) begin
                        ch_c3[int'(ch_idx)] <= lut_c3;
                        ch_c5[int'(ch_idx)] <= lut_c5;
                        ch_c7[int'(ch_idx)] <= lut_c7;
                        sat_warn            <= sat_warn | lut_sat;
                        ch_idx              <= ch_idx + 5'd1;
                        state               <= ST_CH_SEL;
                    end
                end

                ST_DONE: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    if (!start) begin
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end : ctrl_seq

endmodule : pwl_cal_ctrl
