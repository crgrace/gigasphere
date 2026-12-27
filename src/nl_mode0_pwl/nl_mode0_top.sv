//==============================================================================
// Module: nl_mode0_top
// Description: Self-contained Mode 0 Nonlinear Calibration Subsystem (PWL OTA)
//              combining pwl_cal_ctrl, pwl_ml_lut, and NUM_CHANNELS x
//              pwl_nl_corr pipelines. Completely isolated from Mode 1.
//==============================================================================
module nl_mode0_top #(
    parameter int NUM_CHANNELS = 16,
    parameter int DATA_WIDTH   = 24
) (
    output logic signed [DATA_WIDTH-1:0] d_out [0:NUM_CHANNELS-1],
    output logic                         busy,
    output logic                         done,
    output logic                         sat_warn,
    input  logic                         corr_en,
    input  logic                         cal_start,
    input  logic        [3:0]            nl_cal_stages,
    input  logic        [NUM_CHANNELS-1:0] ch_mask,
    input  logic        [15:0]           rho_clamp_hi,
    input  var logic signed [DATA_WIDTH-1:0] d_lin  [0:NUM_CHANNELS-1],
    input  var logic signed [23:0]           j_qtr  [0:NUM_CHANNELS-1],
    input  var logic signed [23:0]           j_zero [0:NUM_CHANNELS-1],
    input  logic                         lut_wr_en,
    input  logic        [3:0]            lut_wr_idx,
    input  logic        [15:0]           lut_wr_rho,
    input  logic signed [15:0]           lut_wr_c3,
    input  logic signed [15:0]           lut_wr_c5,
    input  logic signed [15:0]           lut_wr_c7,
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic signed [15:0] ch_c3 [0:NUM_CHANNELS-1];
    logic signed [15:0] ch_c5 [0:NUM_CHANNELS-1];
    logic signed [15:0] ch_c7 [0:NUM_CHANNELS-1];

    pwl_cal_ctrl #(
        .NUM_CHANNELS (NUM_CHANNELS)
    ) u_ctrl (
        .busy         (busy),
        .done         (done),
        .sat_warn     (sat_warn),
        .ch_c3        (ch_c3),
        .ch_c5        (ch_c5),
        .ch_c7        (ch_c7),
        .start        (cal_start),
        .ch_mask      (ch_mask),
        .rho_clamp_hi (rho_clamp_hi),
        .j_qtr        (j_qtr),
        .j_zero       (j_zero),
        .lut_wr_en    (lut_wr_en),
        .lut_wr_idx   (lut_wr_idx),
        .lut_wr_rho   (lut_wr_rho),
        .lut_wr_c3    (lut_wr_c3),
        .lut_wr_c5    (lut_wr_c5),
        .lut_wr_c7    (lut_wr_c7),
        .clk          (clk),
        .reset_n      (reset_n)
    );

    genvar ch;
    generate
        for (ch = 0; ch < NUM_CHANNELS; ch++) begin : gen_corr
            pwl_nl_corr #(
                .DATA_WIDTH (DATA_WIDTH)
            ) u_corr (
                .d_corr        (d_out[ch]),
                .en            (corr_en),
                .nl_cal_stages (nl_cal_stages),
                .c3_q14        (ch_c3[ch]),
                .c5_q14        (ch_c5[ch]),
                .c7_q14        (ch_c7[ch]),
                .d_lin         (d_lin[ch]),
                .clk           (clk),
                .reset_n       (reset_n)
            );
        end : gen_corr
    endgenerate

endmodule : nl_mode0_top
