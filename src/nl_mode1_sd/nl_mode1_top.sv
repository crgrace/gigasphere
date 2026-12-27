//==============================================================================
// Module: nl_mode1_top
// Description: Self-contained Mode 1 Nonlinear Calibration Subsystem combining:
//                - 1x shared 18-bit 2nd-order Sigma-Delta DAC modulator
//                - 1x shared Legendre (L2/L3/L5) solver & Horner LUT filler
//                - NUM_CHANNELS x 512x9-bit Delta LUT + sub-LSB bypass adders
//              Completely isolated from Mode 0 (PWL OTA) so either mode can be
//              removed cleanly by dropping its directory / setting its enable param.
//==============================================================================
module nl_mode1_top #(
    parameter int NUM_CHANNELS = 16,
    parameter int DATA_WIDTH   = 24,
    parameter int ADDR_BITS    = 9,
    parameter int DELTA_BITS   = 9
) (
    output logic signed [DATA_WIDTH-1:0] d_out         [0:NUM_CHANNELS-1],
    output logic                         busy,
    output logic                         done,
    output logic                         lut_sat_warn,
    output logic                         sd_dac_bit,
    output logic                         sd_cal_active,
    // Diagnostic coefficients
    output logic signed [31:0]           diag_g0_q16,
    output logic signed [31:0]           diag_g1_q16,
    output logic signed [31:0]           diag_g2_q16,
    output logic signed [31:0]           diag_g3_q16,
    output logic signed [31:0]           diag_g5_q16,
    // Control & data inputs
    input  logic                         corr_en,
    input  logic                         cal_start,
    input  logic        [NUM_CHANNELS-1:0] ch_mask,
    input  logic        [3:0]            n_steps_log2,
    input  logic        [15:0]           n_settle,
    input  logic        [3:0]            avg_log2,
    input  var logic signed [DATA_WIDTH-1:0] d_lin   [0:NUM_CHANNELS-1],
    input  var logic signed [DATA_WIDTH-1:0] fs_half [0:NUM_CHANNELS-1],
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic                         sd_en;
    logic signed [17:0]           sd_code_out;
    logic        [3:0]            lut_wr_ch;
    logic                         lut_wr_en;
    logic        [ADDR_BITS-1:0]  lut_wr_addr;
    logic signed [DELTA_BITS-1:0] lut_wr_data;

    assign sd_cal_active = sd_en;

    sd_dac_modulator #(
        .IN_WIDTH (18)
    ) u_sd_dac (
        .sd_bit_out (sd_dac_bit),
        .en         (sd_en),
        .code_in    (sd_code_out),
        .clk        (clk),
        .reset_n    (reset_n)
    );

    sd_legendre_cal #(
        .NUM_CHANNELS (NUM_CHANNELS),
        .DATA_WIDTH   (DATA_WIDTH),
        .ADDR_BITS    (ADDR_BITS),
        .DELTA_BITS   (DELTA_BITS)
    ) u_solver (
        .busy         (busy),
        .done         (done),
        .lut_sat_warn (lut_sat_warn),
        .sd_en        (sd_en),
        .sd_code_out  (sd_code_out),
        .lut_wr_ch    (lut_wr_ch),
        .lut_wr_en    (lut_wr_en),
        .lut_wr_addr  (lut_wr_addr),
        .lut_wr_data  (lut_wr_data),
        .diag_g0_q16  (diag_g0_q16),
        .diag_g1_q16  (diag_g1_q16),
        .diag_g2_q16  (diag_g2_q16),
        .diag_g3_q16  (diag_g3_q16),
        .diag_g5_q16  (diag_g5_q16),
        .start        (cal_start),
        .ch_mask      (ch_mask),
        .n_steps_log2 (n_steps_log2),
        .n_settle     (n_settle),
        .avg_log2     (avg_log2),
        .d_lin        (d_lin),
        .fs_half      (fs_half),
        .clk          (clk),
        .reset_n      (reset_n)
    );

    genvar ch;
    generate
        for (ch = 0; ch < NUM_CHANNELS; ch++) begin : gen_lut
            logic [ADDR_BITS-1:0]  unused_addr;
            logic signed [DELTA_BITS-1:0] unused_rdata;

            nl_delta_lut #(
                .DATA_WIDTH (DATA_WIDTH),
                .ADDR_BITS  (ADDR_BITS),
                .DELTA_BITS (DELTA_BITS)
            ) u_lut (
                .d_corr      (d_out[ch]),
                .lut_addr    (unused_addr),
                .lut_rdata   (unused_rdata),
                .en          (corr_en),
                .d_lin       (d_lin[ch]),
                .wr_en       (lut_wr_en && (int'(lut_wr_ch) == ch)),
                .wr_addr     (lut_wr_addr),
                .wr_data     (lut_wr_data),
                .dbg_rd_en   (1'b0),
                .dbg_rd_addr ('0),
                .clk         (clk),
                .reset_n     (reset_n)
            );
        end : gen_lut
    endgenerate

endmodule : nl_mode1_top
