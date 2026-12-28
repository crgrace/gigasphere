//==============================================================================
// Module: nl_cal_mux_top
// Description: Thin, compile-time separable Dual-Mode Nonlinear Calibration
//              wrapper allowing EITHER Mode 0 (PWL OTA) OR Mode 1 (Sigma-Delta
//              DAC Legendre + 512x9b Delta LUT) — or BOTH selected at runtime
//              via nl_cal_mode (CAL_5[4]).
//
//              To physically remove either algorithm from the build, simply
//              set ENABLE_NL_MODE0_PWL = 0 or ENABLE_NL_MODE1_SD = 0 and omit
//              the corresponding src/nl_mode* directory.
//==============================================================================
module nl_cal_mux_top #(
    parameter int NUM_CHANNELS        = 16,
    parameter int DATA_WIDTH          = 24,
    parameter bit ENABLE_NL_MODE0_PWL = 1'b1,
    parameter bit ENABLE_NL_MODE1_SD  = 1'b1
) (
    output logic signed [DATA_WIDTH-1:0] nl_adc_out    [0:NUM_CHANNELS-1],
    output logic                         nl_busy,
    output logic                         nl_done,
    output logic                         nl_sat_warn,
    output logic                         sd_dac_bit,
    output logic                         sd_cal_active,
    output logic                         sd_dac_ovf_warn,
    output logic                         sd_sw_refp_p,
    output logic                         sd_sw_refn_p,
    output logic                         sd_sw_refp_n,
    output logic                         sd_sw_refn_n,
    output logic                         sd_sw_rz_cm,
    output logic                         sd_sw_mcal_en,
    // Config & runtime controls
    input  logic                         nl_cal_en,     // 1: enable active NL mode
    input  logic                         nl_cal_mode,   // 0: Mode 0 (PWL), 1: Mode 1 (SD)
    input  logic                         nl_cal_start,  // 1: start selected NL cal
    input  logic                         nl_cal_both = 1'b0, // 1: cascade Mode 0 PWL -> Mode 1 SD
    input  logic        [3:0]            nl_cal_stages, // Stages receiving NL cal (Mode 0)
    input  logic        [NUM_CHANNELS-1:0] ch_mask,
    // Mode 1 Sigma-Delta sweep & DAC config
    input  logic        [3:0]            sd_n_steps_log2,
    input  logic        [15:0]           sd_n_settle,
    input  logic        [3:0]            sd_avg_log2,
    input  logic                         sd_order_sel   = 1'b0,
    input  logic                         sd_dither_en   = 1'b1,
    input  logic        [1:0]            sd_dither_bits = 2'd1,
    input  logic                         sd_rz_en       = 1'b0,
    input  logic                         sd_deadtime_en = 1'b0,
    input  logic                         sd_ext_code_en = 1'b0,
    input  logic                         sd_ext_en      = 1'b0,
    input  logic signed [17:0]           sd_ext_code_in = 18'sd0,
    // Data inputs
    input  var logic signed [DATA_WIDTH-1:0] d_lin   [0:NUM_CHANNELS-1],
    input  var logic signed [DATA_WIDTH-1:0] fs_half [0:NUM_CHANNELS-1],
    // Mode 0 2-swing inputs
    input  var logic signed [23:0]           j_qtr   [0:NUM_CHANNELS-1],
    input  var logic signed [23:0]           j_zero  [0:NUM_CHANNELS-1],
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic signed [DATA_WIDTH-1:0] m0_out [0:NUM_CHANNELS-1];
    logic                         m0_busy, m0_done, m0_sat;

    logic signed [DATA_WIDTH-1:0] m1_d_in [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] m1_out  [0:NUM_CHANNELS-1];
    logic                         m1_busy, m1_done, m1_sat;
    logic signed [31:0]           m1_g0, m1_g1, m1_g2, m1_g3, m1_g5;
    logic                         m0_corr_en, m1_corr_en;

    always_comb begin : nl_cascade_mux
        m0_corr_en = nl_cal_en && (!nl_cal_mode || nl_cal_both);
        m1_corr_en = nl_cal_en && ( nl_cal_mode || nl_cal_both);
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            m1_d_in[c] = (nl_cal_both && ENABLE_NL_MODE0_PWL) ? m0_out[c] : d_lin[c];
        end
    end : nl_cascade_mux

    //--------------------------------------------------------------------------
    // Isolated Mode 0 Instance (PWL OTA Nonlinear Calibration)
    //--------------------------------------------------------------------------
    generate
        if (ENABLE_NL_MODE0_PWL) begin : gen_mode0
            nl_mode0_top #(
                .NUM_CHANNELS (NUM_CHANNELS),
                .DATA_WIDTH   (DATA_WIDTH)
            ) u_mode0 (
                .d_out         (m0_out),
                .busy          (m0_busy),
                .done          (m0_done),
                .sat_warn      (m0_sat),
                .corr_en       (m0_corr_en),
                .cal_start     (nl_cal_start && nl_cal_en && !nl_cal_mode),
                .nl_cal_stages (nl_cal_stages),
                .ch_mask       (ch_mask),
                .rho_clamp_hi  (16'd2048),
                .d_lin         (d_lin),
                .j_qtr         (j_qtr),
                .j_zero        (j_zero),
                .lut_wr_en     (1'b0),
                .lut_wr_idx    (4'd0),
                .lut_wr_rho    (16'd0),
                .lut_wr_c3     (16'sd0),
                .lut_wr_c5     (16'sd0),
                .lut_wr_c7     (16'sd0),
                .clk           (clk),
                .reset_n       (reset_n)
            );
        end else begin : gen_no_mode0
            assign m0_busy = 1'b0;
            assign m0_done = 1'b0;
            assign m0_sat  = 1'b0;
            for (genvar c = 0; c < NUM_CHANNELS; c++) begin : gen_bp0
                assign m0_out[c] = d_lin[c];
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Isolated Mode 1 Instance (Sigma-Delta DAC Legendre + 512x9b Delta LUT)
    //--------------------------------------------------------------------------
    generate
        if (ENABLE_NL_MODE1_SD) begin : gen_mode1
            nl_mode1_top #(
                .NUM_CHANNELS (NUM_CHANNELS),
                .DATA_WIDTH   (DATA_WIDTH),
                .ADDR_BITS    (9),
                .DELTA_BITS   (9)
            ) u_mode1 (
                .d_out           (m1_out),
                .busy            (m1_busy),
                .done            (m1_done),
                .lut_sat_warn    (m1_sat),
                .sd_dac_bit      (sd_dac_bit),
                .sd_cal_active   (sd_cal_active),
                .sd_dac_ovf_warn (sd_dac_ovf_warn),
                .sd_sw_refp_p    (sd_sw_refp_p),
                .sd_sw_refn_p    (sd_sw_refn_p),
                .sd_sw_refp_n    (sd_sw_refp_n),
                .sd_sw_refn_n    (sd_sw_refn_n),
                .sd_sw_rz_cm     (sd_sw_rz_cm),
                .sd_sw_mcal_en   (sd_sw_mcal_en),
                .diag_g0_q16     (m1_g0),
                .diag_g1_q16     (m1_g1),
                .diag_g2_q16     (m1_g2),
                .diag_g3_q16     (m1_g3),
                .diag_g5_q16     (m1_g5),
                .corr_en         (m1_corr_en),
                .cal_start       (nl_cal_start && nl_cal_en && nl_cal_mode),
                .ch_mask         (ch_mask),
                .n_steps_log2    (sd_n_steps_log2),
                .n_settle        (sd_n_settle),
                .avg_log2        (sd_avg_log2),
                .sd_order_sel    (sd_order_sel),
                .sd_dither_en    (sd_dither_en),
                .sd_dither_bits  (sd_dither_bits),
                .sd_rz_en        (sd_rz_en),
                .sd_deadtime_en  (sd_deadtime_en),
                .sd_ext_code_en  (sd_ext_code_en),
                .sd_ext_en       (sd_ext_en),
                .sd_ext_code_in  (sd_ext_code_in),
                .d_lin           (m1_d_in),
                .fs_half         (fs_half),
                .clk             (clk),
                .reset_n         (reset_n)
            );
        end else begin : gen_no_mode1
            assign m1_busy         = 1'b0;
            assign m1_done         = 1'b0;
            assign m1_sat          = 1'b0;
            assign sd_dac_bit      = 1'b0;
            assign sd_cal_active   = 1'b0;
            assign sd_dac_ovf_warn = 1'b0;
            assign sd_sw_refp_p    = 1'b0;
            assign sd_sw_refn_p    = 1'b0;
            assign sd_sw_refp_n    = 1'b0;
            assign sd_sw_refn_n    = 1'b0;
            assign sd_sw_rz_cm     = 1'b1;
            assign sd_sw_mcal_en   = 1'b0;
            assign m1_g0           = 32'sd0;
            assign m1_g1           = 32'sd0;
            assign m1_g2           = 32'sd0;
            assign m1_g3           = 32'sd0;
            assign m1_g5           = 32'sd0;
            for (genvar c = 0; c < NUM_CHANNELS; c++) begin : gen_bp1
                assign m1_out[c] = m1_d_in[c];
            end
        end
    endgenerate

    //--------------------------------------------------------------------------
    // Output & Status Mux
    //--------------------------------------------------------------------------
    always_comb begin
        if (!nl_cal_en) begin
            nl_busy     = 1'b0;
            nl_done     = 1'b0;
            nl_sat_warn = 1'b0;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                nl_adc_out[c] = d_lin[c];
            end
        end else if (nl_cal_both) begin
            nl_busy     = nl_cal_mode ? m1_busy : m0_busy;
            nl_done     = nl_cal_mode ? m1_done : m0_done;
            nl_sat_warn = m0_sat | m1_sat;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                nl_adc_out[c] = ENABLE_NL_MODE1_SD ? m1_out[c] : m0_out[c];
            end
        end else if (nl_cal_mode) begin
            nl_busy     = m1_busy;
            nl_done     = m1_done;
            nl_sat_warn = m1_sat;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                nl_adc_out[c] = m1_out[c];
            end
        end else begin
            nl_busy     = m0_busy;
            nl_done     = m0_done;
            nl_sat_warn = m0_sat;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                nl_adc_out[c] = m0_out[c];
            end
        end
    end

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n) begin
            assert (!(m0_busy && m1_busy))
                else $error("nl_cal_mux_top: Mode 0 and Mode 1 busy simultaneously!");
        end
    end
`endif

endmodule : nl_cal_mux_top
