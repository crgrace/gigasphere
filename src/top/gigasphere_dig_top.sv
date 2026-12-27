//==============================================================================
// Module: gigasphere_dig_top
// Description: GigaSphere digital top-level integrating the unified 16-channel
//              core-writeable external_interface (SPI peripheral) and
//              NUM_CHANNELS cal_unit calibration/correction channels
//              (default 16 ch, 18 stages, 24-bit weights).
//==============================================================================
module gigasphere_dig_top #(
    parameter int NUM_CHANNELS        = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES          = gigasphere_pkg::NUM_STAGES,
    parameter int NUM_CAL_STAGES      = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int STAGE_W             = gigasphere_pkg::STAGE_W,
    parameter bit HAS_FLASH_2B        = gigasphere_pkg::HAS_FLASH_2B,
    parameter bit ENABLE_NL_MODE0_PWL = 1'b1,
    parameter bit ENABLE_NL_MODE1_SD  = 1'b1,
    parameter int DATA_WIDTH          = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int ACC_WIDTH           = gigasphere_pkg::ACCUM_WIDTH,
    parameter int EXT_ADDR_W          = gigasphere_pkg::EXT_ADDR_W,
    parameter int LATENCY_W           = (NUM_STAGES >= 16) ? 5 : 4
) (
    // Per-channel ADC digital interfaces
    output logic [DATA_WIDTH-1:0]     synced_adc_cal [0:NUM_CHANNELS-1],
    output logic [0:NUM_STAGES-1]     synced_msb [0:NUM_CHANNELS-1],
    output logic [0:NUM_STAGES-1]     synced_lsb [0:NUM_CHANNELS-1],
    output logic [NUM_CHANNELS-1:0]   lms_diag_valid,
    output logic [NUM_CHANNELS-1:0]   busy,
    // Dual-mode nonlinear calibration status & Sigma-Delta DAC outputs
    output logic                      sd_dac_bit,
    output logic                      sd_cal_active,
    output logic                      sd_dac_ovf_warn,
    output logic                      sd_sw_refp_p,
    output logic                      sd_sw_refn_p,
    output logic                      sd_sw_refp_n,
    output logic                      sd_sw_refn_n,
    output logic                      sd_sw_rz_cm,
    output logic                      sd_sw_mcal_en,
    output logic                      nl_busy,
    output logic                      nl_done,
    output logic                      nl_sat_warn,
    output logic [NUM_CHANNELS-1:0]   adc_force_refp,
    output logic [NUM_CHANNELS-1:0]   adc_force_refn,
    output logic [NUM_CHANNELS-1:0]   adc_force_cm,
    output logic [NUM_CHANNELS-1:0]   adc_force_msb,
    output logic [NUM_CHANNELS-1:0]   adc_force_lsb,
    output logic [NUM_CHANNELS-1:0]   adc_caldac_ctrl,
    output logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage [0:NUM_CHANNELS-1],
    input  var logic [0:NUM_STAGES-1] msb [0:NUM_CHANNELS-1],
    input  var logic [0:NUM_STAGES-1] lsb [0:NUM_CHANNELS-1],
    input  logic [NUM_CHANNELS-1:0]   clk1,
    input  logic [NUM_CHANNELS-1:0]   clk2,
    // SPI peripheral interface
    output logic                      piso,
    input  logic                      sclk,
    input  logic                      cs_n,
    input  logic                      posi,
    // System clock & reset
    input  logic                      clk,
    input  logic                      reset_n
);

    `include "config_word_defs.sv"

    logic [7:0]            config_bits [0:59];
    logic [DATA_WIDTH-1:0] w0 [0:NUM_CHANNELS-1][0:NUM_STAGES-1];
    logic [DATA_WIDTH-1:0] w2 [0:NUM_CHANNELS-1][0:NUM_STAGES-1];

    // Decoded global configuration signals
    logic        calibrate;
    logic        load_calib_defaults;
    logic        load_config_defaults;
    logic        adc_output_format;
    logic        test_correction_logic;
    logic        edge_select;
    logic        cal_mode;
    logic        lms_sign_only;
    logic        lms_diag_mode;
    logic [1:0]  adc_output_select;
    logic [STAGE_W-1:0] cal_stages_raw;
    logic [STAGE_W-1:0] cal_stages;
    logic [3:0]         nl_cal_stages_raw;
    logic [3:0]         nl_cal_stages;
    logic               nl_cal_mode;       // 0: PWL OTA NL cal, 1: Sigma-Delta DAC Legendre/LUT
    logic               nl_cal_en;         // 1: enable nonlinear calibration
    logic               nl_cal_start;      // 1: start selected nonlinear cal
    logic               nl_cal_both;       // 1: cascade Mode 0 PWL -> Mode 1 Sigma-Delta LUT
    logic [3:0]         sd_n_steps_log2;   // Mode 1 ramp steps (2^k)
    logic [15:0]        sd_n_settle;       // Mode 1 settle dwell cycles
    logic [3:0]         sd_avg_log2;       // Mode 1 avg samples (2^k)
    logic               sd_order_sel;      // SD_DAC_CFG[0]: 0=1st-order, 1=2nd-order CIFB
    logic               sd_dither_en;      // SD_DAC_CFG[1]: TPDF dither enable
    logic [1:0]         sd_dither_bits;    // SD_DAC_CFG[3:2]: TPDF dither width (0..3)
    logic               sd_rz_en;          // SD_DAC_CFG[4]: 0=NRZ, 1=RZ
    logic               sd_deadtime_en;    // SD_DAC_CFG[5]: 1=1-cycle BBM deadtime
    logic               sd_ext_code_en;    // SD_DAC_CFG[6]: static override mux enable
    logic               sd_ext_en;         // SD_DAC_CFG[7]: force DAC active for bench test
    logic signed [17:0] sd_ext_code_in;    // SD_DAC_CODE_{HI,MID,LO}: 18-bit override code
    logic [3:0]  meas_cycles;
    logic [3:0]  lms_mu_shift;
    logic [3:0]  lms_iters;
    logic [15:0] cal_ch_en;
    logic        enable_overflow_mon;
    logic        extern_force_enable;
    logic [2:0]  extern_stage_select;
    logic        extern_force_refp;
    logic        extern_force_refn;
    logic        extern_force_cm;
    logic        extern_force_msb;
    logic        extern_force_lsb;
    logic        extern_caldac_ctrl;
    logic        extern_clear_regs;
    logic [0:NUM_CAL_STAGES-1] extern_calibrate_stage;

    // Per-channel calibration -> regfile interconnect
    logic [NUM_CHANNELS-1:0] clear_regs_internal;
    logic [NUM_CHANNELS-1:0] core_clear_regs;
    logic [STAGE_W-1:0]      core_stage      [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   core_wdata      [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   cal_unit_adc_out [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] nl_d_lin    [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] nl_adc_out  [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] nl_fs_half  [0:NUM_CHANNELS-1];
    logic signed [23:0]           nl_j_qtr    [0:NUM_CHANNELS-1];
    logic signed [23:0]           nl_j_zero   [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0] cal_unit_diag_valid;
    logic [NUM_CHANNELS-1:0] core_weight_sel;
    logic [NUM_CHANNELS-1:0] core_g_sel;
    logic [NUM_CHANNELS-1:0] core_o_sel;
    logic [NUM_CHANNELS-1:0] core_we;
    logic [NUM_CHANNELS-1:0] core_overflow;
    logic [NUM_CHANNELS-1:0] calibrate_ch;

    always_comb begin
        calibrate             = config_bits[CAL_0][0];
        load_calib_defaults   = config_bits[CAL_0][1];
        load_config_defaults  = config_bits[CAL_0][2];
        adc_output_format     = config_bits[CAL_0][3];
        test_correction_logic = config_bits[CAL_0][4];
        edge_select           = config_bits[CAL_0][5];
        cal_mode              = config_bits[CAL_0][6];
        lms_sign_only         = config_bits[CAL_0][7];

        adc_output_select     = config_bits[ADC_1][7:6];

        cal_stages_raw        = {config_bits[CAL_8][7], config_bits[CAL_1][2:0]};
        cal_stages            = (int'(cal_stages_raw) > NUM_CAL_STAGES)
                              ? STAGE_W'(NUM_CAL_STAGES)
                              : cal_stages_raw;
        meas_cycles           = config_bits[CAL_1][6:3];
        lms_diag_mode         = config_bits[CAL_1][7];

        // Dual-mode nonlinear calibration config (CAL_5..CAL_7)
        nl_cal_stages_raw     = config_bits[CAL_5][3:0];
        nl_cal_stages         = (int'(nl_cal_stages_raw) > NUM_CAL_STAGES)
                              ? 4'(NUM_CAL_STAGES)
                              : nl_cal_stages_raw;
        nl_cal_mode           = config_bits[CAL_5][4];
        nl_cal_en             = config_bits[CAL_5][5];
        nl_cal_start          = config_bits[CAL_5][6];
        nl_cal_both           = config_bits[CAL_5][7];
        sd_n_steps_log2       = (config_bits[CAL_6][3:0] == 4'd0) ? 4'd8 : config_bits[CAL_6][3:0];
        sd_avg_log2           = config_bits[CAL_6][7:4];
        sd_n_settle           = (config_bits[CAL_7] == 8'h00)
                              ? 16'd32
                              : {4'd0, config_bits[CAL_7], 4'd0};

        // Sigma-Delta Calibration DAC SPI control & override (13'h1038..13'h103B)
        sd_order_sel          = config_bits[SD_DAC_CFG][0];
        sd_dither_en          = config_bits[SD_DAC_CFG][1];
        sd_dither_bits        = config_bits[SD_DAC_CFG][3:2];
        sd_rz_en              = config_bits[SD_DAC_CFG][4];
        sd_deadtime_en        = config_bits[SD_DAC_CFG][5];
        sd_ext_code_en        = config_bits[SD_DAC_CFG][6];
        sd_ext_en             = config_bits[SD_DAC_CFG][7];
        sd_ext_code_in        = $signed({config_bits[SD_DAC_CODE_HI][1:0],
                                         config_bits[SD_DAC_CODE_MID],
                                         config_bits[SD_DAC_CODE_LO]});

        lms_mu_shift          = config_bits[CAL_2][3:0];
        lms_iters             = config_bits[CAL_2][7:4];

        cal_ch_en             = {config_bits[CAL_CH_EN_HI], config_bits[CAL_CH_EN_LO]};

        enable_overflow_mon   = config_bits[OVERFLOW][0];

        extern_force_enable    = config_bits[FORCE_0][0];
        extern_stage_select    = config_bits[FORCE_0][4:2];
        extern_force_refp      = config_bits[FORCE_0][5];
        extern_force_refn      = config_bits[FORCE_1][0];
        extern_force_cm        = config_bits[FORCE_1][2];
        extern_force_msb       = config_bits[FORCE_1][4];
        extern_force_lsb       = config_bits[FORCE_2][0];
        extern_caldac_ctrl     = config_bits[FORCE_2][2];
        extern_clear_regs      = config_bits[FORCE_2][4];

        extern_calibrate_stage = '0;
        if (extern_force_enable && (int'(extern_stage_select) < NUM_CAL_STAGES)) begin
            extern_calibrate_stage[int'(extern_stage_select)] = 1'b1;
        end

        for (int ch = 0; ch < NUM_CHANNELS; ch++) begin
            core_clear_regs[ch] = clear_regs_internal[ch] || extern_clear_regs;
            calibrate_ch[ch]    = calibrate && cal_ch_en[ch];
        end
    end

    external_interface #(
        .NUM_CHANNELS   (NUM_CHANNELS),
        .NUM_STAGES     (NUM_STAGES),
        .DATA_WIDTH     (DATA_WIDTH),
        .NUM_CAL_STAGES (NUM_CAL_STAGES),
        .STAGE_W        (STAGE_W),
        .EXT_ADDR_W     (EXT_ADDR_W)
    ) u_external_interface (
        .config_bits          (config_bits),
        .w0                   (w0),
        .w2                   (w2),
        .piso                 (piso),
        .core_clear_regs      (core_clear_regs),
        .core_we              (core_we),
        .core_stage           (core_stage),
        .core_weight_sel      (core_weight_sel),
        .core_g_sel           (core_g_sel),
        .core_o_sel           (core_o_sel),
        .core_wdata           (core_wdata),
        .core_busy            (busy),
        .core_overflow        (core_overflow),
        .cal_stages           (cal_stages),
        .load_calib_defaults  (load_calib_defaults),
        .load_config_defaults (load_config_defaults),
        .core_diag_we         (1'b0),
        .core_diag_addr       (4'd0),
        .core_diag_wdata      (8'h00),
        .sclk                 (sclk),
        .cs_n                 (cs_n),
        .posi                 (posi),
        .clk                  (clk),
        .reset_n              (reset_n)
    );

    genvar ch;
    generate
        for (ch = 0; ch < NUM_CHANNELS; ch++) begin : gen_ch
            cal_unit #(
                .NUM_STAGES     (NUM_STAGES),
                .NUM_CAL_STAGES (NUM_CAL_STAGES),
                .HAS_FLASH_2B   (HAS_FLASH_2B),
                .STAGE_W        (STAGE_W),
                .DATA_WIDTH     (DATA_WIDTH),
                .ACC_WIDTH      (ACC_WIDTH),
                .LATENCY_W      (LATENCY_W)
            ) u_cal_unit (
                .write_data             (core_wdata[ch]),
                .synced_adc_cal         (cal_unit_adc_out[ch]),
                .synced_msb             (synced_msb[ch]),
                .synced_lsb             (synced_lsb[ch]),
                .lms_diag_valid         (cal_unit_diag_valid[ch]),
                .busy                   (busy[ch]),
                .overflow_flag          (core_overflow[ch]),
                .adc_force_refp         (adc_force_refp[ch]),
                .adc_force_refn         (adc_force_refn[ch]),
                .adc_force_cm           (adc_force_cm[ch]),
                .adc_force_msb          (adc_force_msb[ch]),
                .adc_force_lsb          (adc_force_lsb[ch]),
                .adc_caldac_ctrl        (adc_caldac_ctrl[ch]),
                .adc_calibrate_stage    (adc_calibrate_stage[ch]),
                .current_stage          (core_stage[ch]),
                .clear_regs_internal    (clear_regs_internal[ch]),
                .weight_sel             (core_weight_sel[ch]),
                .g_sel                  (core_g_sel[ch]),
                .o_sel                  (core_o_sel[ch]),
                .write                  (core_we[ch]),
                .w0                     (w0[ch]),
                .w2                     (w2[ch]),
                .msb                    (msb[ch]),
                .lsb                    (lsb[ch]),
                .test_correction_logic  (test_correction_logic),
                .test_lsb               ('0),
                .test_msb               ('0),
                .adc_output_format      (adc_output_format),
                .enable_overflow_mon    (enable_overflow_mon),
                .meas_cycles            (meas_cycles),
                .cal_stages             (cal_stages),
                .calibrate              (calibrate_ch[ch]),
                .cal_mode               (cal_mode),
                .lms_sign_only          (lms_sign_only),
                .lms_diag_mode          (lms_diag_mode),
                .lms_mu_shift           (lms_mu_shift),
                .lms_iters              (lms_iters),
                .edge_select            (edge_select),
                .extern_force_refp      (extern_force_refp),
                .extern_force_refn      (extern_force_refn),
                .extern_force_cm        (extern_force_cm),
                .extern_force_msb       (extern_force_msb),
                .extern_force_lsb       (extern_force_lsb),
                .extern_caldac_ctrl     (extern_caldac_ctrl),
                .extern_calibrate_stage (extern_calibrate_stage),
                .clk1                   (clk1[ch]),
                .clk2                   (clk2[ch]),
                .clk                    (clk),
                .reset_n                (reset_n)
            );
        end : gen_ch
    endgenerate

    //--------------------------------------------------------------------------
    // Separable Dual-Mode Nonlinear Calibration Subsystem
    //   Mode 0 (CAL_5[4]=0): PWL OTA NL cal     (ENABLE_NL_MODE0_PWL)
    //   Mode 1 (CAL_5[4]=1): Sigma-Delta LUT    (ENABLE_NL_MODE1_SD)
    //--------------------------------------------------------------------------
    always_comb begin : nl_in_map
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            nl_d_lin[c]   = $signed(cal_unit_adc_out[c]);
            nl_fs_half[c] = 24'sd4427321; // Radix-1.9 half-FS: 2^21 * 1.9 / 0.9
            nl_j_qtr[c]   = 24'sd0;
            nl_j_zero[c]  = 24'sd0;
        end
    end : nl_in_map

    nl_cal_mux_top #(
        .NUM_CHANNELS        (NUM_CHANNELS),
        .DATA_WIDTH          (DATA_WIDTH),
        .ENABLE_NL_MODE0_PWL (ENABLE_NL_MODE0_PWL),
        .ENABLE_NL_MODE1_SD  (ENABLE_NL_MODE1_SD)
    ) u_nl_cal (
        .nl_adc_out      (nl_adc_out),
        .nl_busy         (nl_busy),
        .nl_done         (nl_done),
        .nl_sat_warn     (nl_sat_warn),
        .sd_dac_bit      (sd_dac_bit),
        .sd_cal_active   (sd_cal_active),
        .sd_dac_ovf_warn (sd_dac_ovf_warn),
        .sd_sw_refp_p    (sd_sw_refp_p),
        .sd_sw_refn_p    (sd_sw_refn_p),
        .sd_sw_refp_n    (sd_sw_refp_n),
        .sd_sw_refn_n    (sd_sw_refn_n),
        .sd_sw_rz_cm     (sd_sw_rz_cm),
        .sd_sw_mcal_en   (sd_sw_mcal_en),
        .nl_cal_en       (nl_cal_en),
        .nl_cal_mode     (nl_cal_mode),
        .nl_cal_start    (nl_cal_start),
        .nl_cal_both     (nl_cal_both),
        .nl_cal_stages   (nl_cal_stages),
        .ch_mask         (cal_ch_en[NUM_CHANNELS-1:0]),
        .sd_n_steps_log2 (sd_n_steps_log2),
        .sd_n_settle     (sd_n_settle),
        .sd_avg_log2     (sd_avg_log2),
        .sd_order_sel    (sd_order_sel),
        .sd_dither_en    (sd_dither_en),
        .sd_dither_bits  (sd_dither_bits),
        .sd_rz_en        (sd_rz_en),
        .sd_deadtime_en  (sd_deadtime_en),
        .sd_ext_code_en  (sd_ext_code_en),
        .sd_ext_en       (sd_ext_en),
        .sd_ext_code_in  (sd_ext_code_in),
        .d_lin           (nl_d_lin),
        .fs_half         (nl_fs_half),
        .j_qtr           (nl_j_qtr),
        .j_zero          (nl_j_zero),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    // Top-level output select mux (calibrated/LMS diag vs raw stage decisions)
    always_comb begin : output_mux
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            synced_adc_cal[c] = '0;
            lms_diag_valid[c] = 1'b0;
            unique case (adc_output_select)
                2'b10:   synced_adc_cal[c][NUM_STAGES-1:0] = synced_lsb[c];
                2'b11:   synced_adc_cal[c][NUM_STAGES-1:0] = synced_msb[c];
                default: begin
                    synced_adc_cal[c] = (nl_cal_en && !(cal_mode && lms_diag_mode && busy[c]))
                                      ? unsigned'(nl_adc_out[c])
                                      : cal_unit_adc_out[c];
                    lms_diag_valid[c] = cal_unit_diag_valid[c];
                end
            endcase
        end
    end : output_mux

endmodule : gigasphere_dig_top
