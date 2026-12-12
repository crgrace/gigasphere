//==============================================================================
// Module: gigasphere_dig_top
// Description: GigaSphere digital top-level integrating the unified 16-channel
//              core-writeable external_interface (SPI peripheral) and
//              NUM_CHANNELS cal_unit calibration/correction channels
//              (default 16 ch, 18 stages, 24-bit weights).
//==============================================================================
module gigasphere_dig_top #(
    parameter int NUM_CHANNELS   = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES     = gigasphere_pkg::NUM_STAGES,
    parameter int NUM_CAL_STAGES = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int DATA_WIDTH     = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int ACC_WIDTH      = gigasphere_pkg::ACCUM_WIDTH,
    parameter int EXT_ADDR_W     = gigasphere_pkg::EXT_ADDR_W,
    parameter int LATENCY_W      = (NUM_STAGES >= 16) ? 5 : 4
) (
    // Per-channel ADC digital interfaces
    output logic [DATA_WIDTH-1:0]     synced_adc_cal [0:NUM_CHANNELS-1],
    output logic [0:NUM_STAGES-1]     synced_msb [0:NUM_CHANNELS-1],
    output logic [0:NUM_STAGES-1]     synced_lsb [0:NUM_CHANNELS-1],
    output logic [NUM_CHANNELS-1:0]   lms_diag_valid,
    output logic [NUM_CHANNELS-1:0]   busy,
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

    logic [7:0]            config_bits [0:55];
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
    logic [2:0]  cal_stages;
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
    logic [2:0]              core_stage      [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   core_wdata      [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   cal_unit_adc_out [0:NUM_CHANNELS-1];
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

        cal_stages            = config_bits[CAL_1][2:0];
        meas_cycles           = config_bits[CAL_1][6:3];
        lms_diag_mode         = config_bits[CAL_1][7];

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

    // Top-level output select mux (calibrated/LMS diag vs raw stage decisions)
    always_comb begin : output_mux
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            synced_adc_cal[c] = '0;
            lms_diag_valid[c] = 1'b0;
            unique case (adc_output_select)
                2'b10:   synced_adc_cal[c][NUM_STAGES-1:0] = synced_lsb[c];
                2'b11:   synced_adc_cal[c][NUM_STAGES-1:0] = synced_msb[c];
                default: begin
                    synced_adc_cal[c] = cal_unit_adc_out[c];
                    lms_diag_valid[c] = cal_unit_diag_valid[c];
                end
            endcase
        end
    end : output_mux

endmodule : gigasphere_dig_top
