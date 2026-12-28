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
    parameter int  EXT_ADDR_W           = gigasphere_pkg::EXT_ADDR_W,
    parameter int  LATENCY_W            = (NUM_STAGES >= 16) ? 5 : 4,
    parameter int  STAGE_W              = (NUM_CAL_STAGES >= 8) ? 4 : 3,
    parameter bit  HYBRID_180NM_WEIGHTS = 1'b0,
    parameter real BACKEND_RADIX        = 2.0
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
    input  logic                      reset_n,
    // Analog & Digital Test-Bus outputs (pure outputs -> backward-compatible with all existing TBs)
    output logic                      dmon_out0,
    output logic                      dmon_out1,
    output logic                      dmon_en_out,
    output logic                      dmon_lvds_en_out,
    output logic [7:0]                amon_cfg0_out,
    output logic [7:0]                amon_cfg1_out
);

    `include "config_word_defs.sv"

    logic [7:0]            config_bits [0:55];
    logic [DATA_WIDTH-1:0] w0 [0:NUM_CHANNELS-1][0:NUM_STAGES-1];
    logic [DATA_WIDTH-1:0] w2 [0:NUM_CHANNELS-1][0:NUM_STAGES-1];
    logic [DATA_WIDTH-1:0] adc_offset_bus [0:NUM_CHANNELS-1];
    logic [47:0]           nl_c3_pk_bus   [0:NUM_CHANNELS-1];
    logic [47:0]           nl_c5_pk_bus   [0:NUM_CHANNELS-1];
    logic [47:0]           nl_c7_pk_bus   [0:NUM_CHANNELS-1];
    logic [11:0]           lut_rho_bus    [0:15];
    logic [11:0]           lut_c3_bus     [0:15];
    logic [11:0]           lut_c5_bus     [0:15];
    logic [11:0]           lut_c7_bus     [0:15];

    // Test-bus & diagnostic interconnect
    logic [7:0]            tb_cfg_bits [0:7];
    logic                  snap_trig_pulse;
    logic                  snap_fifo_pop;
    logic                  diag_clear_pulse;
    logic                  cal_step_go_pulse;
    logic                  cal_step_mode;
    logic                  snap_fifo_en;
    logic [3:0]            diag_ch_sel;
    logic [15:0]           snap_stride;
    logic [DATA_WIDTH-1:0] snap_adc_word;
    logic [NUM_STAGES-1:0] snap_msb_word;
    logic [NUM_STAGES-1:0] snap_lsb_word;
    logic [DATA_WIDTH-1:0] diag_min_word;
    logic [DATA_WIDTH-1:0] diag_max_word;
    logic [NUM_STAGES-1:0] stage_d00_word;
    logic [NUM_STAGES-1:0] stage_d01_word;
    logic [NUM_STAGES-1:0] stage_d10_word;
    logic [NUM_STAGES-1:0] stage_b11_word;
    logic [4:0]            fifo_count_w;
    logic                  fifo_ovf_w;
    logic [NUM_CHANNELS-1:0] ch_step_paused;
    logic [1:0]              ch_step_phase [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0] ch_step_sub;
    logic [DATA_WIDTH-1:0]   step_meas_hold;
    logic [7:0]              step_status_byte;
    logic [7:0]              step_meta_byte;
    logic [15:0]             ring_osc_cnt_w;
    logic                    ring_osc_pulse_w;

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
    logic [STAGE_W-1:0] cal_stages;
    logic        ph_offset_cal_vcm_en;
    logic        offset_corr_en;
    logic        last_stage_2bit_en;
    logic        nl_corr_en;
    logic [3:0]  nl_stage_en;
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

        cal_stages            = (STAGE_W > 3)
                              ? STAGE_W'({config_bits[CAL_8][7], config_bits[CAL_1][2:0]})
                              : STAGE_W'(config_bits[CAL_1][2:0]);
        meas_cycles           = config_bits[CAL_1][6:3];
        lms_diag_mode         = config_bits[CAL_1][7];

        nl_corr_en            = config_bits[CAL_5][1];
        ph_offset_cal_vcm_en  = config_bits[CAL_5][6];
        offset_corr_en        = config_bits[CAL_5][6];
        last_stage_2bit_en    = config_bits[CAL_8][5];
        unique case (config_bits[CAL_5][5:4])
            2'b01:   nl_stage_en = 4'b0001;
            2'b10:   nl_stage_en = 4'b0011;
            2'b11:   nl_stage_en = 4'b0111;
            default: nl_stage_en = 4'b1111;
        endcase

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

        // Test-bus & diagnostic decodes
        amon_cfg0_out    = config_bits[MONITOR];
        amon_cfg1_out    = tb_cfg_bits[AMON_1 - 56];
        cal_step_mode    = tb_cfg_bits[STEP_CTRL - 56][0];
        snap_fifo_en     = tb_cfg_bits[STEP_CTRL - 56][6];
        diag_ch_sel      = tb_cfg_bits[DIAG_SEL - 56][3:0];
        snap_stride      = {tb_cfg_bits[SNAP_STRIDE_HI - 56], tb_cfg_bits[SNAP_STRIDE_LO - 56]};
        dmon_en_out      = tb_cfg_bits[DMON_0_CFG - 56][7];
        dmon_lvds_en_out = tb_cfg_bits[DMON_1_CFG - 56][7];

        begin
            int dc;
            dc = (int'(diag_ch_sel) < NUM_CHANNELS) ? int'(diag_ch_sel) : 0;
            step_status_byte = {ch_step_paused[dc], 7'd0};
            step_meta_byte   = {1'b0, ch_step_phase[dc], ch_step_sub[dc], 4'(core_stage[dc])};
        end
    end

    // Hold last written calibration weight for STEP_PAUSE SPI inspection
    always_ff @(posedge clk or negedge reset_n) begin : step_meas_reg
        if (!reset_n) begin
            step_meas_hold <= '0;
        end else begin
            automatic int dc = (int'(diag_ch_sel) < NUM_CHANNELS) ? int'(diag_ch_sel) : 0;
            if (core_we[dc]) begin
                step_meas_hold <= core_wdata[dc];
            end
        end
    end : step_meas_reg

    external_interface #(
        .NUM_CHANNELS         (NUM_CHANNELS),
        .NUM_STAGES           (NUM_STAGES),
        .DATA_WIDTH           (DATA_WIDTH),
        .NUM_CAL_STAGES       (NUM_CAL_STAGES),
        .STAGE_W              (STAGE_W),
        .EXT_ADDR_W           (EXT_ADDR_W),
        .HYBRID_180NM_WEIGHTS (HYBRID_180NM_WEIGHTS),
        .BACKEND_RADIX        (BACKEND_RADIX)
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
        .reset_n              (reset_n),
        .adc_offset_out       (adc_offset_bus),
        .nl_c3_pk_out         (nl_c3_pk_bus),
        .nl_c5_pk_out         (nl_c5_pk_bus),
        .nl_c7_pk_out         (nl_c7_pk_bus),
        .lut_rho_out          (lut_rho_bus),
        .lut_c3_out           (lut_c3_bus),
        .lut_c5_out           (lut_c5_bus),
        .lut_c7_out           (lut_c7_bus),
        .tb_cfg_bits          (tb_cfg_bits),
        .snap_trig_pulse      (snap_trig_pulse),
        .snap_fifo_pop        (snap_fifo_pop),
        .diag_clear_pulse     (diag_clear_pulse),
        .cal_step_go_pulse    (cal_step_go_pulse),
        .snap_adc_in          (snap_adc_word),
        .snap_msb_in          (snap_msb_word),
        .snap_lsb_in          (snap_lsb_word),
        .diag_min_in          (diag_min_word),
        .diag_max_in          (diag_max_word),
        .stage_d00_in         (stage_d00_word),
        .stage_d01_in         (stage_d01_word),
        .stage_d10_in         (stage_d10_word),
        .stage_b11_in         (stage_b11_word),
        .fifo_status_in       ({fifo_ovf_w, 2'b00, fifo_count_w}),
        .step_status_in       (step_status_byte),
        .step_meta_in         (step_meta_byte),
        .step_meas_in         (step_meas_hold),
        .ring_osc_cnt_in      (ring_osc_cnt_w)
    );

    genvar ch;
    generate
        for (ch = 0; ch < NUM_CHANNELS; ch++) begin : gen_ch
            cal_unit #(
                .NUM_STAGES     (NUM_STAGES),
                .NUM_CAL_STAGES (NUM_CAL_STAGES),
                .DATA_WIDTH     (DATA_WIDTH),
                .ACC_WIDTH      (ACC_WIDTH),
                .STAGE_W        (STAGE_W),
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
                .reset_n                (reset_n),
                .ph_offset_cal_vcm_en   (ph_offset_cal_vcm_en),
                .adc_offset             (adc_offset_bus[ch]),
                .offset_corr_en         (offset_corr_en),
                .last_stage_2bit_en     (last_stage_2bit_en),
                .nl_corr_en             (nl_corr_en),
                .nl_stage_en            (nl_stage_en),
                .nl_c3_pk               (nl_c3_pk_bus[ch]),
                .nl_c5_pk               (nl_c5_pk_bus[ch]),
                .nl_c7_pk               (nl_c7_pk_bus[ch]),
                .step_paused            (ch_step_paused[ch]),
                .step_phase             (ch_step_phase[ch]),
                .step_sub               (ch_step_sub[ch]),
                .cal_step_mode          (cal_step_mode),
                .cal_step_go            (cal_step_go_pulse)
            );
        end : gen_ch
    endgenerate

    // LVDS-free SPI Snapshot + 16x24b SNAP_STRIDE FIFO + Min/Max + Stage Coverage
    snap_capture_fifo #(
        .NUM_CHANNELS (NUM_CHANNELS),
        .NUM_STAGES   (NUM_STAGES),
        .DATA_WIDTH   (DATA_WIDTH),
        .FIFO_DEPTH   (16)
    ) u_snap_capture_fifo (
        .snap_adc_out        (snap_adc_word),
        .snap_msb_out        (snap_msb_word),
        .snap_lsb_out        (snap_lsb_word),
        .diag_min_code       (diag_min_word),
        .diag_max_code       (diag_max_word),
        .stage_d00_seen      (stage_d00_word),
        .stage_d01_seen      (stage_d01_word),
        .stage_d10_seen      (stage_d10_word),
        .stage_bubble11_seen (stage_b11_word),
        .fifo_count          (fifo_count_w),
        .fifo_ovf_sticky     (fifo_ovf_w),
        .synced_adc_cal      (synced_adc_cal),
        .synced_msb          (synced_msb),
        .synced_lsb          (synced_lsb),
        .diag_ch_sel         (diag_ch_sel),
        .snap_trig_pulse     (snap_trig_pulse),
        .snap_fifo_en        (snap_fifo_en),
        .snap_fifo_pop       (snap_fifo_pop),
        .snap_stride         (snap_stride),
        .diag_clear_pulse    (diag_clear_pulse),
        .clk                 (clk),
        .reset_n             (reset_n)
    );

    // Process / Cryo-Speed Ring-Oscillator Counter
    ring_osc_counter u_ring_osc_counter (
        .count_out     (ring_osc_cnt_w),
        .osc_pulse_out (ring_osc_pulse_w),
        .ring_osc_en   (config_bits[RING_OSC][0]),
        .clear_pulse   (diag_clear_pulse),
        .clk           (clk),
        .reset_n       (reset_n)
    );

    // Dual-Channel Digital Test Crossbar + /1,/4,/16,/64 Dividers
    dmon_mux_div #(
        .NUM_CHANNELS (NUM_CHANNELS),
        .NUM_STAGES   (NUM_STAGES)
    ) u_dmon_mux_div (
        .dmon_out0       (dmon_out0),
        .dmon_out1       (dmon_out1),
        .dmon0_sel       (tb_cfg_bits[DMON_0_CFG - 56][4:0]),
        .dmon0_div       (tb_cfg_bits[DMON_0_CFG - 56][6:5]),
        .dmon1_sel       (tb_cfg_bits[DMON_1_CFG - 56][4:0]),
        .dmon1_div       (tb_cfg_bits[DMON_1_CFG - 56][6:5]),
        .dmon_ch_sel     (diag_ch_sel),
        .dmon_stg_sel    (tb_cfg_bits[DMON_STG_CFG - 56][4:0]),
        .dmon_en         (dmon_en_out),
        .clk1            (clk1),
        .clk2            (clk2),
        .busy            (busy),
        .core_we         (core_we),
        .core_overflow   (core_overflow),
        .adc_force_refp  (adc_force_refp),
        .adc_force_refn  (adc_force_refn),
        .adc_force_cm    (adc_force_cm),
        .adc_force_msb   (adc_force_msb),
        .adc_force_lsb   (adc_force_lsb),
        .adc_caldac_ctrl (adc_caldac_ctrl),
        .synced_msb      (synced_msb),
        .synced_lsb      (synced_lsb),
        .cal_step_paused (step_status_byte[7]),
        .ring_osc_pulse  (ring_osc_pulse_w),
        .sclk            (sclk),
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
                    synced_adc_cal[c] = cal_unit_adc_out[c];
                    lms_diag_valid[c] = cal_unit_diag_valid[c];
                end
            endcase
        end
    end : output_mux

endmodule : gigasphere_dig_top
