//==============================================================================
// Module: cal_unit
// Description: Integrated single-channel calibration and correction unit
//              combining cal_engine, correction_logic, and data_capture, along
//              with external ADC calibration/forcing override muxes.
//==============================================================================
module cal_unit #(
    parameter int NUM_STAGES     = 15,
    parameter int NUM_CAL_STAGES = 7,
    parameter int DATA_WIDTH     = 16,
    parameter int ACC_WIDTH      = 32,
    parameter int STAGE_W        = 3,
    parameter int MEAS_CYCLES_W  = 4,
    parameter int LATENCY_W      = (NUM_STAGES >= 16) ? 5 : 4,
    parameter int LMS_MU_W       = 4,
    parameter int LMS_ITER_W     = 4
) (
    output logic [DATA_WIDTH-1:0]     write_data,             // Weight/gain/offset to regfile
    output logic [DATA_WIDTH-1:0]     synced_adc_cal,         // Synced calibrated ADC output
    output logic [0:NUM_STAGES-1]     synced_msb,             // Synced stage MSBs
    output logic [0:NUM_STAGES-1]     synced_lsb,             // Synced stage LSBs
    output logic                      busy,                   // Calibration engine busy
    output logic                      overflow_flag,          // Overflow/underflow clamp active
    output logic                      adc_force_refp,         // Force +Vref (gain meas)
    output logic                      adc_force_refn,         // Force -Vref
    output logic                      adc_force_cm,           // Force CM (offset meas)
    output logic                      adc_force_msb,          // Forced stage MSB
    output logic                      adc_force_lsb,          // Forced stage LSB
    output logic                      adc_caldac_ctrl,        // 0: vth1 (w0), 1: vth2 (w2)
    output logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage,    // Per-stage calibration enable
    output logic [STAGE_W-1:0]        current_stage,          // Stage under calibration
    output logic                      clear_regs_internal,    // Clear cal weights in regfile
    output logic                      weight_sel,             // 0: w0, 1: w2
    output logic                      g_sel,                  // Gain write strobe
    output logic                      o_sel,                  // Offset write strobe
    output logic                      write,                  // Write strobe to CL regfile
    output logic                      lms_diag_valid,         // 1-cycle strobe when diag weight valid
    input  var logic [DATA_WIDTH-1:0] w0 [0:NUM_STAGES-1],    // Stage weights (00)
    input  var logic [DATA_WIDTH-1:0] w2 [0:NUM_STAGES-1],    // Stage weights (10)
    input  logic [0:NUM_STAGES-1]     msb,                    // Raw stage MSBs
    input  logic [0:NUM_STAGES-1]     lsb,                    // Raw stage LSBs
    input  logic                      test_correction_logic,  // 1: inject test_msb/test_lsb
    input  logic [0:NUM_STAGES-1]     test_lsb,               // Test LSBs
    input  logic [0:NUM_STAGES-1]     test_msb,               // Test MSBs
    input  logic                      adc_output_format,      // 0: 2's comp, 1: offset binary
    input  logic                      enable_overflow_mon,    // Enable overflow monitor
    input  logic [MEAS_CYCLES_W-1:0]  meas_cycles,            // Log2 averaging cycles
    input  logic [STAGE_W-1:0]        cal_stages,             // Number of stages to calibrate
    input  logic                      calibrate,              // Active-high calibrate command
    input  logic                      cal_mode,               // 0: direct avg, 1: iterative LMS
    input  logic                      lms_sign_only,          // 0: sign*mag, 1: sign-only LMS
    input  logic [LMS_MU_W-1:0]       lms_mu_shift,           // Log2 inverse LMS step size
    input  logic [LMS_ITER_W-1:0]     lms_iters,              // Log2 LMS iterations
    input  logic                      lms_diag_mode,          // 1: pause 1 cycle to stream LMS weights
    input  logic                      edge_select,            // 0: nominal, 1: 180-deg phase shift
    input  logic                      extern_force_refp,      // External override: force_refp
    input  logic                      extern_force_refn,      // External override: force_refn
    input  logic                      extern_force_cm,        // External override: force_cm
    input  logic                      extern_force_msb,       // External override: force_msb
    input  logic                      extern_force_lsb,       // External override: force_lsb
    input  logic                      extern_caldac_ctrl,     // External override: caldac_ctrl
    input  logic [0:NUM_CAL_STAGES-1] extern_calibrate_stage, // External override: cal stage
    input  logic                      clk1,                   // Phase 1 ADC clock
    input  logic                      clk2,                   // Phase 2 ADC clock
    input  logic                      clk,                    // System clock
    input  logic                      reset_n,                // Synchronous/async active-low reset
    // Optional 180 nm audit extensions
    input  logic                      ph_offset_cal_vcm_en,
    input  logic [DATA_WIDTH-1:0]     adc_offset,
    input  logic                      offset_corr_en,
    input  logic                      last_stage_2bit_en,
    input  logic                      nl_corr_en,
    input  logic [3:0]                nl_stage_en,
    input  logic [47:0]               nl_c3_pk,
    input  logic [47:0]               nl_c5_pk,
    input  logic [47:0]               nl_c7_pk,
    // Single-step debug ports
    output logic                      step_paused,
    output logic [1:0]                step_phase,
    output logic                      step_sub,
    input  logic                      cal_step_mode,
    input  logic                      cal_step_go
);

    logic [0:NUM_STAGES-1]     msb_internal;
    logic [0:NUM_STAGES-1]     lsb_internal;
    logic [DATA_WIDTH-1:0]     calibrated_adc_out;
    logic [DATA_WIDTH-1:0]     synced_adc_cal_raw;
    logic [DATA_WIDTH-1:0]     lms_diag_hold;
    logic                      lms_diag_valid_int;
    logic [DATA_WIDTH-1:0]     current_weight;
    logic                      force_msb;
    logic                      force_lsb;
    logic                      caldac_ctrl;
    logic                      force_refp;
    logic                      force_cm;
    logic [0:NUM_CAL_STAGES-1] calibrate_stage;

    // OR gates for internal cal_engine and external config overrides
    always_comb begin
        adc_force_msb   = extern_force_msb   || force_msb;
        adc_force_lsb   = extern_force_lsb   || force_lsb;
        adc_caldac_ctrl = extern_caldac_ctrl || caldac_ctrl;
        adc_force_refp  = extern_force_refp  || force_refp;
        adc_force_refn  = extern_force_refn;
        adc_force_cm    = extern_force_cm    || force_cm;

        for (int i = 0; i < NUM_CAL_STAGES; i++) begin
            adc_calibrate_stage[i] = extern_calibrate_stage[i] || calibrate_stage[i];
        end
    end

    // Mux to select correction logic input (ADC vs test pattern) and mask
    // upstream stages (< current_stage) to neutral 2'b01 during stage cal.
    always_comb begin
        if (test_correction_logic) begin
            msb_internal = test_msb;
            lsb_internal = test_lsb;
        end else begin
            msb_internal = synced_msb;
            lsb_internal = synced_lsb;
            if (adc_calibrate_stage != '0) begin
                automatic int first_active = NUM_STAGES;
                for (int i = 0; i < NUM_CAL_STAGES; i++) begin
                    if (adc_calibrate_stage[i] && (i < first_active)) begin
                        first_active = i;
                    end
                end
                for (int i = 0; i < NUM_STAGES; i++) begin
                    if (i < first_active) begin
                        msb_internal[i] = 1'b0;
                        lsb_internal[i] = 1'b1;
                    end
                end
            end
        end

        if (int'(current_stage) < NUM_STAGES) begin
            current_weight = weight_sel ? w2[int'(current_stage)] : w0[int'(current_stage)];
        end else begin
            current_weight = '0;
        end
    end

    cal_engine #(
        .DATA_WIDTH     (DATA_WIDTH),
        .ACC_WIDTH      (ACC_WIDTH),
        .NUM_CAL_STAGES (NUM_CAL_STAGES),
        .STAGE_W        (STAGE_W),
        .MEAS_CYCLES_W  (MEAS_CYCLES_W),
        .LATENCY_W      (LATENCY_W),
        .LMS_MU_W       (LMS_MU_W),
        .LMS_ITER_W     (LMS_ITER_W)
    ) u_cal_engine (
        .write_data      (write_data),
        .busy            (busy),
        .force_refp      (force_refp),
        .force_cm        (force_cm),
        .clear_regs      (clear_regs_internal),
        .force_msb       (force_msb),
        .force_lsb       (force_lsb),
        .caldac_ctrl     (caldac_ctrl),
        .calibrate_stage (calibrate_stage),
        .current_stage   (current_stage),
        .weight_sel      (weight_sel),
        .g_sel           (g_sel),
        .o_sel           (o_sel),
        .write           (write),
        .lms_diag_valid  (lms_diag_valid_int),
        .adc_output      (calibrated_adc_out),
        .current_weight  (current_weight),
        .meas_cycles     (meas_cycles),
        .cal_stages      (cal_stages),
        .calibrate       (calibrate),
        .cal_mode        (cal_mode),
        .lms_sign_only   (lms_sign_only),
        .lms_diag_mode   (lms_diag_mode),
        .lms_mu_shift         (lms_mu_shift),
        .lms_iters            (lms_iters),
        .ph_offset_cal_vcm_en (ph_offset_cal_vcm_en),
        .step_paused          (step_paused),
        .step_phase           (step_phase),
        .step_sub             (step_sub),
        .cal_step_mode        (cal_step_mode),
        .cal_step_go          (cal_step_go),
        .clk                  (clk2),
        .reset_n              (reset_n)
    );

    correction_logic #(
        .NUM_STAGES (NUM_STAGES),
        .DATA_WIDTH (DATA_WIDTH)
    ) u_correction_logic (
        .calibrated_adc_out  (calibrated_adc_out),
        .overflow_flag       (overflow_flag),
        .w0                  (w0),
        .w2                  (w2),
        .msb                 (msb_internal),
        .lsb                 (lsb_internal),
        .output_format       (adc_output_format),
        .busy                (busy || (adc_calibrate_stage != '0)),
        .enable_overflow_mon (enable_overflow_mon),
        .clk1                (clk1),
        .clk2                (clk2),
        .reset_n             (reset_n),
        .adc_offset          (adc_offset),
        .offset_corr_en      (offset_corr_en),
        .last_stage_2bit_en  (last_stage_2bit_en),
        .nl_corr_en          (nl_corr_en),
        .nl_stage_en         (nl_stage_en),
        .nl_c3_pk            (nl_c3_pk),
        .nl_c5_pk            (nl_c5_pk),
        .nl_c7_pk            (nl_c7_pk)
    );

    data_capture #(
        .NUM_STAGES (NUM_STAGES),
        .DATA_WIDTH (DATA_WIDTH)
    ) u_data_capture (
        .synced_msb     (synced_msb),
        .synced_lsb     (synced_lsb),
        .synced_adc_cal (synced_adc_cal_raw),
        .msb            (msb),
        .lsb            (lsb),
        .adc_cal        (calibrated_adc_out),
        .edge_select    (edge_select),
        .clk            (clk)
    );

    // Synchronize clk2-domain LMS diagnostic weight updates onto clk domain and hold
    always_ff @(posedge clk or negedge reset_n) begin : lms_diag_sync
        if (!reset_n) begin
            lms_diag_valid <= 1'b0;
            lms_diag_hold  <= '0;
        end else begin
            lms_diag_valid <= lms_diag_valid_int;
            if (!busy) begin
                lms_diag_hold <= '0;
            end else if (lms_diag_valid_int) begin
                lms_diag_hold <= write_data;
            end
        end
    end : lms_diag_sync

    always_comb begin
        if (cal_mode && lms_diag_mode && busy) begin
            synced_adc_cal = lms_diag_hold;
        end else begin
            synced_adc_cal = synced_adc_cal_raw;
        end
    end

endmodule : cal_unit
