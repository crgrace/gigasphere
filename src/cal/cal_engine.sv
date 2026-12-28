//==============================================================================
// Module: cal_engine
// Description: Top-level calibration processing engine combining FSM control
//              and datapath for pipelined ADC stage weight, gain, and offset
//              calibration.
//==============================================================================
module cal_engine #(
    parameter int DATA_WIDTH     = 16,
    parameter int ACC_WIDTH      = 32,
    parameter int NUM_CAL_STAGES = 7,
    parameter int STAGE_W        = 3,
    parameter int MEAS_CYCLES_W  = 4,
    parameter int LATENCY_W      = 4,
    parameter int LMS_MU_W       = 4,
    parameter int LMS_ITER_W     = 4
) (
    output logic [DATA_WIDTH-1:0]     write_data,      // Weight/gain/offset data
    output logic                      busy,            // Calibration in progress
    output logic                      force_refp,      // Force +Vref (gain meas)
    output logic                      force_cm,        // Force CM (offset meas)
    output logic                      clear_regs,      // Clear datapath & CL regs
    output logic                      force_msb,       // Forced stage MSB
    output logic                      force_lsb,       // Forced stage LSB
    output logic                      caldac_ctrl,     // 0: vth1 (w0), 1: vth2 (w2)
    output logic [NUM_CAL_STAGES-1:0] calibrate_stage, // One-hot stage cal enable
    output logic [STAGE_W-1:0]        current_stage,   // Stage index to CL regfile
    output logic                      weight_sel,      // 0: w0, 1: w2
    output logic                      g_sel,           // 1: write gain measurement
    output logic                      o_sel,           // 1: write offset measurement
    output logic                      write,           // Write strobe to CL regfile
    output logic                      lms_diag_valid,  // 1-cycle strobe when diag weight emitted
    output logic                      step_paused,     // 1: paused in STEP_PAUSE
    output logic [1:0]                step_phase,      // Current calibration phase
    output logic                      step_sub,        // Current sub-step
    input  logic [DATA_WIDTH-1:0]     adc_output,      // Measured ADC data word
    input  logic [DATA_WIDTH-1:0]     current_weight,  // Current weight for LMS update
    input  logic [MEAS_CYCLES_W-1:0]  meas_cycles,     // Log2 averaging cycles
    input  logic [STAGE_W-1:0]        cal_stages,      // Number of stages to calibrate
    input  logic                      calibrate,       // Active-high calibrate command
    input  logic                      cal_mode,        // 0: direct avg, 1: LMS
    input  logic                      lms_sign_only,   // 0: sign*mag, 1: sign-only
    input  logic                      lms_diag_mode,   // 1: pause 1 cycle to stream LMS weights
    input  logic [LMS_MU_W-1:0]       lms_mu_shift,    // Log2 inverse LMS step size
    input  logic [LMS_ITER_W-1:0]     lms_iters,       // Log2 LMS iterations
    input  logic                      ph_offset_cal_vcm_en, // 1: assert stg0 cal_en during PH_OFFSET
    input  logic                      cal_step_mode,        // 1: single-step pause mode
    input  logic                      cal_step_go,          // 1-cycle resume pulse
    input  logic                      clk,             // Calibration engine clock
    input  logic                      reset_n          // Asynchronous active-low reset
);

    logic [1:0] force_cal;
    logic       cal_stage_en;
    logic       latency_cnt_max;
    logic       stage_cnt_zero;
    logic       cycle_cnt_zero;
    logic       iter_cnt_zero;
    logic       clear_latency_cnt;
    logic       clear_cycle_cnt;
    logic       clear_stage_cnt;
    logic       alu_en;
    logic       alu_sub;
    logic       acc_clear;
    logic       ld_meas;
    logic       ld_calbits;
    logic       ld_calcycles;
    logic       ld_lms_iters;
    logic       ld_weight;
    logic       lms_update_en;
    logic       latency_cnt_en;
    logic       stage_cnt_en;
    logic       cycle_cnt_en;
    logic       iter_cnt_en;

    always_comb begin
        // Fixed stage-select mapping (audit fix):
        //   cal_engine outputs [NUM_CAL_STAGES-1:0] connected positionally to
        //   ascending [0:NUM_CAL_STAGES-1] in cal_unit. Using NUM_CAL_STAGES-1
        //   instead of cal_stages-1 ensures adc_calibrate_stage[current_stage]==1
        //   for ALL cal_stages <= NUM_CAL_STAGES (bit-identical when equal).
        if (cal_stage_en && (int'(current_stage) < NUM_CAL_STAGES)) begin
            calibrate_stage = NUM_CAL_STAGES'(1) << (NUM_CAL_STAGES - 1 - int'(current_stage));
        end else if (ph_offset_cal_vcm_en && force_cm) begin
            // Assert Stage 0 calibrate_stage during PH_OFFSET so SW_VCM_P/N closes
            calibrate_stage = NUM_CAL_STAGES'(1) << (NUM_CAL_STAGES - 1);
        end else begin
            calibrate_stage = '0;
        end
        force_msb = force_cal[1];
        force_lsb = force_cal[0];
    end

    cal_engine_fsm u_fsm (
        .force_cal         (force_cal),
        .force_refp        (force_refp),
        .force_cm          (force_cm),
        .busy              (busy),
        .cal_stage_en      (cal_stage_en),
        .caldac_ctrl       (caldac_ctrl),
        .clear_regs        (clear_regs),
        .clear_latency_cnt (clear_latency_cnt),
        .clear_cycle_cnt   (clear_cycle_cnt),
        .clear_stage_cnt   (clear_stage_cnt),
        .alu_en            (alu_en),
        .alu_sub           (alu_sub),
        .acc_clear         (acc_clear),
        .ld_meas           (ld_meas),
        .ld_calbits        (ld_calbits),
        .ld_calcycles      (ld_calcycles),
        .ld_lms_iters      (ld_lms_iters),
        .ld_weight         (ld_weight),
        .lms_update_en     (lms_update_en),
        .lms_diag_valid    (lms_diag_valid),
        .weight_sel        (weight_sel),
        .g_sel             (g_sel),
        .o_sel             (o_sel),
        .latency_cnt_en    (latency_cnt_en),
        .stage_cnt_en      (stage_cnt_en),
        .cycle_cnt_en      (cycle_cnt_en),
        .iter_cnt_en       (iter_cnt_en),
        .write             (write),
        .step_paused       (step_paused),
        .step_phase        (step_phase),
        .step_sub          (step_sub),
        .calibrate         (calibrate),
        .cal_mode          (cal_mode),
        .lms_diag_mode     (lms_diag_mode),
        .cal_step_mode     (cal_step_mode),
        .cal_step_go       (cal_step_go),
        .latency_cnt_max   (latency_cnt_max),
        .stage_cnt_zero    (stage_cnt_zero),
        .cycle_cnt_zero    (cycle_cnt_zero),
        .iter_cnt_zero     (iter_cnt_zero),
        .clk               (clk),
        .reset_n           (reset_n)
    );

    cal_engine_datapath #(
        .DATA_WIDTH    (DATA_WIDTH),
        .ACC_WIDTH     (ACC_WIDTH),
        .MEAS_CYCLES_W (MEAS_CYCLES_W),
        .STAGE_W       (STAGE_W),
        .LATENCY_W     (LATENCY_W),
        .LMS_MU_W      (LMS_MU_W),
        .LMS_ITER_W    (LMS_ITER_W)
    ) u_datapath (
        .write_data        (write_data),
        .latency_cnt_max   (latency_cnt_max),
        .stage_cnt_zero    (stage_cnt_zero),
        .cycle_cnt_zero    (cycle_cnt_zero),
        .iter_cnt_zero     (iter_cnt_zero),
        .current_stage     (current_stage),
        .adc_output        (adc_output),
        .current_weight    (current_weight),
        .meas_cycles       (meas_cycles),
        .cal_stages        (cal_stages),
        .lms_mu_shift      (lms_mu_shift),
        .lms_iters         (lms_iters),
        .lms_sign_only     (lms_sign_only),
        .lms_update_en     (lms_update_en),
        .clear_latency_cnt (clear_latency_cnt),
        .clear_cycle_cnt   (clear_cycle_cnt),
        .clear_stage_cnt   (clear_stage_cnt),
        .alu_en            (alu_en),
        .alu_sub           (alu_sub),
        .acc_clear         (acc_clear),
        .ld_meas           (ld_meas),
        .ld_calbits        (ld_calbits),
        .ld_calcycles      (ld_calcycles),
        .ld_lms_iters      (ld_lms_iters),
        .ld_weight         (ld_weight),
        .latency_cnt_en    (latency_cnt_en),
        .stage_cnt_en      (stage_cnt_en),
        .cycle_cnt_en      (cycle_cnt_en),
        .iter_cnt_en       (iter_cnt_en),
        .clk               (clk),
        .reset_n           (reset_n)
    );

endmodule : cal_engine
