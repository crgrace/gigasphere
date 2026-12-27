//==============================================================================
// Module: cal_engine_datapath
// Description: Behavioral, synthesizable datapath for the calibration engine
//              comprising the averaging ALU/accumulator, measurement/weight
//              registers, and calibration loop counters.
//==============================================================================
module cal_engine_datapath #(
    parameter int DATA_WIDTH    = 16,
    parameter int ACC_WIDTH     = 32,
    parameter int MEAS_CYCLES_W = 4,
    parameter int STAGE_W       = gigasphere_pkg::STAGE_W,
    parameter int LATENCY_W     = 4,
    parameter int LMS_MU_W      = 4,
    parameter int LMS_ITER_W    = 4
) (
    output logic [DATA_WIDTH-1:0]    write_data,        // Weight/gain/offset to register file
    output logic                     latency_cnt_max,   // Pipeline latency counter done
    output logic                     stage_cnt_zero,    // All calibration stages done
    output logic                     cycle_cnt_zero,    // All averaging cycles done
    output logic                     iter_cnt_zero,     // All LMS iterations done
    output logic [STAGE_W-1:0]       current_stage,     // Stage currently under calibration
    input  logic [DATA_WIDTH-1:0]    adc_output,        // Measured word from ADC
    input  logic [DATA_WIDTH-1:0]    current_weight,    // Current weight for LMS update
    input  logic [MEAS_CYCLES_W-1:0] meas_cycles,       // Log2 number of averaging cycles
    input  logic [STAGE_W-1:0]       cal_stages,        // Number of stages to calibrate
    input  logic [LMS_MU_W-1:0]      lms_mu_shift,      // Log2 inverse LMS step size
    input  logic [LMS_ITER_W-1:0]    lms_iters,         // Log2 number of LMS iterations
    input  logic                     lms_sign_only,     // 0: sign*mag LMS, 1: sign-only LMS
    input  logic                     lms_update_en,     // Select incremental LMS update
    input  logic                     clear_latency_cnt, // Clear latency counter
    input  logic                     clear_cycle_cnt,   // Clear cycle counter
    input  logic                     clear_stage_cnt,   // Clear stage counter
    input  logic                     alu_en,            // Accumulate ALU output
    input  logic                     alu_sub,           // ALU operation (0: add, 1: subtract)
    input  logic                     acc_clear,         // Clear accumulator
    input  logic                     ld_meas,           // Latch ADC output
    input  logic                     ld_calbits,        // Load stage counter
    input  logic                     ld_calcycles,      // Load cycle counter
    input  logic                     ld_lms_iters,      // Load LMS iteration counter
    input  logic                     ld_weight,         // Latch computed weight
    input  logic                     latency_cnt_en,    // Enable latency counter
    input  logic                     stage_cnt_en,      // Enable stage counter
    input  logic                     cycle_cnt_en,      // Enable cycle counter
    input  logic                     iter_cnt_en,       // Enable LMS iteration counter
    input  logic                     clk,               // Calibration engine clock
    input  logic                     reset_n            // Asynchronous active-low reset
);

    localparam int CYCLE_CNT_W = (1 << MEAS_CYCLES_W);
    localparam int ITER_CNT_W  = (1 << LMS_ITER_W);

    // Datapath registers & combinational intermediates
    logic        [DATA_WIDTH-1:0] meas_word;
    logic        [ACC_WIDTH-1:0]  acc;
    logic        [ACC_WIDTH-1:0]  meas_word_ext;
    logic        [ACC_WIDTH-1:0]  alu_out;
    logic        [ACC_WIDTH-1:0]  shifted_acc;

    // LMS error & incremental weight update signals
    logic        [DATA_WIDTH-1:0] err_word;
    logic signed [DATA_WIDTH-1:0] err_signed;
    logic        [DATA_WIDTH-1:0] err_abs;
    logic        [DATA_WIDTH-1:0] shifted_err;
    logic        [DATA_WIDTH-1:0] step_mag;
    logic signed [DATA_WIDTH-1:0] lms_delta;
    logic        [DATA_WIDTH-1:0] lms_next_weight;

    // Loop counters
    logic [LATENCY_W-1:0]   latency_cnt;
    logic [CYCLE_CNT_W-1:0] cycle_cnt;
    logic [CYCLE_CNT_W-1:0] calibration_cycles;
    logic [ITER_CNT_W-1:0]  iter_cnt;
    logic [ITER_CNT_W-1:0]  lms_iter_target;

    always_comb begin : comb_logic
        calibration_cycles = (CYCLE_CNT_W'(1) << meas_cycles) - CYCLE_CNT_W'(1);
        lms_iter_target    = (ITER_CNT_W'(1)  << lms_iters)   - ITER_CNT_W'(1);
        meas_word_ext      = {{(ACC_WIDTH - DATA_WIDTH){1'b0}}, meas_word};
        alu_out            = alu_sub ? (acc - meas_word_ext) : (acc + meas_word_ext);
        shifted_acc        = acc >> meas_cycles;

        err_word           = shifted_acc[DATA_WIDTH-1:0];
        err_signed         = signed'(err_word);
        err_abs            = (err_signed < 0) ? (~err_word + DATA_WIDTH'(1)) : err_word;
        shifted_err        = err_abs >> lms_mu_shift;

        if (err_signed == 0) begin
            step_mag = '0;
        end else if (lms_sign_only) begin
            step_mag = DATA_WIDTH'(1) << lms_mu_shift;
        end else begin
            step_mag = (shifted_err == '0) ? DATA_WIDTH'(1) : shifted_err;
        end

        lms_delta          = (err_signed < 0) ? (-signed'(step_mag)) : signed'(step_mag);
        lms_next_weight    = current_weight + DATA_WIDTH'(lms_delta);

        latency_cnt_max    = (latency_cnt   == '1);
        stage_cnt_zero     = (current_stage == '0);
        cycle_cnt_zero     = (cycle_cnt     == '0);
        iter_cnt_zero      = (iter_cnt      == '0);
    end : comb_logic

    // Averaging ALU, accumulator, measurement, and weight output registers
    always_ff @(posedge clk or negedge reset_n) begin : datapath_regs
        if (!reset_n) begin
            meas_word  <= '0;
            acc        <= '0;
            write_data <= '0;
        end else begin
            if (ld_meas) begin
                meas_word <= adc_output;
            end

            if (acc_clear) begin
                acc <= '0;
            end else if (alu_en) begin
                acc <= alu_out;
            end

            if (ld_weight) begin
                write_data <= lms_update_en ? lms_next_weight : err_word;
            end
        end
    end : datapath_regs

    // Calibration loop counters (priority: reset_n -> clear -> load -> enable)
    always_ff @(posedge clk or negedge reset_n) begin : loop_counters
        if (!reset_n) begin
            latency_cnt   <= '0;
            current_stage <= '0;
            cycle_cnt     <= '0;
            iter_cnt      <= '0;
        end else begin
            if (clear_latency_cnt) begin
                latency_cnt <= '0;
            end else if (latency_cnt_en) begin
                latency_cnt <= latency_cnt + LATENCY_W'(1);
            end

            if (clear_stage_cnt) begin
                current_stage <= '0;
            end else if (ld_calbits) begin
                current_stage <= cal_stages;
            end else if (stage_cnt_en) begin
                current_stage <= current_stage - STAGE_W'(1);
            end

            if (clear_cycle_cnt) begin
                cycle_cnt <= '0;
            end else if (ld_calcycles) begin
                cycle_cnt <= calibration_cycles;
            end else if (cycle_cnt_en) begin
                cycle_cnt <= cycle_cnt - CYCLE_CNT_W'(1);
            end

            if (clear_stage_cnt) begin
                iter_cnt <= '0;
            end else if (ld_lms_iters) begin
                iter_cnt <= lms_iter_target;
            end else if (iter_cnt_en) begin
                iter_cnt <= iter_cnt - ITER_CNT_W'(1);
            end
        end
    end : loop_counters

endmodule : cal_engine_datapath
