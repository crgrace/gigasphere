//==============================================================================
// Module: cal_engine_fsm
// Description: Simplified 10-state control FSM parameterized by measurement
//              phase (PH_W0, PH_W2, PH_GAIN, PH_OFFSET) and sub-step (add/sub),
//              with optional LMS diagnostic output cycle (DIAG_OUT).
//              All outputs are registered to prevent glitches.
//==============================================================================
module cal_engine_fsm (
    output logic [1:0] force_cal,         // Data force bits (00, 01, or 10)
    output logic       force_refp,        // Force positive reference (gain meas)
    output logic       force_cm,          // Force common-mode (offset meas)
    output logic       busy,              // Calibration in progress
    output logic       cal_stage_en,      // Enable stage calibration mode
    output logic       caldac_ctrl,       // 0: vth1 (w0), 1: vth2 (w2)
    output logic       clear_regs,        // Clear datapath & correction regs
    output logic       clear_latency_cnt, // Clear latency counter
    output logic       clear_cycle_cnt,   // Clear cycle counter
    output logic       clear_stage_cnt,   // Clear stage counter
    output logic       alu_en,            // Enable accumulator capture
    output logic       alu_sub,           // ALU operation (0: add, 1: sub)
    output logic       acc_clear,         // Clear accumulator
    output logic       ld_meas,           // Latch ADC output
    output logic       ld_calbits,        // Load number of cal stages
    output logic       ld_calcycles,      // Load number of averaging cycles
    output logic       ld_lms_iters,      // Load number of LMS iterations
    output logic       ld_weight,         // Latch computed weight
    output logic       lms_update_en,     // Select incremental LMS weight update
    output logic       lms_diag_valid,    // 1-cycle strobe when diag weight emitted
    output logic       weight_sel,        // 0: w0, 1: w2
    output logic       g_sel,             // Select gain register write
    output logic       o_sel,             // Select offset register write
    output logic       latency_cnt_en,    // Enable latency counter
    output logic       stage_cnt_en,      // Enable stage counter
    output logic       cycle_cnt_en,      // Enable cycle counter
    output logic       iter_cnt_en,       // Enable LMS iteration counter
    output logic       write,             // Write strobe to register file
    output logic       step_paused,       // 1: paused in STEP_PAUSE awaiting cal_step_go
    output logic [1:0] step_phase,        // Current phase (0=W0,1=W2,2=GAIN,3=OFFSET)
    output logic       step_sub,          // Current sub-step
    input  logic       calibrate,         // Start calibration command
    input  logic       cal_mode,          // 0: direct averaging, 1: iterative LMS
    input  logic       lms_diag_mode,     // 1: pause 1 cycle to stream LMS weights
    input  logic       cal_step_mode,     // 1: pause after each WRITE_EN for SPI debug
    input  logic       cal_step_go,       // 1-cycle pulse to resume from STEP_PAUSE
    input  logic       latency_cnt_max,   // Latency counter reached max
    input  logic       stage_cnt_zero,    // Stage counter reached zero
    input  logic       cycle_cnt_zero,    // Cycle counter reached zero
    input  logic       iter_cnt_zero,     // LMS iteration counter reached zero
    input  logic       clk,               // Calibration engine clock
    input  logic       reset_n            // Asynchronous active-low reset
);

    typedef enum logic [3:0] {
        IDLE         = 4'd0,
        INIT_ADC     = 4'd1,
        LOAD_CFG     = 4'd2,
        STAGE_START  = 4'd3,
        WAIT_LATENCY = 4'd4,
        MEASURE      = 4'd5,
        WRITE_LD     = 4'd6,
        WRITE_EN     = 4'd7,
        DONE         = 4'd8,
        DIAG_OUT     = 4'd9,
        STEP_PAUSE   = 4'd10
    } state_t;

    typedef enum logic [1:0] {
        PH_W0     = 2'd0,
        PH_W2     = 2'd1,
        PH_GAIN   = 2'd2,
        PH_OFFSET = 2'd3
    } phase_t;

    state_t state, next_state;
    phase_t phase, next_phase;
    logic   sub_step, next_sub_step;

    assign step_phase = phase;
    assign step_sub   = sub_step;

    always_ff @(posedge clk or negedge reset_n) begin : state_reg
        if (!reset_n) begin
            state    <= IDLE;
            phase    <= PH_W0;
            sub_step <= 1'b0;
        end else begin
            state    <= next_state;
            phase    <= next_phase;
            sub_step <= next_sub_step;
        end
    end : state_reg

    always_comb begin : set_next_state
        next_state    = state;
        next_phase    = phase;
        next_sub_step = sub_step;

        unique case (state)
            IDLE: begin
                if (calibrate) begin
                    next_state    = INIT_ADC;
                    next_phase    = PH_W0;
                    next_sub_step = 1'b0;
                end
            end

            INIT_ADC: begin
                next_state = LOAD_CFG;
            end

            LOAD_CFG: begin
                next_state = STAGE_START;
            end

            STAGE_START: begin
                if (stage_cnt_zero) begin
                    next_state = DONE;
                end else begin
                    next_state    = WAIT_LATENCY;
                    next_phase    = PH_W0;
                    next_sub_step = 1'b0;
                end
            end

            WAIT_LATENCY: begin
                if (latency_cnt_max) begin
                    next_state = MEASURE;
                end
            end

            MEASURE: begin
                if (cycle_cnt_zero) begin
                    if (((phase == PH_W0) || (phase == PH_W2)) && !sub_step) begin
                        next_state    = WAIT_LATENCY;
                        next_sub_step = 1'b1;
                    end else begin
                        next_state = WRITE_LD;
                    end
                end
            end

            WRITE_LD: begin
                next_state = WRITE_EN;
            end

            WRITE_EN: begin
                if (cal_step_mode) begin
                    next_state    = STEP_PAUSE;
                    next_phase    = phase;
                    next_sub_step = 1'b0;
                end else if (cal_mode && lms_diag_mode &&
                    ((phase == PH_W0) || (phase == PH_W2))) begin
                    next_state    = DIAG_OUT;
                    next_phase    = phase;
                    next_sub_step = 1'b0;
                end else begin
                    unique case (phase)
                        PH_W0: begin
                            next_state    = WAIT_LATENCY;
                            next_sub_step = 1'b0;
                            if (!cal_mode || iter_cnt_zero) begin
                                next_phase = PH_W2;
                            end
                        end
                        PH_W2: begin
                            next_sub_step = 1'b0;
                            if (cal_mode && !iter_cnt_zero) begin
                                next_state = WAIT_LATENCY;
                            end else if (stage_cnt_zero) begin
                                next_state = WAIT_LATENCY;
                                next_phase = PH_GAIN;
                            end else begin
                                next_state = STAGE_START;
                                next_phase = PH_W0;
                            end
                        end
                        PH_GAIN: begin
                            next_state    = WAIT_LATENCY;
                            next_phase    = PH_OFFSET;
                            next_sub_step = 1'b0;
                        end
                        PH_OFFSET: begin
                            next_state = DONE;
                        end
                    endcase
                end
            end

            STEP_PAUSE: begin
                if (!cal_step_mode || cal_step_go) begin
                    unique case (phase)
                        PH_W0: begin
                            next_state    = WAIT_LATENCY;
                            next_sub_step = 1'b0;
                            if (!cal_mode || iter_cnt_zero) begin
                                next_phase = PH_W2;
                            end
                        end
                        PH_W2: begin
                            next_sub_step = 1'b0;
                            if (cal_mode && !iter_cnt_zero) begin
                                next_state = WAIT_LATENCY;
                            end else if (stage_cnt_zero) begin
                                next_state = WAIT_LATENCY;
                                next_phase = PH_GAIN;
                            end else begin
                                next_state = STAGE_START;
                                next_phase = PH_W0;
                            end
                        end
                        PH_GAIN: begin
                            next_state    = WAIT_LATENCY;
                            next_phase    = PH_OFFSET;
                            next_sub_step = 1'b0;
                        end
                        PH_OFFSET: begin
                            next_state = DONE;
                        end
                    endcase
                end
            end

            DIAG_OUT: begin
                next_sub_step = 1'b0;
                if (phase == PH_W0) begin
                    next_state = WAIT_LATENCY;
                    if (iter_cnt_zero) begin
                        next_phase = PH_W2;
                    end
                end else begin
                    if (!iter_cnt_zero) begin
                        next_state = WAIT_LATENCY;
                    end else if (stage_cnt_zero) begin
                        next_state = WAIT_LATENCY;
                        next_phase = PH_GAIN;
                    end else begin
                        next_state = STAGE_START;
                        next_phase = PH_W0;
                    end
                end
            end

            DONE: begin
                if (!calibrate) begin
                    next_state = IDLE;
                end
            end

            default: begin
                next_state    = IDLE;
                next_phase    = PH_W0;
                next_sub_step = 1'b0;
            end
        endcase
    end : set_next_state

    always_ff @(posedge clk or negedge reset_n) begin : set_outputs
        if (!reset_n) begin
            force_cal         <= 2'b00;
            force_refp        <= 1'b0;
            force_cm          <= 1'b0;
            busy              <= 1'b0;
            cal_stage_en      <= 1'b0;
            caldac_ctrl       <= 1'b0;
            clear_regs        <= 1'b0;
            clear_latency_cnt <= 1'b0;
            clear_cycle_cnt   <= 1'b0;
            clear_stage_cnt   <= 1'b0;
            alu_en            <= 1'b0;
            alu_sub           <= 1'b0;
            acc_clear         <= 1'b0;
            ld_meas           <= 1'b0;
            ld_calbits        <= 1'b0;
            ld_calcycles      <= 1'b0;
            ld_lms_iters      <= 1'b0;
            ld_weight         <= 1'b0;
            lms_update_en     <= 1'b0;
            lms_diag_valid    <= 1'b0;
            weight_sel        <= 1'b0;
            g_sel             <= 1'b0;
            o_sel             <= 1'b0;
            latency_cnt_en    <= 1'b0;
            stage_cnt_en      <= 1'b0;
            cycle_cnt_en      <= 1'b0;
            iter_cnt_en       <= 1'b0;
            write             <= 1'b0;
            step_paused       <= 1'b0;
        end else begin
            // Registered defaults
            step_paused       <= (next_state == STEP_PAUSE);
            force_cal         <= 2'b00;
            force_refp        <= 1'b0;
            force_cm          <= 1'b0;
            busy              <= 1'b1;
            cal_stage_en      <= 1'b0;
            caldac_ctrl       <= 1'b0;
            clear_regs        <= 1'b0;
            clear_latency_cnt <= 1'b0;
            clear_cycle_cnt   <= 1'b0;
            clear_stage_cnt   <= 1'b0;
            alu_en            <= 1'b0;
            alu_sub           <= 1'b0;
            acc_clear         <= 1'b0;
            ld_meas           <= 1'b0;
            ld_calbits        <= 1'b0;
            ld_calcycles      <= 1'b0;
            ld_lms_iters      <= 1'b0;
            ld_weight         <= 1'b0;
            lms_update_en     <= 1'b0;
            lms_diag_valid    <= 1'b0;
            weight_sel        <= 1'b0;
            g_sel             <= 1'b0;
            o_sel             <= 1'b0;
            latency_cnt_en    <= 1'b0;
            stage_cnt_en      <= 1'b0;
            cycle_cnt_en      <= 1'b0;
            iter_cnt_en       <= 1'b0;
            write             <= 1'b0;

            unique case (next_state)
                IDLE: begin
                    busy <= 1'b0;
                end

                INIT_ADC: begin
                    clear_regs      <= !cal_mode;
                    clear_stage_cnt <= 1'b1;
                    ld_meas         <= 1'b1;
                end

                LOAD_CFG: begin
                    clear_latency_cnt <= 1'b1;
                    clear_cycle_cnt   <= 1'b1;
                    ld_calcycles      <= 1'b1;
                    ld_calbits        <= 1'b1;
                end

                STAGE_START: begin
                    acc_clear    <= 1'b1;
                    stage_cnt_en <= 1'b1;
                    ld_lms_iters <= 1'b1;
                    ld_meas      <= 1'b1;
                end

                WAIT_LATENCY,
                MEASURE: begin
                    ld_meas <= 1'b1;

                    // Drive stimulus for current calibration phase & sub-step
                    unique case (next_phase)
                        PH_W0: begin
                            cal_stage_en <= 1'b1;
                            caldac_ctrl  <= 1'b0;
                            force_cal    <= next_sub_step ? 2'b00 : 2'b01;
                        end
                        PH_W2: begin
                            cal_stage_en <= 1'b1;
                            caldac_ctrl  <= 1'b1;
                            force_cal    <= next_sub_step ? 2'b10 : 2'b01;
                        end
                        PH_GAIN: begin
                            force_refp <= 1'b1;
                        end
                        PH_OFFSET: begin
                            force_cm <= 1'b1;
                        end
                    endcase

                    if (next_state == WAIT_LATENCY) begin
                        ld_calcycles   <= 1'b1;
                        latency_cnt_en <= 1'b1;
                    end else begin
                        clear_latency_cnt <= 1'b1;
                        alu_en            <= 1'b1;
                        alu_sub           <= next_sub_step;
                        cycle_cnt_en      <= 1'b1;
                    end
                end

                WRITE_LD: begin
                    ld_meas         <= 1'b1;
                    ld_weight       <= 1'b1;
                    lms_update_en   <= cal_mode && ((next_phase == PH_W0) || (next_phase == PH_W2));
                    weight_sel      <= (next_phase == PH_W2);
                    g_sel           <= (next_phase == PH_GAIN);
                    o_sel           <= (next_phase == PH_OFFSET);
                end

                WRITE_EN: begin
                    ld_meas      <= 1'b1;
                    write        <= 1'b1;
                    acc_clear    <= 1'b1; // Clear accumulator cleanly after every write
                    weight_sel   <= (next_phase == PH_W2);
                    g_sel        <= (next_phase == PH_GAIN);
                    o_sel        <= (next_phase == PH_OFFSET);
                end

                DIAG_OUT: begin
                    ld_meas        <= 1'b1;
                    lms_diag_valid <= 1'b1;
                    weight_sel     <= (next_phase == PH_W2);
                end

                DONE: begin
                    busy    <= 1'b0;
                    ld_meas <= 1'b1;
                end

                default: begin
                    busy <= 1'b0;
                end
            endcase

            // On exiting WRITE_EN (or DIAG_OUT in diagnostic mode), decrement iter_cnt
            // when looping LMS iterations or reload iter_cnt when advancing PH_W0 -> PH_W2.
            if (((state == WRITE_EN) &&
                 !(cal_mode && lms_diag_mode && ((phase == PH_W0) || (phase == PH_W2)))) ||
                (state == DIAG_OUT)) begin
                if (cal_mode && !iter_cnt_zero &&
                    ((phase == PH_W0) || (phase == PH_W2))) begin
                    iter_cnt_en <= 1'b1;
                end
                if ((phase == PH_W0) && (!cal_mode || iter_cnt_zero)) begin
                    ld_lms_iters <= 1'b1;
                end
            end
        end
    end : set_outputs

endmodule : cal_engine_fsm
