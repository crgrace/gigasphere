// cal_controller.sv
// Back-to-Front LMS Digital Calibration Controller with Gear-Shifting
`timescale 1ns/1ps

module cal_controller #(
    parameter int NUM_STAGES          = 16,  // Total 1.5b MDAC stages in pipeline
    parameter int NUM_CAL_STAGES      = 5,   // Number of front-end stages to calibrate (M)
    parameter int B_DP                = 20,  // Datapath wordlength
    parameter int B_W                 = 22,  // Weight accumulator wordlength
    parameter int PIPE_LATENCY        = 16,  // Pipeline latency cycles for Y_recon to settle
    parameter int CAL_CYCLES_COARSE   = 500, // Iterations per stage in coarse phase
    parameter int CAL_CYCLES_FINE     = 1500 // Iterations per stage in fine phase
)(
    input  logic                      clk,
    input  logic                      rst_n,

    // --- External Launch & Status Control Interface ---
    input  logic                      cal_start,         // External start bit (0->1 rising edge launched)
    output logic                      cal_busy,          // High while calibration FSM is active
    output logic                      cal_done,          // Pulses high upon full calibration completion

    // --- Gear-Shifting Configuration Interface ---
    input  logic                      gear_shift_en,     // 1: Enable coarse->fine gear shifting, 0: Constant fine mu
    input  logic [3:0]                cfg_mu_coarse,     // Coarse step shift S_coarse (e.g., 4 => mu = 1/16)
    input  logic [3:0]                cfg_mu_fine,       // Fine step shift S_fine (e.g., 8 => mu = 1/256)

    // --- Top-Level Reconstructed Signal Input ---
    input  logic signed [B_DP-1:0]    Y_recon_top,       // Full pipeline reconstructed output Y_0

    // --- Analog Macro Test Control Outputs ---
    output logic [1:0]                analog_test_sel,   // 2'b01: +Vref/4 test, 2'b10: -Vref/4 test, 2'b00: normal
    
    // --- Per-Stage Interface Signals ---
    output logic [NUM_STAGES-1:0]     stage_force_en,    // Enables forced sub-ADC decisions
    output logic signed [1:0]         stage_force_code,  // Forced decision D_k in {-1, 0, +1}
    output logic [NUM_STAGES-1:0]     stage_cal_en,      // Enables LMS adaptation on target stage
    output logic [NUM_STAGES-1:0]     stage_update_trig, // Pulse to execute LMS weight update
    output logic                      stage_branch_sel,  // 0: W+ (+Vref/4), 1: W- (-Vref/4)
    output logic signed [B_DP-1:0]    stage_err_dp,      // Scaled error signal e_dp for target stage
    output logic [3:0]                stage_mu_shift     // Dynamic power-of-2 step shift applied to stage
);

    localparam int TOTAL_CAL_CYCLES = CAL_CYCLES_COARSE + CAL_CYCLES_FINE;

    // -------------------------------------------------------------------------
    // 1. Dual Flip-Flop Synchronizer & Edge Detector for cal_start
    // -------------------------------------------------------------------------
    logic start_sync0, start_sync1, start_sync_d;
    logic start_pulse;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            start_sync0  <= 1'b0;
            start_sync1  <= 1'b0;
            start_sync_d  <= 1'b0;
        end else begin
            start_sync0  <= cal_start;
            start_sync1  <= start_sync0;
            start_sync_d  <= start_sync1;
        end
    end

    // Requires 0 -> 1 transition to launch new calibration run
    assign start_pulse = start_sync1 && !start_sync_d;

    // -------------------------------------------------------------------------
    // 2. FSM States and Internal Registers
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_IDLE,          // Waiting for cal_start rising edge
        ST_POS_D0,        // Force D=0 at +Vref/4, wait pipeline latency
        ST_POS_D1,        // Force D=+1 at +Vref/4, wait latency, update W+
        ST_NEG_D0,        // Force D=0 at -Vref/4, wait pipeline latency
        ST_NEG_DN1,       // Force D=-1 at -Vref/4, wait latency, update W-
        ST_NEXT_ITER,     // Increment iteration / check gear shift or advance stage
        ST_DONE           // Calibration complete
    } state_t;

    state_t state, next_state;

    // Counters & Storage Registers (16-bit wide)
    logic [$clog2(NUM_STAGES)-1:0]         curr_stage_idx; // k = M-1 down to 0
    logic [15:0]                           cycle_cnt;      // Iteration counter per stage
    logic [$clog2(PIPE_LATENCY+1):0]       lat_cnt;        // Pipeline latency counter
    logic signed [B_DP-1:0]                Y_sample_0;     // Captured Y when D=0

    // -------------------------------------------------------------------------
    // 3. Dynamic Gear-Shifting Step-Size Selection Logic
    // -------------------------------------------------------------------------
    always_comb begin
        if (gear_shift_en && (cycle_cnt < CAL_CYCLES_COARSE)) begin
            stage_mu_shift = cfg_mu_coarse; // Fast, coarse acquisition phase
        end else begin
            stage_mu_shift = cfg_mu_fine;   // High-precision fine tracking phase
        end
    end

    // -------------------------------------------------------------------------
    // 4. FSM Sequential Logic
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= ST_IDLE;
            curr_stage_idx <= '0;
            cycle_cnt      <= '0;
            lat_cnt        <= '0;
            Y_sample_0     <= '0;
            cal_done       <= 1'b0;
        end else begin
            state    <= next_state;
            cal_done <= 1'b0; // Default 1-cycle pulse

            case (state)
                ST_IDLE: begin
                    if (start_pulse) begin
                        curr_stage_idx <= NUM_CAL_STAGES - 1; // Start at highest calibrated stage (M-1)
                        cycle_cnt      <= '0;
                        lat_cnt        <= '0;
                    end
                end

                ST_POS_D0: begin
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        Y_sample_0 <= Y_recon_top; // Capture Y_top when D=0
                        lat_cnt    <= '0;
                    end else begin
                        lat_cnt <= lat_cnt + 1'b1;
                    end
                end

                ST_POS_D1: begin
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        lat_cnt <= '0;
                    end else begin
                        lat_cnt <= lat_cnt + 1'b1;
                    end
                end

                ST_NEG_D0: begin
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        Y_sample_0 <= Y_recon_top; // Capture Y_top when D=0
                        lat_cnt    <= '0;
                    end else begin
                        lat_cnt <= lat_cnt + 1'b1;
                    end
                end

                ST_NEG_DN1: begin
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        lat_cnt <= '0;
                    end else begin
                        lat_cnt <= lat_cnt + 1'b1;
                    end
                end

                ST_NEXT_ITER: begin
                    if (cycle_cnt == TOTAL_CAL_CYCLES - 1) begin
                        cycle_cnt <= '0;
                        if (curr_stage_idx == 0) begin
                            // All calibrated stages complete
                        end else begin
                            curr_stage_idx <= curr_stage_idx - 1'b1; // Move to next stage back-to-front
                        end
                    end else begin
                        cycle_cnt <= cycle_cnt + 1'b1;
                    end
                end

                ST_DONE: begin
                    cal_done <= 1'b1;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 5. FSM Next-State Combinational Logic
    // -------------------------------------------------------------------------
    always_comb begin
        next_state = state;
        case (state)
            ST_IDLE: begin
                if (start_pulse) next_state = ST_POS_D0;
            end

            ST_POS_D0: begin
                if (lat_cnt == PIPE_LATENCY - 1) next_state = ST_POS_D1;
            end

            ST_POS_D1: begin
                if (lat_cnt == PIPE_LATENCY - 1) next_state = ST_NEG_D0;
            end

            ST_NEG_D0: begin
                if (lat_cnt == PIPE_LATENCY - 1) next_state = ST_NEG_DN1;
            end

            ST_NEG_DN1: begin
                if (lat_cnt == PIPE_LATENCY - 1) next_state = ST_NEXT_ITER;
            end

            ST_NEXT_ITER: begin
                if (cycle_cnt == TOTAL_CAL_CYCLES - 1) begin
                    if (curr_stage_idx == 0)
                        next_state = ST_DONE;
                    else
                        next_state = ST_POS_D0;
                end else begin
                    next_state = ST_POS_D0;
                end
            end

            ST_DONE: begin
                next_state = ST_IDLE;
            end

            default: next_state = ST_IDLE;
        endcase
    end

    // -------------------------------------------------------------------------
    // 6. Output Control Signals & Error Scaling
    // -------------------------------------------------------------------------
    assign cal_busy = (state != ST_IDLE);

    // Error scaling: e_local = (Y_sample_0 - Y_recon_top) << curr_stage_idx
    logic signed [B_DP-1:0] raw_diff;
    assign raw_diff     = Y_sample_0 - Y_recon_top;
    assign stage_err_dp = raw_diff <<< curr_stage_idx;

    always_comb begin
        // Defaults
        analog_test_sel   = 2'b00; // Normal input
        stage_force_en    = '0;
        stage_force_code  = 2'sb00;
        stage_cal_en      = '0;
        stage_update_trig = '0;
        stage_branch_sel  = 1'b0;

        if (cal_busy && (state != ST_DONE)) begin
            stage_force_en[curr_stage_idx] = 1'b1;
            stage_cal_en[curr_stage_idx]   = 1'b1;

            case (state)
                ST_POS_D0: begin
                    analog_test_sel   = 2'b01; // +Vref/4 test voltage
                    stage_force_code  = 2'sb00; // D_k = 0
                end

                ST_POS_D1: begin
                    analog_test_sel   = 2'b01; // +Vref/4 test voltage
                    stage_force_code  = 2'sb01; // D_k = +1
                    stage_branch_sel  = 1'b0;   // W+ branch
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        stage_update_trig[curr_stage_idx] = 1'b1; // Trigger W+ update
                    end
                end

                ST_NEG_D0: begin
                    analog_test_sel   = 2'b10; // -Vref/4 test voltage
                    stage_force_code  = 2'sb00; // D_k = 0
                end

                ST_NEG_DN1: begin
                    analog_test_sel   = 2'b10; // -Vref/4 test voltage
                    stage_force_code  = 2'sb11; // D_k = -1 (-1 in 2's complement)
                    stage_branch_sel  = 1'b1;   // W- branch
                    if (lat_cnt == PIPE_LATENCY - 1) begin
                        stage_update_trig[curr_stage_idx] = 1'b1; // Trigger W- update
                    end
                end
            endcase
        end
    end

endmodule
