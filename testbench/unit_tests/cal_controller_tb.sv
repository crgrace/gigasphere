// cal_controller_tb.sv
// Comprehensive Unit Testbench for cal_controller.sv
`timescale 1ns/1ps

module cal_controller_tb;

    localparam int NUM_STAGES        = 16;
    localparam int NUM_CAL_STAGES    = 5;
    localparam int B_DP              = 20;
    localparam int B_W               = 22;
    localparam int PIPE_LATENCY      = 4;   // Shortened for fast unit testing
    localparam int CAL_CYCLES_COARSE = 2;   // 2 coarse cycles
    localparam int CAL_CYCLES_FINE   = 3;   // 3 fine cycles
    localparam real CLK_PER          = 10.0;

    logic clk, rst_n;

    // DUT Ports
    logic                      cal_start;
    logic                      cal_busy;
    logic                      cal_done;

    logic                      gear_shift_en;
    logic [3:0]                cfg_mu_coarse;
    logic [3:0]                cfg_mu_fine;

    logic signed [B_DP-1:0]    Y_recon_top;

    logic [1:0]                analog_test_sel;
    logic [NUM_STAGES-1:0]     stage_force_en;
    logic signed [1:0]         stage_force_code;
    logic [NUM_STAGES-1:0]     stage_cal_en;
    logic [NUM_STAGES-1:0]     stage_update_trig;
    logic                      stage_branch_sel;
    logic signed [B_DP-1:0]    stage_err_dp;
    logic [3:0]                stage_mu_shift;

    int error_count = 0;

    // Clock Generation
    initial begin
        clk = 0;
        forever #(CLK_PER / 2.0) clk = ~clk;
    end

    // DUT Instantiation
    cal_controller #(
        .NUM_STAGES(NUM_STAGES),
        .NUM_CAL_STAGES(NUM_CAL_STAGES),
        .B_DP(B_DP),
        .B_W(B_W),
        .PIPE_LATENCY(PIPE_LATENCY),
        .CAL_CYCLES_COARSE(CAL_CYCLES_COARSE),
        .CAL_CYCLES_FINE(CAL_CYCLES_FINE)
    ) DUT (.*);

    // Mock Analog/Pipeline Response Generator for Y_recon_top
    always_comb begin
        case (analog_test_sel)
            2'b01:   Y_recon_top = (stage_force_code == 2'sb00) ? 20'sh10000 : 20'sh0E000; // Test +Vref/4
            2'b10:   Y_recon_top = (stage_force_code == 2'sb00) ? -20'sh10000 : -20'sh0E000; // Test -Vref/4
            default: Y_recon_top = 20'sh00000;
        endcase
    end

    // Initial Test Execution
    initial begin
        $display("\n=================================================================");
        $display(" RUNNING UNIT TEST: cal_controller.sv");
        $display("=================================================================");

        // Default Signal State
        rst_n         = 0;
        cal_start     = 0;
        gear_shift_en = 1;
        cfg_mu_coarse = 4'd4; // mu = 1/16
        cfg_mu_fine   = 4'd8; // mu = 1/256

        #(CLK_PER * 3);
        rst_n = 1;
        #(CLK_PER * 2);

        // ---------------------------------------------------------------------
        // TEST 1: Reset State Verification
        // ---------------------------------------------------------------------
        $display("\n[TEST 1] Verifying Idle Reset State...");
        if (cal_busy !== 1'b0 || cal_done !== 1'b0 || analog_test_sel !== 2'b00) begin
            $error("  FAIL: Controller did not initialize to IDLE!");
            error_count++;
        end else begin
            $display("  PASS: Controller cleanly initialized to IDLE (cal_busy = 0).");
        end

        // ---------------------------------------------------------------------
        // TEST 2: Rising Edge Trigger Launch
        // ---------------------------------------------------------------------
        $display("\n[TEST 2] Launching FSM via 0->1 Rising Edge on cal_start...");
        @(posedge clk);
        cal_start = 1'b1;
        @(posedge clk); #1;

        if (!cal_busy) begin
            $error("  FAIL: Controller failed to set cal_busy on rising edge!");
            error_count++;
        end else begin
            $display("  PASS: FSM launched successfully (cal_busy = 1).");
        end

        // ---------------------------------------------------------------------
        // TEST 3: Back-to-Front Stage Sequence & Gear-Shifting
        // ---------------------------------------------------------------------
        $display("\n[TEST 3] Monitoring Back-to-Front Stage Sequence & Gear-Shifting...");
        
        // Check initial active stage (should be Stage M-1 = Stage 4)
        if (DUT.curr_stage_idx !== (NUM_CAL_STAGES - 1)) begin
            $error("  FAIL: Initial calibrated stage = %0d (expected %0d)", DUT.curr_stage_idx, NUM_CAL_STAGES - 1);
            error_count++;
        end else begin
            $display("  PASS: Calibration started at highest stage index %0d.", DUT.curr_stage_idx);
        end

        // Check Coarse Phase Step Size
        if (stage_mu_shift !== cfg_mu_coarse) begin
            $error("  FAIL: Coarse stage_mu_shift = %0d (expected %0d)", stage_mu_shift, cfg_mu_coarse);
            error_count++;
        end else begin
            $display("  PASS: Coarse step size shift correctly selected (mu_shift = %0d).", stage_mu_shift);
        end

        // ---------------------------------------------------------------------
        // TEST 4: Pipeline Latency & Update Trigger Verification
        // ---------------------------------------------------------------------
        $display("\n[TEST 4] Checking Pipeline Latency Delay (%0d Cycles) & Update Trigger...", PIPE_LATENCY);
        
        // Wait for update_trig pulse during Stage 4 W+ update
        wait (stage_update_trig[NUM_CAL_STAGES-1] == 1'b1);
        $display("  PASS: Detected stage_update_trig pulse for Stage %0d!", NUM_CAL_STAGES-1);

        // Verify Local Error Scaling (e_local = raw_diff << k)
        // Y_0 = 0x10000, Y_1 = 0x0E000 => raw_diff = 0x02000
        // Stage 4 => e_dp = 0x02000 <<< 4 = 0x20000
        if (stage_err_dp !== (20'sh02000 <<< (NUM_CAL_STAGES - 1))) begin
            $error("  FAIL: Stage 4 error scaling = 0x%h (expected 0x%h)", stage_err_dp, (20'sh02000 <<< (NUM_CAL_STAGES - 1)));
            error_count++;
        end else begin
            $display("  PASS: Stage 4 error correctly scaled with left-shift by %0d (e_dp = 0x%h)", 
                NUM_CAL_STAGES-1, stage_err_dp);
        end

        // ---------------------------------------------------------------------
        // TEST 5: Gear Shift Transition to Fine Phase
        // ---------------------------------------------------------------------
        $display("\n[TEST 5] Monitoring Transition from Coarse to Fine Phase...");
        wait (DUT.cycle_cnt >= CAL_CYCLES_COARSE);
        @(posedge clk); #1;

        if (stage_mu_shift !== cfg_mu_fine) begin
            $error("  FAIL: Fine stage_mu_shift = %0d (expected %0d)", stage_mu_shift, cfg_mu_fine);
            error_count++;
        end else begin
            $display("  PASS: Gear-shifting correctly switched to fine step size shift (mu_shift = %0d).", stage_mu_shift);
        end

        // ---------------------------------------------------------------------
        // TEST 6: Calibration Completion & Edge Re-launch Requirement
        // ---------------------------------------------------------------------
        $display("\n[TEST 6] Waiting for Full Calibration Completion Pulse (cal_done)...");
        wait (cal_done == 1'b1);
        $display("  PASS: cal_done pulsed high!");

        @(posedge clk); #1;
        if (cal_busy) begin
            $error("  FAIL: FSM remained busy after completion!");
            error_count++;
        end else begin
            $display("  PASS: FSM returned cleanly to IDLE (cal_busy = 0).");
        end

        // Verify constant cal_start = 1 does NOT re-launch
        #(CLK_PER * 5);
        if (cal_busy) begin
            $error("  FAIL: Constant high cal_start improperly re-triggered FSM!");
            error_count++;
        end else begin
            $display("  PASS: Constant high cal_start level correctly ignored.");
        end

        // Re-launch via 0 -> 1 toggle
        cal_start = 1'b0;
        #(CLK_PER * 2);
        cal_start = 1'b1;
        @(posedge clk); #1;

        if (!cal_busy) begin
            $error("  FAIL: Toggle 0->1 on cal_start failed to re-launch calibration!");
            error_count++;
        end else begin
            $display("  PASS: Toggling cal_start 0->1 successfully re-launched calibration!");
        end

        // ---------------------------------------------------------------------
        // SUMMARY
        // ---------------------------------------------------------------------
        $display("\n=================================================================");
        if (error_count == 0)
            $display(" ALL UNIT TESTS PASSED FOR cal_controller.sv!");
        else
            $display(" UNIT TEST FAILED WITH %0d ERRORS!", error_count);
        $display("=================================================================\n");
        $finish;
    end

endmodule
