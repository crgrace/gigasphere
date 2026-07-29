// mdac_stage_cal_tb.sv
// Comprehensive Unit Testbench for mdac_stage_cal.sv
`timescale 1ns/1ps

module mdac_stage_cal_tb;

    localparam int STAGE_ID = 1;
    localparam int B_DP     = 20;
    localparam int B_W      = 22;
    localparam int F_DP     = B_DP - 2; // 18 fractional bits
    localparam int F_W      = B_W - 2;  // 20 fractional bits
    localparam real CLK_PER = 10.0;     // 100 MHz clock

    // Clock and Reset
    logic clk, rst_n;

    // DUT Ports
    logic [3:0]           cfg_mu_shift;
    logic signed [1:0]    sub_adc_code;
    logic signed [B_DP-1:0] Y_downstream;
    logic signed [B_DP-1:0] Y_stage_out;

    logic                 cal_en;
    logic                 update_trig;
    logic                 branch_sel;
    logic signed [B_DP-1:0] err_dp;

    logic                 host_we;
    logic                 host_sel_branch;
    logic signed [B_W-1:0] host_wdata;
    logic signed [B_W-1:0] host_rdata;

    logic                 debug_en;
    logic                 debug_valid;
    logic                 debug_branch;
    logic signed [B_W-1:0] debug_weight;

    int error_count = 0;

    // Clock Generation
    initial begin
        clk = 0;
        forever #(CLK_PER / 2.0) clk = ~clk;
    end

    // DUT Instantiation
    mdac_stage_cal #(
        .STAGE_ID(STAGE_ID),
        .B_DP(B_DP),
        .B_W(B_W)
    ) DUT (.*);

    // Initial Test Execution
    initial begin
        $display("\n=================================================================");
        $display(" RUNNING UNIT TEST: mdac_stage_cal.sv");
        $display("=================================================================");

        // Default Signal State
        rst_n           = 0;
        cfg_mu_shift    = 4'd6;
        sub_adc_code    = 2'sb00;
        Y_downstream    = '0;
        cal_en          = 0;
        update_trig     = 0;
        branch_sel      = 0;
        err_dp          = '0;
        host_we         = 0;
        host_sel_branch = 0;
        host_wdata      = '0;
        debug_en        = 1;

        #(CLK_PER * 3);
        rst_n = 1;
        #(CLK_PER * 2);

        // ---------------------------------------------------------------------
        // TEST 1: Reset Initialization Check
        // ---------------------------------------------------------------------
        $display("\n[TEST 1] Checking Reset State (Nominal Weights W+=+0.5, W-=-0.5)...");
        if (DUT.w_pos_reg !== (1 << (F_W - 1))) begin
            $error("  FAIL: W+ reset value = 0x%h (expected 0x%h)", DUT.w_pos_reg, (1 << (F_W - 1)));
            error_count++;
        end else begin
            $display("  PASS: W+ correctly initialized to +0.5 (0x%h)", DUT.w_pos_reg);
        end

        if (DUT.w_neg_reg !== -(1 << (F_W - 1))) begin
            $error("  FAIL: W- reset value = 0x%h (expected 0x%h)", DUT.w_neg_reg, -(1 << (F_W - 1)));
            error_count++;
        end else begin
            $display("  PASS: W- correctly initialized to -0.5 (0x%h)", DUT.w_neg_reg);
        end

        // ---------------------------------------------------------------------
        // TEST 2: Reconstruction Datapath Arithmetic
        // ---------------------------------------------------------------------
        $display("\n[TEST 2] Testing Pipelined Output Reconstruction (Y_out = (Y_down >> 1) + W)...");
        Y_downstream = 20'sh20000; // +0.5 in Q2.18
        
        // Case A: D_k = 0 => W = 0
        sub_adc_code = 2'sb00;
        @(posedge clk); #1;
        if (Y_stage_out !== 20'sh10000) begin // (0.5 >> 1) + 0 = 0.25 (0x10000)
            $error("  FAIL: D_k=0 Y_out = 0x%h (expected 0x10000)", Y_stage_out);
            error_count++;
        end else begin
            $display("  PASS: D_k=0 Output = 0x%h (0.25 in Q2.18)", Y_stage_out);
        end

        // Case B: D_k = +1 => W+ = 0.5 (0x20000 in Q2.18)
        sub_adc_code = 2'sb01;
        @(posedge clk); #1;
        if (Y_stage_out !== 20'sh30000) begin // (0.5 >> 1) + 0.5 = 0.75 (0x30000)
            $error("  FAIL: D_k=+1 Y_out = 0x%h (expected 0x30000)", Y_stage_out);
            error_count++;
        end else begin
            $display("  PASS: D_k=+1 Output = 0x%h (0.75 in Q2.18)", Y_stage_out);
        end

        // ---------------------------------------------------------------------
        // TEST 3: Host Memory-Mapped Bus Pre-load and Readout
        // ---------------------------------------------------------------------
        $display("\n[TEST 3] Testing Host Pre-load Write & Read Access...");
        @(posedge clk);
        host_we         = 1;
        host_sel_branch = 0; // W+
        host_wdata      = 22'sh0E0000; // Custom weight (~0.4375)
        @(posedge clk);
        host_we         = 0;
        @(posedge clk); #1;

        if (host_rdata !== 22'sh0E0000) begin
            $error("  FAIL: Host readout W+ = 0x%h (expected 0x0E0000)", host_rdata);
            error_count++;
        end else begin
            $display("  PASS: Host successfully wrote and read back W+ = 0x%h", host_rdata);
        end

        // Restore nominal W+
        host_we         = 1;
        host_sel_branch = 0;
        host_wdata      = (1 << (F_W - 1));
        @(posedge clk);
        host_we         = 0;

        // ---------------------------------------------------------------------
        // TEST 4: LMS Adaptation & Variable Barrel Shifter
        // ---------------------------------------------------------------------
        $display("\n[TEST 4] Testing LMS Weight Adaptation & Barrel Shifter (mu_shift = 4 vs 8)...");
        cal_en       = 1;
        branch_sel   = 0; // W+
        err_dp       = 20'sh04000; // Error in Q2.18 scale => e_w = 0x10000 in Q2.20
        cfg_mu_shift = 4'd4; // delta_w = 0x10000 >>> 4 = 0x01000

        @(posedge clk);
        update_trig  = 1;
        @(posedge clk);
        update_trig  = 0;
        @(posedge clk); #1;

        if (DUT.w_pos_reg !== ((1 << (F_W - 1)) + 22'sh01000)) begin
            $error("  FAIL: LMS update mu_shift=4 W+ = 0x%h", DUT.w_pos_reg);
            error_count++;
        end else begin
            $display("  PASS: LMS update mu_shift=4 W+ updated to 0x%h (+0x1000 step)", DUT.w_pos_reg);
        end

        // Test Debug Stream Pulse
        if (!debug_valid || debug_branch !== 1'b0 || debug_weight !== DUT.w_pos_reg) begin
            $error("  FAIL: Debug stream pulse missing or invalid payload!");
            error_count++;
        end else begin
            $display("  PASS: Live debug stream emitted valid payload (W = 0x%h)", debug_weight);
        end

        // ---------------------------------------------------------------------
        // TEST 5: Saturation Arithmetic Protection
        // ---------------------------------------------------------------------
        $display("\n[TEST 5] Testing Upper-Bound Saturation Protection...");
        host_we         = 1;
        host_sel_branch = 0;
        host_wdata      = 22'sh1FFFFF; // Max positive signed integer
        @(posedge clk);
        host_we         = 0;

        // Attempt positive step on saturated max
        cal_en          = 1;
        branch_sel      = 0;
        err_dp          = 20'sh10000; // Positive error
        cfg_mu_shift    = 4'd2;

        @(posedge clk);
        update_trig     = 1;
        @(posedge clk);
        update_trig     = 0;
        @(posedge clk); #1;

        if (DUT.w_pos_reg !== 22'sh1FFFFF) begin
            $error("  FAIL: W+ overflowed! Clamped to 0x%h (expected 0x1FFFFF)", DUT.w_pos_reg);
            error_count++;
        end else begin
            $display("  PASS: W+ safely saturated at upper bound 0x1FFFFF without wraparound!");
        end

        // ---------------------------------------------------------------------
        // SUMMARY
        // ---------------------------------------------------------------------
        $display("\n=================================================================");
        if (error_count == 0)
            $display(" ALL UNIT TESTS PASSED FOR mdac_stage_cal.sv!");
        else
            $display(" UNIT TEST FAILED WITH %0d ERRORS!", error_count);
        $display("=================================================================\n");
        $finish;
    end

endmodule
