//==============================================================================
// Testbench: cal_support_tb
// Description: Self-checking unit testbench for overflow_monitor,
//              decision_sync, and data_capture.
//==============================================================================
module cal_support_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // DUT 1: overflow_monitor
    //--------------------------------------------------------------------------
    logic [15:0] ov_out;
    logic        ov_flag;
    logic [15:0] cl_out   = 16'h0000;
    logic [15:0] high_pin = 16'h7FFF;
    logic [15:0] low_pin  = 16'h8000;
    logic        s0_msb   = 1'b0;
    logic        s0_lsb   = 1'b1;
    logic        ov_en    = 1'b1;
    logic        ov_busy  = 1'b0;

    overflow_monitor u_ov (
        .processed_adc_out    (ov_out),
        .overflow_flag        (ov_flag),
        .correction_logic_out (cl_out),
        .high_pin             (high_pin),
        .low_pin              (low_pin),
        .msb_first_stage      (s0_msb),
        .lsb_first_stage      (s0_lsb),
        .enable_overflow_mon  (ov_en),
        .busy                 (ov_busy),
        .clk2                 (clk),
        .reset_n              (reset_n)
    );

    //--------------------------------------------------------------------------
    // DUT 2: decision_sync
    //--------------------------------------------------------------------------
    logic ds_smsb, ds_slsb;
    logic ds_umsb = 1'b0;
    logic ds_ulsb = 1'b0;
    logic ds_esel = 1'b0;

    decision_sync u_ds (
        .synced_msb   (ds_smsb),
        .synced_lsb   (ds_slsb),
        .unsynced_msb (ds_umsb),
        .unsynced_lsb (ds_ulsb),
        .edge_select  (ds_esel),
        .clk          (clk)
    );

    //--------------------------------------------------------------------------
    // DUT 3: data_capture
    //--------------------------------------------------------------------------
    logic [0:14] dc_smsb, dc_slsb;
    logic [15:0] dc_scal;
    logic [0:14] dc_msb  = '0;
    logic [0:14] dc_lsb  = '0;
    logic [15:0] dc_cal  = 16'h0000;
    logic        dc_esel = 1'b0;

    data_capture u_dc (
        .synced_msb     (dc_smsb),
        .synced_lsb     (dc_slsb),
        .synced_adc_cal (dc_scal),
        .msb            (dc_msb),
        .lsb            (dc_lsb),
        .adc_cal        (dc_cal),
        .edge_select    (dc_esel),
        .clk            (clk)
    );

    task automatic check(input string label, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%04h, expected=0x%04h", label, got, exp);
            err_cnt++;
        end
    endtask

    initial begin
        reset_n = 1'b0;
        repeat (2) @(posedge clk);
        reset_n = 1'b1;

        // 1. overflow_monitor: 8-cycle shift delay + pinning rules
        s0_msb = 1'b0; s0_lsb = 1'b0;
        repeat (8) @(posedge clk);
        #1;
        cl_out = 16'h0123; #1; check("ov_underflow_pin",  ov_out, low_pin);
                               check("ov_underflow_flag", {15'd0, ov_flag}, 16'd1);
        cl_out = 16'h9ABC; #1; check("ov_valid_neg",      ov_out, 16'h9ABC);
                               check("ov_valid_neg_flag", {15'd0, ov_flag}, 16'd0);
        cl_out = 16'h0123; ov_busy = 1'b1; #1; check("ov_busy_bypass", ov_out, 16'h0123);
                               check("ov_busy_flag", {15'd0, ov_flag}, 16'd0);
        ov_busy = 1'b0;
        ov_en   = 1'b0;    #1; check("ov_en_bypass",   ov_out, 16'h0123);
                               check("ov_en_flag", {15'd0, ov_flag}, 16'd0);
        ov_en   = 1'b1;

        s0_msb = 1'b1; s0_lsb = 1'b0;
        repeat (8) @(posedge clk);
        #1;
        cl_out = 16'hF000; #1; check("ov_overflow_pin",  ov_out, high_pin);
                               check("ov_overflow_flag", {15'd0, ov_flag}, 16'd1);
        cl_out = 16'h4321; #1; check("ov_valid_pos",     ov_out, 16'h4321);
                               check("ov_valid_pos_flag", {15'd0, ov_flag}, 16'd0);

        s0_msb = 1'b0; s0_lsb = 1'b1;
        repeat (8) @(posedge clk);
        #1;
        cl_out = 16'hF000; #1; check("ov_center_pass", ov_out, 16'hF000);

        // 2. decision_sync: edge_select=0 (negedge->posedge) vs edge_select=1
        ds_esel = 1'b0;
        @(posedge clk);
        #1; ds_umsb = 1'b1; ds_ulsb = 1'b0;
        @(negedge clk);
        #1; ds_umsb = 1'b0; ds_ulsb = 1'b1;
        @(posedge clk);
        #1;
        check("ds_esel0", {14'd0, ds_smsb, ds_slsb}, 16'b10);

        ds_esel = 1'b1;
        @(posedge clk);
        #1;
        check("ds_esel1", {14'd0, ds_smsb, ds_slsb}, 16'b01);

        // 3. data_capture: steady capture of all 15 stages + adc_cal
        dc_esel = 1'b0;
        dc_msb  = 15'b101_0101_0101_0101;
        dc_lsb  = 15'b010_1010_1010_1010;
        dc_cal  = 16'hBEEF;
        repeat (3) @(posedge clk);
        #1;
        check("dc_esel0_msb", {1'b0, dc_smsb}, {1'b0, dc_msb});
        check("dc_esel0_lsb", {1'b0, dc_slsb}, {1'b0, dc_lsb});
        check("dc_esel0_cal", dc_scal,         16'hBEEF);

        dc_esel = 1'b1;
        dc_msb  = 15'b111_0000_1111_0000;
        dc_lsb  = 15'b000_1111_0000_1111;
        dc_cal  = 16'hCAFE;
        repeat (3) @(posedge clk);
        #1;
        check("dc_esel1_msb", {1'b0, dc_smsb}, {1'b0, dc_msb});
        check("dc_esel1_lsb", {1'b0, dc_slsb}, {1'b0, dc_lsb});
        check("dc_esel1_cal", dc_scal,         16'hCAFE);

        if (err_cnt == 0) begin
            $display("cal_support_tb: overflow_monitor, decision_sync, data_capture passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : cal_support_tb
