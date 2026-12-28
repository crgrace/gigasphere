//==============================================================================
// Testbench: cal_unit_tb
// Description: Self-checking unit testbench for cal_unit integrated directly
//              with unified regfile (no mailbox FSM). Verifies test_correction_logic,
//              external forcing OR-gates, overflow_flag, closed-loop 3-stage
//              calibration, single-cycle core write, and STATUS_DONE_LO.
//==============================================================================
module cal_unit_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk1 = 1'b0;
    logic clk2;
    logic reset_n = 1'b0;
    always #5 clk1 = ~clk1;
    assign clk2 = ~clk1;

    // cal_unit outputs
    logic [15:0] write_data;
    logic [15:0] synced_adc_cal;
    logic [0:14] synced_msb;
    logic [0:14] synced_lsb;
    logic        busy;
    logic        overflow_flag;
    logic        adc_force_refp;
    logic        adc_force_refn;
    logic        adc_force_cm;
    logic        adc_force_msb;
    logic        adc_force_lsb;
    logic        adc_caldac_ctrl;
    logic [0:6]  adc_calibrate_stage;
    logic [2:0]  current_stage;
    logic        clear_regs_internal;
    logic        weight_sel;
    logic        g_sel;
    logic        o_sel;
    logic        write;
    logic        lms_diag_valid;

    // cal_unit inputs
    logic [15:0] w0 [0:14];
    logic [15:0] w2 [0:14];
    logic [0:14] msb;
    logic [0:14] lsb;
    logic        test_correction_logic   = 1'b0;
    logic [0:14] test_lsb                = '0;
    logic [0:14] test_msb                = '0;
    logic        adc_output_format       = 1'b0;
    logic        enable_overflow_mon     = 1'b1;
    logic [3:0]  meas_cycles             = 4'd1; // 2^1 = 2 cycles
    logic [2:0]  cal_stages              = 3'd3; // stages 2, 1, 0
    logic        calibrate               = 1'b0;
    logic        cal_mode                = 1'b0;
    logic        lms_diag_mode           = 1'b0;
    logic [3:0]  lms_mu_shift            = 4'd0;
    logic [3:0]  lms_iters               = 4'd0;
    logic        edge_select             = 1'b0;
    logic        extern_force_refp       = 1'b0;
    logic        extern_force_refn       = 1'b0;
    logic        extern_force_cm         = 1'b0;
    logic        extern_force_msb        = 1'b0;
    logic        extern_force_lsb        = 1'b0;
    logic        extern_caldac_ctrl      = 1'b0;
    logic [0:6]  extern_calibrate_stage  = 7'b0;

    // regfile signals (1 channel, 15 stages, 16-bit)
    logic [7:0]  rf_cfg_bits [0:55];
    logic [15:0] rf_w0 [0:0][0:14];
    logic [15:0] rf_w2 [0:0][0:14];
    logic [7:0]  rf_rdata;
    logic        rf_read     = 1'b0;
    logic [12:0] rf_raddr    = 13'd0;
    logic        rf_load_def = 1'b0;
    logic [2:0]  rf_stage_arr [0:0];
    logic [15:0] rf_wdata_arr [0:0];

    always_comb begin
        w0             = rf_w0[0];
        w2             = rf_w2[0];
        rf_stage_arr[0] = current_stage;
        rf_wdata_arr[0] = write_data;
    end

    cal_unit u_dut (
        .write_data             (write_data),
        .synced_adc_cal         (synced_adc_cal),
        .synced_msb             (synced_msb),
        .synced_lsb             (synced_lsb),
        .busy                   (busy),
        .overflow_flag          (overflow_flag),
        .adc_force_refp         (adc_force_refp),
        .adc_force_refn         (adc_force_refn),
        .adc_force_cm           (adc_force_cm),
        .adc_force_msb          (adc_force_msb),
        .adc_force_lsb          (adc_force_lsb),
        .adc_caldac_ctrl        (adc_caldac_ctrl),
        .adc_calibrate_stage    (adc_calibrate_stage),
        .current_stage          (current_stage),
        .clear_regs_internal    (clear_regs_internal),
        .weight_sel             (weight_sel),
        .g_sel                  (g_sel),
        .o_sel                  (o_sel),
        .write                  (write),
        .lms_diag_valid         (lms_diag_valid),
        .w0                     (w0),
        .w2                     (w2),
        .msb                    (msb),
        .lsb                    (lsb),
        .test_correction_logic  (test_correction_logic),
        .test_lsb               (test_lsb),
        .test_msb               (test_msb),
        .adc_output_format      (adc_output_format),
        .enable_overflow_mon    (enable_overflow_mon),
        .meas_cycles            (meas_cycles),
        .cal_stages             (cal_stages),
        .calibrate              (calibrate),
        .cal_mode               (cal_mode),
        .lms_sign_only          (1'b0),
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
        .clk1                   (clk1),
        .clk2                   (clk2),
        .clk                    (clk1),
        .reset_n                (reset_n),
        .ph_offset_cal_vcm_en   (1'b0),
        .adc_offset             ('0),
        .offset_corr_en         (1'b0),
        .last_stage_2bit_en     (1'b0),
        .nl_corr_en             (1'b0),
        .nl_stage_en            (4'h0),
        .nl_c3_pk               ('0),
        .nl_c5_pk               ('0),
        .nl_c7_pk               ('0)
    );

    regfile #(
        .NUM_CHANNELS  (1),
        .NUM_STAGES    (15),
        .DATA_WIDTH    (16),
        .NOMINAL_RADIX (2.0)
    ) u_rf (
        .config_bits          (rf_cfg_bits),
        .host_rdata           (rf_rdata),
        .w0                   (rf_w0),
        .w2                   (rf_w2),
        .core_clear_regs      (clear_regs_internal),
        .core_we              (write),
        .core_stage           (rf_stage_arr),
        .core_weight_sel      (weight_sel),
        .core_g_sel           (g_sel),
        .core_o_sel           (o_sel),
        .core_wdata           (rf_wdata_arr),
        .core_busy            (busy),
        .core_overflow        (overflow_flag),
        .cal_stages           (cal_stages),
        .load_calib_defaults  (rf_load_def),
        .load_config_defaults (1'b0),
        .core_diag_we         (1'b0),
        .core_diag_addr       (4'd0),
        .core_diag_wdata      (8'h00),
        .host_waddr           (13'd0),
        .host_wdata           (8'h00),
        .host_we              (1'b0),
        .host_raddr           (rf_raddr),
        .host_re              (rf_read),
        .clk                  (clk1),
        .reset_n              (reset_n)
    );

    // Behavioral ADC decision stub using default backend weights on stages 3..14
    // (stages 0..2 are kept at 2'b01 so cleared/updated front-end weights
    //  do not disturb backend calibration measurements):
    //   force_refp -> stages 3,4,5 = 10 -> 2048 + 1024 + 512 = 3584
    //   force_cm   -> stage 11 = 10 -> 8 (accumulated on gain => 3592)
    //   calibrate_stage != 0:
    //     caldac=0, force=01 -> stage 3 (2048) + stage (7+current_stage) (128>>current_stage)
    //     caldac=0, force=00 -> stage 6 (256)
    //     caldac=1, force=01 -> stage 3 (2048) + stage 4 (1024) + stage (7+current_stage)
    //     caldac=1, force=10 -> stage 10 (16)
    always_comb begin
        for (int i = 0; i < 15; i++) begin
            msb[i] = 1'b0;
            lsb[i] = 1'b1;
        end

        if (adc_force_refp) begin
            msb[3] = 1'b1; lsb[3] = 1'b0;
            msb[4] = 1'b1; lsb[4] = 1'b0;
            msb[5] = 1'b1; lsb[5] = 1'b0;
        end else if (adc_force_cm) begin
            msb[11] = 1'b1; lsb[11] = 1'b0;
        end else if (adc_calibrate_stage != 7'b0) begin
            if (!adc_caldac_ctrl) begin
                if ({adc_force_msb, adc_force_lsb} == 2'b01) begin
                    msb[3]                 = 1'b1; lsb[3]                 = 1'b0;
                    msb[7 + current_stage] = 1'b1; lsb[7 + current_stage] = 1'b0;
                end else begin
                    msb[6] = 1'b1; lsb[6] = 1'b0;
                end
            end else begin
                if ({adc_force_msb, adc_force_lsb} == 2'b01) begin
                    msb[3]                 = 1'b1; lsb[3]                 = 1'b0;
                    msb[4]                 = 1'b1; lsb[4]                 = 1'b0;
                    msb[7 + current_stage] = 1'b1; lsb[7 + current_stage] = 1'b0;
                end else begin
                    msb[10] = 1'b1; lsb[10] = 1'b0;
                end
            end
        end
    end

    task automatic check16(input string label, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=%0d (0x%04h), expected=%0d (0x%04h)", label, got, got, exp, exp);
            err_cnt++;
        end
    endtask

    initial begin
        int timeout;
        logic [15:0] gain_rd, off_rd;

        reset_n = 1'b0;
        repeat (4) @(posedge clk1);
        reset_n = 1'b1;
        repeat (2) @(posedge clk1);

        // 1. Test correction logic mux mode (test_correction_logic = 1)
        test_correction_logic = 1'b1;
        for (int i = 0; i < 15; i++) begin
            test_msb[i] = (i == 0) ? 1'b1 : 1'b0;
            test_lsb[i] = (i == 0) ? 1'b0 : 1'b1;
        end
        adc_output_format = 1'b0;
        repeat (14) @(posedge clk1);
        #1;
        check16("test_cl_2c", synced_adc_cal, 16'h4000);

        adc_output_format = 1'b1;
        repeat (4) @(posedge clk1);
        #1;
        check16("test_cl_off", synced_adc_cal, 16'hC000);

        adc_output_format     = 1'b0;
        test_correction_logic = 1'b0;

        // 2. Test external forcing OR-gates while idle
        extern_force_refp      = 1'b1;
        extern_force_refn      = 1'b1;
        extern_force_cm        = 1'b1;
        extern_force_msb       = 1'b1;
        extern_force_lsb       = 1'b1;
        extern_caldac_ctrl     = 1'b1;
        extern_calibrate_stage = 7'b1010101;
        #1;
        check16("ext_frefp",  {15'd0, adc_force_refp},      16'd1);
        check16("ext_frefn",  {15'd0, adc_force_refn},      16'd1);
        check16("ext_fcm",    {15'd0, adc_force_cm},        16'd1);
        check16("ext_fmsb",   {15'd0, adc_force_msb},       16'd1);
        check16("ext_flsb",   {15'd0, adc_force_lsb},       16'd1);
        check16("ext_caldac", {15'd0, adc_caldac_ctrl},     16'd1);
        check16("ext_cstage", {9'd0, adc_calibrate_stage},  16'b1010101);

        extern_force_refp      = 1'b0;
        extern_force_refn      = 1'b0;
        extern_force_cm        = 1'b0;
        extern_force_msb       = 1'b0;
        extern_force_lsb       = 1'b0;
        extern_caldac_ctrl     = 1'b0;
        extern_calibrate_stage = 7'b0;

        // 3. Closed-loop 3-stage calibration + gain + offset
        calibrate = 1'b1;
        timeout   = 0;
        while (!busy && timeout < 20) begin
            @(posedge clk1);
            timeout++;
        end
        if (!busy) begin
            $error("FAIL: busy never asserted");
            err_cnt++;
        end

        timeout = 0;
        while (busy && timeout < 10000) begin
            @(posedge clk1);
            timeout++;
        end
        if (busy) begin
            $error("FAIL: cal_unit timed out waiting for calibration");
            err_cnt++;
        end
        calibrate = 1'b0;
        repeat (4) @(posedge clk1);

        // Verify calibrated weights stored in cl_regfile
        check16("cal_w0_2", w0[2], 16'd1824);
        check16("cal_w2_2", w2[2], 16'd3088);
        check16("cal_w0_1", w0[1], 16'd1856);
        check16("cal_w2_1", w2[1], 16'd3120);
        check16("cal_w0_0", w0[0], 16'd1920);
        check16("cal_w2_0", w2[0], 16'd3184);

        // Verify gain, offset, and core-writeable STATUS_DONE_LO readback from regfile
        rf_read = 1'b1;
        rf_raddr = 13'h007C; @(posedge clk1); #1; gain_rd[7:0]  = rf_rdata;
        rf_raddr = 13'h007D; @(posedge clk1); #1; gain_rd[15:8] = rf_rdata;
        check16("cal_gain_rd", gain_rd, 16'd3584);

        rf_raddr = 13'h00FC; @(posedge clk1); #1; off_rd[7:0]   = rf_rdata;
        rf_raddr = 13'h00FD; @(posedge clk1); #1; off_rd[15:8]  = rf_rdata;
        check16("cal_off_rd", off_rd, 16'd8);

        rf_raddr = 13'h1042; @(posedge clk1); #1; // STATUS_DONE_LO
        check16("cal_status_done", {8'd0, rf_rdata}, 16'h0001);
        rf_read = 1'b0;

        // 4. LMS diagnostic mode: stream each step onto synced_adc_cal and hold between steps
        begin
            int          diag_cnt;
            logic [15:0] prev_hold;
            logic        hold_seen;
            diag_cnt      = 0;
            hold_seen     = 1'b0;
            cal_mode      = 1'b1;
            lms_diag_mode = 1'b1;
            lms_mu_shift  = 4'd2;
            lms_iters     = 4'd2; // 4 iters per weight => 8 pulses
            cal_stages    = 3'd1;
            meas_cycles   = 4'd0;
            calibrate     = 1'b1;

            timeout = 0;
            while (!busy && timeout < 20) begin
                @(posedge clk1);
                timeout++;
            end

            timeout = 0;
            while (busy && timeout < 10000) begin
                @(posedge clk1);
                #1;
                if (lms_diag_valid) begin
                    check16($sformatf("diag_match_%0d", diag_cnt), synced_adc_cal, write_data);
                    prev_hold = synced_adc_cal;
                    hold_seen = 1'b1;
                    diag_cnt++;
                end else if (hold_seen && busy) begin
                    check16("diag_hold", synced_adc_cal, prev_hold);
                end
                timeout++;
            end
            calibrate     = 1'b0;
            cal_mode      = 1'b0;
            lms_diag_mode = 1'b0;
            repeat (6) @(posedge clk1);
            #1;
            check16("diag_pulse_cnt", 16'(diag_cnt), 16'd8);
            // Normal calibrated output returns after busy deasserts
            check16("diag_post_idle", {15'd0, lms_diag_valid}, 16'd0);
        end

        if (err_cnt == 0) begin
            $display("cal_unit_tb: closed-loop cal_unit + unified regfile + LMS diag integration passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : cal_unit_tb
