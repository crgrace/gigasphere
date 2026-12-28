//==============================================================================
// Testbench: gigasphere_dual_nl_tb
// Description: Integration & compile-time separability testbench verifying:
//                1. Dual-mode top (ENABLE_NL_MODE0_PWL=1, ENABLE_NL_MODE1_SD=1):
//                   - Bypass (CAL_5[5]=0)
//                   - Mode 1 (CAL_5[5]=1, CAL_5[4]=1) Sigma-Delta LUT path
//                   - Mode 0 (CAL_5[5]=1, CAL_5[4]=0) PWL OTA path
//                   - Clean runtime mode switching with zero cross-mode interference
//                2. Compile-time separability:
//                   - Mode-1-only instance (ENABLE_NL_MODE0_PWL=0, ENABLE_NL_MODE1_SD=1)
//                   - Mode-0-only instance (ENABLE_NL_MODE0_PWL=1, ENABLE_NL_MODE1_SD=0)
//==============================================================================
module gigasphere_dual_nl_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #10 clk = ~clk;

    //--------------------------------------------------------------------------
    // 1. Standalone Dual-Mode Wrapper Verification (16-ch)
    //--------------------------------------------------------------------------
    logic signed [23:0] d_lin   [0:NUM_CHANNELS-1];
    logic signed [23:0] fs_half [0:NUM_CHANNELS-1];
    logic signed [23:0] j_qtr   [0:NUM_CHANNELS-1];
    logic signed [23:0] j_zero  [0:NUM_CHANNELS-1];

    logic signed [23:0] dual_out [0:NUM_CHANNELS-1];
    logic signed [23:0] m1o_out  [0:NUM_CHANNELS-1];
    logic signed [23:0] m0o_out  [0:NUM_CHANNELS-1];

    logic dual_busy, dual_done, dual_sat, dual_sd_bit, dual_sd_act;
    logic m1o_busy,  m1o_done,  m1o_sat,  m1o_sd_bit,  m1o_sd_act;
    logic m0o_busy,  m0o_done,  m0o_sat,  m0o_sd_bit,  m0o_sd_act;

    logic nl_cal_en    = 1'b0;
    logic nl_cal_mode  = 1'b0;
    logic nl_cal_start = 1'b0;

    // Dual-mode instance (BOTH enabled)
    nl_cal_mux_top #(
        .NUM_CHANNELS        (NUM_CHANNELS),
        .DATA_WIDTH          (24),
        .ENABLE_NL_MODE0_PWL (1'b1),
        .ENABLE_NL_MODE1_SD  (1'b1)
    ) u_dual (
        .nl_adc_out      (dual_out),
        .nl_busy         (dual_busy),
        .nl_done         (dual_done),
        .nl_sat_warn     (dual_sat),
        .sd_dac_bit      (dual_sd_bit),
        .sd_cal_active   (dual_sd_act),
        .nl_cal_en       (nl_cal_en),
        .nl_cal_mode     (nl_cal_mode),
        .nl_cal_start    (nl_cal_start),
        .nl_cal_stages   (4'd4),
        .ch_mask         (16'h0001),
        .sd_n_steps_log2 (4'd7),   // 128 steps for fast regression
        .sd_n_settle     (16'd4),
        .sd_avg_log2     (4'd0),
        .d_lin           (d_lin),
        .fs_half         (fs_half),
        .j_qtr           (j_qtr),
        .j_zero          (j_zero),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    // Separability instance A: Mode 1 ONLY (Mode 0 stripped at compile time)
    nl_cal_mux_top #(
        .NUM_CHANNELS        (NUM_CHANNELS),
        .DATA_WIDTH          (24),
        .ENABLE_NL_MODE0_PWL (1'b0),
        .ENABLE_NL_MODE1_SD  (1'b1)
    ) u_mode1_only (
        .nl_adc_out      (m1o_out),
        .nl_busy         (m1o_busy),
        .nl_done         (m1o_done),
        .nl_sat_warn     (m1o_sat),
        .sd_dac_bit      (m1o_sd_bit),
        .sd_cal_active   (m1o_sd_act),
        .nl_cal_en       (nl_cal_en),
        .nl_cal_mode     (nl_cal_mode),
        .nl_cal_start    (nl_cal_start),
        .nl_cal_stages   (4'd4),
        .ch_mask         (16'h0001),
        .sd_n_steps_log2 (4'd7),
        .sd_n_settle     (16'd4),
        .sd_avg_log2     (4'd0),
        .d_lin           (d_lin),
        .fs_half         (fs_half),
        .j_qtr           (j_qtr),
        .j_zero          (j_zero),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    // Separability instance B: Mode 0 ONLY (Mode 1 stripped at compile time)
    nl_cal_mux_top #(
        .NUM_CHANNELS        (NUM_CHANNELS),
        .DATA_WIDTH          (24),
        .ENABLE_NL_MODE0_PWL (1'b1),
        .ENABLE_NL_MODE1_SD  (1'b0)
    ) u_mode0_only (
        .nl_adc_out      (m0o_out),
        .nl_busy         (m0o_busy),
        .nl_done         (m0o_done),
        .nl_sat_warn     (m0o_sat),
        .sd_dac_bit      (m0o_sd_bit),
        .sd_cal_active   (m0o_sd_act),
        .nl_cal_en       (nl_cal_en),
        .nl_cal_mode     (nl_cal_mode),
        .nl_cal_start    (nl_cal_start),
        .nl_cal_stages   (4'd4),
        .ch_mask         (16'h0001),
        .sd_n_steps_log2 (4'd7),
        .sd_n_settle     (16'd4),
        .sd_avg_log2     (4'd0),
        .d_lin           (d_lin),
        .fs_half         (fs_half),
        .j_qtr           (j_qtr),
        .j_zero          (j_zero),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    // Drive distorted transfer curve during Mode 1 sweep on ch0
    real u_s, bow_s;
    always_comb begin
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            fs_half[c] = 24'sd4194304;
            j_qtr[c]   = 24'sd100000;
            j_zero[c]  = 24'sd98500; // rho = 0.015 (~983 in Q0.16)
            d_lin[c]   = 24'sd0;
        end
        if (u_dual.gen_mode1.u_mode1.sd_cal_active) begin
            u_s      = real'($signed(u_dual.gen_mode1.u_mode1.sd_code_out)) / 131072.0;
            bow_s    = 2.0 * (u_s * u_s * u_s - u_s);
            d_lin[0] = 24'(int'(u_s * 4194304.0 - bow_s * 512.0));
        end
    end

    //--------------------------------------------------------------------------
    // 2. Full Top-Level SPI Integration Check (gigasphere_dig_top)
    //--------------------------------------------------------------------------
    logic [23:0]               top_adc_out [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     top_smsb    [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     top_slsb    [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   top_diag_v, top_busy;
    logic                      top_sd_bit, top_sd_act, top_nl_busy, top_nl_done, top_nl_sat;
    logic [NUM_CHANNELS-1:0]   top_frefp, top_frefn, top_fcm, top_fmsb, top_flsb, top_cdac;
    logic [0:NUM_CAL_STAGES-1] top_cstage  [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     top_msb     [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     top_lsb     [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   top_clk1, top_clk2;
    logic                      piso, sclk = 1'b0, cs_n = 1'b1, posi = 1'b0;

    genvar g;
    generate
        for (g = 0; g < NUM_CHANNELS; g++) begin : gen_tie
            assign top_msb[g]  = '0;
            assign top_lsb[g]  = {NUM_STAGES{1'b1}};
            assign top_clk1[g] = clk;
            assign top_clk2[g] = ~clk;
        end
    endgenerate

    gigasphere_dig_top #(
        .ENABLE_NL_MODE0_PWL (1'b1),
        .ENABLE_NL_MODE1_SD  (1'b1)
    ) u_dig_top (
        .synced_adc_cal      (top_adc_out),
        .synced_msb          (top_smsb),
        .synced_lsb          (top_slsb),
        .lms_diag_valid      (top_diag_v),
        .busy                (top_busy),
        .sd_dac_bit          (top_sd_bit),
        .sd_cal_active       (top_sd_act),
        .nl_busy             (top_nl_busy),
        .nl_done             (top_nl_done),
        .nl_sat_warn         (top_nl_sat),
        .adc_force_refp      (top_frefp),
        .adc_force_refn      (top_frefn),
        .adc_force_cm        (top_fcm),
        .adc_force_msb       (top_fmsb),
        .adc_force_lsb       (top_flsb),
        .adc_caldac_ctrl     (top_cdac),
        .adc_calibrate_stage (top_cstage),
        .msb                 (top_msb),
        .lsb                 (top_lsb),
        .clk1                (top_clk1),
        .clk2                (top_clk2),
        .piso                (piso),
        .sclk                (sclk),
        .cs_n                (cs_n),
        .posi                (posi),
        .clk                 (clk),
        .reset_n             (reset_n)
    );

    task automatic spi_write(input logic [12:0] addr, input logic [7:0] data);
        logic [15:0] hdr;
        hdr  = {1'b1, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (2) @(posedge clk);
        for (int b = 15; b >= 0; b--) begin
            posi = hdr[b];
            repeat (2) @(posedge clk); sclk = 1'b1;
            repeat (2) @(posedge clk); sclk = 1'b0;
        end
        for (int b = 7; b >= 0; b--) begin
            posi = data[b];
            repeat (2) @(posedge clk); sclk = 1'b1;
            repeat (2) @(posedge clk); sclk = 1'b0;
        end
        repeat (2) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (2) @(posedge clk);
    endtask

    function automatic real abs_r(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    initial begin
        int  to;
        real x, bow, pre_inl, m1_inl, m0_delta_lsb;
        logic signed [23:0] ideal_c, test_in;

        reset_n = 1'b0;
        repeat (6) @(posedge clk);
        reset_n = 1'b1;
        repeat (4) @(posedge clk);

        // 1. Bypass check (nl_cal_en = 0)
        nl_cal_en = 1'b0;
        force d_lin[0] = 24'sd1234567;
        #1;
        if (dual_out[0] !== 24'sd1234567 || m1o_out[0] !== 24'sd1234567 || m0o_out[0] !== 24'sd1234567) begin
            $error("FAIL [bypass]: outputs do not match d_lin");
            err_cnt++;
        end
        release d_lin[0];

        // 2. Run Mode 1 calibration on both Dual-Mode and Mode-1-Only instances
        nl_cal_en    = 1'b1;
        nl_cal_mode  = 1'b1;
        @(posedge clk);
        nl_cal_start = 1'b1;
        @(posedge clk);
        nl_cal_start = 1'b0;

        to = 0;
        while ((!dual_done || !m1o_done) && to < 30000) begin
            @(posedge clk);
            to++;
        end
        if (!dual_done || !m1o_done) begin
            $error("FAIL [Mode 1 cal]: timed out (dual=%0b m1o=%0b)", dual_done, m1o_done);
            err_cnt++;
        end

        // Check INL reduction in Mode 1 & bit-exact match with Mode-1-Only instance
        pre_inl = 0.0;
        m1_inl  = 0.0;
        for (int k = 0; k < 33; k++) begin
            x       = (real'(2 * k - 32) / 32.0) * 0.90;
            bow     = 2.0 * (x * x * x - x);
            ideal_c = 24'(int'(x * 4194304.0));
            force d_lin[0] = 24'(int'(x * 4194304.0 - bow * 512.0));
            @(posedge clk); #1;
            if (dual_out[0] !== m1o_out[0]) begin
                $error("FAIL [Mode 1 separability]: dual=%0d != m1_only=%0d", dual_out[0], m1o_out[0]);
                err_cnt++;
            end
            if (abs_r(real'(d_lin[0] - ideal_c) / 512.0) > pre_inl)
                pre_inl = abs_r(real'(d_lin[0] - ideal_c) / 512.0);
            if (abs_r(real'(dual_out[0] - ideal_c) / 512.0) > m1_inl)
                m1_inl = abs_r(real'(dual_out[0] - ideal_c) / 512.0);
        end
        release d_lin[0];
        $display("Dual-mode Mode 1 INL: pre=%0.3f LSB_14 -> post=%0.3f LSB_14 (matches Mode-1-Only bit-exact)", pre_inl, m1_inl);
        if (m1_inl > 0.30) begin
            $error("FAIL [Dual Mode 1 INL]: post=%0.3f > 0.30 LSB_14", m1_inl);
            err_cnt++;
        end

        // 3. Switch at runtime to Mode 0 (PWL OTA) and run on Dual-Mode & Mode-0-Only
        nl_cal_mode  = 1'b0;
        @(posedge clk);
        nl_cal_start = 1'b1;
        @(posedge clk);
        nl_cal_start = 1'b0;

        to = 0;
        while ((!dual_done || !m0o_done) && to < 5000) begin
            @(posedge clk);
            to++;
        end
        if (!dual_done || !m0o_done) begin
            $error("FAIL [Mode 0 cal]: timed out (dual=%0b m0o=%0b)", dual_done, m0o_done);
            err_cnt++;
        end

        // Verify Mode 0 applies nonzero odd-polynomial correction and matches Mode-0-Only bit-exact
        test_in = 24'sd2936012; // +0.70 FS
        force d_lin[0] = test_in;
        repeat (6) @(posedge clk);
        #1;
        if (dual_out[0] !== m0o_out[0]) begin
            $error("FAIL [Mode 0 separability]: dual=%0d != m0_only=%0d", dual_out[0], m0o_out[0]);
            err_cnt++;
        end
        m0_delta_lsb = real'(dual_out[0] - test_in) / 512.0;
        release d_lin[0];
        $display("Dual-mode Mode 0 @ +0.70 FS: delta=%0.3f LSB_14 (matches Mode-0-Only bit-exact)", m0_delta_lsb);
        if (abs_r(m0_delta_lsb) < 1e-3) begin
            $error("FAIL [Mode 0 corr]: expected nonzero PWL correction at +0.70 FS");
            err_cnt++;
        end

        // 4. Verify Mode 0 disabled returns exact bypass when selected in Mode-1-Only
        if (m1o_out[0] !== d_lin[0]) begin
            $error("FAIL [Mode-1-Only ignores Mode 0]: output != bypass");
            err_cnt++;
        end

        // 5. Verify SPI control of CAL_5 (Mode 1 start via SPI in gigasphere_dig_top)
        spi_write(13'h1022, 8'h01); // enable ch0 only
        spi_write(13'h1025, 8'h04); // CAL_6: 16 steps (2^4) for quick SPI handshake check
        spi_write(13'h1026, 8'h01); // CAL_7: settle = 16 cycles
        spi_write(13'h1024, 8'h74); // CAL_5: start=1, en=1, mode=1 (SD), nl_cal_stages=4
        to = 0;
        while (!top_nl_busy && to < 100) begin
            @(posedge clk);
            to++;
        end
        if (!top_nl_busy) begin
            $error("FAIL [SPI Mode 1]: top_nl_busy never asserted");
            err_cnt++;
        end
        spi_write(13'h1024, 8'h34); // clear start bit
        to = 0;
        while (!top_nl_done && to < 20000) begin
            @(posedge clk);
            to++;
        end
        if (!top_nl_done) begin
            $error("FAIL [SPI Mode 1]: top_nl_done never asserted");
            err_cnt++;
        end
        $display("SPI Mode 1 handshake on gigasphere_dig_top passed (nl_done=1, nl_sat=%0b).", top_nl_sat);

        if (err_cnt == 0) begin
            $display("gigasphere_dual_nl_tb: dual-mode, runtime switch, separability, and SPI passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : gigasphere_dual_nl_tb
