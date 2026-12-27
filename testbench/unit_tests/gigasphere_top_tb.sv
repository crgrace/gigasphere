//==============================================================================
// Testbench: gigasphere_top_tb
// Description: End-to-end closed-loop integration testbench connecting
//              16-channel gigasphere_dig_top (unified core-writeable regfile +
//              SPI Mode 0 peripheral, 13-bit flat host address, 18 stages, 24b)
//              to two active 18-stage real-number adc models (ch 0 & ch 1).
//==============================================================================
module gigasphere_top_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int  ADDR_W   = EXT_ADDR_W;   // 13
    localparam int  DATA_W   = WEIGHT_WIDTH; // 24
    localparam real VREFP    = VREFP_NOM;  // 2.55 V
    localparam real VREFN    = VREFN_NOM;  // 0.75 V
    localparam real VREFD    = VREFP - VREFN; // 1.80 V -> 3.6 V_pp,diff
    localparam real VCMO     = VCMO_NOM;   // 1.65 V

    int err_cnt = 0;

    logic clk_adc = 1'b0;
    logic reset_n = 1'b0;
    always #10 clk_adc = ~clk_adc;

    // 16-channel Analog <-> Digital interconnect
    logic [0:NUM_STAGES-1]     msb [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     lsb [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   clk1;
    logic [NUM_CHANNELS-1:0]   clk2;
    logic [DATA_W-1:0]         synced_adc_cal [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     synced_msb     [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     synced_lsb     [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   lms_diag_valid;
    logic [NUM_CHANNELS-1:0]   busy;
    logic [NUM_CHANNELS-1:0]   adc_force_refp;
    logic [NUM_CHANNELS-1:0]   adc_force_refn;
    logic [NUM_CHANNELS-1:0]   adc_force_cm;
    logic [NUM_CHANNELS-1:0]   adc_force_msb;
    logic [NUM_CHANNELS-1:0]   adc_force_lsb;
    logic [NUM_CHANNELS-1:0]   adc_caldac_ctrl;
    logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage [0:NUM_CHANNELS-1];

    // SPI peripheral pins
    logic piso;
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    // Shared analog stimulus inputs
    real vip_r = VCMO;
    real vin_r = VCMO;

    // Tie off inactive channels 2..15 cleanly
    genvar gc;
    generate
        for (gc = 2; gc < NUM_CHANNELS; gc++) begin : gen_idle_ch
            assign msb[gc]  = {NUM_STAGES{1'b0}};
            assign lsb[gc]  = {NUM_STAGES{1'b1}};
            assign clk1[gc] = clk1[0];
            assign clk2[gc] = clk2[0];
        end
    endgenerate

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) u_adc_ch0 (
        .msb                    (msb[0]),
        .lsb                    (lsb[0]),
        .clk1                   (clk1[0]),
        .clk2                   (clk2[0]),
        .pd                     (1'b0),
        .calibrate_stage        (adc_calibrate_stage[0]),
        .caldac_ctrl            (adc_caldac_ctrl[0]),
        .force_cal_msb          (adc_force_msb[0]),
        .force_cal_lsb          (adc_force_lsb[0]),
        .clk_adc                (clk_adc),
        .force_cal_refp         (adc_force_refp[0]),
        .force_cal_refn         (adc_force_refn[0]),
        .force_cm               (adc_force_cm[0]),
        .adc_testmode           (1'b0),
        .adc_disable_gb         (1'b0),
        .adc_bias               (3'd3),
        .vip_r                  (vip_r),
        .vin_r                  (vin_r),
        .vrefp_r                (VREFP),
        .vrefn_r                (VREFN),
        .vcmo_r                 (VCMO),
        .ibias_50u_source_adc_r (50e-6),
        .adc_test_in_p_r        (VCMO),
        .adc_test_in_n_r        (VCMO),
        .vdda2p5_r              (VDDA_NOM),
        .vddd2p5_r              (VDDD_NOM),
        .vssa_r                 (0.0),
        .vssd_r                 (0.0)
    );

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) u_adc_ch1 (
        .msb                    (msb[1]),
        .lsb                    (lsb[1]),
        .clk1                   (clk1[1]),
        .clk2                   (clk2[1]),
        .pd                     (1'b0),
        .calibrate_stage        (adc_calibrate_stage[1]),
        .caldac_ctrl            (adc_caldac_ctrl[1]),
        .force_cal_msb          (adc_force_msb[1]),
        .force_cal_lsb          (adc_force_lsb[1]),
        .clk_adc                (clk_adc),
        .force_cal_refp         (adc_force_refp[1]),
        .force_cal_refn         (adc_force_refn[1]),
        .force_cm               (adc_force_cm[1]),
        .adc_testmode           (1'b0),
        .adc_disable_gb         (1'b0),
        .adc_bias               (3'd3),
        .vip_r                  (vip_r),
        .vin_r                  (vin_r),
        .vrefp_r                (VREFP),
        .vrefn_r                (VREFN),
        .vcmo_r                 (VCMO),
        .ibias_50u_source_adc_r (50e-6),
        .adc_test_in_p_r        (VCMO),
        .adc_test_in_n_r        (VCMO),
        .vdda2p5_r              (VDDA_NOM),
        .vddd2p5_r              (VDDD_NOM),
        .vssa_r                 (0.0),
        .vssd_r                 (0.0)
    );

    gigasphere_dig_top u_dig_top (
        .synced_adc_cal      (synced_adc_cal),
        .synced_msb          (synced_msb),
        .synced_lsb          (synced_lsb),
        .lms_diag_valid      (lms_diag_valid),
        .busy                (busy),
        .adc_force_refp      (adc_force_refp),
        .adc_force_refn      (adc_force_refn),
        .adc_force_cm        (adc_force_cm),
        .adc_force_msb       (adc_force_msb),
        .adc_force_lsb       (adc_force_lsb),
        .adc_caldac_ctrl     (adc_caldac_ctrl),
        .adc_calibrate_stage (adc_calibrate_stage),
        .msb                 (msb),
        .lsb                 (lsb),
        .clk1                (clk1),
        .clk2                (clk2),
        .piso                (piso),
        .sclk                (sclk),
        .cs_n                (cs_n),
        .posi                (posi),
        .clk                 (clk_adc),
        .reset_n             (reset_n)
    );

    //--------------------------------------------------------------------------
    // SPI Mode 0 helper tasks (EXT_ADDR_W = 13, 16b header + 8b/burst bytes)
    //--------------------------------------------------------------------------
    task automatic spi_xfer_byte(input logic [7:0] tx_byte, output logic [7:0] rx_byte);
        for (int b = 7; b >= 0; b--) begin
            posi = tx_byte[b];
            repeat (4) @(posedge clk_adc);
            sclk = 1'b1;
            rx_byte[b] = piso;
            repeat (4) @(posedge clk_adc);
            sclk = 1'b0;
        end
    endtask

    task automatic spi_write(input logic [ADDR_W-1:0] addr, input logic [7:0] data);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b1, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk_adc);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(data,      dummy);
        repeat (4) @(posedge clk_adc);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk_adc);
    endtask

    task automatic spi_read(input logic [ADDR_W-1:0] addr, output logic [7:0] data);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b0, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk_adc);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(8'h00,     data);
        repeat (4) @(posedge clk_adc);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk_adc);
    endtask

    task automatic spi_read24(input logic [ADDR_W-1:0] base_addr, output logic [23:0] word);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        logic [7:0]  b0, b1, b2;
        hdr  = {1'b0, 2'b00, base_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk_adc);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(8'h00,     b0);
        spi_xfer_byte(8'h00,     b1);
        spi_xfer_byte(8'h00,     b2);
        repeat (4) @(posedge clk_adc);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk_adc);
        word = {b2, b1, b0};
    endtask

    //--------------------------------------------------------------------------
    // DC endpoint-fit linearity sweep helper (17 points across [-0.80, +0.80]*VREFD)
    // Reports max INL in 14-bit nominal LSBs (full-scale +/-8192).
    //--------------------------------------------------------------------------
    task automatic measure_max_inl(
        input  int  ch,
        output real max_err_lsb,
        output real endpoint_slope
    );
        real codes [0:16];
        real vid_in, mid, x, err_lsb;
        for (int k = 0; k <= 16; k++) begin
            vid_in = (real'(k - 8) / 8.0) * 0.80 * VREFD;
            vip_r  = VCMO + vid_in / 2.0;
            vin_r  = VCMO - vid_in / 2.0;
            repeat (24) @(posedge clk_adc);
            #1;
            codes[k] = real'($signed(synced_adc_cal[ch]));
        end
        endpoint_slope = (codes[16] - codes[0]) / 1.60;
        mid            = 0.5 * (codes[16] + codes[0]);
        max_err_lsb    = 0.0;
        for (int k = 0; k <= 16; k++) begin
            x       = (real'(k - 8) / 8.0) * 0.80;
            err_lsb = ((codes[k] - (mid + endpoint_slope * x)) / endpoint_slope) * 8192.0;
            if (err_lsb < 0.0) err_lsb = -err_lsb;
            if (err_lsb > max_err_lsb) max_err_lsb = err_lsb;
        end
    endtask

    task automatic run_cal_spi(
        input logic [7:0]              cal0_start_val,
        input logic [7:0]              cal0_stop_val,
        input logic [NUM_CHANNELS-1:0] exp_mask
    );
        int timeout;
        spi_write(13'h101F, cal0_start_val);

        timeout = 0;
        while (((busy & exp_mask) != exp_mask) && (timeout < 400)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if ((busy & exp_mask) != exp_mask) begin
            $error("FAIL: expected busy mask 0x%04h never asserted, got 0x%04h", exp_mask, busy);
            err_cnt++;
        end

        timeout = 0;
        while ((|busy) && (timeout < 300000)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (|busy) begin
            $error("FAIL: calibration timed out (CAL_0=0x%02h, busy=0x%04h)", cal0_start_val, busy);
            err_cnt++;
        end

        spi_write(13'h101F, cal0_stop_val);
    endtask

    initial begin
        real         pre_err0, pre_err1, prop_err0, prop_err1;
        real         drift_err0, sign_err0, dir_err0, dir_err1;
        real         slope0, slope1;
        logic [23:0] w0_rd, w2_rd, gain_rd, off_rd;
        logic [7:0]  st8;
        logic [23:0] code0_2c, code1_2c;
        real         vid_in;
        int          abs_off;

        // Distinct mismatch profiles on channel 0 and channel 1
        #1;
        u_adc_ch0.gen_stage[0].gen_first.u_stage.cap_mm =  0.05;
        u_adc_ch0.gen_stage[1].gen_cal.u_stage.cap_mm   = -0.04;
        u_adc_ch0.gen_stage[2].gen_cal.u_stage.cap_mm   =  0.03;
        u_adc_ch0.gen_stage[3].gen_cal.u_stage.cap_mm   = -0.02;

        u_adc_ch1.gen_stage[0].gen_first.u_stage.cap_mm = -0.045;
        u_adc_ch1.gen_stage[1].gen_cal.u_stage.cap_mm   =  0.03;
        u_adc_ch1.gen_stage[2].gen_cal.u_stage.cap_mm   = -0.025;
        u_adc_ch1.gen_stage[3].gen_cal.u_stage.cap_mm   =  0.015;

        reset_n = 1'b0;
        repeat (5) @(posedge clk_adc);
        reset_n = 1'b1;
        repeat (24) @(posedge clk_adc);

        // Enable calibration only on active channels 0 & 1 (CAL_CH_EN_LO=0x03, HI=0x00)
        spi_write(13'h1022, 8'h03);
        spi_write(13'h1023, 8'h00);

        // 1. Pre-calibration endpoint-fit linearity
        measure_max_inl(0, pre_err0, slope0);
        measure_max_inl(1, pre_err1, slope1);
        $display("Pre-calibration max INL: ch0=%0.3f LSBs, ch1=%0.3f LSBs (14b nominal)",
                 pre_err0, pre_err1);
        if ((pre_err0 <= 50.0) || (pre_err1 <= 40.0)) begin
            $error("FAIL: expected pre-cal INL degradation on ch0/ch1, got %0.3f / %0.3f",
                   pre_err0, pre_err1);
            err_cnt++;
        end

        // 2. Mode A: Simultaneous 2-ch Proportional LMS (8 cal stages via CAL_8[7]=1, CAL_1=0x00)
        spi_write(13'h1027, 8'h80); // CAL_8[7]=1 -> cal_stages[3]=1
        spi_write(13'h1021, 8'h52);
        spi_write(13'h1020, 8'h00); // cal_stages=8, meas_cycles=0
        run_cal_spi(8'h41, 8'h40, 16'h0003);

        // Check core-writeable status & W1C over SPI
        spi_read(13'h1042, st8); // STATUS_DONE_LO
        if (st8 !== 8'h03) begin
            $error("FAIL [Prop LMS]: STATUS_DONE_LO got 0x%02h, expected 0x03", st8);
            err_cnt++;
        end
        spi_write(13'h1042, 8'h03); // W1C clear
        spi_read(13'h1042, st8);
        if (st8 !== 8'h00) begin
            $error("FAIL [Prop LMS]: STATUS_DONE_LO after W1C got 0x%02h, expected 0x00", st8);
            err_cnt++;
        end
        spi_read(13'h1060, st8); // CH_STATUS[0]
        if (st8[6:5] !== 2'b00) begin
            $error("FAIL [Prop LMS]: CH_STATUS[0] busy/done expected 00 after W1C, got 0x%02h", st8);
            err_cnt++;
        end

        spi_read24(13'h0000, w0_rd);
        spi_read24(13'h0080, w2_rd);
        spi_read24(13'h007C, gain_rd);
        spi_read24(13'h00FC, off_rd);
        $display("Prop LMS ch0 SPI readback: w0[0]=%0d (0x%06h), w2[0]=%0d (0x%06h), gain=%0d, offset=%0d",
                 $signed(w0_rd), w0_rd, $signed(w2_rd), w2_rd, $signed(gain_rd), $signed(off_rd));

        measure_max_inl(0, prop_err0, slope0);
        measure_max_inl(1, prop_err1, slope1);
        $display("Prop LMS max INL: ch0=%0.3f LSBs (slope=%0.1f), ch1=%0.3f LSBs (slope=%0.1f)",
                 prop_err0, slope0, prop_err1, slope1);
        if ((prop_err0 >= 0.5) || (prop_err1 >= 0.5)) begin
            $error("FAIL [Prop LMS]: INL exceeded 0.5 LSB: ch0=%0.3f, ch1=%0.3f",
                   prop_err0, prop_err1);
            err_cnt++;
        end

        // 3. Mode B: Drift injection on ch0 (0.05 -> 0.055) + Sign-only LMS tracking
        u_adc_ch0.gen_stage[0].gen_first.u_stage.cap_mm = 0.055;
        repeat (24) @(posedge clk_adc);
        measure_max_inl(0, drift_err0, slope0);
        $display("Drifted pre-track ch0 max INL  = %0.3f LSBs (14b nominal scale)", drift_err0);
        if (drift_err0 <= 1.0) begin
            $error("FAIL [Drift]: expected ch0 INL degradation > 1.0 LSB, got %0.3f", drift_err0);
            err_cnt++;
        end

        spi_write(13'h1021, 8'h68); // 64 iters, step +/-256
        run_cal_spi(8'hC1, 8'hC0, 16'h0003);

        measure_max_inl(0, sign_err0, slope0);
        $display("Sign-only LMS ch0 max INL      = %0.3f LSBs (14b nominal scale, slope=%0.1f)",
                 sign_err0, slope0);
        if (sign_err0 >= 0.5) begin
            $error("FAIL [Sign-only LMS]: ch0 INL (%0.3f LSBs) exceeded 0.5 LSB", sign_err0);
            err_cnt++;
        end

        // 4. Mode C: Restore ch0 cap_mm=0.05, reload defaults, run Direct Averaging (configurable 7 stages: CAL_8[7]=0)
        u_adc_ch0.gen_stage[0].gen_first.u_stage.cap_mm = 0.05;
        spi_write(13'h101F, 8'h02); // load_calib_defaults = 1
        spi_write(13'h101F, 8'h00);
        spi_write(13'h1027, 8'h00); // CAL_8[7]=0 -> cal_stages[3]=0
        spi_write(13'h1020, 8'h17); // cal_stages=7, meas_cycles=2
        run_cal_spi(8'h01, 8'h00, 16'h0003);

        spi_read24(13'h0000, w0_rd);
        spi_read24(13'h0080, w2_rd);
        spi_read24(13'h007C, gain_rd);
        spi_read24(13'h00FC, off_rd);
        $display("Direct-avg ch0 SPI readback: w0[0]=%0d (0x%06h), w2[0]=%0d (0x%06h), gain=%0d, offset=%0d",
                 $signed(w0_rd), w0_rd, $signed(w2_rd), w2_rd, $signed(gain_rd), $signed(off_rd));

        abs_off = ($signed(off_rd) < 0) ? -$signed(off_rd) : $signed(off_rd);
        if (abs_off >= 256) begin
            $error("FAIL [Direct-avg]: ch0 adc_offset (%0d) exceeded 256", $signed(off_rd));
            err_cnt++;
        end

        measure_max_inl(0, dir_err0, slope0);
        measure_max_inl(1, dir_err1, slope1);
        $display("Direct-avg max INL: ch0=%0.3f LSBs (slope=%0.1f), ch1=%0.3f LSBs (slope=%0.1f)",
                 dir_err0, slope0, dir_err1, slope1);
        if ((dir_err0 >= 0.5) || (dir_err1 >= 0.5)) begin
            $error("FAIL [Direct-avg]: INL exceeded 0.5 LSB: ch0=%0.3f, ch1=%0.3f",
                   dir_err0, dir_err1);
            err_cnt++;
        end

        // 5. Output format toggle via SPI
        vid_in = 0.5 * VREFD;
        vip_r  = VCMO + vid_in / 2.0;
        vin_r  = VCMO - vid_in / 2.0;
        repeat (24) @(posedge clk_adc);
        #1;
        code0_2c = synced_adc_cal[0];
        code1_2c = synced_adc_cal[1];

        spi_write(13'h101F, 8'h08); // adc_output_format = 1 (offset binary)
        repeat (4) @(posedge clk_adc);
        #1;
        if ((synced_adc_cal[0] !== (code0_2c ^ 24'h80_0000)) ||
            (synced_adc_cal[1] !== (code1_2c ^ 24'h80_0000))) begin
            $error("FAIL [output_format]: ch0=%06h/%06h, ch1=%06h/%06h",
                   code0_2c, synced_adc_cal[0], code1_2c, synced_adc_cal[1]);
            err_cnt++;
        end

        // 6. LMS Diagnostic Mode over SPI (autonomous streaming of each updated weight)
        begin
            logic [23:0] ch0_stream [0:255];
            logic [23:0] ch1_stream [0:255];
            int          cnt0, cnt1;
            logic [23:0] hold0;
            logic        have_hold0;
            logic        stop_mon;

            spi_write(13'h101F, 8'h02); // load_calib_defaults = 1
            spi_write(13'h101F, 8'h00);
            spi_write(13'h1020, 8'h87); // CAL_1: lms_diag_mode=1, meas_cycles=0, cal_stages=7
            spi_write(13'h1021, 8'h41); // CAL_2: lms_iters=4 (16/wt), lms_mu_shift=1

            cnt0       = 0;
            cnt1       = 0;
            have_hold0 = 1'b0;
            stop_mon   = 1'b0;

            fork
                begin
                    while (!stop_mon) begin
                        @(posedge clk_adc);
                        #1;
                        if (lms_diag_valid[0]) begin
                            if (cnt0 < 256) ch0_stream[cnt0] = synced_adc_cal[0];
                            hold0      = synced_adc_cal[0];
                            have_hold0 = 1'b1;
                            cnt0++;
                        end else if (have_hold0 && busy[0]) begin
                            if (synced_adc_cal[0] !== hold0) begin
                                $error("FAIL [LMS diag hold]: ch0 changed between steps (%06h vs %06h)",
                                       synced_adc_cal[0], hold0);
                                err_cnt++;
                            end
                        end
                        if (lms_diag_valid[1]) begin
                            if (cnt1 < 256) ch1_stream[cnt1] = synced_adc_cal[1];
                            cnt1++;
                        end
                    end
                end
                begin
                    run_cal_spi(8'h41, 8'h40, 16'h0003);
                    stop_mon = 1'b1;
                end
            join

            // 7 stages * 2 weights * 16 iterations = 224 pulses per channel
            if ((cnt0 !== 224) || (cnt1 !== 224)) begin
                $error("FAIL [LMS diag count]: ch0=%0d, ch1=%0d (expected 224)", cnt0, cnt1);
                err_cnt++;
            end

            // Last emitted Stage 0 weights (pulses 207=w0, 223=w2) must match SPI readback
            spi_read24(13'h0000, w0_rd);
            spi_read24(13'h0080, w2_rd);
            if ((ch0_stream[207] !== w0_rd) || (ch0_stream[223] !== w2_rd)) begin
                $error("FAIL [LMS diag final]: stream w0/w2=%06h/%06h != SPI %06h/%06h",
                       ch0_stream[207], ch0_stream[223], w0_rd, w2_rd);
                err_cnt++;
            end

            // Turn off diag mode and confirm calibrated output resumes cleanly
            spi_write(13'h1020, 8'h07);
            spi_write(13'h101F, 8'h00);
            measure_max_inl(0, prop_err0, slope0);
            $display("LMS diagnostic streaming: %0d/%0d pulses, post-diag INL=%0.3f LSBs",
                     cnt0, cnt1, prop_err0);
            if (prop_err0 >= 0.5) begin
                $error("FAIL [LMS diag INL]: ch0 INL=%0.3f >= 0.5 LSB", prop_err0);
                err_cnt++;
            end
        end

        // 7. Raw-decision output mux (ADC_1[7:6]) & manual stage-force decode (FORCE_0)
        // Verify FORCE_0[4:0] one-hot decode on adc_calibrate_stage[0][0:7] (8 cal stages)
        spi_write(13'h102C, 8'h01); // extern_force_enable=1, stage=0
        #1;
        if (adc_calibrate_stage[0] !== 8'b1000_0000) begin
            $error("FAIL [FORCE_0 st0]: got %b, expected 10000000", adc_calibrate_stage[0]);
            err_cnt++;
        end
        spi_write(13'h102C, 8'h0D); // extern_force_enable=1, stage=3 (3<<2 | 1 = 0x0D)
        #1;
        if (adc_calibrate_stage[0] !== 8'b0001_0000) begin
            $error("FAIL [FORCE_0 st3]: got %b, expected 00010000", adc_calibrate_stage[0]);
            err_cnt++;
        end
        spi_write(13'h102C, 8'h1D); // extern_force_enable=1, stage=7 (8th cal stage!)
        #1;
        if (adc_calibrate_stage[0] !== 8'b0000_0001) begin
            $error("FAIL [FORCE_0 st7]: got %b, expected 00000001", adc_calibrate_stage[0]);
            err_cnt++;
        end

        // Force Stage 0 decision to 2'b10 (force_msb=1, force_lsb=0) and verify raw mux readout
        spi_write(13'h102C, 8'h01); // FORCE_0: force stage 0
        spi_write(13'h102D, 8'h10); // FORCE_1: extern_force_msb=1
        spi_write(13'h102E, 8'h00); // FORCE_2: extern_force_lsb=0
        repeat (24) @(posedge clk_adc);

        spi_write(13'h1009, 8'h80); // ADC_1[7:6] = 2'b10 -> synced_lsb
        repeat (4) @(posedge clk_adc);
        #1;
        if ((synced_adc_cal[0] !== {6'b0, synced_lsb[0]}) || (synced_adc_cal[0][17] !== 1'b0)) begin
            $error("FAIL [raw mux LSB]: out=%06h, exp={6'b0,%05h}", synced_adc_cal[0], synced_lsb[0]);
            err_cnt++;
        end

        spi_write(13'h1009, 8'hC0); // ADC_1[7:6] = 2'b11 -> synced_msb
        repeat (4) @(posedge clk_adc);
        #1;
        if ((synced_adc_cal[0] !== {6'b0, synced_msb[0]}) || (synced_adc_cal[0][17] !== 1'b1)) begin
            $error("FAIL [raw mux MSB]: out=%06h, exp={6'b0,%05h}", synced_adc_cal[0], synced_msb[0]);
            err_cnt++;
        end

        // Restore normal calibrated output and verify readout
        spi_write(13'h1009, 8'h00);
        spi_write(13'h102C, 8'h00);
        spi_write(13'h102D, 8'h00);
        vid_in = 0.5 * VREFD;
        vip_r  = VCMO + vid_in / 2.0;
        vin_r  = VCMO - vid_in / 2.0;
        repeat (24) @(posedge clk_adc);
        #1;
        if ($signed(synced_adc_cal[0]) <= 0) begin
            $error("FAIL [raw mux restore]: expected positive calibrated code, got 0x%06h",
                   synced_adc_cal[0]);
            err_cnt++;
        end

        if (err_cnt == 0) begin
            $display("gigasphere_top_tb: 16-ch SPI + core-writeable regfile + LMS + diag + raw mux passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : gigasphere_top_tb
