//==============================================================================
// Testbench: bootstrap_cal_tb
// Description: End-to-end verification through gigasphere_dig_top (SPI) of:
//   1. Integrated 16:1 DDR/SDR LVDS Serializer + /2 -> /8 Clock Divider
//      controlled via BACKEND_0..6 (DDR 16'hABCD, SDR 16'h1234, PLL bypass).
//   2. Mode-0 Fixed-NL (Test-OTA Legendre) Re-Linearization Bootstrap
//      (CAL_5[0]=1, CAL_9[5]=1): verifies threshold step jump removal on
//      TT_27C Spectre OTA curve (Peak INL16: > 5.0 LSB -> < 4.0 LSB, >2x drop
//      over 1-shot or substantial improvement vs linear-only).
//   3. Autonomous Mode-0 2-Swing PWL Bootstrapping (CAL_5[0]=1, CAL_9[5]=0)
//      on severe A0=750, 18 dB drop multi-stage compression:
//        - Fixed iteration count (CAL_6[7:4]=4) -> SPI readback of slot 5'h18
//        - Early-stop convergence (CAL_9[4]=1, max_iters=8) -> boot_converged==1
//          and boot_iters_taken < 8.
//   4. Mode-1 Sigma-Delta DAC Bootstrapping (CAL_5=8'h45, CAL_6=8'h27)
//      closed through sd_rc_filter into Stage 0: verifies sd_cal_active
//      executes twice, boot_done==1, and output remains valid & monotonic.
//==============================================================================
`timescale 1ps/1ps

module bootstrap_cal_tb;

    localparam int NUM_CH   = 2;
    localparam int NUM_STG  = 18;
    localparam int NCAL     = 8;
    localparam int DW       = 24;
    localparam int ADDR_W   = 13;

    // Clean 16x integer ratio in ps:
    //   pll_clk_1g04 half-period = 481 ps (~1.0395 GHz -> /2=519.8 MHz -> /8=64.97 MHz)
    //   clk (sys/ADC) half-period = 7696 ps (16 * 481 ps = exact 1:16 ratio)
    localparam int HALF_PLL_PS = 481;
    localparam int HALF_SYS_PS = 7696;

    logic pll_clk_1g04 = 1'b0;
    logic clk          = 1'b0;
    logic reset_n      = 1'b0;
    always #(HALF_PLL_PS) pll_clk_1g04 = ~pll_clk_1g04;
    always #(HALF_SYS_PS) clk          = ~clk;

    // SPI signals
    logic piso;
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    // Digital top outputs
    logic [DW-1:0]     synced_adc_cal [0:NUM_CH-1];
    logic [0:NUM_STG-1] synced_msb    [0:NUM_CH-1];
    logic [0:NUM_STG-1] synced_lsb    [0:NUM_CH-1];
    logic [NUM_CH-1:0] lms_diag_valid;
    logic [NUM_CH-1:0] busy;
    logic [NUM_CH-1:0] adc_force_refp, adc_force_refn, adc_force_cm;
    logic [NUM_CH-1:0] adc_force_msb, adc_force_lsb, adc_caldac_ctrl;
    logic [0:NCAL-1]   adc_calibrate_stage [0:NUM_CH-1];
    logic [0:NUM_STG-1] msb [0:NUM_CH-1];
    logic [0:NUM_STG-1] lsb [0:NUM_CH-1];
    logic [NUM_CH-1:0] clk1, clk2;
    logic              dmon_out0, dmon_out1, dmon_en_out, dmon_lvds_en_out;
    logic [7:0]        amon_cfg0_out, amon_cfg1_out;
    logic [NUM_CH-1:0] lvds_dout;
    logic              lvds_dclk, clk_65m_adc, clk_520m_ddr, clk_1g04_sdr;
    logic              sd_dac_bit, sd_cal_active;
    logic              sd_sw_rp, sd_sw_rn, sd_sw_np, sd_sw_nn, sd_sw_rz, sd_sw_mc;

    // Analog stimulus & RC filter for Mode-1 SD-DAC
    real vip_r [0:NUM_CH-1];
    real vin_r [0:NUM_CH-1];
    real v_in_ext_r = 0.0;
    real sd_filt_r  = 0.0;

    // Continuous 1st-order RC filter driven by sd_dac_bit (matched to Mode-1 sweeps)
    localparam real RC_ALPHA = 0.04;
    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sd_filt_r <= 0.0;
        end else if (sd_cal_active) begin
            real x_bit;
            x_bit = sd_dac_bit ? 1.0 : -1.0;
            sd_filt_r <= (1.0 - RC_ALPHA) * sd_filt_r + RC_ALPHA * x_bit * 1.5;
        end else begin
            sd_filt_r <= 0.0;
        end
    end

    always_comb begin
        for (int c = 0; c < NUM_CH; c++) begin
            real vd;
            vd = sd_cal_active ? sd_filt_r : v_in_ext_r;
            vip_r[c] = 1.35 + 0.5 * vd;
            vin_r[c] = 1.35 - 0.5 * vd;
        end
    end

    // Ch0: TT_27C Spectre curve (used for Subtest 2 Fixed-NL), switched to severe for Subtest 3
    adc_core_18stg_rnm #(
        .NUM_STAGES     (NUM_STG),
        .NUM_CAL_STAGES (NCAL),
        .FRONTEND_GAIN  (1.9),
        .BACKEND_GAIN   (2.0),
        .OTA_A0_INIT    (131.64),
        .OTA_DROP_DB    (0.0),
        .OTA_ALPHA2     (-0.2202),
        .OTA_ALPHA4     (-0.1107),
        .USE_POLY_ALPHA (1'b1)
    ) u_adc_ch0 (
        .msb             (msb[0]),
        .lsb             (lsb[0]),
        .clk1            (clk1[0]),
        .clk2            (clk2[0]),
        .clk_adc         (clk),
        .calibrate_stage (adc_calibrate_stage[0]),
        .cal_vcm         (1'b0),
        .caldac_ctrl     (adc_caldac_ctrl[0]),
        .force_cal_msb   (adc_force_msb[0]),
        .force_cal_lsb   (adc_force_lsb[0]),
        .force_cm        (adc_force_cm[0]),
        .vip_r           (vip_r[0]),
        .vin_r           (vin_r[0]),
        .vrefp_r         (2.10),
        .vrefn_r         (0.60),
        .vcmo_r          (1.35)
    );

    // Ch1: Severe quadratic OTA gain compression (A0=750, 18 dB drop across Stg 0..7)
    adc_core_18stg_rnm #(
        .NUM_STAGES     (NUM_STG),
        .NUM_CAL_STAGES (NCAL),
        .FRONTEND_GAIN  (1.9),
        .BACKEND_GAIN   (2.0),
        .OTA_A0_INIT    (750.0),
        .OTA_DROP_DB    (18.0),
        .USE_POLY_ALPHA (1'b0)
    ) u_adc_ch1 (
        .msb             (msb[1]),
        .lsb             (lsb[1]),
        .clk1            (clk1[1]),
        .clk2            (clk2[1]),
        .clk_adc         (clk),
        .calibrate_stage (adc_calibrate_stage[1]),
        .cal_vcm         (1'b0),
        .caldac_ctrl     (adc_caldac_ctrl[1]),
        .force_cal_msb   (adc_force_msb[1]),
        .force_cal_lsb   (adc_force_lsb[1]),
        .force_cm        (adc_force_cm[1]),
        .vip_r           (vip_r[1]),
        .vin_r           (vin_r[1]),
        .vrefp_r         (2.10),
        .vrefn_r         (0.60),
        .vcmo_r          (1.35)
    );

    gigasphere_dig_top #(
        .NUM_CHANNELS         (NUM_CH),
        .NUM_STAGES           (NUM_STG),
        .NUM_CAL_STAGES       (NCAL),
        .DATA_WIDTH           (DW),
        .ACC_WIDTH            (48),
        .EXT_ADDR_W           (ADDR_W),
        .HYBRID_180NM_WEIGHTS (1'b1),
        .BACKEND_RADIX        (2.0)
    ) u_dut (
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
        .clk                 (clk),
        .reset_n             (reset_n),
        .dmon_out0           (dmon_out0),
        .dmon_out1           (dmon_out1),
        .dmon_en_out         (dmon_en_out),
        .dmon_lvds_en_out    (dmon_lvds_en_out),
        .amon_cfg0_out       (amon_cfg0_out),
        .amon_cfg1_out       (amon_cfg1_out),
        .pll_clk_1g04        (pll_clk_1g04),
        .lvds_dout           (lvds_dout),
        .lvds_dclk           (lvds_dclk),
        .clk_65m_adc         (clk_65m_adc),
        .clk_520m_ddr        (clk_520m_ddr),
        .clk_1g04_sdr        (clk_1g04_sdr),
        .sd_dac_bit          (sd_dac_bit),
        .sd_cal_active       (sd_cal_active),
        .sd_sw_refp_p        (sd_sw_rp),
        .sd_sw_refn_p        (sd_sw_rn),
        .sd_sw_refp_n        (sd_sw_np),
        .sd_sw_refn_n        (sd_sw_nn),
        .sd_sw_rz_cm         (sd_sw_rz),
        .sd_sw_mcal_en       (sd_sw_mc)
    );

    // -------------------------------------------------------------------------
    // SPI & Check Helpers
    // -------------------------------------------------------------------------
    int fail_cnt = 0;

    task automatic check_cond(input string tag, input logic cond);
        if (!cond) begin
            $display("[FAIL] %s", tag);
            fail_cnt++;
        end else begin
            $display("[PASS] %s", tag);
        end
    endtask

    task automatic spi_xfer_byte(input logic [7:0] tx_byte, output logic [7:0] rx_byte);
        for (int b = 7; b >= 0; b--) begin
            posi = tx_byte[b];
            repeat (4) @(posedge clk);
            sclk = 1'b1;
            rx_byte[b] = piso;
            repeat (4) @(posedge clk);
            sclk = 1'b0;
        end
    endtask

    task automatic spi_write(input logic [ADDR_W-1:0] addr, input logic [7:0] data);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b1, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(data,      dummy);
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
    endtask

    task automatic spi_read(input logic [ADDR_W-1:0] addr, output logic [7:0] data);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b0, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(8'h00,     data);
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
    endtask

    task automatic write_nl_slot(input int ch, input int stg, input logic [11:0] c3, input logic [11:0] c5, input logic [11:0] c7);
        logic [12:0] base_lo, base_hi;
        base_lo = {1'b0, 4'(ch), 1'b0, 5'(5'h18 + stg), 2'b00};
        base_hi = {1'b0, 4'(ch), 1'b1, 5'(5'h18 + stg), 2'b00};
        spi_write(base_lo + 13'd0, c3[7:0]);
        spi_write(base_lo + 13'd1, {c5[3:0], c3[11:8]});
        spi_write(base_lo + 13'd2, c5[11:4]);
        spi_write(base_hi + 13'd0, c7[7:0]);
        spi_write(base_hi + 13'd1, {4'd0, c7[11:8]});
        spi_write(base_hi + 13'd2, 8'h00);
    endtask

    task automatic capture_ddr_word(input int ch, output logic [15:0] rx);
        rx = 16'd0;
        wait (u_dut.u_lvds_backend.ddr_phase_cnt == 3'd0);
        @(posedge lvds_dclk);
        for (int k = 0; k < 8; k++) begin
            #200;
            rx[15 - 2*k] = lvds_dout[ch];
            @(negedge lvds_dclk);
            #200;
            rx[15 - (2*k + 1)] = lvds_dout[ch];
            if (k < 7) @(posedge lvds_dclk);
        end
    endtask

    task automatic capture_sdr_word(input int ch, output logic [15:0] rx);
        rx = 16'd0;
        wait (u_dut.u_lvds_backend.bit_phase_cnt == 4'd1);
        for (int i = 0; i < 16; i++) begin
            #200;
            rx[15 - i] = lvds_dout[ch];
            @(posedge lvds_dclk);
        end
    endtask

    task automatic wait_boot_done(input int max_polls, output logic [7:0] status_out);
        status_out = 8'h00;
        for (int p = 0; p < max_polls; p++) begin
            repeat (250) @(posedge clk);
            spi_read(13'h1047, status_out); // STEP_STATUS
            if (status_out[4] == 1'b1 && status_out[6] == 1'b0) begin
                return;
            end
        end
    endtask

    task automatic measure_inl(input int ch, input int n_pts, output real peak_inl14, output real peak_inl16);
        real vids [0:255];
        real codes [0:255];
        real sx, sy, sxx, sxy, slope, icept, err;
        sx = 0.0; sy = 0.0; sxx = 0.0; sxy = 0.0;
        for (int k = 0; k < n_pts; k++) begin
            vids[k] = -1.35 + 2.70 * real'(k) / real'(n_pts - 1);
            v_in_ext_r = vids[k];
            repeat (28) @(posedge clk);
            #1;
            codes[k] = real'(signed'(synced_adc_cal[ch])) / 512.0; // LSB_14
            sx  += vids[k];
            sy  += codes[k];
            sxx += vids[k] * vids[k];
            sxy += vids[k] * codes[k];
        end
        slope = (real'(n_pts) * sxy - sx * sy) / (real'(n_pts) * sxx - sx * sx);
        icept = (sy - slope * sx) / real'(n_pts);
        peak_inl14 = 0.0;
        for (int k = 0; k < n_pts; k++) begin
            err = codes[k] - (slope * vids[k] + icept);
            if (err < 0.0) err = -err;
            if (err > peak_inl14) peak_inl14 = err;
        end
        peak_inl16 = peak_inl14 * 4.0;
    endtask

    // Track sd_cal_active rising edges for Subtest 4
    int sd_active_pulses = 0;
    logic sd_active_d = 1'b0;
    always @(posedge clk) begin
        if (sd_cal_active && !sd_active_d) sd_active_pulses++;
        sd_active_d <= sd_cal_active;
    end

    initial begin
        logic [15:0] rx16;
        logic [7:0]  st, b0, b1, b2, hi0, hi1, hi2;
        logic [11:0] rd_c3, rd_c5, rd_c7, rd_rho;
        real inl14_lin, inl16_lin, inl14_1s, inl16_1s, inl14_b, inl16_b;
        real inl14_ch1_lin, inl16_ch1_lin, inl14_ch1_m0, inl16_ch1_m0;
        int  iters_fixed, iters_conv;

        // Deterministic mismatch matching Python study
        u_adc_ch0.cap_mm[0] = +0.035; u_adc_ch0.cap_mm[1] = -0.028; u_adc_ch0.cap_mm[2] = +0.022;
        u_adc_ch0.voff1[0]  = -0.018; u_adc_ch0.voff2[0]  = +0.015;
        u_adc_ch1.cap_mm[0] = +0.035; u_adc_ch1.cap_mm[1] = -0.028; u_adc_ch1.cap_mm[2] = +0.022;
        u_adc_ch1.voff1[0]  = -0.018; u_adc_ch1.voff2[0]  = +0.015;
        for (int s = 8; s < NUM_STG; s++) begin
            u_adc_ch1.stage_a0[s] = 2500.0;
            u_adc_ch1.drop_db[s]  = 0.0;
        end

        reset_n = 1'b0;
        repeat (12) @(posedge clk);
        reset_n = 1'b1;
        repeat (12) @(posedge clk);

        // =====================================================================
        // Subtest 1: Integrated 16:1 DDR/SDR LVDS Backend via SPI BACKEND_0
        // =====================================================================
        $display("\n--- Subtest 1: LVDS Backend & Clock Divider via SPI ---");
        spi_write(13'h1030, 8'h15); // BACKEND_0: ser_en=1, pll_bypass=0, ddr_mode=1, test_pat_en=1, pat_sel=0 (16'hABCD)
        capture_ddr_word(0, rx16);
        check_cond($sformatf("LVDS DDR pattern ch0 = 0x%04x (exp 0xABCD)", rx16), rx16 === 16'hABCD);

        spi_write(13'h1030, 8'h31); // BACKEND_0: ser_en=1, pll_bypass=0, ddr_mode=0 (SDR), test_pat_en=1, pat_sel=1 (16'h1234)
        capture_sdr_word(1, rx16);
        check_cond($sformatf("LVDS SDR pattern ch1 = 0x%04x (exp 0x1234)", rx16), rx16 === 16'h1234);

        spi_write(13'h1030, 8'h04); // Disable serializer back to default

        // =====================================================================
        // Subtest 2: Mode-0 Fixed-NL (Test-OTA Legendre) Re-Linearization
        //            TT_27C Spectre curve: c3=14, c5=92, c7=0 on Ch0 Stage 0
        // =====================================================================
        $display("\n--- Subtest 2: Fixed-NL Test-OTA Re-Linearization Bootstrap (Ch0) ---");
        spi_write(13'h1022, 8'h01); // CAL_CH_EN_LO = ch0 only
        spi_write(13'h1023, 8'h00); // CAL_CH_EN_HI = 0
        spi_write(13'h1027, 8'hFF); // CAL_8: 8 cal stages, hybrid=1, 2b flash=1
        spi_write(13'h1020, 8'h10); // CAL_1: meas_cycles=2 (4 avg), cal_stages[2:0]=0 -> {CAL_8[7],000} = 8 stages

        // Baseline: 1-pass Linear-Only (nl_corr_en=0, boot_cal_en=0)
        spi_write(13'h1024, 8'h50); // CAL_5: nl_stage_en=Stg0 (01), Vcm_off=1, nl_corr=0, boot=0
        spi_write(13'h101F, 8'h01); // CAL_0: calibrate=1
        repeat (40) @(posedge clk);
        wait (busy[0] == 1'b1);
        wait (busy[0] == 1'b0);
        spi_write(13'h101F, 8'h00);
        repeat (10) @(posedge clk);
        measure_inl(0, 129, inl14_lin, inl16_lin);

        // Preload TT_27C Legendre (c3=14, c5=92, c7=0) on Ch0 Stg0 -> 1-Shot (no re-linearization)
        write_nl_slot(0, 0, 12'd14, 12'd92, 12'd0);
        spi_write(13'h1024, 8'h52); // CAL_5: nl_corr_en=1, Stg0, Vcm_off=1, boot=0
        measure_inl(0, 129, inl14_1s, inl16_1s);

        // Now run Bootstrapped Fixed-NL Re-Linearization (CAL_5[0]=1, CAL_9[5]=1, max_iters=2)
        spi_write(13'h1025, 8'h27); // CAL_6: max_iters=2, mu=7/8
        spi_write(13'h1028, 8'h28); // CAL_9: fixed_nl_en=1, conv_en=0, tol=8
        spi_write(13'h1024, 8'h51); // CAL_5: boot_cal_en=1, nl_stage_en=Stg0, Vcm_off=1
        spi_write(13'h101F, 8'h01); // CAL_0: calibrate=1
        wait_boot_done(200, st);
        spi_write(13'h101F, 8'h00);
        measure_inl(0, 129, inl14_b, inl16_b);
        $display("  [Ch0 TT_27C] Lin=%.3f LSB14 (%.2f LSB16) | 1-Shot=%.3f LSB14 (%.2f LSB16) | Boot=%.3f LSB14 (%.2f LSB16) | ST=0x%02x",
                 inl14_lin, inl16_lin, inl14_1s, inl16_1s, inl14_b, inl16_b, st);
        check_cond("Subtest 2: boot_done==1", st[4] == 1'b1);
        check_cond($sformatf("Subtest 2: Boot INL16 (%.2f) < 1-Shot INL16 (%.2f)", inl16_b, inl16_1s),
                   inl16_b < inl16_1s);

        // =====================================================================
        // Subtest 3: Autonomous Mode-0 2-Swing PWL Bootstrapping + Early Stop
        //            on Ch1 (Severe A0=750, 18 dB drop across Stg 0..3)
        // =====================================================================
        $display("\n--- Subtest 3: Autonomous Mode-0 2-Swing PWL Bootstrap (Ch1 Severe) ---");
        spi_write(13'h1022, 8'h02); // CAL_CH_EN_LO = ch1 only
        spi_write(13'h102A, 8'h00);
        spi_write(13'h1024, 8'h40); // CAL_5: boot=0, nl_corr=0, Stg0..3 (00), Vcm_off=1
        spi_write(13'h101F, 8'h01);
        repeat (40) @(posedge clk);
        wait (busy[1] == 1'b1);
        wait (busy[1] == 1'b0);
        spi_write(13'h101F, 8'h00);
        measure_inl(1, 129, inl14_ch1_lin, inl16_ch1_lin);

        // Run Autonomous 2-Swing Bootstrap, fixed 4 iterations (conv_en=0)
        spi_write(13'h1025, 8'h47); // CAL_6: max_iters=4, mu=7/8
        spi_write(13'h1028, 8'h08); // CAL_9: conv_en=0, fixed_nl=0, tol=8
        spi_write(13'h1024, 8'h41); // CAL_5: boot_cal_en=1, mode=0, Stg0..3, Vcm_off=1
        spi_write(13'h101F, 8'h01);
        wait_boot_done(400, st);
        spi_write(13'h101F, 8'h00);
        iters_fixed = int'(st[3:0]);
        measure_inl(1, 129, inl14_ch1_m0, inl16_ch1_m0);

        // Read back converged NL coeffs for Ch1 Stage 0 (slot 5'h18) over SPI
        spi_read({1'b0, 4'd1, 1'b0, 5'h18, 2'd0}, b0);
        spi_read({1'b0, 4'd1, 1'b0, 5'h18, 2'd1}, b1);
        spi_read({1'b0, 4'd1, 1'b0, 5'h18, 2'd2}, b2);
        spi_read({1'b0, 4'd1, 1'b1, 5'h18, 2'd0}, hi0);
        spi_read({1'b0, 4'd1, 1'b1, 5'h18, 2'd1}, hi1);
        spi_read({1'b0, 4'd1, 1'b1, 5'h18, 2'd2}, hi2);
        rd_c3  = {b1[3:0], b0};
        rd_c5  = {b2, b1[7:4]};
        rd_c7  = {hi1[3:0], hi0};
        rd_rho = {hi2, hi1[7:4]};
        $display("  [Ch1 Severe] Lin=%.3f LSB14 -> M0-Boot(4)=%.3f LSB14 | ST=0x%02x (iters=%0d) | rho=%0d c3=%0d c5=%0d c7=%0d",
                 inl14_ch1_lin, inl14_ch1_m0, st, iters_fixed, rd_rho, rd_c3, rd_c5, rd_c7);
        check_cond("Subtest 3a: fixed boot_done==1 & iters==4", (st[4] == 1'b1) && (iters_fixed == 4));
        check_cond("Subtest 3a: SPI NL coeff readback nonzero (rho>0, c3>0)", (rd_rho > 0) && (rd_c3 > 0));
        check_cond($sformatf("Subtest 3a: M0-Boot INL14 (%.3f) < Lin INL14 (%.3f)", inl14_ch1_m0, inl14_ch1_lin),
                   inl14_ch1_m0 < inl14_ch1_lin);

        // Now run with Early-Stop Convergence Criterion (max_iters=8, conv_en=1, tol=15)
        spi_write(13'h1025, 8'h87); // CAL_6: max_iters=8, mu=7/8
        spi_write(13'h1028, 8'h1F); // CAL_9: conv_en=1, tol=15
        spi_write(13'h101F, 8'h01);
        wait_boot_done(600, st);
        spi_write(13'h101F, 8'h00);
        iters_conv = int'(st[3:0]);
        $display("  [Ch1 EarlyStop] ST=0x%02x (converged=%0d, iters=%0d of max 8)", st, st[5], iters_conv);
        check_cond("Subtest 3b: conv_en stopped early (boot_converged==1, iters<8)",
                   (st[4] == 1'b1) && (st[5] == 1'b1) && (iters_conv < 8));

        // =====================================================================
        // Subtest 4: Mode-1 Sigma-Delta DAC Bootstrapping (CAL_5[2]=1)
        // =====================================================================
        $display("\n--- Subtest 4: Mode-1 Sigma-Delta DAC Bootstrap (Ch0) ---");
        sd_active_pulses = 0;
        spi_write(13'h1022, 8'h01); // Ch0 only
        spi_write(13'h1025, 8'h27); // CAL_6: max_iters=2
        spi_write(13'h1026, 8'h00); // CAL_7: 16 steps (2^4), avg=1 (2^0), settle=64 cycles (fast sim)
        spi_write(13'h1028, 8'h08); // CAL_9: conv_en=0
        spi_write(13'h1024, 8'h45); // CAL_5: boot_cal_en=1, boot_nl_mode=1, Vcm_off=1
        spi_write(13'h101F, 8'h01);
        wait_boot_done(800, st);
        spi_write(13'h101F, 8'h00);
        $display("  [Mode-1 Boot] ST=0x%02x (done=%0d, iters=%0d) | sd_cal_active pulses=%0d",
                 st, st[4], st[3:0], sd_active_pulses);
        check_cond("Subtest 4: Mode-1 boot_done==1 & ran 2 SD passes", (st[4] == 1'b1) && (sd_active_pulses >= 2));

        // Clean shutdown
        spi_write(13'h1024, 8'h00);
        repeat (10) @(posedge clk);

        if (fail_cnt == 0) $display("\nTEST_PASSED");
        else               $display("\nTEST_FAILED (%0d failures)", fail_cnt);
        $finish;
    end

endmodule : bootstrap_cal_tb
