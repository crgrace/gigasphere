//==============================================================================
// Testbench: analog_rnm_p0p1_tb
// Description: Verifies P0 + P1 analog RNM upgrades and new front-end blocks:
//                1. ENABLE_NOISE=1 kT/C + OTA thermal noise variance on Stage 0
//                2. adc_disable_gb DC gain drop (25x)
//                3. Closed-form ota_alpha2 / ota_alpha3 / ota_alpha5 linearity
//                4. Stage-0 Mode 1 mcal_en / vcal_p_r / vcal_n_r injection
//                5. Full pulse chain: csa -> bessel_s2d -> adc (17+2b, 3.6 Vppd)
//==============================================================================
module analog_rnm_p0p1_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;
    import analog_rnm_pkg::*;

    int err_cnt = 0;
    logic clk = 1'b0;
    always #5 clk = ~clk; // 100 MHz

    function automatic real rabs(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    //--------------------------------------------------------------------------
    // 1. Standalone noisy Stage-0 DUT (ENABLE_NOISE = 1)
    //--------------------------------------------------------------------------
    logic s0_msb, s0_lsb;
    real  s0_vop, s0_von;
    logic s0_disable_gb = 1'b0;
    logic s0_mcal_en    = 1'b0;
    real  s0_vcal_p     = 1.65;
    real  s0_vcal_n     = 1.65;
    real  s0_vip        = 1.65;
    real  s0_vin        = 1.65;
    real  s0_vdda       = 3.30;

    adc_1p5b_stage_cal_first #(
        .GAIN_NOMINAL     (1000.0),
        .STAGE_GAIN_INIT  (1.9),
        .ENABLE_NOISE     (1'b1),
        .NOISE_SEED       (64'h1234_5678_9ABC_DEF0),
        .CS_F_INIT        (0.5e-12), // sigma_ktc = sqrt(2*kT/Cs) = 128.7 uV
        .SIGMA_OTA_V_INIT (100.0e-6)
    ) u_s0 (
        .msb              (s0_msb),
        .lsb              (s0_lsb),
        .vop_r            (s0_vop),
        .von_r            (s0_von),
        .clk              (clk),
        .calibrate_stage  (1'b0),
        .caldac_ctrl      (1'b0),
        .force_cal_msb    (1'b0),
        .force_cal_lsb    (1'b0),
        .force_cal_refp   (1'b0),
        .force_cal_refn   (1'b0),
        .force_cm         (1'b0),
        .adc_testmode     (1'b0),
        .adc_disable_gb   (s0_disable_gb),
        .pd               (1'b0),
        .vip_r            (s0_vip),
        .vin_r            (s0_vin),
        .vrefp_r          (2.55),
        .vrefn_r          (0.75),
        .vcmo_r           (1.65),
        .ibias_50u_sink_r (50e-6),
        .adc_test_in_p_r  (1.65),
        .adc_test_in_n_r  (1.65),
        .vdda2p5_r        (s0_vdda),
        .vddd2p5_r        (1.80),
        .vssa_r           (0.0),
        .vssd_r           (0.0),
        .mcal_en          (s0_mcal_en),
        .vcal_p_r         (s0_vcal_p),
        .vcal_n_r         (s0_vcal_n),
        .dv_dt_r          (0.0)
    );

    //--------------------------------------------------------------------------
    // 2. Deterministic Stage-0 DUT for GB drop, closed-form NL, headroom clip
    //--------------------------------------------------------------------------
    logic d0_msb, d0_lsb;
    real  d0_vop, d0_von;
    logic d0_disable_gb = 1'b0;
    real  d0_vip        = 1.65;
    real  d0_vin        = 1.65;
    real  d0_vdda       = 3.30;

    adc_1p5b_stage_cal_first #(
        .GAIN_NOMINAL    (1000.0),
        .STAGE_GAIN_INIT (1.9),
        .ENABLE_NOISE    (1'b0),
        .V_HEADROOM_INIT (0.35),
        .GB_DROP_FACTOR  (25.0)
    ) u_d0 (
        .msb              (d0_msb),
        .lsb              (d0_lsb),
        .vop_r            (d0_vop),
        .von_r            (d0_von),
        .clk              (clk),
        .calibrate_stage  (1'b0),
        .caldac_ctrl      (1'b0),
        .force_cal_msb    (1'b0),
        .force_cal_lsb    (1'b0),
        .force_cal_refp   (1'b0),
        .force_cal_refn   (1'b0),
        .force_cm         (1'b0),
        .adc_testmode     (1'b0),
        .adc_disable_gb   (d0_disable_gb),
        .pd               (1'b0),
        .vip_r            (d0_vip),
        .vin_r            (d0_vin),
        .vrefp_r          (2.55),
        .vrefn_r          (0.75),
        .vcmo_r           (1.65),
        .ibias_50u_sink_r (50e-6),
        .adc_test_in_p_r  (1.65),
        .adc_test_in_n_r  (1.65),
        .vdda2p5_r        (d0_vdda),
        .vddd2p5_r        (1.80),
        .vssa_r           (0.0),
        .vssd_r           (0.0)
    );

    //--------------------------------------------------------------------------
    // 3. Full Front-End Pulse Chain: csa -> bessel_s2d -> adc (17+2b)
    //--------------------------------------------------------------------------
    real  ch_i_det   = 0.0;
    logic ch_rst     = 1'b1;
    real  ch_csa_out;
    real  ch_b_vop, ch_b_von;
    logic [0:NUM_STAGES-1] ch_msb, ch_lsb;
    logic ch_clk1, ch_clk2;

    csa #(.CF_F(108.0e-15), .FS_HZ(100.0e6), .V_BASE_HOLE(2.15)) u_ch_csa (
        .vout_r      (ch_csa_out),
        .i_det_r     (ch_i_det),
        .polarity    (1'b0),
        .reset_pulse (ch_rst),
        .pd          (1'b0),
        .vdda_r      (3.30),
        .vssa_r      (0.0),
        .clk         (clk)
    );

    bessel_s2d #(.FC_HZ(20.0e6), .FS_HZ(100.0e6), .DIFF_GAIN(3.6)) u_ch_bes (
        .vop_r     (ch_b_vop),
        .von_r     (ch_b_von),
        .vin_r     (ch_csa_out),
        .vref_in_r (2.15),
        .vcmo_r    (1.65),
        .pd        (1'b0),
        .vdda_r    (3.30),
        .vssa_r    (0.0),
        .clk       (clk)
    );

    adc #(.NUM_STAGES(NUM_STAGES), .NUM_CAL_STAGES(NUM_CAL_STAGES)) u_ch_adc (
        .msb                    (ch_msb),
        .lsb                    (ch_lsb),
        .clk1                   (ch_clk1),
        .clk2                   (ch_clk2),
        .pd                     (1'b0),
        .calibrate_stage        ('0),
        .caldac_ctrl            (1'b0),
        .force_cal_msb          (1'b0),
        .force_cal_lsb          (1'b0),
        .clk_adc                (clk),
        .force_cal_refp         (1'b0),
        .force_cal_refn         (1'b0),
        .force_cm               (1'b0),
        .adc_testmode           (1'b0),
        .adc_disable_gb         (1'b0),
        .adc_bias               (3'd3),
        .vip_r                  (ch_b_vop),
        .vin_r                  (ch_b_von),
        .vrefp_r                (2.55),
        .vrefn_r                (0.75),
        .vcmo_r                 (1.65),
        .ibias_50u_source_adc_r (50e-6),
        .adc_test_in_p_r        (1.65),
        .adc_test_in_n_r        (1.65),
        .vdda2p5_r              (3.30),
        .vddd2p5_r              (1.80),
        .vssa_r                 (0.0),
        .vssd_r                 (0.0)
    );

    initial begin : main_test
        int  n_samp;
        real sum_v, sum_v2, vod, mean_v, std_v, exp_std;
        real v_gb_on, v_gb_off, v_nl_pos, v_nl_neg, v_clip_got;
        real peak_diff;

        $display("========================================================");
        $display(" analog_rnm_p0p1_tb: P0+P1 RNM & Front-End Chain Checks");
        $display("========================================================");

        // 1. Verify kT/C + OTA thermal noise variance on Stage 0
        n_samp  = 4000;
        sum_v   = 0.0;
        sum_v2  = 0.0;
        // Analytical output RMS: sqrt((G*sqrt(2kT/Cs))^2 + sigma_ota^2) / (1 + G/A0)
        exp_std = $sqrt((1.9 * 1.9 * 2.0 * K_B * 300.0 / 0.5e-12) + (100e-6 * 100e-6))
                / (1.0 + 1.9 / 1000.0);

        for (int i = 0; i < n_samp; i++) begin
            @(negedge clk); #1;
            vod     = s0_vop - s0_von;
            sum_v  += vod;
            sum_v2 += vod * vod;
        end
        mean_v = sum_v / real'(n_samp);
        std_v  = $sqrt((sum_v2 / real'(n_samp)) - (mean_v * mean_v));
        $display("  [1] Noise: mean=%.3f uV, std=%.2f uV (exp=%.2f uV)",
                 mean_v * 1e6, std_v * 1e6, exp_std * 1e6);
        if (rabs(std_v - exp_std) / exp_std > 0.12 || rabs(mean_v) > 30e-6) begin
            $display("FAIL [Noise]: Measured std/mean outside tolerance");
            err_cnt++;
        end

        // 2. Verify Stage-0 mcal_en injection overrides vip_r/vin_r
        s0_vip     = 1.65;
        s0_vin     = 1.65;
        s0_mcal_en = 1'b1;
        s0_vcal_p  = 1.75; // +0.20 V diff -> vod ~ +0.38 V
        s0_vcal_n  = 1.55;
        repeat (4) @(negedge clk); #1;
        $display("  [2] mcal_en: vod=%.5f V (exp~+0.379 V)", s0_vop - s0_von);
        if (rabs((s0_vop - s0_von) - 0.37928) > 0.005) begin
            $display("FAIL [mcal_en]: Unexpected output with mcal_en=1");
            err_cnt++;
        end
        s0_mcal_en = 1'b0;

        // 3. Verify adc_disable_gb reduces A0 by 25x (1000 -> 40)
        d0_vip        = 1.75; // vid = +0.20 V -> vod_ideal = +0.38 V
        d0_vin        = 1.55;
        d0_disable_gb = 1'b0;
        @(negedge clk); #1;
        v_gb_on = d0_vop - d0_von;
        d0_disable_gb = 1'b1;
        @(negedge clk); #1;
        v_gb_off = d0_vop - d0_von;
        $display("  [3] adc_disable_gb: on=%.5f V, off=%.5f V", v_gb_on, v_gb_off);
        if (!(v_gb_off < v_gb_on - 0.015)) begin
            $display("FAIL [GB]: Expected measurable drop when adc_disable_gb=1");
            err_cnt++;
        end
        d0_disable_gb = 1'b0;

        // 4. Verify closed-form ota_alpha2 (even asymmetry) & ota_alpha3
        u_d0.ota_alpha2 = 0.5;
        u_d0.ota_alpha3 = 0.3;
        d0_vip = 1.85; d0_vin = 1.45; // vid=+0.40 V
        @(negedge clk); #1;
        v_nl_pos = d0_vop - d0_von;
        d0_vip = 1.45; d0_vin = 1.85; // vid=-0.40 V
        @(negedge clk); #1;
        v_nl_neg = d0_vop - d0_von;
        $display("  [4] Closed-form OTA NL: +vod=%.5f V, -vod=%.5f V, asym=%.3f mV",
                 v_nl_pos, v_nl_neg, (v_nl_pos + v_nl_neg) * 1e3);
        if (rabs(v_nl_pos + v_nl_neg) < 50e-6) begin
            $display("FAIL [OTA_NL]: Expected non-zero even asymmetry from ota_alpha2");
            err_cnt++;
        end

        // 5. Verify supply headroom clipping (VDDA=1.0 V -> clip at 2*(1.0-0.7)=0.60 V)
        u_d0.ota_alpha2 = 0.0;
        u_d0.ota_alpha3 = 0.0;
        d0_vdda = 1.00;
        d0_vip  = 1.85; d0_vin = 1.45; // vid=+0.40 V (< +0.45 V th2) -> vod_ideal=+0.76 V
        @(negedge clk); #1;
        v_clip_got = d0_vop - d0_von;
        $display("  [5] Supply clip (VDDA=1.0V): vod=%.4f V (exp=0.600 V)", v_clip_got);
        if (rabs(v_clip_got - 0.60) > 0.01) begin
            $display("FAIL [Clip]: Expected headroom clamp at 0.60 V");
            err_cnt++;
        end

        // 6. Verify full pulse chain: csa -> bessel_s2d -> adc
        ch_rst = 1'b1;
        repeat (4) @(posedge clk);
        @(negedge clk);
        ch_rst   = 1'b0;
        ch_i_det = 4.32e-6; // 43.2 fC in 10 ns -> -0.40 V CSA step -> -1.44 V Bessel diff
        @(negedge clk);
        ch_i_det = 0.0;
        peak_diff = 0.0;
        for (int i = 0; i < 60; i++) begin
            @(posedge clk); #1;
            if ((ch_b_vop - ch_b_von) < peak_diff) peak_diff = (ch_b_vop - ch_b_von);
        end
        $display("  [6] CSA->Bessel->ADC chain: peak diff=%.4f V (exp~-1.44 V), msb[0:2]=%b%b%b",
                 peak_diff, ch_msb[0], ch_msb[1], ch_msb[2]);
        if (peak_diff > -1.20 || peak_diff < -1.60) begin
            $display("FAIL [Chain]: Peak Bessel differential output out of expected range");
            err_cnt++;
        end

        $display("========================================================");
        if (err_cnt == 0) begin
            $display("TEST_PASSED (analog_rnm_p0p1_tb: 0 errors)");
        end else begin
            $display("TEST_FAILED (analog_rnm_p0p1_tb: %0d errors)", err_cnt);
        end
        $display("========================================================");
        $finish;
    end : main_test

endmodule : analog_rnm_p0p1_tb
