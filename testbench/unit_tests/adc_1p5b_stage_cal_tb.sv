//==============================================================================
// Testbench: adc_1p5b_stage_cal_tb
// Description: Self-checking unit testbench for adc_1p5b_stage,
//              adc_1p5b_stage_cal, and adc_1p5b_stage_cal_first.
//==============================================================================
module adc_1p5b_stage_cal_tb;
    timeunit 1ns;
    timeprecision 10ps;

    localparam real VREFP = 2.55;
    localparam real VREFN = 0.75;
    localparam real VREFD = VREFP - VREFN;  // 1.8 V -> 3.6 V_pp,diff
    localparam real VCMO  = 1.65;
    localparam real TOL   = 1e-6;

    int err_cnt = 0;

    // Shared clock & supply rails
    logic clk = 1'b0;
    always #5 clk = ~clk;

    real vdda = 3.3;
    real vddd = 1.8;
    real vssa = 0.0;
    real vssd = 0.0;

    //--------------------------------------------------------------------------
    // DUT 1: adc_1p5b_stage (uncalibrated backend)
    //--------------------------------------------------------------------------
    logic be_msb, be_lsb;
    real  be_vop, be_von;
    real  be_vip = VCMO, be_vin = VCMO;

    adc_1p5b_stage #(
        .GAIN_NOMINAL (1.0e9)  // Effectively infinite gain for exact ideal check
    ) u_be_stage (
        .msb            (be_msb),
        .lsb            (be_lsb),
        .vop_r          (be_vop),
        .von_r          (be_von),
        .clk            (clk),
        .adc_disable_gb (1'b0),
        .vip_r          (be_vip),
        .vin_r          (be_vin),
        .vrefp_r        (VREFP),
        .vrefn_r        (VREFN),
        .vcmo_r         (VCMO),
        .vbias1_r       (0.2),
        .vbias2_r       (0.2),
        .vbias3_r       (0.2),
        .vbias4_r       (0.2),
        .vbias5_r       (0.2),
        .vbias6_r       (0.2),
        .vdda2p5_r      (vdda),
        .vddd2p5_r      (vddd),
        .vssa_r         (vssa),
        .vssd_r         (vssd)
    );

    //--------------------------------------------------------------------------
    // DUT 2: adc_1p5b_stage_cal (calibratable front-end stage)
    //--------------------------------------------------------------------------
    logic cal_msb, cal_lsb;
    real  cal_vop, cal_von;
    logic cal_en = 1'b0;
    logic cal_dac = 1'b0;
    logic cal_fmsb = 1'b0;
    logic cal_flsb = 1'b0;
    logic cal_pd = 1'b0;
    real  cal_vip = VCMO, cal_vin = VCMO;

    adc_1p5b_stage_cal #(
        .GAIN_NOMINAL (2000.0),
        .CAP_MM_INIT  (0.02)
    ) u_cal_stage (
        .msb              (cal_msb),
        .lsb              (cal_lsb),
        .vop_r            (cal_vop),
        .von_r            (cal_von),
        .clk              (clk),
        .adc_disable_gb   (1'b0),
        .calibrate_stage  (cal_en),
        .caldac_ctrl      (cal_dac),
        .force_cal_msb    (cal_fmsb),
        .force_cal_lsb    (cal_flsb),
        .pd               (cal_pd),
        .vip_r            (cal_vip),
        .vin_r            (cal_vin),
        .vrefp_r          (VREFP),
        .vrefn_r          (VREFN),
        .vcmo_r           (VCMO),
        .ibias_50u_sink_r (50e-6),
        .vdda2p5_r        (vdda),
        .vddd2p5_r        (vddd),
        .vssa_r           (vssa),
        .vssd_r           (vssd)
    );

    //--------------------------------------------------------------------------
    // DUT 3: adc_1p5b_stage_cal_first (Stage 0 with input forcing)
    //--------------------------------------------------------------------------
    logic s0_msb, s0_lsb;
    real  s0_vop, s0_von;
    logic s0_cal_en = 1'b0;
    logic s0_cal_dac = 1'b0;
    logic s0_fmsb = 1'b0;
    logic s0_flsb = 1'b0;
    logic s0_frefp = 1'b0;
    logic s0_frefn = 1'b0;
    logic s0_fcm = 1'b0;
    logic s0_test = 1'b0;
    logic s0_pd = 1'b0;
    real  s0_vip = VCMO, s0_vin = VCMO;
    real  s0_testp = VCMO, s0_testn = VCMO;

    adc_1p5b_stage_cal_first #(
        .GAIN_NOMINAL (1.0e9)
    ) u_first_stage (
        .msb              (s0_msb),
        .lsb              (s0_lsb),
        .vop_r            (s0_vop),
        .von_r            (s0_von),
        .clk              (clk),
        .calibrate_stage  (s0_cal_en),
        .caldac_ctrl      (s0_cal_dac),
        .force_cal_msb    (s0_fmsb),
        .force_cal_lsb    (s0_flsb),
        .force_cal_refp   (s0_frefp),
        .force_cal_refn   (s0_frefn),
        .force_cm         (s0_fcm),
        .adc_testmode     (s0_test),
        .adc_disable_gb   (1'b0),
        .pd               (s0_pd),
        .vip_r            (s0_vip),
        .vin_r            (s0_vin),
        .vrefp_r          (VREFP),
        .vrefn_r          (VREFN),
        .vcmo_r           (VCMO),
        .ibias_50u_sink_r (50e-6),
        .adc_test_in_p_r  (s0_testp),
        .adc_test_in_n_r  (s0_testn),
        .vdda2p5_r        (vdda),
        .vddd2p5_r        (vddd),
        .vssa_r           (vssa),
        .vssd_r           (vssd)
    );

    //--------------------------------------------------------------------------
    // Helper tasks
    //--------------------------------------------------------------------------
    function automatic real abs_real(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    task automatic check_real(input string label, input real got, input real exp, input real tol);
        if (abs_real(got - exp) > tol) begin
            $error("FAIL [%s]: got=%0.6f, expected=%0.6f (diff=%0.6f > %0.6f)",
                   label, got, exp, got - exp, tol);
            err_cnt++;
        end
    endtask

    task automatic check_bits(input string label, input logic [1:0] got, input logic [1:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=%b, expected=%b", label, got, exp);
            err_cnt++;
        end
    endtask

    task automatic step_clock();
        @(posedge clk);
        @(negedge clk);
        #1;
    endtask

    //--------------------------------------------------------------------------
    // Test Sequence
    //--------------------------------------------------------------------------
    initial begin
        real vod_got, vod_00, vod_01, vod_10, expected_step;
        real denom;
        real vod_lin, vod_nl_pos, vod_nl_neg, vod_ideal_nl, a_eff_chk, residual;

        // 1. Test adc_1p5b_stage (G=1.9) across all 3 regions, exact boundaries, & clamping
        // Region 00: vid = -0.4*VREFD (< -0.25*VREFD) -> vod = 1.9*(-0.4*VREFD) + 0.95*VREFD = +0.19*VREFD
        be_vip = VCMO - 0.2 * VREFD; be_vin = VCMO + 0.2 * VREFD;
        step_clock();
        check_bits("be_region_00", {be_msb, be_lsb}, 2'b00);
        check_real("be_vod_00", be_vop - be_von, 0.19 * VREFD, TOL);
        check_real("be_vcm_00", (be_vop + be_von) / 2.0, VCMO, TOL);

        // Exact lower boundary: vid = -vrefd/4 -> region 01, vod = -0.475*VREFD
        // (+1e-12 avoids IEEE-754 rounding of 1.65-0.225-1.875 to -0.45 - 2e-16)
        be_vip = VCMO - 0.125 * VREFD + 1e-12; be_vin = VCMO + 0.125 * VREFD;
        step_clock();
        check_bits("be_boundary_vth1", {be_msb, be_lsb}, 2'b01);
        check_real("be_vod_vth1", be_vop - be_von, -0.475 * VREFD, TOL);

        // Region 01 center: vid = 0.0 V -> vod = 0.0 V
        be_vip = VCMO; be_vin = VCMO;
        step_clock();
        check_bits("be_region_01", {be_msb, be_lsb}, 2'b01);
        check_real("be_vod_01", be_vop - be_von, 0.0, TOL);

        // Exact upper boundary: vid = +vrefd/4 -> region 10, vod = -0.475*VREFD
        be_vip = VCMO + 0.125 * VREFD + 1e-12; be_vin = VCMO - 0.125 * VREFD;
        step_clock();
        check_bits("be_boundary_vth2", {be_msb, be_lsb}, 2'b10);
        check_real("be_vod_vth2", be_vop - be_von, -0.475 * VREFD, TOL);

        // Region 10: vid = +0.4*VREFD -> vod = -0.19*VREFD
        be_vip = VCMO + 0.2 * VREFD; be_vin = VCMO - 0.2 * VREFD;
        step_clock();
        check_bits("be_region_10", {be_msb, be_lsb}, 2'b10);
        check_real("be_vod_10", be_vop - be_von, -0.19 * VREFD, TOL);

        // Saturation clamp: vid = +1.33*VREFD -> clamped to +VREFD
        be_vip = VCMO + 0.665 * VREFD; be_vin = VCMO - 0.665 * VREFD;
        step_clock();
        check_bits("be_clamp_hi", {be_msb, be_lsb}, 2'b10);
        check_real("be_vod_clamp_hi", be_vop - be_von, VREFD, TOL);

        // 2. Test adc_1p5b_stage_cal calibration mode with G=1.9, cap_mm=0.02, A=2000
        denom         = 1.0 + 1.9 / 2000.0;
        expected_step = ((0.95 + 0.02 / 2.0) * VREFD) / denom;

        cal_en   = 1'b1;
        cal_dac  = 1'b0;  // inject vth1 = -vrefd/4
        cal_fmsb = 1'b0; cal_flsb = 1'b0;
        step_clock();
        check_bits("cal_w0_00_bits", {cal_msb, cal_lsb}, 2'b00);
        vod_00 = cal_vop - cal_von;

        cal_fmsb = 1'b0; cal_flsb = 1'b1;
        step_clock();
        check_bits("cal_w0_01_bits", {cal_msb, cal_lsb}, 2'b01);
        vod_01 = cal_vop - cal_von;

        check_real("cal_w0_step", vod_00 - vod_01, expected_step, TOL);

        cal_dac  = 1'b1;  // inject vth2 = +vrefd/4
        cal_fmsb = 1'b0; cal_flsb = 1'b1;
        step_clock();
        check_bits("cal_w2_01_bits", {cal_msb, cal_lsb}, 2'b01);
        vod_01 = cal_vop - cal_von;

        cal_fmsb = 1'b1; cal_flsb = 1'b0;
        step_clock();
        check_bits("cal_w2_10_bits", {cal_msb, cal_lsb}, 2'b10);
        vod_10 = cal_vop - cal_von;

        check_real("cal_w2_step", vod_01 - vod_10, expected_step, TOL);

        // Power-down check
        cal_pd = 1'b1;
        step_clock();
        check_real("cal_pd_vop", cal_vop, 0.0, TOL);
        check_real("cal_pd_von", cal_von, 0.0, TOL);
        cal_pd = 1'b0;
        cal_en = 1'b0;

        // 3. Test adc_1p5b_stage_cal_first input forcing modes (with cal_en=0, G=1.9)
        // force_cal_refp -> vid = +VREFD -> decision 10, vod = 1.9*VREFD - 0.95*VREFD = +0.95*VREFD
        s0_vip = VCMO; s0_vin = VCMO;
        s0_frefp = 1'b1;
        step_clock();
        check_bits("s0_frefp_bits", {s0_msb, s0_lsb}, 2'b10);
        check_real("s0_frefp_vod", s0_vop - s0_von, 0.95 * VREFD, TOL);
        s0_frefp = 1'b0;

        // force_cal_refn -> vid = -VREFD -> decision 00, vod = -1.9*VREFD + 0.95*VREFD = -0.95*VREFD
        s0_frefn = 1'b1;
        step_clock();
        check_bits("s0_frefn_bits", {s0_msb, s0_lsb}, 2'b00);
        check_real("s0_frefn_vod", s0_vop - s0_von, -0.95 * VREFD, TOL);
        s0_frefn = 1'b0;

        // force_cm -> differential 0 -> decision 01, vod = 0.0
        s0_vip = VCMO + 0.5; s0_vin = VCMO - 0.5;
        s0_fcm = 1'b1;
        step_clock();
        check_bits("s0_fcm_bits", {s0_msb, s0_lsb}, 2'b01);
        check_real("s0_fcm_vod", s0_vop - s0_von, 0.0, TOL);
        s0_fcm = 1'b0;

        // adc_testmode -> uses adc_test_in_p_r - adc_test_in_n_r = +VREFD/3 -> 10, vod = (1.9/3 - 0.95)*VREFD
        s0_testp = VCMO + VREFD / 6.0; s0_testn = VCMO - VREFD / 6.0;
        s0_test  = 1'b1;
        step_clock();
        check_bits("s0_test_bits", {s0_msb, s0_lsb}, 2'b10);
        vod_got = s0_vop - s0_von;
        check_real("s0_test_vod", vod_got, (1.9 / 3.0 - 0.95) * VREFD, TOL);
        s0_test  = 1'b0;

        // 4. Test quadratic OTA nonlinearity model on u_cal_stage (A0=500, drop=20 dB)
        u_cal_stage.a                = 500.0;
        u_cal_stage.cap_mm           = 0.0;
        u_cal_stage.ota_gain_drop_db = 20.0;
        cal_en                       = 1'b0;

        // Zero differential input -> zero residue
        cal_vip = VCMO; cal_vin = VCMO;
        step_clock();
        check_real("nl_zero_vod", cal_vop - cal_von, 0.0, TOL);

        // High swing: vid = +0.95*VREFD -> decision 10, vod_ideal = +0.855*VREFD
        cal_vip = VCMO + 0.475 * VREFD; cal_vin = VCMO - 0.475 * VREFD;
        step_clock();
        vod_nl_pos   = cal_vop - cal_von;
        vod_ideal_nl = 1.9 * (0.95 * VREFD) - 0.95 * VREFD;
        a_eff_chk    = 500.0 * (1.0 - 0.9 * ((vod_nl_pos / VREFD) * (vod_nl_pos / VREFD)));
        residual     = vod_nl_pos * (1.0 + 1.9 / a_eff_chk) - vod_ideal_nl;
        check_real("nl_high_implicit_eq", residual, 0.0, 1.0e-5);

        // Odd symmetry: vid = -0.95*VREFD -> vod(-vid) == -vod(+vid)
        cal_vip = VCMO - 0.475 * VREFD; cal_vin = VCMO + 0.475 * VREFD;
        step_clock();
        vod_nl_neg = cal_vop - cal_von;
        check_real("nl_odd_symmetry", vod_nl_neg, -vod_nl_pos, TOL);

        // Mid-region high swing: vid = +0.24*VREFD (01) -> vod_ideal = 1.9*0.24*VREFD
        cal_vip = VCMO + 0.12 * VREFD; cal_vin = VCMO - 0.12 * VREFD;
        step_clock();
        vod_got      = cal_vop - cal_von;
        vod_ideal_nl = 1.9 * (0.24 * VREFD);
        a_eff_chk    = 500.0 * (1.0 - 0.9 * ((vod_got / VREFD) * (vod_got / VREFD)));
        residual     = vod_got * (1.0 + 1.9 / a_eff_chk) - vod_ideal_nl;
        check_real("nl_mid_implicit_eq", residual, 0.0, 1.0e-5);

        // Compare against linear (drop_db = 0): nonlinear output must be strictly smaller
        u_cal_stage.ota_gain_drop_db = 0.0;
        cal_vip = VCMO + 0.475 * VREFD; cal_vin = VCMO - 0.475 * VREFD;
        step_clock();
        vod_lin = cal_vop - cal_von;
        if (vod_nl_pos >= vod_lin) begin
            $error("FAIL [nl_compression]: nonlinear=%0.6f not < linear=%0.6f", vod_nl_pos, vod_lin);
            err_cnt++;
        end

        // Restore defaults
        u_cal_stage.a      = 2000.0;
        u_cal_stage.cap_mm = 0.02;

        if (err_cnt == 0) begin
            $display("adc_1p5b_stage_cal_tb: all checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : adc_1p5b_stage_cal_tb
