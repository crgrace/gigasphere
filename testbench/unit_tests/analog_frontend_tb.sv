//==============================================================================
// Testbench: analog_frontend_tb
// Description: Self-checking unit testbench for csa, bessel_s2d, input_mux,
//              input_buffer, refgen_cmos, and refgen_bjt real-number models
//              updated for TSMC 180nm MS G (3.3 V / 1.8 V, 3.6 V_pp,diff).
//              (sha.sv removed — no SHA in the new chip architecture.)
//==============================================================================
module analog_frontend_tb;
    timeunit 1ns;
    timeprecision 10ps;

    localparam real TOL = 1e-4;
    int err_cnt = 0;

    logic clk = 1'b0;
    always #5 clk = ~clk; // 100 MHz

    //--------------------------------------------------------------------------
    // DUT 1: csa (HPGe Charge-Sensitive Amplifier)
    //--------------------------------------------------------------------------
    real  csa_i_det   = 0.0;
    logic csa_pol     = 1'b0; // 0: hole (2.15 V baseline)
    logic csa_rst     = 1'b0;
    logic csa_pd      = 1'b0;
    real  csa_vout;

    csa #(
        .CF_F        (108.0e-15),
        .RF_OHM      (100.0e6),
        .FS_HZ       (100.0e6),
        .GBW_HZ      (80.0e6),
        .V_BASE_HOLE (2.15),
        .V_BASE_ELEC (1.15)
    ) u_csa (
        .vout_r      (csa_vout),
        .i_det_r     (csa_i_det),
        .polarity    (csa_pol),
        .reset_pulse (csa_rst),
        .pd          (csa_pd),
        .vdda_r      (3.30),
        .vssa_r      (0.0),
        .clk         (clk)
    );

    //--------------------------------------------------------------------------
    // DUT 2: bessel_s2d (4th-order Bessel LPF + S2D)
    //--------------------------------------------------------------------------
    real  bes_vin     = 2.15;
    real  bes_vref_in = 2.15;
    logic bes_pd      = 1'b0;
    real  bes_vop, bes_von;

    bessel_s2d #(
        .FC_HZ     (20.0e6),
        .FS_HZ     (100.0e6),
        .DIFF_GAIN (3.6)
    ) u_bessel (
        .vop_r     (bes_vop),
        .von_r     (bes_von),
        .vin_r     (bes_vin),
        .vref_in_r (bes_vref_in),
        .vcmo_r    (1.65),
        .pd        (bes_pd),
        .vdda_r    (3.30),
        .vssa_r    (0.0),
        .clk       (clk)
    );

    //--------------------------------------------------------------------------
    // DUT 3: input_mux (3.6 V_pp,diff rails)
    //--------------------------------------------------------------------------
    real        mux_vop, mux_von;
    logic [7:0] sha_sel = 8'h01;
    logic       mux_frefp = 1'b0, mux_frefn = 1'b0, mux_fcm = 1'b0;
    logic       mux_sync = 1'b0, mux_test = 1'b0;
    real        mux_vip [7:0];
    real        mux_vin [7:0];

    input_mux u_mux (
        .vop_r           (mux_vop),
        .von_r           (mux_von),
        .sha_select      (sha_sel),
        .force_refp      (mux_frefp),
        .force_refn      (mux_frefn),
        .force_cm        (mux_fcm),
        .adc_sync_mode   (mux_sync),
        .adc_test_mode   (mux_test),
        .vrefp_r         (2.55),
        .vrefn_r         (0.75),
        .vcmi_r          (1.65),
        .adc_test_in_p_r (1.85),
        .adc_test_in_n_r (1.45),
        .vip_r           (mux_vip),
        .vin_r           (mux_vin)
    );

    //--------------------------------------------------------------------------
    // DUT 4: input_buffer (3.3 V domain)
    //--------------------------------------------------------------------------
    real  buf_outp [1:4];
    real  buf_outn [1:4];
    real  buf_inp  [1:4];
    real  buf_inn  [1:4];
    logic sdc_pd = 1'b1;
    logic db_pd  = 1'b0;

    input_buffer #(.NUM_CH(4)) u_buf (
        .outp     (buf_outp),
        .outn     (buf_outn),
        .inp      (buf_inp),
        .inn      (buf_inn),
        .ili_bjt  (200e-6),
        .ilo_bjt  (200e-6),
        .ili_cmos (200e-6),
        .ilo_cmos (200e-6),
        .sdc_vcm  (1.65),
        .db_vcm   (1.65),
        .ctrl     (4'b0),
        .sdc_pd   (sdc_pd),
        .db_pd    (db_pd),
        .vdd      (3.30),
        .gnd      (0.0)
    );

    //--------------------------------------------------------------------------
    // DUT 5 & 6: refgen_bjt -> refgen_cmos (TSMC 180nm MS G, 3.3 V)
    //--------------------------------------------------------------------------
    real        vrefn_bjt, vrefp_bjt, vcmi_bjt, vcmo_bjt;
    real        ibuff1_bjt, ibuff0_bjt, vdac1_bjt, vdac0_bjt;
    real        iadc1_bjt, iadc0_bjt, isha1_bjt, isha0_bjt;
    real        irefbuf_bjt [1:0];
    real        vbgr_bjt, vref_bjt, vmon_bjt, isink_bjt, isrc_bjt, vref_ext_bjt;

    real        vrefp_unbuf, vrefn_unbuf, vcmo_unbuf, vcmi_unbuf;
    real        ibgr_cmos, isha0_cmos, isha1_cmos, iadc0_cmos, iadc1_cmos;
    real        irefbuf_cmos [1:0];
    real        ise0_cmos, ise1_cmos, idiff0_cmos, idiff1_cmos;
    real        rbias_ext, vmon_cmos, imon_cmos, ivdac0_cmos, ivdac1_cmos;

    logic       bgr_sel   = 1'b1;
    logic       ext_bgr   = 1'b0;
    logic [1:0] iref_sel  = 2'b01;
    logic [2:0] imon_sel  = 3'b000;
    real        vdda_ref  = 3.30;
    real        vbgr_pin  = 1.25;

    refgen_bjt u_ref_bjt (
        .vrefn_bjt_ext                      (vrefn_bjt),
        .vrefp_bjt_ext                      (vrefp_bjt),
        .vcmi_bjt_ext                       (vcmi_bjt),
        .vcmo_bjt_ext                       (vcmo_bjt),
        .ibias_200u_source_bjt_ibuff1       (ibuff1_bjt),
        .ibias_200u_source_bjt_ibuff0       (ibuff0_bjt),
        .ibias_200u_source_bjt_vdac1        (vdac1_bjt),
        .ibias_200u_source_bjt_vdac0        (vdac0_bjt),
        .ibias_50u_sink_adc1_bjt_ext        (iadc1_bjt),
        .ibias_50u_sink_adc0_bjt_ext        (iadc0_bjt),
        .ibias_50u_sink_sha1_bjt_ext        (isha1_bjt),
        .ibias_50u_sink_sha0_bjt_ext        (isha0_bjt),
        .ibias_250u_sink_refbuffers_bjt_ext (irefbuf_bjt),
        .vbgr_bjt_ext                       (vbgr_bjt),
        .vref_bjt_ext                       (vref_bjt),
        .voltage_monitor                    (vmon_bjt),
        .isink_monitor                      (isink_bjt),
        .isource_monitor                    (isrc_bjt),
        .vref_ext                           (vref_ext_bjt),
        .external_bgr                       (ext_bgr),
        .i_diff_buff_0_ctrl                 (8'd100),
        .i_diff_buff_1_ctrl                 (8'd100),
        .i_vdac_0_ctrl                      (8'd100),
        .i_vdac_1_ctrl                      (8'd100),
        .ref_monitor                        (16'h0004), // vrefp
        .ref_powerdown                      (12'h000),
        .vcmi_ctrl                          (8'd169),   // ~1.65 V
        .vcmi_offset                        (2'b00),
        .vcmo_ctrl                          (8'd169),   // ~1.65 V
        .vcmo_offset                        (2'b00),
        .vrefn_ctrl                         (8'd56),    // ~0.75 V
        .vrefn_offset                       (2'b00),
        .vrefp_ctrl                         (8'd250),   // ~2.55 V
        .vrefp_offset                       (2'b01),
        .vdda2p5                            (vdda_ref),
        .vsub                               (0.0),
        .vbgr_ext_in                        (vbgr_pin)
    );

    refgen_cmos u_ref_cmos (
        .vrefp_unbuffered                (vrefp_unbuf),
        .vrefn_unbuffered                (vrefn_unbuf),
        .vcmo_unbuffered                 (vcmo_unbuf),
        .vcmi_unbuffered                 (vcmi_unbuf),
        .ibias_50u_source_bgr            (ibgr_cmos),
        .ibias_50u_sink_sha0             (isha0_cmos),
        .ibias_50u_sink_sha1             (isha1_cmos),
        .ibias_50u_sink_adc0             (iadc0_cmos),
        .ibias_50u_sink_adc1             (iadc1_cmos),
        .ibias_250u_sink_ref_buffers     (irefbuf_cmos),
        .ibias_200u_source_se0           (ise0_cmos),
        .ibias_200u_source_se1           (ise1_cmos),
        .ibias_200u_source_diff0         (idiff0_cmos),
        .ibias_200u_source_diff1         (idiff1_cmos),
        .r_bias_ext                      (rbias_ext),
        .vmonitor_out                    (vmon_cmos),
        .imonitor_out                    (imon_cmos),
        .ibias_200u_source_vdac0         (ivdac0_cmos),
        .ibias_200u_source_vdac1         (ivdac1_cmos),
        .ibias_250u_sink_ref_buffers_ext (irefbuf_bjt),
        .ibias_50u_sink_sha0_ext         (isha0_bjt),
        .ibias_50u_sink_sha1_ext         (isha1_bjt),
        .ibias_50u_sink_adc0_ext         (iadc0_bjt),
        .ibias_50u_sink_adc1_ext         (iadc1_bjt),
        .vbgr_ext                        (vbgr_bjt),
        .vrefp_ext                       (vrefp_bjt),
        .vrefn_ext                       (vrefn_bjt),
        .vcmi_ext                        (vcmi_bjt),
        .vcmo_ext                        (vcmo_bjt),
        .vmonitor5                       (0.5),
        .vmonitor6                       (0.6),
        .vmonitor7                       (0.7),
        .imonitor7                       (70e-6),
        .i_sha0_readback                 (51e-6),
        .i_sha1_readback                 (52e-6),
        .i_adc0_readback                 (53e-6),
        .i_adc1_readback                 (54e-6),
        .i_ref_readback                  (55e-6),
        .bgr_select_1p2                  (bgr_sel),
        .i_diff_buff_0_cmos_1p2          (6'd39),
        .i_diff_buff_1_cmos_1p2          (6'd39),
        .i_se_buff_0_cmos_1p2            (6'd39),
        .i_se_buff_1_cmos_1p2            (6'd39),
        .imonitor_enable_1p2             (1'b1),
        .imonitor_select_1p2             (imon_sel),
        .iref_sel_1p2                    (iref_sel),
        .vcmi_ctrl_cmos_1p2              (8'd143), // 1.65 V
        .vcmo_ctrl_cmos_1p2              (8'd143), // 1.65 V
        .vmonitor_enable_1p2             (1'b1),
        .vmonitor_select_1p2             (3'b011), // vrefp
        .vrefn_ctrl_cmos_1p2             (8'd65),  // 0.75 V
        .vrefp_ctrl_cmos_1p2             (8'd221), // 2.55 V
        .vt_iref_trim_ctrl_1p2           (3'd3),   // 35u + 15u = 50u
        .vt_kickstart_1p2                (1'b0),
        .vdda                            (vdda_ref),
        .vssa                            (0.0)
    );

    function automatic real abs_real(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    task automatic check_real(input string label, input real got, input real exp, input real tol);
        if (abs_real(got - exp) > tol) begin
            $error("FAIL [%s]: got=%0.6f, expected=%0.6f (tol=%0.6f)", label, got, exp, tol);
            err_cnt++;
        end
    endtask

    initial begin
        // 1. Test CSA: reset, hole charge integration (Q = 54 fC -> -0.50 V on 108 fF)
        csa_rst = 1'b1;
        repeat (4) @(posedge clk); #1;
        check_real("csa_hole_base", csa_vout, 2.15, TOL);
        @(negedge clk);
        csa_rst   = 1'b0;
        csa_i_det = 5.4e-6; // Over 10 ns = 54 fC -> dV = -0.50 V
        @(negedge clk);
        csa_i_det = 0.0;
        repeat (20) @(posedge clk); #1;
        // Over 200 ns with tau_f = 10.8 us (100 MOhm * 108 fF), decay is 0.9817 (-0.491 V)
        check_real("csa_hole_step", csa_vout, 1.659, 5e-3);

        // Electron mode (baseline 1.15 V, rising step)
        @(negedge clk);
        csa_pol = 1'b1; csa_rst = 1'b1;
        repeat (2) @(posedge clk); #1;
        check_real("csa_elec_base", csa_vout, 1.15, TOL);
        @(negedge clk);
        csa_rst   = 1'b0;
        csa_i_det = 5.4e-6;
        @(negedge clk);
        csa_i_det = 0.0;
        repeat (20) @(posedge clk); #1;
        check_real("csa_elec_step", csa_vout, 1.641, 5e-3);

        // 2. Test bessel_s2d: unity DC filter * 3.6 V/V S2D gain (A0=1000 -> 0.99641x)
        bes_vref_in = 2.15;
        bes_vin     = 2.15 - 0.25; // -0.25 V step -> -0.90 / (1 + 3.6/1000) = -0.89677 V
        repeat (40) @(posedge clk); #1;
        check_real("bes_dc_vod", bes_vop - bes_von, -0.90 / (1.0 + 3.6 / 1000.0), 2e-3);
        check_real("bes_dc_vcm", 0.5 * (bes_vop + bes_von), 1.65, TOL);
        bes_pd = 1'b1;
        repeat (2) @(posedge clk); #1;
        check_real("bes_pd_vod", bes_vop - bes_von, 0.0, TOL);

        // 3. Test input_mux (3.6 V_pp,diff -> VREFP-VREFN = 1.80 V)
        for (int i = 0; i < 8; i++) begin
            mux_vip[i] = 1.65 + 0.05 * real'(i);
            mux_vin[i] = 1.65 - 0.05 * real'(i);
        end
        sha_sel = 8'h08; #1;
        check_real("mux_ch3", mux_vop - mux_von, 0.3, TOL);
        mux_frefp = 1'b1; #1; check_real("mux_frefp", mux_vop - mux_von,  1.8, TOL); mux_frefp = 1'b0;
        mux_frefn = 1'b1; #1; check_real("mux_frefn", mux_vop - mux_von, -1.8, TOL); mux_frefn = 1'b0;
        mux_fcm   = 1'b1; #1; check_real("mux_fcm",   mux_vop - mux_von,  0.0, TOL); mux_fcm   = 1'b0;
        mux_sync  = 1'b1;
        sha_sel   = 8'h01; #1; check_real("mux_sync_ch0", mux_vop - mux_von,  1.8, TOL);
        sha_sel   = 8'h04; #1; check_real("mux_sync_ch2", mux_vop - mux_von, -1.8, TOL);
        sha_sel   = 8'h02; #1; check_real("mux_sync_ch1", mux_vop - mux_von,  0.0, TOL);
        mux_sync  = 1'b0;
        mux_test  = 1'b1; #1; check_real("mux_test",      mux_vop - mux_von,  0.4, TOL); mux_test = 1'b0;

        // 4. Test input_buffer (3.3 V domain around 1.65 V)
        for (int i = 1; i <= 4; i++) begin
            buf_inp[i] = 1.85;
            buf_inn[i] = 1.45;
        end
        sdc_pd = 1'b1; db_pd = 1'b0; #1;
        check_real("buf_diff_vod", buf_outp[1] - buf_outn[1], 0.4, TOL);
        check_real("buf_diff_vcm", 0.5 * (buf_outp[1] + buf_outn[1]), 1.65, TOL);
        sdc_pd = 1'b0; db_pd = 1'b1; #1;
        check_real("buf_se_vod",   buf_outp[1] - buf_outn[1], 0.4, TOL);
        sdc_pd = 1'b1; db_pd = 1'b1; #1;
        check_real("buf_bypass_p", buf_outp[1], 1.85, TOL);
        check_real("buf_bypass_n", buf_outn[1], 1.45, TOL);

        // 5. Test refgen_cmos & refgen_bjt (TSMC 180nm MS G 3.3 V + external BGR + brownout)
        #1;
        check_real("ref_cmos_vrefp", vrefp_unbuf, 2.55, 2e-3);
        check_real("ref_cmos_vrefn", vrefn_unbuf, 0.75, 2e-3);
        check_real("ref_cmos_vcmo",  vcmo_unbuf,  1.65, 2e-3);
        check_real("ref_cmos_vmon",  vmon_cmos,   vrefp_unbuf, TOL);
        check_real("ref_cmos_iadc0", iadc0_cmos,  50e-6, 1e-9);

        imon_sel = 3'b010; #1;
        check_real("ref_cmos_imon_sel", imon_cmos, 53e-6, 1e-9);

        bgr_sel = 1'b0; iref_sel = 2'b00; ext_bgr = 1'b1; vbgr_pin = 1.25; #1;
        check_real("ref_bjt_vrefp_mux", vrefp_unbuf, vrefp_bjt, TOL);
        check_real("ref_bjt_vrefp_val", vrefp_bjt,   2.55, 2e-2);
        check_real("ref_bjt_vrefn_val", vrefn_bjt,   0.75, 2e-2);
        check_real("ref_bjt_vcmo_val",  vcmo_bjt,    1.65, 2e-2);
        check_real("ref_bjt_ext_bgr",   vbgr_bjt,    1.25, TOL);

        // Brownout floor check (< 2.7 V -> collapse to 0.0 V)
        vdda_ref = 2.0; #1;
        check_real("ref_brownout_cmos", vrefp_unbuf, 0.0, TOL);
        check_real("ref_brownout_bjt",  vrefp_bjt,   0.0, TOL);

        if (err_cnt == 0) begin
            $display("analog_frontend_tb: CSA, Bessel-S2D, mux, buffer, and 3.3V refgen checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : analog_frontend_tb
