//==============================================================================
// Testbench: analog_frontend_tb
// Description: Self-checking unit testbench for sha, input_mux, input_buffer,
//              refgen_cmos, and refgen_bjt real-number models.
//==============================================================================
module analog_frontend_tb;
    timeunit 1ns;
    timeprecision 10ps;

    localparam real TOL = 1e-6;
    int err_cnt = 0;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // DUT 1: sha
    //--------------------------------------------------------------------------
    real  sha_vop, sha_von;
    logic sha_pd = 1'b0;
    logic sha_se = 1'b0;
    real  sha_vip = 0.9, sha_vin = 0.9;

    sha u_sha (
        .vop_r        (sha_vop),
        .von_r        (sha_von),
        .sha_pd       (sha_pd),
        .sha_se_input (sha_se),
        .clk          (clk),
        .vip_r        (sha_vip),
        .vin_r        (sha_vin),
        .vcmi_r       (0.9),
        .vcmo_r       (1.2)
    );

    //--------------------------------------------------------------------------
    // DUT 2: input_mux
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
        .vrefp_r         (1.95),
        .vrefn_r         (0.45),
        .vcmi_r          (0.9),
        .adc_test_in_p_r (1.4),
        .adc_test_in_n_r (1.0),
        .vip_r           (mux_vip),
        .vin_r           (mux_vin)
    );

    //--------------------------------------------------------------------------
    // DUT 3: input_buffer
    //--------------------------------------------------------------------------
    real        buf_outp [1:4];
    real        buf_outn [1:4];
    real        buf_inp  [1:4];
    real        buf_inn  [1:4];
    logic       sdc_pd = 1'b1;
    logic       db_pd  = 1'b0;

    input_buffer #(.NUM_CH(4)) u_buf (
        .outp     (buf_outp),
        .outn     (buf_outn),
        .inp      (buf_inp),
        .inn      (buf_inn),
        .ili_bjt  (200e-6),
        .ilo_bjt  (200e-6),
        .ili_cmos (200e-6),
        .ilo_cmos (200e-6),
        .sdc_vcm  (0.9),
        .db_vcm   (1.2),
        .ctrl     (4'b0),
        .sdc_pd   (sdc_pd),
        .db_pd    (db_pd),
        .vdd      (2.4),
        .gnd      (0.0)
    );

    //--------------------------------------------------------------------------
    // DUT 4 & 5: refgen_bjt -> refgen_cmos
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

    logic       bgr_sel = 1'b1;
    logic [1:0] iref_sel = 2'b01;
    logic [2:0] imon_sel = 3'b000;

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
        .external_bgr                       (1'b0),
        .i_diff_buff_0_ctrl                 (8'd100),
        .i_diff_buff_1_ctrl                 (8'd100),
        .i_vdac_0_ctrl                      (8'd100),
        .i_vdac_1_ctrl                      (8'd100),
        .ref_monitor                        (16'h0004), // vrefp
        .ref_powerdown                      (12'h000),
        .vcmi_ctrl                          (8'd135),
        .vcmi_offset                        (2'b00),
        .vcmo_ctrl                          (8'd173),
        .vcmo_offset                        (2'b00),
        .vrefn_ctrl                         (8'd79),
        .vrefn_offset                       (2'b00),
        .vrefp_ctrl                         (8'd250),
        .vrefp_offset                       (2'b01),
        .vdda2p5                            (2.4),
        .vsub                               (0.0)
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
        .vcmi_ctrl_cmos_1p2              (8'd102),
        .vcmo_ctrl_cmos_1p2              (8'd136),
        .vmonitor_enable_1p2             (1'b1),
        .vmonitor_select_1p2             (3'b011), // vrefp
        .vrefn_ctrl_cmos_1p2             (8'd51),
        .vrefp_ctrl_cmos_1p2             (8'd221),
        .vt_iref_trim_ctrl_1p2           (3'd3),   // 35u + 15u = 50u
        .vt_kickstart_1p2                (1'b0),
        .vdda                            (2.25),
        .vssa                            (0.0)
    );

    function automatic real abs_real(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    task automatic check_real(input string label, input real got, input real exp, input real tol);
        if (abs_real(got - exp) > tol) begin
            $error("FAIL [%s]: got=%0.8f, expected=%0.8f", label, got, exp);
            err_cnt++;
        end
    endtask

    initial begin
        // 1. Test SHA: 1-cycle latency, differential, SE-to-diff, power-down
        sha_vip = 1.1; sha_vin = 0.7; // vid = +0.4 V -> vod = +0.4 V around 1.2 V
        sha_se  = 1'b0;
        @(posedge clk); @(negedge clk); #1;
        check_real("sha_diff_vod", sha_vop - sha_von, 0.4, TOL);
        check_real("sha_diff_vcm", (sha_vop + sha_von) / 2.0, 1.2, TOL);

        sha_se  = 1'b1; sha_vip = 1.15; // vid = 0.25 V, gain=2 -> vod = +0.5 V
        @(posedge clk); @(negedge clk); #1;
        check_real("sha_se_vod", sha_vop - sha_von, 0.5, TOL);

        sha_pd = 1'b1;
        @(posedge clk); @(negedge clk); #1;
        check_real("sha_pd_vod", sha_vop - sha_von, 0.0, TOL);

        // 2. Test input_mux
        for (int i = 0; i < 8; i++) begin
            mux_vip[i] = 1.0 + 0.05 * real'(i);
            mux_vin[i] = 1.0 - 0.05 * real'(i);
        end
        sha_sel = 8'h08; // channel 3 -> vod = 0.3 V
        #1;
        check_real("mux_ch3", mux_vop - mux_von, 0.3, TOL);

        mux_frefp = 1'b1; #1;
        check_real("mux_frefp", mux_vop - mux_von, 1.5, TOL);
        mux_frefp = 1'b0;

        mux_frefn = 1'b1; #1;
        check_real("mux_frefn", mux_vop - mux_von, -1.5, TOL);
        mux_frefn = 1'b0;

        mux_fcm = 1'b1; #1;
        check_real("mux_fcm", mux_vop - mux_von, 0.0, TOL);
        mux_fcm = 1'b0;

        mux_sync = 1'b1;
        sha_sel  = 8'h01; #1; check_real("mux_sync_ch0", mux_vop - mux_von,  1.5, TOL);
        sha_sel  = 8'h04; #1; check_real("mux_sync_ch2", mux_vop - mux_von, -1.5, TOL);
        sha_sel  = 8'h02; #1; check_real("mux_sync_ch1", mux_vop - mux_von,  0.0, TOL);
        mux_sync = 1'b0;

        mux_test = 1'b1; #1;
        check_real("mux_test", mux_vop - mux_von, 0.4, TOL);
        mux_test = 1'b0;

        // 3. Test input_buffer
        for (int i = 1; i <= 4; i++) begin
            buf_inp[i] = 1.1;
            buf_inn[i] = 0.7;
        end
        sdc_pd = 1'b1; db_pd = 1'b0; #1; // diff buffer
        check_real("buf_diff_vod", buf_outp[1] - buf_outn[1], 0.4, TOL);
        check_real("buf_diff_vcm", (buf_outp[1] + buf_outn[1]) / 2.0, 1.2, TOL);

        sdc_pd = 1'b0; db_pd = 1'b1; #1; // SE-to-diff (inp=1.1, sdc_vcm=0.9 -> vod=0.4)
        check_real("buf_se_vod", buf_outp[1] - buf_outn[1], 0.4, TOL);

        sdc_pd = 1'b1; db_pd = 1'b1; #1; // bypass
        check_real("buf_bypass_p", buf_outp[1], 1.1, TOL);
        check_real("buf_bypass_n", buf_outn[1], 0.7, TOL);

        // 4. Test refgen_cmos & refgen_bjt
        #1;
        check_real("ref_cmos_vrefp", vrefp_unbuf, 0.00882 * 221.0, TOL);
        check_real("ref_cmos_vmon",  vmon_cmos,   vrefp_unbuf,     TOL);
        check_real("ref_cmos_iadc0", iadc0_cmos,  50e-6,           1e-9);

        imon_sel = 3'b010; #1; // i_adc0_readback = 53e-6
        check_real("ref_cmos_imon_sel", imon_cmos, 53e-6, 1e-9);

        bgr_sel = 1'b0; iref_sel = 2'b00; #1; // switch to BJT ext
        check_real("ref_bjt_vrefp_mux", vrefp_unbuf, vrefp_bjt, TOL);
        check_real("ref_bjt_vmon",      vmon_bjt,    vrefp_bjt, TOL);

        if (err_cnt == 0) begin
            $display("analog_frontend_tb: all SHA, mux, buffer, and refgen checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : analog_frontend_tb
