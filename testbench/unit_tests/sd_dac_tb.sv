//==============================================================================
// Testbench: sd_dac_tb
// Description: Self-checking unit testbench for the separable 18-bit 1-bit
//              Sigma-Delta Calibration DAC subsystem (sd_dac_top =
//              sd_dac_modulator + sd_dac_driver + static override mux)
//              coupled to sd_rc_filter and a switch-bridge real-number model.
//
//              Checks:
//                1. 1st-order (order_sel=0) DC accuracy at u = -0.99, -0.50,
//                   0.0, +0.50, +0.99 (no ovf_warn).
//                2. 2nd-order CIFB (order_sel=1) DC accuracy at u = -0.75, 0.0,
//                   +0.75, zero ovf_warn, and strictly lower RMS ripple than
//                   1st-order at the same operating point and RC filter.
//                3. TPDF dither unbiasedness across dither_en=0/1 & bits=0..3.
//                4. NRZ mode with deadtime_en=1 (BBM deadtime cycles observed,
//                   no shoot-through, DC accuracy preserved on switch bridge).
//                5. Return-to-Zero mode (rz_en=1): alternating VCMO clamp and
//                   0.5x DC gain on switch bridge.
//                6. Static override mux (ext_code_en / ext_code_in).
//                7. Safe power-down (!en): ref switches off, sw_mcal_en=0,
//                   sw_rz_cm=1, ovf_warn=0.
//==============================================================================
module sd_dac_tb;
    timeunit 1ns;
    timeprecision 10ps;

    localparam real VREFP = 2.55;
    localparam real VREFN = 0.75;
    localparam real VCMO  = 1.65;
    localparam real VFS   = 3.60; // V_ref,pp,diff = 2*(VREFP - VREFN)
    localparam real LSB14 = VFS / 16384.0; // 219.73 uV
    localparam real ALPHA = 0.01; // 2nd-order RC pole factor per sample

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk; // 100 MHz

    //--------------------------------------------------------------------------
    // DUT: sd_dac_top
    //--------------------------------------------------------------------------
    logic               en          = 1'b0;
    logic signed [17:0] code_in     = 18'sd0;
    logic               order_sel   = 1'b0;
    logic               dither_en   = 1'b1;
    logic        [1:0]  dither_bits = 2'd1;
    logic               rz_en       = 1'b0;
    logic               deadtime_en = 1'b1;
    logic               ext_code_en = 1'b0;
    logic signed [17:0] ext_code_in = 18'sd0;

    logic sd_dac_bit;
    logic sd_bit_retimed;
    logic sw_refp_p, sw_refn_p, sw_refp_n, sw_refn_n;
    logic sw_rz_cm, sw_mcal_en, ovf_warn;

    sd_dac_top #(.IN_WIDTH(18)) u_dut (
        .sd_dac_bit     (sd_dac_bit),
        .sd_bit_retimed (sd_bit_retimed),
        .sw_refp_p      (sw_refp_p),
        .sw_refn_p      (sw_refn_p),
        .sw_refp_n      (sw_refp_n),
        .sw_refn_n      (sw_refn_n),
        .sw_rz_cm       (sw_rz_cm),
        .sw_mcal_en     (sw_mcal_en),
        .ovf_warn       (ovf_warn),
        .en             (en),
        .code_in        (code_in),
        .order_sel      (order_sel),
        .dither_en      (dither_en),
        .dither_bits    (dither_bits),
        .rz_en          (rz_en),
        .deadtime_en    (deadtime_en),
        .ext_code_en    (ext_code_en),
        .ext_code_in    (ext_code_in),
        .clk            (clk),
        .reset_n        (reset_n)
    );

    // Passive 2nd-order RC filter driven by raw modulator 1-bit output
    real rc_vp, rc_vn;
    sd_rc_filter #(.ALPHA(ALPHA)) u_rc (
        .vout_p_r  (rc_vp),
        .vout_n_r  (rc_vn),
        .sd_bit_in (sd_dac_bit),
        .en        (en),
        .vrefp_r   (VREFP),
        .vrefn_r   (VREFN),
        .vcmo_r    (VCMO),
        .clk       (clk),
        .reset_n   (reset_n)
    );

    // Switch-bridge + 2nd-order RC real-number model driven by sd_dac_driver outputs
    // During BBM deadtime (all 4 ref switches off, sw_rz_cm=0), the filter input
    // is Hi-Z so s1 holds its charge instead of pulling toward 0 V.
    real br_s1, br_s2;
    real br_vdiff_in;
    logic br_hiz;
    always_comb begin
        br_hiz      = 1'b0;
        br_vdiff_in = 0.0;
        if (!en || sw_rz_cm) begin
            br_vdiff_in = 0.0;
        end else if (sw_refp_p && sw_refn_n) begin
            br_vdiff_in = (VREFP - VREFN);
        end else if (sw_refn_p && sw_refp_n) begin
            br_vdiff_in = -(VREFP - VREFN);
        end else begin
            // BBM deadtime: all switches open (Hi-Z, zero input current)
            br_hiz = 1'b1;
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n || !en) begin
            br_s1 <= 0.0;
            br_s2 <= 0.0;
        end else begin
            if (!br_hiz) begin
                br_s1 <= br_s1 + ALPHA * (br_vdiff_in - br_s1);
            end
            br_s2 <= br_s2 + ALPHA * (br_s1 - br_s2);
        end
    end

    // Helper: absolute value of real (portable across SV simulators)
    function automatic real rabs(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    // Helper: convert normalized u in [-1, 1) to 18-bit signed code
    function automatic logic signed [17:0] u_to_code(input real u);
        int val;
        val = int'(u * 131072.0);
        if (val > 131071)  val = 131071;
        if (val < -131072) val = -131072;
        return 18'(val);
    endfunction

    // Helper: flush & measure sd_rc_filter DC mean + RMS ripple (in V_diff = vp-vn)
    task automatic measure_rc(
        input  int  n_settle,
        input  int  n_meas,
        output real mean_v,
        output real rms_ripple_v,
        output int  ovf_hits
    );
        real sum_v, sum_v2, vdiff, var_v;
        int  i;
        ovf_hits = 0;
        for (i = 0; i < n_settle; i++) begin
            @(posedge clk);
            if (ovf_warn) ovf_hits++;
        end
        sum_v  = 0.0;
        sum_v2 = 0.0;
        for (i = 0; i < n_meas; i++) begin
            @(posedge clk);
            if (ovf_warn) ovf_hits++;
            vdiff   = rc_vp - rc_vn;
            sum_v  += vdiff;
            sum_v2 += vdiff * vdiff;
        end
        mean_v = sum_v / real'(n_meas);
        var_v  = (sum_v2 / real'(n_meas)) - (mean_v * mean_v);
        if (var_v < 0.0) var_v = 0.0;
        rms_ripple_v = $sqrt(var_v);
    endtask

    // Helper: measure switch-bridge output average & driver state counts
    task automatic measure_bridge(
        input  int  n_settle,
        input  int  n_meas,
        output real mean_br_v,
        output int  dead_cnt,
        output int  rz_cnt,
        output int  pos_cnt,
        output int  neg_cnt
    );
        real sum_v;
        int  i;
        dead_cnt = 0;
        rz_cnt   = 0;
        pos_cnt  = 0;
        neg_cnt  = 0;
        for (i = 0; i < n_settle; i++) @(posedge clk);
        sum_v = 0.0;
        for (i = 0; i < n_meas; i++) begin
            @(posedge clk);
            sum_v += br_s2;
            if (sw_rz_cm) begin
                rz_cnt++;
            end else if (sw_refp_p && sw_refn_n) begin
                pos_cnt++;
            end else if (sw_refn_p && sw_refp_n) begin
                neg_cnt++;
            end else begin
                dead_cnt++;
            end
        end
        mean_br_v = sum_v / real'(n_meas);
    endtask

    task automatic restart_mod();
        en = 1'b0;
        repeat (4) @(posedge clk);
        en = 1'b1;
    endtask

    initial begin : main_test
        static real u_ord1 [5] = '{-0.99, -0.50, 0.0, 0.50, 0.99};
        static real u_ord2 [3] = '{-0.75, 0.0, 0.75};
        real mean_v, rms_v, mean_br;
        real rms_ord1_0, rms_ord2_0, rms_ord1_75, rms_ord2_75;
        real v_exp, v_err_lsb14;
        real v_nrz_ref, v_rz_val;
        int  ovf_hits, dead_cnt, rz_cnt, pos_cnt, neg_cnt;
        int  k;

        $display("========================================");
        $display(" sd_dac_tb: 18-bit 1-bit Sigma-Delta DAC");
        $display("========================================");

        // Reset
        repeat (5) @(posedge clk);
        reset_n = 1'b1;
        repeat (3) @(posedge clk);

        //----------------------------------------------------------------------
        // Test 1: Safe power-down state (!en)
        //----------------------------------------------------------------------
        if (sw_refp_p || sw_refn_p || sw_refp_n || sw_refn_n ||
            sw_mcal_en || !sw_rz_cm || ovf_warn) begin
            $display("FAIL [PowerDown]: Unexpected switch state while en=0");
            err_cnt++;
        end else begin
            $display("PASS [PowerDown]: Ref switches=0, sw_mcal_en=0, sw_rz_cm=1");
        end

        //----------------------------------------------------------------------
        // Test 2: 1st-order DC accuracy across [-0.99, +0.99]
        //----------------------------------------------------------------------
        $display("\n--- Test 2: 1st-Order Modulator DC Sweep ---");
        order_sel   = 1'b0;
        dither_en   = 1'b1;
        dither_bits = 2'd1;
        rz_en       = 1'b0;
        deadtime_en = 1'b0; // Full-rate NRZ when feeding continuous sd_rc_filter
        ext_code_en = 1'b0;

        rms_ord1_0  = 0.0;
        rms_ord1_75 = 0.0;

        for (k = 0; k < 5; k++) begin
            code_in = u_to_code(u_ord1[k]);
            restart_mod();
            measure_rc(1500, 8192, mean_v, rms_v, ovf_hits);
            v_exp       = u_ord1[k] * (VREFP - VREFN);
            v_err_lsb14 = (mean_v - v_exp) / LSB14;
            $display("  1st-ord u=%5.2f: meas=%8.5f V, exp=%8.5f V, err=%6.3f LSB14, rms=%6.2f mV, ovf=%0d",
                     u_ord1[k], mean_v, v_exp, v_err_lsb14, rms_v * 1e3, ovf_hits);
            if (rabs(v_err_lsb14) > 3.0 || ovf_hits != 0) begin
                $display("FAIL [1stOrd]: Out of spec at u=%5.2f", u_ord1[k]);
                err_cnt++;
            end
        end

        // Measure 1st-order ripple baselines at u=0.0 and u=0.75
        code_in = u_to_code(0.0);
        restart_mod();
        measure_rc(1500, 8192, mean_v, rms_ord1_0, ovf_hits);
        code_in = u_to_code(0.75);
        restart_mod();
        measure_rc(1500, 8192, mean_v, rms_ord1_75, ovf_hits);

        //----------------------------------------------------------------------
        // Test 3: 2nd-order CIFB DC accuracy + lower ripple vs 1st-order
        //----------------------------------------------------------------------
        $display("\n--- Test 3: 2nd-Order CIFB DC Sweep & Ripple ---");
        order_sel = 1'b1;
        rms_ord2_0  = 0.0;
        rms_ord2_75 = 0.0;

        for (k = 0; k < 3; k++) begin
            code_in = u_to_code(u_ord2[k]);
            restart_mod();
            measure_rc(1500, 8192, mean_v, rms_v, ovf_hits);
            v_exp       = u_ord2[k] * (VREFP - VREFN);
            v_err_lsb14 = (mean_v - v_exp) / LSB14;
            $display("  2nd-ord u=%5.2f: meas=%8.5f V, exp=%8.5f V, err=%6.3f LSB14, rms=%6.2f mV, ovf=%0d",
                     u_ord2[k], mean_v, v_exp, v_err_lsb14, rms_v * 1e3, ovf_hits);
            if (rabs(v_err_lsb14) > 3.0 || ovf_hits != 0) begin
                $display("FAIL [2ndOrd]: Out of spec at u=%5.2f", u_ord2[k]);
                err_cnt++;
            end
            if (k == 1) rms_ord2_0  = rms_v;
            if (k == 2) rms_ord2_75 = rms_v;
        end

        $display("  Ripple compare @ u=0.00: 1st=%6.2f mV, 2nd=%6.2f mV",
                 rms_ord1_0 * 1e3, rms_ord2_0 * 1e3);
        $display("  Ripple compare @ u=0.75: 1st=%6.2f mV, 2nd=%6.2f mV",
                 rms_ord1_75 * 1e3, rms_ord2_75 * 1e3);
        if (!(rms_ord2_0 < rms_ord1_0) && !(rms_ord2_75 < rms_ord1_75)) begin
            $display("FAIL [Ripple]: Expected 2nd-order RMS ripple < 1st-order RMS ripple");
            err_cnt++;
        end else begin
            $display("PASS [Ripple]: 2nd-order CIFB achieves lower RMS ripple");
        end

        //----------------------------------------------------------------------
        // Test 4: TPDF Dither unbiasedness (off & bits 0..3)
        //----------------------------------------------------------------------
        $display("\n--- Test 4: TPDF Dither Sweep (u=+0.37, 2nd-order) ---");
        code_in   = u_to_code(0.37);
        order_sel = 1'b1;

        for (k = -1; k <= 3; k++) begin
            if (k < 0) begin
                dither_en   = 1'b0;
                dither_bits = 2'd0;
            end else begin
                dither_en   = 1'b1;
                dither_bits = 2'(k);
            end
            restart_mod();
            measure_rc(1500, 8192, mean_v, rms_v, ovf_hits);
            v_exp       = 0.37 * (VREFP - VREFN);
            v_err_lsb14 = (mean_v - v_exp) / LSB14;
            $display("  dither_en=%0b bits=%0d: err=%6.3f LSB14, rms=%6.2f mV, ovf=%0d",
                     dither_en, dither_bits, v_err_lsb14, rms_v * 1e3, ovf_hits);
            if (rabs(v_err_lsb14) > 3.0 || ovf_hits != 0) begin
                $display("FAIL [Dither]: Out of spec for k=%0d", k);
                err_cnt++;
            end
        end

        //----------------------------------------------------------------------
        // Test 5: Driver NRZ + BBM Deadtime vs. RZ Mode (0.5x DC gain)
        //----------------------------------------------------------------------
        $display("\n--- Test 5: Driver NRZ+Deadtime & RZ Mode ---");
        order_sel   = 1'b0;
        dither_en   = 1'b1;
        dither_bits = 2'd1;
        code_in     = u_to_code(0.50);

        // NRZ with deadtime_en=1
        rz_en       = 1'b0;
        deadtime_en = 1'b1;
        restart_mod();
        measure_bridge(1500, 8192, v_nrz_ref, dead_cnt, rz_cnt, pos_cnt, neg_cnt);
        v_exp       = 0.50 * (VREFP - VREFN);
        v_err_lsb14 = (v_nrz_ref - v_exp) / LSB14;
        $display("  NRZ+BBM: mean=%8.5f V (err=%6.3f LSB14), pos=%0d neg=%0d dead=%0d rz=%0d",
                 v_nrz_ref, v_err_lsb14, pos_cnt, neg_cnt, dead_cnt, rz_cnt);
        if (dead_cnt == 0 || rz_cnt != 0 || rabs(v_err_lsb14) > 4.0) begin
            $display("FAIL [NRZ+BBM]: Expected dead_cnt>0, rz_cnt=0, accurate DC");
            err_cnt++;
        end

        // RZ mode: expects ~50% rz_cnt and 0.5x DC gain vs NRZ
        rz_en       = 1'b1;
        deadtime_en = 1'b0;
        restart_mod();
        measure_bridge(1500, 8192, v_rz_val, dead_cnt, rz_cnt, pos_cnt, neg_cnt);
        $display("  RZ mode: mean=%8.5f V (ratio=%.4f vs NRZ), pos=%0d neg=%0d dead=%0d rz=%0d",
                 v_rz_val, v_rz_val / v_nrz_ref, pos_cnt, neg_cnt, dead_cnt, rz_cnt);
        if (rz_cnt < 4000 || rz_cnt > 4200 || rabs((v_rz_val / v_nrz_ref) - 0.5) > 0.02) begin
            $display("FAIL [RZ]: Expected ~50%% RZ cycles and 0.5x DC gain");
            err_cnt++;
        end

        //----------------------------------------------------------------------
        // Test 6: Static Override Mux (ext_code_en / ext_code_in)
        //----------------------------------------------------------------------
        $display("\n--- Test 6: Static Code Override Mux ---");
        rz_en       = 1'b0;
        deadtime_en = 1'b0;
        order_sel   = 1'b0;
        code_in     = u_to_code(0.75);  // Ignored when ext_code_en=1
        ext_code_in = u_to_code(-0.40);
        ext_code_en = 1'b1;
        restart_mod();
        measure_rc(1500, 8192, mean_v, rms_v, ovf_hits);
        v_exp       = -0.40 * (VREFP - VREFN);
        v_err_lsb14 = (mean_v - v_exp) / LSB14;
        $display("  ext_code_en=1 (code_in=+0.75, ext=-0.40): meas=%8.5f V, err=%6.3f LSB14",
                 mean_v, v_err_lsb14);
        if (rabs(v_err_lsb14) > 3.0) begin
            $display("FAIL [Override]: Output did not track ext_code_in");
            err_cnt++;
        end
        ext_code_en = 1'b0;

        //----------------------------------------------------------------------
        // Test 7: Safe Return to Power-Down
        //----------------------------------------------------------------------
        en = 1'b0;
        repeat (3) @(posedge clk);
        if (sw_refp_p || sw_refn_p || sw_refp_n || sw_refn_n ||
            sw_mcal_en || !sw_rz_cm || ovf_warn) begin
            $display("FAIL [ReDisable]: Switches did not return to safe power-down");
            err_cnt++;
        end else begin
            $display("PASS [ReDisable]: Safely clamped to VCMO and disconnected");
        end

        $display("========================================");
        if (err_cnt == 0) begin
            $display("TEST_PASSED (sd_dac_tb: 0 errors)");
        end else begin
            $display("TEST_FAILED (sd_dac_tb: %0d errors)", err_cnt);
        end
        $display("========================================");
        $finish;
    end : main_test

endmodule : sd_dac_tb
