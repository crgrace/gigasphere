//==============================================================================
// Testbench: nl_mode1_sd_tb
// Description: Self-checking unit & subsystem testbench for Mode 1 nonlinear
//              calibration building blocks:
//                1. seq_div_64_32 (positive, negative, saturation)
//                2. sd_dac_modulator + sd_rc_filter DC accuracy
//                3. nl_delta_lut read/write/bypass/sub-LSB precision
//                4. nl_mode1_top closed-loop Legendre (L2/L3/L5) + 512x9b LUT
//                   calibration on a cubic + 5th-order distorted transfer curve
//==============================================================================
module nl_mode1_sd_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    //--------------------------------------------------------------------------
    // 1. seq_div_64_32 DUT
    //--------------------------------------------------------------------------
    logic               div_start = 1'b0;
    logic signed [63:0] div_dvd   = 64'sd0;
    logic signed [31:0] div_dvs   = 32'sd1;
    logic signed [31:0] div_q;
    logic               div_zero, div_busy, div_done;

    seq_div_64_32 u_div (
        .quotient (div_q),
        .div_zero (div_zero),
        .busy     (div_busy),
        .done     (div_done),
        .start    (div_start),
        .dividend (div_dvd),
        .divisor  (div_dvs),
        .clk      (clk),
        .reset_n  (reset_n)
    );

    //--------------------------------------------------------------------------
    // 2. sd_dac_modulator + sd_rc_filter DUT
    //--------------------------------------------------------------------------
    logic               sd_en   = 1'b0;
    logic signed [17:0] sd_code = 18'sd0;
    logic               sd_bit;
    real                rc_vp, rc_vn;

    sd_dac_modulator #(.IN_WIDTH(18)) u_sd (
        .sd_bit_out (sd_bit),
        .en         (sd_en),
        .code_in    (sd_code),
        .clk        (clk),
        .reset_n    (reset_n)
    );

    sd_rc_filter #(.ALPHA(0.05)) u_rc (
        .vout_p_r  (rc_vp),
        .vout_n_r  (rc_vn),
        .sd_bit_in (sd_bit),
        .en        (sd_en),
        .vrefp_r   (2.55),
        .vrefn_r   (0.75),
        .vcmo_r    (1.65),
        .clk       (clk),
        .reset_n   (reset_n)
    );

    //--------------------------------------------------------------------------
    // 3. nl_delta_lut DUT
    //--------------------------------------------------------------------------
    logic               lut_en     = 1'b0;
    logic signed [23:0] lut_dlin   = 24'sd0;
    logic signed [23:0] lut_dcorr;
    logic        [8:0]  lut_addr;
    logic signed [8:0]  lut_rdata;
    logic               lut_wr_en  = 1'b0;
    logic        [8:0]  lut_wr_addr = 9'd0;
    logic signed [8:0]  lut_wr_data = 9'sd0;

    nl_delta_lut #(.DATA_WIDTH(24), .ADDR_BITS(9), .DELTA_BITS(9)) u_lut (
        .d_corr      (lut_dcorr),
        .lut_addr    (lut_addr),
        .lut_rdata   (lut_rdata),
        .en          (lut_en),
        .d_lin       (lut_dlin),
        .wr_en       (lut_wr_en),
        .wr_addr     (lut_wr_addr),
        .wr_data     (lut_wr_data),
        .dbg_rd_en   (1'b0),
        .dbg_rd_addr (9'd0),
        .clk         (clk),
        .reset_n     (reset_n)
    );

    //--------------------------------------------------------------------------
    // 4. nl_mode1_top DUT (2 channels for fast standalone closed-loop test)
    //--------------------------------------------------------------------------
    logic signed [23:0] m1_dlin    [0:1];
    logic signed [23:0] m1_fs_half [0:1];
    logic signed [23:0] m1_dout    [0:1];
    logic               m1_busy, m1_done, m1_sat, m1_sd_bit, m1_sd_active;
    logic signed [31:0] m1_g0, m1_g1, m1_g2, m1_g3, m1_g5;
    logic               m1_corr_en = 1'b0;
    logic               m1_start   = 1'b0;
    logic        [1:0]  m1_mask    = 2'b01;

    // Feed distorted model directly from u_m1.u_solver.sd_code_out to test solver math cleanly
    real u_norm_tb, nl_err_lsb14;
    always_comb begin
        m1_fs_half[0] = 24'sd4194304;
        m1_fs_half[1] = 24'sd4194304;
        u_norm_tb     = real'($signed(u_m1.sd_code_out)) / 131072.0;
        // Inject cubic + 5th-order bow peaking at +/-2.1 LSB_14 (vanishing at u = +/-1)
        nl_err_lsb14  = 2.1 * (u_norm_tb * u_norm_tb * u_norm_tb - u_norm_tb)
                      + 0.3 * (u_norm_tb * u_norm_tb * u_norm_tb * u_norm_tb * u_norm_tb - u_norm_tb);
        // Subtract bow from ideal code (so solver must add +bow back)
        m1_dlin[0]    = 24'(int'(u_norm_tb * 4194304.0 - nl_err_lsb14 * 512.0));
        m1_dlin[1]    = m1_dlin[0];
    end

    nl_mode1_top #(.NUM_CHANNELS(2), .DATA_WIDTH(24)) u_m1 (
        .d_out         (m1_dout),
        .busy          (m1_busy),
        .done          (m1_done),
        .lut_sat_warn  (m1_sat),
        .sd_dac_bit    (m1_sd_bit),
        .sd_cal_active (m1_sd_active),
        .diag_g0_q16   (m1_g0),
        .diag_g1_q16   (m1_g1),
        .diag_g2_q16   (m1_g2),
        .diag_g3_q16   (m1_g3),
        .diag_g5_q16   (m1_g5),
        .corr_en       (m1_corr_en),
        .cal_start     (m1_start),
        .ch_mask       (m1_mask),
        .n_steps_log2  (4'd8),   // 256 equilibrated steps
        .n_settle      (16'd4),
        .avg_log2      (4'd0),
        .d_lin         (m1_dlin),
        .fs_half       (m1_fs_half),
        .clk           (clk),
        .reset_n       (reset_n)
    );

    task automatic run_div(
        input string label,
        input logic signed [63:0] dvd,
        input logic signed [31:0] dvs,
        input logic signed [31:0] exp
    );
        int to;
        @(posedge clk);
        div_dvd   = dvd;
        div_dvs   = dvs;
        div_start = 1'b1;
        @(posedge clk);
        div_start = 1'b0;
        to = 0;
        while (!div_done && to < 80) begin
            @(posedge clk);
            to++;
        end
        if (!div_done) begin
            $error("FAIL [div %s]: timed out", label);
            err_cnt++;
        end else if (div_q !== exp) begin
            $error("FAIL [div %s]: got %0d, expected %0d", label, div_q, exp);
            err_cnt++;
        end
    endtask

    function automatic real abs_r(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    initial begin
        real v_avg, v_exp, pre_inl, post_inl, x, err_pre, err_post;
        int  to, n_pts;

        reset_n = 1'b0;
        repeat (5) @(posedge clk);
        reset_n = 1'b1;
        repeat (2) @(posedge clk);

        // 1. Sequential 64b/32b divider tests
        run_div("pos_exact",   64'sd1000000,   32'sd250,   32'sd4000);
        run_div("neg_dvd",    -64'sd1000000,   32'sd250,  -32'sd4000);
        run_div("neg_both",   -64'sd1000000,  -32'sd250,   32'sd4000);
        run_div("large_64b",   64'sd100000000000, 32'sd50000, 32'sd2000000);
        run_div("sat_pos",     64'h0000_000F_0000_0000, 32'sd1, 32'sh7FFF_FFFF);

        // 2. Sigma-Delta DAC + 2nd-order RC filter DC linearity (u = -0.5, 0.0, +0.5)
        for (int p = -1; p <= 1; p++) begin
            sd_en   = 1'b1;
            sd_code = 18'(p * 65536); // -0.5, 0.0, +0.5 of FS
            repeat (400) @(posedge clk);
            v_avg = 0.0;
            for (int k = 0; k < 400; k++) begin
                @(posedge clk);
                v_avg += (rc_vp - rc_vn);
            end
            v_avg /= 400.0;
            v_exp  = real'(p) * 0.5 * 1.80;
            if (abs_r(v_avg - v_exp) > 0.025) begin
                $error("FAIL [sd_dac p=%0d]: got=%0.4f V, exp=%0.4f V", p, v_avg, v_exp);
                err_cnt++;
            end
        end
        sd_en = 1'b0;

        // 3. nl_delta_lut bypass, write, and sub-LSB alignment check
        lut_en      = 1'b0;
        lut_dlin    = 24'sd2097152; // +0.5 FS -> shifted=6291456 -> bin 384
        #1;
        if (lut_addr !== 9'd384 || lut_dcorr !== lut_dlin) begin
            $error("FAIL [lut bypass/addr]: addr=%0d, dcorr=%0d", lut_addr, lut_dcorr);
            err_cnt++;
        end
        @(posedge clk);
        lut_wr_en   = 1'b1;
        lut_wr_addr = 9'd384;
        lut_wr_data = 9'sd64; // +1.0 LSB_14 = +512 counts on d_lin
        @(posedge clk);
        lut_wr_en   = 1'b0;
        lut_en      = 1'b1;
        #1;
        if (lut_dcorr !== (lut_dlin + 24'sd512)) begin
            $error("FAIL [lut apply]: got=%0d, exp=%0d", lut_dcorr, lut_dlin + 24'sd512);
            err_cnt++;
        end

        // 4. Closed-loop Mode 1 Legendre (L2/L3/L5) + 512x9b Delta LUT calibration
        @(posedge clk);
        m1_start = 1'b1;
        @(posedge clk);
        m1_start = 1'b0;
        to = 0;
        while (!m1_done && to < 50000) begin
            @(posedge clk);
            to++;
        end
        if (!m1_done) begin
            $error("FAIL [mode1 cal]: timed out");
            err_cnt++;
        end

        $display("Mode 1 Legendre coeffs (sQ15.16 LSB_14): g0=%0d g1=%0d g2=%0d g3=%0d g5=%0d sat=%0b",
                 m1_g0, m1_g1, m1_g2, m1_g3, m1_g5, m1_sat);

        // Verify exact full-scale endpoint anchoring
        if (m1_g0 !== -m1_g2 || m1_g1 !== -(m1_g3 + m1_g5)) begin
            $error("FAIL [mode1 endpoint anchor]: g0!=-g2 or g1!=-(g3+g5)");
            err_cnt++;
        end

        // Measure pre-LUT vs post-LUT INL across [-0.95, +0.95] FS (65 points)
        pre_inl  = 0.0;
        post_inl = 0.0;
        n_pts    = 65;
        m1_corr_en = 1'b1;
        for (int k = 0; k < n_pts; k++) begin
            logic signed [23:0] ideal_code;
            real bow_lsb;
            x          = (real'(2 * k - (n_pts - 1)) / real'(n_pts - 1)) * 0.95;
            bow_lsb    = 2.1 * (x*x*x - x) + 0.3 * (x*x*x*x*x - x);
            ideal_code = 24'(int'(x * 4194304.0));
            force u_m1.d_lin[0] = 24'(int'(x * 4194304.0 - bow_lsb * 512.0));
            @(posedge clk); #1;
            err_pre  = abs_r(real'($signed(u_m1.d_lin[0]) - ideal_code) / 512.0);
            err_post = abs_r(real'($signed(m1_dout[0])    - ideal_code) / 512.0);
            if (err_pre  > pre_inl)  pre_inl  = err_pre;
            if (err_post > post_inl) post_inl = err_post;
        end
        release u_m1.d_lin[0];

        $display("Mode 1 INL compression: pre=%0.3f LSB_14 -> post=%0.3f LSB_14", pre_inl, post_inl);
        if (post_inl > 0.25 || post_inl >= pre_inl) begin
            $error("FAIL [mode1 INL]: pre=%0.3f, post=%0.3f (expected < 0.25 LSB_14)", pre_inl, post_inl);
            err_cnt++;
        end

        if (err_cnt == 0) begin
            $display("nl_mode1_sd_tb: divider, SD DAC+RC, 512x9b LUT, and Legendre cal passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : nl_mode1_sd_tb
