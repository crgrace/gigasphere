//==============================================================================
// Testbench: gigasphere_180nm_audit_tb
// Description: Quantitative Before vs. After verification suite for ALL 180 nm
//              ADC digital calibration & correction audit fixes:
//                1. Partial-stage cal_stages=4 on NUM_CAL_STAGES=8 (no shift bug)
//                2. Hybrid 180 nm ruler (G=1.9 front / G=2.0 back) + 2-bit flash
//                   stage_last (eliminating code 2'b11 wraparound)
//                3. PH_OFFSET cal_vcm hook + adc_offset subtraction
//                4. 2-swing Grace-Hurst-Lewis A/B bootstrapping with 16-knot
//                   PWL ML LUT (gain_vs_vod_polyfit.csv) + parallel (c3,c5,c7)
//                   corrector under severe OTA compression (A0=750, 18 dB drop)
//                5. Tier-4 10-bit TPDF rounding dither eliminating sub-radix
//                   re-quantization DNL comb
//==============================================================================
module gigasphere_180nm_audit_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int  CH          = 1;
    localparam int  NS          = 18;
    localparam int  NCAL        = 8;
    localparam int  DW          = 24;
    localparam int  SW          = 4;
    localparam real VREFP       = 2.575;
    localparam real VREFN       = 0.775;
    localparam real VREFD       = VREFP - VREFN; // 1.800 V
    localparam real VCMO        = 1.675;
    localparam real FS_CODE_14B = 16384.0;
    localparam real LSB_DIV     = 1024.0; // 2^(24 - 14)

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #7.69 clk = ~clk; // ~65 MS/s

    //--------------------------------------------------------------------------
    // 1. Standalone test of partial-stage cal_engine (cal_stages=4, NCAL=8)
    //--------------------------------------------------------------------------
    logic [DW-1:0]   ce_wdata;
    logic            ce_busy, ce_refp, ce_cm, ce_clr, ce_fmsb, ce_flsb, ce_cdac;
    logic [NCAL-1:0] ce_cal_stg;
    logic [0:NCAL-1] ce_cal_stg_asc;
    assign ce_cal_stg_asc = ce_cal_stg;
    logic [SW-1:0]   ce_cur_stg;
    logic            ce_wsel, ce_gsel, ce_osel, ce_we, ce_diag;
    logic            ce_start = 1'b0;
    logic [SW-1:0]   ce_num_stg = 4'd4;
    logic            ce_ph_vcm = 1'b0;

    cal_engine #(
        .DATA_WIDTH     (DW),
        .ACC_WIDTH      (40),
        .NUM_CAL_STAGES (NCAL),
        .STAGE_W        (SW),
        .LATENCY_W      (5)
    ) u_ce_audit (
        .write_data           (ce_wdata),
        .busy                 (ce_busy),
        .force_refp           (ce_refp),
        .force_cm             (ce_cm),
        .clear_regs           (ce_clr),
        .force_msb            (ce_fmsb),
        .force_lsb            (ce_flsb),
        .caldac_ctrl          (ce_cdac),
        .calibrate_stage      (ce_cal_stg),
        .current_stage        (ce_cur_stg),
        .weight_sel           (ce_wsel),
        .g_sel                (ce_gsel),
        .o_sel                (ce_osel),
        .write                (ce_we),
        .lms_diag_valid       (ce_diag),
        .adc_output           (24'd0),
        .current_weight       (24'd0),
        .meas_cycles          (4'd1),
        .cal_stages           (ce_num_stg),
        .calibrate            (ce_start),
        .cal_mode             (1'b0),
        .lms_sign_only        (1'b0),
        .lms_diag_mode        (1'b0),
        .lms_mu_shift         (4'd0),
        .lms_iters            (4'd0),
        .ph_offset_cal_vcm_en (ce_ph_vcm),
        .clk                  (clk),
        .reset_n              (reset_n)
    );

    //--------------------------------------------------------------------------
    // 2. Hybrid 180 nm ADC RNM + correction_logic (2b flash & NL & TPDF dither)
    //--------------------------------------------------------------------------
    logic [0:NS-1]   msb, lsb;
    logic            clk1, clk2;
    logic [0:NCAL-1] cal_stg_mask = '0;
    logic            cal_vcm_sig  = 1'b0;
    logic            cdac_sig     = 1'b0;
    logic            fmsb_sig     = 1'b0;
    logic            flsb_sig     = 1'b0;
    logic            fcm_sig      = 1'b0;
    real             vip_r = VCMO, vin_r = VCMO;

    adc_core_18stg_rnm #(
        .NUM_STAGES     (NS),
        .NUM_CAL_STAGES (NCAL),
        .FRONTEND_GAIN  (1.9),
        .BACKEND_GAIN   (2.0),
        .OTA_A0_INIT    (750.0),
        .OTA_DROP_DB    (18.0)
    ) u_adc18 (
        .msb             (msb),
        .lsb             (lsb),
        .clk1            (clk1),
        .clk2            (clk2),
        .clk_adc         (clk),
        .calibrate_stage (cal_stg_mask),
        .cal_vcm         (cal_vcm_sig),
        .caldac_ctrl     (cdac_sig),
        .force_cal_msb   (fmsb_sig),
        .force_cal_lsb   (flsb_sig),
        .force_cm        (fcm_sig),
        .vip_r           (vip_r),
        .vin_r           (vin_r),
        .vrefp_r         (VREFP),
        .vrefn_r         (VREFN),
        .vcmo_r          (VCMO)
    );

    // Programmable weights + NL coeffs + 2b flash toggle
    logic [DW-1:0] w0_arr [0:NS-1];
    logic [DW-1:0] w2_arr [0:NS-1];
    logic [DW-1:0] cl_out;
    logic          cl_ovf;
    logic          last_2b_en  = 1'b0;
    logic          nl_corr_en  = 1'b0;
    logic [47:0]   nl_c3_pk    = '0;
    logic [47:0]   nl_c5_pk    = '0;
    logic [47:0]   nl_c7_pk    = '0;
    logic [DW-1:0] adc_off_reg = '0;
    logic          off_corr_en = 1'b0;

    correction_logic #(
        .NUM_STAGES (NS),
        .DATA_WIDTH (DW)
    ) u_cl18 (
        .calibrated_adc_out  (cl_out),
        .overflow_flag       (cl_ovf),
        .w0                  (w0_arr),
        .w2                  (w2_arr),
        .msb                 (msb),
        .lsb                 (lsb),
        .output_format       (1'b0),
        .busy                (1'b0),
        .enable_overflow_mon (1'b0),
        .clk1                (clk1),
        .clk2                (clk2),
        .reset_n             (reset_n),
        .adc_offset          (adc_off_reg),
        .offset_corr_en      (off_corr_en),
        .last_stage_2bit_en  (last_2b_en),
        .nl_corr_en          (nl_corr_en),
        .nl_stage_en         (4'hF),
        .nl_c3_pk            (nl_c3_pk),
        .nl_c5_pk            (nl_c5_pk),
        .nl_c7_pk            (nl_c7_pk)
    );

    // Tier-4 TPDF rounder
    logic [3:0]        th0, th1, th2, subd;
    logic signed [13:0] out_14b;
    logic              dith_en = 1'b0;
    logic              tpdf_en = 1'b0;
    logic              tpdf_ramp_mode = 1'b0;
    logic [DW-1:0]     tpdf_ramp_val  = '0;
    logic signed [DW-1:0] tpdf_in;
    assign tpdf_in = tpdf_ramp_mode ? signed'(tpdf_ramp_val) : signed'(cl_out);

    dnl_dither_gen #(
        .DATA_W (DW),
        .OUT_W  (14)
    ) u_tpdf (
        .th_dith_s0      (th0),
        .th_dith_s1      (th1),
        .th_dith_s2      (th2),
        .sub_dith_code   (subd),
        .adc_out_rounded (out_14b),
        .adc_word_24b    (tpdf_in),
        .dither_en       (dith_en),
        .th_dither_en    (1'b0),
        .sub_dither_en   (1'b0),
        .tpdf_dither_en  (tpdf_en),
        .cal_busy        (1'b0),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    // Shared 16-knot PWL ML LUT instance (seeded with SPICE constants)
    logic [11:0] lut_rho [0:15];
    logic [11:0] lut_c3  [0:15];
    logic [11:0] lut_c5  [0:15];
    logic [11:0] lut_c7  [0:15];
    logic [11:0] rho_query = 12'd0;
    logic [11:0] pwl_c3, pwl_c5, pwl_c7;
    logic        pwl_sat;

    ml_pwl_lut u_lut (
        .c3_out        (pwl_c3),
        .c5_out        (pwl_c5),
        .c7_out        (pwl_c7),
        .rho_sat       (pwl_sat),
        .rho_in        (rho_query),
        .three_term_en (1'b1),
        .rho_clamp_hi  (12'd4000),
        .lut_rho       (lut_rho),
        .lut_c3        (lut_c3),
        .lut_c5        (lut_c5),
        .lut_c7        (lut_c7)
    );

    //--------------------------------------------------------------------------
    // Helper Tasks
    //--------------------------------------------------------------------------
    task automatic load_hybrid_weights();
        real scale;
        for (int s = 0; s < NS; s++) begin
            scale = (s < NCAL) ? (1.9 ** s) : ((1.9 ** NCAL) * (2.0 ** (s - NCAL)));
            w2_arr[s] = DW'(int'(real'(1 << 21) / scale));
            w0_arr[s] = -w2_arr[s];
        end
    endtask

    task automatic sample_vin(input real vid, output real code_lsb);
        vip_r = VCMO + 0.5 * vid;
        vin_r = VCMO - 0.5 * vid;
        repeat (24) @(posedge clk);
        #1;
        code_lsb = real'(signed'(cl_out)) / LSB_DIV;
    endtask

    task automatic force_and_read(input int stg, input logic vcm_mode, input logic cdac, input logic [1:0] dec, output real code_val);
        cal_stg_mask      = '0;
        cal_stg_mask[stg] = 1'b1;
        cal_vcm_sig       = vcm_mode;
        cdac_sig          = cdac;
        fmsb_sig          = dec[1];
        flsb_sig          = dec[0];
        fcm_sig           = vcm_mode;
        repeat (28) @(posedge clk);
        #1;
        code_val          = real'(signed'(cl_out));
        cal_stg_mask      = '0;
        cal_vcm_sig       = 1'b0;
        fcm_sig           = 1'b0;
    endtask

    task automatic calibrate_stage_lin(input int s);
        real c01_lo, c00, c01_hi, c10, dw0, dw2;
        real saved_w0 [0:NS-1];
        real saved_w2 [0:NS-1];
        // Mask upstream stages to neutral by zeroing their weights during backend readout
        for (int k = 0; k <= s; k++) begin
            saved_w0[k] = w0_arr[k]; saved_w2[k] = w2_arr[k];
            w0_arr[k] = '0; w2_arr[k] = '0;
        end
        force_and_read(s, 1'b0, 1'b0, 2'b01, c01_lo);
        force_and_read(s, 1'b0, 1'b0, 2'b00, c00);
        force_and_read(s, 1'b0, 1'b1, 2'b01, c01_hi);
        force_and_read(s, 1'b0, 1'b1, 2'b10, c10);
        dw0 = c01_lo - c00;
        dw2 = c01_hi - c10;
        for (int k = 0; k < s; k++) begin
            w0_arr[k] = saved_w0[k]; w2_arr[k] = saved_w2[k];
        end
        w0_arr[s] = DW'(int'(dw0));
        w2_arr[s] = DW'(int'(dw2));
    endtask

    task automatic measure_rho_q16(input int s, output real rho_r);
        real c01_lo, c00, c01_hi, c10, z00, z01, z10, jq, jz;
        real saved_w0, saved_w2;
        saved_w0 = w0_arr[s]; saved_w2 = w2_arr[s];
        w0_arr[s] = '0; w2_arr[s] = '0;
        force_and_read(s, 1'b0, 1'b0, 2'b01, c01_lo);
        force_and_read(s, 1'b0, 1'b0, 2'b00, c00);
        force_and_read(s, 1'b0, 1'b1, 2'b01, c01_hi);
        force_and_read(s, 1'b0, 1'b1, 2'b10, c10);
        force_and_read(s, 1'b1, 1'b0, 2'b00, z00);
        force_and_read(s, 1'b1, 1'b0, 2'b01, z01);
        force_and_read(s, 1'b1, 1'b0, 2'b10, z10);
        w0_arr[s] = saved_w0; w2_arr[s] = saved_w2;
        jq = 0.5 * ((c00 - c01_lo) + (c01_hi - c10));
        jz = 0.5 * ((z00 - z01)    + (z01    - z10));
        if (jq != 0.0) rho_r = (jq - jz) / jq;
        else           rho_r = 0.0;
    endtask

    task automatic measure_inl(input int n_pts, output real max_inl_lsb, input string csv_path);
        real vids [0:511];
        real codes [0:511];
        real sx, sy, sxx, sxy, slope, icept, inl;
        int  fp;
        sx = 0.0; sy = 0.0; sxx = 0.0; sxy = 0.0;
        for (int k = 0; k < n_pts; k++) begin
            vids[k] = -1.50 + 3.00 * real'(k) / real'(n_pts - 1);
            sample_vin(vids[k], codes[k]);
            sx  += vids[k];
            sy  += codes[k];
            sxx += vids[k] * vids[k];
            sxy += vids[k] * codes[k];
        end
        slope = (real'(n_pts) * sxy - sx * sy) / (real'(n_pts) * sxx - sx * sx);
        icept = (sy - slope * sx) / real'(n_pts);
        max_inl_lsb = 0.0;
        fp = (csv_path != "") ? $fopen(csv_path, "w") : 0;
        if (fp != 0) $fwrite(fp, "vid_V,code_lsb,inl_lsb\n");
        for (int k = 0; k < n_pts; k++) begin
            inl = codes[k] - (slope * vids[k] + icept);
            if ((inl < 0.0 ? -inl : inl) > max_inl_lsb)
                max_inl_lsb = (inl < 0.0 ? -inl : inl);
            if (fp != 0) $fwrite(fp, "%.6f,%.4f,%.4f\n", vids[k], codes[k], inl);
        end
        if (fp != 0) $fclose(fp);
    endtask

    //--------------------------------------------------------------------------
    // MAIN VERIFICATION
    //--------------------------------------------------------------------------
    initial begin
        real c_pos, c_neg, inl_lin, inl_ml, c_off0, c_off1;
        real rho_meas, rho_acc [0:3];
        int  seen_stages;
        int  wrong_shift;
        int  hist_no_dith [0:255];
        int  hist_tpdf    [0:255];
        real max_dnl_no, max_dnl_tpdf, mean_h;
        int  fp_dnl;

        // Seed SPICE-derived 16-knot PWL ML LUT (exact constants from gain_vs_vod_polyfit.csv + manifold)
        lut_rho = '{12'd0, 12'd21, 12'd54, 12'd96, 12'd144, 12'd197, 12'd254, 12'd315,
                    12'd379, 12'd447, 12'd519, 12'd593, 12'd669, 12'd749, 12'd831, 12'd915};
        lut_c3  = '{12'd0, 12'd9, 12'd10, 12'd12, 12'd14, 12'd16, 12'd18, 12'd19,
                    12'd20, 12'd21, 12'd22, 12'd23, 12'd24, 12'd25, 12'd26, 12'd25};
        lut_c5  = '{12'd0, 12'd3, 12'd4, 12'd4, 12'd5, 12'd5, 12'd5, 12'd5,
                    12'd5, 12'd4, 12'd3, 12'd2, 12'd1, 12'd1, 12'd0, 12'd0};
        lut_c7  = '{12'd0, 12'd10, 12'd13, 12'd18, 12'd25, 12'd37, 12'd53, 12'd72,
                    12'd94, 12'd117, 12'd141, 12'd166, 12'd194, 12'd224, 12'd255, 12'd280};

        load_hybrid_weights();
        reset_n = 1'b0;
        repeat (5) @(posedge clk);
        reset_n = 1'b1;
        repeat (5) @(posedge clk);

        //----------------------------------------------------------------------
        // TEST 1: Partial-stage calibration bug fix (cal_stages=4 on NCAL=8)
        //----------------------------------------------------------------------
        seen_stages = 0; wrong_shift = 0;
        ce_ph_vcm   = 1'b1;
        ce_num_stg  = 4'd4;
        ce_start    = 1'b1;
        repeat (4) @(posedge clk);
        ce_start    = 1'b0;
        begin
            logic saw_ph_off_stg0;
            saw_ph_off_stg0 = 1'b0;
            for (int cyc = 0; cyc < 1500; cyc++) begin
                @(posedge clk);
                if (ce_cal_stg_asc != '0) begin
                    if (ce_cm && ce_cal_stg_asc[0]) saw_ph_off_stg0 = 1'b1;
                    if (!ce_cm) begin
                        for (int s = 0; s < NCAL; s++) begin
                            if (ce_cal_stg_asc[s]) begin
                                if (s >= 4) wrong_shift++;
                                else        seen_stages |= (1 << s);
                            end
                        end
                    end
                end
                if (!ce_busy && cyc > 50) break;
            end
            $display("[TEST 1] Partial-stage cal (4 of 8): seen_mask=0x%02h wrong_shift=%0d ph_offset_stg0_vcm=%0d",
                     seen_stages, wrong_shift, saw_ph_off_stg0);
            if (seen_stages !== 8'h0F || wrong_shift != 0 || !saw_ph_off_stg0) begin
                $error("FAIL TEST 1: partial-stage select or PH_OFFSET cal_vcm mismatch");
                err_cnt++;
            end
        end

        //----------------------------------------------------------------------
        // TEST 2: stage_last 2-bit flash wraparound fix (2'b11 encoding)
        //----------------------------------------------------------------------
        load_hybrid_weights();
        // Force STG17 (index 17) directly by inspecting top vs mid code on correction_logic
        for (int s = 0; s < NS - 1; s++) begin w0_arr[s] = '0; w2_arr[s] = '0; end
        w2_arr[NS-1] = 24'd100;
        w0_arr[NS-1] = -24'd100;
        // Inject 2'b11 directly on stage_last via high input (>+0.9V scaled down)
        begin
            // Use sample_vin on full pipeline? Better test correction_cell_2b directly:
            // Compare sum_last_1p5b vs sum_last_2b via u_cl18.sum_last_*
            real e_1p5, e_2b;
            e_1p5 = 0.0; e_2b = 0.0;
            last_2b_en = 1'b0;
            force msb[NS-1] = 1'b1; force lsb[NS-1] = 1'b1;
            repeat (22) @(posedge clk); #1;
            e_1p5 = real'(signed'(cl_out));
            last_2b_en = 1'b1;
            repeat (22) @(posedge clk); #1;
            e_2b = real'(signed'(cl_out));
            release msb[NS-1]; release lsb[NS-1];
            $display("[TEST 2] stage_last code 2'b11: Before(1.5b wrap)=%.0f, After(2b flash)=%.0f (expect +150)",
                     e_1p5, e_2b);
            if (e_1p5 != 0.0 || e_2b != 150.0) begin
                $error("FAIL TEST 2: 2b flash fix mismatch");
                err_cnt++;
            end
        end

        //----------------------------------------------------------------------
        // TEST 3: adc_offset subtraction
        //----------------------------------------------------------------------
        load_hybrid_weights();
        off_corr_en = 1'b0; adc_off_reg = 24'd2048; // +2.0 LSB @ 14b
        sample_vin(0.0, c_off0);
        off_corr_en = 1'b1;
        sample_vin(0.0, c_off1);
        $display("[TEST 3] adc_offset subtraction: off_en=0 -> %.3f LSB, off_en=1 -> %.3f LSB (diff=%.3f LSB)",
                 c_off0, c_off1, c_off0 - c_off1);
        if (((c_off0 - c_off1) < 1.95) || ((c_off0 - c_off1) > 2.05)) begin
            $error("FAIL TEST 3: adc_offset subtraction error");
            err_cnt++;
        end
        off_corr_en = 1'b0; adc_off_reg = '0;

        //----------------------------------------------------------------------
        // TEST 4: 2-swing Grace-Hurst-Lewis A/B bootstrapping + ML PWL LUT
        //         Severe OTA compression: A0=750, drop=18 dB across STG 0..7!
        //----------------------------------------------------------------------
        load_hybrid_weights();
        last_2b_en = 1'b1;
        nl_corr_en = 1'b0;
        nl_c3_pk = '0; nl_c5_pk = '0; nl_c7_pk = '0;
        // Phase A linear calibration back-to-front (STG 7..0)
        for (int s = NCAL - 1; s >= 0; s--) calibrate_stage_lin(s);
        measure_inl(129, inl_lin, "/home/lxusers/c/crgrace/projects/automation/cadence_automation/reports/audit_verification/after/rtl_inl_lin_only.csv");

        // Now enable 2-swing ML NL A/B bootstrapping on STG 0..3 (4 passes)
        nl_corr_en = 1'b1;
        for (int k = 0; k < 4; k++) rho_acc[k] = 0.0;
        for (int s = 3; s >= 0; s--) begin
            for (int p = 0; p < 4; p++) begin
                calibrate_stage_lin(s);
                measure_rho_q16(s, rho_meas);
                rho_acc[s] = rho_acc[s] + 0.875 * rho_meas;
                if (rho_acc[s] < 0.0) rho_acc[s] = 0.0;
                rho_query = 12'(int'(rho_acc[s] * 65536.0));
                #1;
                nl_c3_pk[s*12 +: 12] = pwl_c3;
                nl_c5_pk[s*12 +: 12] = pwl_c5;
                nl_c7_pk[s*12 +: 12] = pwl_c7;
            end
            calibrate_stage_lin(s);
            $display("  [ML_NL] STG%0d rho=%.5f -> c3=%0d c5=%0d c7=%0d (sat=%0d)",
                     s, rho_acc[s], nl_c3_pk[s*12 +: 12], nl_c5_pk[s*12 +: 12], nl_c7_pk[s*12 +: 12], pwl_sat);
        end
        measure_inl(129, inl_ml, "/home/lxusers/c/crgrace/projects/automation/cadence_automation/reports/audit_verification/after/rtl_inl_ml_nl.csv");
        $display("[TEST 4] Severe OTA (A0=750, 18 dB drop): Linear INL=%.3f LSB -> 2-Swing ML-NL INL=%.3f LSB",
                 inl_lin, inl_ml);
        if (inl_ml >= inl_lin) begin
            $error("FAIL TEST 4: ML-NL calibration did not improve INL (%.3f >= %.3f)", inl_ml, inl_lin);
            err_cnt++;
        end

        //----------------------------------------------------------------------
        // TEST 5: Tier-4 TPDF rounding dither on sub-radix 1.9 pipeline
        //   Authentic non-integer state spacing: 6.35 raw states / 14b LSB
        //   (step = 161/1024 = 0.1572 LSB). Without TPDF, bins catch 6 or 7
        //   states -> deterministic +/-0.09..0.15 LSB DNL comb.
        //----------------------------------------------------------------------
        for (int b = 0; b < 256; b++) begin
            hist_no_dith[b] = 0; hist_tpdf[b] = 0;
        end
        begin
            int n_samp, idx, total_in, total_tpdf;
            int n_lo, n_hi;
            real sum_h0, sum_h1;
            // 32 codes * 1024 uniform samples/code = 32768 samples (low shot variance)
            // Quantized to radix-1.9 discrete sub-radix states (step = 161/1024 LSB)
            n_samp = 32768;
            tpdf_ramp_mode = 1'b1;
            dith_en = 1'b0; tpdf_en = 1'b0;
            for (int k = 0; k < n_samp; k++) begin
                // Continuous ramp quantized to 161-unit discrete sub-radix grid (simulates 1.9^-17)
                int raw_q;
                raw_q = (((k * 32) / 1024) * 161 + ((k * 1024) / 32768) * 161) ;
                // Cleaner exact formula: span 0..32 LSBs -> k in [0..32767] -> u = k (1/1024 LSB)
                tpdf_ramp_val = DW'((k / 161) * 161);
                @(posedge clk); #1;
                idx = int'(out_14b);
                if (idx >= 0 && idx < 256) hist_no_dith[idx]++;
            end
            dith_en = 1'b1; tpdf_en = 1'b1;
            for (int k = 0; k < n_samp; k++) begin
                tpdf_ramp_val = DW'((k / 161) * 161);
                @(posedge clk); #1;
                idx = int'(out_14b);
                if (idx >= 0 && idx < 256) hist_tpdf[idx]++;
            end
            tpdf_ramp_mode = 1'b0;
            n_lo = 4; n_hi = 28;
            sum_h0 = 0.0; sum_h1 = 0.0;
            for (int b = n_lo; b <= n_hi; b++) begin
                sum_h0 += real'(hist_no_dith[b]);
                sum_h1 += real'(hist_tpdf[b]);
            end
            mean_h = sum_h0 / real'(n_hi - n_lo + 1);
            max_dnl_no = 0.0; max_dnl_tpdf = 0.0;
            fp_dnl = $fopen("/home/lxusers/c/crgrace/projects/automation/cadence_automation/reports/audit_verification/after/rtl_tpdf_dnl.csv", "w");
            $fwrite(fp_dnl, "code,dnl_no_tpdf,dnl_tpdf\n");
            for (int b = n_lo; b <= n_hi; b++) begin
                real d0, d1;
                d0 = (real'(hist_no_dith[b]) / mean_h) - 1.0;
                d1 = (real'(hist_tpdf[b])    / (sum_h1 / real'(n_hi - n_lo + 1))) - 1.0;
                if ((d0 < 0.0 ? -d0 : d0) > max_dnl_no)   max_dnl_no   = (d0 < 0.0 ? -d0 : d0);
                if ((d1 < 0.0 ? -d1 : d1) > max_dnl_tpdf) max_dnl_tpdf = (d1 < 0.0 ? -d1 : d1);
                $fwrite(fp_dnl, "%0d,%.4f,%.4f\n", b, d0, d1);
            end
            $fclose(fp_dnl);
        end
        $display("[TEST 5] Tier-4 TPDF rounder: max|DNL| Before=%.4f LSB -> After=%.4f LSB",
                 max_dnl_no, max_dnl_tpdf);
        if (max_dnl_tpdf >= max_dnl_no) begin
            $error("FAIL TEST 5: TPDF dither did not reduce DNL");
            err_cnt++;
        end

        if (err_cnt == 0) begin
            $display("gigasphere_180nm_audit_tb: ALL 5 AUDIT TESTS PASSED.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : gigasphere_180nm_audit_tb
