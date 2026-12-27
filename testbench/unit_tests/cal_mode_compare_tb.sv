//==============================================================================
// Testbench: cal_mode_compare_tb
// Description: End-to-end closed-loop verification & 5-way calibration
//              comparison on a single-channel 17-MDAC + 2b-Flash GigaSphere
//              pipeline ADC (3.6 V_pp,diff, TSMC 180nm MS G nominal rails):
//
//              Part A — SPI Sigma-Delta DAC Register & Override Check:
//                - Write/read SD_DAC_CFG (13'h1038) & SD_DAC_CODE_{LO,MID,HI}
//                  (13'h1039..13'h103B) for +0.50 FS static override using
//                  2nd-order CIFB + TPDF dither; verify sd_cal_active == 1 and
//                  sd_rc_filter settles to +0.900 V (< 0.5 LSB_14 error).
//
//              Part B — 5-Way Calibration Comparison (same ADC instance):
//                1. No Calibration           (ideal default weights, NL off)
//                2. Linear Cal Only          (8-stage cal_engine, NL off)
//                3. Linear + PWL (Mode 0)    (odd-order OTA poly, CAL_5=0x24)
//                4. Linear + Legendre (M1)   (SD DAC L2/L3/L5 + 512x9b LUT)
//                5. Both (Mode 0 -> Mode 1)  (cascade CAL_5[7]=1)
//
//              ADC non-idealities:
//                - 5% capacitor mismatch & +/-20 mV comp offsets (stages 0..7)
//                - Realistic pipeline OTAs: A0=1500, ota_gain_drop_db=4.0 dB
//                - Smooth front-end/S&H bow: odd (-1.35*(u^3-u) - 0.25*(u^5-u))
//                  + even (+0.45*(u^2-1.0)) in LSB_14
//==============================================================================
module cal_mode_compare_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int  ADDR_W = EXT_ADDR_W;      // 13
    localparam int  DATA_W = WEIGHT_WIDTH;    // 24
    localparam real VREFP  = VREFP_NOM;       // 2.55 V
    localparam real VREFN  = VREFN_NOM;       // 0.75 V
    localparam real VREFD  = VREFP - VREFN;   // 1.80 V (3.6 V_pp,diff)
    localparam real VCMO   = VCMO_NOM;        // 1.65 V
    localparam real LSB14  = (2.0 * VREFD) / 16384.0; // 219.73 uV
    localparam int  N_SWP  = 129;
    localparam real U_MAX  = 0.90;

    int err_cnt = 0;

    logic clk_adc = 1'b0;
    logic reset_n = 1'b0;
    always #10 clk_adc = ~clk_adc;

    // Analog <-> Digital interconnect
    logic [0:NUM_STAGES-1]     msb [0:0];
    logic [0:NUM_STAGES-1]     lsb [0:0];
    logic [0:0]                clk1;
    logic [0:0]                clk2;
    logic [DATA_W-1:0]         synced_adc_cal [0:0];
    logic [0:NUM_STAGES-1]     synced_msb     [0:0];
    logic [0:NUM_STAGES-1]     synced_lsb     [0:0];
    logic [0:0]                lms_diag_valid;
    logic [0:0]                busy;
    logic                      sd_dac_bit, sd_cal_active, sd_dac_ovf_warn;
    logic                      sd_sw_refp_p, sd_sw_refn_p, sd_sw_refp_n, sd_sw_refn_n;
    logic                      sd_sw_rz_cm, sd_sw_mcal_en;
    logic                      nl_busy, nl_done, nl_sat_warn;
    logic [0:0]                adc_force_refp, adc_force_refn, adc_force_cm;
    logic [0:0]                adc_force_msb, adc_force_lsb, adc_caldac_ctrl;
    logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage [0:0];

    // SPI pins
    logic piso;
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    // Bench stimulus & SD RC filter mux
    real bench_vip_r = VCMO;
    real bench_vin_r = VCMO;
    real rc_vp_r, rc_vn_r;
    real vip_r, vin_r;
    logic nl_fe_en = 1'b0; // Enable smooth frontend/S&H nonlinearity in Part B

    sd_rc_filter #(.ALPHA(0.004)) u_sd_rc (
        .vout_p_r  (rc_vp_r),
        .vout_n_r  (rc_vn_r),
        .sd_bit_in (sd_dac_bit),
        .en        (sd_cal_active),
        .vrefp_r   (VREFP),
        .vrefn_r   (VREFN),
        .vcmo_r    (VCMO),
        .clk       (clk_adc),
        .reset_n   (reset_n)
    );

    // Mux SD RC filter onto ADC input when sd_cal_active == 1; apply smooth
    // front-end/S&H nonlinearity (odd compression + even asymmetry, both
    // vanishing at u = +/-1) after the mux so Part B normal & Mode 1 see it.
    always_comb begin : vin_mux
        real raw_vid, u_in, u2, u3, u5, v_nl;
        if (sd_cal_active) begin
            raw_vid = rc_vp_r - rc_vn_r;
        end else begin
            raw_vid = bench_vip_r - bench_vin_r;
        end
        u_in = raw_vid / VREFD;
        u2   = u_in * u_in;
        u3   = u2 * u_in;
        u5   = u3 * u2;
        if (nl_fe_en) begin
            v_nl = (-1.35 * (u3 - u_in) - 0.25 * (u5 - u_in) + 0.45 * (u2 - 1.0)) * LSB14;
        end else begin
            v_nl = 0.0;
        end
        vip_r = VCMO + 0.5 * (raw_vid + v_nl);
        vin_r = VCMO - 0.5 * (raw_vid + v_nl);
    end : vin_mux

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) u_adc (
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

    gigasphere_dig_top #(
        .NUM_CHANNELS        (1),
        .ENABLE_NL_MODE0_PWL (1'b1),
        .ENABLE_NL_MODE1_SD  (1'b1)
    ) u_dig_top (
        .synced_adc_cal      (synced_adc_cal),
        .synced_msb          (synced_msb),
        .synced_lsb          (synced_lsb),
        .lms_diag_valid      (lms_diag_valid),
        .busy                (busy),
        .sd_dac_bit          (sd_dac_bit),
        .sd_cal_active       (sd_cal_active),
        .sd_dac_ovf_warn     (sd_dac_ovf_warn),
        .sd_sw_refp_p        (sd_sw_refp_p),
        .sd_sw_refn_p        (sd_sw_refn_p),
        .sd_sw_refp_n        (sd_sw_refp_n),
        .sd_sw_refn_n        (sd_sw_refn_n),
        .sd_sw_rz_cm         (sd_sw_rz_cm),
        .sd_sw_mcal_en       (sd_sw_mcal_en),
        .nl_busy             (nl_busy),
        .nl_done             (nl_done),
        .nl_sat_warn         (nl_sat_warn),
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
    // Helpers
    //--------------------------------------------------------------------------
    function automatic real rabs(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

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

    task automatic set_stage_params(
        input int  stg,
        input real cap_val,
        input real v1_val,
        input real v2_val,
        input real a0_val,
        input real drop_db
    );
        case (stg)
            0: begin
                u_adc.gen_stage[0].gen_first.u_stage.cap_mm           = cap_val;
                u_adc.gen_stage[0].gen_first.u_stage.voff1            = v1_val;
                u_adc.gen_stage[0].gen_first.u_stage.voff2            = v2_val;
                u_adc.gen_stage[0].gen_first.u_stage.a                = a0_val;
                u_adc.gen_stage[0].gen_first.u_stage.ota_gain_drop_db = drop_db;
            end
            1: begin
                u_adc.gen_stage[1].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[1].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[1].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[1].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[1].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            2: begin
                u_adc.gen_stage[2].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[2].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[2].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[2].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[2].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            3: begin
                u_adc.gen_stage[3].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[3].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[3].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[3].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[3].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            4: begin
                u_adc.gen_stage[4].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[4].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[4].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[4].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[4].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            5: begin
                u_adc.gen_stage[5].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[5].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[5].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[5].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[5].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            6: begin
                u_adc.gen_stage[6].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[6].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[6].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[6].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[6].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            7: begin
                u_adc.gen_stage[7].gen_cal.u_stage.cap_mm             = cap_val;
                u_adc.gen_stage[7].gen_cal.u_stage.voff1              = v1_val;
                u_adc.gen_stage[7].gen_cal.u_stage.voff2              = v2_val;
                u_adc.gen_stage[7].gen_cal.u_stage.a                  = a0_val;
                u_adc.gen_stage[7].gen_cal.u_stage.ota_gain_drop_db   = drop_db;
            end
            default: ;
        endcase
    endtask

    // 129-point sweep across [-U_MAX, +U_MAX]*VREFD with LS linear fit removed
    task automatic measure_inl(
        output real max_inl,
        output real rms_inl,
        output real err_out [0:N_SWP-1],
        output real u_out   [0:N_SWP-1]
    );
        real codes [0:N_SWP-1];
        real sum_u, sum_c, sum_uu, sum_uc, denom, slope, intercept;
        real vid_in, fit_c, e_lsb, sum_sq;
        sum_u  = 0.0;
        sum_c  = 0.0;
        sum_uu = 0.0;
        sum_uc = 0.0;
        for (int k = 0; k < N_SWP; k++) begin
            u_out[k]    = (real'(2 * k - (N_SWP - 1)) / real'(N_SWP - 1)) * U_MAX;
            vid_in      = u_out[k] * VREFD;
            bench_vip_r = VCMO + 0.5 * vid_in;
            bench_vin_r = VCMO - 0.5 * vid_in;
            // Wait >= 24 clocks for full 18-stage ADC + pwl_nl_corr + LUT settle
            repeat (24) @(posedge clk_adc);
            #1;
            codes[k] = real'($signed(synced_adc_cal[0]));
            sum_u   += u_out[k];
            sum_c   += codes[k];
            sum_uu  += u_out[k] * u_out[k];
            sum_uc  += u_out[k] * codes[k];
        end
        denom     = real'(N_SWP) * sum_uu - sum_u * sum_u;
        slope     = (real'(N_SWP) * sum_uc - sum_u * sum_c) / denom;
        intercept = (sum_c - slope * sum_u) / real'(N_SWP);

        max_inl = 0.0;
        sum_sq  = 0.0;
        for (int k = 0; k < N_SWP; k++) begin
            fit_c      = intercept + slope * u_out[k];
            e_lsb      = ((codes[k] - fit_c) / slope) * 8192.0;
            err_out[k] = e_lsb;
            if (rabs(e_lsb) > max_inl) max_inl = rabs(e_lsb);
            sum_sq += e_lsb * e_lsb;
        end
        rms_inl = $sqrt(sum_sq / real'(N_SWP));
    endtask

    task automatic run_linear_cal();
        int timeout;
        spi_write(13'h1022, 8'h01); // enable ch0 only
        spi_write(13'h1027, 8'h80); // CAL_8[7]=1 -> cal_stages MSB=1
        spi_write(13'h1020, 8'h00); // meas_cycles=4'd0 (fast), cal_stages[2:0]=0 -> 8 stages
        spi_write(13'h101F, 8'h01); // Direct Avg linear cal start
        timeout = 0;
        while (!busy[0] && timeout < 200) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (!busy[0]) begin
            $display("FAIL: linear cal busy never asserted");
            err_cnt++;
        end
        timeout = 0;
        while (busy[0] && timeout < 400000) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (busy[0]) begin
            $display("FAIL: linear cal timed out");
            err_cnt++;
        end
        spi_write(13'h101F, 8'h00);
        repeat (16) @(posedge clk_adc);
    endtask

    task automatic run_mode1_nl_cal(input logic [7:0] cal5_start, input logic [7:0] cal5_hold);
        int timeout;
        spi_write(13'h1025, 8'h68);      // CAL_6: 256 steps (2^8), avg_log2=6 (64 samples)
        spi_write(13'h1026, 8'h40);      // CAL_7: sd_n_settle = 1024 cycles (~4.1 tau @ ALPHA=0.004)
        spi_write(13'h1024, cal5_start); // CAL_5: start Mode 1 (single or cascade)
        timeout = 0;
        while (!nl_done && timeout < 1000000) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (!nl_done) begin
            $display("FAIL: Mode 1 NL cal timed out (cal5=0x%02h)", cal5_start);
            err_cnt++;
        end
        $display("    Mode 1 diag (LSB14): g0=%.3f g1=%.3f g2=%.3f g3=%.3f g5=%.3f sat=%0b",
                 real'($signed(u_dig_top.u_nl_cal.gen_mode1.u_mode1.diag_g0_q16)) / 65536.0,
                 real'($signed(u_dig_top.u_nl_cal.gen_mode1.u_mode1.diag_g1_q16)) / 65536.0,
                 real'($signed(u_dig_top.u_nl_cal.gen_mode1.u_mode1.diag_g2_q16)) / 65536.0,
                 real'($signed(u_dig_top.u_nl_cal.gen_mode1.u_mode1.diag_g3_q16)) / 65536.0,
                 real'($signed(u_dig_top.u_nl_cal.gen_mode1.u_mode1.diag_g5_q16)) / 65536.0,
                 nl_sat_warn);
        spi_write(13'h1024, cal5_hold);  // clear start, keep en/mode/both active
        repeat (16) @(posedge clk_adc);
    endtask

    // 2x2 least-squares fit of odd residual -(a3*(u^3-s3*u) + a5*(u^5-s5*u))
    // using linearly detrended basis functions to match LS-detrended err_in.
    task automatic fit_pwl_odd_coeffs(
        input  real err_in [0:N_SWP-1],
        input  real u_in   [0:N_SWP-1],
        output logic signed [15:0] c3_q14_out,
        output logic signed [15:0] c5_q14_out
    );
        real su2, su4, su6, s3, s5;
        real s33, s35, s55, s3y, s5y, det, c3_f, c5_f, u, u2, p3, p5, y_tgt;
        int  c3_i, c5_i;
        su2 = 0.0; su4 = 0.0; su6 = 0.0;
        for (int k = 0; k < N_SWP; k++) begin
            u    = u_in[k];
            u2   = u * u;
            su2 += u2;
            su4 += u2 * u2;
            su6 += u2 * u2 * u2;
        end
        s3  = su4 / su2;
        s5  = su6 / su2;
        s33 = 0.0; s35 = 0.0; s55 = 0.0; s3y = 0.0; s5y = 0.0;
        for (int k = 0; k < N_SWP; k++) begin
            u     = u_in[k];
            u2    = u * u;
            p3    = u * (u2 - s3);
            p5    = u * (u2 * u2 - s5);
            y_tgt = -err_in[k];
            s33  += p3 * p3;
            s35  += p3 * p5;
            s55  += p5 * p5;
            s3y  += p3 * y_tgt;
            s5y  += p5 * y_tgt;
        end
        det  = s33 * s55 - s35 * s35;
        c3_f = ( s55 * s3y - s35 * s5y) / det;
        c5_f = (-s35 * s3y + s33 * s5y) / det;
        c3_i = int'(c3_f * 16384.0);
        c5_i = int'(c5_f * 16384.0);
        if (c3_i >  32767) c3_i =  32767;
        if (c3_i < -32768) c3_i = -32768;
        if (c5_i >  32767) c5_i =  32767;
        if (c5_i < -32768) c5_i = -32768;
        c3_q14_out = 16'(c3_i);
        c5_q14_out = 16'(c5_i);
        $display("  Mode 0 PWL odd fit: c3=%.4f LSB14 (q14=%0d), c5=%.4f LSB14 (q14=%0d)",
                 c3_f, c3_i, c5_f, c5_i);
    endtask

    //--------------------------------------------------------------------------
    // Main Test Sequence
    //--------------------------------------------------------------------------
    initial begin : main_seq
        logic [7:0] rd_cfg, rd_lo, rd_mid, rd_hi;
        real rc_sum, rc_mean, rc_err_lsb14;
        real max_nocal, rms_nocal;
        real max_lin,   rms_lin;
        real max_pwl,   rms_pwl;
        real max_leg,   rms_leg;
        real max_both,  rms_both;
        real err_arr [0:N_SWP-1];
        real u_arr   [0:N_SWP-1];
        logic signed [15:0] fit_c3, fit_c5;

        // Realistic mismatched pipeline ADC + OTA compression (stages 0..7)
        real cap_mm_tbl [8] = '{ 0.042, -0.038,  0.031, -0.045,  0.025, -0.033,  0.028, -0.022};
        real voff1_tbl  [8] = '{ 0.015, -0.012,  0.018, -0.010,  0.014, -0.016,  0.011, -0.009};
        real voff2_tbl  [8] = '{-0.014,  0.017, -0.011,  0.015, -0.013,  0.009, -0.016,  0.012};

        $display("===================================================================");
        $display(" cal_mode_compare_tb: SPI SD-DAC + 5-Way Calibration Comparison");
        $display("===================================================================");

        reset_n = 1'b0;
        repeat (5) @(posedge clk_adc);
        reset_n = 1'b1;
        repeat (16) @(posedge clk_adc);

        //----------------------------------------------------------------------
        // Part A: SPI Sigma-Delta DAC Control & Static Override Verification
        //----------------------------------------------------------------------
        $display("\n--- Part A: SPI SD-DAC Registers & +0.50 FS Override ---");
        // +0.50 FS = 18'sd65536 = 18'h1_0000
        spi_write(13'h1039, 8'h00); // SD_DAC_CODE_LO
        spi_write(13'h103A, 8'h00); // SD_DAC_CODE_MID
        spi_write(13'h103B, 8'h01); // SD_DAC_CODE_HI
        // SD_DAC_CFG: ext_en=1, ext_code_en=1, dither_bits=1, dither_en=1, order_sel=1 -> 0xC7
        spi_write(13'h1038, 8'hC7);

        spi_read(13'h1038, rd_cfg);
        spi_read(13'h1039, rd_lo);
        spi_read(13'h103A, rd_mid);
        spi_read(13'h103B, rd_hi);
        $display("  SPI readback: CFG=0x%02h CODE=0x%02h_%02h_%02h sd_cal_active=%0b",
                 rd_cfg, rd_hi, rd_mid, rd_lo, sd_cal_active);
        if (rd_cfg !== 8'hC7 || rd_lo !== 8'h00 || rd_mid !== 8'h00 || rd_hi !== 8'h01 ||
            !sd_cal_active) begin
            $display("FAIL [PartA-SPI]: Unexpected register readback or sd_cal_active=0");
            err_cnt++;
        end

        // Wait for sd_rc_filter (ALPHA=0.004) to settle and average 2048 cycles
        repeat (3000) @(posedge clk_adc);
        rc_sum = 0.0;
        for (int i = 0; i < 2048; i++) begin
            @(posedge clk_adc);
            rc_sum += (rc_vp_r - rc_vn_r);
        end
        rc_mean      = rc_sum / 2048.0;
        rc_err_lsb14 = (rc_mean - 0.900) / LSB14;
        $display("  SPI override +0.50 FS: RC mean=%.5f V (exp=0.90000 V, err=%.3f LSB14, ovf=%0b)",
                 rc_mean, rc_err_lsb14, sd_dac_ovf_warn);
        if (rabs(rc_err_lsb14) > 0.5 || sd_dac_ovf_warn) begin
            $display("FAIL [PartA-RC]: Override voltage out of spec");
            err_cnt++;
        end else begin
            $display("PASS [PartA]: SPI SD-DAC config & static override verified");
        end

        // Restore default SD_DAC_CFG (1st-order NRZ, 2-bit TPDF dither, override off)
        spi_write(13'h1038, 8'h06);
        repeat (16) @(posedge clk_adc);

        //----------------------------------------------------------------------
        // Part B: 5-Way Calibration Comparison on Realistic Nonlinear ADC
        //----------------------------------------------------------------------
        $display("\n--- Part B: 5-Way Calibration Comparison ---");
        nl_fe_en = 1'b1; // Smooth odd+even front-end/S&H bow
        for (int s = 0; s < 8; s++) begin
            set_stage_params(s, cap_mm_tbl[s], voff1_tbl[s], voff2_tbl[s],
                             1500.0, 4.0);
        end

        // 1. No Calibration (default ideal weights, NL off)
        spi_write(13'h1024, 8'h04); // CAL_5: nl_cal_en=0
        spi_write(13'h101F, 8'h02); // load_calib_defaults
        spi_write(13'h101F, 8'h00);
        measure_inl(max_nocal, rms_nocal, err_arr, u_arr);
        $display("  [1] No Calibration        : Max |INL| = %8.3f LSB14, RMS = %7.3f LSB14",
                 max_nocal, rms_nocal);

        // 2. Linear Calibration Only (8 stages, NL off)
        run_linear_cal();
        measure_inl(max_lin, rms_lin, err_arr, u_arr);
        $display("  [2] Linear Cal Only       : Max |INL| = %8.3f LSB14, RMS = %7.3f LSB14",
                 max_lin, rms_lin);

        // 3. Linear + Mode 0 (PWL OTA NL, odd-order polynomial)
        fit_pwl_odd_coeffs(err_arr, u_arr, fit_c3, fit_c5);
        u_dig_top.u_nl_cal.gen_mode0.u_mode0.u_ctrl.ch_c3[0] = fit_c3;
        u_dig_top.u_nl_cal.gen_mode0.u_mode0.u_ctrl.ch_c5[0] = fit_c5;
        u_dig_top.u_nl_cal.gen_mode0.u_mode0.u_ctrl.ch_c7[0] = 16'sd0;
        spi_write(13'h1024, 8'h24); // CAL_5: en=1, mode=0 (PWL), both=0, stages=4
        measure_inl(max_pwl, rms_pwl, err_arr, u_arr);
        $display("  [3] Linear + PWL (Mode 0) : Max |INL| = %8.3f LSB14, RMS = %7.3f LSB14",
                 max_pwl, rms_pwl);

        // 4. Linear + Mode 1 (Sigma-Delta DAC Legendre L2/L3/L5 + 512x9b Delta LUT)
        spi_write(13'h1038, 8'h06); // SD_DAC_CFG: 1st-order NRZ, 2-bit TPDF dither
        run_mode1_nl_cal(8'h74, 8'h34); // CAL_5: en=1, mode=1, both=0, start pulse
        measure_inl(max_leg, rms_leg, err_arr, u_arr);
        $display("  [4] Linear + Legendre(M1) : Max |INL| = %8.3f LSB14, RMS = %7.3f LSB14",
                 max_leg, rms_leg);

        // 5. Both: Linear + Mode 0 PWL -> Mode 1 Sigma-Delta DAC Legendre/LUT Cascade
        run_mode1_nl_cal(8'hF4, 8'hB4); // CAL_5: both=1, en=1, mode=1, start pulse
        measure_inl(max_both, rms_both, err_arr, u_arr);
        $display("  [5] Both (PWL + Legendre) : Max |INL| = %8.3f LSB14, RMS = %7.3f LSB14",
                 max_both, rms_both);

        // Summary table
        $display("\n===================================================================");
        $display(" 5-Way Calibration Comparison Summary (14-bit LSBs, 129-pt sweep)");
        $display("-------------------------------------------------------------------");
        $display("  Mode                      |  Peak |INL| (LSB14) | RMS INL (LSB14)");
        $display("  --------------------------+---------------------+----------------");
        $display("  1. No Calibration         | %19.3f | %14.3f", max_nocal, rms_nocal);
        $display("  2. Linear Cal Only        | %19.3f | %14.3f", max_lin,   rms_lin);
        $display("  3. Linear + PWL (Mode 0)  | %19.3f | %14.3f", max_pwl,   rms_pwl);
        $display("  4. Linear + Legendre (M1) | %19.3f | %14.3f", max_leg,   rms_leg);
        $display("  5. Both (PWL -> Legendre) | %19.3f | %14.3f", max_both,  rms_both);
        $display("===================================================================");

        // Monotonic / comparative assertions
        if (!(max_lin < max_nocal)) begin
            $display("FAIL [Cmp1]: Linear cal did not improve over No Calibration");
            err_cnt++;
        end
        if (!(rms_pwl < rms_lin)) begin
            $display("FAIL [Cmp2]: Mode 0 PWL did not improve RMS INL over Linear only");
            err_cnt++;
        end
        if (!(max_leg < max_lin && rms_leg < rms_lin)) begin
            $display("FAIL [Cmp3]: Mode 1 Legendre did not improve over Linear only");
            err_cnt++;
        end
        if (!(max_both <= (max_leg + 0.15) && rms_both < rms_pwl)) begin
            $display("FAIL [Cmp4]: Cascade Both did not match Legendre / beat PWL");
            err_cnt++;
        end

        if (err_cnt == 0) begin
            $display("TEST_PASSED (cal_mode_compare_tb: 0 errors)");
        end else begin
            $display("TEST_FAILED (cal_mode_compare_tb: %0d errors)", err_cnt);
        end
        $finish;
    end : main_seq

endmodule : cal_mode_compare_tb
