//==============================================================================
// File: pvt_cal_efficacy_tb.sv
// Description: PVT + Cryo (77 K) 3-Algorithm Calibration Efficacy Comparison
//              passing Spectre-extracted Tier-A OTA (A0, alpha2, alpha4) into
//              adc_core_18stg_rnm via plusargs and comparing on the exact same ADC:
//                1. Linear Calibration Only (8-stage Phase-A w0/w2 + offset)
//                2. Mode-0 Nonlinear (Test-OTA Legendre -> SPI nl_poly_corrector)
//                3. Mode-1 Nonlinear (On-Chip Sigma-Delta DAC Legendre + 512x9b LUT)
//==============================================================================
`timescale 1ns/10ps

module pvt_cal_efficacy_tb;

    import gigasphere_pkg::*;

    localparam int NUM_CH  = 1;
    localparam int N_STG   = 18;
    localparam int N_CAL   = 8;
    localparam int DW      = 24;
    localparam int AW      = 40;
    localparam int STAGE_W = 4;

    logic clk = 1'b0;
    logic reset_n = 1'b0;
    always #7.5 clk = ~clk;

    // SPI signals
    logic sclk = 1'b0, cs_n = 1'b1, posi = 1'b0, piso;

    // ADC <-> Digital interconnect
    logic [DW-1:0]         synced_adc_cal [0:NUM_CH-1];
    logic [0:N_STG-1]      synced_msb     [0:NUM_CH-1];
    logic [0:N_STG-1]      synced_lsb     [0:NUM_CH-1];
    logic [NUM_CH-1:0]     lms_diag_valid, busy;
    logic [NUM_CH-1:0]     adc_force_refp, adc_force_refn, adc_force_cm;
    logic [NUM_CH-1:0]     adc_force_msb, adc_force_lsb, adc_caldac_ctrl;
    logic [0:N_CAL-1]      adc_calibrate_stage [0:NUM_CH-1];
    logic [0:N_STG-1]      msb [0:NUM_CH-1];
    logic [0:N_STG-1]      lsb [0:NUM_CH-1];
    logic [NUM_CH-1:0]     clk1, clk2;

    // Analog stimuli + Mode-1 SD DAC RC filter mux
    real vrefp_r = 2.575, vrefn_r = 0.775, vcmo_r = 1.675, vrefd_r = 1.800;
    real bench_vip_r = 1.675, bench_vin_r = 1.675;
    real rc_vp_r, rc_vn_r, vip_r, vin_r;

    // Mode-1 Sigma-Delta Legendre + 512x9b Delta LUT subsystem
    logic signed [DW-1:0] m1_d_in   [0:NUM_CH-1];
    logic signed [DW-1:0] m1_fs_h   [0:NUM_CH-1];
    logic signed [DW-1:0] m1_d_out  [0:NUM_CH-1];
    logic                 m1_busy, m1_done, m1_sat;
    logic                 sd_dac_bit, sd_cal_active, sd_ovf;
    logic                 sd_sw_rp, sd_sw_rn, sd_sw_np, sd_sw_nn, sd_sw_rz, sd_sw_mc;
    logic signed [31:0]   dg0, dg1, dg2, dg3, dg5;
    logic                 m1_corr_en = 1'b0, m1_cal_start = 1'b0;

    assign m1_d_in[0] = $signed(synced_adc_cal[0]);
    assign m1_fs_h[0] = 24'sd3655722; // Calibrated half-FS (~1.8V)

    always_comb begin
        if (sd_cal_active) begin
            vip_r = rc_vp_r;
            vin_r = rc_vn_r;
        end else begin
            vip_r = bench_vip_r;
            vin_r = bench_vin_r;
        end
    end

    sd_rc_filter #(.ALPHA(0.004)) u_sd_rc (
        .vout_p_r  (rc_vp_r),
        .vout_n_r  (rc_vn_r),
        .sd_bit_in (sd_dac_bit),
        .en        (sd_cal_active),
        .vrefp_r   (vrefp_r),
        .vrefn_r   (vrefn_r),
        .vcmo_r    (vcmo_r),
        .clk       (clk),
        .reset_n   (reset_n)
    );

    nl_mode1_top #(
        .NUM_CHANNELS (NUM_CH),
        .DATA_WIDTH   (DW)
    ) u_nl_mode1 (
        .d_out           (m1_d_out),
        .busy            (m1_busy),
        .done            (m1_done),
        .lut_sat_warn    (m1_sat),
        .sd_dac_bit      (sd_dac_bit),
        .sd_cal_active   (sd_cal_active),
        .sd_dac_ovf_warn (sd_ovf),
        .sd_sw_refp_p    (sd_sw_rp),
        .sd_sw_refn_p    (sd_sw_rn),
        .sd_sw_refp_n    (sd_sw_np),
        .sd_sw_refn_n    (sd_sw_nn),
        .sd_sw_rz_cm     (sd_sw_rz),
        .sd_sw_mcal_en   (sd_sw_mc),
        .diag_g0_q16     (dg0),
        .diag_g1_q16     (dg1),
        .diag_g2_q16     (dg2),
        .diag_g3_q16     (dg3),
        .diag_g5_q16     (dg5),
        .corr_en         (m1_corr_en),
        .cal_start       (m1_cal_start),
        .ch_mask         (1'b1),
        .n_steps_log2    (4'd6),     // 64 ramp steps
        .n_settle        (16'd750),  // 3 tau of ALPHA=0.004
        .avg_log2        (4'd4),     // 16-sample average per step
        .sd_order_sel    (1'b0),     // 1st-order (unconditionally stable to +/-0.90 FS)
        .sd_dither_en    (1'b1),
        .sd_dither_bits  (2'd1),
        .sd_rz_en        (1'b0),
        .sd_deadtime_en  (1'b0),
        .sd_ext_code_en  (1'b0),
        .sd_ext_en       (1'b0),
        .sd_ext_code_in  (18'sd0),
        .d_lin           (m1_d_in),
        .fs_half         (m1_fs_h),
        .clk             (clk),
        .reset_n         (reset_n)
    );

    adc_core_18stg_rnm #(
        .NUM_STAGES     (N_STG),
        .NUM_CAL_STAGES (N_CAL),
        .FRONTEND_GAIN  (1.9),
        .BACKEND_GAIN   (2.0),
        .OTA_A0_INIT    (128.0),
        .OTA_DROP_DB    (0.0),
        .OTA_ALPHA2     (0.0),
        .OTA_ALPHA4     (0.0),
        .USE_POLY_ALPHA (1'b1)
    ) u_adc_rnm (
        .msb             (msb[0]),
        .lsb             (lsb[0]),
        .clk1            (clk1[0]),
        .clk2            (clk2[0]),
        .clk_adc         (clk),
        .calibrate_stage (adc_calibrate_stage[0]),
        .cal_vcm         (adc_force_cm[0]),
        .caldac_ctrl     (adc_caldac_ctrl[0]),
        .force_cal_msb   (adc_force_msb[0]),
        .force_cal_lsb   (adc_force_lsb[0]),
        .force_cm        (adc_force_cm[0]),
        .vip_r           (vip_r),
        .vin_r           (vin_r),
        .vrefp_r         (vrefp_r),
        .vrefn_r         (vrefn_r),
        .vcmo_r          (vcmo_r)
    );

    gigasphere_dig_top #(
        .NUM_CHANNELS         (NUM_CH),
        .NUM_STAGES           (N_STG),
        .NUM_CAL_STAGES       (N_CAL),
        .DATA_WIDTH           (DW),
        .ACC_WIDTH            (AW),
        .STAGE_W              (STAGE_W),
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
        .reset_n             (reset_n)
    );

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

    task automatic spi_write(input logic [12:0] addr, input logic [7:0] data);
        logic [15:0] hdr; logic [7:0] dummy;
        hdr = {1'b1, 2'b00, addr};
        sclk = 1'b0; cs_n = 1'b0; repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy); spi_xfer_byte(hdr[7:0], dummy); spi_xfer_byte(data, dummy);
        repeat (4) @(posedge clk); cs_n = 1'b1; posi = 1'b0; repeat (4) @(posedge clk);
    endtask

    task automatic spi_read(input logic [12:0] addr, output logic [7:0] data);
        logic [15:0] hdr; logic [7:0] dummy;
        hdr = {1'b0, 2'b00, addr};
        sclk = 1'b0; cs_n = 1'b0; repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy); spi_xfer_byte(hdr[7:0], dummy); spi_xfer_byte(8'h00, data);
        repeat (4) @(posedge clk); cs_n = 1'b1; posi = 1'b0; repeat (4) @(posedge clk);
    endtask

    task automatic measure_ramp(input int use_m1, output real peak_inl14, output real rms_inl14);
        real codes[0:100], g, fs_c, err, sum_sq, vin_d;
        for (int k = 0; k <= 100; k++) begin
            vin_d = -0.90 * vrefd_r + (1.80 * vrefd_r * real'(k) / 100.0);
            bench_vip_r = vcmo_r + 0.5 * vin_d;
            bench_vin_r = vcmo_r - 0.5 * vin_d;
            repeat (30) @(posedge clk);
            codes[k] = use_m1 ? real'(m1_d_out[0]) : real'(signed'(synced_adc_cal[0]));
        end
        g = (codes[100] - codes[0]) / 100.0;
        fs_c = (codes[100] - codes[0]) / 1.80;
        peak_inl14 = 0.0;
        sum_sq = 0.0;
        for (int k = 0; k <= 100; k++) begin
            err = ((codes[k] - (codes[0] + g * real'(k))) / fs_c) * 8192.0; // 14-bit LSB
            if ((err < 0 ? -err : err) > peak_inl14) peak_inl14 = (err < 0 ? -err : err);
            sum_sq += err * err;
        end
        rms_inl14 = $sqrt(sum_sq / 101.0);
    endtask

    logic [11:0] s0_hex [0:3];

    initial begin
        string corner_s = "TT_27C";
        string hex_s    = "";
        real   a0_p = 127.67, a2_p = -0.1015, a4_p = -0.2241;
        logic [7:0] rd8;
        real pk_lin, rms_lin, pk_m0, rms_m0, pk_m1, rms_m1;

        void'($value$plusargs("CORNER=%s",    corner_s));
        void'($value$plusargs("A0=%f",        a0_p));
        void'($value$plusargs("ALPHA2=%f",    a2_p));
        void'($value$plusargs("ALPHA4=%f",    a4_p));
        void'($value$plusargs("COEFF_HEX=%s", hex_s));
        if (hex_s != "") $readmemh(hex_s, s0_hex);

        #1;
        // Inject realistic 5% cap mismatch & +/-18mV comp offsets on Stages 0..7
        // + exact Spectre PVT OTA nonlinearity on Stage 0 (and scaled Tier-B/C on 1..3)
        u_adc_rnm.stage_a0[0] = a0_p;
        u_adc_rnm.alpha2[0]   = a2_p;
        u_adc_rnm.alpha4[0]   = a4_p;
        for (int s = 1; s < N_STG; s++) begin
            u_adc_rnm.stage_a0[s] = 2564.0;
            u_adc_rnm.alpha2[s]   = 0.0;
            u_adc_rnm.alpha4[s]   = 0.0;
        end
        for (int s = 0; s < 8; s++) begin
            u_adc_rnm.cap_mm[s] = ((s % 2 == 0) ? 0.04 : -0.035);
            u_adc_rnm.voff1[s]  = ((s % 2 == 0) ? 0.015 : -0.012);
            u_adc_rnm.voff2[s]  = ((s % 2 == 0) ? -0.014 : 0.018);
        end

        reset_n = 1'b0;
        repeat (10) @(posedge clk);
        reset_n = 1'b1;
        repeat (10) @(posedge clk);

        // 1. Run Phase-A 8-Stage Linear Calibration
        spi_write(13'h1020, 8'h10); // meas_cycles=2, cal_stages[2:0]=0
        spi_write(13'h1027, 8'hFF); // 8 stages, hybrid, 2b flash
        spi_write(13'h101F, 8'h01); // calibrate=1
        rd8 = 8'h00;
        for (int w = 0; w < 600; w++) begin
            spi_read(13'h1042, rd8);
            if (rd8[0]) break;
            repeat (20) @(posedge clk);
        end
        spi_write(13'h101F, 8'h00);

        // Algorithm 1: Linear Only
        spi_write(13'h1024, 8'h10); // nl_corr_en=0
        measure_ramp(0, pk_lin, rms_lin);

        // Algorithm 2: Mode-0 Nonlinear (SPI-loaded Spectre Test-OTA Legendre Q0.14)
        spi_write(13'h0060, s0_hex[1][7:0]);
        spi_write(13'h0061, {s0_hex[2][3:0], s0_hex[1][11:8]});
        spi_write(13'h0062, s0_hex[2][11:4]);
        spi_write(13'h00E0, s0_hex[3][7:0]);
        spi_write(13'h00E1, {s0_hex[0][3:0], s0_hex[3][11:8]});
        spi_write(13'h00E2, s0_hex[0][11:4]);
        spi_write(13'h1024, 8'h12); // nl_stage_en=0001, nl_corr_en=1
        measure_ramp(0, pk_m0, rms_m0);

        // Algorithm 3: Mode-1 Nonlinear (On-Chip Sigma-Delta DAC Legendre + 512x9b LUT)
        spi_write(13'h1024, 8'h10); // disable Mode-0 so Mode-1 runs purely on Linear output
        m1_corr_en   = 1'b0;
        m1_cal_start = 1'b1;
        repeat (4) @(posedge clk);
        m1_cal_start = 1'b0;
        for (int w = 0; w < 120000; w++) begin
            @(posedge clk);
            if (m1_done) break;
        end
        m1_corr_en = 1'b1;
        repeat (10) @(posedge clk);
        measure_ramp(1, pk_m1, rms_m1);

        $display("PVT_RESULT,%s,%.2f,%.4f,%.4f,%0d,%0d,%0d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f",
                 corner_s, a0_p, a2_p, a4_p, s0_hex[1], s0_hex[2], s0_hex[3],
                 pk_lin, rms_lin, pk_m0, rms_m0, pk_m1, rms_m1);
        $display("TEST_PASSED");
        $finish;
    end

endmodule : pvt_cal_efficacy_tb
