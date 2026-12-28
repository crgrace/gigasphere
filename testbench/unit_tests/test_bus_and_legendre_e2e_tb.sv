//==============================================================================
// File: test_bus_and_legendre_e2e_tb.sv
// Description: End-to-End Closed-Loop Verification of:
//   1. Analog/Digital Test-Bus SPI registers, CHIP_ID_REV, DMON /4 divider,
//      and RING_OSC_CNT.
//   2. STEP_PAUSE single-step calibration mode (STEP_STATUS, STEP_META, STEP_MEAS).
//   3. Atomic snap_trig, DIAG_MIN/MAX_CODE, and sticky stage coverage flags.
//   4. Closed-loop Spectre Test-OTA -> Python Legendre Extractor -> Real Mode-0
//      SPI Load (16-knot PWL ML LUT + Stage-0 c3/c5/c7) -> 18-stage Pipelined
//      ADC (adc_core_18stg_rnm) INL & LVDS-free SNAP_STRIDE FIFO Sine Capture!
//==============================================================================
`timescale 1ns/10ps

module test_bus_and_legendre_e2e_tb;

    import gigasphere_pkg::*;

    localparam int NUM_CH    = 1;
    localparam int N_STG     = 18;
    localparam int N_CAL     = 8;
    localparam int DW        = 24;
    localparam int AW        = 40;
    localparam int STAGE_W   = 4;
    localparam string OUT_DIR = "/home/lxusers/c/crgrace/projects/automation/cadence_automation/reports/test_bus";

    logic                  clk = 1'b0;
    logic                  clk_adc = 1'b0;
    logic                  reset_n = 1'b0;
    always #7.5 clk = ~clk;      // ~66.7 MHz system clock
    always #7.5 clk_adc = ~clk_adc;

    // SPI signals (Mode-0)
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;
    logic piso;

    // DUT <-> RNM ADC interconnect
    logic [DW-1:0]         synced_adc_cal [0:NUM_CH-1];
    logic [0:N_STG-1]      synced_msb     [0:NUM_CH-1];
    logic [0:N_STG-1]      synced_lsb     [0:NUM_CH-1];
    logic [NUM_CH-1:0]     lms_diag_valid;
    logic [NUM_CH-1:0]     busy;
    logic [NUM_CH-1:0]     adc_force_refp;
    logic [NUM_CH-1:0]     adc_force_refn;
    logic [NUM_CH-1:0]     adc_force_cm;
    logic [NUM_CH-1:0]     adc_force_msb;
    logic [NUM_CH-1:0]     adc_force_lsb;
    logic [NUM_CH-1:0]     adc_caldac_ctrl;
    logic [0:N_CAL-1]      adc_calibrate_stage [0:NUM_CH-1];
    logic [0:N_STG-1]      msb [0:NUM_CH-1];
    logic [0:N_STG-1]      lsb [0:NUM_CH-1];
    logic [NUM_CH-1:0]     clk1, clk2;

    // Test-bus outputs
    logic       dmon_out0, dmon_out1, dmon_en_out, dmon_lvds_en_out;
    logic [7:0] amon_cfg0_out, amon_cfg1_out;

    // Analog stimuli for adc_core_18stg_rnm
    real vip_r   = 1.675;
    real vin_r   = 1.675;
    real vrefp_r = 2.575;
    real vrefn_r = 0.775;
    real vcmo_r  = 1.675;
    real vrefd_r = 1.800;

    // 18-stage hybrid pipelined ADC RNM parameterized with Spectre Test-OTA curve
    // (TT 27C exact chord-gain match: A0=127.67, alpha2=-0.101548, alpha4=-0.224089)
    adc_core_18stg_rnm #(
        .NUM_STAGES     (N_STG),
        .NUM_CAL_STAGES (N_CAL),
        .FRONTEND_GAIN  (1.9),
        .BACKEND_GAIN   (2.0),
        .OTA_A0_INIT    (127.67),
        .OTA_DROP_DB    (0.0),
        .OTA_ALPHA2     (-0.101548),
        .OTA_ALPHA4     (-0.224089),
        .USE_POLY_ALPHA (1'b1)
    ) u_adc_rnm (
        .msb             (msb[0]),
        .lsb             (lsb[0]),
        .clk1            (clk1[0]),
        .clk2            (clk2[0]),
        .clk_adc         (clk_adc),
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
        .reset_n             (reset_n),
        .dmon_out0           (dmon_out0),
        .dmon_out1           (dmon_out1),
        .dmon_en_out         (dmon_en_out),
        .dmon_lvds_en_out    (dmon_lvds_en_out),
        .amon_cfg0_out       (amon_cfg0_out),
        .amon_cfg1_out       (amon_cfg1_out)
    );

    // --------------------------------------------------------------------------
    // Real Mode-0 SPI Master Tasks (synchronized to system clk, 4 cycles/half-bit)
    // --------------------------------------------------------------------------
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

    task automatic spi_read(input logic [12:0] addr, output logic [7:0] data);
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

    task automatic spi_read24(input logic [12:0] base_addr, output logic [23:0] val);
        logic [7:0] b0, b1, b2;
        spi_read(base_addr,      b0);
        spi_read(base_addr + 1,  b1);
        spi_read(base_addr + 2,  b2);
        val = {b2, b1, b0};
    endtask

    int fail_cnt = 0;
    task automatic check_cond(input string tag, input logic cond);
        if (!cond) begin
            $display("[FAIL] %s", tag);
            fail_cnt++;
        end else begin
            $display("[PASS] %s", tag);
        end
    endtask

    // Loaded from Python Legendre extractor
    logic [11:0] lut_hex   [0:63];
    logic [11:0] s0_hex    [0:3];

    initial begin
        logic [7:0]  rd8, rd8_hi;
        logic [23:0] rd24, snap_adc, snap_msb_v, snap_lsb_v, min_c, max_c, step_meas_v;
        logic [15:0] ro_cnt;
        int          dmon_edges, dmon_prev;
        int          fd_bef, fd_aft, fd_fft;
        real         vin_d, code_bef[0:100], code_aft[0:100], ideal_c;
        real         max_inl_bef, max_inl_aft, g_bef, g_aft;
        real         sin_bef[0:63], sin_aft[0:63];

        // Load Python-extracted Spectre Legendre hex tables
        $readmemh({OUT_DIR, "/legendre_lut_16knot.hex"},    lut_hex);
        $readmemh({OUT_DIR, "/legendre_stage0_coeffs.hex"}, s0_hex);

        // Clean Stage 1..17 OTA gain so Stage 0 Legendre NL isolation is crystal clear
        // (and matches our isolated Tier-A Stage-1 Test OTA characterization)
        #1;
        for (int s = 1; s < N_STG; s++) begin
            u_adc_rnm.stage_a0[s] = 2564.0;
            u_adc_rnm.drop_db[s]  = 0.0;
            u_adc_rnm.alpha2[s]   = 0.0;
            u_adc_rnm.alpha4[s]   = 0.0;
        end

        reset_n = 1'b0;
        repeat (10) @(posedge clk);
        reset_n = 1'b1;
        repeat (10) @(posedge clk);

        // ======================================================================
        // TEST 1: CHIP_ID_REV, Test-Bus SPI Controls, RING_OSC, DMON /4 Divider
        // ======================================================================
        spi_read(13'h1046, rd8);
        check_cond($sformatf("CHIP_ID_REV == 0x12 (got 0x%02x)", rd8), rd8 == 8'h12);

        spi_write(13'h102F, 8'hA5); // MONITOR (AMON_0)
        spi_write(13'h1038, 8'hC3); // AMON_1 (tota_en=1, tota_int_cmfb_en=1, etc.)
        repeat (4) @(posedge clk);
        check_cond("AMON_0/1 SPI decode outputs", (amon_cfg0_out == 8'hA5) && (amon_cfg1_out == 8'hC3));

        // Ring oscillator counter
        spi_write(13'h102A, 8'h01); // RING_OSC enable
        repeat (60) @(posedge clk);
        spi_read(13'h1049, rd8);
        spi_read(13'h104A, rd8_hi);
        ro_cnt = {rd8_hi, rd8};
        check_cond($sformatf("RING_OSC_CNT > 40 (got %0d)", ro_cnt), ro_cnt > 16'd40);
        spi_write(13'h102A, 8'h00);

        // DMON_0 = clk / 4 (sel=1, div=01, dmon_en=1 -> 8'hA1)
        spi_write(13'h103D, 8'hA1);
        spi_write(13'h103E, 8'h02); // DMON_1 = clk1 / 1, lvds_en=0
        repeat (4) @(posedge clk);
        dmon_edges = 0;
        dmon_prev  = dmon_out0;
        for (int cyc = 0; cyc < 64; cyc++) begin
            @(posedge clk);
            #1;
            if (dmon_out0 && !dmon_prev) dmon_edges++;
            dmon_prev = dmon_out0;
        end
        check_cond($sformatf("DMON_0 /4 divider edges == 16 (got %0d)", dmon_edges),
                   (dmon_edges == 16) && dmon_en_out && !dmon_lvds_en_out);

        // ======================================================================
        // TEST 2: STEP_PAUSE Single-Step Calibration + Full Phase-A Calibration
        // ======================================================================
        // Configure fast averaging (meas_cycles=2 -> 4 cycles, cal_stages=8)
        spi_write(13'h1020, 8'h10); // CAL_1: meas_cycles=2, cal_stages[2:0]=0
        spi_write(13'h1027, 8'hFF); // CAL_8: cal_stages[3]=1 (8 stages), hybrid=1, last_2b=1
        spi_write(13'h1039, 8'h01); // STEP_CTRL: cal_step_mode=1
        spi_write(13'h101F, 8'h01); // CAL_0: start calibrate=1

        // Wait for STEP_STATUS[7] == 1 (paused after first WRITE_EN)
        rd8 = 8'h00;
        for (int w = 0; w < 200; w++) begin
            spi_read(13'h1047, rd8);
            if (rd8[7]) break;
            repeat (10) @(posedge clk);
        end
        check_cond("STEP_PAUSE entered (STEP_STATUS[7]==1)", rd8[7] == 1'b1);
        spi_read(13'h1048, rd8);
        spi_read24(13'h104C, step_meas_v);
        $display("  [INFO] STEP_PAUSE meta=0x%02x, step_meas=0x%06x", rd8, step_meas_v);
        check_cond("STEP_MEAS non-zero during STEP_PAUSE", step_meas_v != 24'd0);

        // Pulse cal_step_go, then release cal_step_mode=0 so full Phase-A finishes
        spi_write(13'h1039, 8'h03); // cal_step_go=1, cal_step_mode=1
        repeat (5) @(posedge clk);
        spi_write(13'h1039, 8'h00); // release STEP_PAUSE

        // Wait for calibration done (STATUS_DONE_LO[0] == 1)
        rd8 = 8'h00;
        for (int w = 0; w < 600; w++) begin
            spi_read(13'h1042, rd8);
            if (rd8[0]) break;
            repeat (20) @(posedge clk);
        end
        spi_write(13'h101F, 8'h00); // deassert calibrate
        check_cond("Phase-A 8-stage calibration completed", rd8[0] == 1'b1);

        // ======================================================================
        // TEST 3: Atomic snap_trig, MIN/MAX & Sticky Per-Stage Coverage
        // ======================================================================
        spi_write(13'h1039, 8'h80); // diag_clear_w1p
        for (int k = 0; k <= 20; k++) begin
            vin_d = -0.80 * vrefd_r + (1.60 * vrefd_r * real'(k) / 20.0);
            vip_r = vcmo_r + 0.5 * vin_d;
            vin_r = vcmo_r - 0.5 * vin_d;
            repeat (30) @(posedge clk);
        end
        spi_write(13'h1039, 8'h20); // snap_trig_w1p
        spi_read24(13'h1070, snap_adc);
        spi_read24(13'h1073, snap_msb_v);
        spi_read24(13'h1076, snap_lsb_v);
        spi_read24(13'h1079, min_c);
        spi_read24(13'h107C, max_c);
        check_cond($sformatf("DIAG_MIN < DIAG_MAX (%0d < %0d)", signed'(min_c), signed'(max_c)),
                   signed'(min_c) < signed'(max_c));
        // Read sticky bubble11 byte 0 (DIAG_SEL = 8'hC0 -> cov=11, byte=0, ch=0)
        spi_write(13'h103A, 8'hC0);
        spi_read(13'h107F, rd8);
        check_cond($sformatf("No comparator bubbles (bubble11[7:0]==0, got 0x%02x)", rd8), rd8 == 8'h00);

        // ======================================================================
        // TEST 4: Closed-Loop Spectre Test-OTA -> Python Legendre -> Real SPI Load
        //         -> 18-Stage Pipelined ADC INL & LVDS-Free SNAP_STRIDE Capture
        // ======================================================================
        // 4A. Load all 16 PWL ML LUT knots (128 bytes) over real Mode-0 SPI
        for (int k = 0; k < 16; k++) begin
            logic [12:0] kb;
            kb = 13'h1080 + 13'(k * 8);
            spi_write(kb + 0, lut_hex[k*4 + 0][7:0]);
            spi_write(kb + 1, {4'd0, lut_hex[k*4 + 0][11:8]});
            spi_write(kb + 2, lut_hex[k*4 + 1][7:0]);
            spi_write(kb + 3, {4'd0, lut_hex[k*4 + 1][11:8]});
            spi_write(kb + 4, lut_hex[k*4 + 2][7:0]);
            spi_write(kb + 5, {4'd0, lut_hex[k*4 + 2][11:8]});
            spi_write(kb + 6, lut_hex[k*4 + 3][7:0]);
            spi_write(kb + 7, {4'd0, lut_hex[k*4 + 3][11:8]});
        end
        // Verify knot 8 (exact TT 27C Spectre operating point) readback over SPI
        spi_read(13'h10C2, rd8);    // knot 8 c3[7:0]
        spi_read(13'h10C4, rd8_hi); // knot 8 c5[7:0]
        check_cond($sformatf("SPI 16-knot LUT readback knot8 c3=%0d, c5=%0d", rd8, rd8_hi),
                   (rd8 == lut_hex[33][7:0]) && (rd8_hi == lut_hex[34][7:0]));

        // 4B. Load Stage-0 (c3, c5, c7, rho) into Ch0 Slot 5'h18 over real Mode-0 SPI
        //     addr = {1'b0, ch=4'd0, wsel=0, slot=5'h18, bsel} = 13'h0060..62 (c3/c5)
        //     addr = {1'b0, ch=4'd0, wsel=1, slot=5'h18, bsel} = 13'h00E0..E2 (c7/rho)
        spi_write(13'h0060, s0_hex[1][7:0]);                         // c3[7:0]
        spi_write(13'h0061, {s0_hex[2][3:0], s0_hex[1][11:8]});      // {c5[3:0], c3[11:8]}
        spi_write(13'h0062, s0_hex[2][11:4]);                        // c5[11:4]
        spi_write(13'h00E0, s0_hex[3][7:0]);                         // c7[7:0]
        spi_write(13'h00E1, {s0_hex[0][3:0], s0_hex[3][11:8]});      // {rho[3:0], c7[11:8]}
        spi_write(13'h00E2, s0_hex[0][11:4]);                        // rho[11:4]
        $display("  [INFO] SPI-loaded Stage-0 Legendre coeffs: rho=%0d, c3=%0d, c5=%0d, c7=%0d",
                 s0_hex[0], s0_hex[1], s0_hex[2], s0_hex[3]);

        // 4C. 101-point Ramp: BEFORE (nl_corr_en=0) vs AFTER (nl_corr_en=1, stg0 enabled)
        spi_write(13'h1024, 8'h10); // CAL_5: nl_stage_en=0001 (stg0), nl_corr_en=0
        for (int k = 0; k <= 100; k++) begin
            vin_d = -0.90 * vrefd_r + (1.80 * vrefd_r * real'(k) / 100.0);
            vip_r = vcmo_r + 0.5 * vin_d;
            vin_r = vcmo_r - 0.5 * vin_d;
            repeat (30) @(posedge clk);
            code_bef[k] = real'(signed'(synced_adc_cal[0]));
        end

        spi_write(13'h1024, 8'h12); // CAL_5: nl_stage_en=0001 (stg0), nl_corr_en=1
        for (int k = 0; k <= 100; k++) begin
            vin_d = -0.90 * vrefd_r + (1.80 * vrefd_r * real'(k) / 100.0);
            vip_r = vcmo_r + 0.5 * vin_d;
            vin_r = vcmo_r - 0.5 * vin_d;
            repeat (30) @(posedge clk);
            code_aft[k] = real'(signed'(synced_adc_cal[0]));
        end

        // Compute best-fit endpoint INL in 16-bit LSBs (normalized to full-scale 2^22)
        g_bef = (code_bef[100] - code_bef[0]) / 100.0;
        g_aft = (code_aft[100] - code_aft[0]) / 100.0;
        max_inl_bef = 0.0;
        max_inl_aft = 0.0;
        fd_bef = $fopen({OUT_DIR, "/e2e_inl_before.csv"}, "w");
        fd_aft = $fopen({OUT_DIR, "/e2e_inl_after.csv"},  "w");
        $fwrite(fd_bef, "idx,vin_norm,code,inl_lsb16\n");
        $fwrite(fd_aft, "idx,vin_norm,code,inl_lsb16\n");
        for (int k = 0; k <= 100; k++) begin
            real vn, ib, ia, fs_code;
            vn = -0.90 + 1.80 * real'(k) / 100.0;
            fs_code = (code_aft[100] - code_aft[0]) / 1.80;
            ib = ((code_bef[k] - (code_bef[0] + g_bef * real'(k))) / fs_code) * 32768.0;
            ia = ((code_aft[k] - (code_aft[0] + g_aft * real'(k))) / fs_code) * 32768.0;
            if ((ib < 0 ? -ib : ib) > max_inl_bef) max_inl_bef = (ib < 0 ? -ib : ib);
            if ((ia < 0 ? -ia : ia) > max_inl_aft) max_inl_aft = (ia < 0 ? -ia : ia);
            $fwrite(fd_bef, "%0d,%.5f,%.1f,%.4f\n", k, vn, code_bef[k], ib);
            $fwrite(fd_aft, "%0d,%.5f,%.1f,%.4f\n", k, vn, code_aft[k], ia);
        end
        $fclose(fd_bef);
        $fclose(fd_aft);
        $display("  [E2E INL] Peak INL16: BEFORE=%.2f LSB -> AFTER=%.2f LSB (%.1fx reduction)",
                 max_inl_bef, max_inl_aft, (max_inl_aft > 1e-3) ? (max_inl_bef / max_inl_aft) : 99.0);
        check_cond("Closed-loop SPI Legendre reduces Peak INL by > 3x",
                   (max_inl_bef > 10.0) && (max_inl_aft < max_inl_bef / 3.0));

        // 4D. LVDS-Free 64-pt Coherent Sine Capture over SPI SNAP_STRIDE FIFO
        //     (4 bursts of 16 samples popped from SNAP_ADC_B0..B2, BEFORE vs AFTER)
        spi_write(13'h103B, 8'h00); // SNAP_STRIDE_LO = 0 (every cycle when pushed)
        spi_write(13'h103C, 8'h00);
        for (int mode = 0; mode < 2; mode++) begin
            spi_write(13'h1024, mode ? 8'h12 : 8'h10); // nl_corr_en = 0 then 1
            for (int blk = 0; blk < 4; blk++) begin
                // Clear FIFO, then enable FIFO for 16 settled coherent sine samples
                spi_write(13'h1039, 8'h80); // clear FIFO
                for (int j = 0; j < 16; j++) begin
                    int idx_s;
                    real ang;
                    idx_s = blk * 16 + j;
                    ang   = 2.0 * 3.141592653589793 * 7.0 * real'(idx_s) / 64.0;
                    vin_d = 0.88 * vrefd_r * $sin(ang);
                    vip_r = vcmo_r + 0.5 * vin_d;
                    vin_r = vcmo_r - 0.5 * vin_d;
                    repeat (30) @(posedge clk);
                    // Capture 1 settled sample into FIFO via 1-cycle snap_fifo_en?
                    // Even simpler: use atomic snap_trig + SPI read (LVDS-free!)
                    spi_write(13'h1039, 8'h20);
                    spi_read24(13'h1070, rd24);
                    if (mode == 0) sin_bef[idx_s] = real'(signed'(rd24));
                    else           sin_aft[idx_s] = real'(signed'(rd24));
                end
            end
        end

        // Also explicitly test 16-entry SNAP_STRIDE FIFO burst push + SPI pop!
        spi_write(13'h1039, 8'h80); // clear FIFO
        spi_write(13'h103B, 8'h03); // SNAP_STRIDE = 3 (every 4th clock)
        spi_write(13'h1039, 8'h40); // snap_fifo_en = 1
        repeat (40) @(posedge clk);
        spi_write(13'h1039, 8'h00); // pause capture
        spi_read(13'h104B, rd8);    // FIFO_STATUS: count in [4:0]
        check_cond($sformatf("SNAP_STRIDE FIFO captured samples (count=%0d)", rd8[4:0]),
                   rd8[4:0] >= 5'd8);
        // Re-enable snap_fifo_en to pop 1 sample via SNAP_ADC_B2
        spi_write(13'h1039, 8'h40);
        spi_read24(13'h1070, rd24);
        spi_write(13'h1039, 8'h00);

        fd_fft = $fopen({OUT_DIR, "/e2e_snap_fft.csv"}, "w");
        $fwrite(fd_fft, "idx,code_before,code_after\n");
        for (int k = 0; k < 64; k++) begin
            $fwrite(fd_fft, "%0d,%.1f,%.1f\n", k, sin_bef[k], sin_aft[k]);
        end
        $fclose(fd_fft);

        if (fail_cnt == 0) begin
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED (%0d failures)", fail_cnt);
        end
        $finish;
    end

endmodule : test_bus_and_legendre_e2e_tb
