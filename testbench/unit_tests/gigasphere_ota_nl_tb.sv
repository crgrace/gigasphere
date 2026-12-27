//==============================================================================
// Testbench: gigasphere_ota_nl_tb
// Description: Self-checking 2D Monte Carlo OTA specification sweep measuring
//              residual 14-bit INL across linear small-signal gain A0 (500..2000)
//              and quadratic OTA gain reduction at full swing (0..20 dB) with
//              5% capacitor mismatch and 20 mV comparator offsets on stages 0..6.
//==============================================================================
module gigasphere_ota_nl_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int  ADDR_W = EXT_ADDR_W;   // 13
    localparam int  DATA_W = WEIGHT_WIDTH; // 24
    localparam real VREFP  = VREFP_NOM;  // 2.55 V
    localparam real VREFN  = VREFN_NOM;  // 0.75 V
    localparam real VREFD  = VREFP - VREFN; // 1.80 V -> 3.6 V_pp,diff
    localparam real VCMO   = VCMO_NOM;   // 1.65 V

    int err_cnt = 0;

    logic clk_adc = 1'b0;
    logic reset_n = 1'b0;
    always #10 clk_adc = ~clk_adc;

    // Single-channel Analog <-> Digital interconnect (fast 2D MC characterization)
    logic [0:NUM_STAGES-1]     msb [0:0];
    logic [0:NUM_STAGES-1]     lsb [0:0];
    logic [0:0]                clk1;
    logic [0:0]                clk2;
    logic [DATA_W-1:0]         synced_adc_cal [0:0];
    logic [0:NUM_STAGES-1]     synced_msb     [0:0];
    logic [0:NUM_STAGES-1]     synced_lsb     [0:0];
    logic [0:0]                lms_diag_valid;
    logic [0:0]                busy;
    logic [0:0]                adc_force_refp;
    logic [0:0]                adc_force_refn;
    logic [0:0]                adc_force_cm;
    logic [0:0]                adc_force_msb;
    logic [0:0]                adc_force_lsb;
    logic [0:0]                adc_caldac_ctrl;
    logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage [0:0];

    // SPI peripheral pins
    logic piso;
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    // Shared analog differential input stimulus
    real vip_r = VCMO;
    real vin_r = VCMO;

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
        .NUM_CHANNELS (1)
    ) u_dig_top (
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
        .clk                 (clk_adc),
        .reset_n             (reset_n)
    );

    //--------------------------------------------------------------------------
    // PRNG & Hierarchical Analog Programming Helpers
    //--------------------------------------------------------------------------
    function automatic int unsigned next_rng(inout int unsigned state);
        state ^= (state << 13);
        state ^= (state >> 17);
        state ^= (state << 5);
        return state;
    endfunction

    function automatic real rand_uniform(
        inout int unsigned state,
        input real         lo,
        input real         hi
    );
        int unsigned v;
        real u;
        v = next_rng(state);
        u = real'(v & 32'h00FF_FFFF) / 16777216.0;
        return lo + u * (hi - lo);
    endfunction

    task automatic set_stage_ota(input int stg, input real a0, input real drop_db);
        case (stg)
            0:  begin u_adc.gen_stage[0].gen_first.u_stage.a     = a0; u_adc.gen_stage[0].gen_first.u_stage.ota_gain_drop_db     = drop_db; end
            1:  begin u_adc.gen_stage[1].gen_cal.u_stage.a       = a0; u_adc.gen_stage[1].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            2:  begin u_adc.gen_stage[2].gen_cal.u_stage.a       = a0; u_adc.gen_stage[2].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            3:  begin u_adc.gen_stage[3].gen_cal.u_stage.a       = a0; u_adc.gen_stage[3].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            4:  begin u_adc.gen_stage[4].gen_cal.u_stage.a       = a0; u_adc.gen_stage[4].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            5:  begin u_adc.gen_stage[5].gen_cal.u_stage.a       = a0; u_adc.gen_stage[5].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            6:  begin u_adc.gen_stage[6].gen_cal.u_stage.a       = a0; u_adc.gen_stage[6].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            7:  begin u_adc.gen_stage[7].gen_cal.u_stage.a       = a0; u_adc.gen_stage[7].gen_cal.u_stage.ota_gain_drop_db       = drop_db; end
            8:  begin u_adc.gen_stage[8].gen_backend.u_stage.a   = a0; u_adc.gen_stage[8].gen_backend.u_stage.ota_gain_drop_db   = drop_db; end
            9:  begin u_adc.gen_stage[9].gen_backend.u_stage.a   = a0; u_adc.gen_stage[9].gen_backend.u_stage.ota_gain_drop_db   = drop_db; end
            10: begin u_adc.gen_stage[10].gen_backend.u_stage.a  = a0; u_adc.gen_stage[10].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            11: begin u_adc.gen_stage[11].gen_backend.u_stage.a  = a0; u_adc.gen_stage[11].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            12: begin u_adc.gen_stage[12].gen_backend.u_stage.a  = a0; u_adc.gen_stage[12].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            13: begin u_adc.gen_stage[13].gen_backend.u_stage.a  = a0; u_adc.gen_stage[13].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            14: begin u_adc.gen_stage[14].gen_backend.u_stage.a  = a0; u_adc.gen_stage[14].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            15: begin u_adc.gen_stage[15].gen_backend.u_stage.a  = a0; u_adc.gen_stage[15].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            16: begin u_adc.gen_stage[16].gen_backend.u_stage.a  = a0; u_adc.gen_stage[16].gen_backend.u_stage.ota_gain_drop_db  = drop_db; end
            default: ; // Stage 17 is 2-bit flash backend (no OTA)
        endcase
    endtask

    task automatic set_all_stages_ota(input real a0, input real drop_db);
        for (int s = 0; s < NUM_STAGES; s++) begin
            set_stage_ota(s, a0, drop_db);
        end
    endtask

    task automatic set_stage_mm(input int stg, input real cap_val, input real v1_val, input real v2_val);
        case (stg)
            0: begin u_adc.gen_stage[0].gen_first.u_stage.cap_mm = cap_val; u_adc.gen_stage[0].gen_first.u_stage.voff1 = v1_val; u_adc.gen_stage[0].gen_first.u_stage.voff2 = v2_val; end
            1: begin u_adc.gen_stage[1].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[1].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[1].gen_cal.u_stage.voff2   = v2_val; end
            2: begin u_adc.gen_stage[2].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[2].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[2].gen_cal.u_stage.voff2   = v2_val; end
            3: begin u_adc.gen_stage[3].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[3].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[3].gen_cal.u_stage.voff2   = v2_val; end
            4: begin u_adc.gen_stage[4].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[4].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[4].gen_cal.u_stage.voff2   = v2_val; end
            5: begin u_adc.gen_stage[5].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[5].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[5].gen_cal.u_stage.voff2   = v2_val; end
            6: begin u_adc.gen_stage[6].gen_cal.u_stage.cap_mm   = cap_val; u_adc.gen_stage[6].gen_cal.u_stage.voff1   = v1_val; u_adc.gen_stage[6].gen_cal.u_stage.voff2   = v2_val; end
            default: ;
        endcase
    endtask

    task automatic set_fe_mismatch(inout int unsigned rng);
        for (int s = 0; s < 7; s++) begin
            set_stage_mm(s,
                         rand_uniform(rng, -0.05, 0.05),
                         rand_uniform(rng, -0.020, 0.020),
                         rand_uniform(rng, -0.020, 0.020));
        end
    endtask

    //--------------------------------------------------------------------------
    // SPI Mode 0 Helper Tasks
    //--------------------------------------------------------------------------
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

    task automatic run_cal_spi(input logic [7:0] cal0_start, input logic [7:0] cal0_stop);
        int timeout;
        spi_write(13'h101F, cal0_start);
        timeout = 0;
        while (!busy[0] && (timeout < 200)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (!busy[0]) begin
            $error("FAIL: busy never asserted");
            err_cnt++;
        end
        timeout = 0;
        while (busy[0] && (timeout < 300000)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (busy[0]) begin
            $error("FAIL: calibration timed out");
            err_cnt++;
        end
        spi_write(13'h101F, cal0_stop);
    endtask

    //--------------------------------------------------------------------------
    // 65-Point DC Endpoint-Fit INL Sweep Across [-0.85, +0.85]*VREFD (14b Scale)
    //--------------------------------------------------------------------------
    task automatic measure_inl_65(output real max_inl, output real rms_inl);
        real codes [0:64];
        real vid_in, sl, mid, x, err_lsb, sum_sq;
        for (int k = 0; k <= 64; k++) begin
            vid_in = (real'(2 * k - 64) / 64.0) * 0.85 * VREFD;
            vip_r  = VCMO + vid_in / 2.0;
            vin_r  = VCMO - vid_in / 2.0;
            repeat (24) @(posedge clk_adc);
            #1;
            codes[k] = real'($signed(synced_adc_cal[0]));
        end
        sl      = (codes[64] - codes[0]) / 1.70;
        mid     = 0.5 * (codes[64] + codes[0]);
        max_inl = 0.0;
        sum_sq  = 0.0;
        for (int k = 0; k <= 64; k++) begin
            x       = (real'(2 * k - 64) / 64.0) * 0.85;
            err_lsb = ((codes[k] - (mid + sl * x)) / sl) * 8192.0;
            if (err_lsb < 0.0) err_lsb = -err_lsb;
            if (err_lsb > max_inl) max_inl = err_lsb;
            sum_sq += err_lsb * err_lsb;
        end
        rms_inl = $sqrt(sum_sq / 65.0);
    endtask

    initial begin
        int unsigned rng;
        real a0_vals  [0:4];
        real drop_vals[0:6];
        real mean_max_tbl  [0:4][0:6];
        real worst_max_tbl [0:4][0:6];
        real mean_rms_tbl  [0:4][0:6];
        int  pass_05_tbl   [0:4][0:6];
        int  pass_10_tbl   [0:4][0:6];
        real cur_max, cur_rms, sum_max, sum_rms, worst_max;
        real lms_max, lms_rms, dir_max, dir_rms;
        int  p05, p10;

        rng       = 32'h07A5_C3E1;
        a0_vals   = '{500.0, 750.0, 1000.0, 1500.0, 2000.0};
        drop_vals = '{0.0, 2.0, 4.0, 6.0, 10.0, 14.0, 20.0};

        reset_n = 1'b0;
        repeat (5) @(posedge clk_adc);
        reset_n = 1'b1;
        repeat (24) @(posedge clk_adc);

        spi_write(13'h1022, 8'h01); // enable ch0
        spi_write(13'h1027, 8'h00); // CAL_8[7]=0
        spi_write(13'h1020, 8'h07); // cal_stages=7, meas_cycles=0

        $display("================================================================================");
        $display(" GigaSphere 2D OTA Nonlinearity Spec Monte Carlo Study (5 trials/pt, SEED=0x%08h)", rng);
        $display(" Stages 0..6: cap_mm in +/-5%%, voff in +/-20mV; Quadratic A(vod) drop up to 20dB");
        $display("================================================================================");
        $display("    A0  | Drop(dB) | MeanMax(LSB) | WorstMax(LSB) | MeanRMS(LSB) | <0.5LSB | <1.0LSB");
        $display("  ------+----------+--------------+---------------+--------------+---------+--------");

        for (int ia = 0; ia < 5; ia++) begin
            for (int id = 0; id < 7; id++) begin
                sum_max   = 0.0;
                sum_rms   = 0.0;
                worst_max = 0.0;
                p05       = 0;
                p10       = 0;

                set_all_stages_ota(a0_vals[ia], drop_vals[id]);

                for (int t = 0; t < 5; t++) begin
                    set_fe_mismatch(rng);
                    spi_write(13'h101F, 8'h02); // load_calib_defaults
                    spi_write(13'h101F, 8'h00);
                    run_cal_spi(8'h01, 8'h00); // Direct Averaging

                    measure_inl_65(cur_max, cur_rms);
                    sum_max += cur_max;
                    sum_rms += cur_rms;
                    if (cur_max > worst_max) worst_max = cur_max;
                    if (cur_max < 0.5) p05++;
                    if (cur_max < 1.0) p10++;
                end

                mean_max_tbl [ia][id] = sum_max / 5.0;
                worst_max_tbl[ia][id] = worst_max;
                mean_rms_tbl [ia][id] = sum_rms / 5.0;
                pass_05_tbl  [ia][id] = p05;
                pass_10_tbl  [ia][id] = p10;

                $display("  %5.0f | %8.1f | %12.3f | %13.3f | %12.3f |   %0d/5   |   %0d/5",
                         a0_vals[ia], drop_vals[id],
                         mean_max_tbl[ia][id], worst_max_tbl[ia][id], mean_rms_tbl[ia][id],
                         p05, p10);
            end
        end

        // Compact 2D Mean Max INL Matrix
        $display("");
        $display("2D Summary Matrix: Mean Max INL [14-bit LSBs] (Rows: A0, Cols: Gain Drop dB)");
        $display("   A0 \\ Drop |   0dB  |   2dB  |   4dB  |   6dB  |  10dB  |  14dB  |  20dB");
        $display("  -----------+--------+--------+--------+--------+--------+--------+-------");
        for (int ia = 0; ia < 5; ia++) begin
            $display("   %6.0f    | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f",
                     a0_vals[ia],
                     mean_max_tbl[ia][0], mean_max_tbl[ia][1], mean_max_tbl[ia][2],
                     mean_max_tbl[ia][3], mean_max_tbl[ia][4], mean_max_tbl[ia][5],
                     mean_max_tbl[ia][6]);
        end

        // Compact 2D Worst Max INL Matrix
        $display("");
        $display("2D Summary Matrix: Worst Max INL [14-bit LSBs] (Rows: A0, Cols: Gain Drop dB)");
        $display("   A0 \\ Drop |   0dB  |   2dB  |   4dB  |   6dB  |  10dB  |  14dB  |  20dB");
        $display("  -----------+--------+--------+--------+--------+--------+--------+-------");
        for (int ia = 0; ia < 5; ia++) begin
            $display("   %6.0f    | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f | %6.3f",
                     a0_vals[ia],
                     worst_max_tbl[ia][0], worst_max_tbl[ia][1], worst_max_tbl[ia][2],
                     worst_max_tbl[ia][3], worst_max_tbl[ia][4], worst_max_tbl[ia][5],
                     worst_max_tbl[ia][6]);
        end

        // Calibration method cross-check at A0=1000, drop=6 dB: Direct Avg vs Proportional LMS
        set_all_stages_ota(1000.0, 6.0);
        set_fe_mismatch(rng);
        spi_write(13'h101F, 8'h02);
        spi_write(13'h101F, 8'h00);
        run_cal_spi(8'h01, 8'h00);
        measure_inl_65(dir_max, dir_rms);

        spi_write(13'h101F, 8'h02);
        spi_write(13'h101F, 8'h00);
        spi_write(13'h1021, 8'h52); // 32 iters, mu=2^-2
        run_cal_spi(8'h41, 8'h40);
        measure_inl_65(lms_max, lms_rms);
        $display("");
        $display("Cross-check (A0=1000, Drop=6dB): DirectAvg max/rms = %0.3f / %0.3f LSBs; PropLMS max/rms = %0.3f / %0.3f LSBs",
                 dir_max, dir_rms, lms_max, lms_rms);

        // Self-checking physics assertions:
        // 1. Linear finite gain (drop_db = 0) must be fully calibrated out across A0=500..2000
        for (int ia = 0; ia < 5; ia++) begin
            if (worst_max_tbl[ia][0] >= 0.35) begin
                $error("FAIL [linear A0=%0.0f]: worst_max=%0.3f >= 0.35 LSBs",
                       a0_vals[ia], worst_max_tbl[ia][0]);
                err_cnt++;
            end
        end

        // 2. At drop_db=20 dB, higher linear gain A0 reduces OTA nonlinearity monotonically
        if (!(mean_max_tbl[0][6] > mean_max_tbl[2][6] &&
              mean_max_tbl[2][6] > mean_max_tbl[4][6])) begin
            $error("FAIL [A0 monotonicity at 20dB]: 500=%0.3f, 1000=%0.3f, 2000=%0.3f",
                   mean_max_tbl[0][6], mean_max_tbl[2][6], mean_max_tbl[4][6]);
            err_cnt++;
        end

        // 3. At A0=1000, higher OTA gain drop strictly worsens residual INL (0 < 6 < 20 dB)
        if (!(mean_max_tbl[2][0] < mean_max_tbl[2][3] &&
              mean_max_tbl[2][3] < mean_max_tbl[2][6])) begin
            $error("FAIL [Drop monotonicity at A0=1000]: 0dB=%0.3f, 6dB=%0.3f, 20dB=%0.3f",
                   mean_max_tbl[2][0], mean_max_tbl[2][3], mean_max_tbl[2][6]);
            err_cnt++;
        end

        // 4. High linear gain + mild drop (A0=2000, 2dB) must achieve 100% < 0.5 LSB
        if (pass_05_tbl[4][1] != 5) begin
            $error("FAIL [A0=2000, 2dB]: expected 5/5 < 0.5 LSB, got %0d/5", pass_05_tbl[4][1]);
            err_cnt++;
        end

        if (err_cnt == 0) begin
            $display("gigasphere_ota_nl_tb: 2D OTA nonlinearity spec sweep passed all physics checks.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : gigasphere_ota_nl_tb
