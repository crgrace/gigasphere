//==============================================================================
// Testbench: adc_tb
// Description: Self-checking unit testbench for the 18-stage pipelined ADC
//              real-number model (adc.sv). Verifies ideal DC linearity across
//              full scale, Stage-0 forcing modes, and per-stage calibration
//              forcing propagation.
//==============================================================================
module adc_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam real VREFP = 2.55;
    localparam real VREFN = 0.75;
    localparam real VREFD = VREFP - VREFN;  // 1.8 V -> 3.6 V_pp,diff
    localparam real VCMO  = 1.65;

    int err_cnt = 0;

    logic                      clk_adc = 1'b0;
    logic                      clk1, clk2;
    logic [0:NUM_STAGES-1]     msb;
    logic [0:NUM_STAGES-1]     lsb;
    logic                      pd = 1'b0;
    logic [0:NUM_CAL_STAGES-1] calibrate_stage = '0;
    logic                      caldac_ctrl = 1'b0;
    logic                      force_cal_msb = 1'b0;
    logic                      force_cal_lsb = 1'b0;
    logic                      force_cal_refp = 1'b0;
    logic                      force_cal_refn = 1'b0;
    logic                      force_cm = 1'b0;
    logic                      adc_testmode = 1'b0;
    logic                      adc_disable_gb = 1'b0;
    logic [2:0]                adc_bias = 3'd3;
    real                       vip_r = VCMO;
    real                       vin_r = VCMO;
    real                       adc_test_in_p_r = VCMO;
    real                       adc_test_in_n_r = VCMO;

    always #10 clk_adc = ~clk_adc;

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) dut (
        .msb                    (msb),
        .lsb                    (lsb),
        .clk1                   (clk1),
        .clk2                   (clk2),
        .pd                     (pd),
        .calibrate_stage        (calibrate_stage),
        .caldac_ctrl            (caldac_ctrl),
        .force_cal_msb          (force_cal_msb),
        .force_cal_lsb          (force_cal_lsb),
        .clk_adc                (clk_adc),
        .force_cal_refp         (force_cal_refp),
        .force_cal_refn         (force_cal_refn),
        .force_cm               (force_cm),
        .adc_testmode           (adc_testmode),
        .adc_disable_gb         (adc_disable_gb),
        .adc_bias               (adc_bias),
        .vip_r                  (vip_r),
        .vin_r                  (vin_r),
        .vrefp_r                (VREFP),
        .vrefn_r                (VREFN),
        .vcmo_r                 (VCMO),
        .ibias_50u_source_adc_r (50e-6),
        .adc_test_in_p_r        (adc_test_in_p_r),
        .adc_test_in_n_r        (adc_test_in_n_r),
        .vdda2p5_r              (3.3),
        .vddd2p5_r              (1.8),
        .vssa_r                 (0.0),
        .vssd_r                 (0.0)
    );

    // Reconstruct ideal signed 17-MDAC + Stage-18 2b flash code:
    function automatic real reconstruct_norm(
        input logic [0:NUM_STAGES-1] m,
        input logic [0:NUM_STAGES-1] l
    );
        real acc = 0.0;
        real weight = 0.5;
        for (int k = 0; k < NUM_STAGES; k++) begin
            if (HAS_FLASH_2B && (k == NUM_STAGES - 1)) begin
                real qf;
                case ({m[k], l[k]})
                    2'b00:   qf = -1.5;
                    2'b01:   qf = -0.5;
                    2'b10:   qf =  0.5;
                    default: qf =  1.5;
                endcase
                acc += qf * weight;
            end else begin
                int d;
                case ({m[k], l[k]})
                    2'b00:   d = -1;
                    2'b01:   d =  0;
                    2'b10:   d =  1;
                    default: d =  0;
                endcase
                acc += real'(d) * weight;
            end
            weight /= NOMINAL_STAGE_GAIN;
        end
        return acc;
    endfunction

    function automatic real abs_real(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    task automatic flush_pipeline(input int cycles);
        repeat (cycles) @(posedge clk_adc);
        #2;
    endtask

    initial begin
        real vid_in, norm_exp, norm_got, err_norm;
        real norm_00, norm_01, norm_10, step_w0, step_w2;

        // 1. Verify full-scale DC transfer function (21 points across [-0.95, +0.95]*VREFD)
        // Note: finite op-amp gain A=2000 on stages 1..6 causes ~0.001 gain error,
        // so ideal reconstruction tracks input within 0.0025 normalized full-scale.
        for (int p = -10; p <= 10; p++) begin
            vid_in   = (real'(p) / 10.0) * 0.95 * VREFD;
            vip_r    = VCMO + vid_in / 2.0;
            vin_r    = VCMO - vid_in / 2.0;
            flush_pipeline(12);

            norm_exp = vid_in / VREFD;
            norm_got = reconstruct_norm(msb, lsb);
            err_norm = abs_real(norm_got - norm_exp);

            if (err_norm > 0.003) begin
                $error("FAIL [dc_sweep p=%0d]: vid=%0.4f, norm_exp=%0.5f, norm_got=%0.5f, err=%0.5f",
                       p, vid_in, norm_exp, norm_got, err_norm);
                err_cnt++;
            end
        end

        // 2. Verify Stage-0 force_cm -> normalized code near 0
        vip_r    = VCMO + 0.5;
        vin_r    = VCMO - 0.5;
        force_cm = 1'b1;
        flush_pipeline(12);
        norm_got = reconstruct_norm(msb, lsb);
        if (abs_real(norm_got) > 1e-3) begin
            $error("FAIL [force_cm]: expected ~0.0, got %0.6f", norm_got);
            err_cnt++;
        end
        force_cm = 1'b0;

        // 3. Verify Stage-0 force_cal_refp -> near +1.0, force_cal_refn -> near -1.0
        force_cal_refp = 1'b1;
        flush_pipeline(12);
        norm_got = reconstruct_norm(msb, lsb);
        if (norm_got < 0.99) begin
            $error("FAIL [force_cal_refp]: expected > 0.99, got %0.6f", norm_got);
            err_cnt++;
        end
        force_cal_refp = 1'b0;

        force_cal_refn = 1'b1;
        flush_pipeline(12);
        norm_got = reconstruct_norm(msb, lsb);
        if (norm_got > -0.99) begin
            $error("FAIL [force_cal_refn]: expected < -0.99, got %0.6f", norm_got);
            err_cnt++;
        end
        force_cal_refn = 1'b0;

        // 4. Verify calibration forcing on stage 2 (weight = 0.5 / 1.9^2 ~ 0.138504)
        // Measuring difference in backend output (stages 3..17) between forced 00 and 01
        calibrate_stage    = '0;
        calibrate_stage[2] = 1'b1;
        caldac_ctrl        = 1'b0;  // vth1 -> w0

        force_cal_msb = 1'b0; force_cal_lsb = 1'b0;
        flush_pipeline(12);
        if ({msb[2], lsb[2]} !== 2'b00) begin
            $error("FAIL [cal_stage2_00]: stage 2 decision got %b, expected 00", {msb[2], lsb[2]});
            err_cnt++;
        end
        // Mask out stages 0..2 to read backend residue only
        norm_00 = reconstruct_norm({3'b000, msb[3:NUM_STAGES-1]}, {3'b111, lsb[3:NUM_STAGES-1]});

        force_cal_msb = 1'b0; force_cal_lsb = 1'b1;
        flush_pipeline(12);
        norm_01 = reconstruct_norm({3'b000, msb[3:NUM_STAGES-1]}, {3'b111, lsb[3:NUM_STAGES-1]});

        step_w0 = norm_00 - norm_01;
        if (abs_real(step_w0 - (0.5 / (NOMINAL_STAGE_GAIN * NOMINAL_STAGE_GAIN))) > 0.002) begin
            $error("FAIL [cal_stage2_w0]: expected backend step ~%0.6f, got %0.6f",
                   0.5 / (NOMINAL_STAGE_GAIN * NOMINAL_STAGE_GAIN), step_w0);
            err_cnt++;
        end

        // Same for w2 (caldac_ctrl = 1, force 01 vs 10)
        caldac_ctrl   = 1'b1;
        force_cal_msb = 1'b0; force_cal_lsb = 1'b1;
        flush_pipeline(12);
        norm_01 = reconstruct_norm({3'b000, msb[3:NUM_STAGES-1]}, {3'b111, lsb[3:NUM_STAGES-1]});

        force_cal_msb = 1'b1; force_cal_lsb = 1'b0;
        flush_pipeline(12);
        norm_10 = reconstruct_norm({3'b000, msb[3:NUM_STAGES-1]}, {3'b111, lsb[3:NUM_STAGES-1]});

        step_w2 = norm_01 - norm_10;
        if (abs_real(step_w2 - (0.5 / (NOMINAL_STAGE_GAIN * NOMINAL_STAGE_GAIN))) > 0.002) begin
            $error("FAIL [cal_stage2_w2]: expected backend step ~%0.6f, got %0.6f",
                   0.5 / (NOMINAL_STAGE_GAIN * NOMINAL_STAGE_GAIN), step_w2);
            err_cnt++;
        end

        calibrate_stage = '0;

        if (err_cnt == 0) begin
            $display("adc_tb: %0d-stage ADC linearity, forcing, and calibration checks passed.", NUM_STAGES);
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : adc_tb
