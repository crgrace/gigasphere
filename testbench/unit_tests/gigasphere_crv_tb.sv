//==============================================================================
// Testbench: gigasphere_crv_tb
// Description: Self-checking Constrained-Random Verification (CRV) and
//              Monte Carlo capacitor-mismatch characterization testbench for
//              the 16-channel GigaSphere digital calibration & SPI peripheral:
//                - Suite 1: Constrained-random multi-channel calibration & async
//                           SPI stress (random cap_mm, comparator offsets,
//                           op-amp gain, cal mode, channel masks, SPI aborts)
//                - Suite 2: Capacitor mismatch Monte Carlo envelope statistics
//                           (symmetric +/-M, positive-only, negative-only,
//                            Direct Avg vs Proportional LMS)
//                - Suite 3: Asynchronous non-integer-ratio SPI R/W/burst stress
//==============================================================================
module gigasphere_crv_tb;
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

    // Chip clock: 50 MHz (20 ns period)
    logic clk_adc = 1'b0;
    logic reset_n = 1'b0;
    always #10 clk_adc = ~clk_adc;

    // 16-channel Analog <-> Digital interconnect
    logic [0:NUM_STAGES-1]     msb [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     lsb [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   clk1;
    logic [NUM_CHANNELS-1:0]   clk2;
    logic [DATA_W-1:0]         synced_adc_cal [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     synced_msb     [0:NUM_CHANNELS-1];
    logic [0:NUM_STAGES-1]     synced_lsb     [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0]   lms_diag_valid;
    logic [NUM_CHANNELS-1:0]   busy;
    logic [NUM_CHANNELS-1:0]   adc_force_refp;
    logic [NUM_CHANNELS-1:0]   adc_force_refn;
    logic [NUM_CHANNELS-1:0]   adc_force_cm;
    logic [NUM_CHANNELS-1:0]   adc_force_msb;
    logic [NUM_CHANNELS-1:0]   adc_force_lsb;
    logic [NUM_CHANNELS-1:0]   adc_caldac_ctrl;
    logic [0:NUM_CAL_STAGES-1] adc_calibrate_stage [0:NUM_CHANNELS-1];

    // Asynchronous SPI peripheral pins
    logic piso;
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    // Shared analog differential input stimulus
    real vip_r = VCMO;
    real vin_r = VCMO;

    // Tie off inactive channels 2..15 cleanly
    genvar gc;
    generate
        for (gc = 2; gc < NUM_CHANNELS; gc++) begin : gen_idle_ch
            assign msb[gc]  = {NUM_STAGES{1'b0}};
            assign lsb[gc]  = {NUM_STAGES{1'b1}};
            assign clk1[gc] = clk1[0];
            assign clk2[gc] = clk2[0];
        end
    endgenerate

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) u_adc_ch0 (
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

    adc #(
        .NUM_STAGES     (NUM_STAGES),
        .NUM_CAL_STAGES (NUM_CAL_STAGES)
    ) u_adc_ch1 (
        .msb                    (msb[1]),
        .lsb                    (lsb[1]),
        .clk1                   (clk1[1]),
        .clk2                   (clk2[1]),
        .pd                     (1'b0),
        .calibrate_stage        (adc_calibrate_stage[1]),
        .caldac_ctrl            (adc_caldac_ctrl[1]),
        .force_cal_msb          (adc_force_msb[1]),
        .force_cal_lsb          (adc_force_lsb[1]),
        .clk_adc                (clk_adc),
        .force_cal_refp         (adc_force_refp[1]),
        .force_cal_refn         (adc_force_refn[1]),
        .force_cm               (adc_force_cm[1]),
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

    gigasphere_dig_top u_dig_top (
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
    // Deterministic PRNG & Constrained-Random Transaction Descriptor Class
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

    class crv_cfg;
        bit         cal_mode;      // 0: Direct avg, 1: Proportional LMS
        logic [2:0] meas_cycles;   // 0..2
        logic [3:0] lms_mu_shift;  // 1..2
        logic [3:0] lms_iters;     // 5..6
        logic [1:0] ch_mask;       // 2'b01, 2'b10, or 2'b11
        bit         out_fmt;       // 0: 2's comp, 1: offset binary
        real        sclk_half_ns;  // Non-integer ratio async SPI half-period
        bit         inject_abort;  // Inject mid-frame cs_n abort before run

        real        cap_mm [0:1][0:6];
        real        voff1  [0:1][0:6];
        real        voff2  [0:1][0:6];
        real        gain_a [0:1][0:6];

        function void sample_trial(inout int unsigned rng, input real vrefd_val);
            int unsigned sel;
            real half_periods [0:3] = '{83.0, 91.0, 107.0, 137.0};
            logic [1:0] masks [0:3] = '{2'b01, 2'b10, 2'b11, 2'b11};

            cal_mode     = bit'(next_rng(rng) & 1);
            meas_cycles  = cal_mode ? 3'd0 : 3'((next_rng(rng) % 3));
            lms_mu_shift = (next_rng(rng) & 1) ? 4'd2 : 4'd1;
            lms_iters    = 4'd5; // 32 LMS iterations (keeps CRV regression fast)
            sel          = next_rng(rng) % 4;
            ch_mask      = masks[sel];
            out_fmt      = bit'(next_rng(rng) & 1);
            sclk_half_ns = half_periods[next_rng(rng) % 4];
            inject_abort = bit'(next_rng(rng) & 1);

            for (int c = 0; c < 2; c++) begin
                for (int s = 0; s < 7; s++) begin
                    cap_mm[c][s] = rand_uniform(rng, -0.12, 0.12);
                    voff1[c][s]  = rand_uniform(rng, -0.08 * vrefd_val, 0.08 * vrefd_val);
                    voff2[c][s]  = rand_uniform(rng, -0.08 * vrefd_val, 0.08 * vrefd_val);
                    gain_a[c][s] = rand_uniform(rng, 500.0, 20000.0);
                end
            end
        endfunction
    endclass

    //--------------------------------------------------------------------------
    // Hierarchical Analog Non-Ideality Programming Helpers (Stages 0..6)
    //--------------------------------------------------------------------------
    task automatic set_stage_params(
        input int  ch,
        input int  stg,
        input real cap_val,
        input real v1_val,
        input real v2_val,
        input real a_val
    );
        if (ch == 0) begin
            case (stg)
                0: begin u_adc_ch0.gen_stage[0].gen_first.u_stage.cap_mm = cap_val; u_adc_ch0.gen_stage[0].gen_first.u_stage.voff1 = v1_val; u_adc_ch0.gen_stage[0].gen_first.u_stage.voff2 = v2_val; u_adc_ch0.gen_stage[0].gen_first.u_stage.a = a_val; end
                1: begin u_adc_ch0.gen_stage[1].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[1].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[1].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[1].gen_cal.u_stage.a   = a_val; end
                2: begin u_adc_ch0.gen_stage[2].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[2].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[2].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[2].gen_cal.u_stage.a   = a_val; end
                3: begin u_adc_ch0.gen_stage[3].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[3].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[3].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[3].gen_cal.u_stage.a   = a_val; end
                4: begin u_adc_ch0.gen_stage[4].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[4].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[4].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[4].gen_cal.u_stage.a   = a_val; end
                5: begin u_adc_ch0.gen_stage[5].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[5].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[5].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[5].gen_cal.u_stage.a   = a_val; end
                6: begin u_adc_ch0.gen_stage[6].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch0.gen_stage[6].gen_cal.u_stage.voff1   = v1_val; u_adc_ch0.gen_stage[6].gen_cal.u_stage.voff2   = v2_val; u_adc_ch0.gen_stage[6].gen_cal.u_stage.a   = a_val; end
                default: ;
            endcase
        end else begin
            case (stg)
                0: begin u_adc_ch1.gen_stage[0].gen_first.u_stage.cap_mm = cap_val; u_adc_ch1.gen_stage[0].gen_first.u_stage.voff1 = v1_val; u_adc_ch1.gen_stage[0].gen_first.u_stage.voff2 = v2_val; u_adc_ch1.gen_stage[0].gen_first.u_stage.a = a_val; end
                1: begin u_adc_ch1.gen_stage[1].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[1].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[1].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[1].gen_cal.u_stage.a   = a_val; end
                2: begin u_adc_ch1.gen_stage[2].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[2].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[2].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[2].gen_cal.u_stage.a   = a_val; end
                3: begin u_adc_ch1.gen_stage[3].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[3].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[3].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[3].gen_cal.u_stage.a   = a_val; end
                4: begin u_adc_ch1.gen_stage[4].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[4].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[4].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[4].gen_cal.u_stage.a   = a_val; end
                5: begin u_adc_ch1.gen_stage[5].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[5].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[5].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[5].gen_cal.u_stage.a   = a_val; end
                6: begin u_adc_ch1.gen_stage[6].gen_cal.u_stage.cap_mm   = cap_val; u_adc_ch1.gen_stage[6].gen_cal.u_stage.voff1   = v1_val; u_adc_ch1.gen_stage[6].gen_cal.u_stage.voff2   = v2_val; u_adc_ch1.gen_stage[6].gen_cal.u_stage.a   = a_val; end
                default: ;
            endcase
        end
    endtask

    task automatic reset_ch_nominal(input int ch);
        set_stage_params(ch, 0, 0.0, 0.0, 0.0, 20000.0);
        for (int s = 1; s < 7; s++) begin
            set_stage_params(ch, s, 0.0, 0.0, 0.0, 2000.0);
        end
    endtask

    //--------------------------------------------------------------------------
    // Asynchronous Non-Integer-Ratio SPI Mode 0 Driver Tasks (POSI / PISO)
    //--------------------------------------------------------------------------
    task automatic spi_async_xfer_byte(
        input  logic [7:0] tx_byte,
        output logic [7:0] rx_byte,
        input  real        half_ns
    );
        for (int b = 7; b >= 0; b--) begin
            posi = tx_byte[b];
            #(half_ns);
            sclk = 1'b1;
            rx_byte[b] = piso;
            #(half_ns);
            sclk = 1'b0;
        end
    endtask

    task automatic spi_async_write(
        input logic [ADDR_W-1:0] addr,
        input logic [7:0]        data,
        input real               half_ns = 91.0
    );
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b1, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        #80;
        spi_async_xfer_byte(hdr[15:8], dummy, half_ns);
        spi_async_xfer_byte(hdr[7:0],  dummy, half_ns);
        spi_async_xfer_byte(data,      dummy, half_ns);
        #80;
        cs_n = 1'b1;
        posi = 1'b0;
        #80;
    endtask

    task automatic spi_async_read(
        input  logic [ADDR_W-1:0] addr,
        output logic [7:0]        data,
        input  real               half_ns = 91.0
    );
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b0, 2'b00, addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        #80;
        spi_async_xfer_byte(hdr[15:8], dummy, half_ns);
        spi_async_xfer_byte(hdr[7:0],  dummy, half_ns);
        spi_async_xfer_byte(8'h00,     data,  half_ns);
        #80;
        cs_n = 1'b1;
        posi = 1'b0;
        #80;
    endtask

    task automatic spi_async_write24(
        input logic [ADDR_W-1:0] base_addr,
        input logic [23:0]       word,
        input real               half_ns = 91.0
    );
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b1, 2'b00, base_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        #80;
        spi_async_xfer_byte(hdr[15:8],   dummy, half_ns);
        spi_async_xfer_byte(hdr[7:0],    dummy, half_ns);
        spi_async_xfer_byte(word[7:0],   dummy, half_ns);
        spi_async_xfer_byte(word[15:8],  dummy, half_ns);
        spi_async_xfer_byte(word[23:16], dummy, half_ns);
        #80;
        cs_n = 1'b1;
        posi = 1'b0;
        #80;
    endtask

    task automatic spi_async_read24(
        input  logic [ADDR_W-1:0] base_addr,
        output logic [23:0]       word,
        input  real               half_ns = 91.0
    );
        logic [15:0] hdr;
        logic [7:0]  dummy, b0, b1, b2;
        hdr  = {1'b0, 2'b00, base_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        #80;
        spi_async_xfer_byte(hdr[15:8], dummy, half_ns);
        spi_async_xfer_byte(hdr[7:0],  dummy, half_ns);
        spi_async_xfer_byte(8'h00,     b0,    half_ns);
        spi_async_xfer_byte(8'h00,     b1,    half_ns);
        spi_async_xfer_byte(8'h00,     b2,    half_ns);
        #80;
        cs_n = 1'b1;
        posi = 1'b0;
        #80;
        word = {b2, b1, b0};
    endtask

    task automatic spi_async_abort(input int abort_bits, input real half_ns);
        logic [15:0] abort_hdr;
        abort_hdr = 16'h901F; // Attempted write header to CAL_0, aborted early
        sclk = 1'b0;
        cs_n = 1'b0;
        #80;
        for (int b = 15; b >= (16 - abort_bits); b--) begin
            posi = (b >= 0) ? abort_hdr[b] : 1'b1;
            #(half_ns);
            sclk = 1'b1;
            #(half_ns);
            sclk = 1'b0;
        end
        cs_n = 1'b1;
        posi = 1'b0;
        #80;
    endtask

    //--------------------------------------------------------------------------
    // DC Endpoint-Fit Linearity Sweep Helper ([-0.80, +0.80]*VREFD, 14b scale)
    //--------------------------------------------------------------------------
    task automatic measure_inl_2ch(
        input  int  n_pts,
        input  bit  use_offset_bin,
        output real max_inl0,
        output real max_inl1
    );
        real c0 [0:32];
        real c1 [0:32];
        real vid_in, mid0, mid1, sl0, sl1, x, e0, e1;
        logic [23:0] raw0, raw1;

        for (int k = 0; k <= n_pts; k++) begin
            vid_in = (real'(2 * k - n_pts) / real'(n_pts)) * 0.80 * VREFD;
            vip_r  = VCMO + vid_in / 2.0;
            vin_r  = VCMO - vid_in / 2.0;
            repeat (24) @(posedge clk_adc);
            #1;
            raw0  = use_offset_bin ? (synced_adc_cal[0] ^ 24'h80_0000) : synced_adc_cal[0];
            raw1  = use_offset_bin ? (synced_adc_cal[1] ^ 24'h80_0000) : synced_adc_cal[1];
            c0[k] = real'($signed(raw0));
            c1[k] = real'($signed(raw1));
        end

        sl0      = (c0[n_pts] - c0[0]) / 1.60;
        sl1      = (c1[n_pts] - c1[0]) / 1.60;
        mid0     = 0.5 * (c0[n_pts] + c0[0]);
        mid1     = 0.5 * (c1[n_pts] + c1[0]);
        max_inl0 = 0.0;
        max_inl1 = 0.0;

        for (int k = 0; k <= n_pts; k++) begin
            x  = (real'(2 * k - n_pts) / real'(n_pts)) * 0.80;
            e0 = ((c0[k] - (mid0 + sl0 * x)) / sl0) * 8192.0;
            e1 = ((c1[k] - (mid1 + sl1 * x)) / sl1) * 8192.0;
            if (e0 < 0.0) e0 = -e0;
            if (e1 < 0.0) e1 = -e1;
            if (e0 > max_inl0) max_inl0 = e0;
            if (e1 > max_inl1) max_inl1 = e1;
        end
    endtask

    task automatic run_cal_async_spi(
        input logic [7:0]              cal0_start,
        input logic [7:0]              cal0_stop,
        input logic [NUM_CHANNELS-1:0] exp_mask,
        input real                     half_ns
    );
        int timeout;
        spi_async_write(13'h101F, cal0_start, half_ns);

        timeout = 0;
        while (((busy & exp_mask) != exp_mask) && (timeout < 400)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if ((busy & exp_mask) != exp_mask) begin
            $error("FAIL: busy mask 0x%04h never asserted (got 0x%04h)", exp_mask, busy);
            err_cnt++;
        end

        timeout = 0;
        while ((|busy) && (timeout < 300000)) begin
            @(posedge clk_adc);
            timeout++;
        end
        if (|busy) begin
            $error("FAIL: calibration timed out (busy=0x%04h)", busy);
            err_cnt++;
        end

        spi_async_write(13'h101F, cal0_stop, half_ns);
    endtask

    // Helper for Suite 2 Monte Carlo batch runs
    task automatic run_mc_batch(
        input  string tag,
        inout  int unsigned rng,
        input  real   lo_mm,
        input  real   hi_mm,
        input  int    n_trials,
        input  bit    use_lms,
        output int    pass_cnt,
        output real   mean_pre,
        output real   mean_post,
        output real   max_post
    );
        real pre0, pre1, post0, post1;
        pass_cnt  = 0;
        mean_pre  = 0.0;
        mean_post = 0.0;
        max_post  = 0.0;

        for (int t = 0; t < n_trials; t++) begin
            for (int c = 0; c < 2; c++) begin
                reset_ch_nominal(c);
                for (int s = 0; s < 7; s++) begin
                    set_stage_params(c, s, rand_uniform(rng, lo_mm, hi_mm),
                                     0.0, 0.0, (s == 0) ? 20000.0 : 2000.0);
                end
            end

            // Reload defaults before each trial
            spi_async_write(13'h101F, 8'h02, 83.0);
            spi_async_write(13'h101F, 8'h00, 83.0);
            repeat (24) @(posedge clk_adc);

            measure_inl_2ch(16, 1'b0, pre0, pre1);

            if (use_lms) begin
                spi_async_write(13'h1027, 8'h00, 83.0); // CAL_8[7]=0
                spi_async_write(13'h1021, 8'h52, 83.0); // 32 iters, mu=2^-2
                spi_async_write(13'h1020, 8'h07, 83.0); // cal_stages=7, meas_cycles=0
                run_cal_async_spi(8'h41, 8'h40, 16'h0003, 83.0);
            end else begin
                spi_async_write(13'h1027, 8'h00, 83.0); // CAL_8[7]=0
                spi_async_write(13'h1020, 8'h07, 83.0); // cal_stages=7, meas_cycles=0
                run_cal_async_spi(8'h01, 8'h00, 16'h0003, 83.0);
            end

            measure_inl_2ch(16, 1'b0, post0, post1);

            mean_pre  += 0.5 * (pre0 + pre1);
            mean_post += 0.5 * (post0 + post1);
            if (post0 > max_post) max_post = post0;
            if (post1 > max_post) max_post = post1;
            if ((post0 < 0.5) && (post1 < 0.5)) pass_cnt++;
        end

        mean_pre  = mean_pre  / real'(n_trials);
        mean_post = mean_post / real'(n_trials);
        $display("  %-22s | %2d/%2d (%5.1f%%) | %7.3f | %7.3f | %7.3f",
                 tag, pass_cnt, n_trials, 100.0 * real'(pass_cnt) / real'(n_trials),
                 mean_pre, mean_post, max_post);
    endtask

    initial begin
        int unsigned rng;
        crv_cfg      cfg;
        logic [23:0] saved_w0_ch0, saved_w2_ch0, saved_w0_ch1, saved_w2_ch1;
        logic [23:0] chk_w0, chk_w2, off_rd;
        logic [7:0]  st8, cal0_val, cal1_val, cal2_val;
        real         pre0, pre1, post0, post1, crv_max_post, crv_mean_pre, crv_mean_post;
        int          abs_off, n_ch_checked;
        int          cov_direct, cov_lms, cov_ch1, cov_ch2, cov_ch12, cov_abort;

        cov_direct = 0; cov_lms = 0; cov_ch1 = 0; cov_ch2 = 0; cov_ch12 = 0; cov_abort = 0;

        // Allow optional +SEED=<val> override
        rng = 32'h616A_5B31;
        void'($value$plusargs("SEED=%d", rng));
        if (rng == 0) rng = 32'h616A_5B31;

        cfg = new();

        reset_n = 1'b0;
        repeat (5) @(posedge clk_adc);
        reset_n = 1'b1;
        repeat (24) @(posedge clk_adc);

        $display("========================================================================");
        $display(" GigaSphere CRV & Capacitor Mismatch Monte Carlo Suite (SEED=0x%08h)", rng);
        $display("========================================================================");

        //----------------------------------------------------------------------
        // SUITE 1: Constrained-Random Multi-Channel Calibration & Async SPI
        //----------------------------------------------------------------------
        $display("[Suite 1] Running 16 Constrained-Random Multi-Channel Calibration Trials...");
        crv_max_post  = 0.0;
        crv_mean_pre  = 0.0;
        crv_mean_post = 0.0;
        n_ch_checked  = 0;

        for (int t = 0; t < 16; t++) begin
            cfg.sample_trial(rng, VREFD);

            if (cfg.cal_mode) cov_lms++; else cov_direct++;
            if (cfg.ch_mask == 2'b01) cov_ch1++;
            else if (cfg.ch_mask == 2'b10) cov_ch2++;
            else cov_ch12++;
            if (cfg.inject_abort) cov_abort++;

            for (int c = 0; c < 2; c++) begin
                for (int s = 0; s < 7; s++) begin
                    set_stage_params(c, s, cfg.cap_mm[c][s], cfg.voff1[c][s],
                                     cfg.voff2[c][s], cfg.gain_a[c][s]);
                end
            end

            // Restore defaults cleanly before each trial
            spi_async_write(13'h101F, 8'h02, cfg.sclk_half_ns);
            spi_async_write(13'h101F, 8'h00, cfg.sclk_half_ns);
            repeat (24) @(posedge clk_adc);

            measure_inl_2ch(16, 1'b0, pre0, pre1);

            if (cfg.inject_abort) begin
                spi_async_abort(12, cfg.sclk_half_ns);
            end

            // Save weights on unselected channel if single-channel run
            spi_async_read24(13'h0000, saved_w0_ch0, cfg.sclk_half_ns);
            spi_async_read24(13'h0080, saved_w2_ch0, cfg.sclk_half_ns);
            spi_async_read24(13'h0100, saved_w0_ch1, cfg.sclk_half_ns);
            spi_async_read24(13'h0180, saved_w2_ch1, cfg.sclk_half_ns);

            spi_async_write(13'h1022, {6'd0, cfg.ch_mask}, cfg.sclk_half_ns);
            spi_async_write(13'h1023, 8'h00, cfg.sclk_half_ns);

            cal1_val = {1'b0, cfg.meas_cycles, 3'd7};
            cal2_val = {cfg.lms_iters, cfg.lms_mu_shift};
            // Always run calibration in 2's complement (CAL_0[3]=0) so adc_offset
            // is unbiased, then apply randomized output format for readout/INL checks.
            cal0_val = {1'b0, cfg.cal_mode, 2'b00, 1'b0, 2'b00, 1'b1};

            spi_async_write(13'h1027, 8'h00, cfg.sclk_half_ns); // CAL_8[7]=0 -> cal_stages=7
            spi_async_write(13'h1020, cal1_val, cfg.sclk_half_ns);
            spi_async_write(13'h1021, cal2_val, cfg.sclk_half_ns);
            run_cal_async_spi(cal0_val, (cal0_val & 8'hFE), {14'd0, cfg.ch_mask}, cfg.sclk_half_ns);

            if (cfg.out_fmt) begin
                logic [23:0] pre_fmt0, pre_fmt1;
                vip_r = VCMO + 0.25 * VREFD;
                vin_r = VCMO - 0.25 * VREFD;
                repeat (24) @(posedge clk_adc);
                #1;
                pre_fmt0 = synced_adc_cal[0];
                pre_fmt1 = synced_adc_cal[1];

                spi_async_write(13'h101F, {1'b0, cfg.cal_mode, 2'b00, 1'b1, 3'b000}, cfg.sclk_half_ns);
                repeat (4) @(posedge clk_adc);
                #1;
                if (cfg.ch_mask[0] && (synced_adc_cal[0] !== (pre_fmt0 ^ 24'h80_0000))) begin
                    $error("FAIL [CRV %0d]: ch0 offset-bin toggle mismatch", t);
                    err_cnt++;
                end
                if (cfg.ch_mask[1] && (synced_adc_cal[1] !== (pre_fmt1 ^ 24'h80_0000))) begin
                    $error("FAIL [CRV %0d]: ch1 offset-bin toggle mismatch", t);
                    err_cnt++;
                end
            end

            // Verify sticky STATUS_DONE_LO & W1C
            spi_async_read(13'h1042, st8, cfg.sclk_half_ns);
            if (st8 !== {6'd0, cfg.ch_mask}) begin
                $error("FAIL [CRV %0d]: STATUS_DONE_LO=0x%02h, exp=0x%02h", t, st8, {6'd0, cfg.ch_mask});
                err_cnt++;
            end
            spi_async_write(13'h1042, st8, cfg.sclk_half_ns);
            spi_async_read(13'h1042, st8, cfg.sclk_half_ns);
            if (st8 !== 8'h00) begin
                $error("FAIL [CRV %0d]: STATUS_DONE_LO not cleared by W1C (0x%02h)", t, st8);
                err_cnt++;
            end

            // Verify unselected channel isolation
            if (!cfg.ch_mask[0]) begin
                spi_async_read24(13'h0000, chk_w0, cfg.sclk_half_ns);
                spi_async_read24(13'h0080, chk_w2, cfg.sclk_half_ns);
                if ((chk_w0 !== saved_w0_ch0) || (chk_w2 !== saved_w2_ch0)) begin
                    $error("FAIL [CRV %0d]: ch0 modified when ch_mask=%b", t, cfg.ch_mask);
                    err_cnt++;
                end
            end
            if (!cfg.ch_mask[1]) begin
                spi_async_read24(13'h0100, chk_w0, cfg.sclk_half_ns);
                spi_async_read24(13'h0180, chk_w2, cfg.sclk_half_ns);
                if ((chk_w0 !== saved_w0_ch1) || (chk_w2 !== saved_w2_ch1)) begin
                    $error("FAIL [CRV %0d]: ch1 modified when ch_mask=%b", t, cfg.ch_mask);
                    err_cnt++;
                end
            end

            // Measure 33-point post-cal INL (handling randomized output format)
            measure_inl_2ch(32, cfg.out_fmt, post0, post1);

            if (cfg.ch_mask[0]) begin
                spi_async_read24(13'h00FC, off_rd, cfg.sclk_half_ns);
                abs_off = ($signed(off_rd) < 0) ? -$signed(off_rd) : $signed(off_rd);
                if (abs_off >= 256) begin
                    $error("FAIL [CRV %0d]: ch0 offset=%0d", t, $signed(off_rd));
                    err_cnt++;
                end
                if (post0 >= 0.25) begin
                    $error("FAIL [CRV %0d]: ch0 post INL=%0.3f >= 0.25 LSBs", t, post0);
                    err_cnt++;
                end
                crv_mean_pre  += pre0;
                crv_mean_post += post0;
                if (post0 > crv_max_post) crv_max_post = post0;
                n_ch_checked++;
            end
            if (cfg.ch_mask[1]) begin
                spi_async_read24(13'h01FC, off_rd, cfg.sclk_half_ns);
                abs_off = ($signed(off_rd) < 0) ? -$signed(off_rd) : $signed(off_rd);
                if (abs_off >= 256) begin
                    $error("FAIL [CRV %0d]: ch1 offset=%0d", t, $signed(off_rd));
                    err_cnt++;
                end
                if (post1 >= 0.25) begin
                    $error("FAIL [CRV %0d]: ch1 post INL=%0.3f >= 0.25 LSBs", t, post1);
                    err_cnt++;
                end
                crv_mean_pre  += pre1;
                crv_mean_post += post1;
                if (post1 > crv_max_post) crv_max_post = post1;
                n_ch_checked++;
            end
        end

        $display("  CRV Summary (%0d active channel runs): mean pre-cal INL = %0.2f LSBs, mean post-cal INL = %0.4f LSBs, max post-cal INL = %0.4f LSBs",
                 n_ch_checked, crv_mean_pre / real'(n_ch_checked),
                 crv_mean_post / real'(n_ch_checked), crv_max_post);
        $display("  CRV Coverage: DirectAvg=%0d, PropLMS=%0d, Ch0Only=%0d, Ch1Only=%0d, DualCh=%0d, SPIAbort=%0d",
                 cov_direct, cov_lms, cov_ch1, cov_ch2, cov_ch12, cov_abort);

        // Reset output format & enable both channels before Suite 2
        spi_async_write(13'h1022, 8'h03, 83.0);
        spi_async_write(13'h1023, 8'h00, 83.0);

        //----------------------------------------------------------------------
        // SUITE 2: Capacitor Mismatch Correction Envelope Monte Carlo Sweep
        //----------------------------------------------------------------------
        $display("");
        $display("[Suite 2] Capacitor Mismatch Correction Envelope Statistics (stages 0..6, 14b INL < 0.5 LSB):");
        $display("  Sweep Case             | Pass Rate     | Pre-INL | MeanPost| MaxPost");
        $display("  -----------------------+---------------+---------+---------+--------");

        begin
            real sym_bounds [0:9];
            real lms_bounds [0:3];
            real asym_bounds [0:3];
            int  pc;
            real mp, mo, mx;
            string lbl;

            sym_bounds  = '{0.01, 0.02, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40};
            lms_bounds  = '{0.05, 0.15, 0.25, 0.35};
            asym_bounds = '{0.10, 0.20, 0.30, 0.40};

            // 2a. Symmetric Direct Averaging
            for (int i = 0; i < 10; i++) begin
                lbl = $sformatf("Sym +/-%0d%% (Direct)", int'(sym_bounds[i] * 100.0));
                run_mc_batch(lbl, rng, -sym_bounds[i], sym_bounds[i], 10, 1'b0, pc, mp, mo, mx);
                if ((sym_bounds[i] <= 0.151) && (pc != 10)) begin
                    $error("FAIL [MC Sym Direct +/-%0d%%]: pass rate %0d/10 < 100%%",
                           int'(sym_bounds[i] * 100.0), pc);
                    err_cnt++;
                end
            end

            // 2b. Symmetric Proportional LMS comparison
            for (int i = 0; i < 4; i++) begin
                lbl = $sformatf("Sym +/-%0d%% (PropLMS)", int'(lms_bounds[i] * 100.0));
                run_mc_batch(lbl, rng, -lms_bounds[i], lms_bounds[i], 4, 1'b1, pc, mp, mo, mx);
                if ((lms_bounds[i] <= 0.151) && (pc != 4)) begin
                    $error("FAIL [MC Sym LMS +/-%0d%%]: pass rate %0d/4 < 100%%",
                           int'(lms_bounds[i] * 100.0), pc);
                    err_cnt++;
                end
            end

            // 2c. Asymmetric Positive-Only vs Negative-Only (shows radix > 2 clipping vs radix < 2 redundancy)
            for (int i = 0; i < 4; i++) begin
                lbl = $sformatf("Pos [0,+%0d%%] (Direct)", int'(asym_bounds[i] * 100.0));
                run_mc_batch(lbl, rng, 0.0, asym_bounds[i], 6, 1'b0, pc, mp, mo, mx);

                lbl = $sformatf("Neg [-%0d%%,0] (Direct)", int'(asym_bounds[i] * 100.0));
                run_mc_batch(lbl, rng, -asym_bounds[i], 0.0, 6, 1'b0, pc, mp, mo, mx);
                if ((asym_bounds[i] <= 0.301) && (pc != 6)) begin
                    $error("FAIL [MC Neg -%0d%%]: expected 100%% pass rate, got %0d/6",
                           int'(asym_bounds[i] * 100.0), pc);
                    err_cnt++;
                end
            end
        end

        //----------------------------------------------------------------------
        // SUITE 3: Asynchronous Non-Integer-Ratio SPI Random Stress (20 txns)
        //----------------------------------------------------------------------
        $display("");
        $display("[Suite 3] Running 20 Random Async Non-Integer-Ratio SPI Transactions...");
        begin
            real spi_halfs [0:3];
            logic [12:0] rand_addr;
            logic [23:0] exp24, got24;
            logic [7:0]  exp8, got8;
            real         hns;

            spi_halfs = '{83.0, 91.0, 107.0, 133.0};

            for (int k = 0; k < 20; k++) begin
                hns = spi_halfs[next_rng(rng) % 4];
                if (next_rng(rng) & 1) begin
                    spi_async_abort(5 + (next_rng(rng) % 11), hns);
                end

                if (next_rng(rng) & 1) begin
                    // Random 24-bit channel weight burst across ch 0..15, stage 0..17
                    logic [3:0] ch_idx;
                    logic       ws_idx;
                    logic [4:0] stg_idx;
                    ch_idx  = 4'(next_rng(rng) % 16);
                    ws_idx  = 1'(next_rng(rng) & 1);
                    stg_idx = 5'(next_rng(rng) % 18);
                    rand_addr = {1'b0, ch_idx, ws_idx, stg_idx, 2'b00};
                    exp24     = next_rng(rng) & 24'hFF_FFFF;
                    spi_async_write24(rand_addr, exp24, hns);
                    spi_async_read24 (rand_addr, got24, hns);
                    if (got24 !== exp24) begin
                        $error("FAIL [AsyncSPI 24b k=%0d addr=0x%04h half=%0.1fns]: got=0x%06h exp=0x%06h",
                               k, rand_addr, hns, got24, exp24);
                        err_cnt++;
                    end
                end else begin
                    // Random 8-bit scratch config register write/read (SPARE = 43 = 0x102B)
                    rand_addr = 13'h102B;
                    exp8      = 8'(next_rng(rng) & 8'hFF);
                    spi_async_write(rand_addr, exp8, hns);
                    spi_async_read (rand_addr, got8, hns);
                    if (got8 !== exp8) begin
                        $error("FAIL [AsyncSPI 8b k=%0d half=%0.1fns]: got=0x%02h exp=0x%02h",
                               k, hns, got8, exp8);
                        err_cnt++;
                    end
                end
            end
        end

        if (err_cnt == 0) begin
            $display("gigasphere_crv_tb: CRV, Monte Carlo cap_mm sweep, and async SPI stress passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : gigasphere_crv_tb
