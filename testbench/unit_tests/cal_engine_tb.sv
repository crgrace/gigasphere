//==============================================================================
// Testbench: cal_engine_tb
// Description: Self-checking integration testbench for cal_engine (FSM +
//              datapath + stage decoder) driving a behavioral ADC stub across
//              a 3-stage calibration + gain + offset run.
//==============================================================================
module cal_engine_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [15:0] write_data;
    logic        busy;
    logic        force_refp;
    logic        force_cm;
    logic        clear_regs;
    logic        force_msb;
    logic        force_lsb;
    logic        caldac_ctrl;
    logic [6:0]  calibrate_stage;
    logic [2:0]  current_stage;
    logic        weight_sel;
    logic        g_sel;
    logic        o_sel;
    logic        write;
    logic        lms_diag_valid;

    logic [15:0] adc_output;
    logic [15:0] current_weight;
    logic [3:0]  meas_cycles   = 4'd2;  // 2^2 = 4 samples per measurement
    logic [2:0]  cal_stages    = 3'd3;  // calibrate 3 stages (2, 1, 0)
    logic        calibrate     = 1'b0;
    logic        cal_mode      = 1'b0;
    logic        lms_sign_only = 1'b0;
    logic        lms_diag_mode = 1'b0;
    logic [3:0]  lms_mu_shift  = 4'd0;
    logic [3:0]  lms_iters     = 4'd0;
    logic        preload_lms    = 1'b0;
    logic        saw_clr_in_lms;

    logic        write_d;
    logic [15:0] cap_w0 [0:2];
    logic [15:0] cap_w2 [0:2];
    logic [15:0] diag_w0_stream [0:15];
    logic [15:0] diag_w2_stream [0:15];
    int          diag_w0_cnt;
    int          diag_w2_cnt;
    logic [15:0] cap_g;
    logic [15:0] cap_off;
    int          w0_cnt;
    int          w2_cnt;
    int          g_cnt;
    int          o_cnt;

    cal_engine dut (
        .write_data      (write_data),
        .busy            (busy),
        .force_refp      (force_refp),
        .force_cm        (force_cm),
        .clear_regs      (clear_regs),
        .force_msb       (force_msb),
        .force_lsb       (force_lsb),
        .caldac_ctrl     (caldac_ctrl),
        .calibrate_stage (calibrate_stage),
        .current_stage   (current_stage),
        .weight_sel      (weight_sel),
        .g_sel           (g_sel),
        .o_sel           (o_sel),
        .write           (write),
        .lms_diag_valid  (lms_diag_valid),
        .adc_output      (adc_output),
        .current_weight  (current_weight),
        .meas_cycles     (meas_cycles),
        .cal_stages      (cal_stages),
        .calibrate       (calibrate),
        .cal_mode        (cal_mode),
        .lms_sign_only   (lms_sign_only),
        .lms_diag_mode   (lms_diag_mode),
        .lms_mu_shift         (lms_mu_shift),
        .lms_iters            (lms_iters),
        .ph_offset_cal_vcm_en (1'b0),
        .clk                  (clk),
        .reset_n              (reset_n)
    );

    // Behavioral ADC stub returning distinct deterministic values per stage/mode:
    // Direct mode (cal_mode=0):
    //   Stage index k = 0,1,2 corresponding to one-hot calibrate_stage = 1<<k:
    //     w0: force 01 -> 3000 + 500*k, force 00 -> 1000 + 100*k => diff = 2000 + 400*k
    //     w2: force 01 -> 4000 + 600*k, force 10 -> 1500 + 200*k => diff = 2500 + 400*k
    // LMS mode (cal_mode=1):
    //   Closed-loop stub around stage 0 (true_w0 = 2000, true_w2 = 2500):
    //     w0: force 01 -> 3000, force 00 -> 1000 + cap_w0[0] => err = 2000 - cap_w0[0]
    //     w2: force 01 -> 4000, force 10 -> 1500 + cap_w2[0] => err = 2500 - cap_w2[0]
    // Gain (force_refp): 12000
    // Offset (force_cm): 500
    always_comb begin
        int k;
        adc_output = 16'd0;
        if (current_stage < 3'd3) begin
            current_weight = weight_sel ? cap_w2[current_stage] : cap_w0[current_stage];
        end else begin
            current_weight = 16'd0;
        end

        if (force_refp) begin
            adc_output = 16'd12000;
        end else if (force_cm) begin
            adc_output = 16'd500;
        end else if (calibrate_stage != 7'b0) begin
            k = (calibrate_stage == 7'b0010000) ? 0 :
                (calibrate_stage == 7'b0100000) ? 1 :
                (calibrate_stage == 7'b1000000) ? 2 : 0;
            if (cal_mode) begin
                if (!caldac_ctrl) begin
                    adc_output = ({force_msb, force_lsb} == 2'b01)
                               ? 16'd3000 : (16'd1000 + cap_w0[current_stage]);
                end else begin
                    adc_output = ({force_msb, force_lsb} == 2'b01)
                               ? 16'd4000 : (16'd1500 + cap_w2[current_stage]);
                end
            end else begin
                if (!caldac_ctrl) begin
                    adc_output = ({force_msb, force_lsb} == 2'b01) ? (16'd3000 + 16'(500 * k))
                                                                   : (16'd1000 + 16'(100 * k));
                end else begin
                    adc_output = ({force_msb, force_lsb} == 2'b01) ? (16'd4000 + 16'(600 * k))
                                                                   : (16'd1500 + 16'(200 * k));
                end
            end
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            write_d        <= 1'b0;
            w0_cnt         <= 0;
            w2_cnt         <= 0;
            g_cnt          <= 0;
            o_cnt          <= 0;
            diag_w0_cnt    <= 0;
            diag_w2_cnt    <= 0;
            saw_clr_in_lms <= 1'b0;
        end else if (preload_lms) begin
            cap_w0[0]      <= 16'd1500;
            cap_w2[0]      <= 16'd3000;
            w0_cnt         <= 0;
            w2_cnt         <= 0;
            g_cnt          <= 0;
            o_cnt          <= 0;
            diag_w0_cnt    <= 0;
            diag_w2_cnt    <= 0;
            saw_clr_in_lms <= 1'b0;
        end else begin
            write_d <= write;
            if (cal_mode && clear_regs) begin
                saw_clr_in_lms <= 1'b1;
            end
            if (lms_diag_valid) begin
                if (!weight_sel) begin
                    if (diag_w0_cnt < 16) diag_w0_stream[diag_w0_cnt] <= write_data;
                    diag_w0_cnt <= diag_w0_cnt + 1;
                end else begin
                    if (diag_w2_cnt < 16) diag_w2_stream[diag_w2_cnt] <= write_data;
                    diag_w2_cnt <= diag_w2_cnt + 1;
                end
            end
            if (write && !write_d) begin
                if (g_sel) begin
                    cap_g <= write_data;
                    g_cnt <= g_cnt + 1;
                end else if (o_sel) begin
                    cap_off <= write_data;
                    o_cnt   <= o_cnt + 1;
                end else if (!weight_sel) begin
                    cap_w0[current_stage] <= write_data;
                    w0_cnt                <= w0_cnt + 1;
                end else begin
                    cap_w2[current_stage] <= write_data;
                    w2_cnt                <= w2_cnt + 1;
                end
            end
        end
    end

    task automatic check(input string label, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=%0d (0x%04h), expected=%0d (0x%04h)", label, got, got, exp, exp);
            err_cnt++;
        end
    endtask

    initial begin
        int timeout;

        reset_n = 1'b0;
        repeat (3) @(posedge clk);
        reset_n = 1'b1;
        @(posedge clk);

        calibrate = 1'b1;

        timeout = 0;
        while (!busy && timeout < 20) begin
            @(posedge clk);
            timeout++;
        end
        if (!busy) begin
            $error("FAIL: busy never asserted");
            err_cnt++;
        end

        timeout = 0;
        while (busy && timeout < 5000) begin
            @(posedge clk);
            timeout++;
        end
        if (busy) begin
            $error("FAIL: cal_engine timed out waiting for completion");
            err_cnt++;
        end

        calibrate = 1'b0;
        repeat (3) @(posedge clk);

        check("w0_write_count", 16'(w0_cnt), 16'd3);
        check("w2_write_count", 16'(w2_cnt), 16'd3);
        check("g_write_count",  16'(g_cnt),  16'd1);
        check("o_write_count",  16'(o_cnt),  16'd1);

        // current_stage=2 -> k=0 (diff w0=2000, w2=2500)
        // current_stage=1 -> k=1 (diff w0=2400, w2=2900)
        // current_stage=0 -> k=2 (diff w0=2800, w2=3300)
        check("stage2_w0", cap_w0[2], 16'd2000);
        check("stage2_w2", cap_w2[2], 16'd2500);
        check("stage1_w0", cap_w0[1], 16'd2400);
        check("stage1_w2", cap_w2[1], 16'd2900);
        check("stage0_w0", cap_w0[0], 16'd2800);
        check("stage0_w2", cap_w2[0], 16'd3300);

        // Verify clean gain & offset (acc_clear now fires in WRITE_EN after gain)
        check("gain_meas",   cap_g,   16'd12000);
        check("offset_meas", cap_off, 16'd500);

        // 2. Closed-loop proportional LMS convergence test (stage 0: 1500->2000, 3000->2500)
        preload_lms = 1'b1;
        @(posedge clk);
        preload_lms = 1'b0;

        cal_mode      = 1'b1;
        lms_sign_only = 1'b0;
        lms_mu_shift  = 4'd1;  // step = 1/2
        lms_iters     = 4'd4;  // 16 iterations
        cal_stages    = 3'd1;
        meas_cycles   = 4'd0;
        calibrate     = 1'b1;

        timeout = 0;
        while (!busy && timeout < 20) begin
            @(posedge clk);
            timeout++;
        end
        if (!busy) begin
            $error("FAIL: LMS busy never asserted");
            err_cnt++;
        end

        timeout = 0;
        while (busy && timeout < 20000) begin
            @(posedge clk);
            timeout++;
        end
        if (busy) begin
            $error("FAIL: cal_engine LMS timed out");
            err_cnt++;
        end

        calibrate = 1'b0;
        repeat (3) @(posedge clk);

        check("lms_no_clear_regs", {15'd0, saw_clr_in_lms}, 16'd0);
        check("lms_w0_write_cnt",  16'(w0_cnt),             16'd16);
        check("lms_w2_write_cnt",  16'(w2_cnt),             16'd16);
        check("lms_stage0_w0",     cap_w0[0],               16'd2000);
        check("lms_stage0_w2",     cap_w2[0],               16'd2500);
        check("lms_gain_meas",     cap_g,                   16'd12000);
        check("lms_offset_meas",   cap_off,                 16'd500);

        // 3. LMS diagnostic streaming mode (8 iterations/weight, step-by-step trajectory)
        preload_lms = 1'b1;
        @(posedge clk);
        preload_lms = 1'b0;

        cal_mode      = 1'b1;
        lms_diag_mode = 1'b1;
        lms_sign_only = 1'b0;
        lms_mu_shift  = 4'd1; // step = 1/2
        lms_iters     = 4'd3; // 8 iterations
        cal_stages    = 3'd1;
        meas_cycles   = 4'd0;
        calibrate     = 1'b1;

        timeout = 0;
        while (!busy && timeout < 20) begin
            @(posedge clk);
            timeout++;
        end
        timeout = 0;
        while (busy && timeout < 20000) begin
            @(posedge clk);
            timeout++;
        end
        if (busy) begin
            $error("FAIL: cal_engine LMS diagnostic timed out");
            err_cnt++;
        end

        calibrate     = 1'b0;
        lms_diag_mode = 1'b0;
        repeat (3) @(posedge clk);

        check("diag_w0_cnt", 16'(diag_w0_cnt), 16'd8);
        check("diag_w2_cnt", 16'(diag_w2_cnt), 16'd8);
        check("diag_w0_0",   diag_w0_stream[0], 16'd1750);
        check("diag_w0_1",   diag_w0_stream[1], 16'd1875);
        check("diag_w0_2",   diag_w0_stream[2], 16'd1937);
        check("diag_w0_3",   diag_w0_stream[3], 16'd1968);
        check("diag_w0_4",   diag_w0_stream[4], 16'd1984);
        check("diag_w0_5",   diag_w0_stream[5], 16'd1992);
        check("diag_w0_6",   diag_w0_stream[6], 16'd1996);
        check("diag_w0_7",   diag_w0_stream[7], 16'd1998);
        check("diag_w2_0",   diag_w2_stream[0], 16'd2750);
        check("diag_w2_1",   diag_w2_stream[1], 16'd2625);
        check("diag_w2_2",   diag_w2_stream[2], 16'd2563);
        check("diag_w2_3",   diag_w2_stream[3], 16'd2532);
        check("diag_w2_4",   diag_w2_stream[4], 16'd2516);
        check("diag_w2_5",   diag_w2_stream[5], 16'd2508);
        check("diag_w2_6",   diag_w2_stream[6], 16'd2504);
        check("diag_w2_7",   diag_w2_stream[7], 16'd2502);
        check("diag_w0_fin", cap_w0[0],         16'd1998);
        check("diag_w2_fin", cap_w2[0],         16'd2502);

        if (err_cnt == 0) begin
            $display("cal_engine_tb: direct + closed-loop LMS + diag streaming runs verified.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : cal_engine_tb
