//==============================================================================
// Testbench: cal_engine_datapath_tb
// Description: Self-checking unit testbench for cal_engine_datapath.
//==============================================================================
module cal_engine_datapath_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [15:0] write_data;
    logic        latency_cnt_max;
    logic        stage_cnt_zero;
    logic        cycle_cnt_zero;
    logic        iter_cnt_zero;
    logic [2:0]  current_stage;

    logic [15:0] adc_output        = 16'h0000;
    logic [15:0] current_weight    = 16'h0000;
    logic [3:0]  meas_cycles       = 4'd0;
    logic [2:0]  cal_stages        = 3'd0;
    logic [3:0]  lms_mu_shift      = 4'd0;
    logic [3:0]  lms_iters         = 4'd0;
    logic        lms_sign_only     = 1'b0;
    logic        lms_update_en     = 1'b0;
    logic        clear_latency_cnt = 1'b0;
    logic        clear_cycle_cnt   = 1'b0;
    logic        clear_stage_cnt   = 1'b0;
    logic        alu_en            = 1'b0;
    logic        alu_sub           = 1'b0;
    logic        acc_clear         = 1'b0;
    logic        ld_meas           = 1'b0;
    logic        ld_calbits        = 1'b0;
    logic        ld_calcycles      = 1'b0;
    logic        ld_lms_iters      = 1'b0;
    logic        ld_weight         = 1'b0;
    logic        latency_cnt_en    = 1'b0;
    logic        stage_cnt_en      = 1'b0;
    logic        cycle_cnt_en      = 1'b0;
    logic        iter_cnt_en       = 1'b0;

    cal_engine_datapath dut (
        .write_data        (write_data),
        .latency_cnt_max   (latency_cnt_max),
        .stage_cnt_zero    (stage_cnt_zero),
        .cycle_cnt_zero    (cycle_cnt_zero),
        .iter_cnt_zero     (iter_cnt_zero),
        .current_stage     (current_stage),
        .adc_output        (adc_output),
        .current_weight    (current_weight),
        .meas_cycles       (meas_cycles),
        .cal_stages        (cal_stages),
        .lms_mu_shift      (lms_mu_shift),
        .lms_iters         (lms_iters),
        .lms_sign_only     (lms_sign_only),
        .lms_update_en     (lms_update_en),
        .clear_latency_cnt (clear_latency_cnt),
        .clear_cycle_cnt   (clear_cycle_cnt),
        .clear_stage_cnt   (clear_stage_cnt),
        .alu_en            (alu_en),
        .alu_sub           (alu_sub),
        .acc_clear         (acc_clear),
        .ld_meas           (ld_meas),
        .ld_calbits        (ld_calbits),
        .ld_calcycles      (ld_calcycles),
        .ld_lms_iters      (ld_lms_iters),
        .ld_weight         (ld_weight),
        .latency_cnt_en    (latency_cnt_en),
        .stage_cnt_en      (stage_cnt_en),
        .cycle_cnt_en      (cycle_cnt_en),
        .iter_cnt_en       (iter_cnt_en),
        .clk               (clk),
        .reset_n           (reset_n)
    );

    task automatic apply_lms_err(input logic signed [15:0] err_val);
        acc_clear  = 1'b1;
        adc_output = err_val;
        ld_meas    = 1'b1;
        tick();
        acc_clear  = 1'b0;
        ld_meas    = 1'b0;
        alu_en     = 1'b1;
        alu_sub    = 1'b0;
        tick();
        alu_en     = 1'b0;
        ld_weight  = 1'b1;
        tick();
        ld_weight  = 1'b0;
    endtask

    task automatic check(input string label, input logic [31:0] got, input logic [31:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%0h (%0d), expected=0x%0h (%0d)", label, got, got, exp, exp);
            err_cnt++;
        end
    endtask

    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    initial begin
        reset_n = 1'b0;
        tick();
        check("reset_write_data", {16'd0, write_data},     32'd0);
        check("reset_stage_zero", {31'd0, stage_cnt_zero}, 32'd1);
        check("reset_cycle_zero", {31'd0, cycle_cnt_zero}, 32'd1);
        reset_n = 1'b1;

        // 1. Stage counter load & decrement (cal_stages = 4)
        cal_stages = 3'd4;
        ld_calbits = 1'b1;
        tick();
        ld_calbits = 1'b0;
        check("stage_loaded_4", {29'd0, current_stage},  32'd4);
        check("stage_not_zero", {31'd0, stage_cnt_zero}, 32'd0);

        stage_cnt_en = 1'b1;
        for (int s = 3; s >= 0; s--) begin
            tick();
            check("stage_dec", {29'd0, current_stage}, 32'(s));
        end
        stage_cnt_en = 1'b0;
        check("stage_reached_zero", {31'd0, stage_cnt_zero}, 32'd1);

        // 2. Accumulate + subtract + averaging right shift
        // meas_cycles = 2 => 2^2 = 4 samples.
        // Add 4 * 1000 (= 4000), subtract 4 * 200 (= 800) => net 3200 >> 2 = 800.
        meas_cycles  = 4'd2;
        acc_clear    = 1'b1;
        ld_calcycles = 1'b1;
        tick();
        acc_clear    = 1'b0;
        ld_calcycles = 1'b0;
        check("cycle_loaded_not_zero", {31'd0, cycle_cnt_zero}, 32'd0);

        adc_output = 16'd1000;
        ld_meas    = 1'b1;
        tick();

        // calibration_cycles = 2^2 - 1 = 3: counts 3->2->1->0 (3 ticks), plus
        // 1 final ALU cycle (4 samples total) with cycle_cnt_en deasserted.
        alu_en       = 1'b1;
        alu_sub      = 1'b0;
        cycle_cnt_en = 1'b1;
        for (int c = 0; c < 2; c++) begin
            tick();
            check("add_not_zero_yet", {31'd0, cycle_cnt_zero}, 32'd0);
        end
        tick();
        check("add_reached_zero", {31'd0, cycle_cnt_zero}, 32'd1);
        cycle_cnt_en = 1'b0;
        tick();
        alu_en       = 1'b0;

        adc_output   = 16'd200;
        ld_calcycles = 1'b1;
        tick();
        ld_calcycles = 1'b0;

        alu_en       = 1'b1;
        alu_sub      = 1'b1;
        cycle_cnt_en = 1'b1;
        repeat (3) tick();
        check("sub_reached_zero", {31'd0, cycle_cnt_zero}, 32'd1);
        cycle_cnt_en = 1'b0;
        tick();
        alu_en       = 1'b0;
        alu_sub      = 1'b0;

        ld_weight = 1'b1;
        tick();
        ld_weight = 1'b0;
        check("averaged_weight", {16'd0, write_data}, 32'd800);

        // 3. Latency counter (15 ticks)
        clear_latency_cnt = 1'b1;
        tick();
        clear_latency_cnt = 1'b0;

        latency_cnt_en = 1'b1;
        repeat (14) tick();
        check("lat_14_not_max", {31'd0, latency_cnt_max}, 32'd0);
        tick();
        check("lat_15_max", {31'd0, latency_cnt_max}, 32'd1);
        latency_cnt_en = 1'b0;

        // 4. Priority checks (clear > load > enable; clear > enable; write_data hold)
        // write_data must hold 800 when ld_weight = 0
        adc_output = 16'd9999;
        ld_meas    = 1'b1;
        acc_clear  = 1'b1;
        alu_en     = 1'b1; // acc_clear beats alu_en
        tick();
        acc_clear  = 1'b0;
        alu_en     = 1'b0;
        ld_meas    = 1'b0;
        check("write_data_hold", {16'd0, write_data}, 32'd800);
        ld_weight = 1'b1;
        tick();
        ld_weight = 1'b0;
        check("acc_clr_beat_alu_en", {16'd0, write_data}, 32'd0);

        // clear_stage_cnt beats ld_calbits & stage_cnt_en; ld_calbits beats stage_cnt_en
        cal_stages      = 3'd6;
        ld_calbits      = 1'b1;
        stage_cnt_en    = 1'b1;
        clear_stage_cnt = 1'b1;
        tick();
        check("stg_clr_beats_ld_en", {29'd0, current_stage}, 32'd0);
        clear_stage_cnt = 1'b0;
        tick();
        check("stg_ld_beats_en", {29'd0, current_stage}, 32'd6);
        ld_calbits   = 1'b0;
        stage_cnt_en = 1'b0;

        // clear_cycle_cnt beats ld_calcycles & cycle_cnt_en; ld_calcycles beats cycle_cnt_en
        meas_cycles     = 4'd3;
        ld_calcycles    = 1'b1;
        cycle_cnt_en    = 1'b1;
        clear_cycle_cnt = 1'b1;
        tick();
        check("cyc_clr_beats_ld_en", {31'd0, cycle_cnt_zero}, 32'd1);
        clear_cycle_cnt = 1'b0;
        tick();
        check("cyc_ld_beats_en", {31'd0, cycle_cnt_zero}, 32'd0);
        ld_calcycles = 1'b0;
        cycle_cnt_en = 1'b0;

        // clear_latency_cnt beats enable
        latency_cnt_en    = 1'b1;
        clear_latency_cnt = 1'b1;
        tick();
        check("lat_clr_beats_en", {31'd0, latency_cnt_max}, 32'd0);
        latency_cnt_en    = 1'b0;
        clear_latency_cnt = 1'b0;

        // 5. LMS weight update arithmetic (sign+mag, sign-only) & iter_cnt countdown
        meas_cycles    = 4'd0;
        lms_update_en  = 1'b1;
        current_weight = 16'd2000;

        // 5a. Sign+magnitude LMS (mu = 2^-2 -> /4, minimum step 1 for non-zero error)
        lms_sign_only = 1'b0;
        lms_mu_shift  = 4'd2;
        apply_lms_err(16'sd800);  check("lms_prop_pos800", {16'd0, write_data}, 32'd2200);
        apply_lms_err(-16'sd800); check("lms_prop_neg800", {16'd0, write_data}, 32'd1800);
        apply_lms_err(16'sd1);    check("lms_prop_pos1",   {16'd0, write_data}, 32'd2001);
        apply_lms_err(-16'sd1);   check("lms_prop_neg1",   {16'd0, write_data}, 32'd1999);
        apply_lms_err(16'sd0);    check("lms_prop_zero",   {16'd0, write_data}, 32'd2000);

        // 5b. Sign-only LMS (mu_shift = 4 -> step +/-16)
        lms_sign_only = 1'b1;
        lms_mu_shift  = 4'd4;
        apply_lms_err(16'sd5);    check("lms_sign_pos",  {16'd0, write_data}, 32'd2016);
        apply_lms_err(-16'sd5);   check("lms_sign_neg",  {16'd0, write_data}, 32'd1984);
        apply_lms_err(16'sd0);    check("lms_sign_zero", {16'd0, write_data}, 32'd2000);
        lms_update_en = 1'b0;

        // 5c. iter_cnt countdown & priority (lms_iters = 2 -> target 3, 4 total iters)
        lms_iters    = 4'd2;
        ld_lms_iters = 1'b1;
        tick();
        ld_lms_iters = 1'b0;
        check("iter_loaded_not_zero", {31'd0, iter_cnt_zero}, 32'd0);
        iter_cnt_en = 1'b1;
        repeat (2) tick(); // 3 -> 2 -> 1
        check("iter_cnt1_not_zero", {31'd0, iter_cnt_zero}, 32'd0);
        tick(); // 1 -> 0
        check("iter_cnt0_zero", {31'd0, iter_cnt_zero}, 32'd1);
        iter_cnt_en = 1'b0;

        // clear_stage_cnt beats ld_lms_iters & iter_cnt_en
        ld_lms_iters    = 1'b1;
        iter_cnt_en     = 1'b1;
        clear_stage_cnt = 1'b1;
        tick();
        check("iter_clr_beats_ld_en", {31'd0, iter_cnt_zero}, 32'd1);
        clear_stage_cnt = 1'b0;
        ld_lms_iters    = 1'b0;
        iter_cnt_en     = 1'b0;

        if (err_cnt == 0) begin
            $display("cal_engine_datapath_tb: all checks (incl. LMS) passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : cal_engine_datapath_tb
