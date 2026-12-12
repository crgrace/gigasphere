//==============================================================================
// Testbench: cal_engine_fsm_tb
// Description: Self-checking unit testbench for the simplified 9-state
//              cal_engine_fsm exercising zero-stage early exit and full
//              single-stage + gain + offset sequence (including acc_clear fix).
//==============================================================================
module cal_engine_fsm_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [1:0] force_cal;
    logic       force_refp;
    logic       force_cm;
    logic       busy;
    logic       cal_stage_en;
    logic       caldac_ctrl;
    logic       clear_regs;
    logic       clear_latency_cnt;
    logic       clear_cycle_cnt;
    logic       clear_stage_cnt;
    logic       alu_en;
    logic       alu_sub;
    logic       acc_clear;
    logic       ld_meas;
    logic       ld_calbits;
    logic       ld_calcycles;
    logic       ld_lms_iters;
    logic       ld_weight;
    logic       lms_update_en;
    logic       lms_diag_valid;
    logic       weight_sel;
    logic       g_sel;
    logic       o_sel;
    logic       latency_cnt_en;
    logic       stage_cnt_en;
    logic       cycle_cnt_en;
    logic       iter_cnt_en;
    logic       write;

    logic calibrate       = 1'b0;
    logic cal_mode        = 1'b0;
    logic lms_diag_mode   = 1'b0;
    logic latency_cnt_max = 1'b0;
    logic stage_cnt_zero  = 1'b0;
    logic cycle_cnt_zero  = 1'b0;
    logic iter_cnt_zero   = 1'b1;

    cal_engine_fsm dut (
        .force_cal         (force_cal),
        .force_refp        (force_refp),
        .force_cm          (force_cm),
        .busy              (busy),
        .cal_stage_en      (cal_stage_en),
        .caldac_ctrl       (caldac_ctrl),
        .clear_regs        (clear_regs),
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
        .lms_update_en     (lms_update_en),
        .lms_diag_valid    (lms_diag_valid),
        .weight_sel        (weight_sel),
        .g_sel             (g_sel),
        .o_sel             (o_sel),
        .latency_cnt_en    (latency_cnt_en),
        .stage_cnt_en      (stage_cnt_en),
        .cycle_cnt_en      (cycle_cnt_en),
        .iter_cnt_en       (iter_cnt_en),
        .write             (write),
        .calibrate         (calibrate),
        .cal_mode          (cal_mode),
        .lms_diag_mode     (lms_diag_mode),
        .latency_cnt_max   (latency_cnt_max),
        .stage_cnt_zero    (stage_cnt_zero),
        .cycle_cnt_zero    (cycle_cnt_zero),
        .iter_cnt_zero     (iter_cnt_zero),
        .clk               (clk),
        .reset_n           (reset_n)
    );

    task automatic check(input string label, input logic [1:0] got, input logic [1:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=%b, expected=%b", label, got, exp);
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
        check("reset_busy", {1'b0, busy}, 2'b00);
        reset_n = 1'b1;

        // Case A: Zero stages (IDLE -> INIT_ADC -> LOAD_CFG -> STAGE_START -> DONE -> IDLE)
        stage_cnt_zero = 1'b1;
        calibrate      = 1'b1;
        tick(); check("A_INIT_ADC_clear_regs",  {1'b0, clear_regs}, 2'b01);
                check("A_INIT_ADC_busy",        {1'b0, busy},       2'b01);
        tick(); check("A_LOAD_CFG_ld_calbits",  {1'b0, ld_calbits}, 2'b01);
        tick(); check("A_STAGE_START_acc_clr",  {1'b0, acc_clear},  2'b01);
        tick(); check("A_DONE_busy_low",        {1'b0, busy},       2'b00);
        calibrate = 1'b0;
        tick(); check("A_IDLE_busy_low",        {1'b0, busy},       2'b00);

        // Case B: Full 1-stage + gain + offset sequence (9-state FSM)
        stage_cnt_zero  = 1'b0;
        latency_cnt_max = 1'b1;
        cycle_cnt_zero  = 1'b1;
        calibrate       = 1'b1;

        tick(); // INIT_ADC
        tick(); // LOAD_CFG
        tick(); // STAGE_START
        check("B_STAGE_START_stage_en", {1'b0, stage_cnt_en}, 2'b01);

        // PH_W0: MEAS(01, add) - MEAS(00, sub)
        tick(); // WAIT_LATENCY (PH_W0, sub=0)
        check("B_W0_WL0_force_cal", force_cal,           2'b01);
        check("B_W0_WL0_cal_stage", {1'b0, cal_stage_en}, 2'b01);
        check("B_W0_WL0_caldac",    {1'b0, caldac_ctrl},  2'b00);

        tick(); // MEASURE (PH_W0, sub=0)
        check("B_W0_M0_alu_en",  {1'b0, alu_en},  2'b01);
        check("B_W0_M0_alu_sub", {1'b0, alu_sub}, 2'b00);
        check("B_W0_M0_force",   force_cal,       2'b01);

        tick(); // WAIT_LATENCY (PH_W0, sub=1)
        check("B_W0_WL1_force_cal", force_cal, 2'b00);

        tick(); // MEASURE (PH_W0, sub=1)
        check("B_W0_M1_alu_en",  {1'b0, alu_en},  2'b01);
        check("B_W0_M1_alu_sub", {1'b0, alu_sub}, 2'b01);
        check("B_W0_M1_force",   force_cal,       2'b00);

        tick(); // WRITE_LD (PH_W0)
        check("B_W0_LD_ld_weight",  {1'b0, ld_weight},  2'b01);
        check("B_W0_LD_weight_sel", {1'b0, weight_sel}, 2'b00);

        tick(); // WRITE_EN (PH_W0)
        check("B_W0_EN_write",     {1'b0, write},     2'b01);
        check("B_W0_EN_acc_clear", {1'b0, acc_clear}, 2'b01);

        // PH_W2: MEAS(01, add, caldac=1) - MEAS(10, sub, caldac=1)
        tick(); // WAIT_LATENCY (PH_W2, sub=0)
        check("B_W2_WL0_caldac",    {1'b0, caldac_ctrl}, 2'b01);
        check("B_W2_WL0_force_cal", force_cal,           2'b01);

        tick(); // MEASURE (PH_W2, sub=0)
        check("B_W2_M0_alu_en",  {1'b0, alu_en},      2'b01);
        check("B_W2_M0_alu_sub", {1'b0, alu_sub},     2'b00);
        check("B_W2_M0_caldac",  {1'b0, caldac_ctrl}, 2'b01);

        tick(); // WAIT_LATENCY (PH_W2, sub=1)
        check("B_W2_WL1_force_cal", force_cal,           2'b10);
        check("B_W2_WL1_caldac",    {1'b0, caldac_ctrl}, 2'b01);

        tick(); // MEASURE (PH_W2, sub=1)
        check("B_W2_M1_alu_en",  {1'b0, alu_en},  2'b01);
        check("B_W2_M1_alu_sub", {1'b0, alu_sub}, 2'b01);
        check("B_W2_M1_force",   force_cal,       2'b10);

        tick(); // WRITE_LD (PH_W2)
        check("B_W2_LD_ld_weight",  {1'b0, ld_weight},  2'b01);
        check("B_W2_LD_weight_sel", {1'b0, weight_sel}, 2'b01);

        // Assert stage_cnt_zero before entering WRITE_EN so next phase is PH_GAIN
        stage_cnt_zero = 1'b1;
        tick(); // WRITE_EN (PH_W2)
        check("B_W2_EN_write",      {1'b0, write},      2'b01);
        check("B_W2_EN_weight_sel", {1'b0, weight_sel}, 2'b01);
        check("B_W2_EN_acc_clear",  {1'b0, acc_clear},  2'b01);

        // PH_GAIN
        tick(); // WAIT_LATENCY (PH_GAIN)
        check("B_G_WL_force_refp", {1'b0, force_refp},   2'b01);
        check("B_G_WL_cal_stage",  {1'b0, cal_stage_en}, 2'b00);

        tick(); // MEASURE (PH_GAIN)
        check("B_G_M_force_refp", {1'b0, force_refp}, 2'b01);
        check("B_G_M_alu_en",     {1'b0, alu_en},     2'b01);

        tick(); // WRITE_LD (PH_GAIN)
        check("B_G_LD_g_sel",     {1'b0, g_sel},     2'b01);
        check("B_G_LD_ld_weight", {1'b0, ld_weight}, 2'b01);

        tick(); // WRITE_EN (PH_GAIN) -> must assert acc_clear!
        check("B_G_EN_g_sel",     {1'b0, g_sel},     2'b01);
        check("B_G_EN_write",     {1'b0, write},     2'b01);
        check("B_G_EN_acc_clear", {1'b0, acc_clear}, 2'b01);

        // PH_OFFSET
        tick(); // WAIT_LATENCY (PH_OFFSET)
        check("B_O_WL_force_cm", {1'b0, force_cm}, 2'b01);

        tick(); // MEASURE (PH_OFFSET)
        check("B_O_M_force_cm", {1'b0, force_cm}, 2'b01);
        check("B_O_M_alu_en",   {1'b0, alu_en},   2'b01);

        tick(); // WRITE_LD (PH_OFFSET)
        check("B_O_LD_o_sel",     {1'b0, o_sel},     2'b01);
        check("B_O_LD_ld_weight", {1'b0, ld_weight}, 2'b01);

        tick(); // WRITE_EN (PH_OFFSET)
        check("B_O_EN_o_sel",     {1'b0, o_sel},     2'b01);
        check("B_O_EN_write",     {1'b0, write},     2'b01);
        check("B_O_EN_acc_clear", {1'b0, acc_clear}, 2'b01);

        tick(); // DONE
        check("B_DONE_busy", {1'b0, busy}, 2'b00);

        calibrate = 1'b0;
        tick(); // IDLE
        check("B_IDLE_busy", {1'b0, busy}, 2'b00);

        // Case C: Iterative LMS mode (cal_mode = 1, 2 iterations per weight)
        cal_mode        = 1'b1;
        stage_cnt_zero  = 1'b0;
        latency_cnt_max = 1'b1;
        cycle_cnt_zero  = 1'b1;
        iter_cnt_zero   = 1'b0;
        calibrate       = 1'b1;

        tick(); // INIT_ADC: must NOT clear CL weights in LMS mode
        check("C_INIT_no_clear_regs", {1'b0, clear_regs}, 2'b00);
        check("C_INIT_busy",          {1'b0, busy},       2'b01);

        tick(); // LOAD_CFG
        check("C_LOAD_CFG_ld_bits",   {1'b0, ld_calbits}, 2'b01);

        tick(); // STAGE_START: loads iter_cnt for PH_W0
        check("C_STAGE_ld_lms_iters", {1'b0, ld_lms_iters}, 2'b01);

        // PH_W0, iteration 1 (iter_cnt_zero = 0 -> loop back in PH_W0)
        tick(); check("C_W0_it1_ld_lms_0", {1'b0, ld_lms_iters}, 2'b00); // WAIT_LATENCY sub=0
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD (PH_W0)
        check("C_W0_it1_lms_upd",    {1'b0, lms_update_en}, 2'b01);
        check("C_W0_it1_weight_sel", {1'b0, weight_sel},    2'b00);
        tick(); // WRITE_EN (PH_W0)
        check("C_W0_it1_write",      {1'b0, write},         2'b01);

        // PH_W0, iteration 2 (iter_cnt_en must pulse 1 cycle on loop-back)
        tick(); // WAIT_LATENCY sub=0 (stayed in PH_W0)
        check("C_W0_it2_caldac",     {1'b0, caldac_ctrl},  2'b00);
        check("C_W0_it2_iter_en",    {1'b0, iter_cnt_en},  2'b01);
        check("C_W0_it2_ld_lms_0",   {1'b0, ld_lms_iters}, 2'b00);
        iter_cnt_zero = 1'b1; // last iteration for PH_W0
        tick(); // MEASURE sub=0
        check("C_W0_it2_iter_en_0",  {1'b0, iter_cnt_en},  2'b00);
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD (PH_W0)
        check("C_W0_it2_lms_upd",    {1'b0, lms_update_en}, 2'b01);
        tick(); // WRITE_EN (PH_W0 -> PH_W2, reloads iter_cnt)

        // PH_W2, iteration 1 (ld_lms_iters pulses on PH_W0 -> PH_W2 transition)
        tick(); // WAIT_LATENCY sub=0
        check("C_W2_it1_caldac",     {1'b0, caldac_ctrl},  2'b01);
        check("C_W2_it1_ld_lms",     {1'b0, ld_lms_iters}, 2'b01);
        check("C_W2_it1_iter_en_0",  {1'b0, iter_cnt_en},  2'b00);
        iter_cnt_zero  = 1'b0;
        stage_cnt_zero = 1'b1;
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD (PH_W2)
        check("C_W2_it1_lms_upd",    {1'b0, lms_update_en}, 2'b01);
        check("C_W2_it1_weight_sel", {1'b0, weight_sel},    2'b01);
        tick(); // WRITE_EN (PH_W2)

        // PH_W2, iteration 2 (loop back in PH_W2, iter_cnt_en pulses)
        tick(); // WAIT_LATENCY sub=0
        check("C_W2_it2_caldac",     {1'b0, caldac_ctrl},  2'b01);
        check("C_W2_it2_iter_en",    {1'b0, iter_cnt_en},  2'b01);
        iter_cnt_zero = 1'b1;
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD (PH_W2)
        tick(); // WRITE_EN (PH_W2 -> PH_GAIN)

        // PH_GAIN & PH_OFFSET must have lms_update_en = 0
        tick(); check("C_G_WL_force_refp", {1'b0, force_refp}, 2'b01);
        tick(); // MEASURE
        tick(); check("C_G_LD_no_lms",     {1'b0, lms_update_en}, 2'b00);
        tick(); // WRITE_EN
        tick(); check("C_O_WL_force_cm",   {1'b0, force_cm},      2'b01);
        tick(); // MEASURE
        tick(); check("C_O_LD_no_lms",     {1'b0, lms_update_en}, 2'b00);
        tick(); // WRITE_EN
        tick(); check("C_DONE_busy",       {1'b0, busy},          2'b00);

        calibrate = 1'b0;
        cal_mode  = 1'b0;
        tick(); // IDLE

        // Case D: LMS diagnostic streaming mode (cal_mode = 1, lms_diag_mode = 1)
        cal_mode        = 1'b1;
        lms_diag_mode   = 1'b1;
        stage_cnt_zero  = 1'b0;
        latency_cnt_max = 1'b1;
        cycle_cnt_zero  = 1'b1;
        iter_cnt_zero   = 1'b0;
        calibrate       = 1'b1;

        tick(); // INIT_ADC
        tick(); // LOAD_CFG
        tick(); // STAGE_START

        // PH_W0 iteration 1 -> DIAG_OUT -> WAIT_LATENCY (PH_W0, iter 2)
        tick(); // WAIT_LATENCY sub=0
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD
        tick(); // WRITE_EN
        check("D_W0_it1_en_diag0",   {1'b0, lms_diag_valid}, 2'b00);
        check("D_W0_it1_en_iter0",   {1'b0, iter_cnt_en},    2'b00);
        tick(); // DIAG_OUT
        check("D_W0_it1_diag_vld",   {1'b0, lms_diag_valid}, 2'b01);
        check("D_W0_it1_diag_wr0",   {1'b0, write},          2'b00);
        check("D_W0_it1_diag_wsel",  {1'b0, weight_sel},     2'b00);
        tick(); // WAIT_LATENCY (loop back PH_W0, iter_cnt_en pulses)
        check("D_W0_it2_diag_0",     {1'b0, lms_diag_valid}, 2'b00);
        check("D_W0_it2_iter_en",    {1'b0, iter_cnt_en},    2'b01);

        // PH_W0 iteration 2 -> DIAG_OUT -> WAIT_LATENCY (PH_W2, ld_lms_iters pulses)
        iter_cnt_zero = 1'b1;
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD
        tick(); // WRITE_EN
        tick(); // DIAG_OUT (PH_W0 final iter)
        check("D_W0_it2_diag_vld",   {1'b0, lms_diag_valid}, 2'b01);
        tick(); // WAIT_LATENCY (PH_W2 iter 1)
        check("D_W2_it1_caldac",     {1'b0, caldac_ctrl},    2'b01);
        check("D_W2_it1_ld_lms",     {1'b0, ld_lms_iters},   2'b01);

        // PH_W2 iteration 1 -> DIAG_OUT -> PH_GAIN (no DIAG_OUT on PH_GAIN/PH_OFFSET)
        stage_cnt_zero = 1'b1;
        tick(); // MEASURE sub=0
        tick(); // WAIT_LATENCY sub=1
        tick(); // MEASURE sub=1
        tick(); // WRITE_LD
        tick(); // WRITE_EN
        tick(); // DIAG_OUT (PH_W2)
        check("D_W2_it1_diag_vld",   {1'b0, lms_diag_valid}, 2'b01);
        check("D_W2_it1_diag_wsel",  {1'b0, weight_sel},     2'b01);
        tick(); check("D_G_WL_force_refp", {1'b0, force_refp},     2'b01);
        tick(); // MEASURE (PH_GAIN)
        tick(); // WRITE_LD (PH_GAIN)
        tick(); // WRITE_EN (PH_GAIN)
        tick(); check("D_O_WL_force_cm",   {1'b0, force_cm},       2'b01);
        check("D_G_no_diag",               {1'b0, lms_diag_valid}, 2'b00);
        tick(); // MEASURE (PH_OFFSET)
        tick(); // WRITE_LD (PH_OFFSET)
        tick(); // WRITE_EN (PH_OFFSET)
        tick(); check("D_DONE_busy",       {1'b0, busy},           2'b00);
        check("D_O_no_diag",               {1'b0, lms_diag_valid}, 2'b00);

        calibrate     = 1'b0;
        cal_mode      = 1'b0;
        lms_diag_mode = 1'b0;
        tick(); // IDLE

        if (err_cnt == 0) begin
            $display("cal_engine_fsm_tb: simplified 10-state FSM (direct + LMS + diag) checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : cal_engine_fsm_tb
