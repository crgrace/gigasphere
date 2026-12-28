//==============================================================================
// Testbench: correction_logic_tb
// Description: Self-checking unit testbench for correction_logic verifying
//              15-stage pipelined weighting, output format conversion, and
//              overflow/underflow pinning.
//==============================================================================
module correction_logic_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk1 = 1'b0;
    logic clk2;
    logic reset_n = 1'b0;
    always #5 clk1 = ~clk1;
    assign clk2 = ~clk1;

    logic [15:0] calibrated_adc_out;
    logic        overflow_flag;
    logic [15:0] w0 [0:14];
    logic [15:0] w2 [0:14];
    logic [0:14] msb;
    logic [0:14] lsb;
    logic        output_format       = 1'b0;
    logic        busy                = 1'b0;
    logic        enable_overflow_mon = 1'b1;

    correction_logic dut (
        .calibrated_adc_out  (calibrated_adc_out),
        .overflow_flag       (overflow_flag),
        .w0                  (w0),
        .w2                  (w2),
        .msb                 (msb),
        .lsb                 (lsb),
        .output_format       (output_format),
        .busy                (busy),
        .enable_overflow_mon (enable_overflow_mon),
        .clk1                (clk1),
        .clk2                (clk2),
        .reset_n             (reset_n),
        .adc_offset          ('0),
        .offset_corr_en      (1'b0),
        .last_stage_2bit_en  (1'b0),
        .nl_corr_en          (1'b0),
        .nl_stage_en         (4'h0),
        .nl_c3_pk            ('0),
        .nl_c5_pk            ('0),
        .nl_c7_pk            ('0)
    );

    task automatic set_ideal_weights();
        for (int i = 0; i < 15; i++) begin
            w2[i] = 16'd1 << (14 - i);
            w0[i] = -(16'd1 << (14 - i));
        end
    endtask

    task automatic set_all_mid();
        for (int i = 0; i < 15; i++) begin
            msb[i] = 1'b0;
            lsb[i] = 1'b1;
        end
    endtask

    task automatic set_stage(input int idx, input logic [1:0] dec);
        msb[idx] = dec[1];
        lsb[idx] = dec[0];
    endtask

    task automatic flush(input int cycles);
        repeat (cycles) @(posedge clk1);
        #1;
    endtask

    task automatic check(input string label, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%04h, expected=0x%04h", label, got, exp);
            err_cnt++;
        end
    endtask

    initial begin
        set_ideal_weights();
        set_all_mid();

        reset_n = 1'b0;
        flush(3);
        reset_n = 1'b1;

        // 1. All 01 (zero) -> 0x0000 (2's comp) and 0x8000 (offset binary)
        flush(12);
        output_format = 1'b0; #1; check("all_mid_2c",  calibrated_adc_out, 16'h0000);
        output_format = 1'b1; #1; check("all_mid_off", calibrated_adc_out, 16'h8000);
        output_format = 1'b0;

        // 2. Stage 0 = 10 (+16384 = 0x4000)
        set_stage(0, 2'b10);
        flush(12);
        output_format = 1'b0; #1; check("s0_pos_2c",  calibrated_adc_out, 16'h4000);
        output_format = 1'b1; #1; check("s0_pos_off", calibrated_adc_out, 16'hC000);
        output_format = 1'b0;

        // 3. Stage 0 = 00 (-16384 = 0xC000)
        set_stage(0, 2'b00);
        flush(12);
        output_format = 1'b0; #1; check("s0_neg_2c",  calibrated_adc_out, 16'hC000);
        output_format = 1'b1; #1; check("s0_neg_off", calibrated_adc_out, 16'h4000);
        output_format = 1'b0;

        // 4. Multi-stage combination:
        //    stage 0 = 10 (+16384), stage 1 = 00 (-8192), stage 2 = 10 (+4096), stage 4 = 10 (+1024)
        //    sum = +13312 = 0x3400
        set_all_mid();
        set_stage(0, 2'b10);
        set_stage(1, 2'b00);
        set_stage(2, 2'b10);
        set_stage(4, 2'b10);
        flush(12);
        check("multi_stage_sum", calibrated_adc_out, 16'h3400);

        // 5. Overflow pinning: stage 0=10, stage 1=10, w2[0]=0x5000, w2[1]=0x4000 -> sum=0x9000 (MSB=1)
        set_all_mid();
        w2[0] = 16'h5000;
        w2[1] = 16'h4000;
        set_stage(0, 2'b10);
        set_stage(1, 2'b10);
        flush(12);
        enable_overflow_mon = 1'b1; busy = 1'b0; #1;
        check("overflow_pin",  calibrated_adc_out, 16'h7FFF);
        check("overflow_flag", {15'd0, overflow_flag}, 16'd1);
        busy = 1'b1; #1;
        check("overflow_busy_bypass", calibrated_adc_out, 16'h9000);
        check("overflow_busy_flag",   {15'd0, overflow_flag}, 16'd0);
        busy = 1'b0; enable_overflow_mon = 1'b0; #1;
        check("overflow_en_bypass", calibrated_adc_out, 16'h9000);
        check("overflow_en_flag",   {15'd0, overflow_flag}, 16'd0);
        enable_overflow_mon = 1'b1;

        // 6. Underflow pinning: stage 0=00, stage 1=00, w0[0]=0xB000, w0[1]=0xC000 -> sum=0x7000 (MSB=0)
        set_all_mid();
        w0[0] = 16'hB000;
        w0[1] = 16'hC000;
        set_stage(0, 2'b00);
        set_stage(1, 2'b00);
        flush(12);
        check("underflow_pin",  calibrated_adc_out, 16'h8000);
        check("underflow_flag", {15'd0, overflow_flag}, 16'd1);

        if (err_cnt == 0) begin
            $display("correction_logic_tb: all checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : correction_logic_tb
