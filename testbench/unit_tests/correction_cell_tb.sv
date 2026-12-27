//==============================================================================
// Testbench: correction_cell_tb
// Description: Self-checking unit testbench for correction_cell.
//==============================================================================
module correction_cell_tb;
    timeunit 1ns;
    timeprecision 10ps;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [15:0] sum_out;
    logic [15:0] sum_out_fl;
    logic [15:0] sum_in = 16'h0000;
    logic        msb    = 1'b0;
    logic        lsb    = 1'b1;
    logic [15:0] w0     = 16'hF000;  // -4096 in 2's complement
    logic [15:0] w2     = 16'h1000;  // +4096

    correction_cell dut (
        .sum_out (sum_out),
        .sum_in  (sum_in),
        .msb     (msb),
        .lsb     (lsb),
        .w0      (w0),
        .w2      (w2),
        .clk     (clk),
        .reset_n (reset_n)
    );

    correction_cell #(
        .DATA_WIDTH  (16),
        .IS_FLASH_2B (1'b1)
    ) dut_flash (
        .sum_out (sum_out_fl),
        .sum_in  (sum_in),
        .msb     (msb),
        .lsb     (lsb),
        .w0      (w0),
        .w2      (w2),
        .clk     (clk),
        .reset_n (reset_n)
    );

    task automatic check(input string label, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%04h, expected=0x%04h", label, got, exp);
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
        check("reset_sum_out", sum_out, 16'h0000);
        reset_n = 1'b1;

        // 2'b01: pass sum_in unchanged
        sum_in = 16'h2345; msb = 1'b0; lsb = 1'b1;
        tick();
        check("dec_01_pass", sum_out, 16'h2345);

        // 2'b00: sum_in + w0 (negative two's complement)
        sum_in = 16'h2000; msb = 1'b0; lsb = 1'b0;
        tick();
        check("dec_00_add_w0", sum_out, 16'h1000);

        // 2'b10: sum_in + w2
        sum_in = 16'h2000; msb = 1'b1; lsb = 1'b0;
        tick();
        check("dec_10_add_w2", sum_out, 16'h3000);

        // 2'b11: default pass sum_in
        sum_in = 16'h55AA; msb = 1'b1; lsb = 1'b1;
        tick();
        check("dec_11_default", sum_out, 16'h55AA);

        // Wrap-around arithmetic check
        sum_in = 16'hF800; w2 = 16'h1000; msb = 1'b1; lsb = 1'b0;
        tick();
        check("wrap_around", sum_out, 16'h0800);

        // Stage-18 2-bit flash mid-riser mapping (w2 = 0x0100 = 256 -> half=128, 3half=384)
        sum_in = 16'h1000; w2 = 16'h0100;
        msb = 1'b0; lsb = 1'b0; tick(); check("flash_00", sum_out_fl, 16'h0E80); // -384
        msb = 1'b0; lsb = 1'b1; tick(); check("flash_01", sum_out_fl, 16'h0F80); // -128
        msb = 1'b1; lsb = 1'b0; tick(); check("flash_10", sum_out_fl, 16'h1080); // +128
        msb = 1'b1; lsb = 1'b1; tick(); check("flash_11", sum_out_fl, 16'h1180); // +384

        if (err_cnt == 0) begin
            $display("correction_cell_tb: all checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : correction_cell_tb
