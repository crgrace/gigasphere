//==============================================================================
// Testbench: external_interface_tb
// Description: Self-checking unit testbench for external_interface (16-channel,
//              18-stage, 24-bit unified regfile + SPI peripheral controller).
//              Verifies SPI single/burst R/W across ch 0 & ch 15, native
//              1-cycle core calibration writes, and status/diag readback.
//==============================================================================
module external_interface_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int ADDR_W = EXT_ADDR_W; // 13

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [7:0]  config_bits [0:55];
    logic [23:0] w0 [0:15][0:17];
    logic [23:0] w2 [0:15][0:17];
    logic        piso;

    logic [15:0] core_clear_regs = 16'd0;
    logic [15:0] core_we         = 16'd0;
    logic [2:0]  core_stage      [0:15];
    logic [15:0] core_weight_sel = 16'd0;
    logic [15:0] core_g_sel      = 16'd0;
    logic [15:0] core_o_sel      = 16'd0;
    logic [23:0] core_wdata      [0:15];
    logic [15:0] core_busy       = 16'd0;
    logic [15:0] core_overflow   = 16'd0;
    logic [2:0]  cal_stages      = 3'd2;
    logic        load_calib_defaults  = 1'b0;
    logic        load_config_defaults = 1'b0;
    logic        core_diag_we         = 1'b0;
    logic [3:0]  core_diag_addr       = 4'd0;
    logic [7:0]  core_diag_wdata      = 8'h00;

    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;

    external_interface dut (
        .config_bits          (config_bits),
        .w0                   (w0),
        .w2                   (w2),
        .piso                 (piso),
        .core_clear_regs      (core_clear_regs),
        .core_we              (core_we),
        .core_stage           (core_stage),
        .core_weight_sel      (core_weight_sel),
        .core_g_sel           (core_g_sel),
        .core_o_sel           (core_o_sel),
        .core_wdata           (core_wdata),
        .core_busy            (core_busy),
        .core_overflow        (core_overflow),
        .cal_stages           (cal_stages),
        .load_calib_defaults  (load_calib_defaults),
        .load_config_defaults (load_config_defaults),
        .core_diag_we         (core_diag_we),
        .core_diag_addr       (core_diag_addr),
        .core_diag_wdata      (core_diag_wdata),
        .sclk                 (sclk),
        .cs_n                 (cs_n),
        .posi                 (posi),
        .clk                  (clk),
        .reset_n              (reset_n),
        .core_nl_we           (1'b0),
        .core_nl_ch           (4'd0),
        .core_nl_stg          (2'd0),
        .core_nl_c3           (12'd0),
        .core_nl_c5           (12'd0),
        .core_nl_c7           (12'd0),
        .core_nl_rho          (12'd0)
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

    task automatic spi_write(input logic [ADDR_W-1:0] addr, input logic [7:0] data);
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

    task automatic spi_read(input logic [ADDR_W-1:0] addr, output logic [7:0] data);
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

    task automatic spi_write24(input logic [ADDR_W-1:0] base_addr, input logic [23:0] word);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr  = {1'b1, 2'b00, base_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8],   dummy);
        spi_xfer_byte(hdr[7:0],    dummy);
        spi_xfer_byte(word[7:0],   dummy);
        spi_xfer_byte(word[15:8],  dummy);
        spi_xfer_byte(word[23:16], dummy);
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
    endtask

    task automatic spi_read24(input logic [ADDR_W-1:0] base_addr, output logic [23:0] word);
        logic [15:0] hdr;
        logic [7:0]  dummy;
        logic [7:0]  b0, b1, b2;
        hdr  = {1'b0, 2'b00, base_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy);
        spi_xfer_byte(hdr[7:0],  dummy);
        spi_xfer_byte(8'h00,     b0);
        spi_xfer_byte(8'h00,     b1);
        spi_xfer_byte(8'h00,     b2);
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
        word = {b2, b1, b0};
    endtask

    task automatic check8(input string label, input logic [7:0] got, input logic [7:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%02h, expected=0x%02h", label, got, exp);
            err_cnt++;
        end
    endtask

    task automatic check24(input string label, input logic [23:0] got, input logic [23:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%06h, expected=0x%06h", label, got, exp);
            err_cnt++;
        end
    endtask

    initial begin
        logic [7:0]  rd8;
        logic [23:0] rd24;

        for (int c = 0; c < 16; c++) begin
            core_stage[c] = 3'd0;
            core_wdata[c] = 24'd0;
        end

        reset_n = 1'b0;
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        repeat (4) @(posedge clk);

        // 1. SPI single-byte config R/W (BUFFER default, CAL_2 write/readback)
        spi_read(13'h1000, rd8);
        check8("spi_rd_BUFFER_def", rd8, 8'hA3);

        spi_write(13'h1021, 8'h52);
        check8("spi_wr_CAL_2", config_bits[33], 8'h52);
        spi_read(13'h1021, rd8);
        check8("spi_rd_CAL_2", rd8, 8'h52);

        // 2. SPI 3-byte burst R/W on ch 0 (stage 2 w2) and ch 15 (stage 1 w0)
        spi_write24(13'h0088, 24'hAB_1234);
        check24("spi_wr_ch0_w2_s2", w2[0][2], 24'hAB_1234);
        spi_read24(13'h0088, rd24);
        check24("spi_rd_ch0_w2_s2", rd24, 24'hAB_1234);

        spi_write24(13'h0F04, 24'h09_CDEF);
        check24("spi_wr_ch15_w0_s1", w0[15][1], 24'h09_CDEF);
        spi_read24(13'h0F04, rd24);
        check24("spi_rd_ch15_w0_s1", rd24, 24'h09_CDEF);

        // 3. Native 1-cycle core calibration write & SPI status/diag readback
        core_busy[15]       = 1'b1;
        @(posedge clk);
        core_stage[15]      = 3'd3;
        core_weight_sel[15] = 1'b1;
        core_wdata[15]      = 24'h44_5566;
        core_we[15]         = 1'b1;
        @(posedge clk);
        #1;
        core_we[15]         = 1'b0;
        core_busy[15]       = 1'b0;
        core_overflow[15]   = 1'b1;
        core_diag_we        = 1'b1;
        core_diag_addr      = 4'hA;
        core_diag_wdata     = 8'hE7;
        @(posedge clk);
        #1;
        core_overflow[15]   = 1'b0;
        core_diag_we        = 1'b0;

        check24("core_ch15_w2_s3", w2[15][3], 24'h44_5566);
        spi_read(13'h1043, rd8); check8("spi_rd_done_hi",   rd8, 8'h80);
        spi_read(13'h1045, rd8); check8("spi_rd_ovf_hi",    rd8, 8'h80);
        spi_read(13'h106F, rd8); check8("spi_rd_ch15_stat", rd8, 8'hC3);
        spi_read(13'h105A, rd8); check8("spi_rd_diag_A",    rd8, 8'hE7);
        spi_read24(13'h0F8C, rd24); check24("spi_rd_ch15_w2_s3", rd24, 24'h44_5566);

        if (err_cnt == 0) begin
            $display("external_interface_tb: 16-ch SPI peripheral and 1-cycle core writes passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : external_interface_tb
