//==============================================================================
// Testbench: regfile_tb
// Description: Self-checking unit testbench for the unified 16-channel, 18-stage,
//              24-bit core-writeable regfile. Verifies:
//                - Default weights and config registers (incl. CAL_CH_EN = 0xFFFF)
//                - Simultaneous multi-channel 1-cycle 24-bit core writes
//                - Concurrent host read + core write without contention
//                - Host byte-wise weight & config R/W
//                - Per-channel core_clear_regs isolation
//                - Core-writeable STATUS_BUSY, STATUS_DONE (W1C), STATUS_OVF (W1C),
//                  CH_STATUS, and DIAG scratchpad
//==============================================================================
module regfile_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    logic [7:0]  config_bits [0:59];
    logic [7:0]  host_rdata;
    logic [23:0] w0 [0:15][0:17];
    logic [23:0] w2 [0:15][0:17];

    logic [15:0] core_clear_regs = 16'd0;
    logic [15:0] core_we         = 16'd0;
    logic [3:0]  core_stage      [0:15];
    logic [15:0] core_weight_sel = 16'd0;
    logic [15:0] core_g_sel      = 16'd0;
    logic [15:0] core_o_sel      = 16'd0;
    logic [23:0] core_wdata      [0:15];
    logic [15:0] core_busy       = 16'd0;
    logic [15:0] core_overflow   = 16'd0;
    logic [3:0]  cal_stages      = 4'd3;
    logic        load_calib_defaults  = 1'b0;
    logic        load_config_defaults = 1'b0;
    logic        core_diag_we         = 1'b0;
    logic [3:0]  core_diag_addr       = 4'd0;
    logic [7:0]  core_diag_wdata      = 8'h00;

    logic [12:0] host_waddr = 13'd0;
    logic [7:0]  host_wdata = 8'h00;
    logic        host_we    = 1'b0;
    logic [12:0] host_raddr = 13'd0;
    logic        host_re    = 1'b0;

    regfile dut (
        .config_bits          (config_bits),
        .host_rdata           (host_rdata),
        .w0                   (w0),
        .w2                   (w2),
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
        .host_waddr           (host_waddr),
        .host_wdata           (host_wdata),
        .host_we              (host_we),
        .host_raddr           (host_raddr),
        .host_re              (host_re),
        .clk                  (clk),
        .reset_n              (reset_n)
    );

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

    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    task automatic host_write(input logic [12:0] addr, input logic [7:0] data);
        host_waddr = addr;
        host_wdata = data;
        host_we    = 1'b1;
        tick();
        host_we    = 1'b0;
    endtask

    task automatic host_read(input logic [12:0] addr, output logic [7:0] data);
        host_raddr = addr;
        host_re    = 1'b1;
        tick();
        data       = host_rdata;
        host_re    = 1'b0;
    endtask

    task automatic host_read24(input logic [12:0] base_addr, output logic [23:0] word);
        logic [7:0] b0, b1, b2;
        host_read(base_addr + 13'd0, b0);
        host_read(base_addr + 13'd1, b1);
        host_read(base_addr + 13'd2, b2);
        word = {b2, b1, b0};
    endtask

    initial begin
        logic [7:0]  r8;
        logic [23:0] r24;

        for (int c = 0; c < 16; c++) begin
            core_stage[c] = 3'd0;
            core_wdata[c] = 24'd0;
        end

        reset_n = 1'b0;
        tick();
        reset_n = 1'b1;
        tick();

        // 1. Default config & weights across channels (ch 0 & ch 15)
        check8 ("def_BUFFER",    config_bits[0],  8'hA3);
        check8 ("def_CAL_1",     config_bits[32], 8'h78);
        check8 ("def_CAL_5",     config_bits[36], 8'h04);
        check8 ("def_CAL_8",     config_bits[39], 8'h80);
        check8 ("def_SD_DAC_CFG", config_bits[56], 8'h06);
        check8 ("def_CH_EN_LO",  config_bits[34], 8'hFF);
        check8 ("def_CH_EN_HI",  config_bits[35], 8'hFF);
        check24("def_w2_ch0_s0",  w2[0][0],  24'h20_0000);
        check24("def_w0_ch0_s0",  w0[0][0],  24'hE0_0000);
        check24("def_w2_ch15_s17", w2[15][17], 24'd38);
        check24("def_w0_ch15_s17", w0[15][17], -24'sd38);

        // 2. Simultaneous 1-cycle 24-bit core writes on ch 0, ch 7, ch 15
        core_stage[0]       = 4'd1;
        core_weight_sel[0]  = 1'b0;
        core_wdata[0]       = 24'hAB_CDEF;
        core_stage[7]       = 4'd2;
        core_weight_sel[7]  = 1'b1;
        core_wdata[7]       = 24'h12_3456;
        core_stage[15]      = 4'd0;
        core_g_sel[15]      = 1'b1;
        core_wdata[15]      = 24'h3F_7040;
        core_we             = 16'b1000_0000_1000_0001;
        // Concurrent host read during core write
        host_raddr          = 13'h1000; // BUFFER
        host_re             = 1'b1;
        tick();
        core_we             = 16'd0;
        core_g_sel          = 16'd0;
        host_re             = 1'b0;
        check8 ("conc_host_rd",   host_rdata, 8'hA3);
        check24("core_ch0_w0_s1", w0[0][1],   24'hAB_CDEF);
        check24("core_ch7_w2_s2", w2[7][2],   24'h12_3456);
        host_read24(13'h0F7C, r24); // ch15 adc_gain
        check24("core_ch15_gain", r24,        24'h3F_7040);

        // 3. Host byte writes (config + ch15 stage 17 w2)
        host_write(13'h101F, 8'h41); // CAL_0
        check8("host_cfg_CAL0", config_bits[31], 8'h41);
        // Sigma-Delta DAC SPI registers (13'h1038..13'h103B)
        host_write(13'h1038, 8'hC7); // SD_DAC_CFG
        host_write(13'h1039, 8'h34); // SD_DAC_CODE_LO
        host_write(13'h103A, 8'h12); // SD_DAC_CODE_MID
        host_write(13'h103B, 8'h03); // SD_DAC_CODE_HI
        host_read(13'h1038, r8); check8("sd_dac_cfg_rd",      r8, 8'hC7);
        host_read(13'h1039, r8); check8("sd_dac_code_lo_rd",  r8, 8'h34);
        host_read(13'h103A, r8); check8("sd_dac_code_mid_rd", r8, 8'h12);
        host_read(13'h103B, r8); check8("sd_dac_code_hi_rd",  r8, 8'h03);
        host_write(13'h0FC4, 8'h5A); // ch15, w2 (bit7=1), slot=17 (0x44), byte=0 -> 0x0F80 + 17*4 = 0x0FC4
        host_write(13'h0FC5, 8'h6B);
        host_write(13'h0FC6, 8'h7C);
        check24("host_ch15_w2_s17", w2[15][17], 24'h7C_6B5A);

        // 4. Per-channel core_clear_regs isolation (clear ch0 stages 0..2, keep ch7 untouched)
        core_clear_regs[0] = 1'b1;
        tick();
        core_clear_regs[0] = 1'b0;
        check24("clr_ch0_s1", w0[0][1], 24'h00_0000);
        check24("keep_ch0_s3", w0[0][3], -24'(int'(2097152.0 / (1.9 ** 3)))); // cal_stages=3 -> s3 preserved
        check24("keep_ch7_s2", w2[7][2], 24'h12_3456);

        // 5. Core-writeable status registers: BUSY, DONE (W1C), OVF (W1C), CH_STATUS
        core_busy     = 16'h0103; // ch 0, 1, 8 busy
        core_stage[8] = 4'd5;
        tick();
        host_read(13'h1040, r8); check8("status_busy_lo", r8, 8'h03);
        host_read(13'h1041, r8); check8("status_busy_hi", r8, 8'h01);
        host_read(13'h1068, r8); check8("ch8_status_busy", r8, 8'b0010_0101); // busy=1, stage=5

        // Finish ch 0 and ch 8, pulse overflow on ch 1 & ch 15
        core_busy     = 16'h0002;
        core_overflow = 16'h8002;
        tick();
        core_overflow = 16'd0;
        host_read(13'h1042, r8); check8("status_done_lo", r8, 8'h01);
        host_read(13'h1043, r8); check8("status_done_hi", r8, 8'h01);
        host_read(13'h1044, r8); check8("status_ovf_lo",  r8, 8'h02);
        host_read(13'h1045, r8); check8("status_ovf_hi",  r8, 8'h80);
        host_read(13'h1068, r8); check8("ch8_status_done", r8, 8'b0100_0101); // done=1, busy=0, stage=5
        host_read(13'h106F, r8); check8("ch15_status_ovf", r8, 8'b1000_0000); // ovf=1

        // W1C clears on DONE and OVF
        host_write(13'h1042, 8'h01);
        host_write(13'h1045, 8'h80);
        host_read(13'h1042, r8); check8("w1c_done_lo", r8, 8'h00);
        host_read(13'h1043, r8); check8("w1c_done_hi_kept", r8, 8'h01);
        host_read(13'h1045, r8); check8("w1c_ovf_hi",  r8, 8'h00);
        host_read(13'h1044, r8); check8("w1c_ovf_lo_kept", r8, 8'h02);

        // 6. Core-writeable 16-byte diagnostic scratchpad
        core_diag_we    = 1'b1;
        core_diag_addr  = 4'hA;
        core_diag_wdata = 8'hE7;
        tick();
        core_diag_we    = 1'b0;
        host_read(13'h105A, r8);
        check8("diag_scratch_A", r8, 8'hE7);

        // 7. Reload config & calib defaults
        load_config_defaults = 1'b1;
        load_calib_defaults  = 1'b1;
        tick();
        load_config_defaults = 1'b0;
        load_calib_defaults  = 1'b0;
        check8 ("reload_CAL_0",       config_bits[31], 8'h00);
        check8 ("reload_SD_DAC_CFG",  config_bits[56], 8'h06);
        check24("reload_w2_s0",       w2[15][17],      24'd38);

        if (err_cnt == 0) begin
            $display("regfile_tb: unified 16-channel core-writeable regfile checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : regfile_tb
