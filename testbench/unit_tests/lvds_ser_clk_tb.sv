//==============================================================================
// File: lvds_ser_clk_tb.sv
// Description: Self-checking testbench for lvds_backend_top
//              (lvds_ser_clk_div + ser16_ddr_sdr):
//                1. Verifies 1.04 GHz -> /2 (520 MHz) -> /8 (65 MHz) division
//                2. Verifies PLL bypass mode (ext_clk replaces pll_clk_1g04)
//                3. Verifies 16:1 SDR serialization (MSB-first & LSB-first)
//                4. Verifies 16:1 DDR serialization on both edges of 520 MHz DCLK
//                5. Verifies test pattern mode (16'hA5C3)
//==============================================================================
`timescale 1ps/1ps

module lvds_ser_clk_tb;

    localparam int NUM_CH = 4;
    // 1.04 GHz => period = 961.538 ps -> half period = 481 ps (approx 1.0395 GHz)
    localparam int HALF_1G04_PS = 481;
    // Different frequency for ext_clk when testing PLL bypass (e.g. ~800 MHz -> half 625 ps)
    localparam int HALF_EXT_PS  = 625;

    logic pll_clk_1g04 = 1'b0;
    logic ext_clk      = 1'b0;
    always #(HALF_1G04_PS) pll_clk_1g04 = ~pll_clk_1g04;
    always #(HALF_EXT_PS)  ext_clk      = ~ext_clk;

    logic [NUM_CH-1:0] lvds_dout;
    logic              lvds_dclk;
    logic              clk_65m_adc;
    logic              clk_520m_ddr;
    logic              clk_1g04_sdr;
    logic [15:0]       adc_word_in [0:NUM_CH-1];
    logic              pll_bypass  = 1'b0;
    logic              ddr_mode    = 1'b0;
    logic              lsb_first   = 1'b0;
    logic              test_pat_en = 1'b0;
    logic              ser_en      = 1'b1;
    logic              reset_n     = 1'b0;

    lvds_backend_top #(
        .NUM_CHANNELS (NUM_CH)
    ) u_dut (
        .lvds_dout    (lvds_dout),
        .lvds_dclk    (lvds_dclk),
        .clk_65m_adc  (clk_65m_adc),
        .clk_520m_ddr (clk_520m_ddr),
        .clk_1g04_sdr (clk_1g04_sdr),
        .adc_word_in  (adc_word_in),
        .test_pattern (16'hA5C3),
        .pll_clk_1g04 (pll_clk_1g04),
        .ext_clk      (ext_clk),
        .pll_bypass   (pll_bypass),
        .ddr_mode     (ddr_mode),
        .lsb_first    (lsb_first),
        .test_pat_en  (test_pat_en),
        .ser_en       (ser_en),
        .reset_n      (reset_n)
    );

    int fail_cnt = 0;
    task automatic check_eq16(input string tag, input logic [15:0] got, input logic [15:0] exp);
        if (got !== exp) begin
            $display("[FAIL] %s: got=0x%04x exp=0x%04x", tag, got, exp);
            fail_cnt++;
        end else begin
            $display("[PASS] %s: 0x%04x", tag, got);
        end
    endtask

    task automatic check_cond(input string tag, input logic cond);
        if (!cond) begin
            $display("[FAIL] %s", tag);
            fail_cnt++;
        end else begin
            $display("[PASS] %s", tag);
        end
    endtask

    task automatic reset_dut();
        reset_n = 1'b0;
        repeat (4) @(posedge (pll_bypass ? ext_clk : pll_clk_1g04));
        #100;
        reset_n = 1'b1;
    endtask

    task automatic capture_sdr_word(input int ch, input logic lsb_f, output logic [15:0] rx);
        rx = 16'd0;
        // Align to start of next word (bit_phase_cnt == 0 after load)
        wait (u_dut.bit_phase_cnt == 4'd1);
        for (int i = 0; i < 16; i++) begin
            #200; // sample well inside bit UI
            if (lsb_f) rx[i]      = lvds_dout[ch];
            else       rx[15 - i] = lvds_dout[ch];
            @(posedge lvds_dclk);
        end
    endtask

    task automatic capture_ddr_word(input int ch, input logic lsb_f, output logic [15:0] rx);
        rx = 16'd0;
        // Wait for start of a fresh DDR word (ddr_phase_cnt == 0 -> loaded on posedge clk_ddr)
        wait (u_dut.ddr_phase_cnt == 3'd0);
        @(posedge lvds_dclk);
        for (int k = 0; k < 8; k++) begin
            #200; // clk_ddr == 1 -> even bit (first of pair)
            if (lsb_f) rx[2*k]      = lvds_dout[ch];
            else       rx[15 - 2*k] = lvds_dout[ch];
            @(negedge lvds_dclk);
            #200; // clk_ddr == 0 -> odd bit (second of pair)
            if (lsb_f) rx[2*k + 1]      = lvds_dout[ch];
            else       rx[15 - (2*k+1)] = lvds_dout[ch];
            if (k < 7) @(posedge lvds_dclk);
        end
    endtask

    initial begin
        logic [15:0] rx;
        int ddr_edges, w_edges;
        time t0, t1;

        adc_word_in[0] = 16'h1234;
        adc_word_in[1] = 16'hDEAD;
        adc_word_in[2] = 16'h5AA5;
        adc_word_in[3] = 16'hF00D;

        // ---------------------------------------------------------------------
        // Test 1: Clock Divider Ratios (1.04 GHz -> /2 520 MHz -> /8 65 MHz)
        // ---------------------------------------------------------------------
        pll_bypass = 1'b0;
        ddr_mode   = 1'b1;
        ser_en     = 1'b1;
        reset_dut();
        ddr_edges = 0;
        w_edges   = 0;
        @(posedge clk_65m_adc);
        t0 = $time;
        fork
            begin
                repeat (64) begin
                    @(posedge clk_520m_ddr);
                    ddr_edges++;
                end
            end
            begin
                repeat (8) begin
                    @(posedge clk_65m_adc);
                    w_edges++;
                end
            end
        join
        t1 = $time;
        check_cond($sformatf("PLL mode /2 -> /8 ratio: 64 DDR edges = 8 word edges (got %0d/%0d)",
                   ddr_edges, w_edges), (ddr_edges == 64) && (w_edges == 8));
        // 8 * 16 * 962 ps = 123,136 ps
        check_cond($sformatf("PLL mode word period ~15.39 ns (8 words = %0t)", t1 - t0),
                   ((t1 - t0) > 120000) && ((t1 - t0) < 126000));

        // ---------------------------------------------------------------------
        // Test 2: PLL Bypass Mode (ext_clk replaces pll_clk_1g04)
        // ---------------------------------------------------------------------
        pll_bypass = 1'b1;
        reset_dut();
        @(posedge clk_65m_adc);
        t0 = $time;
        @(posedge clk_65m_adc);
        t1 = $time;
        // 16 * 1250 ps = 20,000 ps
        check_cond($sformatf("PLL bypass tracks ext_clk (word period = %0t, exp ~20000ps)", t1 - t0),
                   ((t1 - t0) > 19500) && ((t1 - t0) < 20500));

        // ---------------------------------------------------------------------
        // Test 3: SDR 16:1 Mode (MSB-first & LSB-first)
        // ---------------------------------------------------------------------
        pll_bypass  = 1'b0;
        ddr_mode    = 1'b0;
        lsb_first   = 1'b0;
        test_pat_en = 1'b0;
        reset_dut();
        capture_sdr_word(0, 1'b0, rx);
        check_eq16("SDR MSB-first ch0", rx, 16'h1234);
        capture_sdr_word(1, 1'b0, rx);
        check_eq16("SDR MSB-first ch1", rx, 16'hDEAD);

        lsb_first = 1'b1;
        reset_dut();
        capture_sdr_word(2, 1'b1, rx);
        check_eq16("SDR LSB-first ch2", rx, 16'h5AA5);

        // ---------------------------------------------------------------------
        // Test 4: DDR 16:1 Mode (520 MHz both edges, MSB-first & LSB-first)
        // ---------------------------------------------------------------------
        ddr_mode  = 1'b1;
        lsb_first = 1'b0;
        reset_dut();
        capture_ddr_word(0, 1'b0, rx);
        check_eq16("DDR MSB-first ch0", rx, 16'h1234);
        capture_ddr_word(1, 1'b0, rx);
        check_eq16("DDR MSB-first ch1", rx, 16'hDEAD);

        lsb_first = 1'b1;
        reset_dut();
        capture_ddr_word(3, 1'b1, rx);
        check_eq16("DDR LSB-first ch3", rx, 16'hF00D);

        // ---------------------------------------------------------------------
        // Test 5: Training Test Pattern (16'hA5C3)
        // ---------------------------------------------------------------------
        test_pat_en = 1'b1;
        lsb_first   = 1'b0;
        reset_dut();
        capture_ddr_word(0, 1'b0, rx);
        check_eq16("DDR Training Pattern ch0", rx, 16'hA5C3);

        if (fail_cnt == 0) $display("TEST_PASSED");
        else               $display("TEST_FAILED (%0d failures)", fail_cnt);
        $finish;
    end

endmodule : lvds_ser_clk_tb
