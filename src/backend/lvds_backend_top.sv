//==============================================================================
// Module: lvds_backend_top
// Description: Multi-channel GigaSphere LVDS Serializer Backend combining:
//                - 1x lvds_ser_clk_div (PLL 1.04 GHz or bypass ext_clk ->
//                    clk_sdr 1.04 GHz, clk_ddr /2 = 520 MHz, clk_word /8 = 65 MHz)
//                - NUM_CHANNELS x ser16_ddr_sdr (16:1 DDR/SDR serializer lanes)
//                - Optional programmable test pattern injection for link bring-up
//==============================================================================
module lvds_backend_top #(
    parameter int NUM_CHANNELS = gigasphere_pkg::NUM_CHANNELS
) (
    output logic [NUM_CHANNELS-1:0] lvds_dout,
    output logic                    lvds_dclk,
    output logic                    clk_65m_adc,
    output logic                    clk_520m_ddr,
    output logic                    clk_1g04_sdr,
    input  var logic [15:0]         adc_word_in [0:NUM_CHANNELS-1],
    input  logic [15:0]             test_pattern,
    input  logic                    pll_clk_1g04,
    input  logic                    ext_clk,
    input  logic                    pll_bypass,    // 1: bypass PLL, use ext_clk
    input  logic                    ddr_mode,      // 1: DDR (520 MHz), 0: SDR (1.04 GHz)
    input  logic                    lsb_first,     // 0: MSB-first (default), 1: LSB-first
    input  logic                    test_pat_en,   // 1: send test_pattern
    input  logic                    ser_en,        // 1: enable serializer & DCLK
    input  logic                    reset_n
);

    logic [3:0] bit_phase_cnt;
    logic [2:0] ddr_phase_cnt;

    lvds_ser_clk_div u_clk_div (
        .clk_sdr       (clk_1g04_sdr),
        .clk_ddr       (clk_520m_ddr),
        .clk_word      (clk_65m_adc),
        .dclk_out      (lvds_dclk),
        .bit_phase_cnt (bit_phase_cnt),
        .ddr_phase_cnt (ddr_phase_cnt),
        .pll_clk_1g04  (pll_clk_1g04),
        .ext_clk       (ext_clk),
        .pll_bypass    (pll_bypass),
        .ddr_mode      (ddr_mode),
        .dclk_en       (ser_en),
        .reset_n       (reset_n)
    );

    genvar ch;
    generate
        for (ch = 0; ch < NUM_CHANNELS; ch++) begin : gen_ser
            logic [15:0] word_mux;
            assign word_mux = test_pat_en ? test_pattern : adc_word_in[ch];

            ser16_ddr_sdr #(
                .WORD_W (16)
            ) u_ser16 (
                .serial_out    (lvds_dout[ch]),
                .data_in       (word_mux),
                .ddr_mode      (ddr_mode),
                .lsb_first     (lsb_first),
                .en            (ser_en),
                .bit_phase_cnt (bit_phase_cnt),
                .ddr_phase_cnt (ddr_phase_cnt),
                .clk_sdr       (clk_1g04_sdr),
                .clk_ddr       (clk_520m_ddr),
                .reset_n       (reset_n)
            );
        end : gen_ser
    endgenerate

endmodule : lvds_backend_top
