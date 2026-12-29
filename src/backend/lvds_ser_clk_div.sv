//==============================================================================
// Module: lvds_ser_clk_div
// Description: Combined Option A + B clock divider & selector for GigaSphere
//              16:1 LVDS serializer backend.
//
//   Clock Tree:
//     fast_clk_mux = pll_bypass ? ext_clk : pll_clk_1g04
//     fast_clk_mux (1.04 GHz in PLL mode, or 520 MHz/1.04 GHz in bypass)
//       ├──> clk_sdr (1.04 GHz, direct for SDR 16:1 mode)
//       └──> /2  --> clk_ddr (520 MHz, 50% duty, for DDR 16:1 mode & DCLK)
//                      └──> /8  --> clk_word (65 MHz, 50% duty, ADC word rate)
//
//   Notes:
//     - In DDR mode (ddr_mode = 1): uses clk_ddr (both edges = 16 bits / word)
//     - In SDR mode (ddr_mode = 0): uses fast_clk_mux (rising edges = 16 bits / word)
//     - In PLL bypass mode (pll_bypass = 1): ext_clk drives the divider chain
//       directly so an external 520 MHz or 1.04 GHz clock needs no on-chip PLL.
//     - In external 65 MHz direct mode (ext_65m_direct = 1): clk_word = ext_clk.
//==============================================================================
module lvds_ser_clk_div (
    output logic       clk_sdr,       // 1.04 GHz (fast selected clock)
    output logic       clk_ddr,       // 520 MHz (divide-by-2)
    output logic       clk_word,      // 65 MHz (divide-by-16 total = /2 then /8)
    output logic       dclk_out,      // Forwarded source-synchronous LVDS DCLK
    output logic [3:0] bit_phase_cnt, // 0..15 counter within 65 MHz word (SDR)
    output logic [2:0] ddr_phase_cnt, // 0..7 counter within 65 MHz word (DDR)
    input  logic       pll_clk_1g04,  // On-chip PLL 1.04 GHz output
    input  logic       ext_clk,       // External clock input (65 MHz / 520 MHz / 1.04 GHz)
    input  logic       pll_bypass,    // 1: bypass PLL, use ext_clk
    input  logic       ddr_mode,      // 1: DDR (520 MHz both edges), 0: SDR (1.04 GHz rising)
    input  logic       dclk_en,       // 1: enable forwarded DCLK output
    input  logic       reset_n        // Asynchronous active-low reset
);

    logic fast_clk;
    logic [3:0] div_cnt;

    // 2:1 clock select mux (in silicon, map to glitch-free/balanced clock mux cell)
    assign fast_clk = pll_bypass ? ext_clk : pll_clk_1g04;
    assign clk_sdr  = fast_clk;

    // Synchronous ripple-free 4-bit binary divider on fast_clk:
    //   div_cnt[0]   = /2  -> 520 MHz (clk_ddr, exact 50% duty cycle)
    //   div_cnt[3:1] = /8  -> div_cnt[3] = /16 total = 65 MHz (clk_word, exact 50% duty)
    always_ff @(posedge fast_clk or negedge reset_n) begin : div_seq
        if (!reset_n) begin
            div_cnt <= 4'd0;
        end else begin
            div_cnt <= div_cnt + 4'd1;
        end
    end : div_seq

    assign clk_ddr       = div_cnt[0];
    assign clk_word      = div_cnt[3];
    assign bit_phase_cnt = div_cnt;
    assign ddr_phase_cnt = div_cnt[3:1];

    // Forwarded source-synchronous DCLK:
    //   DDR mode: 520 MHz (clk_ddr) so FPGA samples on both edges
    //   SDR mode: 1.04 GHz (clk_sdr) so FPGA samples on rising edge
    assign dclk_out = dclk_en ? (ddr_mode ? clk_ddr : clk_sdr) : 1'b0;

endmodule : lvds_ser_clk_div
