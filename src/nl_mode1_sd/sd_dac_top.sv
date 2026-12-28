//==============================================================================
// Module: sd_dac_top
// Description: Self-contained 18-bit 1-bit Sigma-Delta Calibration DAC digital
//              subsystem combining:
//                - Static bench / SPI code override mux (ext_code_en / ext_code_in)
//                - Programmable 1st/2nd-order CIFB modulator (sd_dac_modulator)
//                - Retimed break-before-make differential switch driver (sd_dac_driver)
//
//              Isolated in src/nl_mode1_sd/ so the entire Mode 1 Sigma-Delta
//              DAC can be instantiated standalone or cleanly excluded from builds.
//==============================================================================
module sd_dac_top #(
    parameter int IN_WIDTH = 18
) (
    // Primary 1-bit stream & analog switch bridge controls (1.8 V domain)
    output logic                       sd_dac_bit,     // Modulator 1-bit stream
    output logic                       sd_bit_retimed, // Driver-retimed 1-bit stream
    output logic                       sw_refp_p,      // Filter P -> VREFP (2.55 V)
    output logic                       sw_refn_p,      // Filter P -> VREFN (0.75 V)
    output logic                       sw_refp_n,      // Filter N -> VREFP (2.55 V)
    output logic                       sw_refn_n,      // Filter N -> VREFN (0.75 V)
    output logic                       sw_rz_cm,       // Clamp P & N -> VCMO (1.65 V)
    output logic                       sw_mcal_en,     // Enable Stage-1 MCAL_1p/n mux
    output logic                       ovf_warn,       // Modulator integrator excursion flag
    // Functional inputs
    input  logic                       en,             // Enable DAC & switch bridge
    input  logic signed [IN_WIDTH-1:0] code_in,        // Target DC code from Legendre FSM
    // Mode & dither configuration
    input  logic                       order_sel,      // 0: 1st-order, 1: 2nd-order CIFB
    input  logic                       dither_en,      // 1: enable TPDF quantizer dither
    input  logic        [1:0]          dither_bits,    // 0..3 -> 1..4-bit TPDF width
    input  logic                       rz_en,          // 0: NRZ, 1: Return-to-Zero
    input  logic                       deadtime_en,    // 1: 1-cycle BBM deadtime (NRZ)
    // Bench / SPI static override mux
    input  logic                       ext_code_en,    // 1: drive ext_code_in instead of code_in
    input  logic signed [IN_WIDTH-1:0] ext_code_in,    // Static override code
    // Clock & reset
    input  logic                       clk,
    input  logic                       reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic signed [IN_WIDTH-1:0] code_mux;
    logic                       mod_clk_en;

    assign code_mux = ext_code_en ? ext_code_in : code_in;

    sd_dac_modulator #(
        .IN_WIDTH (IN_WIDTH)
    ) u_mod (
        .sd_bit_out  (sd_dac_bit),
        .ovf_warn    (ovf_warn),
        .en          (en),
        .clk_en      (mod_clk_en),
        .code_in     (code_mux),
        .order_sel   (order_sel),
        .dither_en   (dither_en),
        .dither_bits (dither_bits),
        .clk         (clk),
        .reset_n     (reset_n)
    );

    sd_dac_driver u_drv (
        .sd_bit_retimed (sd_bit_retimed),
        .mod_clk_en     (mod_clk_en),
        .sw_refp_p      (sw_refp_p),
        .sw_refn_p      (sw_refn_p),
        .sw_refp_n      (sw_refp_n),
        .sw_refn_n      (sw_refn_n),
        .sw_rz_cm       (sw_rz_cm),
        .sw_mcal_en     (sw_mcal_en),
        .sd_bit_in      (sd_dac_bit),
        .en             (en),
        .rz_en          (rz_en),
        .deadtime_en    (deadtime_en),
        .clk            (clk),
        .reset_n        (reset_n)
    );

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin : top_assert
        if (reset_n && en) begin
            assert (!$isunknown(code_mux))
                else $error("sd_dac_top: X/Z detected on code_mux");
        end
    end : top_assert
`endif

endmodule : sd_dac_top
