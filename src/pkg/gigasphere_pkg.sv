//==============================================================================
// Package: gigasphere_pkg
// Description: Shared architectural parameters and types for GigaSphere ADC
//              calibration, correction, and configuration RTL & testbenches.
//==============================================================================
package gigasphere_pkg;

    //--------------------------------------------------------------------------
    // Pipeline ADC Architecture Parameters
    //--------------------------------------------------------------------------
    parameter int NUM_CHANNELS   = 16;  // Number of ADC channels
    parameter int NUM_STAGES     = 18;  // 1.5b/stage pipeline stages
    parameter int NUM_CAL_STAGES = 7;   // Front-end stages with calibration hooks
    parameter int STAGE_BITS     = 2;   // 2-bit decision per 1.5b stage
    parameter int NOMINAL_BITS   = 14;  // Nominal calibrated output resolution
    parameter real NOMINAL_STAGE_GAIN = 1.9; // Nominal 1.5b stage gain (headroom vs clipping)

    //--------------------------------------------------------------------------
    // Calibration & Correction Word Widths (24-bit weights, 40-bit accumulator)
    //--------------------------------------------------------------------------
    parameter int WEIGHT_WIDTH   = 24;  // 1 sign + 1 headroom + 18 stage + 4 frac
    parameter int ACCUM_WIDTH    = 40;  // Accumulator width (DATA_WIDTH + 16)

    //--------------------------------------------------------------------------
    // External Register Address & SPI Frame Widths (16 ch x 18 stages, 3 bytes/wt)
    //   addr[12] == 0: {ch[3:0], wsel, slot[4:0], byte[1:0]}
    //   addr[12] == 1: {config/status/diag[7:0]}
    //   SPI header: {rw, 2'b00, addr[12:0]} (16 bits) + 8-bit data bytes
    //--------------------------------------------------------------------------
    parameter int EXT_ADDR_W     = 13;
    parameter int SPI_HDR_WIDTH  = 16;
    parameter int SPI_DATA_WIDTH = 8;

    //--------------------------------------------------------------------------
    // Common Types
    //--------------------------------------------------------------------------
    typedef logic [STAGE_BITS-1:0]   stage_decision_t;
    typedef logic [NOMINAL_BITS-1:0] adc_code_t;

endpackage : gigasphere_pkg
