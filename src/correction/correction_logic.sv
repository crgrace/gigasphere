//==============================================================================
// Module: correction_logic
// Description: Digital pipeline of correction cells summing calibrated stage
//              weights across all ADC stages, followed by overflow monitoring
//              and optional offset-binary output formatting.
//==============================================================================
module correction_logic #(
    parameter int NUM_STAGES   = 15,
    parameter int DATA_WIDTH   = 16,
    parameter bit HAS_FLASH_2B = 1'b0
) (
    output logic [DATA_WIDTH-1:0] calibrated_adc_out,        // Corrected ADC output
    output logic                  overflow_flag,             // Overflow/underflow clamp active
    input  var logic [DATA_WIDTH-1:0] w0 [0:NUM_STAGES-1],   // Stage weights (00)
    input  var logic [DATA_WIDTH-1:0] w2 [0:NUM_STAGES-1],   // Stage weights (10)
    input  logic [0:NUM_STAGES-1] msb,                       // Stage decision MSBs
    input  logic [0:NUM_STAGES-1] lsb,                       // Stage decision LSBs
    input  logic                  output_format,             // 0: 2's comp, 1: offset binary
    input  logic                  busy,                      // High during calibration
    input  logic                  enable_overflow_mon,       // Enable overflow/underflow pin
    input  logic                  clk1,                      // Phase 1 ADC clock
    input  logic                  clk2,                      // Phase 2 ADC clock
    input  logic                  reset_n                    // Asynchronous active-low reset
);

    localparam int OV_DELAY = (NUM_STAGES + 1) / 2;
    localparam logic [DATA_WIDTH-1:0] HIGH_PIN = {1'b0, {(DATA_WIDTH - 1){1'b1}}};
    localparam logic [DATA_WIDTH-1:0] LOW_PIN  = {1'b1, {(DATA_WIDTH - 1){1'b0}}};

    logic [DATA_WIDTH-1:0] sum_in [0:NUM_STAGES];
    logic [DATA_WIDTH-1:0] processed_adc_out;

    always_comb begin
        sum_in[0]          = '0;
        calibrated_adc_out = output_format
                             ? {~processed_adc_out[DATA_WIDTH-1], processed_adc_out[DATA_WIDTH-2:0]}
                             : processed_adc_out;
    end

    genvar i;
    generate
        for (i = 0; i < NUM_STAGES; i++) begin : gen_corr
            correction_cell #(
                .DATA_WIDTH  (DATA_WIDTH),
                .IS_FLASH_2B (HAS_FLASH_2B && (i == NUM_STAGES - 1))
            ) u_correction_cell (
                .sum_out (sum_in[i+1]),
                .sum_in  (sum_in[i]),
                .msb     (msb[i]),
                .lsb     (lsb[i]),
                .w0      (w0[i]),
                .w2      (w2[i]),
                .clk     ((i % 2 == 0) ? clk2 : clk1),
                .reset_n (reset_n)
            );
        end
    endgenerate

    overflow_monitor #(
        .DATA_WIDTH  (DATA_WIDTH),
        .DELAY_DEPTH (OV_DELAY)
    ) u_overflow_monitor (
        .processed_adc_out    (processed_adc_out),
        .overflow_flag        (overflow_flag),
        .correction_logic_out (sum_in[NUM_STAGES]),
        .high_pin             (HIGH_PIN),
        .low_pin              (LOW_PIN),
        .msb_first_stage      (msb[0]),
        .lsb_first_stage      (lsb[0]),
        .enable_overflow_mon  (enable_overflow_mon),
        .busy                 (busy),
        .clk2                 (clk2),
        .reset_n              (reset_n)
    );

endmodule : correction_logic
