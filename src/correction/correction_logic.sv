//==============================================================================
// Module: correction_logic
// Description: Digital pipeline of correction cells summing calibrated stage
//              weights across all ADC stages, followed by overflow monitoring
//              and optional offset-binary output formatting.
//==============================================================================
module correction_logic #(
    parameter int NUM_STAGES = 15,
    parameter int DATA_WIDTH = 16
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
    input  logic                  reset_n,                   // Asynchronous active-low reset
    // Optional 180 nm audit extensions
    input  logic [DATA_WIDTH-1:0] adc_offset,
    input  logic                  offset_corr_en,
    input  logic                  last_stage_2bit_en,
    input  logic                  nl_corr_en,
    input  logic [3:0]            nl_stage_en,
    input  logic [47:0]           nl_c3_pk,
    input  logic [47:0]           nl_c5_pk,
    input  logic [47:0]           nl_c7_pk
);

    localparam int OV_DELAY = (NUM_STAGES + 1) / 2;
    localparam logic [DATA_WIDTH-1:0] HIGH_PIN = {1'b0, {(DATA_WIDTH - 1){1'b1}}};
    localparam logic [DATA_WIDTH-1:0] LOW_PIN  = {1'b1, {(DATA_WIDTH - 1){1'b0}}};

    logic [DATA_WIDTH-1:0] sum_in [0:NUM_STAGES];
    logic [DATA_WIDTH-1:0] sum_last_1p5b;
    logic [DATA_WIDTH-1:0] sum_last_2b;
    logic [DATA_WIDTH-1:0] sum_after_last;
    logic [DATA_WIDTH-1:0] sum_after_nl;
    logic [DATA_WIDTH-1:0] processed_adc_out;

    always_comb begin
        // Subtract calibrated adc_offset only outside calibration (audit fix)
        sum_in[0] = (offset_corr_en && !busy) ? (-adc_offset) : '0;
        calibrated_adc_out = output_format
                             ? {~processed_adc_out[DATA_WIDTH-1], processed_adc_out[DATA_WIDTH-2:0]}
                             : processed_adc_out;
    end

    genvar i;
    generate
        for (i = 0; i < NUM_STAGES - 1; i++) begin : gen_corr
            correction_cell #(
                .DATA_WIDTH (DATA_WIDTH)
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

        // Final stage: 1.5b standard cell + optional 2-bit flash cell (stage_last)
        correction_cell #(
            .DATA_WIDTH    (DATA_WIDTH),
            .IS_2BIT_FLASH (1'b0)
        ) u_correction_cell_last_1p5b (
            .sum_out (sum_last_1p5b),
            .sum_in  (sum_in[NUM_STAGES-1]),
            .msb     (msb[NUM_STAGES-1]),
            .lsb     (lsb[NUM_STAGES-1]),
            .w0      (w0[NUM_STAGES-1]),
            .w2      (w2[NUM_STAGES-1]),
            .clk     (((NUM_STAGES - 1) % 2 == 0) ? clk2 : clk1),
            .reset_n (reset_n)
        );

        correction_cell #(
            .DATA_WIDTH    (DATA_WIDTH),
            .IS_2BIT_FLASH (1'b1)
        ) u_correction_cell_last_2b (
            .sum_out (sum_last_2b),
            .sum_in  (sum_in[NUM_STAGES-1]),
            .msb     (msb[NUM_STAGES-1]),
            .lsb     (lsb[NUM_STAGES-1]),
            .w0      (w0[NUM_STAGES-1]),
            .w2      (w2[NUM_STAGES-1]),
            .clk     (((NUM_STAGES - 1) % 2 == 0) ? clk2 : clk1),
            .reset_n (reset_n)
        );
    endgenerate

    assign sum_after_last = last_stage_2bit_en ? sum_last_2b : sum_last_1p5b;
    assign sum_in[NUM_STAGES] = sum_after_last;

    nl_poly_corrector #(
        .NUM_STAGES (NUM_STAGES),
        .DATA_WIDTH (DATA_WIDTH),
        .NL_STAGES  (4)
    ) u_nl_poly_corrector (
        .sum_corr    (sum_after_nl),
        .sum_lin     (sum_after_last),
        .w0          (w0),
        .w2          (w2),
        .msb         (msb),
        .lsb         (lsb),
        .nl_corr_en  (nl_corr_en),
        .nl_stage_en (nl_stage_en),
        .nl_c3_pk    (nl_c3_pk),
        .nl_c5_pk    (nl_c5_pk),
        .nl_c7_pk    (nl_c7_pk),
        .clk1        (clk1),
        .clk2        (clk2),
        .reset_n     (reset_n)
    );

    overflow_monitor #(
        .DATA_WIDTH  (DATA_WIDTH),
        .DELAY_DEPTH (OV_DELAY)
    ) u_overflow_monitor (
        .processed_adc_out    (processed_adc_out),
        .overflow_flag        (overflow_flag),
        .correction_logic_out (sum_after_nl),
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
