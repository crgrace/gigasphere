//==============================================================================
// Module: overflow_monitor
// Description: Monitors first-stage ADC decision (delayed to align with
//              correction logic output) and pins output to high_pin or low_pin
//              on overflow/underflow. Bypassed when disabled or calibrating.
//==============================================================================
module overflow_monitor #(
    parameter int DATA_WIDTH  = 16,
    parameter int DELAY_DEPTH = 8
) (
    output logic [DATA_WIDTH-1:0] processed_adc_out,    // Saturated/passed output
    output logic                  overflow_flag,        // Asserted when output is clamped
    input  logic [DATA_WIDTH-1:0] correction_logic_out, // Correction logic output
    input  logic [DATA_WIDTH-1:0] high_pin,             // Overflow clamp value
    input  logic [DATA_WIDTH-1:0] low_pin,              // Underflow clamp value
    input  logic                  msb_first_stage,      // Stage 0 MSB decision
    input  logic                  lsb_first_stage,      // Stage 0 LSB decision
    input  logic                  enable_overflow_mon,  // Active-high enable
    input  logic                  busy,                 // Calibration busy bypass
    input  logic                  clk2,                 // Phase 2 ADC clock
    input  logic                  reset_n               // Asynchronous active-low reset
);

    logic [DELAY_DEPTH-1:0] msb_delay;
    logic [DELAY_DEPTH-1:0] lsb_delay;

    always_ff @(posedge clk2 or negedge reset_n) begin : decision_delay
        if (!reset_n) begin
            msb_delay <= '0;
            lsb_delay <= '0;
        end else begin
            msb_delay <= {msb_delay[DELAY_DEPTH-2:0], msb_first_stage};
            lsb_delay <= {lsb_delay[DELAY_DEPTH-2:0], lsb_first_stage};
        end
    end : decision_delay

    always_comb begin : output_mux
        overflow_flag = 1'b0;
        if (!enable_overflow_mon || busy) begin
            processed_adc_out = correction_logic_out;
        end else begin
            unique case ({msb_delay[DELAY_DEPTH-1], lsb_delay[DELAY_DEPTH-1]})
                2'b00: begin
                    if (correction_logic_out[DATA_WIDTH-1] == 1'b0) begin
                        processed_adc_out = low_pin;
                        overflow_flag     = 1'b1;
                    end else begin
                        processed_adc_out = correction_logic_out;
                    end
                end
                2'b10: begin
                    if (correction_logic_out[DATA_WIDTH-1] == 1'b1) begin
                        processed_adc_out = high_pin;
                        overflow_flag     = 1'b1;
                    end else begin
                        processed_adc_out = correction_logic_out;
                    end
                end
                default: begin
                    processed_adc_out = correction_logic_out;
                end
            endcase
        end
    end : output_mux

endmodule : overflow_monitor
