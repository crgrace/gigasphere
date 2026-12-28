//==============================================================================
// Module: correction_cell
// Description: Single-stage pipelined ADC digital correction cell.
//              Accumulates stage weight w0 (decision 00), 0 (decision 01/11),
//              or w2 (decision 10) synchronously on the stage clock.
//==============================================================================
module correction_cell #(
    parameter int DATA_WIDTH    = 16,
    parameter bit IS_2BIT_FLASH = 1'b0
) (
    output logic [DATA_WIDTH-1:0] sum_out, // Registered running sum output
    input  logic [DATA_WIDTH-1:0] sum_in,  // Running sum input from prior stage
    input  logic                  msb,     // Stage decision MSB
    input  logic                  lsb,     // Stage decision LSB
    input  logic [DATA_WIDTH-1:0] w0,      // Weight for decision 2'b00 (negative)
    input  logic [DATA_WIDTH-1:0] w2,      // Weight for decision 2'b10 (positive)
    input  logic                  clk,     // Stage clock (alternating clk1/clk2)
    input  logic                  reset_n  // Asynchronous active-low reset
);

    logic signed [DATA_WIDTH-1:0] half_w0;
    logic signed [DATA_WIDTH-1:0] half_w2;

    assign half_w0 = signed'(w0) >>> 1;
    assign half_w2 = signed'(w2) >>> 1;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sum_out <= '0;
        end else if (IS_2BIT_FLASH) begin
            // 180 nm stage_last 2-bit flash encoding: {-1.5, -0.5, +0.5, +1.5} * w2
            unique case ({msb, lsb})
                2'b00:   sum_out <= sum_in + w0 + half_w0;
                2'b01:   sum_out <= sum_in + half_w0;
                2'b10:   sum_out <= sum_in + half_w2;
                2'b11:   sum_out <= sum_in + w2 + half_w2;
                default: sum_out <= sum_in;
            endcase
        end else begin
            unique case ({msb, lsb})
                2'b00:   sum_out <= sum_in + w0;
                2'b01:   sum_out <= sum_in;
                2'b10:   sum_out <= sum_in + w2;
                default: sum_out <= sum_in;
            endcase
        end
    end

endmodule : correction_cell
