//==============================================================================
// Module: correction_cell
// Description: Single-stage pipelined ADC digital correction cell.
//              Accumulates stage weight w0 (decision 00), 0 (decision 01/11),
//              or w2 (decision 10) synchronously on the stage clock.
//==============================================================================
module correction_cell #(
    parameter int DATA_WIDTH = 16
) (
    output logic [DATA_WIDTH-1:0] sum_out, // Registered running sum output
    input  logic [DATA_WIDTH-1:0] sum_in,  // Running sum input from prior stage
    input  logic                  msb,     // Stage decision MSB
    input  logic                  lsb,     // Stage decision LSB
    input  logic [DATA_WIDTH-1:0] w0,      // Weight for decision 2'b00
    input  logic [DATA_WIDTH-1:0] w2,      // Weight for decision 2'b10
    input  logic                  clk,     // Stage clock (alternating clk1/clk2)
    input  logic                  reset_n  // Asynchronous active-low reset
);

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sum_out <= '0;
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
