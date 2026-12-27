//==============================================================================
// Module: correction_cell
// Description: Single-stage pipelined ADC digital correction cell.
//              For 1.5b MDAC stages (IS_FLASH_2B == 0): accumulates w0 (00),
//              0 (01/11), or w2 (10).
//              For Stage-18 2b flash (IS_FLASH_2B == 1): maps 4 symmetric
//              mid-riser codes using w_half = w2 >>> 1, w_3half = w2 + w_half:
//                2'b00 -> sum_in - 1.5*w2, 2'b01 -> sum_in - 0.5*w2,
//                2'b10 -> sum_in + 0.5*w2, 2'b11 -> sum_in + 1.5*w2.
//==============================================================================
module correction_cell #(
    parameter int DATA_WIDTH  = 16,
    parameter bit IS_FLASH_2B = 1'b0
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

    logic [DATA_WIDTH-1:0] w_half;
    logic [DATA_WIDTH-1:0] w_3half;

    assign w_half  = $signed(w2) >>> 1;
    assign w_3half = w2 + w_half;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            sum_out <= '0;
        end else if (IS_FLASH_2B) begin
            unique case ({msb, lsb})
                2'b00:   sum_out <= sum_in - w_3half;
                2'b01:   sum_out <= sum_in - w_half;
                2'b10:   sum_out <= sum_in + w_half;
                default: sum_out <= sum_in + w_3half;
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
