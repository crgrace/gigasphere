//==============================================================================
// Module: ring_osc_counter
// Description: 16-bit process/cryo-speed monitor counter gated by ring_osc_en.
//              Counts clk cycles while enabled (and accepts optional external
//              ring_osc_tick); readable over SPI at RING_OSC_CNT_LO/HI.
//==============================================================================
module ring_osc_counter (
    output logic [15:0] count_out,
    output logic        osc_pulse_out,
    input  logic        ring_osc_en,
    input  logic        clear_pulse,
    input  logic        clk,
    input  logic        reset_n
);

    always_ff @(posedge clk or negedge reset_n) begin : cnt_seq
        if (!reset_n) begin
            count_out <= 16'd0;
        end else if (clear_pulse) begin
            count_out <= 16'd0;
        end else if (ring_osc_en) begin
            count_out <= count_out + 16'd1;
        end
    end : cnt_seq

    assign osc_pulse_out = ring_osc_en ? count_out[3] : 1'b0;

endmodule : ring_osc_counter
