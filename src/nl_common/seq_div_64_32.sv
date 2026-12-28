//==============================================================================
// Module: seq_div_64_32
// Description: Synthesizable 64-bit signed dividend / 32-bit signed divisor
//              sequential radix-2 shift-subtract divider (no '/' operator).
//              Produces a 32-bit signed quotient in 32 clock cycles with
//              overflow saturation and round-toward-zero semantics.
//==============================================================================
module seq_div_64_32 (
    output logic signed [31:0] quotient,   // Saturated 32-bit signed quotient
    output logic               div_zero,   // High if divisor was 0 on start
    output logic               busy,       // High while dividing
    output logic               done,       // 1-cycle strobe when result is ready
    input  logic               start,      // 1-cycle start pulse (ignored if busy)
    input  logic signed [63:0] dividend,   // 64-bit signed dividend
    input  logic signed [31:0] divisor,    // 32-bit signed divisor
    input  logic               clk,
    input  logic               reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic [63:0] rem_hi_reg;  // Working remainder (upper 33 bits used)
    logic [63:0] divd_shift;  // Remaining dividend bits shifted MSB-first
    logic [31:0] divs_abs;    // Positive 32-bit divisor magnitude
    logic [63:0] q_acc;       // Accumulated 64-bit quotient magnitude
    logic        neg_result;  // Sign of final quotient
    logic [6:0]  bit_cnt;     // 64..0 iteration counter (exact full-range)

    // Combinational next-step trial subtract
    logic [64:0] trial_rem;
    logic [64:0] divs_ext;
    logic        trial_ge;
    logic [63:0] q_next;
    logic [63:0] rem_next;

    always_comb begin
        trial_rem = {rem_hi_reg, divd_shift[63]};
        divs_ext  = {33'd0, divs_abs};
        trial_ge  = (trial_rem >= divs_ext);
        rem_next  = trial_ge ? (trial_rem[63:0] - divs_ext[63:0]) : trial_rem[63:0];
        q_next    = {q_acc[62:0], trial_ge};
    end

    always_ff @(posedge clk or negedge reset_n) begin : div_seq
        if (!reset_n) begin
            quotient   <= 32'sd0;
            div_zero   <= 1'b0;
            busy       <= 1'b0;
            done       <= 1'b0;
            rem_hi_reg <= 64'd0;
            divd_shift <= 64'd0;
            divs_abs   <= 32'd0;
            q_acc      <= 64'd0;
            neg_result <= 1'b0;
            bit_cnt    <= 7'd0;
        end else begin
            done <= 1'b0;

            if (start && !busy) begin
                if (divisor == 32'sd0) begin
                    quotient <= 32'sd0;
                    div_zero <= 1'b1;
                    done     <= 1'b1;
                    busy     <= 1'b0;
                end else begin
                    div_zero   <= 1'b0;
                    neg_result <= dividend[63] ^ divisor[31];
                    divd_shift <= dividend[63] ? (~dividend + 64'd1) : dividend;
                    divs_abs   <= divisor[31]  ? (~divisor  + 32'd1) : divisor;
                    rem_hi_reg <= 64'd0;
                    q_acc      <= 64'd0;
                    bit_cnt    <= 7'd64;
                    busy       <= 1'b1;
                end
            end else if (busy) begin
                rem_hi_reg <= rem_next;
                divd_shift <= {divd_shift[62:0], 1'b0};
                q_acc      <= q_next;

                if (bit_cnt == 7'd1) begin
                    // Saturate to 32-bit signed range [-2^31, +2^31 - 1]
                    if (neg_result) begin
                        if (q_next > 64'h0000_0000_8000_0000) begin
                            quotient <= 32'sh8000_0000;
                        end else begin
                            quotient <= -signed'(q_next[31:0]);
                        end
                    end else begin
                        if (q_next > 64'h0000_0000_7FFF_FFFF) begin
                            quotient <= 32'sh7FFF_FFFF;
                        end else begin
                            quotient <= signed'(q_next[31:0]);
                        end
                    end
                    busy    <= 1'b0;
                    done    <= 1'b1;
                    bit_cnt <= 7'd0;
                end else begin
                    bit_cnt <= bit_cnt - 7'd1;
                end
            end
        end
    end : div_seq

    //--------------------------------------------------------------------------
    // Verification Assertions (ignored by synthesis)
    //--------------------------------------------------------------------------
`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n) begin
            assert (!(start && !busy && (divisor == 32'sd0)))
                else $error("seq_div_64_32: divide-by-zero requested (dividend=%0d)", dividend);
            assert (bit_cnt <= 7'd64)
                else $error("seq_div_64_32: bit_cnt out of bounds (%0d)", bit_cnt);
            if (done) begin
                assert (!busy)
                    else $error("seq_div_64_32: busy must be low when done pulses");
            end
        end
    end
`endif

endmodule : seq_div_64_32
