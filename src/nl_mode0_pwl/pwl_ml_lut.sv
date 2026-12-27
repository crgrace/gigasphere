//==============================================================================
// Module: pwl_ml_lut
// Description: Synthesizable 16-entry Piecewise-Linear (PWL) ML lookup table
//              mapping normalized 2-swing compression observable rho (Q0.16)
//              to odd-order polynomial coefficients (c3, c5, c7) in sQ1.14.
//              Uses sequential shift-subtract division (seq_div_64_32) for
//              interpolation fraction — zero '/' operators, 100% synthesizable.
//==============================================================================
module pwl_ml_lut (
    output logic               busy,
    output logic               done,
    output logic signed [15:0] c3_out,       // Interpolated c3 (sQ1.14)
    output logic signed [15:0] c5_out,       // Interpolated c5 (sQ1.14)
    output logic signed [15:0] c7_out,       // Interpolated c7 (sQ1.14)
    output logic               sat_warn,     // High if rho clamped above knot[15]
    input  logic               start,
    input  logic        [15:0] rho_in,       // Observed compression rho (Q0.16)
    input  logic        [15:0] rho_clamp_hi, // Safety upper clamp on rho
    // Optional SPI write port for re-training LUT post-silicon
    input  logic               lut_wr_en,
    input  logic        [3:0]  lut_wr_idx,
    input  logic        [15:0] lut_wr_rho,
    input  logic signed [15:0] lut_wr_c3,
    input  logic signed [15:0] lut_wr_c5,
    input  logic signed [15:0] lut_wr_c7,
    input  logic               clk,
    input  logic               reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    logic        [15:0] rho_knot [0:15];
    logic signed [15:0] c3_knot  [0:15];
    logic signed [15:0] c5_knot  [0:15];
    logic signed [15:0] c7_knot  [0:15];

    typedef enum logic [2:0] {
        ST_IDLE      = 3'd0,
        ST_SEARCH    = 3'd1,
        ST_DIV_START = 3'd2,
        ST_DIV_WAIT  = 3'd3,
        ST_INTERP    = 3'd4,
        ST_DONE      = 3'd5
    } state_t;

    state_t state;
    logic [15:0] rho_clamped;
    logic [3:0]  seg_idx;
    logic [15:0] t_q15;

    logic               div_start;
    logic signed [63:0] div_dividend;
    logic signed [31:0] div_divisor;
    logic signed [31:0] div_quotient;
    logic               div_zero;
    logic               div_busy;
    logic               div_done;

    seq_div_64_32 u_div (
        .quotient (div_quotient),
        .div_zero (div_zero),
        .busy     (div_busy),
        .done     (div_done),
        .start    (div_start),
        .dividend (div_dividend),
        .divisor  (div_divisor),
        .clk      (clk),
        .reset_n  (reset_n)
    );

    always_comb begin
        div_start    = (state == ST_DIV_START);
        div_dividend = 64'(rho_clamped - rho_knot[seg_idx]) <<< 15;
        div_divisor  = $signed({16'd0, (rho_knot[seg_idx + 4'd1] - rho_knot[seg_idx])});
        if (div_divisor <= 32'sd0) begin
            div_divisor = 32'sd1;
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin : pwl_seq
        if (!reset_n) begin
            state    <= ST_IDLE;
            busy     <= 1'b0;
            done     <= 1'b0;
            sat_warn <= 1'b0;
            c3_out   <= 16'sd0;
            c5_out   <= 16'sd0;
            c7_out   <= 16'sd0;
            rho_clamped <= 16'd0;
            seg_idx  <= 4'd0;
            t_q15    <= 16'd0;

            // Default SPICE-like monotonic knots for quadratic telescopic OTA compression
            // (rho = 0..0.030 in Q0.16 = 0..1966; c3 scales linearly, c5/c7 capture higher-order tail)
            for (int k = 0; k < 16; k++) begin
                rho_knot[k] <= 16'(k * 128);
                c3_knot[k]  <= 16'sd0 + 16'(k * 16);
                c5_knot[k]  <= 16'sd0 + 16'(k * 3);
                c7_knot[k]  <= 16'sd0;
            end
        end else begin
            done <= 1'b0;

            if (lut_wr_en && !busy) begin
                rho_knot[lut_wr_idx] <= lut_wr_rho;
                c3_knot[lut_wr_idx]  <= lut_wr_c3;
                c5_knot[lut_wr_idx]  <= lut_wr_c5;
                c7_knot[lut_wr_idx]  <= lut_wr_c7;
            end

            unique case (state)
                ST_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy <= 1'b1;
                        if ((rho_clamp_hi != 16'd0) && (rho_in > rho_clamp_hi)) begin
                            rho_clamped <= rho_clamp_hi;
                            sat_warn    <= 1'b1;
                        end else if (rho_in > rho_knot[15]) begin
                            rho_clamped <= rho_knot[15];
                            sat_warn    <= 1'b1;
                        end else begin
                            rho_clamped <= rho_in;
                            sat_warn    <= 1'b0;
                        end
                        seg_idx <= 4'd0;
                        state   <= ST_SEARCH;
                    end
                end

                ST_SEARCH: begin
                    if ((seg_idx == 4'd14) || (rho_clamped <= rho_knot[seg_idx + 4'd1])) begin
                        state <= ST_DIV_START;
                    end else begin
                        seg_idx <= seg_idx + 4'd1;
                    end
                end

                ST_DIV_START: state <= ST_DIV_WAIT;
                ST_DIV_WAIT: begin
                    if (div_done) begin
                        if (div_quotient < 32'sd0)        t_q15 <= 16'd0;
                        else if (div_quotient > 32'd32767) t_q15 <= 16'd32767;
                        else                              t_q15 <= div_quotient[15:0];
                        state <= ST_INTERP;
                    end
                end

                ST_INTERP: begin
                    logic signed [31:0] dc3, dc5, dc7;
                    dc3 = $signed({{16{c3_knot[seg_idx + 4'd1][15]}}, c3_knot[seg_idx + 4'd1]})
                        - $signed({{16{c3_knot[seg_idx][15]}}, c3_knot[seg_idx]});
                    dc5 = $signed({{16{c5_knot[seg_idx + 4'd1][15]}}, c5_knot[seg_idx + 4'd1]})
                        - $signed({{16{c5_knot[seg_idx][15]}}, c5_knot[seg_idx]});
                    dc7 = $signed({{16{c7_knot[seg_idx + 4'd1][15]}}, c7_knot[seg_idx + 4'd1]})
                        - $signed({{16{c7_knot[seg_idx][15]}}, c7_knot[seg_idx]});

                    c3_out <= c3_knot[seg_idx] + 16'((dc3 * $signed({16'd0, t_q15})) >>> 15);
                    c5_out <= c5_knot[seg_idx] + 16'((dc5 * $signed({16'd0, t_q15})) >>> 15);
                    c7_out <= c7_knot[seg_idx] + 16'((dc7 * $signed({16'd0, t_q15})) >>> 15);
                    state  <= ST_DONE;
                end

                ST_DONE: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end : pwl_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n && start) begin
            for (int k = 0; k < 15; k++) begin
                assert (rho_knot[k+1] >= rho_knot[k])
                    else $error("pwl_ml_lut: rho_knot is not monotonic at k=%0d", k);
            end
        end
    end
`endif

endmodule : pwl_ml_lut
