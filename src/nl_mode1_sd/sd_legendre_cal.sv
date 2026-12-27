//==============================================================================
// Module: sd_legendre_cal
// Description: Synthesizable Mode 1 foreground calibration solver & FSM:
//                1. Steps an 18-bit Sigma-Delta DAC slowly across [-alpha, +alpha]
//                   (alpha = 0.99), dwelling for RC/thermal settling per step.
//                2. Averages 2^avg_log2 linearly calibrated samples (d_lin) and
//                   accumulates ONLY orthogonal Legendre moments L2, L3, L5
//                   (explicitly setting c0 = 0, c1 = 0 so DAC offset/gain drift
//                   has identically zero projection onto the nonlinear fit).
//                3. Executes 3 sequential 64b/32b divisions via seq_div_64_32.
//                4. Converts (c2, c3, c5) to monomials (g0, g1, g2, g3, g5)
//                   with exact full-scale endpoint anchoring:
//                     g0 = -g2,   g1 = -(g3 + g5)   ==> Delta_LUT(+/-1) = 0
//                5. Evaluates Horner's scheme at all 512 bin centers and writes
//                   9-bit signed sQ2.6 LSB_14 deltas into the active channel LUT.
//==============================================================================
module sd_legendre_cal #(
    parameter int NUM_CHANNELS = 16,
    parameter int DATA_WIDTH   = 24,
    parameter int ADDR_BITS    = 9,
    parameter int DELTA_BITS   = 9
) (
    output logic                         busy,
    output logic                         done,
    output logic                         lut_sat_warn,
    output logic                         sd_en,
    output logic signed [17:0]           sd_code_out,
    // Active channel LUT write port
    output logic        [3:0]            lut_wr_ch,
    output logic                         lut_wr_en,
    output logic        [ADDR_BITS-1:0]  lut_wr_addr,
    output logic signed [DELTA_BITS-1:0] lut_wr_data,
    // Diagnostic coefficients (latest calibrated channel, in sQ15.16 LSB_14)
    output logic signed [31:0]           diag_g0_q16,
    output logic signed [31:0]           diag_g1_q16,
    output logic signed [31:0]           diag_g2_q16,
    output logic signed [31:0]           diag_g3_q16,
    output logic signed [31:0]           diag_g5_q16,
    // Controls & per-channel linearly calibrated ADC inputs
    input  logic                         start,
    input  logic        [NUM_CHANNELS-1:0] ch_mask,
    input  logic        [3:0]            n_steps_log2,  // 4..12 -> 16..4096 steps
    input  logic        [15:0]           n_settle,      // Settling cycles per step
    input  logic        [3:0]            avg_log2,      // 0..6 -> 1..64 avg samples
    input  var logic signed [DATA_WIDTH-1:0] d_lin   [0:NUM_CHANNELS-1],
    input  var logic signed [DATA_WIDTH-1:0] fs_half [0:NUM_CHANNELS-1], // Half-FS span (+VREFD)
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    localparam int LUT_DEPTH = (1 << ADDR_BITS); // 512

    // Fixed-point constants:
    // alpha = 0.99 in Q15 = round(0.99 * 32768) = 32440
    localparam logic signed [31:0] ALPHA_Q15     = 32'sd32440;
    // Monomial conversion constants in Q16:
    //   1.5   / alpha^2 = 1.530456 -> 100300
    //   2.5   / alpha^3 = 2.576525 -> 168855
    //   8.75  / alpha^3 = 9.017838 -> 590993
    //   7.875 / alpha^5 = 8.280846 -> 542694
    localparam logic signed [63:0] K_G2_Q16      = 64'sd100300;
    localparam logic signed [63:0] K_G3_C3_Q16   = 64'sd168855;
    localparam logic signed [63:0] K_G3_C5_Q16   = 64'sd590993;
    localparam logic signed [63:0] K_G5_C5_Q16   = 64'sd542694;

    typedef enum logic [3:0] {
        ST_IDLE          = 4'd0,
        ST_CH_SEL        = 4'd1,
        ST_INIT_SETTLE   = 4'd2,
        ST_STEP_SETTLE   = 4'd3,
        ST_CAPTURE       = 4'd4,
        ST_ACC_LEGENDRE  = 4'd5,
        ST_DIV_C2_START  = 4'd6,
        ST_DIV_C2_WAIT   = 4'd7,
        ST_DIV_C3_START  = 4'd8,
        ST_DIV_C3_WAIT   = 4'd9,
        ST_DIV_C5_START  = 4'd10,
        ST_DIV_C5_WAIT   = 4'd11,
        ST_MONOMIAL_CONV = 4'd12,
        ST_HORNER_FILL   = 4'd13,
        ST_NEXT_CH       = 4'd14,
        ST_DONE          = 4'd15
    } state_t;

    state_t state;

    logic [4:0]  ch_idx;
    logic [3:0]  steps_log2_r;
    logic [12:0] n_steps_r;
    logic [15:0] settle_r;
    logic [3:0]  avg_log2_r;
    logic [6:0]  avg_cnt;
    logic [15:0] settle_cnt;
    logic [12:0] step_idx;
    logic [9:0]  lut_idx;
    logic [9:0]  lut_wr_cnt;

    logic signed [39:0] sample_acc;
    logic signed [DATA_WIDTH-1:0] d_meas_avg;
    logic signed [DATA_WIDTH-1:0] fs_half_eff;

    // 3 x 64-bit Legendre moment accumulators (M2, M3, M5 ONLY) & 3 x 32-bit norm accumulators
    logic signed [63:0] m2_acc, m3_acc, m5_acc;
    logic        [31:0] d2_acc, d3_acc, d5_acc;

    // Orthogonal coefficients (sQ15.16 LSB_14)
    logic signed [31:0] c2_q16, c3_q16, c5_q16;
    // Endpoint-anchored monomials (sQ15.16 LSB_14)
    logic signed [31:0] g0_q16, g1_q16, g2_q16, g3_q16, g5_q16;

    // Shared 64b/32b sequential divider instance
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

    // Combinational normalized coordinate u_q15 in [-1, +1) and Legendre basis
    logic signed [31:0] u_step_q15;
    logic signed [31:0] u_q15;
    logic signed [63:0] dac_mult;
    logic signed [31:0] u2_q15, u3_q15, u5_q15;
    logic signed [31:0] l2_q15, l3_q15, l5_q15;
    logic signed [63:0] d_ideal_64;
    logic signed [DATA_WIDTH-1:0] err_dlin;
    logic signed [31:0] err_q6;

    // Combinational Horner evaluation for bin lut_idx (0..511)
    logic signed [31:0] x_q15;
    logic signed [31:0] x2_q15;
    logic signed [63:0] h_acc1, h_acc2, h_acc3, h_delta_q16;
    logic signed [31:0] h_delta_q6;
    logic               h_sat;

    always_comb begin
        // Exact bin-center u_q15 in [-32768, +32767], zero division
        u_step_q15 = 32'sd65536 >>> steps_log2_r;
        u_q15      = -32'sd32768 + (u_step_q15 >>> 1) + ($signed({19'd0, step_idx}) * u_step_q15);
        dac_mult   = 64'(u_q15) * 64'(ALPHA_Q15);

        u2_q15 = 32'((64'(u_q15) * 64'(u_q15)) >>> 15);
        u3_q15 = 32'((64'(u2_q15) * 64'(u_q15)) >>> 15);
        u5_q15 = 32'((64'(u3_q15) * 64'(u2_q15)) >>> 15);

        l2_q15 = (32'sd3 * u2_q15 - 32'sd32768) >>> 1;
        l3_q15 = (32'sd5 * u3_q15 - 32'sd3 * u_q15) >>> 1;
        l5_q15 = (32'sd63 * u5_q15 - 32'sd70 * u3_q15 + 32'sd15 * u_q15) >>> 3;

        d_ideal_64 = (64'(u_q15) * ((64'(fs_half_eff) * 64'(ALPHA_Q15)) >>> 15)) >>> 15;
        err_dlin   = DATA_WIDTH'(d_ideal_64) - d_meas_avg;
        // Convert residual from DATA_WIDTH grid (1 LSB_14 = 512 counts) to sQ.6 (1/64 LSB_14 = 8 counts)
        err_q6     = 32'(err_dlin >>> 3);

        // Horner evaluation at center of 9-MSB LUT bin m in [0..511]
        x_q15       = -32'sd32768 + 32'sd64 + ($signed({22'd0, lut_idx}) <<< 7);
        x2_q15      = 32'((64'(x_q15) * 64'(x_q15)) >>> 15);
        h_acc1      = 64'(g3_q16) + ((64'(x2_q15) * 64'(g5_q16)) >>> 15);
        h_acc2      = 64'(g2_q16) + ((64'(x_q15)  * h_acc1)      >>> 15);
        h_acc3      = 64'(g1_q16) + ((64'(x_q15)  * h_acc2)      >>> 15);
        h_delta_q16 = 64'(g0_q16) + ((64'(x_q15)  * h_acc3)      >>> 15);

        // Round sQ15.16 -> sQ2.6 (shift right 10) with symmetric half-LSB rounding
        if (h_delta_q16 >= 0) begin
            h_delta_q6 = 32'((h_delta_q16 + 64'sd512) >>> 10);
        end else begin
            h_delta_q6 = 32'((h_delta_q16 - 64'sd512) >>> 10);
        end
        h_sat = (h_delta_q6 > 32'sd255) || (h_delta_q6 < -32'sd256);

        // Divider inputs per state
        div_start    = (state == ST_DIV_C2_START) || (state == ST_DIV_C3_START) || (state == ST_DIV_C5_START);
        div_dividend = 64'sd0;
        div_divisor  = 32'sd1;
        unique case (state)
            ST_DIV_C2_START: begin div_dividend = m2_acc <<< 10; div_divisor = $signed(d2_acc); end
            ST_DIV_C3_START: begin div_dividend = m3_acc <<< 10; div_divisor = $signed(d3_acc); end
            ST_DIV_C5_START: begin div_dividend = m5_acc <<< 10; div_divisor = $signed(d5_acc); end
            default: ;
        endcase
    end

    // Active output drive
    assign diag_g0_q16 = g0_q16;
    assign diag_g1_q16 = g1_q16;
    assign diag_g2_q16 = g2_q16;
    assign diag_g3_q16 = g3_q16;
    assign diag_g5_q16 = g5_q16;

    always_ff @(posedge clk or negedge reset_n) begin : fsm_seq
        if (!reset_n) begin
            state        <= ST_IDLE;
            busy         <= 1'b0;
            done         <= 1'b0;
            lut_sat_warn <= 1'b0;
            sd_en        <= 1'b0;
            sd_code_out  <= 18'sd0;
            lut_wr_ch    <= 4'd0;
            lut_wr_en    <= 1'b0;
            lut_wr_addr  <= '0;
            lut_wr_data  <= '0;
            ch_idx       <= 5'd0;
            steps_log2_r <= 4'd8;
            n_steps_r    <= 13'd256;
            settle_r     <= 16'd32;
            avg_log2_r   <= 4'd0;
            avg_cnt      <= 7'd0;
            settle_cnt   <= 16'd0;
            step_idx     <= 13'd0;
            lut_idx      <= 10'd0;
            lut_wr_cnt   <= 10'd0;
            sample_acc   <= 40'sd0;
            d_meas_avg   <= '0;
            fs_half_eff  <= 24'sd4194304;
            m2_acc       <= 64'sd0;
            m3_acc       <= 64'sd0;
            m5_acc       <= 64'sd0;
            d2_acc       <= 32'd0;
            d3_acc       <= 32'd0;
            d5_acc       <= 32'd0;
            c2_q16       <= 32'sd0;
            c3_q16       <= 32'sd0;
            c5_q16       <= 32'sd0;
            g0_q16       <= 32'sd0;
            g1_q16       <= 32'sd0;
            g2_q16       <= 32'sd0;
            g3_q16       <= 32'sd0;
            g5_q16       <= 32'sd0;
        end else begin
            lut_wr_en <= 1'b0;

            unique case (state)
                ST_IDLE: begin
                    busy  <= 1'b0;
                    sd_en <= 1'b0;
                    if (start) begin
                        busy         <= 1'b1;
                        done         <= 1'b0;
                        lut_sat_warn <= 1'b0;
                        ch_idx       <= 5'd0;
                        // Clamp programmable n_steps_log2 into [4..12] (16..4096 steps)
                        if (n_steps_log2 < 4'd4) begin
                            steps_log2_r <= 4'd8;
                            n_steps_r    <= 13'd256;
                        end else if (n_steps_log2 > 4'd12) begin
                            steps_log2_r <= 4'd12;
                            n_steps_r    <= 13'd4096;
                        end else begin
                            steps_log2_r <= n_steps_log2;
                            n_steps_r    <= 13'd1 << n_steps_log2;
                        end
                        settle_r   <= (n_settle == 16'd0) ? 16'd32 : n_settle;
                        avg_log2_r <= (avg_log2 > 4'd6) ? 4'd6 : avg_log2;
                        state      <= ST_CH_SEL;
                    end
                end

                ST_CH_SEL: begin
                    if (int'(ch_idx) >= NUM_CHANNELS) begin
                        state <= ST_DONE;
                    end else if (ch_mask[int'(ch_idx)]) begin
                        // Use calibrated Tier-1B half-FS span if nonzero, else nominal 2^22
                        fs_half_eff <= (fs_half[int'(ch_idx)] > 24'sd1048576)
                                     ? fs_half[int'(ch_idx)]
                                     : 24'sd4194304;
                        step_idx    <= 13'd0;
                        m2_acc      <= 64'sd0;
                        m3_acc      <= 64'sd0;
                        m5_acc      <= 64'sd0;
                        d2_acc      <= 32'd0;
                        d3_acc      <= 32'd0;
                        d5_acc      <= 32'd0;
                        sd_en       <= 1'b1;
                        settle_cnt  <= settle_r << 1; // 2x initial dwell
                        state       <= ST_INIT_SETTLE;
                    end else begin
                        ch_idx <= ch_idx + 5'd1;
                    end
                end

                ST_INIT_SETTLE: begin
                    sd_code_out <= 18'(dac_mult >>> 13);
                    if (settle_cnt == 16'd0) begin
                        settle_cnt <= settle_r;
                        state      <= ST_STEP_SETTLE;
                    end else begin
                        settle_cnt <= settle_cnt - 16'd1;
                    end
                end

                ST_STEP_SETTLE: begin
                    sd_code_out <= 18'(dac_mult >>> 13);
                    if (settle_cnt == 16'd0) begin
                        sample_acc <= 40'sd0;
                        avg_cnt    <= (7'd1 << avg_log2_r) - 7'd1;
                        state      <= ST_CAPTURE;
                    end else begin
                        settle_cnt <= settle_cnt - 16'd1;
                    end
                end

                ST_CAPTURE: begin
                    sample_acc <= sample_acc + 40'(d_lin[int'(ch_idx)]);
                    if (avg_cnt == 7'd0) begin
                        d_meas_avg <= DATA_WIDTH'((sample_acc + 40'(d_lin[int'(ch_idx)])) >>> avg_log2_r);
                        state      <= ST_ACC_LEGENDRE;
                    end else begin
                        avg_cnt <= avg_cnt - 7'd1;
                    end
                end

                ST_ACC_LEGENDRE: begin
                    // Accumulate ONLY L2, L3, L5 moments (c0 = c1 = 0 by design)
                    m2_acc <= m2_acc + (64'(err_q6) * 64'(l2_q15));
                    m3_acc <= m3_acc + (64'(err_q6) * 64'(l3_q15));
                    m5_acc <= m5_acc + (64'(err_q6) * 64'(l5_q15));
                    d2_acc <= d2_acc + 32'((64'(l2_q15) * 64'(l2_q15)) >>> 15);
                    d3_acc <= d3_acc + 32'((64'(l3_q15) * 64'(l3_q15)) >>> 15);
                    d5_acc <= d5_acc + 32'((64'(l5_q15) * 64'(l5_q15)) >>> 15);

                    if (step_idx == (n_steps_r - 13'd1)) begin
                        sd_en <= 1'b0;
                        state <= ST_DIV_C2_START;
                    end else begin
                        step_idx   <= step_idx + 13'd1;
                        settle_cnt <= settle_r;
                        state      <= ST_STEP_SETTLE;
                    end
                end

                ST_DIV_C2_START: state <= ST_DIV_C2_WAIT;
                ST_DIV_C2_WAIT: begin
                    if (div_done) begin
                        c2_q16 <= div_quotient;
                        state  <= ST_DIV_C3_START;
                    end
                end

                ST_DIV_C3_START: state <= ST_DIV_C3_WAIT;
                ST_DIV_C3_WAIT: begin
                    if (div_done) begin
                        c3_q16 <= div_quotient;
                        state  <= ST_DIV_C5_START;
                    end
                end

                ST_DIV_C5_START: state <= ST_DIV_C5_WAIT;
                ST_DIV_C5_WAIT: begin
                    if (div_done) begin
                        c5_q16 <= div_quotient;
                        state  <= ST_MONOMIAL_CONV;
                    end
                end

                ST_MONOMIAL_CONV: begin
                    // Exact full-scale endpoint anchoring: g0 = -g2, g1 = -(g3 + g5)
                    logic signed [31:0] g2_tmp, g3_tmp, g5_tmp;
                    g2_tmp = 32'((64'(c2_q16) * K_G2_Q16) >>> 16);
                    g3_tmp = 32'(((64'(c3_q16) * K_G3_C3_Q16) - (64'(c5_q16) * K_G3_C5_Q16)) >>> 16);
                    g5_tmp = 32'((64'(c5_q16) * K_G5_C5_Q16) >>> 16);

                    g2_q16     <= g2_tmp;
                    g3_q16     <= g3_tmp;
                    g5_q16     <= g5_tmp;
                    g0_q16     <= -g2_tmp;
                    g1_q16     <= -(g3_tmp + g5_tmp);

                    lut_idx    <= 10'd0;
                    lut_wr_cnt <= 10'd0;
                    state      <= ST_HORNER_FILL;
                end

                ST_HORNER_FILL: begin
                    lut_wr_ch   <= ch_idx[3:0];
                    lut_wr_en   <= 1'b1;
                    lut_wr_addr <= lut_idx[ADDR_BITS-1:0];
                    if (h_delta_q6 > 32'sd255) begin
                        lut_wr_data  <= 9'sd255;
                        lut_sat_warn <= 1'b1;
                    end else if (h_delta_q6 < -32'sd256) begin
                        lut_wr_data  <= -9'sd256;
                        lut_sat_warn <= 1'b1;
                    end else begin
                        lut_wr_data  <= h_delta_q6[DELTA_BITS-1:0];
                    end
                    lut_wr_cnt <= lut_wr_cnt + 10'd1;

                    if (lut_idx == 10'(LUT_DEPTH - 1)) begin
                        state <= ST_NEXT_CH;
                    end else begin
                        lut_idx <= lut_idx + 10'd1;
                    end
                end

                ST_NEXT_CH: begin
                    ch_idx <= ch_idx + 5'd1;
                    state  <= ST_CH_SEL;
                end

                ST_DONE: begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    sd_en <= 1'b0;
                    if (!start) begin
                        state <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end : fsm_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n) begin
            // Norm accumulators must be strictly positive before Legendre division
            if (state == ST_DIV_C2_START) assert (d2_acc > 32'd0) else $error("sd_legendre_cal: D2 norm is zero");
            if (state == ST_DIV_C3_START) assert (d3_acc > 32'd0) else $error("sd_legendre_cal: D3 norm is zero");
            if (state == ST_DIV_C5_START) assert (d5_acc > 32'd0) else $error("sd_legendre_cal: D5 norm is zero");
            // Endpoint-anchoring invariant: Delta_LUT(+/-1) == 0 identically
            if (state == ST_HORNER_FILL) begin
                assert (g0_q16 == -g2_q16)
                    else $error("sd_legendre_cal: g0 (%0d) != -g2 (%0d)", g0_q16, -g2_q16);
                assert (g1_q16 == -(g3_q16 + g5_q16))
                    else $error("sd_legendre_cal: g1 (%0d) != -(g3+g5) (%0d)", g1_q16, -(g3_q16 + g5_q16));
            end
            // Exactly 512 LUT writes per calibrated channel
            if (state == ST_NEXT_CH) begin
                assert (lut_wr_cnt == 10'(LUT_DEPTH))
                    else $error("sd_legendre_cal: expected %0d LUT writes, got %0d", LUT_DEPTH, lut_wr_cnt);
            end
        end
    end
`endif

endmodule : sd_legendre_cal
