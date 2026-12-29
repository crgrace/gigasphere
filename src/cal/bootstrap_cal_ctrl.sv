//==============================================================================
// Module: bootstrap_cal_ctrl
// Description: Synthesizable multi-channel Alternating Linear <-> Nonlinear
//              ("Bootstrapping") Calibration Sequencer for GigaSphere.
//
//              Supports three configurable operating modes when boot_en == 1:
//                1. Mode 0 Autonomous 2-Swing PWL ML LUT (boot_nl_mode=0,
//                   boot_fixed_nl_en=0):
//                     Iterates Phase-A linear cal (w0/w2) <-> Phase-B 2-swing
//                     Vcm differential drop d_rho = (M_10 - M_00) / (w2 - w0)
//                     via seq_div_64_32 + damped update + ml_pwl_lut ->
//                     core_nl_we into regfile. Ends with a final Phase-A pass.
//                2. Mode 0 Fixed-NL / Test-OTA Re-Linearization
//                   (boot_nl_mode=0, boot_fixed_nl_en=1):
//                     Preserves SPI-loaded (c3,c5,c7) and re-runs Phase-A
//                     linear cal with nl_corr_en active to eliminate the
//                     +/-0.25*Vrefd chord jump discontinuity.
//                3. Mode 1 Sigma-Delta DAC Legendre Bootstrap
//                   (boot_nl_mode=1):
//                     Alternates Phase-A linear cal <-> Mode-1 SD-DAC Legendre
//                     sweep/LUT fill (nl_mode1_top), optionally feeding the
//                     Mode-1 LUT back during Warm-LMS passes (m1_fb_en).
//
//              Stopping condition is config-selectable:
//                - Fixed iteration count: boot_max_iters (CAL_6[7:4], 1..15)
//                - Early convergence stop: boot_conv_en (CAL_9[4]) stops as
//                  soon as |d_rho| <= boot_conv_tol (Q0.16) and |dw2| <= tol*16.
//==============================================================================
module bootstrap_cal_ctrl #(
    parameter int NUM_CHANNELS   = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES     = gigasphere_pkg::NUM_STAGES,
    parameter int NUM_CAL_STAGES = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int DATA_WIDTH     = gigasphere_pkg::WEIGHT_WIDTH
) (
    // Status outputs (mapped to STEP_STATUS[6:0])
    output logic                      boot_busy,
    output logic                      boot_converged,
    output logic                      boot_done,
    output logic [3:0]                boot_iters_taken,
    // Handshake to per-channel cal_unit linear engines
    output logic [NUM_CHANNELS-1:0]   lin_cal_cmd,
    output logic                      nl_corr_en_out,
    // Phase-B 2-swing override controls (ORed with extern_force_* in dig_top)
    output logic                      boot_force_cm,
    output logic                      boot_force_msb,
    output logic                      boot_force_lsb,
    output logic [0:NUM_CAL_STAGES-1] boot_cal_stage,
    // Regfile core NL write port
    output logic                      core_nl_we,
    output logic [3:0]                core_nl_ch,
    output logic [1:0]                core_nl_stg,
    output logic [11:0]               core_nl_c3,
    output logic [11:0]               core_nl_c5,
    output logic [11:0]               core_nl_c7,
    output logic [11:0]               core_nl_rho,
    // Mode-1 Sigma-Delta handshake
    output logic                      m1_cal_start,
    output logic                      m1_corr_en_out,
    input  logic                      m1_done,
    // Config inputs
    input  logic                      boot_en,           // CAL_5[0]
    input  logic                      boot_nl_mode,      // CAL_5[2]
    input  logic                      calibrate_req,     // CAL_0[0]
    input  logic [3:0]                nl_stage_en,       // decoded CAL_5[5:4]
    input  logic [15:0]               cal_ch_en,         // {CAL_4, CAL_3}
    input  logic [3:0]                meas_cycles,       // CAL_1[6:3]
    input  logic                      adc_output_format, // CAL_0[3]
    input  logic [3:0]                boot_max_iters,    // CAL_6[7:4]
    input  logic [3:0]                boot_mu_num,       // CAL_6[3:0] (mu = num/8)
    input  logic [3:0]                boot_conv_tol,     // CAL_9[3:0] (Q0.16 LSBs)
    input  logic                      boot_conv_en,      // CAL_9[4]
    input  logic                      boot_fixed_nl_en,  // CAL_9[5]
    input  logic                      boot_shared_s0_en, // CAL_9[6]
    // Live ADC/regfile state
    input  logic [NUM_CHANNELS-1:0]   cal_unit_busy,
    input  var logic [DATA_WIDTH-1:0] cal_unit_adc_out [0:NUM_CHANNELS-1],
    input  var logic [DATA_WIDTH-1:0] w0 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    input  var logic [DATA_WIDTH-1:0] w2 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    // Shared 16-knot PWL ML LUT bus from regfile
    input  var logic [11:0]           lut_rho [0:15],
    input  var logic [11:0]           lut_c3  [0:15],
    input  var logic [11:0]           lut_c5  [0:15],
    input  var logic [11:0]           lut_c7  [0:15],
    // Clock & reset
    input  logic                      clk,
    input  logic                      reset_n
);

    typedef enum logic [3:0] {
        BS_IDLE       = 4'd0,
        BS_CLEAR_NL   = 4'd1,
        BS_LIN_START  = 4'd2,
        BS_LIN_WAIT   = 4'd3,
        BS_LIN_GAP    = 4'd4,
        BS_M0_NEXT    = 4'd5,
        BS_M0_WAIT    = 4'd6,
        BS_M0_MEAS    = 4'd7,
        BS_M0_CH_SEL  = 4'd8,
        BS_M0_DIV_ST  = 4'd9,
        BS_M0_DIV_WT  = 4'd10,
        BS_M0_LUT_WR  = 4'd11,
        BS_M1_START   = 4'd12,
        BS_M1_WAIT    = 4'd13,
        BS_EVAL_STOP  = 4'd14,
        BS_DONE       = 4'd15
    } bstate_t;

    bstate_t state;

    logic [NUM_CHANNELS-1:0] ch_mask;
    logic [NUM_CHANNELS-1:0] saw_busy_mask;
    logic [NUM_CHANNELS-1:0] done_mask;
    logic [3:0]              eff_max_iters;
    logic [3:0]              eff_mu_num;
    logic [3:0]              iter_idx;
    logic                    final_lin_pass;
    logic                    nl_corr_active;
    logic                    m1_corr_active;

    logic [5:0]              wait_cnt;
    logic [15:0]             meas_cnt;
    logic [15:0]             meas_target;
    logic                    sub_m00;           // 0: force 10, 1: force 00
    logic [2:0]              stg_idx;           // 3..0
    logic [4:0]              clr_ch, ch_idx;
    logic [1:0]              clr_stg, wr_stg;

    logic signed [DATA_WIDTH-1:0] prev_w2 [0:NUM_CHANNELS-1][0:3];
    logic [DATA_WIDTH-1:0]        max_dw2;
    logic signed [39:0]           acc_m10 [0:NUM_CHANNELS-1];
    logic signed [39:0]           acc_m00 [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] avg_m10 [0:NUM_CHANNELS-1];
    logic signed [DATA_WIDTH-1:0] avg_m00 [0:NUM_CHANNELS-1];
    logic [11:0]                  rho_acc [0:NUM_CHANNELS-1][0:3];
    logic [31:0]                  max_abs_drho;
    logic [11:0]                  rho_query;
    logic [11:0]                  pwl_c3, pwl_c5, pwl_c7;
    logic                         pwl_sat_unused;

    logic                         div_start;
    logic signed [63:0]           div_dividend;
    logic signed [31:0]           div_divisor;
    logic signed [31:0]           div_quotient;
    logic                         div_zero_unused, div_busy_unused, div_done;

    always_comb begin
        ch_mask        = cal_ch_en[NUM_CHANNELS-1:0];
        eff_max_iters  = (boot_max_iters == 4'd0) ? 4'd1 : boot_max_iters;
        eff_mu_num     = (boot_mu_num    == 4'd0) ? 4'd8 : boot_mu_num;
        meas_target    = 16'd1 << meas_cycles;
        nl_corr_en_out = nl_corr_active;
        m1_corr_en_out = m1_corr_active;

        div_start = (state == BS_M0_DIV_ST);
        if ((int'(ch_idx) < NUM_CHANNELS) && (int'(stg_idx) < 4)) begin
            automatic logic signed [DATA_WIDTH:0] span_s;
            span_s = signed'({w2[int'(ch_idx)][int'(stg_idx)][DATA_WIDTH-1], w2[int'(ch_idx)][int'(stg_idx)]})
                   - signed'({w0[int'(ch_idx)][int'(stg_idx)][DATA_WIDTH-1], w0[int'(ch_idx)][int'(stg_idx)]});
            div_dividend = 64'(avg_m10[int'(ch_idx)] - avg_m00[int'(ch_idx)]) <<< 16;
            div_divisor  = (span_s > 0) ? 32'(span_s) : 32'sd1;
        end else begin
            div_dividend = 64'sd0;
            div_divisor  = 32'sd1;
        end
    end

    seq_div_64_32 u_drho_div (
        .quotient (div_quotient),
        .div_zero (div_zero_unused),
        .busy     (div_busy_unused),
        .done     (div_done),
        .start    (div_start),
        .dividend (div_dividend),
        .divisor  (div_divisor),
        .clk      (clk),
        .reset_n  (reset_n)
    );

    ml_pwl_lut u_boot_pwl_lut (
        .c3_out        (pwl_c3),
        .c5_out        (pwl_c5),
        .c7_out        (pwl_c7),
        .rho_sat       (pwl_sat_unused),
        .rho_in        (rho_query),
        .three_term_en (1'b1),
        .rho_clamp_hi  (12'd4095),
        .lut_rho       (lut_rho),
        .lut_c3        (lut_c3),
        .lut_c5        (lut_c5),
        .lut_c7        (lut_c7)
    );

    function automatic logic signed [DATA_WIDTH-1:0] decode_adc_signed(
        input logic [DATA_WIDTH-1:0] raw,
        input logic                  fmt_offset_bin
    );
        if (fmt_offset_bin) begin
            return signed'({~raw[DATA_WIDTH-1], raw[DATA_WIDTH-2:0]});
        end else begin
            return signed'(raw);
        end
    endfunction

    always_ff @(posedge clk or negedge reset_n) begin : boot_fsm_seq
        if (!reset_n) begin
            state            <= BS_IDLE;
            boot_busy        <= 1'b0;
            boot_converged   <= 1'b0;
            boot_done        <= 1'b0;
            boot_iters_taken <= 4'd0;
            lin_cal_cmd      <= '0;
            nl_corr_active   <= 1'b0;
            m1_corr_active   <= 1'b0;
            boot_force_cm    <= 1'b0;
            boot_force_msb   <= 1'b0;
            boot_force_lsb   <= 1'b0;
            boot_cal_stage   <= '0;
            core_nl_we       <= 1'b0;
            core_nl_ch       <= 4'd0;
            core_nl_stg      <= 2'd0;
            core_nl_c3       <= 12'd0;
            core_nl_c5       <= 12'd0;
            core_nl_c7       <= 12'd0;
            core_nl_rho      <= 12'd0;
            m1_cal_start     <= 1'b0;
            saw_busy_mask    <= '0;
            done_mask        <= '0;
            iter_idx         <= 4'd0;
            final_lin_pass   <= 1'b0;
            wait_cnt         <= 6'd0;
            meas_cnt         <= 16'd0;
            sub_m00          <= 1'b0;
            stg_idx          <= 3'd3;
            clr_ch           <= 5'd0;
            clr_stg          <= 2'd0;
            ch_idx           <= 5'd0;
            wr_stg           <= 2'd0;
            max_dw2          <= '0;
            max_abs_drho     <= 32'd0;
            rho_query        <= 12'd0;
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                acc_m10[c] <= 40'sd0;
                acc_m00[c] <= 40'sd0;
                avg_m10[c] <= '0;
                avg_m00[c] <= '0;
                for (int s = 0; s < 4; s++) begin
                    prev_w2[c][s] <= '0;
                    rho_acc[c][s] <= 12'd0;
                end
            end
        end else begin
            // Single-cycle pulse defaults
            core_nl_we   <= 1'b0;
            m1_cal_start <= 1'b0;

            if (!boot_en) begin
                state          <= BS_IDLE;
                boot_busy      <= 1'b0;
                lin_cal_cmd    <= '0;
                boot_force_cm  <= 1'b0;
                boot_force_msb <= 1'b0;
                boot_force_lsb <= 1'b0;
                boot_cal_stage <= '0;
                nl_corr_active <= 1'b0;
                m1_corr_active <= 1'b0;
            end else begin
                unique case (state)
                    BS_IDLE: begin
                        boot_busy      <= 1'b0;
                        lin_cal_cmd    <= '0;
                        boot_force_cm  <= 1'b0;
                        boot_force_msb <= 1'b0;
                        boot_force_lsb <= 1'b0;
                        boot_cal_stage <= '0;
                        if (calibrate_req && (ch_mask != '0)) begin
                            boot_busy        <= 1'b1;
                            boot_done        <= 1'b0;
                            boot_converged   <= 1'b0;
                            boot_iters_taken <= 4'd0;
                            iter_idx         <= 4'd0;
                            final_lin_pass   <= 1'b0;
                            max_dw2          <= '0;
                            max_abs_drho     <= 32'd0;
                            for (int c = 0; c < NUM_CHANNELS; c++) begin
                                for (int s = 0; s < 4; s++) begin
                                    prev_w2[c][s] <= signed'(w2[c][s]);
                                end
                            end
                            if (boot_fixed_nl_en) begin
                                nl_corr_active <= 1'b1;
                                m1_corr_active <= 1'b0;
                                state          <= BS_LIN_START;
                            end else if (boot_nl_mode) begin
                                nl_corr_active <= 1'b0;
                                m1_corr_active <= 1'b0;
                                state          <= BS_LIN_START;
                            end else begin
                                nl_corr_active <= 1'b0;
                                m1_corr_active <= 1'b0;
                                clr_ch         <= 5'd0;
                                clr_stg        <= 2'd0;
                                state          <= BS_CLEAR_NL;
                            end
                        end
                    end

                    BS_CLEAR_NL: begin
                        if (int'(clr_ch) >= NUM_CHANNELS) begin
                            state <= BS_LIN_START;
                        end else if (ch_mask[int'(clr_ch)]) begin
                            rho_acc[int'(clr_ch)][int'(clr_stg)] <= 12'd0;
                            if (nl_stage_en[int'(clr_stg)]) begin
                                core_nl_we  <= 1'b1;
                                core_nl_ch  <= 4'(clr_ch);
                                core_nl_stg <= clr_stg;
                                core_nl_c3  <= 12'd0;
                                core_nl_c5  <= 12'd0;
                                core_nl_c7  <= 12'd0;
                                core_nl_rho <= 12'd0;
                            end
                            if (clr_stg == 2'd3) begin
                                clr_stg <= 2'd0;
                                clr_ch  <= clr_ch + 5'd1;
                            end else begin
                                clr_stg <= clr_stg + 2'd1;
                            end
                        end else begin
                            clr_ch <= clr_ch + 5'd1;
                        end
                    end

                    BS_LIN_START: begin
                        boot_force_cm  <= 1'b0;
                        boot_force_msb <= 1'b0;
                        boot_force_lsb <= 1'b0;
                        boot_cal_stage <= '0;
                        lin_cal_cmd    <= ch_mask;
                        saw_busy_mask  <= '0;
                        done_mask      <= '0;
                        wait_cnt       <= 6'd0;
                        state          <= BS_LIN_WAIT;
                    end

                    BS_LIN_WAIT: begin
                        saw_busy_mask <= saw_busy_mask | (cal_unit_busy & ch_mask);
                        done_mask     <= done_mask | (saw_busy_mask & ~cal_unit_busy & ch_mask);
                        if ((done_mask | (saw_busy_mask & ~cal_unit_busy & ch_mask)) == ch_mask) begin
                            lin_cal_cmd <= '0;
                            wait_cnt    <= 6'd0;
                            state       <= BS_LIN_GAP;
                        end
                    end

                    BS_LIN_GAP: begin
                        wait_cnt <= wait_cnt + 6'd1;
                        if (wait_cnt == 6'd10) begin
                            // Measure max |w2 - prev_w2| across enabled channels & front-end stages 0..3
                            automatic logic [DATA_WIDTH-1:0] dw_max_tmp = '0;
                            for (int c = 0; c < NUM_CHANNELS; c++) begin
                                if (ch_mask[c]) begin
                                    for (int s = 0; s < 4; s++) begin
                                        automatic logic signed [DATA_WIDTH:0] diff_w;
                                        automatic logic [DATA_WIDTH-1:0]      abs_dw;
                                        diff_w = signed'({w2[c][s][DATA_WIDTH-1], w2[c][s]})
                                               - signed'({prev_w2[c][s][DATA_WIDTH-1], prev_w2[c][s]});
                                        abs_dw = diff_w[DATA_WIDTH] ? DATA_WIDTH'(-diff_w) : DATA_WIDTH'(diff_w);
                                        if (abs_dw > dw_max_tmp) dw_max_tmp = abs_dw;
                                        prev_w2[c][s] <= signed'(w2[c][s]);
                                    end
                                end
                            end
                            max_dw2 <= dw_max_tmp;

                            if (final_lin_pass) begin
                                state <= BS_DONE;
                            end else if (boot_fixed_nl_en) begin
                                automatic logic [3:0] next_it = iter_idx + 4'd1;
                                iter_idx <= next_it;
                                if ((next_it >= 4'd2) &&
                                    ((next_it >= eff_max_iters) ||
                                     (boot_conv_en && (dw_max_tmp <= (DATA_WIDTH'(boot_conv_tol) <<< 3))))) begin
                                    if (dw_max_tmp <= (DATA_WIDTH'(boot_conv_tol) <<< 3)) begin
                                        boot_converged <= 1'b1;
                                    end
                                    state <= BS_DONE;
                                end else begin
                                    state <= BS_LIN_START;
                                end
                            end else if (boot_nl_mode) begin
                                state <= BS_M1_START;
                            end else begin
                                max_abs_drho <= 32'd0;
                                stg_idx      <= 3'd3;
                                state        <= BS_M0_NEXT;
                            end
                        end
                    end

                    BS_M0_NEXT: begin
                        if (stg_idx[2]) begin
                            // Finished stages 3..0
                            state <= BS_EVAL_STOP;
                        end else if (nl_stage_en[stg_idx[1:0]] &&
                                     (!boot_shared_s0_en || (stg_idx[1:0] == 2'd0))) begin
                            boot_force_cm  <= 1'b1;
                            boot_force_msb <= 1'b1;
                            boot_force_lsb <= 1'b0;
                            boot_cal_stage <= '0;
                            boot_cal_stage[int'(stg_idx[1:0])] <= 1'b1;
                            sub_m00        <= 1'b0;
                            wait_cnt       <= 6'd0;
                            for (int c = 0; c < NUM_CHANNELS; c++) begin
                                acc_m10[c] <= 40'sd0;
                                acc_m00[c] <= 40'sd0;
                            end
                            state          <= BS_M0_WAIT;
                        end else begin
                            stg_idx <= stg_idx - 3'd1;
                        end
                    end

                    BS_M0_WAIT: begin
                        wait_cnt <= wait_cnt + 6'd1;
                        if (wait_cnt == 6'd36) begin
                            meas_cnt <= 16'd0;
                            state    <= BS_M0_MEAS;
                        end
                    end

                    BS_M0_MEAS: begin
                        for (int c = 0; c < NUM_CHANNELS; c++) begin
                            automatic logic signed [DATA_WIDTH-1:0] samp;
                            samp = decode_adc_signed(cal_unit_adc_out[c], adc_output_format);
                            if (!sub_m00) acc_m10[c] <= acc_m10[c] + 40'(samp);
                            else          acc_m00[c] <= acc_m00[c] + 40'(samp);
                        end
                        if ((meas_cnt + 16'd1) >= meas_target) begin
                            if (!sub_m00) begin
                                for (int c = 0; c < NUM_CHANNELS; c++) begin
                                    avg_m10[c] <= DATA_WIDTH'((acc_m10[c] + 40'(decode_adc_signed(cal_unit_adc_out[c], adc_output_format))) >>> meas_cycles);
                                end
                                sub_m00        <= 1'b1;
                                boot_force_msb <= 1'b0;
                                boot_force_lsb <= 1'b0;
                                wait_cnt       <= 6'd0;
                                state          <= BS_M0_WAIT;
                            end else begin
                                for (int c = 0; c < NUM_CHANNELS; c++) begin
                                    avg_m00[c] <= DATA_WIDTH'((acc_m00[c] + 40'(decode_adc_signed(cal_unit_adc_out[c], adc_output_format))) >>> meas_cycles);
                                end
                                boot_force_cm  <= 1'b0;
                                boot_force_msb <= 1'b0;
                                boot_force_lsb <= 1'b0;
                                boot_cal_stage <= '0;
                                ch_idx         <= 5'd0;
                                state          <= BS_M0_CH_SEL;
                            end
                        end else begin
                            meas_cnt <= meas_cnt + 16'd1;
                        end
                    end

                    BS_M0_CH_SEL: begin
                        if (int'(ch_idx) >= NUM_CHANNELS) begin
                            stg_idx <= stg_idx - 3'd1;
                            state   <= BS_M0_NEXT;
                        end else if (ch_mask[int'(ch_idx)]) begin
                            state <= BS_M0_DIV_ST;
                        end else begin
                            ch_idx <= ch_idx + 5'd1;
                        end
                    end

                    BS_M0_DIV_ST: state <= BS_M0_DIV_WT;

                    BS_M0_DIV_WT: begin
                        if (div_done) begin
                            automatic logic [31:0]      abs_dr;
                            automatic logic signed [39:0] step_q;
                            automatic logic signed [39:0] rho_nxt;
                            abs_dr = div_quotient[31] ? 32'(-div_quotient) : 32'(div_quotient);
                            if (abs_dr > max_abs_drho) max_abs_drho <= abs_dr;

                            step_q  = (40'(div_quotient) * 40'(signed'({1'b0, eff_mu_num}))) >>> 3;
                            rho_nxt = 40'(signed'({1'b0, rho_acc[int'(ch_idx)][int'(stg_idx[1:0])]})) + step_q;
                            if (rho_nxt < 40'sd0)          rho_query <= 12'd0;
                            else if (rho_nxt > 40'sd4095)  rho_query <= 12'd4095;
                            else                           rho_query <= rho_nxt[11:0];
                            rho_acc[int'(ch_idx)][int'(stg_idx[1:0])] <=
                                (rho_nxt < 40'sd0) ? 12'd0 :
                                (rho_nxt > 40'sd4095) ? 12'd4095 : rho_nxt[11:0];
                            wr_stg <= boot_shared_s0_en ? 2'd0 : stg_idx[1:0];
                            state  <= BS_M0_LUT_WR;
                        end
                    end

                    BS_M0_LUT_WR: begin
                        if (!boot_shared_s0_en) begin
                            core_nl_we  <= 1'b1;
                            core_nl_ch  <= 4'(ch_idx);
                            core_nl_stg <= stg_idx[1:0];
                            core_nl_c3  <= pwl_c3;
                            core_nl_c5  <= pwl_c5;
                            core_nl_c7  <= pwl_c7;
                            core_nl_rho <= rho_query;
                            ch_idx      <= ch_idx + 5'd1;
                            state       <= BS_M0_CH_SEL;
                        end else begin
                            if (nl_stage_en[int'(wr_stg)]) begin
                                core_nl_we  <= 1'b1;
                                core_nl_ch  <= 4'(ch_idx);
                                core_nl_stg <= wr_stg;
                                core_nl_c3  <= pwl_c3;
                                core_nl_c5  <= pwl_c5;
                                core_nl_c7  <= pwl_c7;
                                core_nl_rho <= rho_query;
                            end
                            if (wr_stg == 2'd3) begin
                                ch_idx <= ch_idx + 5'd1;
                                state  <= BS_M0_CH_SEL;
                            end else begin
                                wr_stg <= wr_stg + 2'd1;
                            end
                        end
                    end

                    BS_M1_START: begin
                        m1_cal_start <= 1'b1;
                        state        <= BS_M1_WAIT;
                    end

                    BS_M1_WAIT: begin
                        if (m1_done) begin
                            m1_corr_active <= 1'b1;
                            state          <= BS_EVAL_STOP;
                        end
                    end

                    BS_EVAL_STOP: begin
                        automatic logic [3:0] next_it = iter_idx + 4'd1;
                        automatic logic       conv_hit;
                        iter_idx <= next_it;
                        if (!boot_nl_mode) begin
                            nl_corr_active <= 1'b1;
                            conv_hit = (next_it >= 4'd2) &&
                                       (max_abs_drho <= 32'(boot_conv_tol)) &&
                                       (max_dw2 <= (DATA_WIDTH'(boot_conv_tol) <<< 4));
                        end else begin
                            conv_hit = (next_it >= 4'd2) &&
                                       (max_dw2 <= (DATA_WIDTH'(boot_conv_tol) <<< 4));
                        end

                        if ((next_it >= eff_max_iters) || (boot_conv_en && conv_hit)) begin
                            if (conv_hit) boot_converged <= 1'b1;
                            final_lin_pass <= 1'b1;
                        end
                        state <= BS_LIN_START;
                    end

                    BS_DONE: begin
                        boot_busy        <= 1'b0;
                        boot_done        <= 1'b1;
                        boot_iters_taken <= iter_idx;
                        lin_cal_cmd      <= '0;
                        boot_force_cm    <= 1'b0;
                        boot_force_msb   <= 1'b0;
                        boot_force_lsb   <= 1'b0;
                        boot_cal_stage   <= '0;
                        if (!calibrate_req) begin
                            state <= BS_IDLE;
                        end
                    end

                    default: state <= BS_IDLE;
                endcase
            end
        end
    end : boot_fsm_seq

endmodule : bootstrap_cal_ctrl
