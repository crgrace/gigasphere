//==============================================================================
// Module: sd_dac_driver
// Description: Synthesizable 1.8 V digital switch-control driver between the
//              1-bit Sigma-Delta modulator and the 3.3 V thick-oxide level
//              shifters / CMOS reference switch bridge.
//
//              Features:
//                - Output retiming flip-flop on sd_bit_in for jitter isolation.
//                - Complementary differential reference switch controls:
//                    bit=1 : sw_refp_p=1, sw_refn_n=1 (+Vref,diff = +3.6 V)
//                    bit=0 : sw_refn_p=1, sw_refp_n=1 (-Vref,diff = -3.6 V)
//                - Programmable NRZ (rz_en=0) or Return-to-Zero (rz_en=1) mode.
//                  In RZ mode, every sample alternates between VCMO clamp
//                  (sw_rz_cm=1) and driving the reference rails (eliminates ISI,
//                  scales DC transfer gain by 0.5x).
//                - Programmable 1-cycle break-before-make (BBM) deadtime
//                  (deadtime_en=1) in NRZ mode so opposing switches never
//                  overlap even across consecutive clock edges. Because each
//                  1->0 / 0->1 transition pair drops one 1 and one 0 symmetrically
//                  into Hi-Z, DC accuracy is preserved.
//                - Safe power-down (!en): forces all 4 reference switches off,
//                  clears sw_mcal_en, and asserts sw_rz_cm to clamp the filter
//                  input to VCMO (1.65 V).
//==============================================================================
module sd_dac_driver (
    output logic sd_bit_retimed, // Retimed 1-bit stream (diagnostic / RNM hook)
    output logic mod_clk_en,     // Step-enable backpressure to sd_dac_modulator
    output logic sw_refp_p,      // Connect filter input P to VREFP (2.55 V)
    output logic sw_refn_p,      // Connect filter input P to VREFN (0.75 V)
    output logic sw_refp_n,      // Connect filter input N to VREFP (2.55 V)
    output logic sw_refn_n,      // Connect filter input N to VREFN (0.75 V)
    output logic sw_rz_cm,       // Clamp filter inputs P & N to VCMO (1.65 V)
    output logic sw_mcal_en,     // Enable Stage-1 bottom-plate MCAL_1p/n mux
    input  logic sd_bit_in,      // Raw 1-bit modulator output
    input  logic en,             // Calibration DAC active enable
    input  logic rz_en,          // 0: NRZ mode, 1: Return-to-Zero mode
    input  logic deadtime_en,    // 1: 1-cycle BBM deadtime on NRZ polarity flip
    input  logic clk,
    input  logic reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    typedef enum logic [2:0] {
        DRV_IDLE = 3'd0, // Powered down: all ref off, sw_rz_cm=1, sw_mcal_en=0
        DRV_RZ   = 3'd1, // RZ zero phase: all ref off, sw_rz_cm=1, sw_mcal_en=1
        DRV_DEAD = 3'd2, // BBM deadtime: all ref off, sw_rz_cm=0, sw_mcal_en=1
        DRV_POS  = 3'd3, // Drive +Vref: sw_refp_p=1, sw_refn_n=1
        DRV_NEG  = 3'd4  // Drive -Vref: sw_refn_p=1, sw_refp_n=1
    } drv_state_e;

    drv_state_e state, state_next;
    logic       rz_phase;    // 0: clamp (RZ), 1: drive
    logic       pending_bit; // Holds flipped NRZ bit across 1-cycle BBM deadtime

    always_comb begin : drv_next_comb
        mod_clk_en = 1'b0;
        if (!en) begin
            state_next = DRV_IDLE;
            mod_clk_en = 1'b0;
        end else if (rz_en) begin
            if (!rz_phase) begin
                state_next = DRV_RZ;
                mod_clk_en = 1'b1; // Advance modulator for upcoming drive phase
            end else begin
                state_next = sd_bit_in ? DRV_POS : DRV_NEG;
                mod_clk_en = 1'b0; // Hold modulator during drive phase
            end
        end else begin
            // NRZ mode with lossless BBM deadtime pacing
            if (state == DRV_DEAD) begin
                state_next = pending_bit ? DRV_POS : DRV_NEG;
                mod_clk_en = 1'b1; // Advance modulator as pending bit is driven
            end else if (deadtime_en &&
                         ((state == DRV_POS && !sd_bit_in) ||
                          (state == DRV_NEG &&  sd_bit_in))) begin
                state_next = DRV_DEAD;
                mod_clk_en = 1'b0; // Pause modulator so no bit is dropped
            end else begin
                state_next = sd_bit_in ? DRV_POS : DRV_NEG;
                mod_clk_en = 1'b1;
            end
        end
    end : drv_next_comb

    // Registered switch outputs (glitch-free at the analog boundary)
    always_ff @(posedge clk or negedge reset_n) begin : drv_seq
        if (!reset_n) begin
            state          <= DRV_IDLE;
            rz_phase       <= 1'b0;
            pending_bit    <= 1'b0;
            sd_bit_retimed <= 1'b0;
            sw_refp_p      <= 1'b0;
            sw_refn_p      <= 1'b0;
            sw_refp_n      <= 1'b0;
            sw_refn_n      <= 1'b0;
            sw_rz_cm       <= 1'b1;
            sw_mcal_en     <= 1'b0;
        end else begin
            state          <= state_next;
            rz_phase       <= (en && rz_en) ? ~rz_phase : 1'b0;
            if (en && !rz_en && state_next == DRV_DEAD) begin
                pending_bit <= sd_bit_in;
            end else if (!en) begin
                pending_bit <= 1'b0;
            end
            sd_bit_retimed <= en ? ((state == DRV_DEAD) ? pending_bit : sd_bit_in) : 1'b0;

            unique case (state_next)
                DRV_POS: begin
                    sw_refp_p  <= 1'b1;
                    sw_refn_p  <= 1'b0;
                    sw_refp_n  <= 1'b0;
                    sw_refn_n  <= 1'b1;
                    sw_rz_cm   <= 1'b0;
                    sw_mcal_en <= 1'b1;
                end
                DRV_NEG: begin
                    sw_refp_p  <= 1'b0;
                    sw_refn_p  <= 1'b1;
                    sw_refp_n  <= 1'b1;
                    sw_refn_n  <= 1'b0;
                    sw_rz_cm   <= 1'b0;
                    sw_mcal_en <= 1'b1;
                end
                DRV_DEAD: begin
                    sw_refp_p  <= 1'b0;
                    sw_refn_p  <= 1'b0;
                    sw_refp_n  <= 1'b0;
                    sw_refn_n  <= 1'b0;
                    sw_rz_cm   <= 1'b0;
                    sw_mcal_en <= 1'b1;
                end
                DRV_RZ: begin
                    sw_refp_p  <= 1'b0;
                    sw_refn_p  <= 1'b0;
                    sw_refp_n  <= 1'b0;
                    sw_refn_n  <= 1'b0;
                    sw_rz_cm   <= 1'b1;
                    sw_mcal_en <= 1'b1;
                end
                default: begin // DRV_IDLE
                    sw_refp_p  <= 1'b0;
                    sw_refn_p  <= 1'b0;
                    sw_refp_n  <= 1'b0;
                    sw_refn_n  <= 1'b0;
                    sw_rz_cm   <= 1'b1;
                    sw_mcal_en <= 1'b0;
                end
            endcase
        end
    end : drv_seq

`ifndef SYNTHESIS
    drv_state_e prev_state;
    logic       prev_en;
    logic       prev_rz_en;
    logic       prev_dt_en;
    logic       have_prev;

    always_ff @(posedge clk or negedge reset_n) begin : drv_hist
        if (!reset_n) begin
            prev_state <= DRV_IDLE;
            prev_en    <= 1'b0;
            prev_rz_en <= 1'b0;
            prev_dt_en <= 1'b0;
            have_prev  <= 1'b0;
        end else begin
            prev_state <= state;
            prev_en    <= en;
            prev_rz_en <= rz_en;
            prev_dt_en <= deadtime_en;
            have_prev  <= 1'b1;
        end
    end : drv_hist

    always_ff @(posedge clk) begin : drv_assert
        if (reset_n) begin
            // No X/Z on any switch control output
            assert (!$isunknown({sd_bit_retimed, sw_refp_p, sw_refn_p,
                                 sw_refp_n, sw_refn_n, sw_rz_cm, sw_mcal_en}))
                else $error("sd_dac_driver: X/Z detected on switch outputs");

            // No shoot-through on P side or N side
            assert (!(sw_refp_p && sw_refn_p))
                else $error("sd_dac_driver: P-side shoot-through (sw_refp_p & sw_refn_p)");
            assert (!(sw_refp_n && sw_refn_n))
                else $error("sd_dac_driver: N-side shoot-through (sw_refp_n & sw_refn_n)");

            // No CM short to reference rails
            assert (!(sw_rz_cm && (sw_refp_p || sw_refn_p || sw_refp_n || sw_refn_n)))
                else $error("sd_dac_driver: CM clamp shorted to reference rail");

            // Differential complementarity when driving reference rails
            if (sw_refp_p || sw_refn_p || sw_refp_n || sw_refn_n) begin
                assert ((sw_refp_p == sw_refn_n) && (sw_refn_p == sw_refp_n) &&
                        (sw_refp_p != sw_refn_p))
                    else $error("sd_dac_driver: Reference switches not complementary");
                assert (sw_mcal_en && !sw_rz_cm)
                    else $error("sd_dac_driver: Driving reference while sw_mcal_en=0 or sw_rz_cm=1");
            end

            // Break-before-make check on consecutive cycles when enabled
            if (have_prev && prev_en && !prev_rz_en && prev_dt_en) begin
                assert (!((prev_state == DRV_POS && state == DRV_NEG) ||
                          (prev_state == DRV_NEG && state == DRV_POS)))
                    else $error("sd_dac_driver: Direct polarity flip without BBM deadtime");
            end

            // Safe power-down check
            if (have_prev && !prev_en) begin
                assert (!sw_refp_p && !sw_refn_p && !sw_refp_n && !sw_refn_n &&
                        !sw_mcal_en && sw_rz_cm)
                    else $error("sd_dac_driver: Unsafe state while disabled (!en)");
            end
        end
    end : drv_assert
`endif

endmodule : sd_dac_driver
