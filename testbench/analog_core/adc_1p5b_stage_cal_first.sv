//==============================================================================
// Module: adc_1p5b_stage_cal_first
// Description: Standard SystemVerilog real-number model of Stage 0 of the
//              pipelined ADC. Extends adc_1p5b_stage_cal with input forcing
//              hooks for reference gain measurement, common-mode offset
//              measurement, and external analog test mode.
//==============================================================================
module adc_1p5b_stage_cal_first #(
    parameter real GAIN_NOMINAL    = 20000.0, // Nominal op-amp DC open-loop gain
    parameter real CAP_MM_INIT     = 0.0,     // Relative capacitor mismatch
    parameter real VOFF1_INIT      = 0.0,     // Lower comparator offset (V)
    parameter real VOFF2_INIT            = 0.0,     // Upper comparator offset (V)
    parameter real STAGE_GAIN_INIT       = 1.9,     // Nominal inter-stage MDAC gain (< 2 for headroom)
    parameter real OTA_GAIN_DROP_DB_INIT = 0.0      // Max OTA gain drop at +/-VREFD swing (dB)
) (
    output logic msb,               // Most-significant decision bit
    output logic lsb,               // Least-significant decision bit
    output real  vop_r,             // Positive analog residue output (V)
    output real  von_r,             // Negative analog residue output (V)
    input  logic clk,               // Sampling clock (samples on negedge)
    input  logic calibrate_stage,   // High to put stage into calibration mode
    input  logic caldac_ctrl,       // 0: inject vth1 (w0); 1: inject vth2 (w2)
    input  logic force_cal_msb,     // Forced sub-ADC MSB during calibration
    input  logic force_cal_lsb,     // Forced sub-ADC LSB during calibration
    input  logic force_cal_refp,    // Force input to +vrefd (gain measurement)
    input  logic force_cal_refn,    // Force input to -vrefd
    input  logic force_cm,          // Force input to differential 0 (offset)
    input  logic adc_testmode,      // Select external analog test input
    input  logic adc_disable_gb,    // High to disable op-amp gain booster
    input  logic pd,                // Power-down (active high)
    input  real  vip_r,             // Positive analog input (V)
    input  real  vin_r,             // Negative analog input (V)
    input  real  vrefp_r,           // Positive reference voltage (V)
    input  real  vrefn_r,           // Negative reference voltage (V)
    input  real  vcmo_r,            // Output common-mode voltage (V)
    input  real  ibias_50u_sink_r,  // Stage bias current (A)
    input  real  adc_test_in_p_r,   // Positive analog test input (V)
    input  real  adc_test_in_n_r,   // Negative analog test input (V)
    input  real  vdda2p5_r,         // Analog supply (V)
    input  real  vddd2p5_r,         // Digital supply (V)
    input  real  vssa_r,            // Analog ground (V)
    input  real  vssd_r             // Digital ground (V)
);
    timeunit 1ns;
    timeprecision 10ps;

    // Runtime-tunable non-idealities (initialized from parameters)
    real voff1            = VOFF1_INIT;
    real voff2            = VOFF2_INIT;
    real cap_mm           = CAP_MM_INIT;
    real stage_gain       = STAGE_GAIN_INIT;
    real a                = GAIN_NOMINAL;
    real ota_gain_drop_db = OTA_GAIN_DROP_DB_INIT;

    // Derived reference and comparator thresholds
    real vrefd_r;
    real vth1;
    real vth2;
    real is_gb_disabled_r;
    real is_powered_down_r;

    // Diagnostic / observability signals
    real vid_r;
    real vod_r;

    always_comb begin
        vrefd_r           = vrefp_r - vrefn_r;
        vth1              = -vrefd_r / 4.0 + voff1;
        vth2              =  vrefd_r / 4.0 + voff2;
        is_gb_disabled_r  = adc_disable_gb ? 1.0 : 0.0;
        is_powered_down_r = pd             ? 1.0 : 0.0;
    end

    function automatic real solve_ota_vod(
        input real vod_ideal,
        input real a0,
        input real g_closed,
        input real drop_db,
        input real vrefd
    );
        real alpha, a_min, v_est, norm_sq, a_eff;
        v_est = vod_ideal / (1.0 + g_closed / a0);
        if (drop_db <= 0.0) begin
            return v_est;
        end
        alpha = 1.0 - (10.0 ** (-drop_db / 20.0));
        a_min = a0 * (1.0 - alpha);
        for (int it = 0; it < 4; it++) begin
            norm_sq = (v_est / vrefd) * (v_est / vrefd);
            if (norm_sq > 1.0) norm_sq = 1.0;
            a_eff = a0 * (1.0 - alpha * norm_sq);
            if (a_eff < a_min) a_eff = a_min;
            v_est = vod_ideal / (1.0 + g_closed / a_eff);
        end
        return v_est;
    endfunction

    always_ff @(negedge clk) begin
        real  vid_next;
        real  vod_ideal;
        real  vod_next;
        logic msb_next;
        logic lsb_next;

        if (pd) begin
            vid_next = 0.0;
            vod_next = 0.0;
            msb_next = 1'b0;
            lsb_next = 1'b0;
        end else begin
            if (calibrate_stage) begin
                // Stage-0 self-calibration mode: inject calDAC & force decision
                vid_next = (caldac_ctrl == 1'b0) ? vth1 : vth2;
                msb_next = force_cal_msb;
                lsb_next = force_cal_lsb;

                case ({force_cal_msb, force_cal_lsb})
                    2'b00: begin
                        vod_ideal = (stage_gain + cap_mm) * vid_next
                                  + (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r;
                    end
                    2'b01: begin
                        vod_ideal = (stage_gain + cap_mm) * vid_next;
                    end
                    default: begin
                        vod_ideal = (stage_gain + cap_mm) * vid_next
                                  - (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r;
                    end
                endcase
            end else begin
                // Input selection for normal / test / ref-gain / CM-offset modes
                if (adc_testmode) begin
                    vid_next = adc_test_in_p_r - adc_test_in_n_r;
                end else if (force_cal_refp) begin
                    vid_next = vrefd_r;
                end else if (force_cal_refn) begin
                    vid_next = -vrefd_r;
                end else if (force_cm) begin
                    vid_next = 0.0;  // Differential zero when common-mode forced
                end else begin
                    vid_next = vip_r - vin_r;
                end

                // Normal 1.5-bit sub-ADC decision & MDAC residue generation
                if (vid_next < vth1) begin
                    msb_next  = 1'b0;
                    lsb_next  = 1'b0;
                    vod_ideal = (stage_gain + cap_mm) * vid_next
                              + (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r;
                end else if (vid_next < vth2) begin
                    msb_next  = 1'b0;
                    lsb_next  = 1'b1;
                    vod_ideal = (stage_gain + cap_mm) * vid_next;
                end else begin
                    msb_next  = 1'b1;
                    lsb_next  = 1'b0;
                    vod_ideal = (stage_gain + cap_mm) * vid_next
                              - (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r;
                end
            end
            vod_next = solve_ota_vod(vod_ideal, a, stage_gain, ota_gain_drop_db, vrefd_r);
        end

        // Clamp residue to differential reference range
        if (vod_next >  vrefd_r) vod_next =  vrefd_r;
        if (vod_next < -vrefd_r) vod_next = -vrefd_r;

        vid_r <= vid_next;
        vod_r <= vod_next;
        msb   <= msb_next;
        lsb   <= lsb_next;
        vop_r <= pd ? 0.0 : (vcmo_r + vod_next / 2.0);
        von_r <= pd ? 0.0 : (vcmo_r - vod_next / 2.0);
    end

endmodule : adc_1p5b_stage_cal_first
