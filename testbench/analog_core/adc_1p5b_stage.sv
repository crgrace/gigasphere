//==============================================================================
// Module: adc_1p5b_stage
// Description: Standard SystemVerilog real-number model of an uncalibrated
//              1.5-bit/stage pipelined ADC backend stage.
//              Component non-idealities (op-amp DC gain, capacitor mismatch,
//              comparator offsets) can be set via parameters or overridden
//              at runtime for Monte Carlo verification.
//==============================================================================
module adc_1p5b_stage #(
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
    input  logic adc_disable_gb,    // High to disable op-amp gain booster
    input  real  vip_r,             // Positive analog input (V)
    input  real  vin_r,             // Negative analog input (V)
    input  real  vrefp_r,           // Positive reference voltage (V)
    input  real  vrefn_r,           // Negative reference voltage (V)
    input  real  vcmo_r,            // Output common-mode voltage (V)
    input  real  vbias1_r,          // Op-amp bias voltages (kept for pin compat)
    input  real  vbias2_r,
    input  real  vbias3_r,
    input  real  vbias4_r,
    input  real  vbias5_r,
    input  real  vbias6_r,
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

    // Diagnostic / observability signals
    real vid_r;
    real vod_r;

    always_comb begin
        vrefd_r          = vrefp_r - vrefn_r;
        vth1             = -vrefd_r / 4.0 + voff1;
        vth2             =  vrefd_r / 4.0 + voff2;
        is_gb_disabled_r = adc_disable_gb ? 1.0 : 0.0;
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

        vid_next = vip_r - vin_r;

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
        vod_next = solve_ota_vod(vod_ideal, a, stage_gain, ota_gain_drop_db, vrefd_r);

        // Clamp residue to differential reference range
        if (vod_next >  vrefd_r) vod_next =  vrefd_r;
        if (vod_next < -vrefd_r) vod_next = -vrefd_r;

        vid_r <= vid_next;
        vod_r <= vod_next;
        msb   <= msb_next;
        lsb   <= lsb_next;
        vop_r <= vcmo_r + vod_next / 2.0;
        von_r <= vcmo_r - vod_next / 2.0;
    end

endmodule : adc_1p5b_stage
