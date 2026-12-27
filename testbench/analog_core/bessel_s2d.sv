//==============================================================================
// Module: bessel_s2d
// Description: Standard SystemVerilog real-number model of the 4th-order
//              Bessel-Thomson anti-aliasing filter + single-ended-to-
//              differential (S2D) driver (TSMC 180nm MS G, 3.3 V, 3.6 V_pp,diff).
//
//              Exact 4th-order Bessel denominator B4(s) = s^4+10s^3+45s^2+105s+105
//              scaled to exact -3 dB at FC_HZ (scale = 2.11391767), discretized
//              as two cascaded unity-DC-gain bilinear biquads:
//                Section 1: wn1/wc = 1.4301715, Q1 = 0.5219346
//                Section 2: wn2/wc = 1.6033577, Q2 = 0.8055383
//
//              Followed by S2D gain (DIFF_GAIN = 3.6 V/V nominal), closed-form
//              OTA nonlinearity (apply_ota_nl), opt-in input-referred noise,
//              and 3.3 V thick-oxide supply headroom clipping.
//==============================================================================
module bessel_s2d #(
    parameter real             FC_HZ        = 20.0e6,    // Exact -3 dB cutoff (Hz)
    parameter real             FS_HZ        = 100.0e6,   // Sample step rate (Hz)
    parameter real             DIFF_GAIN    = 3.6,       // S2D differential gain (V/V)
    parameter real             V_HEADROOM   = 0.30,      // Rail margin (V)
    parameter real             OTA_A0       = 1000.0,    // S2D open-loop DC gain
    parameter real             OTA_ALPHA2   = 0.0,
    parameter real             OTA_ALPHA3   = 0.0,
    parameter real             OTA_ALPHA5   = 0.0,
    parameter real             SIGMA_V_IN   = 0.0,       // Input-referred RMS noise (V)
    parameter bit              ENABLE_NOISE = 1'b0,
    parameter longint unsigned NOISE_SEED   = 64'hBE55_0004_0000_0001
) (
    output real  vop_r,      // Positive differential output (V)
    output real  von_r,      // Negative differential output (V)
    input  real  vin_r,      // Single-ended CSA input (V)
    input  real  vref_in_r,  // Input baseline reference (e.g., 2.15 V hole / 1.15 V elec)
    input  real  vcmo_r,     // Output common-mode (1.65 V nominal)
    input  logic pd,         // Power-down (active high)
    input  real  vdda_r,     // Analog supply (3.3 V)
    input  real  vssa_r,     // Analog ground (0.0 V)
    input  logic clk         // Step clock (FS_HZ)
);
    timeunit 1ns;
    timeprecision 10ps;

    import analog_rnm_pkg::*;

    // Exact 4th-order Bessel biquad normalized ratios (relative to -3 dB freq)
    localparam real R_WN1 = 1.4301715;
    localparam real Q1    = 0.5219346;
    localparam real R_WN2 = 1.6033577;
    localparam real Q2    = 0.8055383;

    // Runtime-tunable parameters
    real             fc_hz      = FC_HZ;
    real             fs_hz      = FS_HZ;
    real             diff_gain  = DIFF_GAIN;
    real             ota_a0     = OTA_A0;
    real             ota_alpha2 = OTA_ALPHA2;
    real             ota_alpha3 = OTA_ALPHA3;
    real             ota_alpha5 = OTA_ALPHA5;
    real             sigma_v_in = SIGMA_V_IN;
    longint unsigned rng_state  = NOISE_SEED;

    // Biquad Direct-Form I states
    real x1_d1, x1_d2, y1_d1, y1_d2;
    real x2_d1, x2_d2, y2_d1, y2_d2;

    // Compute pre-warped bilinear LPF biquad coefficients (unity DC gain)
    function automatic void calc_biquad(
        input  real f0,
        input  real q,
        input  real fs,
        output real b0,
        output real a1,
        output real a2
    );
        real f_clamped, k, k2, d;
        f_clamped = f0;
        if (f_clamped > 0.45 * fs) f_clamped = 0.45 * fs;
        if (f_clamped < 1.0)       f_clamped = 1.0;
        k  = $tan(PI * f_clamped / fs);
        k2 = k * k;
        d  = 1.0 + (k / q) + k2;
        b0 = k2 / d;
        a1 = 2.0 * (k2 - 1.0) / d;
        a2 = (1.0 - (k / q) + k2) / d;
    endfunction

    always_ff @(posedge clk) begin : bessel_seq
        real b0_1, a1_1, a2_1;
        real b0_2, a1_2, a2_2;
        real x_in, n_in, y1, y2;
        real vod_ideal, vod_nl, v_clip, v_p, v_n, v_lo, v_hi;

        if (pd || (vdda_r <= vssa_r)) begin
            x1_d1 <= 0.0; x1_d2 <= 0.0; y1_d1 <= 0.0; y1_d2 <= 0.0;
            x2_d1 <= 0.0; x2_d2 <= 0.0; y2_d1 <= 0.0; y2_d2 <= 0.0;
            vop_r <= pd ? 0.0 : vcmo_r;
            von_r <= pd ? 0.0 : vcmo_r;
        end else begin
            calc_biquad(fc_hz * R_WN1, Q1, fs_hz, b0_1, a1_1, a2_1);
            calc_biquad(fc_hz * R_WN2, Q2, fs_hz, b0_2, a1_2, a2_2);

            n_in = (ENABLE_NOISE && (sigma_v_in > 0.0)) ? (sigma_v_in * rand_gauss(rng_state)) : 0.0;
            x_in = (vin_r - vref_in_r) + n_in;

            // Section 1
            y1 = b0_1 * (x_in + 2.0 * x1_d1 + x1_d2) - a1_1 * y1_d1 - a2_1 * y1_d2;
            x1_d2 <= x1_d1; x1_d1 <= x_in;
            y1_d2 <= y1_d1; y1_d1 <= y1;

            // Section 2
            y2 = b0_2 * (y1 + 2.0 * x2_d1 + x2_d2) - a1_2 * y2_d1 - a2_2 * y2_d2;
            x2_d2 <= x2_d1; x2_d1 <= y1;
            y2_d2 <= y2_d1; y2_d1 <= y2;

            // Single-ended to differential conversion + optional OTA compression
            vod_ideal = diff_gain * y2;
            v_clip    = 2.0 * ((vdda_r - vssa_r) - 2.0 * V_HEADROOM);
            if (v_clip < 0.0) v_clip = 0.0;

            vod_nl = apply_ota_nl(vod_ideal, ota_a0, diff_gain,
                                  ota_alpha2, ota_alpha3, ota_alpha5,
                                  1.80, v_clip);

            v_p  = vcmo_r + 0.5 * vod_nl;
            v_n  = vcmo_r - 0.5 * vod_nl;
            v_lo = vssa_r + V_HEADROOM;
            v_hi = vdda_r - V_HEADROOM;
            if (v_p < v_lo) v_p = v_lo;
            if (v_p > v_hi) v_p = v_hi;
            if (v_n < v_lo) v_n = v_lo;
            if (v_n > v_hi) v_n = v_hi;

            vop_r <= v_p;
            von_r <= v_n;
        end
    end : bessel_seq

endmodule : bessel_s2d
