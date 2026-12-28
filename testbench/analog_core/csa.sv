//==============================================================================
// Module: csa
// Description: Standard SystemVerilog real-number model of the Charge-Sensitive
//              Amplifier (CSA) for HPGe strip detectors (TSMC 180nm MS G, 3.3 V).
//              Models:
//                - Feedback integration (C_f = 108 fF nominal) with R_f decay
//                - Finite-GBW rise-time pole (GBW_HZ)
//                - Polarity select: 0 = hole (baseline 2.15 V, falling step),
//                                   1 = electron (baseline 1.15 V, rising step)
//                - Pulsed reset (reset_pulse)
//                - Closed-form OTA nonlinearity (apply_ota_nl, A0=6.3e5 = 116 dB)
//                - Optional ENC Gaussian noise (ENABLE_NOISE)
//                - 3.3 V thick-oxide supply headroom clipping
//==============================================================================
module csa #(
    parameter real             CF_F         = 108.0e-15, // Feedback cap (F)
    parameter real             RF_OHM       = 100.0e6,   // Feedback bleed resistor (Ohm)
    parameter real             FS_HZ        = 100.0e6,   // Discrete-time step rate (Hz)
    parameter real             GBW_HZ       = 80.0e6,    // Closed-loop rise-time pole (Hz)
    parameter real             V_BASE_HOLE  = 2.15,      // Hole-collection baseline (V)
    parameter real             V_BASE_ELEC  = 1.15,      // Electron-collection baseline (V)
    parameter real             V_HEADROOM   = 0.30,      // Margin from VDDA/VSSA rails (V)
    parameter real             OTA_A0       = 6.3e5,     // Open-loop DC gain (~116 dB)
    parameter real             OTA_ALPHA2   = 0.0,
    parameter real             OTA_ALPHA3   = 0.0,
    parameter real             OTA_ALPHA5   = 0.0,
    parameter real             ENC_E_RMS    = 0.0,       // Equivalent noise charge (e- rms)
    parameter bit              ENABLE_NOISE = 1'b0,
    parameter longint unsigned NOISE_SEED   = 64'hC5A0_0001_0000_0001
) (
    output real  vout_r,       // Single-ended CSA output voltage (V)
    input  real  i_det_r,      // Detector input current (A, positive magnitude)
    input  logic polarity,     // 0: hole (swing down from 2.15 V), 1: electron (swing up from 1.15 V)
    input  logic reset_pulse,  // Active-high fast feedback reset
    input  logic pd,           // Power-down (active high)
    input  real  vdda_r,       // Analog supply (3.3 V)
    input  real  vssa_r,       // Analog ground (0.0 V)
    input  logic clk           // Simulation step clock (FS_HZ)
);
    timeunit 1ns;
    timeprecision 10ps;

    import analog_rnm_pkg::*;

    // Runtime-tunable parameters for architectural exploration / sweeps
    real             cf_f       = CF_F;
    real             rf_ohm     = RF_OHM;
    real             fs_hz      = FS_HZ;
    real             gbw_hz     = GBW_HZ;
    real             ota_a0     = OTA_A0;
    real             ota_alpha2 = OTA_ALPHA2;
    real             ota_alpha3 = OTA_ALPHA3;
    real             ota_alpha5 = OTA_ALPHA5;
    real             enc_e_rms  = ENC_E_RMS;
    longint unsigned rng_state  = NOISE_SEED;

    // Internal states (relative to baseline)
    real v_ideal_rel;
    real v_bw_rel;

    always_ff @(posedge clk) begin : csa_seq
        real dt, tau_f, decay, dv_charge, alpha_gbw;
        real v_base, v_nl_rel, v_noise, v_abs, v_lo, v_hi;
        real sign_pol, sigma_v_enc;

        v_base   = polarity ? V_BASE_ELEC : V_BASE_HOLE;
        sign_pol = polarity ? 1.0 : -1.0;

        if (pd || reset_pulse || (vdda_r <= vssa_r)) begin
            v_ideal_rel <= 0.0;
            v_bw_rel    <= 0.0;
            vout_r      <= pd ? 0.0 : v_base;
        end else begin
            dt        = 1.0 / fs_hz;
            tau_f     = rf_ohm * cf_f;
            decay     = (tau_f > 0.0) ? $exp(-dt / tau_f) : 0.0;
            dv_charge = (cf_f > 0.0) ? (sign_pol * (i_det_r * dt) / cf_f) : 0.0;

            v_ideal_rel <= v_ideal_rel * decay + dv_charge;

            // Finite-GBW single-pole rise-time filter
            alpha_gbw = 1.0 - $exp(-2.0 * PI * gbw_hz * dt);
            v_bw_rel <= v_bw_rel + alpha_gbw * ((v_ideal_rel * decay + dv_charge) - v_bw_rel);

            // Closed-form OTA compression (nominal 1.0 V CSA swing reference)
            v_nl_rel = apply_ota_nl(v_bw_rel, ota_a0, 1.0,
                                    ota_alpha2, ota_alpha3, ota_alpha5,
                                    1.0, 2.0);

            // Optional ENC Gaussian noise referred to CSA output
            v_noise = 0.0;
            if (ENABLE_NOISE && (enc_e_rms > 0.0) && (cf_f > 0.0)) begin
                sigma_v_enc = (enc_e_rms * Q_E) / cf_f;
                v_noise     = sigma_v_enc * rand_gauss(rng_state);
            end

            v_abs = v_base + v_nl_rel + v_noise;
            v_lo  = vssa_r + V_HEADROOM;
            v_hi  = vdda_r - V_HEADROOM;
            if (v_abs < v_lo) v_abs = v_lo;
            if (v_abs > v_hi) v_abs = v_hi;
            vout_r <= v_abs;
        end
    end : csa_seq

endmodule : csa
