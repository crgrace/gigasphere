//==============================================================================
// Package: analog_rnm_pkg
// Description: Shared physical constants, PVT corner enums, seedable
//              deterministic PRNG / Gaussian noise generators, and closed-form
//              OTA nonlinearity helper for GigaSphere SystemVerilog RNM models.
//              100% IEEE 1800 `real` compatible (Verilator 5.x & Questa/ModelSim).
//==============================================================================
package analog_rnm_pkg;
    timeunit 1ns;
    timeprecision 10ps;

    //--------------------------------------------------------------------------
    // Physical Constants (SI units)
    //--------------------------------------------------------------------------
    localparam real K_B        = 1.380649e-23;      // Boltzmann constant (J/K)
    localparam real Q_E        = 1.602176634e-19;   // Elementary charge (C)
    localparam real TEMP_K_NOM = 300.0;             // Nominal temperature (K)
    localparam real PI         = 3.141592653589793;

    //--------------------------------------------------------------------------
    // TSMC 180nm MS G Nominal Rails & PVT Corner Definition
    //--------------------------------------------------------------------------
    localparam real RNM_VDDA_NOM  = 3.30;
    localparam real RNM_VDDD_NOM  = 1.80;
    localparam real RNM_VREFP_NOM = 2.55;
    localparam real RNM_VREFN_NOM = 0.75;
    localparam real RNM_VCMO_NOM  = 1.65;
    localparam real RNM_VREFD_NOM = 1.80; // 3.6 V_pp,diff

    typedef enum logic [2:0] {
        CORNER_TT = 3'd0,
        CORNER_SS = 3'd1,
        CORNER_FF = 3'd2,
        CORNER_SF = 3'd3,
        CORNER_FS = 3'd4
    } pvt_corner_e;

    typedef struct {
        pvt_corner_e corner;
        real         temp_k;
        real         vdda_v;
        real         vddd_v;
        real         cap_scale;
        real         res_scale;
        real         ota_gain_scale;
    } pvt_cfg_t;

    //--------------------------------------------------------------------------
    // Deterministic xorshift64 PRNG & Box-Muller Gaussian Generator
    //--------------------------------------------------------------------------
    function automatic longint unsigned next_xorshift64(
        inout longint unsigned state
    );
        if (state == 64'd0) state = 64'h9E37_79B9_7F4A_7C15;
        state ^= (state << 13);
        state ^= (state >> 7);
        state ^= (state << 17);
        return state;
    endfunction

    function automatic real rand_uniform01(
        inout longint unsigned state
    );
        longint unsigned v;
        v = next_xorshift64(state);
        // 53-bit mantissa precision mapped into (0, 1) excluding exact 0
        return (real'(v >> 11) + 0.5) / 9007199254740992.0;
    endfunction

    function automatic real rand_gauss(
        inout longint unsigned state
    );
        real u1, u2;
        u1 = rand_uniform01(state);
        u2 = rand_uniform01(state);
        if (u1 < 1.0e-15) u1 = 1.0e-15;
        return $sqrt(-2.0 * $ln(u1)) * $cos(2.0 * PI * u2);
    endfunction

    //--------------------------------------------------------------------------
    // Closed-Form OTA Nonlinearity Model (Replaces Iterative Fixed-Point Loop)
    //
    //   1. Linear closed-loop gain error:
    //        v_lin = vod_ideal / (1 + G / A0)
    //   2. First-order Taylor expansion of swing-dependent open-loop gain
    //      A(x) = A0 / (1 + alpha2*x^2 + alpha3*x^3 + alpha5*x^5)
    //      where x = v_lin / vrefd:
    //        v_out = v_lin - vrefd * ((G/A0) / (1 + G/A0)) * (a2*x^2 + a3*x^3 + a5*x^5)
    //   3. Symmetrical clip to [-v_clip_abs, +v_clip_abs] (min of VREFD & headroom)
    //--------------------------------------------------------------------------
    function automatic real drop_db_to_alpha3(input real drop_db);
        if (drop_db <= 0.0) begin
            return 0.0;
        end
        return 1.0 - (10.0 ** (-drop_db / 20.0));
    endfunction

    function automatic real solve_ota_quad_drop(
        input real vod_ideal,
        input real a0,
        input real g_closed,
        input real drop_db,
        input real vrefd,
        input real v_clip_abs
    );
        real alpha, a_min, v_est, norm_sq, a_eff;
        v_est = vod_ideal / (1.0 + g_closed / a0);
        if (drop_db > 0.0) begin
            alpha = 1.0 - (10.0 ** (-drop_db / 20.0));
            a_min = a0 * (1.0 - alpha);
            for (int it = 0; it < 4; it++) begin
                norm_sq = (v_est / vrefd) * (v_est / vrefd);
                if (norm_sq > 1.0) norm_sq = 1.0;
                a_eff = a0 * (1.0 - alpha * norm_sq);
                if (a_eff < a_min) a_eff = a_min;
                v_est = vod_ideal / (1.0 + g_closed / a_eff);
            end
        end
        if (v_est >  v_clip_abs) v_est =  v_clip_abs;
        if (v_est < -v_clip_abs) v_est = -v_clip_abs;
        return v_est;
    endfunction

    function automatic real apply_ota_nl(
        input real vod_ideal,
        input real a0,
        input real g_closed,
        input real alpha2,
        input real alpha3,
        input real alpha5,
        input real vrefd,
        input real v_clip_abs
    );
        real g_over_a, v_lin, x, x2, x3, x5, err_scale, v_out;
        real safe_vrefd;
        safe_vrefd = (vrefd > 1.0e-6) ? vrefd : 1.0;
        g_over_a   = (a0 > 1.0) ? (g_closed / a0) : 1.0;
        v_lin      = vod_ideal / (1.0 + g_over_a);

        if ((alpha2 != 0.0) || (alpha3 != 0.0) || (alpha5 != 0.0)) begin
            x  = v_lin / safe_vrefd;
            if (x >  1.5) x =  1.5;
            if (x < -1.5) x = -1.5;
            x2 = x * x;
            x3 = x2 * x;
            x5 = x3 * x2;
            err_scale = g_over_a / (1.0 + g_over_a);
            v_out     = v_lin - safe_vrefd * err_scale * (alpha2 * x2 + alpha3 * x3 + alpha5 * x5);
        end else begin
            v_out = v_lin;
        end

        if (v_out >  v_clip_abs) v_out =  v_clip_abs;
        if (v_out < -v_clip_abs) v_out = -v_clip_abs;
        return v_out;
    endfunction

endpackage : analog_rnm_pkg
