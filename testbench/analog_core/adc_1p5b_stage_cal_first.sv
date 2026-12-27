//==============================================================================
// Module: adc_1p5b_stage_cal_first
// Description: Standard SystemVerilog real-number model of Stage 0 of the
//              pipelined ADC (TSMC 180nm MS G, 3.3 V / 1.8 V, 3.6 V_pp,diff).
//              Includes:
//                - Calibration forcing hooks (vth1/vth2, refp/refn, force_cm)
//                - Mode 1 Sigma-Delta DAC bottom-plate injection (mcal_en, vcal_p/n)
//                - Closed-form OTA nonlinearity (analog_rnm_pkg::apply_ota_nl)
//                - Supply-headroom clipping, adc_disable_gb & bias collapse
//                - Opt-in P1 noise: kT/C, OTA thermal, comparator, aperture jitter
//==============================================================================
module adc_1p5b_stage_cal_first #(
    parameter real             GAIN_NOMINAL         = 20000.0,
    parameter real             CAP_MM_INIT          = 0.0,
    parameter real             VOFF1_INIT           = 0.0,
    parameter real             VOFF2_INIT           = 0.0,
    parameter real             STAGE_GAIN_INIT      = 1.9,
    parameter real             OTA_GAIN_DROP_DB_INIT= 0.0,
    parameter real             OTA_ALPHA2_INIT      = 0.0,
    parameter real             OTA_ALPHA3_INIT      = 0.0,
    parameter real             OTA_ALPHA5_INIT      = 0.0,
    parameter real             V_HEADROOM_INIT      = 0.35,
    parameter real             GB_DROP_FACTOR       = 25.0,
    parameter bit              ENABLE_NOISE         = 1'b0,
    parameter longint unsigned NOISE_SEED           = 64'hA5A5_0001_0000_0001,
    parameter real             CS_F_INIT            = 0.5e-12,
    parameter real             SIGMA_OTA_V_INIT     = 0.0,
    parameter real             SIGMA_CMP_V_INIT     = 0.0,
    parameter real             SIGMA_JITTER_S_INIT  = 0.0
) (
    output logic msb,
    output logic lsb,
    output real  vop_r,
    output real  von_r,
    input  logic clk,
    input  logic calibrate_stage,
    input  logic caldac_ctrl,
    input  logic force_cal_msb,
    input  logic force_cal_lsb,
    input  logic force_cal_refp,
    input  logic force_cal_refn,
    input  logic force_cm,
    input  logic adc_testmode,
    input  logic adc_disable_gb,
    input  logic pd,
    input  real  vip_r,
    input  real  vin_r,
    input  real  vrefp_r,
    input  real  vrefn_r,
    input  real  vcmo_r,
    input  real  ibias_50u_sink_r,
    input  real  adc_test_in_p_r,
    input  real  adc_test_in_n_r,
    input  real  vdda2p5_r,
    input  real  vddd2p5_r,
    input  real  vssa_r,
    input  real  vssd_r,
    // Mode 1 calibration injection & aperture jitter inputs (backward-compatible)
    input  logic mcal_en  = 1'b0,
    input  real  vcal_p_r = 1.65,
    input  real  vcal_n_r = 1.65,
    input  real  dv_dt_r  = 0.0
);
    timeunit 1ns;
    timeprecision 10ps;

    import analog_rnm_pkg::*;

    // Runtime-tunable non-idealities (initialized from parameters)
    real             voff1            = VOFF1_INIT;
    real             voff2            = VOFF2_INIT;
    real             cap_mm           = CAP_MM_INIT;
    real             stage_gain       = STAGE_GAIN_INIT;
    real             a                = GAIN_NOMINAL;
    real             ota_gain_drop_db = OTA_GAIN_DROP_DB_INIT;
    real             ota_alpha2       = OTA_ALPHA2_INIT;
    real             ota_alpha3       = OTA_ALPHA3_INIT;
    real             ota_alpha5       = OTA_ALPHA5_INIT;
    real             v_os_ota         = 0.0;
    real             caldac_err_v     = 0.0;
    real             force_cm_err_v   = 0.0;
    real             v_headroom       = V_HEADROOM_INIT;
    real             cs_f             = CS_F_INIT;
    real             temp_k           = TEMP_K_NOM;
    real             sigma_ota_v      = SIGMA_OTA_V_INIT;
    real             sigma_cmp_v      = SIGMA_CMP_V_INIT;
    real             sigma_jitter_s   = SIGMA_JITTER_S_INIT;
    longint unsigned rng_state        = NOISE_SEED;

    real vrefd_r;
    real vth1, vth2;
    real is_gb_disabled_r;
    real is_powered_down_r;
    real vid_r;
    real vod_r;

    always_comb begin
        vrefd_r           = vrefp_r - vrefn_r;
        vth1              = -vrefd_r / 4.0 + voff1;
        vth2              =  vrefd_r / 4.0 + voff2;
        is_gb_disabled_r  = adc_disable_gb ? 1.0 : 0.0;
        is_powered_down_r = pd             ? 1.0 : 0.0;
    end

    always_ff @(negedge clk) begin
        real  vid_next, vid_cmp;
        real  vod_ideal, vod_next;
        real  a_eff_dc, alpha3_eff, v_clip, v_supply_clip;
        real  sigma_ktc, n_samp, n_ota, n_cmp, n_jit;
        logic msb_next, lsb_next;
        logic bias_ok;

        bias_ok = (ibias_50u_sink_r >= 5.0e-6);

        if (pd || !bias_ok) begin
            vid_next = 0.0;
            vod_next = 0.0;
            msb_next = 1'b0;
            lsb_next = 1'b0;
        end else begin
            // Optional opt-in noise & aperture jitter
            n_samp = 0.0;
            n_ota  = 0.0;
            n_cmp  = 0.0;
            n_jit  = 0.0;
            if (ENABLE_NOISE) begin
                if (cs_f > 0.0) begin
                    sigma_ktc = $sqrt(2.0 * K_B * temp_k / cs_f);
                    n_samp    = sigma_ktc * rand_gauss(rng_state);
                end
                if (sigma_ota_v > 0.0) begin
                    n_ota = sigma_ota_v * rand_gauss(rng_state);
                end
                if (sigma_cmp_v > 0.0) begin
                    n_cmp = sigma_cmp_v * rand_gauss(rng_state);
                end
                if (sigma_jitter_s > 0.0) begin
                    n_jit = dv_dt_r * sigma_jitter_s * rand_gauss(rng_state);
                end
            end

            if (calibrate_stage) begin
                vid_next = ((caldac_ctrl == 1'b0) ? vth1 : vth2) + caldac_err_v;
                msb_next = force_cal_msb;
                lsb_next = force_cal_lsb;

                case ({force_cal_msb, force_cal_lsb})
                    2'b00: begin
                        vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota + n_samp)
                                  + (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r + n_ota;
                    end
                    2'b01: begin
                        vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota + n_samp) + n_ota;
                    end
                    default: begin
                        vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota + n_samp)
                                  - (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r + n_ota;
                    end
                endcase
            end else begin
                if (adc_testmode) begin
                    vid_next = adc_test_in_p_r - adc_test_in_n_r;
                end else if (force_cal_refp) begin
                    vid_next = vrefd_r;
                end else if (force_cal_refn) begin
                    vid_next = -vrefd_r;
                end else if (force_cm) begin
                    vid_next = force_cm_err_v;
                end else if (mcal_en) begin
                    vid_next = vcal_p_r - vcal_n_r;
                end else begin
                    vid_next = vip_r - vin_r;
                end

                vid_next = vid_next + n_samp + n_jit;
                vid_cmp  = vid_next + n_cmp;

                if (vid_cmp < vth1) begin
                    msb_next  = 1'b0;
                    lsb_next  = 1'b0;
                    vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota)
                              + (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r + n_ota;
                end else if (vid_cmp < vth2) begin
                    msb_next  = 1'b0;
                    lsb_next  = 1'b1;
                    vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota) + n_ota;
                end else begin
                    msb_next  = 1'b1;
                    lsb_next  = 1'b0;
                    vod_ideal = (stage_gain + cap_mm) * (vid_next + v_os_ota)
                              - (stage_gain / 2.0 + cap_mm / 2.0) * vrefd_r + n_ota;
                end
            end

            a_eff_dc = adc_disable_gb ? (a / GB_DROP_FACTOR) : a;

            // Supply-headroom differential clip (never wider than +/-vrefd_r)
            v_clip = vrefd_r;
            if ((vdda2p5_r - vssa_r) > 0.0) begin
                v_supply_clip = 2.0 * ((vdda2p5_r - vssa_r) - 2.0 * v_headroom);
                if (v_supply_clip < 0.0)    v_supply_clip = 0.0;
                if (v_supply_clip < v_clip) v_clip        = v_supply_clip;
            end

            if ((ota_alpha2 != 0.0) || (ota_alpha3 != 0.0) || (ota_alpha5 != 0.0)) begin
                vod_next = apply_ota_nl(vod_ideal, a_eff_dc, stage_gain,
                                        ota_alpha2, ota_alpha3, ota_alpha5,
                                        vrefd_r, v_clip);
            end else begin
                vod_next = solve_ota_quad_drop(vod_ideal, a_eff_dc, stage_gain,
                                               ota_gain_drop_db, vrefd_r, v_clip);
            end
        end

        vid_r <= vid_next;
        vod_r <= vod_next;
        msb   <= msb_next;
        lsb   <= lsb_next;
        vop_r <= (pd || !bias_ok) ? 0.0 : (vcmo_r + vod_next / 2.0);
        von_r <= (pd || !bias_ok) ? 0.0 : (vcmo_r - vod_next / 2.0);
    end

endmodule : adc_1p5b_stage_cal_first
