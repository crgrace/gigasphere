//==============================================================================
// Module: adc_1p5b_stage
// Description: Standard SystemVerilog real-number model of an uncalibrated
//              1.5-bit/stage pipelined ADC backend stage.
//              Includes closed-form OTA nonlinearity (apply_ota_nl), supply
//              headroom clipping, adc_disable_gb, power-down, and opt-in P1
//              kT/C + OTA + comparator noise.
//==============================================================================
module adc_1p5b_stage #(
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
    parameter longint unsigned NOISE_SEED           = 64'hA5A5_0003_0000_0001,
    parameter real             CS_F_INIT            = 0.5e-12,
    parameter real             SIGMA_OTA_V_INIT     = 0.0,
    parameter real             SIGMA_CMP_V_INIT     = 0.0
) (
    output logic msb,
    output logic lsb,
    output real  vop_r,
    output real  von_r,
    input  logic clk,
    input  logic adc_disable_gb,
    input  real  vip_r,
    input  real  vin_r,
    input  real  vrefp_r,
    input  real  vrefn_r,
    input  real  vcmo_r,
    input  real  vbias1_r,
    input  real  vbias2_r,
    input  real  vbias3_r,
    input  real  vbias4_r,
    input  real  vbias5_r,
    input  real  vbias6_r,
    input  real  vdda2p5_r,
    input  real  vddd2p5_r,
    input  real  vssa_r,
    input  real  vssd_r,
    input  logic pd = 1'b0
);
    timeunit 1ns;
    timeprecision 10ps;

    import analog_rnm_pkg::*;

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
    real             v_headroom       = V_HEADROOM_INIT;
    real             cs_f             = CS_F_INIT;
    real             temp_k           = TEMP_K_NOM;
    real             sigma_ota_v      = SIGMA_OTA_V_INIT;
    real             sigma_cmp_v      = SIGMA_CMP_V_INIT;
    longint unsigned rng_state        = NOISE_SEED;

    real vrefd_r;
    real vth1, vth2;
    real is_gb_disabled_r;
    real vid_r;
    real vod_r;

    always_comb begin
        vrefd_r          = vrefp_r - vrefn_r;
        vth1             = -vrefd_r / 4.0 + voff1;
        vth2             =  vrefd_r / 4.0 + voff2;
        is_gb_disabled_r = adc_disable_gb ? 1.0 : 0.0;
    end

    always_ff @(negedge clk) begin
        real  vid_next, vid_cmp;
        real  vod_ideal, vod_next;
        real  a_eff_dc, alpha3_eff, v_clip, v_supply_clip;
        real  sigma_ktc, n_samp, n_ota, n_cmp;
        logic msb_next, lsb_next;

        if (pd) begin
            vid_next = 0.0;
            vod_next = 0.0;
            msb_next = 1'b0;
            lsb_next = 1'b0;
        end else begin
            n_samp = 0.0;
            n_ota  = 0.0;
            n_cmp  = 0.0;
            if (ENABLE_NOISE) begin
                if (cs_f > 0.0) begin
                    sigma_ktc = $sqrt(2.0 * K_B * temp_k / cs_f);
                    n_samp    = sigma_ktc * rand_gauss(rng_state);
                end
                if (sigma_ota_v > 0.0) n_ota = sigma_ota_v * rand_gauss(rng_state);
                if (sigma_cmp_v > 0.0) n_cmp = sigma_cmp_v * rand_gauss(rng_state);
            end

            vid_next = (vip_r - vin_r) + n_samp;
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

            a_eff_dc = adc_disable_gb ? (a / GB_DROP_FACTOR) : a;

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
        vop_r <= pd ? 0.0 : (vcmo_r + vod_next / 2.0);
        von_r <= pd ? 0.0 : (vcmo_r - vod_next / 2.0);
    end

endmodule : adc_1p5b_stage
