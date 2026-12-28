//==============================================================================
// Module: adc_core_18stg_rnm
// Description: SystemVerilog Real-Number Model (RNM) matching the TSMC 180 nm
//              GigaSphere 18-stage hybrid pipelined ADC core:
//                - STG 0..7  : 1.5-bit calibrated (G = 1.9, +/-Vref/4 4:1 comp,
//                              cal_vcm hook active even when calibrate_stage=1,
//                              quadratic or SPICE alpha2/alpha4 OTA compression)
//                - STG 8..16 : 1.5-bit uncalibrated ruler (G = 2.0 or BACKEND_GAIN)
//                - STG 17    : stage_last 2-bit flash ({-Vref/2, 0, +Vref/2})
//==============================================================================
module adc_core_18stg_rnm #(
    parameter int  NUM_STAGES      = 18,
    parameter int  NUM_CAL_STAGES  = 8,
    parameter real FRONTEND_GAIN   = 1.9,
    parameter real BACKEND_GAIN    = 2.0,
    parameter real OTA_A0_INIT     = 2564.0,
    parameter real OTA_DROP_DB     = 0.0,
    parameter real OTA_ALPHA2      = 0.0,
    parameter real OTA_ALPHA4      = 0.0,
    parameter bit  USE_POLY_ALPHA  = 1'b0
) (
    output logic [0:NUM_STAGES-1]     msb,
    output logic [0:NUM_STAGES-1]     lsb,
    output logic                      clk1,
    output logic                      clk2,
    input  logic                      clk_adc,
    input  logic [0:NUM_CAL_STAGES-1] calibrate_stage,
    input  logic                      cal_vcm,
    input  logic                      caldac_ctrl,
    input  logic                      force_cal_msb,
    input  logic                      force_cal_lsb,
    input  logic                      force_cm,
    input  real                       vip_r,
    input  real                       vin_r,
    input  real                       vrefp_r,
    input  real                       vrefn_r,
    input  real                       vcmo_r
);
    timeunit 1ns;
    timeprecision 10ps;

    real vop_r [0:NUM_STAGES];
    real von_r [0:NUM_STAGES];

    // Runtime-tunable non-idealities per stage
    real cap_mm    [0:NUM_STAGES-1];
    real voff1     [0:NUM_STAGES-1];
    real voff2     [0:NUM_STAGES-1];
    real stage_a0  [0:NUM_STAGES-1];
    real drop_db   [0:NUM_STAGES-1];
    real alpha2    [0:NUM_STAGES-1];
    real alpha4    [0:NUM_STAGES-1];
    real vrefd_r;
    real input_off = 0.0;

    assign #1 clk1 =  clk_adc;
    assign #1 clk2 = ~clk_adc;

    initial begin
        for (int s = 0; s < NUM_STAGES; s++) begin
            cap_mm[s]   = 0.0;
            voff1[s]    = 0.0;
            voff2[s]    = 0.0;
            stage_a0[s] = OTA_A0_INIT;
            drop_db[s]  = OTA_DROP_DB;
            alpha2[s]   = OTA_ALPHA2;
            alpha4[s]   = OTA_ALPHA4;
        end
    end

    always_comb begin
        vrefd_r  = vrefp_r - vrefn_r;
        vop_r[0] = vip_r;
        von_r[0] = vin_r;
    end

    function automatic real solve_vod_180(
        input real vod_ideal,
        input real a0,
        input real g_cl,
        input real d_db,
        input real a2,
        input real a4,
        input real vrefd
    );
        real v, yn, a_eff, al;
        v = vod_ideal / (1.0 + g_cl / a0);
        if (!USE_POLY_ALPHA && (d_db <= 0.0)) return v;
        if (USE_POLY_ALPHA && (a2 == 0.0) && (a4 == 0.0)) return v;
        al = 1.0 - (10.0 ** (-d_db / 20.0));
        for (int it = 0; it < 12; it++) begin
            yn = v / vrefd;
            if (yn >  1.0) yn =  1.0;
            if (yn < -1.0) yn = -1.0;
            if (USE_POLY_ALPHA) begin
                a_eff = a0 * (1.0 + a2 * yn * yn + a4 * yn * yn * yn * yn);
            end else begin
                a_eff = a0 * (1.0 - al * yn * yn);
            end
            if (a_eff < 0.05 * a0) a_eff = 0.05 * a0;
            v = vod_ideal / (1.0 + g_cl / a_eff);
        end
        return v;
    endfunction

    genvar i;
    generate
        for (i = 0; i < NUM_STAGES; i++) begin : gen_stg
            logic sclk;
            assign sclk = (i % 2 == 0) ? clk1 : clk2;

            if (i < NUM_STAGES - 1) begin : gen_1p5b
                logic cal_en_i;
                if (i < NUM_CAL_STAGES) begin : gen_cal_en_on
                    assign cal_en_i = calibrate_stage[i];
                end else begin : gen_cal_en_off
                    assign cal_en_i = 1'b0;
                end
                always_ff @(negedge sclk) begin
                    real  vid, vod_ideal, vod_next, g_s, vth1, vth2;
                    logic m_n, l_n;
                    g_s  = (i < NUM_CAL_STAGES) ? FRONTEND_GAIN : BACKEND_GAIN;
                    vth1 = -vrefd_r / 4.0 + voff1[i];
                    vth2 =  vrefd_r / 4.0 + voff2[i];

                    if (cal_en_i) begin
                        // Audit fix: cal_vcm OR force_cm samples 0 V even while calibrate_stage==1
                        if (cal_vcm || (i == 0 && force_cm)) begin
                            vid = (i == 0) ? input_off : 0.0;
                        end else begin
                            vid = caldac_ctrl ? vth2 : vth1;
                        end
                        m_n = force_cal_msb;
                        l_n = force_cal_lsb;
                    end else begin
                        if ((i == 0) && force_cm) begin
                            vid = input_off;
                        end else begin
                            vid = (vop_r[i] - von_r[i]) + ((i == 0) ? input_off : 0.0);
                        end
                        if (vid < vth1) begin
                            m_n = 1'b0; l_n = 1'b0;
                        end else if (vid < vth2) begin
                            m_n = 1'b0; l_n = 1'b1;
                        end else begin
                            m_n = 1'b1; l_n = 1'b0;
                        end
                    end

                    unique case ({m_n, l_n})
                        2'b00:   vod_ideal = (g_s + cap_mm[i]) * vid + 0.5 * (g_s + cap_mm[i]) * vrefd_r;
                        2'b01:   vod_ideal = (g_s + cap_mm[i]) * vid;
                        default: vod_ideal = (g_s + cap_mm[i]) * vid - 0.5 * (g_s + cap_mm[i]) * vrefd_r;
                    endcase

                    vod_next = solve_vod_180(vod_ideal, stage_a0[i], g_s, drop_db[i], alpha2[i], alpha4[i], vrefd_r);
                    if (vod_next >  vrefd_r) vod_next =  vrefd_r;
                    if (vod_next < -vrefd_r) vod_next = -vrefd_r;

                    msb[i]     <= m_n;
                    lsb[i]     <= l_n;
                    vop_r[i+1] <= vcmo_r + 0.5 * vod_next;
                    von_r[i+1] <= vcmo_r - 0.5 * vod_next;
                end
            end else begin : gen_flash_last
                // stage_last 2-bit flash: {-Vref/2, 0, +Vref/2} -> {00, 01, 10, 11}
                always_ff @(negedge sclk) begin
                    real vid;
                    vid = vop_r[i] - von_r[i];
                    if (vid < -0.5 * vrefd_r) begin
                        msb[i] <= 1'b0; lsb[i] <= 1'b0;
                    end else if (vid < 0.0) begin
                        msb[i] <= 1'b0; lsb[i] <= 1'b1;
                    end else if (vid < 0.5 * vrefd_r) begin
                        msb[i] <= 1'b1; lsb[i] <= 1'b0;
                    end else begin
                        msb[i] <= 1'b1; lsb[i] <= 1'b1;
                    end
                    vop_r[i+1] <= vcmo_r;
                    von_r[i+1] <= vcmo_r;
                end
            end
        end
    endgenerate

endmodule : adc_core_18stg_rnm
