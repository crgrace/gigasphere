//==============================================================================
// Module: adc_2b_flash
// Description: Standard SystemVerilog real-number model of the Stage-18 2-bit
//              flash backend ADC for the 17-stage MDAC + 2b flash pipeline.
//              Includes opt-in comparator thermal noise and metastability window.
//==============================================================================
module adc_2b_flash #(
    parameter real             VOFF0_INIT       = 0.0,
    parameter real             VOFF1_INIT       = 0.0,
    parameter real             VOFF2_INIT       = 0.0,
    parameter bit              ENABLE_NOISE     = 1'b0,
    parameter longint unsigned NOISE_SEED       = 64'hF1A5_0018_0000_0001,
    parameter real             SIGMA_CMP_V_INIT = 0.0,
    parameter real             V_META_INIT      = 0.0
) (
    output logic msb,
    output logic lsb,
    input  logic clk,
    input  logic pd,
    input  real  vip_r,
    input  real  vin_r,
    input  real  vrefp_r,
    input  real  vrefn_r,
    input  real  vcmo_r,
    input  real  vdda2p5_r,
    input  real  vddd2p5_r,
    input  real  vssa_r,
    input  real  vssd_r
);
    timeunit 1ns;
    timeprecision 10ps;

    import analog_rnm_pkg::*;

    real             voff0       = VOFF0_INIT;
    real             voff1       = VOFF1_INIT;
    real             voff2       = VOFF2_INIT;
    real             sigma_cmp_v = SIGMA_CMP_V_INIT;
    real             v_meta      = V_META_INIT;
    longint unsigned rng_state   = NOISE_SEED;

    real vrefd_r;
    real vth0, vth1, vth2;
    real vid_r;
    real is_powered_down_r;

    always_comb begin
        vrefd_r           = vrefp_r - vrefn_r;
        vth0              = -vrefd_r / 2.0 + voff0;
        vth1              =  0.0           + voff1;
        vth2              =  vrefd_r / 2.0 + voff2;
        is_powered_down_r = pd ? 1.0 : 0.0;
    end

    function automatic real rabs_local(input real x);
        return (x < 0.0) ? -x : x;
    endfunction

    always_ff @(negedge clk) begin
        real  vid_next, vid_cmp;
        logic msb_next, lsb_next;
        logic meta_hit;

        if (pd) begin
            vid_next = 0.0;
            msb_next = 1'b0;
            lsb_next = 1'b0;
        end else begin
            vid_next = vip_r - vin_r;
            vid_cmp  = vid_next;
            if (ENABLE_NOISE && (sigma_cmp_v > 0.0)) begin
                vid_cmp = vid_cmp + sigma_cmp_v * rand_gauss(rng_state);
            end

            meta_hit = (v_meta > 0.0) &&
                       ((rabs_local(vid_cmp - vth0) < v_meta) ||
                        (rabs_local(vid_cmp - vth1) < v_meta) ||
                        (rabs_local(vid_cmp - vth2) < v_meta));

            if (meta_hit) begin
                // Metastable resolution: unbiased random tie-break on decision
                if (rand_uniform01(rng_state) < 0.5) begin
                    msb_next = msb;
                    lsb_next = lsb;
                end else if (vid_cmp < vth0) begin
                    msb_next = 1'b0; lsb_next = 1'b0;
                end else if (vid_cmp < vth1) begin
                    msb_next = 1'b0; lsb_next = 1'b1;
                end else if (vid_cmp < vth2) begin
                    msb_next = 1'b1; lsb_next = 1'b0;
                end else begin
                    msb_next = 1'b1; lsb_next = 1'b1;
                end
            end else if (vid_cmp < vth0) begin
                msb_next = 1'b0; lsb_next = 1'b0;
            end else if (vid_cmp < vth1) begin
                msb_next = 1'b0; lsb_next = 1'b1;
            end else if (vid_cmp < vth2) begin
                msb_next = 1'b1; lsb_next = 1'b0;
            end else begin
                msb_next = 1'b1; lsb_next = 1'b1;
            end
        end

        vid_r <= vid_next;
        msb   <= msb_next;
        lsb   <= lsb_next;
    end

endmodule : adc_2b_flash
