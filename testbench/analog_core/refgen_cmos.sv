//==============================================================================
// Module: refgen_cmos
// Description: Standard SystemVerilog real-number model of the CMOS voltage
//              and current reference generator.
//              Nominal outputs (TSMC 180nm MS G, 3.3 V):
//                vrefp=2.55 V (code 221), vrefn=0.75 V (code 65),
//                vcmo=1.65 V (code 143), vcmi=1.65 V (code 143).
//==============================================================================
module refgen_cmos #(
    parameter real LSB          = 0.011538, // ~2.55 V at code 221
    parameter real BGR_CMOS_NOM = 1.20,
    parameter real BGR_BJT_NOM  = 1.20,
    parameter real VDDA_MIN     = 2.70      // Brownout floor for 3.3 V domain
) (
    // Unbuffered reference voltages
    output real        vrefp_unbuffered,
    output real        vrefn_unbuffered,
    output real        vcmo_unbuffered,
    output real        vcmi_unbuffered,
    // Bias currents to ADC/SHA
    output real        ibias_50u_source_bgr,
    output real        ibias_50u_sink_sha0,
    output real        ibias_50u_sink_sha1,
    output real        ibias_50u_sink_adc0,
    output real        ibias_50u_sink_adc1,
    output real        ibias_250u_sink_ref_buffers [1:0],
    // Bias currents to input buffers
    output real        ibias_200u_source_se0,
    output real        ibias_200u_source_se1,
    output real        ibias_200u_source_diff0,
    output real        ibias_200u_source_diff1,
    // Monitors & external resistor
    output real        r_bias_ext,
    output real        vmonitor_out,
    output real        imonitor_out,
    // Currents to BJT refgen
    output real        ibias_200u_source_vdac0,
    output real        ibias_200u_source_vdac1,
    // Currents from BJT refgen
    input  real        ibias_250u_sink_ref_buffers_ext [1:0],
    input  real        ibias_50u_sink_sha0_ext,
    input  real        ibias_50u_sink_sha1_ext,
    input  real        ibias_50u_sink_adc0_ext,
    input  real        ibias_50u_sink_adc1_ext,
    // Reference voltages from BJT refgen
    input  real        vbgr_ext,
    input  real        vrefp_ext,
    input  real        vrefn_ext,
    input  real        vcmi_ext,
    input  real        vcmo_ext,
    input  real        vmonitor5,
    input  real        vmonitor6,
    input  real        vmonitor7,
    // Readback currents
    input  real        imonitor7,
    input  real        i_sha0_readback,
    input  real        i_sha1_readback,
    input  real        i_adc0_readback,
    input  real        i_adc1_readback,
    input  real        i_ref_readback,
    // Digital controls
    input  logic       bgr_select_1p2,
    input  logic [5:0] i_diff_buff_0_cmos_1p2,
    input  logic [5:0] i_diff_buff_1_cmos_1p2,
    input  logic [5:0] i_se_buff_0_cmos_1p2,
    input  logic [5:0] i_se_buff_1_cmos_1p2,
    input  logic       imonitor_enable_1p2,
    input  logic [2:0] imonitor_select_1p2,
    input  logic [1:0] iref_sel_1p2,
    input  logic [7:0] vcmi_ctrl_cmos_1p2,
    input  logic [7:0] vcmo_ctrl_cmos_1p2,
    input  logic       vmonitor_enable_1p2,
    input  logic [2:0] vmonitor_select_1p2,
    input  logic [7:0] vrefn_ctrl_cmos_1p2,
    input  logic [7:0] vrefp_ctrl_cmos_1p2,
    input  logic [2:0] vt_iref_trim_ctrl_1p2,
    input  logic       vt_kickstart_1p2,
    input  real        vdda,
    input  real        vssa
);
    timeunit 1ns;
    timeprecision 10ps;

    real vrefp_internal_r;
    real vrefn_internal_r;
    real vcmo_internal_r;
    real vcmi_internal_r;
    real vbgr_cmos_internal_r;
    real vbgr_bjt_internal_r;
    real vbgr_internal_r;
    real icmos_ref_r;
    real ibuff_readback_r;
    real ibias_50u_sink_sha0_cmos_r;
    real ibias_50u_sink_sha1_cmos_r;
    real ibias_50u_sink_adc0_cmos_r;
    real ibias_50u_sink_adc1_cmos_r;
    real ibias_200u_source_se0_cmos_r;
    real ibias_200u_source_diff0_cmos_r;
    real ibias_200u_source_se1_cmos_r;
    real ibias_200u_source_diff1_cmos_r;
    real ibias_250u_sink_ref_buffers_cmos_r [1:0];
    real using_internal_r;
    real using_external_r;
    real using_plan_b_r;

    always_comb begin : bias_voltages
        vrefp_internal_r     = LSB * real'(vrefp_ctrl_cmos_1p2);
        vrefn_internal_r     = LSB * real'(vrefn_ctrl_cmos_1p2);
        vcmo_internal_r      = LSB * real'(vcmo_ctrl_cmos_1p2);
        vcmi_internal_r      = LSB * real'(vcmi_ctrl_cmos_1p2);
        vbgr_bjt_internal_r  = BGR_BJT_NOM;
        vbgr_cmos_internal_r = vt_kickstart_1p2 ? vdda : BGR_CMOS_NOM;
        vbgr_internal_r      = bgr_select_1p2 ? vbgr_cmos_internal_r : vbgr_bjt_internal_r;

        if (vdda < VDDA_MIN) begin
            vrefp_unbuffered = 0.0;
            vrefn_unbuffered = 0.0;
            vcmo_unbuffered  = 0.0;
            vcmi_unbuffered  = 0.0;
        end else if (bgr_select_1p2) begin
            vrefp_unbuffered = vrefp_internal_r;
            vrefn_unbuffered = vrefn_internal_r;
            vcmo_unbuffered  = vcmo_internal_r;
            vcmi_unbuffered  = vcmi_internal_r;
        end else begin
            vrefp_unbuffered = vrefp_ext;
            vrefn_unbuffered = vrefn_ext;
            vcmo_unbuffered  = vcmo_ext;
            vcmi_unbuffered  = vcmi_ext;
        end
    end

    always_comb begin : bias_currents
        icmos_ref_r = 35e-6 + (5e-6 * real'(vt_iref_trim_ctrl_1p2));

        ibias_50u_sink_sha0_cmos_r          = icmos_ref_r;
        ibias_50u_sink_sha1_cmos_r          = icmos_ref_r;
        ibias_50u_sink_adc0_cmos_r          = icmos_ref_r;
        ibias_50u_sink_adc1_cmos_r          = icmos_ref_r;
        ibias_250u_sink_ref_buffers_cmos_r[0] = 5.0 * icmos_ref_r;
        ibias_250u_sink_ref_buffers_cmos_r[1] = 5.0 * icmos_ref_r;

        ibias_200u_source_se0_cmos_r   = 512e-6 - (real'(i_se_buff_0_cmos_1p2)   * 8e-6);
        ibias_200u_source_diff0_cmos_r = 512e-6 - (real'(i_diff_buff_0_cmos_1p2) * 8e-6);
        ibias_200u_source_se1_cmos_r   = 512e-6 - (real'(i_se_buff_1_cmos_1p2)   * 8e-6);
        ibias_200u_source_diff1_cmos_r = 512e-6 - (real'(i_diff_buff_1_cmos_1p2) * 8e-6);

        ibias_200u_source_se0   = ibias_200u_source_se0_cmos_r;
        ibias_200u_source_se1   = ibias_200u_source_se1_cmos_r;
        ibias_200u_source_diff0 = ibias_200u_source_diff0_cmos_r;
        ibias_200u_source_diff1 = ibias_200u_source_diff1_cmos_r;
        ibias_50u_source_bgr    = 0.0;
        ibias_200u_source_vdac0 = 200e-6;
        ibias_200u_source_vdac1 = 200e-6;
        r_bias_ext              = 0.0;

        if (iref_sel_1p2 == 2'b00) begin
            ibias_50u_sink_sha0            = ibias_50u_sink_sha0_ext;
            ibias_50u_sink_sha1            = ibias_50u_sink_sha1_ext;
            ibias_50u_sink_adc0            = ibias_50u_sink_adc0_ext;
            ibias_50u_sink_adc1            = ibias_50u_sink_adc1_ext;
            ibias_250u_sink_ref_buffers[0] = ibias_250u_sink_ref_buffers_ext[0];
            ibias_250u_sink_ref_buffers[1] = ibias_250u_sink_ref_buffers_ext[1];
        end else begin
            ibias_50u_sink_sha0            = ibias_50u_sink_sha0_cmos_r;
            ibias_50u_sink_sha1            = ibias_50u_sink_sha1_cmos_r;
            ibias_50u_sink_adc0            = ibias_50u_sink_adc0_cmos_r;
            ibias_50u_sink_adc1            = ibias_50u_sink_adc1_cmos_r;
            ibias_250u_sink_ref_buffers[0] = ibias_250u_sink_ref_buffers_cmos_r[0];
            ibias_250u_sink_ref_buffers[1] = ibias_250u_sink_ref_buffers_cmos_r[1];
        end

        using_internal_r = 0.0;
        using_external_r = 0.0;
        using_plan_b_r   = 0.0;
        case (iref_sel_1p2)
            2'b01:   using_internal_r = 1.0;
            2'b10:   using_external_r = 1.0;
            2'b11:   using_plan_b_r   = 1.0;
            default: ;
        endcase
    end

    always_comb begin : monitor
        ibuff_readback_r = 195e-6;

        if (vmonitor_enable_1p2) begin
            case (vmonitor_select_1p2)
                3'b000:  vmonitor_out = vbgr_internal_r;
                3'b001:  vmonitor_out = vcmi_unbuffered;
                3'b010:  vmonitor_out = vcmo_unbuffered;
                3'b011:  vmonitor_out = vrefp_unbuffered;
                3'b100:  vmonitor_out = vrefn_unbuffered;
                3'b101:  vmonitor_out = vmonitor5;
                3'b110:  vmonitor_out = vmonitor6;
                default: vmonitor_out = vmonitor7;
            endcase
        end else begin
            vmonitor_out = 0.0;
        end

        if (imonitor_enable_1p2) begin
            case (imonitor_select_1p2)
                3'b000:  imonitor_out = icmos_ref_r;
                3'b001:  imonitor_out = i_sha0_readback;
                3'b010:  imonitor_out = i_adc0_readback;
                3'b011:  imonitor_out = i_sha1_readback;
                3'b100:  imonitor_out = i_adc1_readback;
                3'b101:  imonitor_out = ibuff_readback_r;
                3'b110:  imonitor_out = i_ref_readback;
                default: imonitor_out = imonitor7;
            endcase
        end else begin
            imonitor_out = 0.0;
        end
    end

endmodule : refgen_cmos
