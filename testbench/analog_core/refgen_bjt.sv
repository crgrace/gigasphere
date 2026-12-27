//==============================================================================
// Module: refgen_bjt
// Description: Standard SystemVerilog real-number model of the BJT-based
//              reference generator.
//              Nominal outputs (TSMC 180nm MS G, 3.3 V):
//                vrefp=2.55 V (250/2'b01), vrefn=0.75 V (56/2'b00),
//                vcmo=1.65 V (169/2'b00), vcmi=1.65 V (169/2'b00).
//==============================================================================
module refgen_bjt #(
    parameter real VBASE_NOM = 2.354,
    parameter real VDDA_MIN  = 2.70
) (
    // Unbuffered reference voltages
    output real         vrefn_bjt_ext,
    output real         vrefp_bjt_ext,
    output real         vcmi_bjt_ext,
    output real         vcmo_bjt_ext,
    // Bias currents to input buffers
    output real         ibias_200u_source_bjt_ibuff1,
    output real         ibias_200u_source_bjt_ibuff0,
    // Internal DAC bias
    output real         ibias_200u_source_bjt_vdac1,
    output real         ibias_200u_source_bjt_vdac0,
    // Bias currents to ADC/SHA
    output real         ibias_50u_sink_adc1_bjt_ext,
    output real         ibias_50u_sink_adc0_bjt_ext,
    output real         ibias_50u_sink_sha1_bjt_ext,
    output real         ibias_50u_sink_sha0_bjt_ext,
    output real         ibias_250u_sink_refbuffers_bjt_ext [1:0],
    // Decoupling
    output real         vbgr_bjt_ext,
    output real         vref_bjt_ext,
    // Monitor outputs
    output real         voltage_monitor,
    output real         isink_monitor,
    output real         isource_monitor,
    output real         vref_ext,
    // Input controls
    input  logic        external_bgr,
    input  logic [7:0]  i_diff_buff_0_ctrl,
    input  logic [7:0]  i_diff_buff_1_ctrl,
    input  logic [7:0]  i_vdac_0_ctrl,
    input  logic [7:0]  i_vdac_1_ctrl,
    input  logic [15:0] ref_monitor,
    input  logic [11:0] ref_powerdown,
    input  logic [7:0]  vcmi_ctrl,
    input  logic [1:0]  vcmi_offset,
    input  logic [7:0]  vcmo_ctrl,
    input  logic [1:0]  vcmo_offset,
    input  logic [7:0]  vrefn_ctrl,
    input  logic [1:0]  vrefn_offset,
    input  logic [7:0]  vrefp_ctrl,
    input  logic [1:0]  vrefp_offset,
    // Supplies & optional external bandgap input
    input  real         vdda2p5,
    input  real         vsub,
    input  real         vbgr_ext_in = 1.20
);
    timeunit 1ns;
    timeprecision 10ps;

    function automatic real offset_current(input logic [1:0] sel);
        case (sel)
            2'b00:   return 9.6e-12;
            2'b01:   return 6.3e-6;
            2'b10:   return 9.5e-6;
            default: return 12.6e-6;
        endcase
    endfunction

    real ioffset_vrefp_r;
    real ioffset_vrefn_r;
    real ioffset_vcmo_r;
    real ioffset_vcmi_r;
    real idac_vrefn_r;
    real idac_vrefp_r;
    real idac_vcmo_r;
    real idac_vcmi_r;
    real i_vdac_0_r;
    real i_vdac_1_r;
    real aux1, aux2, aux3;

    always_comb begin
        aux1 = 0.0;
        aux2 = 0.0;
        aux3 = 0.0;

        ioffset_vrefp_r = offset_current(vrefp_offset);
        ioffset_vrefn_r = offset_current(vrefn_offset);
        ioffset_vcmi_r  = offset_current(vcmi_offset);
        ioffset_vcmo_r  = offset_current(vcmo_offset);

        idac_vrefn_r = 0.2e-6 * real'(257 - int'(vrefn_ctrl));
        idac_vrefp_r = 0.2e-6 * real'(257 - int'(vrefp_ctrl));
        idac_vcmi_r  = 0.2e-6 * real'(257 - int'(vcmi_ctrl));
        idac_vcmo_r  = 0.2e-6 * real'(257 - int'(vcmo_ctrl));

        vref_bjt_ext  = (ref_powerdown[0] || (vdda2p5 < VDDA_MIN)) ? 0.0 : 0.25;
        vrefn_bjt_ext = (ref_powerdown[1] || (vdda2p5 < VDDA_MIN)) ? 0.0 : (VBASE_NOM + (ioffset_vrefn_r - idac_vrefn_r) * 40e3);
        vrefp_bjt_ext = (ref_powerdown[2] || (vdda2p5 < VDDA_MIN)) ? 0.0 : (VBASE_NOM + (ioffset_vrefp_r - idac_vrefp_r) * 40e3);
        vcmi_bjt_ext  = (ref_powerdown[3] || (vdda2p5 < VDDA_MIN)) ? 0.0 : (VBASE_NOM + (ioffset_vcmi_r  - idac_vcmi_r)  * 40e3);
        vcmo_bjt_ext  = (ref_powerdown[4] || (vdda2p5 < VDDA_MIN)) ? 0.0 : (VBASE_NOM + (ioffset_vcmo_r  - idac_vcmo_r)  * 40e3);

        ibias_200u_source_bjt_ibuff1 = ref_powerdown[5] ? 0.0 : -(0.2e-6 * real'(257 - int'(i_diff_buff_1_ctrl)));
        ibias_200u_source_bjt_ibuff0 = ref_powerdown[6] ? 0.0 : -(0.2e-6 * real'(257 - int'(i_diff_buff_0_ctrl)));
        i_vdac_0_r                   = ref_powerdown[7] ? 0.0 : -(0.2e-6 * real'(257 - int'(i_vdac_0_ctrl)));
        i_vdac_1_r                   = ref_powerdown[8] ? 0.0 : -(0.2e-6 * real'(257 - int'(i_vdac_1_ctrl)));

        ibias_200u_source_bjt_vdac0 = i_vdac_0_r;
        ibias_200u_source_bjt_vdac1 = i_vdac_1_r;

        if (ref_powerdown[9]) begin
            ibias_50u_sink_adc1_bjt_ext = 0.0;
            ibias_50u_sink_adc0_bjt_ext = 0.0;
            ibias_50u_sink_sha1_bjt_ext = 0.0;
            ibias_50u_sink_sha0_bjt_ext = 0.0;
        end else begin
            ibias_50u_sink_adc1_bjt_ext = 50e-6;
            ibias_50u_sink_adc0_bjt_ext = 50e-6;
            ibias_50u_sink_sha1_bjt_ext = 50e-6;
            ibias_50u_sink_sha0_bjt_ext = 50e-6;
        end

        if (ref_powerdown[10]) begin
            ibias_250u_sink_refbuffers_bjt_ext[1] = 0.0;
            ibias_250u_sink_refbuffers_bjt_ext[0] = 0.0;
        end else begin
            ibias_250u_sink_refbuffers_bjt_ext[1] = 250e-6;
            ibias_250u_sink_refbuffers_bjt_ext[0] = 250e-6;
        end

        vbgr_bjt_ext = (vdda2p5 < VDDA_MIN) ? 0.0 : (external_bgr ? vbgr_ext_in : 1.20);
        vref_ext     = vref_bjt_ext;

        // Monitor muxing
        if (ref_monitor[0])  aux2 = 250e-6;
        if (ref_monitor[1])  aux1 = vrefn_bjt_ext;
        if (ref_monitor[2])  aux1 = vrefp_bjt_ext;
        if (ref_monitor[3])  aux1 = vcmo_bjt_ext;
        if (ref_monitor[4])  aux1 = vcmi_bjt_ext;
        if (ref_monitor[5])  aux3 = ibias_200u_source_bjt_ibuff1;
        if (ref_monitor[6])  aux3 = ibias_200u_source_bjt_ibuff0;
        if (ref_monitor[7])  aux3 = i_vdac_1_r;
        if (ref_monitor[8])  aux3 = i_vdac_0_r;
        if (ref_monitor[9])  aux2 = ibias_50u_sink_adc1_bjt_ext;
        if (ref_monitor[10]) aux2 = ibias_50u_sink_adc0_bjt_ext;
        if (ref_monitor[11]) aux2 = ibias_50u_sink_sha1_bjt_ext;
        if (ref_monitor[12]) aux2 = ibias_50u_sink_sha0_bjt_ext;
        if (ref_monitor[13]) aux2 = ibias_250u_sink_refbuffers_bjt_ext[0];
        if (ref_monitor[14]) aux2 = ibias_250u_sink_refbuffers_bjt_ext[1];
        if (ref_monitor[15]) aux1 = vbgr_bjt_ext;

        voltage_monitor = aux1;
        isink_monitor   = aux2;
        isource_monitor = aux3;
    end

endmodule : refgen_bjt
