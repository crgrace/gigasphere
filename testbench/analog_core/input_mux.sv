//==============================================================================
// Module: input_mux
// Description: Standard SystemVerilog real-number model of the analog input
//              multiplexer feeding the ADC core. Supports one-hot SHA channel
//              selection, test input forcing, reference/CM forcing, and sync
//              pattern mode.
//==============================================================================
module input_mux #(
    parameter int NUM_CH = 8
) (
    output real               vop_r,            // Mux positive analog output (V)
    output real               von_r,            // Mux negative analog output (V)
    input  logic [NUM_CH-1:0] sha_select,       // One-hot channel select
    input  logic              force_refp,       // Force positive reference
    input  logic              force_refn,       // Force negative reference
    input  logic              force_cm,         // Force common-mode (diff 0)
    input  logic              adc_sync_mode,    // Enable ADC sync pattern
    input  logic              adc_test_mode,    // Select external test input
    input  real               vrefp_r,          // Positive reference voltage (V)
    input  real               vrefn_r,          // Negative reference voltage (V)
    input  real               vcmi_r,           // Input common-mode voltage (V)
    input  real               adc_test_in_p_r,  // Positive test input (V)
    input  real               adc_test_in_n_r,  // Negative test input (V)
    input  real               vip_r [NUM_CH-1:0], // Channel positive inputs (V)
    input  real               vin_r [NUM_CH-1:0]  // Channel negative inputs (V)
);
    timeunit 1ns;
    timeprecision 10ps;

    // Diagnostic differential signals
    real vod_r;
    real vtestd_r;
    real vid_r [NUM_CH-1:0];

    always_comb begin
        // Default fallback
        vop_r = vcmi_r;
        von_r = vcmi_r;

        if (adc_test_mode) begin
            vop_r = adc_test_in_p_r;
            von_r = adc_test_in_n_r;
        end else if (force_refp) begin
            vop_r = vrefp_r;
            von_r = vrefn_r;
        end else if (force_refn) begin
            vop_r = vrefn_r;
            von_r = vrefp_r;
        end else if (force_cm) begin
            vop_r = vcmi_r;
            von_r = vcmi_r;
        end else if (adc_sync_mode) begin
            // Channel 0 -> +Vref, Channel 2 -> -Vref, all others -> Vcm
            if (sha_select[0]) begin
                vop_r = vrefp_r;
                von_r = vrefn_r;
            end else if ((NUM_CH > 2) && sha_select[2]) begin
                vop_r = vrefn_r;
                von_r = vrefp_r;
            end else begin
                vop_r = vcmi_r;
                von_r = vcmi_r;
            end
        end else begin
            vop_r = vip_r[0];
            von_r = vin_r[0];
            for (int i = 0; i < NUM_CH; i++) begin
                if (sha_select[i]) begin
                    vop_r = vip_r[i];
                    von_r = vin_r[i];
                end
            end
        end
    end

    always_comb begin
        vod_r    = vop_r - von_r;
        vtestd_r = adc_test_in_p_r - adc_test_in_n_r;
        for (int i = 0; i < NUM_CH; i++) begin
            vid_r[i] = vip_r[i] - vin_r[i];
        end
    end

endmodule : input_mux
