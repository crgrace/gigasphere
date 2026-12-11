//==============================================================================
// Module: sha
// Description: Standard SystemVerilog real-number model of a Sample-and-Hold
//              Amplifier (SHA). Supports differential input or single-ended-to-
//              differential conversion.
//==============================================================================
module sha #(
    parameter bit  ENABLE_RANGE_CHECK = 1'b0,
    parameter real MIN_INPUT          = 0.0,
    parameter real MAX_INPUT          = 1.7
) (
    output real  vop_r,        // Positive analog output (V)
    output real  von_r,        // Negative analog output (V)
    input  logic sha_pd,       // Power-down (active high)
    input  logic sha_se_input, // 0: differential input, 1: single-ended to diff
    input  logic clk,          // Sampling clock (samples on negedge)
    input  real  vip_r,        // Positive (or single-ended) analog input (V)
    input  real  vin_r,        // Negative analog input (V)
    input  real  vcmi_r,       // Input common-mode voltage (V)
    input  real  vcmo_r        // Output common-mode voltage (V)
);
    timeunit 1ns;
    timeprecision 10ps;

    real vid_r;
    real vod_r;
    real sha_gain;

    always_comb begin
        if (!sha_se_input) begin
            sha_gain = 1.0;
            vid_r    = vip_r - vin_r;
        end else begin
            sha_gain = 2.0;
            vid_r    = vip_r - vcmi_r;
        end
    end

    always_ff @(negedge clk) begin
        real vod_next;

        if (ENABLE_RANGE_CHECK && !sha_pd) begin
            if ((vip_r > MAX_INPUT) || (vip_r < MIN_INPUT)) begin
                $error("%m: vip_r = %f OUT OF RANGE [%f, %f]", vip_r, MIN_INPUT, MAX_INPUT);
            end
            if (!sha_se_input && ((vin_r > MAX_INPUT) || (vin_r < MIN_INPUT))) begin
                $error("%m: vin_r = %f OUT OF RANGE [%f, %f]", vin_r, MIN_INPUT, MAX_INPUT);
            end
        end

        vod_next = (!sha_pd) ? (sha_gain * vid_r) : 0.0;
        vod_r   <= vod_next;
        vop_r   <= vcmo_r + vod_next / 2.0;
        von_r   <= vcmo_r - vod_next / 2.0;
    end

endmodule : sha
