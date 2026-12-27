//==============================================================================
// Module: adc_2b_flash
// Description: Standard SystemVerilog real-number model of the Stage-18 2-bit
//              flash backend ADC for the 17-stage MDAC + 2b flash pipeline.
//              Quantizes differential residue vid = vip_r - vin_r against three
//              thresholds (-VREFD/2, 0, +VREFD/2) into 4 mid-riser codes:
//                2'b00 : vid < -VREFD/2           (center -3/4 VREFD)
//                2'b01 : -VREFD/2 <= vid < 0      (center -1/4 VREFD)
//                2'b10 : 0 <= vid < +VREFD/2      (center +1/4 VREFD)
//                2'b11 : vid >= +VREFD/2          (center +3/4 VREFD)
//==============================================================================
module adc_2b_flash #(
    parameter real VOFF0_INIT = 0.0, // Lower comparator offset at -VREFD/2 (V)
    parameter real VOFF1_INIT = 0.0, // Mid comparator offset at 0 V (V)
    parameter real VOFF2_INIT = 0.0  // Upper comparator offset at +VREFD/2 (V)
) (
    output logic msb,               // Flash decision MSB
    output logic lsb,               // Flash decision LSB
    input  logic clk,               // Sampling clock (samples on negedge)
    input  logic pd,                // Power-down (active high)
    input  real  vip_r,             // Positive analog input (V)
    input  real  vin_r,             // Negative analog input (V)
    input  real  vrefp_r,           // Positive reference voltage (V)
    input  real  vrefn_r,           // Negative reference voltage (V)
    input  real  vcmo_r,            // Output common-mode voltage (V)
    input  real  vdda2p5_r,         // Analog supply (V)
    input  real  vddd2p5_r,         // Digital supply (V)
    input  real  vssa_r,            // Analog ground (V)
    input  real  vssd_r             // Digital ground (V)
);
    timeunit 1ns;
    timeprecision 10ps;

    // Runtime-tunable comparator offsets (initialized from parameters)
    real voff0 = VOFF0_INIT;
    real voff1 = VOFF1_INIT;
    real voff2 = VOFF2_INIT;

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

    always_ff @(negedge clk) begin
        real  vid_next;
        logic msb_next;
        logic lsb_next;

        if (pd) begin
            vid_next = 0.0;
            msb_next = 1'b0;
            lsb_next = 1'b0;
        end else begin
            vid_next = vip_r - vin_r;
            if (vid_next < vth0) begin
                msb_next = 1'b0;
                lsb_next = 1'b0;
            end else if (vid_next < vth1) begin
                msb_next = 1'b0;
                lsb_next = 1'b1;
            end else if (vid_next < vth2) begin
                msb_next = 1'b1;
                lsb_next = 1'b0;
            end else begin
                msb_next = 1'b1;
                lsb_next = 1'b1;
            end
        end

        vid_r <= vid_next;
        msb   <= msb_next;
        lsb   <= lsb_next;
    end

endmodule : adc_2b_flash
