//==============================================================================
// Module: input_buffer
// Description: Standard SystemVerilog real-number model of multi-channel analog
//              input buffer supporting single-ended-to-differential, differential
//              buffering, and bypass modes.
//==============================================================================
module input_buffer #(
    parameter int NUM_CH = 16
) (
    output real        outp [1:NUM_CH], // Buffer positive analog output (V)
    output real        outn [1:NUM_CH], // Buffer negative analog output (V)
    input  real        inp  [1:NUM_CH], // Buffer positive (or SE) input (V)
    input  real        inn  [1:NUM_CH], // Buffer negative input (V)
    input  real        ili_bjt,         // BJT input stage bias current (A)
    input  real        ilo_bjt,         // BJT output stage bias current (A)
    input  real        ili_cmos,        // CMOS input stage bias current (A)
    input  real        ilo_cmos,        // CMOS output stage bias current (A)
    input  real        sdc_vcm,         // Single-to-diff common-mode voltage (V)
    input  real        db_vcm,          // Diff buffer common-mode voltage (V)
    input  logic [0:3] ctrl,            // Buffer control bits
    input  logic       sdc_pd,          // High to power down single-to-diff
    input  logic       db_pd,           // High to power down differential buffer
    input  real        vdd,             // Power supply (V)
    input  real        gnd              // Ground (V)
);
    timeunit 1ns;
    timeprecision 10ps;

    real vid_r [1:NUM_CH];

    always_comb begin
        for (int i = 1; i <= NUM_CH; i++) begin
            vid_r[i] = 0.0;
            outp[i]  = 0.0;
            outn[i]  = 0.0;
        end

        case ({sdc_pd, db_pd})
            2'b00: begin
                // Invalid: both single-to-diff and diff buffers enabled
                for (int i = 1; i <= NUM_CH; i++) begin
                    vid_r[i] = 0.0;
                    outp[i]  = 0.0;
                    outn[i]  = 0.0;
                end
            end
            2'b01: begin
                // Single-ended to differential mode
                for (int i = 1; i <= NUM_CH; i++) begin
                    vid_r[i] = inp[i] - sdc_vcm;
                    outp[i]  = sdc_vcm + vid_r[i];
                    outn[i]  = sdc_vcm - vid_r[i];
                end
            end
            2'b10: begin
                // Differential buffer mode (CM level shift to db_vcm)
                for (int i = 1; i <= NUM_CH; i++) begin
                    vid_r[i] = inp[i] - inn[i];
                    outp[i]  = db_vcm + vid_r[i] / 2.0;
                    outn[i]  = db_vcm - vid_r[i] / 2.0;
                end
            end
            default: begin
                // Both powered down: direct bypass
                for (int i = 1; i <= NUM_CH; i++) begin
                    vid_r[i] = inp[i] - inn[i];
                    outp[i]  = inp[i];
                    outn[i]  = inn[i];
                end
            end
        endcase
    end

endmodule : input_buffer
