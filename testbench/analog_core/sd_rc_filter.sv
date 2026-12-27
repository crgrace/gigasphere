//==============================================================================
// Module: sd_rc_filter
// Description: Standard SystemVerilog real-number model of the 2nd-order
//              passive differential RC reconstruction filter converting the
//              1-bit Sigma-Delta DAC bitstream into smooth differential analog
//              calibration voltages (vout_p_r, vout_n_r) around vcmo_r.
//==============================================================================
module sd_rc_filter #(
    parameter real ALPHA = 0.08 // Per-sample pole factor dt/tau (smaller = smoother)
) (
    output real  vout_p_r,
    output real  vout_n_r,
    input  logic sd_bit_in,
    input  logic en,
    input  real  vrefp_r,
    input  real  vrefn_r,
    input  real  vcmo_r,
    input  logic clk,
    input  logic reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    real s1_v;
    real s2_v;
    real vrefd_r;
    real v_in_diff;

    always_comb begin
        vrefd_r   = vrefp_r - vrefn_r;
        v_in_diff = en ? (sd_bit_in ? vrefd_r : -vrefd_r) : 0.0;
        vout_p_r  = vcmo_r + 0.5 * s2_v;
        vout_n_r  = vcmo_r - 0.5 * s2_v;
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            s1_v <= 0.0;
            s2_v <= 0.0;
        end else if (!en) begin
            s1_v <= 0.0;
            s2_v <= 0.0;
        end else begin
            s1_v <= s1_v + ALPHA * (v_in_diff - s1_v);
            s2_v <= s2_v + ALPHA * (s1_v      - s2_v);
        end
    end

endmodule : sd_rc_filter
