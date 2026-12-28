//==============================================================================
// Module: ml_pwl_lut
// Description: Shared 16-knot Piecewise-Linear (PWL) ML lookup table mapping
//              2-swing OTA gain-drop observable rho (Q0.16, 12b) to odd-order
//              inverse-compression coefficients (c3, c5, c7 in Q0.14, 12b).
//              Grounded in TSMC 180nm Spectre OTA polyfit + extended manifold.
//==============================================================================
module ml_pwl_lut (
    output logic [11:0] c3_out,
    output logic [11:0] c5_out,
    output logic [11:0] c7_out,
    output logic        rho_sat,
    input  logic [11:0] rho_in,
    input  logic        three_term_en,
    input  logic [11:0] rho_clamp_hi,
    input  var logic [11:0] lut_rho [0:15],
    input  var logic [11:0] lut_c3  [0:15],
    input  var logic [11:0] lut_c5  [0:15],
    input  var logic [11:0] lut_c7  [0:15]
);

    function automatic logic [11:0] interp12(
        input logic [11:0] y0,
        input logic [11:0] y1,
        input logic [11:0] dx,
        input logic [11:0] span
    );
        longint signed diff, num, res;
        if (span == 12'd0) begin
            return y0;
        end
        diff = longint'(y1) - longint'(y0);
        num  = diff * longint'(dx);
        res  = longint'(y0) + (num / longint'(span));
        if (res < 0)    return 12'd0;
        if (res > 4095) return 12'd4095;
        return 12'(res);
    endfunction

    always_comb begin : pwl_interp
        logic [11:0] r_clamped;
        int          k;
        logic        found;
        logic [11:0] dx, span;

        rho_sat   = 1'b0;
        r_clamped = rho_in;
        if ((rho_clamp_hi != 12'd0) && (rho_in > rho_clamp_hi)) begin
            r_clamped = rho_clamp_hi;
            rho_sat   = 1'b1;
        end

        c3_out = lut_c3[15];
        c5_out = lut_c5[15];
        c7_out = three_term_en ? lut_c7[15] : 12'd0;
        found  = 1'b0;

        if (r_clamped == 12'd0) begin
            c3_out = lut_c3[0];
            c5_out = lut_c5[0];
            c7_out = three_term_en ? lut_c7[0] : 12'd0;
            found  = 1'b1;
        end else if (r_clamped >= lut_rho[15]) begin
            c3_out  = lut_c3[15];
            c5_out  = lut_c5[15];
            c7_out  = three_term_en ? lut_c7[15] : 12'd0;
            rho_sat = 1'b1;
            found   = 1'b1;
        end else begin
            for (k = 0; k < 15; k++) begin
                if (!found && (r_clamped >= lut_rho[k]) && (r_clamped < lut_rho[k+1])) begin
                    dx     = r_clamped - lut_rho[k];
                    span   = lut_rho[k+1] - lut_rho[k];
                    c3_out = interp12(lut_c3[k], lut_c3[k+1], dx, span);
                    c5_out = interp12(lut_c5[k], lut_c5[k+1], dx, span);
                    c7_out = three_term_en ? interp12(lut_c7[k], lut_c7[k+1], dx, span) : 12'd0;
                    found  = 1'b1;
                end
            end
        end
    end : pwl_interp

endmodule : ml_pwl_lut
