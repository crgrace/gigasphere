// mdac_stage_cal.sv
// 1.5-bit MDAC Digital Calibration Slice with Dynamic Barrel Shifting & Debug Stream
`timescale 1ns/1ps

module mdac_stage_cal #(
    parameter int STAGE_ID      = 1,   // Stage ID (1 to M)
    parameter int B_DP          = 20,  // Datapath wordlength
    parameter int B_W           = 22   // Weight accumulator wordlength
)(
    input  logic                 clk,
    input  logic                 rst_n,

    // --- Dynamic Configuration Input ---
    input  logic [3:0]           cfg_mu_shift,   // Dynamic LMS shift S in [0, 15]

    // --- Sub-ADC Analog/Digital Code Input ---
    input  logic signed [1:0]    sub_adc_code,   // D_k in {-1, 0, +1} (2's complement: 2'b01, 2'b00, 2'b11)

    // --- Reconstruction Datapath Ports ---
    input  logic signed [B_DP-1:0] Y_downstream,  // Reconstructed sum from stage k+1
    output logic signed [B_DP-1:0] Y_stage_out,   // Pipelined sum output for stage k

    // --- Calibration Engine Control Ports ---
    input  logic                 cal_en,         // Enable LMS learning for this stage
    input  logic                 update_trig,    // Trigger pulse to execute one LMS step
    input  logic                 branch_sel,     // 0: Positive boundary (+Vref/4), 1: Negative boundary (-Vref/4)
    input  logic signed [B_DP-1:0] err_dp,       // Error signal e = Y_k,0 - Y_k,±1 in Q(F_dp)

    // --- Host Pre-load & Readout Interface ---
    input  logic                 host_we,        // Host Write Enable
    input  logic                 host_sel_branch,// 0: W+, 1: W-
    input  logic signed [B_W-1:0] host_wdata,    // Custom weight to pre-load
    output logic signed [B_W-1:0] host_rdata,    // Readout weight value

    // --- Live Debug Stream Output Port ---
    input  logic                 debug_en,       // Enable debug stream output
    output logic                 debug_valid,    // Asserted when a weight is updated
    output logic                 debug_branch,   // Branch updated (0: W+, 1: W-)
    output logic signed [B_W-1:0] debug_weight   // Updated weight payload
);

    // Local Fractional Bit Definitions (Q2.F format)
    localparam int F_DP = B_DP - 2;
    localparam int F_W  = B_W - 2;
    localparam int FRAC_DIFF = F_W - F_DP;

    // Nominal Weights in Q2.F_w (+0.5 and -0.5)
    localparam logic signed [B_W-1:0] W_POS_NOMINAL =  (1 << (F_W - 1));
    localparam logic signed [B_W-1:0] W_NEG_NOMINAL = -(1 << (F_W - 1));

    // Internal Weight Accumulators
    logic signed [B_W-1:0] w_pos_reg;
    logic signed [B_W-1:0] w_neg_reg;

    // -------------------------------------------------------------------------
    // Helper Function: Saturation Arithmetic for N-Bit Signed Integers
    // -------------------------------------------------------------------------
    function automatic logic signed [B_W-1:0] saturate_w(input logic signed [B_W+1:0] in_val);
        localparam logic signed [B_W-1:0] MAX_W =  (1 << (B_W - 1)) - 1;
        localparam logic signed [B_W-1:0] MIN_W = -(1 << (B_W - 1));
        if (in_val > MAX_W)      return MAX_W;
        else if (in_val < MIN_W) return MIN_W;
        else                     return in_val[B_W-1:0];
    endfunction

    // Helper Functions: Safe Fixed-Point Alignment
    function automatic logic signed [B_DP-1:0] align_w_to_dp(input logic signed [B_W-1:0] w_in);
        if (FRAC_DIFF >= 0)
            return w_in >>> FRAC_DIFF;
        else
            return w_in <<< (-FRAC_DIFF);
    endfunction

    function automatic logic signed [B_W-1:0] align_dp_to_w(input logic signed [B_DP-1:0] dp_in);
        if (FRAC_DIFF >= 0)
            return dp_in <<< FRAC_DIFF;
        else
            return dp_in >>> (-FRAC_DIFF);
    endfunction

    // -------------------------------------------------------------------------
    // 1. Host Weight Pre-load & Readout Logic
    // -------------------------------------------------------------------------
    assign host_rdata = (host_sel_branch == 1'b0) ? w_pos_reg : w_neg_reg;

    // -------------------------------------------------------------------------
    // 2. LMS Weight Learning Update & Register Storage
    // -------------------------------------------------------------------------
    logic signed [B_W-1:0] err_w;
    logic signed [B_W-1:0] delta_w;
    logic signed [B_W+1:0] w_pos_next, w_neg_next;

    assign err_w   = align_dp_to_w(err_dp);
    assign delta_w = $signed(err_w) >>> cfg_mu_shift; // Dynamic barrel shift

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            w_pos_reg    <= W_POS_NOMINAL;
            w_neg_reg    <= W_NEG_NOMINAL;
            debug_valid  <= 1'b0;
            debug_branch <= 1'b0;
            debug_weight <= '0;
        end else begin
            debug_valid <= 1'b0; // Default pulse low

            // Host Write Override
            if (host_we) begin
                if (host_sel_branch == 1'b0)
                    w_pos_reg <= host_wdata;
                else
                    w_neg_reg <= host_wdata;
            end 
            // Hardware LMS Adaptation Update
            else if (cal_en && update_trig) begin
                if (branch_sel == 1'b0) begin
                    w_pos_next = $signed(w_pos_reg) + $signed(delta_w);
                    w_pos_reg  <= saturate_w(w_pos_next);
                    if (debug_en) begin
                        debug_valid  <= 1'b1;
                        debug_branch <= 1'b0;
                        debug_weight <= saturate_w(w_pos_next);
                    end
                end else begin
                    w_neg_next = $signed(w_neg_reg) + $signed(delta_w);
                    w_neg_reg  <= saturate_w(w_neg_next);
                    if (debug_en) begin
                        debug_valid  <= 1'b1;
                        debug_branch <= 1'b1;
                        debug_weight <= saturate_w(w_neg_next);
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 3. Pipelined Digital Output Reconstruction Arithmetic
    // -------------------------------------------------------------------------
    logic signed [B_DP-1:0] selected_w_dp;

    always_comb begin
        case (sub_adc_code)
            2'sb01:  selected_w_dp = align_w_to_dp(w_pos_reg);
            2'sb11:  selected_w_dp = align_w_to_dp(w_neg_reg);
            default: selected_w_dp = '0; // D_k = 0
        endcase
    end

    // Pipeline Stage Register: Y_k = (Y_k+1 >> 1) + W_k,D_k
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            Y_stage_out <= '0;
        end else begin
            Y_stage_out <= (Y_downstream >>> 1) + selected_w_dp;
        end
    end

endmodule
