// cal_adc_top.sv
// Top-Level Digital Calibration & Reconstruction Subsystem for Pipelined calADC
`timescale 1ns/1ps

module cal_adc_top #(
    parameter int NUM_STAGES          = 16,  // Total 1.5b MDAC stages in pipeline
    parameter int NUM_CAL_STAGES      = 5,   // Number of front-end stages to calibrate
    parameter int BACKEND_BITS        = 2,   // Terminating flash quantizer resolution
    parameter int B_DP                = 20,  // Datapath wordlength
    parameter int B_W                 = 22,  // Weight accumulator wordlength
    parameter int PIPE_LATENCY        = 16,  // Digital pipeline delay
    parameter int CAL_CYCLES_COARSE   = 500, // Coarse LMS cycles
    parameter int CAL_CYCLES_FINE     = 1500 // Fine LMS cycles
)(
    input  logic                      clk,
    input  logic                      rst_n,

    // --- Sub-ADC Inputs (from Analog Macro) ---
    input  logic signed [1:0]         sub_adc_codes [NUM_STAGES-1:0], // D_k from stages 0 to N-1
    input  logic signed [BACKEND_BITS-1:0] backend_code,             // Code from terminating backend flash

    // --- Top-Level Digital ADC Output ---
    output logic signed [B_DP-1:0]    Y_adc_out,      // Normalized pipelined output (-1.0 to +1.0 in Q2.F)
    output logic                      Y_valid,        // Valid data indicator

    // --- Control & Status Signals ---
    input  logic                      cal_start,      // Rising edge launches calibration
    output logic                      cal_busy,       // High during active calibration
    output logic                      cal_done,       // 1-cycle pulse when calibration finishes
    output logic [1:0]                analog_test_sel,// Analog test mux control (00: Normal, 01: +Vref/4, 10: -Vref/4)

    // --- Host Register Interface (Simple Memory-Mapped Bus) ---
    input  logic                      host_req,       // Bus Transaction Request
    input  logic                      host_we,        // 1: Write, 0: Read
    input  logic [7:0]                host_addr,      // Register Address
    input  logic signed [B_W-1:0]     host_wdata,     // Write Data
    output logic signed [B_W-1:0]     host_rdata,     // Read Data
    output logic                      host_ack,       // Transaction Acknowledge

    // --- Live Debug Stream Interface ---
    input  logic                      debug_en,       // Enable live debug streaming
    output logic                      debug_valid,    // Asserted when a weight updates
    output logic [3:0]                debug_stage_id, // Stage ID being updated (1 to M)
    output logic                      debug_branch,   // Branch updated (0: W+, 1: W-)
    output logic signed [B_W-1:0]     debug_weight    // Updated weight value
);

    // -------------------------------------------------------------------------
    // 1. Host Register Map & Control Parameters
    // -------------------------------------------------------------------------
    logic        gear_shift_en_reg;
    logic [3:0]  cfg_mu_coarse_reg;
    logic [3:0]  cfg_mu_fine_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gear_shift_en_reg <= 1'b1;
            cfg_mu_coarse_reg <= 4'd4; // mu = 1/16
            cfg_mu_fine_reg   <= 4'd8; // mu = 1/256
        end else if (host_req && host_we) begin
            case (host_addr)
                8'h00: gear_shift_en_reg <= host_wdata[0];
                8'h01: cfg_mu_coarse_reg <= host_wdata[3:0];
                8'h02: cfg_mu_fine_reg   <= host_wdata[3:0];
                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 2. Inter-Stage Wire Declarations
    // -------------------------------------------------------------------------
    logic signed [B_DP-1:0] Y_stage_wire [NUM_STAGES:0];
    
    // Controller-to-Stage Interface Buses
    logic [NUM_STAGES-1:0]  stage_force_en;
    logic signed [1:0]      stage_force_code;
    logic [NUM_STAGES-1:0]  stage_cal_en;
    logic [NUM_STAGES-1:0]  stage_update_trig;
    logic                   stage_branch_sel;
    logic signed [B_DP-1:0] stage_err_dp;
    logic [3:0]             stage_mu_shift;

    // Stage Debug Outputs
    logic [NUM_STAGES-1:0]  stage_debug_valid;
    logic [NUM_STAGES-1:0]  stage_debug_branch;
    logic signed [B_W-1:0]  stage_debug_weight [NUM_STAGES-1:0];

    // Stage Host Bus Read Data Outputs
    logic signed [B_W-1:0]  stage_host_rdata [NUM_STAGES-1:0];

    // -------------------------------------------------------------------------
    // 3. Terminating Backend Quantizer Scaling
    // -------------------------------------------------------------------------
    // Map N-bit backend code to Q2.F_dp scale
    localparam int F_DP = B_DP - 2;
    logic signed [B_DP-1:0] Y_backend_scaled;

    always_comb begin
        // Normalize backend code to [-1.0, +1.0) range in Q2.F_dp
        Y_backend_scaled = $signed(backend_code) <<< (F_DP - (BACKEND_BITS - 1));
    end

    assign Y_stage_wire[NUM_STAGES] = Y_backend_scaled;

    // -------------------------------------------------------------------------
    // 4. Instantiate Pipelined MDAC Stage Slices (Generate Loop)
    // -------------------------------------------------------------------------
    genvar k;
    generate
        for (k = 0; k < NUM_STAGES; k++) begin : gen_mdac_stages
            
            // Sub-ADC Code Mux (Normal Operation vs. Forced Calibration Decision)
            logic signed [1:0] effective_code;
            assign effective_code = stage_force_en[k] ? stage_force_code : sub_adc_codes[k];

            // Host Write Enable Decode per Stage
            // Address Mapping: 0x10 + 2*k => Stage k W+, 0x10 + 2*k + 1 => Stage k W-
            logic host_stage_we;
            logic host_stage_branch;
            
            assign host_stage_we     = host_req && host_we && (host_addr[7:1] == (7'h08 + k));
            assign host_stage_branch = host_addr[0];

            mdac_stage_cal #(
                .STAGE_ID     (k + 1),
                .B_DP         (B_DP),
                .B_W          (B_W)
            ) u_stage_slice (
                .clk             (clk),
                .rst_n           (rst_n),
                .cfg_mu_shift    (stage_mu_shift),
                .sub_adc_code    (effective_code),
                .Y_downstream    (Y_stage_wire[k+1]),
                .Y_stage_out     (Y_stage_wire[k]),
                .cal_en          (stage_cal_en[k]),
                .update_trig     (stage_update_trig[k]),
                .branch_sel      (stage_branch_sel),
                .err_dp          (stage_err_dp),
                .host_we         (host_stage_we),
                .host_sel_branch (host_stage_branch),
                .host_wdata      (host_wdata),
                .host_rdata      (stage_host_rdata[k]),
                .debug_en        (debug_en),
                .debug_valid     (stage_debug_valid[k]),
                .debug_branch    (stage_debug_branch[k]),
                .debug_weight    (stage_debug_weight[k])
            );
        end
    endgenerate

    // Final reconstructed output at Stage 0
    assign Y_adc_out = Y_stage_wire[0];

    // Pipeline Valid Delay Line
    logic [NUM_STAGES-1:0] valid_pipe;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_pipe <= '0;
        end else begin
            valid_pipe <= {valid_pipe[NUM_STAGES-2:0], !cal_busy};
        end
    end
    assign Y_valid = valid_pipe[NUM_STAGES-1];

    // -------------------------------------------------------------------------
    // 5. Instantiate Back-to-Front Calibration Controller
    // -------------------------------------------------------------------------
    cal_controller #(
        .NUM_STAGES          (NUM_STAGES),
        .NUM_CAL_STAGES      (NUM_CAL_STAGES),
        .B_DP                (B_DP),
        .B_W                 (B_W),
        .PIPE_LATENCY        (PIPE_LATENCY),
        .CAL_CYCLES_COARSE   (CAL_CYCLES_COARSE),
        .CAL_CYCLES_FINE     (CAL_CYCLES_FINE)
    ) u_controller (
        .clk                 (clk),
        .rst_n               (rst_n),
        .cal_start           (cal_start),
        .cal_busy            (cal_busy),
        .cal_done            (cal_done),
        .gear_shift_en       (gear_shift_en_reg),
        .cfg_mu_coarse       (cfg_mu_coarse_reg),
        .cfg_mu_fine         (cfg_mu_fine_reg),
        .Y_recon_top         (Y_stage_wire[0]),
        .analog_test_sel     (analog_test_sel),
        .stage_force_en      (stage_force_en),
        .stage_force_code    (stage_force_code),
        .stage_cal_en        (stage_cal_en),
        .stage_update_trig   (stage_update_trig),
        .stage_branch_sel    (stage_branch_sel),
        .stage_err_dp        (stage_err_dp),
        .stage_mu_shift      (stage_mu_shift)
    );

    // -------------------------------------------------------------------------
    // 6. Host Read Address Decoder
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            host_rdata <= '0;
            host_ack   <= 1'b0;
        end else begin
            host_ack <= host_req;
            if (host_req && !host_we) begin
                if (host_addr[7:1] >= 7'h08 && host_addr[7:1] < (7'h08 + NUM_STAGES)) begin
                    host_rdata <= stage_host_rdata[host_addr[7:1] - 7'h08];
                end else begin
                    case (host_addr)
                        8'h00: host_rdata <= B_W'(gear_shift_en_reg);
                        8'h01: host_rdata <= B_W'(cfg_mu_coarse_reg);
                        8'h02: host_rdata <= B_W'(cfg_mu_fine_reg);
                        8'h03: host_rdata <= B_W'(cal_busy);
                        default: host_rdata <= '0;
                    endcase
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // 7. Live Debug Output Stream Multiplexer
    // -------------------------------------------------------------------------
    always_comb begin
        debug_valid    = 1'b0;
        debug_stage_id = 4'd0;
        debug_branch   = 1'b0;
        debug_weight   = '0;

        for (int i = 0; i < NUM_STAGES; i++) begin
            if (stage_debug_valid[i]) begin
                debug_valid    = 1'b1;
                debug_stage_id = 4'(i + 1);
                debug_branch   = stage_debug_branch[i];
                debug_weight   = stage_debug_weight[i];
            end
        end
    end

endmodule
