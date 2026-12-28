//==============================================================================
// Module: dmon_mux_div
// Description: Dual-channel digital test crossbar + synchronous /1,/4,/16,/64
//              frequency dividers feeding dmon_io_dual_3p3 (PAD_DMON_0/1).
//==============================================================================
module dmon_mux_div #(
    parameter int NUM_CHANNELS = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES   = gigasphere_pkg::NUM_STAGES
) (
    output logic                    dmon_out0,
    output logic                    dmon_out1,
    input  logic [4:0]              dmon0_sel,
    input  logic [1:0]              dmon0_div,
    input  logic [4:0]              dmon1_sel,
    input  logic [1:0]              dmon1_div,
    input  logic [3:0]              dmon_ch_sel,
    input  logic [4:0]              dmon_stg_sel,
    input  logic                    dmon_en,
    // Observable internal signals
    input  logic [NUM_CHANNELS-1:0] clk1,
    input  logic [NUM_CHANNELS-1:0] clk2,
    input  logic [NUM_CHANNELS-1:0] busy,
    input  logic [NUM_CHANNELS-1:0] core_we,
    input  logic [NUM_CHANNELS-1:0] core_overflow,
    input  logic [NUM_CHANNELS-1:0] adc_force_refp,
    input  logic [NUM_CHANNELS-1:0] adc_force_refn,
    input  logic [NUM_CHANNELS-1:0] adc_force_cm,
    input  logic [NUM_CHANNELS-1:0] adc_force_msb,
    input  logic [NUM_CHANNELS-1:0] adc_force_lsb,
    input  logic [NUM_CHANNELS-1:0] adc_caldac_ctrl,
    input  var logic [0:NUM_STAGES-1] synced_msb [0:NUM_CHANNELS-1],
    input  var logic [0:NUM_STAGES-1] synced_lsb [0:NUM_CHANNELS-1],
    input  logic                    cal_step_paused,
    input  logic                    ring_osc_pulse,
    input  logic                    sclk,
    input  logic                    clk,
    input  logic                    reset_n
);

    logic [18:0] obs_bus;
    logic        raw0, raw1;
    logic [5:0]  div_cnt0, div_cnt1;
    logic        raw0_d, raw1_d;

    always_comb begin : build_obs_bus
        int c, s;
        c = (int'(dmon_ch_sel) < NUM_CHANNELS) ? int'(dmon_ch_sel) : 0;
        s = (int'(dmon_stg_sel) < NUM_STAGES)  ? int'(dmon_stg_sel) : 0;
        obs_bus = 19'd0;
        obs_bus[0]  = 1'b0;
        obs_bus[1]  = clk;
        obs_bus[2]  = clk1[c];
        obs_bus[3]  = clk2[c];
        obs_bus[4]  = busy[c];
        obs_bus[5]  = core_we[c];
        obs_bus[6]  = core_overflow[c];
        obs_bus[7]  = adc_force_refp[c];
        obs_bus[8]  = adc_force_refn[c];
        obs_bus[9]  = adc_force_cm[c];
        obs_bus[10] = adc_force_msb[c];
        obs_bus[11] = adc_force_lsb[c];
        obs_bus[12] = adc_caldac_ctrl[c];
        obs_bus[13] = synced_msb[c][s];
        obs_bus[14] = synced_lsb[c][s];
        obs_bus[15] = cal_step_paused;
        obs_bus[16] = ring_osc_pulse;
        obs_bus[17] = sclk;
        obs_bus[18] = |busy;
    end : build_obs_bus

    assign raw0 = (int'(dmon0_sel) < 19) ? obs_bus[int'(dmon0_sel)] : 1'b0;
    assign raw1 = (int'(dmon1_sel) < 19) ? obs_bus[int'(dmon1_sel)] : 1'b0;

    // Synchronous edge-counting divider on system clk (glitch-free, synthesis clean)
    always_ff @(posedge clk or negedge reset_n) begin : div_seq
        if (!reset_n) begin
            div_cnt0 <= 6'd0;
            div_cnt1 <= 6'd0;
            raw0_d   <= 1'b0;
            raw1_d   <= 1'b0;
        end else begin
            raw0_d <= raw0;
            raw1_d <= raw1;
            if (!dmon_en) begin
                div_cnt0 <= 6'd0;
                div_cnt1 <= 6'd0;
            end else begin
                if (dmon0_sel == 5'd1) begin
                    div_cnt0 <= div_cnt0 + 6'd1;
                end else if (raw0 && !raw0_d) begin
                    div_cnt0 <= div_cnt0 + 6'd1;
                end
                if (dmon1_sel == 5'd1) begin
                    div_cnt1 <= div_cnt1 + 6'd1;
                end else if (raw1 && !raw1_d) begin
                    div_cnt1 <= div_cnt1 + 6'd1;
                end
            end
        end
    end : div_seq

    always_comb begin : out_mux
        if (!dmon_en) begin
            dmon_out0 = 1'b0;
            dmon_out1 = 1'b0;
        end else begin
            unique case (dmon0_div)
                2'b00: dmon_out0 = raw0;
                2'b01: dmon_out0 = div_cnt0[1]; // /4
                2'b10: dmon_out0 = div_cnt0[3]; // /16
                2'b11: dmon_out0 = div_cnt0[5]; // /64
            endcase
            unique case (dmon1_div)
                2'b00: dmon_out1 = raw1;
                2'b01: dmon_out1 = div_cnt1[1]; // /4
                2'b10: dmon_out1 = div_cnt1[3]; // /16
                2'b11: dmon_out1 = div_cnt1[5]; // /64
            endcase
        end
    end : out_mux

endmodule : dmon_mux_div
