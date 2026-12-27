//==============================================================================
// Module: regfile
// Description: Unified 16-channel core-writeable register file supporting:
//              - Native single-cycle DATA_WIDTH-bit core calibration writes
//                (eliminating cl_regfile_fsm byte-serialization)
//              - Per-channel adc_gain, adc_offset, and sticky done/overflow
//              - Core-writeable 16-byte diagnostic scratchpad
//              - Flat 13-bit 8-bit-data host bus:
//                  addr[EXT_ADDR_W-1] == 0:
//                    [11:8] = channel (0..NUM_CHANNELS-1)
//                    [7]    = 0: w0/adc_gain, 1: w2/adc_offset
//                    [6:2]  = stage (0..NUM_STAGES-1) or 5'h1F (gain/offset)
//                    [1:0]  = byte index (0..NUM_BYTES-1)
//                  addr[EXT_ADDR_W-1] == 1:
//                    [7:0]  = config (0..59), status (64..69),
//                             diag (80..95), or per-ch status (96..111)
//==============================================================================
module regfile #(
    parameter int  NUM_CHANNELS   = gigasphere_pkg::NUM_CHANNELS,
    parameter int  NUM_STAGES     = gigasphere_pkg::NUM_STAGES,
    parameter int  DATA_WIDTH     = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int  NUM_CAL_STAGES = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int  STAGE_W        = gigasphere_pkg::STAGE_W,
    parameter int  EXT_ADDR_W     = gigasphere_pkg::EXT_ADDR_W,
    parameter real NOMINAL_RADIX  = gigasphere_pkg::NOMINAL_STAGE_GAIN
) (
    output logic [7:0]                config_bits [0:59],
    output logic [7:0]                host_rdata,
    output logic [DATA_WIDTH-1:0]     w0 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    output logic [DATA_WIDTH-1:0]     w2 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    // Core single-cycle parallel write & status inputs
    input  logic [NUM_CHANNELS-1:0]   core_clear_regs,
    input  logic [NUM_CHANNELS-1:0]   core_we,
    input  var logic [STAGE_W-1:0]    core_stage [0:NUM_CHANNELS-1],
    input  logic [NUM_CHANNELS-1:0]   core_weight_sel,
    input  logic [NUM_CHANNELS-1:0]   core_g_sel,
    input  logic [NUM_CHANNELS-1:0]   core_o_sel,
    input  var logic [DATA_WIDTH-1:0] core_wdata [0:NUM_CHANNELS-1],
    input  logic [NUM_CHANNELS-1:0]   core_busy,
    input  logic [NUM_CHANNELS-1:0]   core_overflow,
    input  logic [STAGE_W-1:0]        cal_stages,
    input  logic                      load_calib_defaults,
    input  logic                      load_config_defaults,
    input  logic                      core_diag_we,
    input  logic [3:0]                core_diag_addr,
    input  logic [7:0]                core_diag_wdata,
    // Host 8-bit configuration & status/diagnostic bus
    input  logic [EXT_ADDR_W-1:0]     host_waddr,
    input  logic [7:0]                host_wdata,
    input  logic                      host_we,
    input  logic [EXT_ADDR_W-1:0]     host_raddr,
    input  logic                      host_re,
    // System clock & reset
    input  logic                      clk,
    input  logic                      reset_n
);

    `include "config_word_defs.sv"

    localparam int NUM_BYTES        = (DATA_WIDTH + 7) / 8;
    localparam int WEIGHT_SHIFT_MSB = (DATA_WIDTH > (NUM_STAGES + 1))
                                    ? (DATA_WIDTH - 3)
                                    : (NUM_STAGES - 1);
    localparam logic [4:0] GAIN_OFF_SLOT = 5'h1F;

    // Radix-adjusted default stage weights (ideal radix = NOMINAL_RADIX)
    logic [DATA_WIDTH-1:0] def_w2 [0:NUM_STAGES-1];
    genvar gs;
    generate
        for (gs = 0; gs < NUM_STAGES; gs++) begin : gen_def_w
            localparam int unsigned W2_VAL = int'(real'(1 << WEIGHT_SHIFT_MSB) / (NOMINAL_RADIX ** gs));
            assign def_w2[gs] = DATA_WIDTH'(W2_VAL);
        end
    endgenerate

    // Per-channel diagnostic & sticky status registers
    logic [DATA_WIDTH-1:0]   adc_gain   [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   adc_offset [0:NUM_CHANNELS-1];
    logic [NUM_CHANNELS-1:0] core_busy_d;
    logic [NUM_CHANNELS-1:0] cal_done;
    logic [NUM_CHANNELS-1:0] overflow_sticky;
    logic [7:0]              diag_regs [0:15];

    // Padded 16-channel views for clean register readback when NUM_CHANNELS < 16
    logic [15:0] busy_padded;
    logic [15:0] done_padded;
    logic [15:0] ovf_padded;
    logic [7:0]  ch_status_padded [0:15];

    // Combinational host address decode
    logic       w_is_cfg, r_is_cfg;
    logic [3:0] w_ch, r_ch;
    logic       w_wsel, r_wsel;
    logic [4:0] w_slot, r_slot;
    logic [1:0] w_bsel, r_bsel;
    logic [7:0] w_loc, r_loc;

    // Reset/reload default table for config_bits[0:59]
    logic [7:0] cfg_defaults [0:59];

    always_comb begin : cfg_default_table
        for (int idx = 0; idx < 60; idx++) begin
            cfg_defaults[idx] = 8'h00;
        end
        cfg_defaults[BUFFER]     = 8'hA3;
        cfg_defaults[SHA_3]      = 8'h33;
        cfg_defaults[SHA_4]      = 8'h33;
        cfg_defaults[SHA_5]      = 8'h33;
        cfg_defaults[SHA_6]      = 8'h33;
        cfg_defaults[ADC_0]      = 8'h0B;
        cfg_defaults[REF_0]      = 8'hF1;
        cfg_defaults[REF_1]      = 8'h29;
        cfg_defaults[REF_2]      = 8'h8D;
        cfg_defaults[REF_3]      = 8'h65;
        cfg_defaults[REF_4]      = 8'h55;
        cfg_defaults[REF_5]      = 8'hFF;
        cfg_defaults[REF_6]      = 8'hFF;
        cfg_defaults[REF_7]      = 8'hFF;
        cfg_defaults[REF_8]      = 8'hFF;
        cfg_defaults[REF_9]      = 8'h04;
        cfg_defaults[REF_12]     = 8'hFF;
        cfg_defaults[REF_13]     = 8'h2F;
        cfg_defaults[CMOS_REF_0] = 8'hDF;
        cfg_defaults[CMOS_REF_1] = 8'h33;
        cfg_defaults[CMOS_REF_2] = 8'h89;
        cfg_defaults[CMOS_REF_3] = 8'h67;
        cfg_defaults[CMOS_REF_4] = 8'h15;
        cfg_defaults[CMOS_REF_5] = 8'hFF;
        cfg_defaults[CMOS_REF_6] = 8'hFF;
        cfg_defaults[CAL_0]      = 8'h00;
        cfg_defaults[CAL_1]      = 8'h78; // meas_cycles=4'hF, cal_stages[2:0]=3'd0 (MSB in CAL_8[7] -> 8)
        cfg_defaults[CAL_2]      = 8'h00;
        cfg_defaults[CAL_CH_EN_LO] = 8'hFF;
        cfg_defaults[CAL_CH_EN_HI] = 8'hFF;
        cfg_defaults[CAL_5]      = 8'h04; // [3:0] nl_cal_stages=4, [4] nl_cal_mode=0 (PWL), [5] nl_cal_en=0
        cfg_defaults[CAL_8]      = 8'h80; // [7] cal_stages[3]=1 -> default 8 calibrated stages
        cfg_defaults[OVERFLOW]   = 8'h01;
        cfg_defaults[BACKEND_0]  = 8'h04;
        cfg_defaults[BACKEND_1]  = 8'h10;
        cfg_defaults[BACKEND_3]  = 8'hCD;
        cfg_defaults[BACKEND_4]  = 8'hAB;
        cfg_defaults[BACKEND_5]  = 8'h34;
        cfg_defaults[BACKEND_6]  = 8'h12;
        cfg_defaults[SD_DAC_CFG] = 8'h06; // dither_en=1, dither_bits=2'd1, 1st-order NRZ, override off
    end : cfg_default_table

    always_comb begin : addr_and_status_decode
        w_is_cfg = host_waddr[EXT_ADDR_W-1];
        w_ch     = host_waddr[11:8];
        w_wsel   = host_waddr[7];
        w_slot   = host_waddr[6:2];
        w_bsel   = host_waddr[1:0];
        w_loc    = host_waddr[7:0];

        r_is_cfg = host_raddr[EXT_ADDR_W-1];
        r_ch     = host_raddr[11:8];
        r_wsel   = host_raddr[7];
        r_slot   = host_raddr[6:2];
        r_bsel   = host_raddr[1:0];
        r_loc    = host_raddr[7:0];

        busy_padded = 16'h0000;
        done_padded = 16'h0000;
        ovf_padded  = 16'h0000;
        for (int c = 0; c < 16; c++) begin
            ch_status_padded[c] = 8'h00;
        end
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            busy_padded[c]      = core_busy[c];
            done_padded[c]      = cal_done[c];
            ovf_padded[c]       = overflow_sticky[c];
            ch_status_padded[c] = {overflow_sticky[c], cal_done[c], core_busy[c],
                                   {(5 - STAGE_W){1'b0}}, core_stage[c]};
        end
    end : addr_and_status_decode

    always_ff @(posedge clk or negedge reset_n) begin : regfile_seq
        if (!reset_n) begin
            host_rdata      <= 8'h00;
            core_busy_d     <= '0;
            cal_done        <= '0;
            overflow_sticky <= '0;

            for (int c = 0; c < NUM_CHANNELS; c++) begin
                for (int s = 0; s < NUM_STAGES; s++) begin
                    w2[c][s] <=  def_w2[s];
                    w0[c][s] <= -def_w2[s];
                end
                adc_gain[c]   <= '0;
                adc_offset[c] <= '0;
            end

            for (int idx = 0; idx < 60; idx++) begin
                config_bits[idx] <= cfg_defaults[idx];
            end
            for (int d = 0; d < 16; d++) begin
                diag_regs[d] <= 8'h00;
            end
        end else begin
            core_busy_d <= core_busy;

            // 1. Calibration weight & gain/offset updates (host write first, core has priority)
            if (load_calib_defaults) begin
                for (int c = 0; c < NUM_CHANNELS; c++) begin
                    for (int s = 0; s < NUM_STAGES; s++) begin
                        w2[c][s] <=  def_w2[s];
                        w0[c][s] <= -def_w2[s];
                    end
                    adc_gain[c]   <= '0;
                    adc_offset[c] <= '0;
                end
            end else begin
                // Host byte write into channel bank
                if (host_we && !w_is_cfg &&
                    (int'(w_ch) < NUM_CHANNELS) && (int'(w_bsel) < NUM_BYTES)) begin
                    if (w_slot == GAIN_OFF_SLOT) begin
                        if (w_wsel) begin
                            adc_offset[int'(w_ch)][int'(w_bsel) * 8 +: 8] <= host_wdata;
                        end else begin
                            adc_gain[int'(w_ch)][int'(w_bsel) * 8 +: 8]   <= host_wdata;
                        end
                    end else if (int'(w_slot) < NUM_STAGES) begin
                        if (w_wsel) begin
                            w2[int'(w_ch)][int'(w_slot)][int'(w_bsel) * 8 +: 8] <= host_wdata;
                        end else begin
                            w0[int'(w_ch)][int'(w_slot)][int'(w_bsel) * 8 +: 8] <= host_wdata;
                        end
                    end
                end

                // Native single-cycle parallel core writes (highest priority per channel)
                for (int c = 0; c < NUM_CHANNELS; c++) begin
                    if (core_clear_regs[c]) begin
                        for (int s = 0; s < NUM_CAL_STAGES; s++) begin
                            if ((s + 1) <= int'(cal_stages)) begin
                                w0[c][s] <= '0;
                                w2[c][s] <= '0;
                            end
                        end
                    end else if (core_we[c]) begin
                        if (core_o_sel[c]) begin
                            adc_offset[c] <= core_wdata[c];
                        end else if (core_g_sel[c]) begin
                            adc_gain[c]   <= core_wdata[c];
                        end else if (int'(core_stage[c]) < NUM_STAGES) begin
                            if (core_weight_sel[c]) begin
                                w2[c][int'(core_stage[c])] <= core_wdata[c];
                            end else begin
                                w0[c][int'(core_stage[c])] <= core_wdata[c];
                            end
                        end
                    end
                end
            end

            // 2. Global configuration register updates
            if (load_config_defaults) begin
                for (int idx = 0; idx < 60; idx++) begin
                    config_bits[idx] <= cfg_defaults[idx];
                end
            end else if (host_we && w_is_cfg && (int'(w_loc) < 60)) begin
                config_bits[int'(w_loc)] <= host_wdata;
            end

            // 3. Core-writeable sticky status (cal_done & overflow_sticky) with host W1C
            for (int c = 0; c < NUM_CHANNELS; c++) begin
                // Calibration done: cleared when busy rises or on host W1C, set on busy fall
                if (!core_busy[c] && core_busy_d[c]) begin
                    cal_done[c] <= 1'b1;
                end else if (core_busy[c] && !core_busy_d[c]) begin
                    cal_done[c] <= 1'b0;
                end else if (host_we && w_is_cfg &&
                             (((int'(w_loc) == STATUS_DONE_LO) && (c < 8)  && host_wdata[c]) ||
                              ((int'(w_loc) == STATUS_DONE_HI) && (c >= 8) && (c < 16) && host_wdata[c - 8]))) begin
                    cal_done[c] <= 1'b0;
                end

                // Overflow sticky: set on core overflow_flag, cleared on host W1C
                if (core_overflow[c]) begin
                    overflow_sticky[c] <= 1'b1;
                end else if (host_we && w_is_cfg &&
                             (((int'(w_loc) == STATUS_OVF_LO) && (c < 8)  && host_wdata[c]) ||
                              ((int'(w_loc) == STATUS_OVF_HI) && (c >= 8) && (c < 16) && host_wdata[c - 8]))) begin
                    overflow_sticky[c] <= 1'b0;
                end
            end

            // 4. Core-writeable 16-byte diagnostic scratchpad
            if (core_diag_we) begin
                diag_regs[core_diag_addr] <= core_diag_wdata;
            end

            // 5. Host synchronous byte readback (never blocks core writes)
            if (host_re) begin
                if (!r_is_cfg) begin
                    if ((int'(r_ch) < NUM_CHANNELS) && (int'(r_bsel) < NUM_BYTES)) begin
                        if (r_slot == GAIN_OFF_SLOT) begin
                            host_rdata <= r_wsel
                                ? adc_offset[int'(r_ch)][int'(r_bsel) * 8 +: 8]
                                : adc_gain[int'(r_ch)][int'(r_bsel) * 8 +: 8];
                        end else if (int'(r_slot) < NUM_STAGES) begin
                            host_rdata <= r_wsel
                                ? w2[int'(r_ch)][int'(r_slot)][int'(r_bsel) * 8 +: 8]
                                : w0[int'(r_ch)][int'(r_slot)][int'(r_bsel) * 8 +: 8];
                        end else begin
                            host_rdata <= 8'h00;
                        end
                    end else begin
                        host_rdata <= 8'h00;
                    end
                end else begin
                    if (int'(r_loc) < 60) begin
                        host_rdata <= config_bits[int'(r_loc)];
                    end else if (int'(r_loc) == STATUS_BUSY_LO) begin
                        host_rdata <= busy_padded[7:0];
                    end else if (int'(r_loc) == STATUS_BUSY_HI) begin
                        host_rdata <= busy_padded[15:8];
                    end else if (int'(r_loc) == STATUS_DONE_LO) begin
                        host_rdata <= done_padded[7:0];
                    end else if (int'(r_loc) == STATUS_DONE_HI) begin
                        host_rdata <= done_padded[15:8];
                    end else if (int'(r_loc) == STATUS_OVF_LO) begin
                        host_rdata <= ovf_padded[7:0];
                    end else if (int'(r_loc) == STATUS_OVF_HI) begin
                        host_rdata <= ovf_padded[15:8];
                    end else if ((int'(r_loc) >= DIAG_BASE) && (int'(r_loc) < (DIAG_BASE + 16))) begin
                        host_rdata <= diag_regs[int'(r_loc) - DIAG_BASE];
                    end else if ((int'(r_loc) >= CH_STATUS_BASE) && (int'(r_loc) < (CH_STATUS_BASE + 16))) begin
                        host_rdata <= ch_status_padded[int'(r_loc) - CH_STATUS_BASE];
                    end else begin
                        host_rdata <= 8'h00;
                    end
                end
            end
        end
    end : regfile_seq

endmodule : regfile
