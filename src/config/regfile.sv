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
//                    [7:0]  = config (0..55), status (64..69),
//                             diag (80..95), or per-ch status (96..111)
//==============================================================================
module regfile #(
    parameter int NUM_CHANNELS   = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES     = gigasphere_pkg::NUM_STAGES,
    parameter int DATA_WIDTH     = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int NUM_CAL_STAGES = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int  STAGE_W        = 3,
    parameter int  EXT_ADDR_W           = gigasphere_pkg::EXT_ADDR_W,
    parameter real NOMINAL_RADIX        = gigasphere_pkg::NOMINAL_STAGE_GAIN,
    parameter bit  HYBRID_180NM_WEIGHTS = 1'b0,
    parameter real BACKEND_RADIX        = 2.0
) (
    output logic [7:0]                config_bits [0:55],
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
    input  logic                      reset_n,
    // Optional 180 nm audit outputs (adc_offset & NL PWL LUT / coeffs)
    output logic [DATA_WIDTH-1:0]     adc_offset_out [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c3_pk_out   [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c5_pk_out   [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c7_pk_out   [0:NUM_CHANNELS-1],
    output logic [11:0]               lut_rho_out    [0:15],
    output logic [11:0]               lut_c3_out     [0:15],
    output logic [11:0]               lut_c5_out     [0:15],
    output logic [11:0]               lut_c7_out     [0:15],
    // Test-bus & diagnostic register outputs / live RO inputs
    output logic [7:0]                tb_cfg_bits    [0:7],
    output logic                      snap_trig_pulse,
    output logic                      snap_fifo_pop,
    output logic                      diag_clear_pulse,
    output logic                      cal_step_go_pulse,
    input  logic [DATA_WIDTH-1:0]     snap_adc_in,
    input  logic [NUM_STAGES-1:0]     snap_msb_in,
    input  logic [NUM_STAGES-1:0]     snap_lsb_in,
    input  logic [DATA_WIDTH-1:0]     diag_min_in,
    input  logic [DATA_WIDTH-1:0]     diag_max_in,
    input  logic [NUM_STAGES-1:0]     stage_d00_in,
    input  logic [NUM_STAGES-1:0]     stage_d01_in,
    input  logic [NUM_STAGES-1:0]     stage_d10_in,
    input  logic [NUM_STAGES-1:0]     stage_b11_in,
    input  logic [7:0]                fifo_status_in,
    input  logic [7:0]                step_status_in,
    input  logic [7:0]                step_meta_in,
    input  logic [DATA_WIDTH-1:0]     step_meas_in,
    input  logic [15:0]               ring_osc_cnt_in,
    // Core write port for autonomous bootstrap NL coefficient updates
    input  logic                      core_nl_we,
    input  logic [3:0]                core_nl_ch,
    input  logic [1:0]                core_nl_stg,
    input  logic [11:0]               core_nl_c3,
    input  logic [11:0]               core_nl_c5,
    input  logic [11:0]               core_nl_c7,
    input  logic [11:0]               core_nl_rho
);

    `include "config_word_defs.sv"

    localparam int NUM_BYTES        = (DATA_WIDTH + 7) / 8;
    localparam int WEIGHT_SHIFT_MSB = (DATA_WIDTH > (NUM_STAGES + 1))
                                    ? (DATA_WIDTH - 3)
                                    : (NUM_STAGES - 1);
    localparam logic [4:0] GAIN_OFF_SLOT = 5'h1F;

    // Radix-adjusted default stage weights (uniform NOMINAL_RADIX and hybrid 180 nm)
    logic [DATA_WIDTH-1:0] def_w2     [0:NUM_STAGES-1];
    logic [DATA_WIDTH-1:0] def_w2_hyb [0:NUM_STAGES-1];
    genvar gs;
    generate
        for (gs = 0; gs < NUM_STAGES; gs++) begin : gen_def_w
            localparam int unsigned W2_VAL = int'(real'(1 << WEIGHT_SHIFT_MSB) / (NOMINAL_RADIX ** gs));
            // Hybrid 180 nm ruler: Stages 0..7 use NOMINAL_RADIX (1.9), Stages 8..17 use BACKEND_RADIX (2.0)
            localparam real HYB_SCALE = (gs < 8)
                ? (NOMINAL_RADIX ** gs)
                : ((NOMINAL_RADIX ** 8) * (BACKEND_RADIX ** (gs - 8)));
            localparam int unsigned W2_HYB_VAL = int'(real'(1 << WEIGHT_SHIFT_MSB) / HYB_SCALE);
            assign def_w2[gs]     = DATA_WIDTH'(W2_VAL);
            assign def_w2_hyb[gs] = DATA_WIDTH'(W2_HYB_VAL);
        end
    endgenerate

    // Per-channel diagnostic, NL coeff, and shared 16-knot PWL ML LUT registers
    logic [DATA_WIDTH-1:0]   adc_gain   [0:NUM_CHANNELS-1];
    logic [DATA_WIDTH-1:0]   adc_offset [0:NUM_CHANNELS-1];
    logic [11:0]             nl_c3      [0:NUM_CHANNELS-1][0:3];
    logic [11:0]             nl_c5      [0:NUM_CHANNELS-1][0:3];
    logic [11:0]             nl_c7      [0:NUM_CHANNELS-1][0:3];
    logic [11:0]             nl_rho     [0:NUM_CHANNELS-1][0:3];
    logic [11:0]             lut_rho    [0:15];
    logic [11:0]             lut_c3     [0:15];
    logic [11:0]             lut_c5     [0:15];
    logic [11:0]             lut_c7     [0:15];

    // SPICE-seeded 16-knot PWL ML LUT defaults (from gain_vs_vod_polyfit.csv + manifold)
    localparam logic [11:0] DEF_LUT_RHO [0:15] = '{
        12'd0,   12'd21,  12'd54,  12'd96,  12'd144, 12'd197, 12'd254, 12'd315,
        12'd379, 12'd447, 12'd519, 12'd593, 12'd669, 12'd749, 12'd831, 12'd915
    };
    localparam logic [11:0] DEF_LUT_C3 [0:15] = '{
        12'd0,   12'd9,   12'd10,  12'd12,  12'd14,  12'd16,  12'd18,  12'd19,
        12'd20,  12'd21,  12'd22,  12'd23,  12'd24,  12'd25,  12'd26,  12'd25
    };
    localparam logic [11:0] DEF_LUT_C5 [0:15] = '{
        12'd0,   12'd3,   12'd4,   12'd4,   12'd5,   12'd5,   12'd5,   12'd5,
        12'd5,   12'd4,   12'd3,   12'd2,   12'd1,   12'd1,   12'd0,   12'd0
    };
    localparam logic [11:0] DEF_LUT_C7 [0:15] = '{
        12'd0,   12'd10,  12'd13,  12'd18,  12'd25,  12'd37,  12'd53,  12'd72,
        12'd94,  12'd117, 12'd141, 12'd166, 12'd194, 12'd224, 12'd255, 12'd280
    };

    always_comb begin : nl_out_pack
        for (int c = 0; c < NUM_CHANNELS; c++) begin
            adc_offset_out[c] = adc_offset[c];
            for (int k = 0; k < 4; k++) begin
                nl_c3_pk_out[c][k*12 +: 12] = nl_c3[c][k];
                nl_c5_pk_out[c][k*12 +: 12] = nl_c5[c][k];
                nl_c7_pk_out[c][k*12 +: 12] = nl_c7[c][k];
            end
        end
        for (int k = 0; k < 16; k++) begin
            lut_rho_out[k] = lut_rho[k];
            lut_c3_out[k]  = lut_c3[k];
            lut_c5_out[k]  = lut_c5[k];
            lut_c7_out[k]  = lut_c7[k];
        end
    end : nl_out_pack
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

    // Reset/reload default table for config_bits[0:55]
    logic [7:0] cfg_defaults [0:55];

    always_comb begin : cfg_default_table
        for (int idx = 0; idx < 56; idx++) begin
            cfg_defaults[idx] = 8'h00;
        end
        cfg_defaults[BUFFER]     = 8'hA3;
        cfg_defaults[AAF_0]      = 8'h01; // Default AAF_BW = 2'b01 (20 MHz; 00=15, 01=20, 10=25, 11=30 MHz)
        cfg_defaults[AAF_1]      = 8'h00; // Default AAF_GAIN = 1x, offset trim = 0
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
        cfg_defaults[CAL_1]      = 8'h7F;
        cfg_defaults[CAL_2]      = 8'h00;
        cfg_defaults[CAL_6]      = 8'h57;
        cfg_defaults[CAL_7]      = 8'h20;
        cfg_defaults[CAL_8]      = HYBRID_180NM_WEIGHTS ? 8'hFF : 8'h1F;
        cfg_defaults[CAL_9]      = 8'h08;
        cfg_defaults[CAL_CH_EN_LO] = 8'hFF;
        cfg_defaults[CAL_CH_EN_HI] = 8'hFF;
        cfg_defaults[OVERFLOW]   = 8'h01;
        cfg_defaults[BACKEND_0]  = 8'h04;
        cfg_defaults[BACKEND_1]  = 8'h10;
        cfg_defaults[BACKEND_3]  = 8'hCD;
        cfg_defaults[BACKEND_4]  = 8'hAB;
        cfg_defaults[BACKEND_5]  = 8'h34;
        cfg_defaults[BACKEND_6]  = 8'h12;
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
                                   2'b00, core_stage[c]};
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
                    w2[c][s] <=  HYBRID_180NM_WEIGHTS ? def_w2_hyb[s] : def_w2[s];
                    w0[c][s] <= -(HYBRID_180NM_WEIGHTS ? def_w2_hyb[s] : def_w2[s]);
                end
                adc_gain[c]   <= '0;
                adc_offset[c] <= '0;
                for (int k = 0; k < 4; k++) begin
                    nl_c3[c][k]  <= 12'd0;
                    nl_c5[c][k]  <= 12'd0;
                    nl_c7[c][k]  <= 12'd0;
                    nl_rho[c][k] <= 12'd0;
                end
            end
            for (int k = 0; k < 16; k++) begin
                lut_rho[k] <= DEF_LUT_RHO[k];
                lut_c3[k]  <= DEF_LUT_C3[k];
                lut_c5[k]  <= DEF_LUT_C5[k];
                lut_c7[k]  <= DEF_LUT_C7[k];
            end

            for (int idx = 0; idx < 56; idx++) begin
                config_bits[idx] <= cfg_defaults[idx];
            end
            for (int idx = 0; idx < 8; idx++) begin
                tb_cfg_bits[idx] <= 8'h00;
            end
            snap_trig_pulse   <= 1'b0;
            snap_fifo_pop     <= 1'b0;
            diag_clear_pulse  <= 1'b0;
            cal_step_go_pulse <= 1'b0;
            for (int d = 0; d < 16; d++) begin
                diag_regs[d] <= 8'h00;
            end
        end else begin
            core_busy_d       <= core_busy;
            snap_trig_pulse   <= 1'b0;
            snap_fifo_pop     <= 1'b0;
            diag_clear_pulse  <= 1'b0;
            cal_step_go_pulse <= 1'b0;

            // 1. Calibration weight & gain/offset updates (host write first, core has priority)
            if (load_calib_defaults) begin
                for (int c = 0; c < NUM_CHANNELS; c++) begin
                    for (int s = 0; s < NUM_STAGES; s++) begin
                        if (config_bits[CAL_8][6]) begin
                            w2[c][s] <=  def_w2_hyb[s];
                            w0[c][s] <= -def_w2_hyb[s];
                        end else begin
                            w2[c][s] <=  def_w2[s];
                            w0[c][s] <= -def_w2[s];
                        end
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
                    end else if ((w_slot >= NL_COEFF_SLOT_BASE) && (w_slot < (NL_COEFF_SLOT_BASE + 5'd4))) begin
                        automatic int ns = int'(w_slot - NL_COEFF_SLOT_BASE);
                        if (!w_wsel) begin
                            unique case (w_bsel)
                                2'd0: nl_c3[int'(w_ch)][ns][7:0]  <= host_wdata;
                                2'd1: begin
                                    nl_c3[int'(w_ch)][ns][11:8] <= host_wdata[3:0];
                                    nl_c5[int'(w_ch)][ns][3:0]  <= host_wdata[7:4];
                                end
                                2'd2: nl_c5[int'(w_ch)][ns][11:4] <= host_wdata;
                                default: ;
                            endcase
                        end else begin
                            unique case (w_bsel)
                                2'd0: nl_c7[int'(w_ch)][ns][7:0]   <= host_wdata;
                                2'd1: begin
                                    nl_c7[int'(w_ch)][ns][11:8]  <= host_wdata[3:0];
                                    nl_rho[int'(w_ch)][ns][3:0]  <= host_wdata[7:4];
                                end
                                2'd2: nl_rho[int'(w_ch)][ns][11:4] <= host_wdata;
                                default: ;
                            endcase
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

            // 1b. Core NL coefficient write port (autonomous Mode-0 bootstrap controller)
            if (core_nl_we && (int'(core_nl_ch) < NUM_CHANNELS)) begin
                nl_c3[int'(core_nl_ch)][int'(core_nl_stg)]  <= core_nl_c3;
                nl_c5[int'(core_nl_ch)][int'(core_nl_stg)]  <= core_nl_c5;
                nl_c7[int'(core_nl_ch)][int'(core_nl_stg)]  <= core_nl_c7;
                nl_rho[int'(core_nl_ch)][int'(core_nl_stg)] <= core_nl_rho;
            end

            // 2. Global configuration & PWL ML LUT register updates
            if (load_config_defaults) begin
                for (int idx = 0; idx < 56; idx++) begin
                    config_bits[idx] <= cfg_defaults[idx];
                end
                for (int idx = 0; idx < 8; idx++) begin
                    tb_cfg_bits[idx] <= 8'h00;
                end
            end else if (host_we && w_is_cfg && (int'(w_loc) < 56)) begin
                config_bits[int'(w_loc)] <= host_wdata;
                if ((int'(w_loc) == CAL_5) && host_wdata[7]) begin
                    for (int k = 0; k < 16; k++) begin
                        lut_rho[k] <= DEF_LUT_RHO[k];
                        lut_c3[k]  <= DEF_LUT_C3[k];
                        lut_c5[k]  <= DEF_LUT_C5[k];
                        lut_c7[k]  <= DEF_LUT_C7[k];
                    end
                end
            end else if (host_we && w_is_cfg && (int'(w_loc) >= 56) && (int'(w_loc) < 64)) begin
                tb_cfg_bits[int'(w_loc) - 56] <= host_wdata;
                if (int'(w_loc) == STEP_CTRL) begin
                    if (host_wdata[1]) cal_step_go_pulse <= 1'b1;
                    if (host_wdata[5]) snap_trig_pulse   <= 1'b1;
                    if (host_wdata[7]) diag_clear_pulse  <= 1'b1;
                    // Auto-clear W1P bits [7],[5],[1] in stored register
                    tb_cfg_bits[STEP_CTRL - 56] <= host_wdata & 8'h5D;
                end
            end else if (host_we && w_is_cfg && (int'(w_loc) >= NL_LUT_BASE)) begin
                automatic int lk = (int'(w_loc) - NL_LUT_BASE) >> 3;
                automatic int lb = (int'(w_loc) - NL_LUT_BASE) & 7;
                if (lk < 16) begin
                    unique case (lb)
                        0: lut_rho[lk][7:0]  <= host_wdata;
                        1: lut_rho[lk][11:8] <= host_wdata[3:0];
                        2: lut_c3[lk][7:0]   <= host_wdata;
                        3: lut_c3[lk][11:8]  <= host_wdata[3:0];
                        4: lut_c5[lk][7:0]   <= host_wdata;
                        5: lut_c5[lk][11:8]  <= host_wdata[3:0];
                        6: lut_c7[lk][7:0]   <= host_wdata;
                        7: lut_c7[lk][11:8]  <= host_wdata[3:0];
                        default: ;
                    endcase
                end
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
                        end else if ((r_slot >= NL_COEFF_SLOT_BASE) && (r_slot < (NL_COEFF_SLOT_BASE + 5'd4))) begin
                            automatic int rns = int'(r_slot - NL_COEFF_SLOT_BASE);
                            if (!r_wsel) begin
                                unique case (r_bsel)
                                    2'd0:    host_rdata <= nl_c3[int'(r_ch)][rns][7:0];
                                    2'd1:    host_rdata <= {nl_c5[int'(r_ch)][rns][3:0], nl_c3[int'(r_ch)][rns][11:8]};
                                    2'd2:    host_rdata <= nl_c5[int'(r_ch)][rns][11:4];
                                    default: host_rdata <= 8'h00;
                                endcase
                            end else begin
                                unique case (r_bsel)
                                    2'd0:    host_rdata <= nl_c7[int'(r_ch)][rns][7:0];
                                    2'd1:    host_rdata <= {nl_rho[int'(r_ch)][rns][3:0], nl_c7[int'(r_ch)][rns][11:8]};
                                    2'd2:    host_rdata <= nl_rho[int'(r_ch)][rns][11:4];
                                    default: host_rdata <= 8'h00;
                                endcase
                            end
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
                    if (int'(r_loc) < 56) begin
                        host_rdata <= config_bits[int'(r_loc)];
                    end else if ((int'(r_loc) >= 56) && (int'(r_loc) < 64)) begin
                        host_rdata <= tb_cfg_bits[int'(r_loc) - 56];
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
                    end else if (int'(r_loc) == CHIP_ID_REV) begin
                        host_rdata <= 8'h12;
                    end else if (int'(r_loc) == STEP_STATUS) begin
                        host_rdata <= step_status_in;
                    end else if (int'(r_loc) == STEP_META) begin
                        host_rdata <= step_meta_in;
                    end else if (int'(r_loc) == RING_OSC_CNT_LO) begin
                        host_rdata <= ring_osc_cnt_in[7:0];
                    end else if (int'(r_loc) == RING_OSC_CNT_HI) begin
                        host_rdata <= ring_osc_cnt_in[15:8];
                    end else if (int'(r_loc) == FIFO_STATUS) begin
                        host_rdata <= fifo_status_in;
                    end else if (int'(r_loc) == STEP_MEAS_B0) begin
                        host_rdata <= step_meas_in[7:0];
                    end else if (int'(r_loc) == STEP_MEAS_B1) begin
                        host_rdata <= step_meas_in[15:8];
                    end else if (int'(r_loc) == STEP_MEAS_B2) begin
                        host_rdata <= step_meas_in[23:16];
                    end else if ((int'(r_loc) >= DIAG_BASE) && (int'(r_loc) < (DIAG_BASE + 16))) begin
                        host_rdata <= diag_regs[int'(r_loc) - DIAG_BASE];
                    end else if ((int'(r_loc) >= CH_STATUS_BASE) && (int'(r_loc) < (CH_STATUS_BASE + 16))) begin
                        host_rdata <= ch_status_padded[int'(r_loc) - CH_STATUS_BASE];
                    end else if (int'(r_loc) == SNAP_ADC_B0) begin
                        host_rdata <= snap_adc_in[7:0];
                    end else if (int'(r_loc) == SNAP_ADC_B1) begin
                        host_rdata <= snap_adc_in[15:8];
                    end else if (int'(r_loc) == SNAP_ADC_B2) begin
                        host_rdata    <= snap_adc_in[23:16];
                        snap_fifo_pop <= 1'b1;
                    end else if (int'(r_loc) == SNAP_MSB_B0) begin
                        host_rdata <= snap_msb_in[7:0];
                    end else if (int'(r_loc) == SNAP_MSB_B1) begin
                        host_rdata <= snap_msb_in[15:8];
                    end else if (int'(r_loc) == SNAP_MSB_B2) begin
                        automatic logic [23:0] msb24 = 24'(snap_msb_in);
                        host_rdata <= msb24[23:16];
                    end else if (int'(r_loc) == SNAP_LSB_B0) begin
                        host_rdata <= snap_lsb_in[7:0];
                    end else if (int'(r_loc) == SNAP_LSB_B1) begin
                        host_rdata <= snap_lsb_in[15:8];
                    end else if (int'(r_loc) == SNAP_LSB_B2) begin
                        automatic logic [23:0] lsb24 = 24'(snap_lsb_in);
                        host_rdata <= lsb24[23:16];
                    end else if (int'(r_loc) == DIAG_MIN_B0) begin
                        host_rdata <= diag_min_in[7:0];
                    end else if (int'(r_loc) == DIAG_MIN_B1) begin
                        host_rdata <= diag_min_in[15:8];
                    end else if (int'(r_loc) == DIAG_MIN_B2) begin
                        host_rdata <= diag_min_in[23:16];
                    end else if (int'(r_loc) == DIAG_MAX_B0) begin
                        host_rdata <= diag_max_in[7:0];
                    end else if (int'(r_loc) == DIAG_MAX_B1) begin
                        host_rdata <= diag_max_in[15:8];
                    end else if (int'(r_loc) == DIAG_MAX_B2) begin
                        host_rdata <= diag_max_in[23:16];
                    end else if (int'(r_loc) == STAGE_COV_DATA) begin
                        automatic logic [23:0] cov_word;
                        unique case (tb_cfg_bits[DIAG_SEL - 56][7:6])
                            2'b00: cov_word = 24'(stage_d00_in);
                            2'b01: cov_word = 24'(stage_d01_in);
                            2'b10: cov_word = 24'(stage_d10_in);
                            2'b11: cov_word = 24'(stage_b11_in);
                        endcase
                        unique case (tb_cfg_bits[DIAG_SEL - 56][5:4])
                            2'b00:   host_rdata <= cov_word[7:0];
                            2'b01:   host_rdata <= cov_word[15:8];
                            default: host_rdata <= cov_word[23:16];
                        endcase
                    end else if (int'(r_loc) >= NL_LUT_BASE) begin
                        automatic int rlk = (int'(r_loc) - NL_LUT_BASE) >> 3;
                        automatic int rlb = (int'(r_loc) - NL_LUT_BASE) & 7;
                        if (rlk < 16) begin
                            unique case (rlb)
                                0: host_rdata <= lut_rho[rlk][7:0];
                                1: host_rdata <= {4'd0, lut_rho[rlk][11:8]};
                                2: host_rdata <= lut_c3[rlk][7:0];
                                3: host_rdata <= {4'd0, lut_c3[rlk][11:8]};
                                4: host_rdata <= lut_c5[rlk][7:0];
                                5: host_rdata <= {4'd0, lut_c5[rlk][11:8]};
                                6: host_rdata <= lut_c7[rlk][7:0];
                                7: host_rdata <= {4'd0, lut_c7[rlk][11:8]};
                                default: host_rdata <= 8'h00;
                            endcase
                        end else begin
                            host_rdata <= 8'h00;
                        end
                    end else begin
                        host_rdata <= 8'h00;
                    end
                end
            end
        end
    end : regfile_seq

endmodule : regfile
