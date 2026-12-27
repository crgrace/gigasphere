//==============================================================================
// Module: nl_delta_lut
// Description: Synthesizable per-channel 9-MSB addressed 512 x 9-bit signed
//              Delta Correction LUT (sQ2.6 on LSB_14 = 1/64 LSB_14 step, range
//              [-4.000, +3.984] LSB_14) with single-cycle direct LSB bypass
//              addition. Maps cleanly to a 512x9 SRAM / RF macro in 180nm.
//
// Scaling on 24-bit signed d_lin bus (full scale [-2^22, +2^22) = 2^23 counts):
//   - 1 LSB_14    = 2^23 / 2^14 = 512 counts
//   - 1/64 LSB_14 = 8 counts (delta_9b <<< 3)
//   - LUT addr    = clamp(d_lin + 2^22, 0, 2^23-1)[22:14]  (9 MSBs: 0..511)
//==============================================================================
module nl_delta_lut #(
    parameter int DATA_WIDTH  = 24,
    parameter int ADDR_BITS   = 9,
    parameter int DELTA_BITS  = 9
) (
    output logic signed [DATA_WIDTH-1:0] d_corr,     // Corrected output word
    output logic        [ADDR_BITS-1:0]  lut_addr,   // Active read address (diag)
    output logic signed [DELTA_BITS-1:0] lut_rdata,  // Active/debug read word
    input  logic                         en,         // 1: apply LUT delta; 0: exact bypass
    input  logic signed [DATA_WIDTH-1:0] d_lin,      // Tier-1 linearly calibrated input
    // Calibration / SPI write port
    input  logic                         wr_en,
    input  logic        [ADDR_BITS-1:0]  wr_addr,
    input  logic signed [DELTA_BITS-1:0] wr_data,
    // Optional debug read override
    input  logic                         dbg_rd_en,
    input  logic        [ADDR_BITS-1:0]  dbg_rd_addr,
    input  logic                         clk,
    input  logic                         reset_n
);
    timeunit 1ns;
    timeprecision 10ps;

    localparam int DEPTH = (1 << ADDR_BITS); // 512 entries

    // 512 x 9-bit signed storage (synthesizable as SRAM / register file macro)
    logic signed [DELTA_BITS-1:0] mem [0:DEPTH-1];

    // Map signed 24-bit d_lin to unsigned 23-bit code [0 .. 2^23 - 1]
    localparam logic signed [DATA_WIDTH-1:0] FS_HALF = DATA_WIDTH'(1) <<< (DATA_WIDTH - 2); // 2^22
    localparam logic signed [DATA_WIDTH-1:0] FS_MAX  = (DATA_WIDTH'(1) <<< (DATA_WIDTH - 1)) - 1; // 2^23 - 1

    logic signed [DATA_WIDTH-1:0] d_shifted;
    logic        [DATA_WIDTH-2:0] d_unsigned;
    logic        [ADDR_BITS-1:0]  rd_addr;
    logic signed [DELTA_BITS-1:0] delta_val;
    logic signed [DATA_WIDTH-1:0] delta_ext;
    logic signed [DATA_WIDTH:0]   sum_ext;

    always_comb begin
        d_shifted = d_lin + FS_HALF;
        if (d_shifted < 0) begin
            d_unsigned = '0;
        end else if (d_shifted > FS_MAX) begin
            d_unsigned = FS_MAX[DATA_WIDTH-2:0];
        end else begin
            d_unsigned = d_shifted[DATA_WIDTH-2:0];
        end

        lut_addr  = d_unsigned[DATA_WIDTH-2 -: ADDR_BITS];
        rd_addr   = dbg_rd_en ? dbg_rd_addr : lut_addr;
        delta_val = mem[rd_addr];
        lut_rdata = delta_val;

        // Align sQ2.6 LSB_14 delta to DATA_WIDTH grid (LSB_14 = 2^9 counts -> 1/64 LSB_14 = 2^3)
        delta_ext = {{(DATA_WIDTH - DELTA_BITS){delta_val[DELTA_BITS-1]}}, delta_val} <<< 3;
        sum_ext   = $signed({d_lin[DATA_WIDTH-1], d_lin}) + $signed({delta_ext[DATA_WIDTH-1], delta_ext});

        if (!en) begin
            d_corr = d_lin;
        end else if (sum_ext > $signed({1'b0, 1'b0, {(DATA_WIDTH-1){1'b1}}})) begin
            d_corr = {1'b0, {(DATA_WIDTH-1){1'b1}}};
        end else if (sum_ext < $signed({1'b1, 1'b1, {(DATA_WIDTH-1){1'b0}}})) begin
            d_corr = {1'b1, {(DATA_WIDTH-1){1'b0}}};
        end else begin
            d_corr = sum_ext[DATA_WIDTH-1:0];
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin : lut_mem_seq
        if (!reset_n) begin
            for (int k = 0; k < DEPTH; k++) begin
                mem[k] <= '0;
            end
        end else if (wr_en) begin
            mem[wr_addr] <= wr_data;
        end
    end : lut_mem_seq

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (reset_n) begin
            if (!en) begin
                assert (d_corr === d_lin)
                    else $error("nl_delta_lut: bypass violated (d_corr=%0d != d_lin=%0d)", d_corr, d_lin);
            end
            if (wr_en) begin
                assert (!$isunknown(wr_addr) && !$isunknown(wr_data))
                    else $error("nl_delta_lut: X/Z on LUT write port");
            end
        end
    end
`endif

endmodule : nl_delta_lut
