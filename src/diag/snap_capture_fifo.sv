//==============================================================================
// Module: snap_capture_fifo
// Description: LVDS-free SPI diagnostic capture block providing:
//   - Atomic snap_trig capture of {synced_adc_cal, synced_msb, synced_lsb}
//   - 16x24b SNAP_STRIDE decimated FIFO for coherent FFT / ramp capture over SPI
//   - Signed MIN/MAX code trackers across selected channel
//   - Sticky per-stage 00 / 01 / 10 / 11 (bubble) decision coverage flags
//==============================================================================
module snap_capture_fifo #(
    parameter int NUM_CHANNELS = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES   = gigasphere_pkg::NUM_STAGES,
    parameter int DATA_WIDTH   = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int FIFO_DEPTH   = 16
) (
    output logic [DATA_WIDTH-1:0]   snap_adc_out,
    output logic [NUM_STAGES-1:0]   snap_msb_out,
    output logic [NUM_STAGES-1:0]   snap_lsb_out,
    output logic [DATA_WIDTH-1:0]   diag_min_code,
    output logic [DATA_WIDTH-1:0]   diag_max_code,
    output logic [NUM_STAGES-1:0]   stage_d00_seen,
    output logic [NUM_STAGES-1:0]   stage_d01_seen,
    output logic [NUM_STAGES-1:0]   stage_d10_seen,
    output logic [NUM_STAGES-1:0]   stage_bubble11_seen,
    output logic [4:0]              fifo_count,
    output logic                    fifo_ovf_sticky,
    input  var logic [DATA_WIDTH-1:0] synced_adc_cal [0:NUM_CHANNELS-1],
    input  var logic [0:NUM_STAGES-1] synced_msb     [0:NUM_CHANNELS-1],
    input  var logic [0:NUM_STAGES-1] synced_lsb     [0:NUM_CHANNELS-1],
    input  logic [3:0]              diag_ch_sel,
    input  logic                    snap_trig_pulse,
    input  logic                    snap_fifo_en,
    input  logic                    snap_fifo_pop,
    input  logic [15:0]             snap_stride,
    input  logic                    diag_clear_pulse,
    input  logic                    clk,
    input  logic                    reset_n
);

    localparam int PTR_W = $clog2(FIFO_DEPTH);
    localparam logic signed [DATA_WIDTH-1:0] MAX_POS = {1'b0, {(DATA_WIDTH-1){1'b1}}};
    localparam logic signed [DATA_WIDTH-1:0] MIN_NEG = {1'b1, {(DATA_WIDTH-1){1'b0}}};

    logic [DATA_WIDTH-1:0]   sel_adc;
    logic [NUM_STAGES-1:0]   sel_msb;
    logic [NUM_STAGES-1:0]   sel_lsb;

    logic [DATA_WIDTH-1:0]   snap_adc_hold;
    logic [NUM_STAGES-1:0]   snap_msb_hold;
    logic [NUM_STAGES-1:0]   snap_lsb_hold;

    logic [DATA_WIDTH-1:0]   fifo_mem [0:FIFO_DEPTH-1];
    logic [PTR_W-1:0]        wr_ptr, rd_ptr;
    logic [15:0]             stride_cnt;
    logic                    do_push, do_pop;

    always_comb begin : ch_mux
        int ch_idx;
        ch_idx  = (int'(diag_ch_sel) < NUM_CHANNELS) ? int'(diag_ch_sel) : 0;
        sel_adc = synced_adc_cal[ch_idx];
        for (int s = 0; s < NUM_STAGES; s++) begin
            sel_msb[s] = synced_msb[ch_idx][s];
            sel_lsb[s] = synced_lsb[ch_idx][s];
        end
    end : ch_mux

    assign do_push = snap_fifo_en && (stride_cnt == 16'd0);
    assign do_pop  = snap_fifo_en && snap_fifo_pop && (fifo_count != 5'd0);

    // Output either FIFO head (when FIFO mode active and non-empty) or atomic snapshot
    assign snap_adc_out = (snap_fifo_en && (fifo_count != 5'd0)) ? fifo_mem[rd_ptr] : snap_adc_hold;
    assign snap_msb_out = snap_msb_hold;
    assign snap_lsb_out = snap_lsb_hold;

    always_ff @(posedge clk or negedge reset_n) begin : snap_seq
        if (!reset_n) begin
            snap_adc_hold       <= '0;
            snap_msb_hold       <= '0;
            snap_lsb_hold       <= '0;
            diag_min_code       <= MAX_POS;
            diag_max_code       <= MIN_NEG;
            stage_d00_seen      <= '0;
            stage_d01_seen      <= '0;
            stage_d10_seen      <= '0;
            stage_bubble11_seen <= '0;
            wr_ptr              <= '0;
            rd_ptr              <= '0;
            fifo_count          <= 5'd0;
            fifo_ovf_sticky     <= 1'b0;
            stride_cnt          <= 16'd0;
            for (int k = 0; k < FIFO_DEPTH; k++) begin
                fifo_mem[k] <= '0;
            end
        end else begin
            // 1. Atomic snapshot on snap_trig_pulse
            if (snap_trig_pulse) begin
                snap_adc_hold <= sel_adc;
                snap_msb_hold <= sel_msb;
                snap_lsb_hold <= sel_lsb;
            end

            // 2. Min/Max & sticky per-stage decision coverage
            if (diag_clear_pulse) begin
                diag_min_code       <= MAX_POS;
                diag_max_code       <= MIN_NEG;
                stage_d00_seen      <= '0;
                stage_d01_seen      <= '0;
                stage_d10_seen      <= '0;
                stage_bubble11_seen <= '0;
                fifo_ovf_sticky     <= 1'b0;
                wr_ptr              <= '0;
                rd_ptr              <= '0;
                fifo_count          <= 5'd0;
                stride_cnt          <= 16'd0;
            end else begin
                if (signed'(sel_adc) < signed'(diag_min_code)) begin
                    diag_min_code <= sel_adc;
                end
                if (signed'(sel_adc) > signed'(diag_max_code)) begin
                    diag_max_code <= sel_adc;
                end
                for (int s = 0; s < NUM_STAGES; s++) begin
                    unique case ({sel_msb[s], sel_lsb[s]})
                        2'b00: stage_d00_seen[s]      <= 1'b1;
                        2'b01: stage_d01_seen[s]      <= 1'b1;
                        2'b10: stage_d10_seen[s]      <= 1'b1;
                        2'b11: stage_bubble11_seen[s] <= 1'b1;
                    endcase
                end

                // 3. SNAP_STRIDE decimated FIFO
                if (snap_fifo_en) begin
                    if (stride_cnt == 16'd0) begin
                        stride_cnt <= snap_stride;
                    end else begin
                        stride_cnt <= stride_cnt - 16'd1;
                    end

                    if (do_push && !do_pop) begin
                        if (int'(fifo_count) < FIFO_DEPTH) begin
                            fifo_mem[wr_ptr] <= sel_adc;
                            wr_ptr           <= wr_ptr + PTR_W'(1);
                            fifo_count       <= fifo_count + 5'd1;
                        end else begin
                            fifo_ovf_sticky <= 1'b1;
                        end
                    end else if (!do_push && do_pop) begin
                        rd_ptr     <= rd_ptr + PTR_W'(1);
                        fifo_count <= fifo_count - 5'd1;
                    end else if (do_push && do_pop) begin
                        fifo_mem[wr_ptr] <= sel_adc;
                        wr_ptr           <= wr_ptr + PTR_W'(1);
                        rd_ptr           <= rd_ptr + PTR_W'(1);
                    end
                end else begin
                    stride_cnt <= 16'd0;
                end
            end
        end
    end : snap_seq

endmodule : snap_capture_fifo
