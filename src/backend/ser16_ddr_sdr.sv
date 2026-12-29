//==============================================================================
// Module: ser16_ddr_sdr
// Description: Single-channel 16:1 LVDS Serializer supporting both:
//                - DDR Mode (ddr_mode = 1): 8 rising + 8 falling edges of
//                  clk_ddr (520 MHz) -> 1.04 Gbps/lane (even/odd bit mux)
//                - SDR Mode (ddr_mode = 0): 16 rising edges of clk_sdr
//                  (1.04 GHz) -> 1.04 Gbps/lane
//
//              Supports MSB-first (default) or LSB-first serialization and
//              synchronous word-load aligned to word_load_pos/neg.
//==============================================================================
module ser16_ddr_sdr #(
    parameter int WORD_W = 16
) (
    output logic              serial_out,
    input  logic [WORD_W-1:0] data_in,
    input  logic              ddr_mode,      // 1: DDR @ 520 MHz, 0: SDR @ 1.04 GHz
    input  logic              lsb_first,     // 0: MSB-first (default), 1: LSB-first
    input  logic              en,            // 1: active, 0: output held low
    input  logic [3:0]        bit_phase_cnt, // 0..15 from lvds_ser_clk_div
    input  logic [2:0]        ddr_phase_cnt, // 0..7  from lvds_ser_clk_div
    input  logic              clk_sdr,       // 1.04 GHz
    input  logic              clk_ddr,       // 520 MHz (50% duty)
    input  logic              reset_n
);

    logic [WORD_W-1:0] sdr_shift;
    logic [7:0]        ddr_even_shift; // Bits transmitted while clk_ddr == 1 (first half of UI pair)
    logic [7:0]        ddr_odd_shift;  // Bits transmitted while clk_ddr == 0 (second half of UI pair)
    logic              ddr_even_bit;
    logic              ddr_odd_bit;
    logic              ddr_out_bit;
    logic              sdr_out_bit;

    // Reverse bit order cleanly when lsb_first == 0 (MSB-first transmission)
    logic [WORD_W-1:0] load_word;
    always_comb begin : bit_order_mux
        if (lsb_first) begin
            load_word = data_in;
        end else begin
            for (int b = 0; b < WORD_W; b++) begin
                load_word[b] = data_in[WORD_W - 1 - b];
            end
        end
    end : bit_order_mux

    // -------------------------------------------------------------------------
    // SDR Path (clk_sdr = 1.04 GHz, rising edge only)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_sdr or negedge reset_n) begin : sdr_seq
        if (!reset_n) begin
            sdr_shift <= '0;
        end else if (!en) begin
            sdr_shift <= '0;
        end else if (bit_phase_cnt == 4'd0) begin
            sdr_shift <= load_word;
        end else begin
            sdr_shift <= {1'b0, sdr_shift[WORD_W-1:1]};
        end
    end : sdr_seq

    assign sdr_out_bit = sdr_shift[0];

    // -------------------------------------------------------------------------
    // DDR Path (clk_ddr = 520 MHz, 8:1 even + 8:1 odd -> 2:1 edge-mux)
    //   load_word[0,2,4,...,14] -> even shift (first UI when clk_ddr == 1)
    //   load_word[1,3,5,...,15] -> odd  shift (second UI when clk_ddr == 0)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_ddr or negedge reset_n) begin : ddr_even_seq
        if (!reset_n) begin
            ddr_even_shift <= 8'd0;
            ddr_odd_shift  <= 8'd0;
        end else if (!en) begin
            ddr_even_shift <= 8'd0;
            ddr_odd_shift  <= 8'd0;
        end else if (ddr_phase_cnt == 3'd0) begin
            for (int k = 0; k < 8; k++) begin
                ddr_even_shift[k] <= load_word[2*k];
                ddr_odd_shift[k]  <= load_word[2*k + 1];
            end
        end else begin
            ddr_even_shift <= {1'b0, ddr_even_shift[7:1]};
            ddr_odd_shift  <= {1'b0, ddr_odd_shift[7:1]};
        end
    end : ddr_even_seq

    // Delay odd bit by half a clk_ddr cycle (negedge) for clean 50/50 DDR eye
    always_ff @(negedge clk_ddr or negedge reset_n) begin : ddr_odd_ret
        if (!reset_n) begin
            ddr_odd_bit <= 1'b0;
        end else begin
            ddr_odd_bit <= ddr_odd_shift[0];
        end
    end : ddr_odd_ret

    assign ddr_even_bit = ddr_even_shift[0];
    // On silicon, replace with balanced 2:1 DDR output mux cell driven by clk_ddr
    assign ddr_out_bit  = clk_ddr ? ddr_even_bit : ddr_odd_bit;

    assign serial_out = en ? (ddr_mode ? ddr_out_bit : sdr_out_bit) : 1'b0;

endmodule : ser16_ddr_sdr
