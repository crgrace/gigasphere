//==============================================================================
// Module: data_capture
// Description: Captures all pipeline stage MSBs/LSBs and the calibrated ADC
//              word onto the internal clock domain.
//==============================================================================
module data_capture #(
    parameter int NUM_STAGES = 15,
    parameter int DATA_WIDTH = 16
) (
    output logic [0:NUM_STAGES-1] synced_msb,     // Synchronized stage MSBs
    output logic [0:NUM_STAGES-1] synced_lsb,     // Synchronized stage LSBs
    output logic [DATA_WIDTH-1:0] synced_adc_cal, // Synchronized calibrated ADC word
    input  logic [0:NUM_STAGES-1] msb,            // Raw stage MSBs
    input  logic [0:NUM_STAGES-1] lsb,            // Raw stage LSBs
    input  logic [DATA_WIDTH-1:0] adc_cal,        // Raw calibrated ADC word
    input  logic                  edge_select,    // 0: nominal, 1: 180-deg phase shift
    input  logic                  clk             // Destination clock
);

    logic [DATA_WIDTH-1:0] temp_adc_cal;

    genvar i;
    generate
        for (i = 0; i < NUM_STAGES; i++) begin : gen_sync
            decision_sync u_decision_sync (
                .synced_msb   (synced_msb[i]),
                .synced_lsb   (synced_lsb[i]),
                .unsynced_msb (msb[i]),
                .unsynced_lsb (lsb[i]),
                .edge_select  (edge_select),
                .clk          ((i % 2 == 0) ? clk : ~clk)
            );
        end
    endgenerate

    always_ff @(negedge clk) begin
        temp_adc_cal <= adc_cal;
    end

    always_ff @(posedge clk) begin
        if (edge_select) begin
            synced_adc_cal <= adc_cal;
        end else begin
            synced_adc_cal <= temp_adc_cal;
        end
    end

endmodule : data_capture
