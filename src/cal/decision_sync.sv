//==============================================================================
// Module: decision_sync
// Description: Synchronizes a 1.5-bit ADC stage decision onto the local clock
//              domain, with selectable phase (negedge->posedge or direct
//              posedge) to accommodate clock skew.
//==============================================================================
module decision_sync (
    output logic synced_msb,   // Synchronized MSB decision
    output logic synced_lsb,   // Synchronized LSB decision
    input  logic unsynced_msb, // Raw MSB from ADC stage
    input  logic unsynced_lsb, // Raw LSB from ADC stage
    input  logic edge_select,  // 0: negedge-then-posedge, 1: direct posedge
    input  logic clk           // Destination clock
);

    logic temp_msb;
    logic temp_lsb;

    always_ff @(negedge clk) begin
        temp_msb <= unsynced_msb;
        temp_lsb <= unsynced_lsb;
    end

    always_ff @(posedge clk) begin
        if (edge_select) begin
            synced_msb <= unsynced_msb;
            synced_lsb <= unsynced_lsb;
        end else begin
            synced_msb <= temp_msb;
            synced_lsb <= temp_lsb;
        end
    end

endmodule : decision_sync
