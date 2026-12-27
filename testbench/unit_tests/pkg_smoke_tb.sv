//==============================================================================
// Testbench: pkg_smoke_tb
// Description: Smoke test verifying gigasphere_pkg compiles and elaborates
//              cleanly in Questa/ModelSim.
//==============================================================================
module pkg_smoke_tb;
    import gigasphere_pkg::*;

    initial begin
        if (NUM_CHANNELS !== 16) begin
            $error("TEST_FAILED: Expected NUM_CHANNELS == 16, got %0d", NUM_CHANNELS);
            $finish;
        end
        if (NUM_STAGES !== 18) begin
            $error("TEST_FAILED: Expected NUM_STAGES == 18, got %0d", NUM_STAGES);
            $finish;
        end
        if (NUM_MDAC_STAGES !== 17) begin
            $error("TEST_FAILED: Expected NUM_MDAC_STAGES == 17, got %0d", NUM_MDAC_STAGES);
            $finish;
        end
        if (HAS_FLASH_2B !== 1'b1) begin
            $error("TEST_FAILED: Expected HAS_FLASH_2B == 1");
            $finish;
        end
        if (NUM_CAL_STAGES !== 8) begin
            $error("TEST_FAILED: Expected NUM_CAL_STAGES == 8, got %0d", NUM_CAL_STAGES);
            $finish;
        end
        if (STAGE_W !== 4) begin
            $error("TEST_FAILED: Expected STAGE_W == 4, got %0d", STAGE_W);
            $finish;
        end
        if (VREFD_NOM != 1.80) begin
            $error("TEST_FAILED: Expected VREFD_NOM == 1.80, got %0.3f", VREFD_NOM);
            $finish;
        end
        if (EXT_ADDR_W !== 13) begin
            $error("TEST_FAILED: Expected EXT_ADDR_W == 13, got %0d", EXT_ADDR_W);
            $finish;
        end
        if (NOMINAL_BITS !== 14) begin
            $error("TEST_FAILED: Expected NOMINAL_BITS == 14, got %0d", NOMINAL_BITS);
            $finish;
        end
        if (WEIGHT_WIDTH !== 24) begin
            $error("TEST_FAILED: Expected WEIGHT_WIDTH == 24, got %0d", WEIGHT_WIDTH);
            $finish;
        end
        $display("gigasphere_pkg smoke check: NUM_CHANNELS=%0d, NUM_STAGES=%0d, NOMINAL_BITS=%0d, WEIGHT_WIDTH=%0d, EXT_ADDR_W=%0d",
                 NUM_CHANNELS, NUM_STAGES, NOMINAL_BITS, WEIGHT_WIDTH, EXT_ADDR_W);
        $display("TEST_PASSED");
        $finish;
    end
endmodule : pkg_smoke_tb
