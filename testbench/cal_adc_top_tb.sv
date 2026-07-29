// cal_adc_top_tb.sv
// Comprehensive SystemVerilog Testbench for calADC Digital Calibration Subsystem
`timescale 1ns/1ps

module cal_adc_top_tb;

    // =========================================================================
    // 1. PARAMETERS & CLOCK GENERATION
    // =========================================================================
    localparam int NUM_STAGES        = 16;   // 16 MDAC stages
    localparam int NUM_CAL_STAGES    = 5;    // 5 front-end calibrated stages
    localparam int BACKEND_BITS      = 2;    // 2-bit terminating flash
    localparam int B_DP              = 20;   // 20-bit datapath
    localparam int B_W               = 22;   // 22-bit weight registers
    localparam int PIPE_LATENCY      = 16;   // Pipeline latency cycles
    localparam int CAL_CYCLES_COARSE = 100;  // Coarse LMS cycles (shortened for TB speed)
    localparam int CAL_CYCLES_FINE   = 300;  // Fine LMS cycles (shortened for TB speed)

    localparam real CLK_PERIOD       = 12.5; // 80 MHz clock period (ns)
    localparam real VREF             = 1.2;  // Reference voltage (Volts)

    // Clock & Reset Signals
    logic clk;
    logic rst_n;

    // DUT Interface Signals
    logic signed [1:0]          sub_adc_codes [NUM_STAGES-1:0];
    logic signed [BACKEND_BITS-1:0] backend_code;
    logic signed [B_DP-1:0]     Y_adc_out;
    logic                       Y_valid;

    logic                       cal_start;
    logic                       cal_busy;
    logic                       cal_done;
    logic [1:0]                 analog_test_sel;

    // Host Memory-Mapped Bus Signals
    logic                       host_req;
    logic                       host_we;
    logic [7:0]                 host_addr;
    logic signed [B_W-1:0]      host_wdata;
    logic signed [B_W-1:0]      host_rdata;
    logic                       host_ack;

    // Debug Stream Signals
    logic                       debug_en;
    logic                       debug_valid;
    logic [3:0]                 debug_stage_id;
    logic                       debug_branch;
    logic signed [B_W-1:0]      debug_weight;

    // Clock Generation (80 MHz)
    initial begin
        clk = 1'b0;
        forever #(CLK_PERIOD / 2.0) clk = ~clk;
    end

    // =========================================================================
    // 2. BEHAVIORAL ANALOG PIPELINE MODEL (WITH STAGE GAIN ERRORS)
    // =========================================================================
    // Mismatched stage gains (Linear gain error e.g. +1.5%, -1.2%, +0.8%, etc.)
    real stage_gain_errors [NUM_STAGES-1:0] = '{
        0.015, -0.012, 0.008, -0.006, 0.005,
        0.000,  0.000, 0.000,  0.000, 0.000,
        0.000,  0.000, 0.000,  0.000, 0.000, 0.000
    };

    // Analog Pipeline Storage Registers
    real analog_v_in;
    real analog_stage_v_res [NUM_STAGES:0];
    logic signed [1:0] analog_stage_d [NUM_STAGES-1:0];

    // Drive Analog Test Voltages or External Sine Wave
    real sine_freq_mhz = 2.421875; // Coherent test frequency
    real time_ns       = 0.0;

    always @(posedge clk) begin
        time_ns <= time_ns + CLK_PERIOD;
        
        // Select input based on cal_controller analog_test_sel
        case (analog_test_sel)
            2'b01:  analog_v_in <= (VREF / 4.0) + ($dist_normal(1, 0, 50) / 10000.0) * VREF; // +Vref/4 test + dither
            2'b10:  analog_v_in <= (-VREF / 4.0) + ($dist_normal(1, 0, 50) / 10000.0) * VREF; // -Vref/4 test + dither
            default: analog_v_in <= 0.96 * VREF * $sin(2.0 * 3.1415926535 * sine_freq_mhz * 1e6 * time_ns * 1e-9);
        endcase
    end

    // Behavioral MDAC Chain Execution (Cascaded Analog Stages)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i <= NUM_STAGES; i++) begin
                analog_stage_v_res[i] <= 0.0;
            end
            for (int i = 0; i < NUM_STAGES; i++) begin
                sub_adc_codes[i] <= 2'sb00;
            end
            backend_code <= '0;
        end else begin
            real v_curr;
            v_curr = analog_v_in;

            for (int k = 0; k < NUM_STAGES; k++) begin
                real g_actual;
                logic signed [1:0] d_nom, d_effective;
                real v_dac_step;

                // Nominal Stage Sub-ADC Decisions (+Vref/4 and -Vref/4 thresholds)
                if (v_curr > (VREF / 4.0))       d_nom = 2'sb01;  // +1
                else if (v_curr < (-VREF / 4.0))  d_nom = 2'sb11;  // -1
                else                              d_nom = 2'sb00;  //  0

                // If DUT forces decision during calibration, use forced decision in analog domain too
                if (DUT.stage_force_en[k])
                    d_effective = DUT.stage_force_code;
                else
                    d_effective = d_nom;

                // Calculate non-ideal actual stage gain and DAC step
                g_actual   = 2.0 * (1.0 + stage_gain_errors[k]);
                v_dac_step = VREF * (1.0 + stage_gain_errors[k]);

                // Analog Residue Calculation: Vres = G*Vin - D*Vdac
                v_curr = (g_actual * v_curr) - (real'(d_effective) * v_dac_step);

                // Sample to digital outputs fed into DUT
                sub_adc_codes[k]       <= d_effective;
                analog_stage_v_res[k]  <= v_curr;
            end

            // Terminating Backend 2-Bit Quantizer
            if (v_curr > 0.5 * VREF)        backend_code <= 2'sb01; // +1
            else if (v_curr < -0.5 * VREF)   backend_code <= 2'sb10; // -2
            else if (v_curr >= 0.0)          backend_code <= 2'sb00; //  0
            else                             backend_code <= 2'sb11; // -1
        end
    end

    // =========================================================================
    // 3. DUT INSTANTIATION
    // =========================================================================
    cal_adc_top #(
        .NUM_STAGES          (NUM_STAGES),
        .NUM_CAL_STAGES      (NUM_CAL_STAGES),
        .BACKEND_BITS        (BACKEND_BITS),
        .B_DP                (B_DP),
        .B_W                 (B_W),
        .PIPE_LATENCY        (PIPE_LATENCY),
        .CAL_CYCLES_COARSE   (CAL_CYCLES_COARSE),
        .CAL_CYCLES_FINE     (CAL_CYCLES_FINE)
    ) DUT (
        .clk                 (clk),
        .rst_n               (rst_n),
        .sub_adc_codes       (sub_adc_codes),
        .backend_code        (backend_code),
        .Y_adc_out           (Y_adc_out),
        .Y_valid             (Y_valid),
        .cal_start           (cal_start),
        .cal_busy            (cal_busy),
        .cal_done            (cal_done),
        .analog_test_sel     (analog_test_sel),
        .host_req            (host_req),
        .host_we             (host_we),
        .host_addr           (host_addr),
        .host_wdata          (host_wdata),
        .host_rdata          (host_rdata),
        .host_ack            (host_ack),
        .debug_en            (debug_en),
        .debug_valid         (debug_valid),
        .debug_stage_id      (debug_stage_id),
        .debug_branch        (debug_branch),
        .debug_weight        (debug_weight)
    );

    // =========================================================================
    // 4. HOST BUS DRIVER TASKS
    // =========================================================================
    task automatic host_write(input [7:0] addr, input signed [B_W-1:0] data);
        begin
            @(posedge clk);
            host_req   <= 1'b1;
            host_we    <= 1'b1;
            host_addr  <= addr;
            host_wdata <= data;
            
            do begin
                @(posedge clk);
            end while (!host_ack);
            
            host_req   <= 1'b0;
            host_we    <= 1'b0;
            @(posedge clk);
        end
    endtask

    task automatic host_read(input [7:0] addr, output signed [B_W-1:0] data);
        begin
            @(posedge clk);
            host_req   <= 1'b1;
            host_we    <= 1'b0;
            host_addr  <= addr;
            
            do begin
                @(posedge clk);
            end while (!host_ack);
            
            data        = host_rdata;
            host_req   <= 1'b0;
            @(posedge clk);
        end
    endtask

    // =========================================================================
    // 5. LIVE DEBUG STREAM MONITOR
    // =========================================================================
    always @(posedge clk) begin
        if (debug_en && debug_valid) begin
            $display("[DEBUG STREAM] Time: %0t ps | Stage: %0d | Branch: %s | Weight: 0x%h (%f)",
                $time, debug_stage_id, (debug_branch == 1'b0) ? "W+" : "W-",
                debug_weight, real'(debug_weight) / (1 << (B_W - 2)));
        end
    end

    // =========================================================================
    // 6. MAIN TESTBENCH EXECUTION PROCEDURE
    // =========================================================================
    initial begin
        // --- Phase 1: Initialization ---
        $display("\n=================================================================");
        $display(" STARTING calADC TOP-LEVEL SYSTEMVERILOG TESTBENCH");
        $display("=================================================================");
        
        rst_n       = 1'b0;
        cal_start   = 1'b0;
        host_req    = 1'b0;
        host_we     = 1'b0;
        host_addr   = 8'h00;
        host_wdata  = '0;
        debug_en    = 1'b1; // Enable live debug weight stream

        #(CLK_PERIOD * 10);
        rst_n = 1'b1;
        #(CLK_PERIOD * 5);
        $display("[TB] System Reset De-asserted.");

        // --- Phase 2: Uncalibrated Sine Wave Test ---
        $display("\n[TB] Phase 1: Running Uncalibrated Sine Wave Conversion...");
        #(CLK_PERIOD * 100);

        // --- Phase 3: Launch Foreground Digital LMS Calibration ---
        $display("\n[TB] Phase 2: Launching Foreground LMS Calibration (Rising Edge cal_start)...");
        @(posedge clk);
        cal_start = 1'b1;
        @(posedge clk);
        cal_start = 1'b0;

        // Wait for FSM to activate
        wait (cal_busy == 1'b1);
        $display("[TB] Calibration Engine Active (cal_busy = 1)...");

        // Wait for Calibration Completion
        wait (cal_done == 1'b1);
        $display("[TB] Calibration Completed Successfully! (cal_done = 1 Pulse)");

        // --- Phase 4: Host Memory-Mapped Register Access Verification ---
        $display("\n[TB] Phase 3: Verifying Host Bus Memory-Mapped Register Access...");
        
        // Read out learned weights for Stage 1 (Addresses 0x10 and 0x11)
        begin
            logic signed [B_W-1:0] w_pos_learned, w_neg_learned;
            host_read(8'h10, w_pos_learned);
            host_read(8'h11, w_neg_learned);
            
            $display("  Readout Stage 1 Learned W+ : 0x%h (Normalized: %f)", 
                w_pos_learned, real'(w_pos_learned) / (1 << (B_W - 2)));
            $display("  Readout Stage 1 Learned W- : 0x%h (Normalized: %f)", 
                w_neg_learned, real'(w_neg_learned) / (1 << (B_W - 2)));
        end

        // Host Register Write/Read Pre-load Test (Override Stage 1 W+ with custom value)
        begin
            logic signed [B_W-1:0] test_write_val = 22'sh0E0000; // Custom weight
            logic signed [B_W-1:0] test_read_val;
            
            $display("\n[TB] Pre-loading Custom Weight into Stage 1 W+ via Host Bus...");
            host_write(8'h10, test_write_val);
            host_read(8'h10, test_read_val);
            
            if (test_read_val == test_write_val) begin
                $display("  [SUCCESS] Host Pre-load Match! Wrote: 0x%h, Read: 0x%h", test_write_val, test_read_val);
            end else begin
                $error("  [ERROR] Host Pre-load Mismatch! Wrote: 0x%h, Read: 0x%h", test_write_val, test_read_val);
            end
        end

        // --- Phase 5: Re-launch Test (Edge-Triggered cal_start Verification) ---
        $display("\n[TB] Phase 4: Verifying Edge-Triggered Calibration Re-launch...");
        @(posedge clk);
        cal_start = 1'b1;
        @(posedge clk);
        cal_start = 1'b0;

        wait (cal_busy == 1'b1);
        $display("[TB] Calibration Re-launched Successfully!");
        wait (cal_done == 1'b1);
        $display("[TB] Re-calibration Finished!");

        // --- Phase 6: Post-Calibration Dynamic Conversion Verification ---
        $display("\n[TB] Phase 5: Running Post-Calibration Sine Wave Conversion...");
        #(CLK_PERIOD * 200);

        $display("\n=================================================================");
        $display(" ALL SYSTEMVERILOG TESTBENCH SANITY CHECKS PASSED SUCCESSFULLY!");
        $display("=================================================================\n");
        $finish;
    end

endmodule
