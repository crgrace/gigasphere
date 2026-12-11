//==============================================================================
// Testbench: spi_peripheral_tb
// Description: Self-checking unit testbench for spi_peripheral verifying:
//                - Mode 0 (CPOL=0, CPHA=0) single-byte reads & writes across
//                  the full 13-bit host address range
//                - Multi-byte auto-increment burst writes & reads
//                - Early cs_n deassertion abort & recovery
//                - Standard (f_clk/8) and asymmetric fast SCLK readback bypass
//==============================================================================
module spi_peripheral_tb;
    timeunit 1ns;
    timeprecision 10ps;

    import gigasphere_pkg::*;

    localparam int ADDR_W = EXT_ADDR_W;

    int err_cnt = 0;

    logic clk     = 1'b0;
    logic reset_n = 1'b0;
    always #5 clk = ~clk;

    // SPI signals (primary/secondary naming)
    logic sclk = 1'b0;
    logic cs_n = 1'b1;
    logic posi = 1'b0;
    logic piso;

    // Host regfile bus
    logic [ADDR_W-1:0] host_waddr;
    logic [7:0]        host_wdata;
    logic              host_we;
    logic [ADDR_W-1:0] host_raddr;
    logic              host_re;
    logic [7:0]        host_rdata;

    // Behavioral 1-cycle-read synchronous memory stub matching regfile timing
    logic [7:0] mem [0:(1 << ADDR_W)-1];

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            host_rdata <= 8'h00;
            for (int i = 0; i < (1 << ADDR_W); i++) begin
                mem[i] <= 8'h00;
            end
        end else begin
            if (host_we) begin
                mem[host_waddr] <= host_wdata;
            end
            if (host_re) begin
                host_rdata <= mem[host_raddr];
            end
        end
    end

    spi_peripheral #(
        .EXT_ADDR_W (ADDR_W)
    ) dut (
        .piso       (piso),
        .sclk       (sclk),
        .cs_n       (cs_n),
        .posi       (posi),
        .host_waddr (host_waddr),
        .host_wdata (host_wdata),
        .host_we    (host_we),
        .host_raddr (host_raddr),
        .host_re    (host_re),
        .host_rdata (host_rdata),
        .clk        (clk),
        .reset_n    (reset_n)
    );

    task automatic spi_xfer_byte(
        input  logic [7:0] tx_byte,
        output logic [7:0] rx_byte,
        input  int         high_clks = 4,
        input  int         low_clks  = 4
    );
        for (int b = 7; b >= 0; b--) begin
            posi = tx_byte[b];
            repeat (low_clks) @(posedge clk);
            sclk = 1'b1;
            rx_byte[b] = piso; // Sample PISO on SCLK rising edge (Mode 0)
            repeat (high_clks) @(posedge clk);
            sclk = 1'b0;
        end
    endtask

    task automatic spi_write_burst(
        input logic [ADDR_W-1:0] start_addr,
        input logic [7:0]        data [],
        input int                high_clks = 4,
        input int                low_clks  = 4
    );
        logic [15:0] hdr;
        logic [7:0]  dummy;
        hdr = {1'b1, 2'b00, start_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy, high_clks, low_clks);
        spi_xfer_byte(hdr[7:0],  dummy, high_clks, low_clks);
        for (int i = 0; i < data.size(); i++) begin
            spi_xfer_byte(data[i], dummy, high_clks, low_clks);
        end
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
    endtask

    task automatic spi_read_burst(
        input  logic [ADDR_W-1:0] start_addr,
        input  int                nbytes,
        output logic [7:0]        data [],
        input  int                high_clks = 4,
        input  int                low_clks  = 4
    );
        logic [15:0] hdr;
        logic [7:0]  dummy;
        data = new[nbytes];
        hdr  = {1'b0, 2'b00, start_addr};
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(hdr[15:8], dummy, high_clks, low_clks);
        spi_xfer_byte(hdr[7:0],  dummy, high_clks, low_clks);
        for (int i = 0; i < nbytes; i++) begin
            spi_xfer_byte(8'h00, data[i], high_clks, low_clks);
        end
        repeat (4) @(posedge clk);
        cs_n = 1'b1;
        posi = 1'b0;
        repeat (4) @(posedge clk);
    endtask

    task automatic check8(input string label, input logic [7:0] got, input logic [7:0] exp);
        if (got !== exp) begin
            $error("FAIL [%s]: got=0x%02h, expected=0x%02h", label, got, exp);
            err_cnt++;
        end
    endtask

    initial begin
        logic [7:0] wbuf[];
        logic [7:0] rbuf[];
        logic [7:0] dummy;

        reset_n = 1'b0;
        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        repeat (4) @(posedge clk);

        // 1. Single-byte writes & reads across 13-bit address space
        wbuf = new[1];
        wbuf[0] = 8'h41; spi_write_burst(13'h101F, wbuf);
        wbuf[0] = 8'h55; spi_write_burst(13'h0F8D, wbuf);
        wbuf[0] = 8'hA3; spi_write_burst(13'h0000, wbuf);

        check8("mem_101F", mem[13'h101F], 8'h41);
        check8("mem_0F8D", mem[13'h0F8D], 8'h55);
        check8("mem_0000", mem[13'h0000], 8'hA3);

        spi_read_burst(13'h101F, 1, rbuf); check8("spi_rd_101F", rbuf[0], 8'h41);
        spi_read_burst(13'h0F8D, 1, rbuf); check8("spi_rd_0F8D", rbuf[0], 8'h55);
        spi_read_burst(13'h0000, 1, rbuf); check8("spi_rd_0000", rbuf[0], 8'hA3);

        // 2. 3-byte auto-increment burst write & burst read (24-bit weight)
        wbuf = new[3];
        wbuf[0] = 8'hEF;
        wbuf[1] = 8'hCD;
        wbuf[2] = 8'hAB;
        spi_write_burst(13'h0100, wbuf);
        check8("burst_mem_0100", mem[13'h0100], 8'hEF);
        check8("burst_mem_0101", mem[13'h0101], 8'hCD);
        check8("burst_mem_0102", mem[13'h0102], 8'hAB);

        spi_read_burst(13'h0100, 3, rbuf);
        check8("burst_rd_0100", rbuf[0], 8'hEF);
        check8("burst_rd_0101", rbuf[1], 8'hCD);
        check8("burst_rd_0102", rbuf[2], 8'hAB);

        // 3. Asymmetric fast SCLK timing (high=2, low=4 -> tests host_rd_valid bypass)
        spi_read_burst(13'h0100, 3, rbuf, 2, 4);
        check8("bypass_rd_0100", rbuf[0], 8'hEF);
        check8("bypass_rd_0101", rbuf[1], 8'hCD);
        check8("bypass_rd_0102", rbuf[2], 8'hAB);

        // 4. Early cs_n deassertion abort (only 12 bits shifted) -> zero corruption & clean recovery
        sclk = 1'b0;
        cs_n = 1'b0;
        repeat (4) @(posedge clk);
        spi_xfer_byte(8'h90, dummy);
        for (int b = 7; b >= 4; b--) begin
            posi = 1'b1;
            repeat (4) @(posedge clk);
            sclk = 1'b1;
            repeat (4) @(posedge clk);
            sclk = 1'b0;
        end
        cs_n = 1'b1;
        repeat (4) @(posedge clk);
        check8("abort_mem_kept", mem[13'h101F], 8'h41);

        // Clean recovery transaction after abort
        wbuf = new[1];
        wbuf[0] = 8'h52;
        spi_write_burst(13'h1021, wbuf);
        spi_read_burst(13'h1021, 1, rbuf);
        check8("recovery_rd_1021", rbuf[0], 8'h52);

        if (err_cnt == 0) begin
            $display("spi_peripheral_tb: Mode 0 single, burst, bypass, and abort checks passed.");
            $display("TEST_PASSED");
        end else begin
            $display("TEST_FAILED: %0d errors", err_cnt);
        end
        $finish;
    end

endmodule : spi_peripheral_tb
