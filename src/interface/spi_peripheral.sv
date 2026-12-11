//==============================================================================
// Module: spi_peripheral
// Description: Simple SPI Mode 0 (CPOL=0, CPHA=0) peripheral controller
//              bridging an external SPI primary (using POSI/PISO naming) to the
//              synchronous 8-bit host bus of the unified register file.
//              Frame format (MSB-first, active-low cs_n, f_sclk <= f_clk / 8):
//                Bits [23:21] : {rw, 2'b00} (rw: 1 = write, 0 = read)
//                Bits [20:8]  : EXT_ADDR_W-bit (13-bit) register address
//                Bits [7:0]   : 8-bit write data (POSI) / read data (PISO)
//              Supports multi-byte auto-increment burst reads and writes while
//              cs_n remains asserted low.
//==============================================================================
module spi_peripheral #(
    parameter int EXT_ADDR_W = gigasphere_pkg::EXT_ADDR_W
) (
    // External SPI interface (primary/secondary naming)
    output logic                  piso,       // Primary In Secondary Out
    input  logic                  sclk,       // SPI clock (Mode 0: CPOL=0, CPHA=0)
    input  logic                  cs_n,       // Active-low chip select
    input  logic                  posi,       // Primary Out Secondary In
    // Synchronous 8-bit host register-file bus
    output logic [EXT_ADDR_W-1:0] host_waddr, // Host write address
    output logic [7:0]            host_wdata, // Host write data
    output logic                  host_we,    // Host single-cycle write strobe
    output logic [EXT_ADDR_W-1:0] host_raddr, // Host read address
    output logic                  host_re,    // Host single-cycle read strobe
    input  logic [7:0]            host_rdata, // Registered readback data (1 clk after host_re)
    // System clock & reset
    input  logic                  clk,        // System clock
    input  logic                  reset_n     // Asynchronous active-low reset
);

    // 2-FF input synchronizers onto system clock domain
    logic [1:0] cs_n_sync;
    logic [1:0] posi_sync;
    logic [1:0] sclk_sync;
    logic       sclk_d;

    logic cs_active;
    logic sclk_rise;
    logic sclk_fall;

    // Frame shift registers and transaction state
    logic [4:0]            bit_cnt;
    logic [15:0]           hdr_shift;
    logic [7:0]            rx_shift;
    logic [7:0]            tx_shift;
    logic                  rw_reg;
    logic [EXT_ADDR_W-1:0] cur_addr;
    logic                  host_rd_valid;

    logic [EXT_ADDR_W-1:0] first_addr;

    always_comb begin
        cs_active  = !cs_n_sync[1];
        sclk_rise  = !sclk_d &&  sclk_sync[1];
        sclk_fall  =  sclk_d && !sclk_sync[1];
        first_addr = {hdr_shift[EXT_ADDR_W-2:0], posi_sync[1]};
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            cs_n_sync     <= 2'b11;
            posi_sync     <= 2'b00;
            sclk_sync     <= 2'b00;
            sclk_d        <= 1'b0;
            piso          <= 1'b0;
            host_waddr    <= '0;
            host_wdata    <= 8'h00;
            host_we       <= 1'b0;
            host_raddr    <= '0;
            host_re       <= 1'b0;
            bit_cnt       <= 5'd0;
            hdr_shift     <= 16'h0000;
            rx_shift      <= 8'h00;
            tx_shift      <= 8'h00;
            rw_reg        <= 1'b0;
            cur_addr      <= '0;
            host_rd_valid <= 1'b0;
        end else begin
            // Synchronize external SPI pins
            cs_n_sync <= {cs_n_sync[0], cs_n};
            posi_sync <= {posi_sync[0], posi};
            sclk_sync <= {sclk_sync[0], sclk};
            sclk_d    <= sclk_sync[1];

            // Single-cycle pulse defaults & read-data pipeline tracking
            host_we       <= 1'b0;
            host_re       <= 1'b0;
            host_rd_valid <= host_re;

            if (!cs_active) begin
                bit_cnt       <= 5'd0;
                rw_reg        <= 1'b0;
                piso          <= 1'b0;
                host_rd_valid <= 1'b0;
            end else begin
                // Latch registered regfile readback when available
                if (host_rd_valid && !(sclk_fall && !rw_reg && (bit_cnt >= 5'd16))) begin
                    tx_shift <= host_rdata;
                end

                // Capture POSI bits on SCLK rising edge (SPI Mode 0)
                if (sclk_rise) begin
                    if (bit_cnt < 5'd15) begin
                        hdr_shift <= {hdr_shift[14:0], posi_sync[1]};
                        bit_cnt   <= bit_cnt + 5'd1;
                    end else if (bit_cnt == 5'd15) begin
                        rw_reg    <= hdr_shift[14];
                        cur_addr  <= first_addr;
                        bit_cnt   <= 5'd16;
                        if (!hdr_shift[14]) begin
                            host_re    <= 1'b1;
                            host_raddr <= first_addr;
                        end
                    end else if (bit_cnt < 5'd23) begin
                        rx_shift <= {rx_shift[6:0], posi_sync[1]};
                        bit_cnt  <= bit_cnt + 5'd1;
                    end else begin
                        // Bit 23: commit byte write or prefetch next burst read byte
                        if (rw_reg) begin
                            host_we    <= 1'b1;
                            host_waddr <= cur_addr;
                            host_wdata <= {rx_shift[6:0], posi_sync[1]};
                        end else begin
                            host_re    <= 1'b1;
                            host_raddr <= cur_addr + EXT_ADDR_W'(1);
                        end
                        cur_addr <= cur_addr + EXT_ADDR_W'(1);
                        bit_cnt  <= 5'd16;
                    end
                end

                // Shift out PISO bits on SCLK falling edge during read data phase
                if (sclk_fall && !rw_reg && (bit_cnt >= 5'd16)) begin
                    if (host_rd_valid) begin
                        piso     <= host_rdata[7];
                        tx_shift <= {host_rdata[6:0], 1'b0};
                    end else begin
                        piso     <= tx_shift[7];
                        tx_shift <= {tx_shift[6:0], 1'b0};
                    end
                end
            end
        end
    end

endmodule : spi_peripheral
