//==============================================================================
// Module: external_interface
// Description: Top-level configuration, status, and calibration register
//              interface combining the unified 16-channel core-writeable
//              regfile with the SPI peripheral controller.
//==============================================================================
module external_interface #(
    parameter int NUM_CHANNELS   = gigasphere_pkg::NUM_CHANNELS,
    parameter int NUM_STAGES     = gigasphere_pkg::NUM_STAGES,
    parameter int DATA_WIDTH     = gigasphere_pkg::WEIGHT_WIDTH,
    parameter int NUM_CAL_STAGES = gigasphere_pkg::NUM_CAL_STAGES,
    parameter int STAGE_W        = gigasphere_pkg::STAGE_W,
    parameter int EXT_ADDR_W     = gigasphere_pkg::EXT_ADDR_W
) (
    output logic [7:0]                config_bits [0:55],
    output logic [DATA_WIDTH-1:0]     w0 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    output logic [DATA_WIDTH-1:0]     w2 [0:NUM_CHANNELS-1][0:NUM_STAGES-1],
    output logic                      piso,
    // Internal single-cycle core calibration & status ports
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
    // External SPI peripheral inputs
    input  logic                      sclk,
    input  logic                      cs_n,
    input  logic                      posi,
    // Clock & reset
    input  logic                      clk,
    input  logic                      reset_n
);

    logic [EXT_ADDR_W-1:0] host_waddr;
    logic [7:0]            host_wdata;
    logic                  host_we;
    logic [EXT_ADDR_W-1:0] host_raddr;
    logic                  host_re;
    logic [7:0]            host_rdata;

    regfile #(
        .NUM_CHANNELS   (NUM_CHANNELS),
        .NUM_STAGES     (NUM_STAGES),
        .DATA_WIDTH     (DATA_WIDTH),
        .NUM_CAL_STAGES (NUM_CAL_STAGES),
        .STAGE_W        (STAGE_W),
        .EXT_ADDR_W     (EXT_ADDR_W)
    ) u_regfile (
        .config_bits          (config_bits),
        .host_rdata           (host_rdata),
        .w0                   (w0),
        .w2                   (w2),
        .core_clear_regs      (core_clear_regs),
        .core_we              (core_we),
        .core_stage           (core_stage),
        .core_weight_sel      (core_weight_sel),
        .core_g_sel           (core_g_sel),
        .core_o_sel           (core_o_sel),
        .core_wdata           (core_wdata),
        .core_busy            (core_busy),
        .core_overflow        (core_overflow),
        .cal_stages           (cal_stages),
        .load_calib_defaults  (load_calib_defaults),
        .load_config_defaults (load_config_defaults),
        .core_diag_we         (core_diag_we),
        .core_diag_addr       (core_diag_addr),
        .core_diag_wdata      (core_diag_wdata),
        .host_waddr           (host_waddr),
        .host_wdata           (host_wdata),
        .host_we              (host_we),
        .host_raddr           (host_raddr),
        .host_re              (host_re),
        .clk                  (clk),
        .reset_n              (reset_n)
    );

    spi_peripheral #(
        .EXT_ADDR_W (EXT_ADDR_W)
    ) u_spi_peripheral (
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

endmodule : external_interface
