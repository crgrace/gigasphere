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
    parameter int  STAGE_W              = 3,
    parameter int  EXT_ADDR_W           = gigasphere_pkg::EXT_ADDR_W,
    parameter bit  HYBRID_180NM_WEIGHTS = 1'b0,
    parameter real BACKEND_RADIX        = 2.0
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
    input  logic                      reset_n,
    // Optional 180 nm audit outputs
    output logic [DATA_WIDTH-1:0]     adc_offset_out [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c3_pk_out   [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c5_pk_out   [0:NUM_CHANNELS-1],
    output logic [47:0]               nl_c7_pk_out   [0:NUM_CHANNELS-1],
    output logic [11:0]               lut_rho_out    [0:15],
    output logic [11:0]               lut_c3_out     [0:15],
    output logic [11:0]               lut_c5_out     [0:15],
    output logic [11:0]               lut_c7_out     [0:15],
    // Test-bus & diagnostic register outputs / live RO inputs
    output logic [7:0]                tb_cfg_bits    [0:7],
    output logic                      snap_trig_pulse,
    output logic                      snap_fifo_pop,
    output logic                      diag_clear_pulse,
    output logic                      cal_step_go_pulse,
    input  logic [DATA_WIDTH-1:0]     snap_adc_in,
    input  logic [NUM_STAGES-1:0]     snap_msb_in,
    input  logic [NUM_STAGES-1:0]     snap_lsb_in,
    input  logic [DATA_WIDTH-1:0]     diag_min_in,
    input  logic [DATA_WIDTH-1:0]     diag_max_in,
    input  logic [NUM_STAGES-1:0]     stage_d00_in,
    input  logic [NUM_STAGES-1:0]     stage_d01_in,
    input  logic [NUM_STAGES-1:0]     stage_d10_in,
    input  logic [NUM_STAGES-1:0]     stage_b11_in,
    input  logic [7:0]                fifo_status_in,
    input  logic [7:0]                step_status_in,
    input  logic [7:0]                step_meta_in,
    input  logic [DATA_WIDTH-1:0]     step_meas_in,
    input  logic [15:0]               ring_osc_cnt_in,
    // Core write port for autonomous bootstrap NL coefficient updates
    input  logic                      core_nl_we,
    input  logic [3:0]                core_nl_ch,
    input  logic [1:0]                core_nl_stg,
    input  logic [11:0]               core_nl_c3,
    input  logic [11:0]               core_nl_c5,
    input  logic [11:0]               core_nl_c7,
    input  logic [11:0]               core_nl_rho
);

    logic [EXT_ADDR_W-1:0] host_waddr;
    logic [7:0]            host_wdata;
    logic                  host_we;
    logic [EXT_ADDR_W-1:0] host_raddr;
    logic                  host_re;
    logic [7:0]            host_rdata;

    regfile #(
        .NUM_CHANNELS         (NUM_CHANNELS),
        .NUM_STAGES           (NUM_STAGES),
        .DATA_WIDTH           (DATA_WIDTH),
        .NUM_CAL_STAGES       (NUM_CAL_STAGES),
        .STAGE_W              (STAGE_W),
        .EXT_ADDR_W           (EXT_ADDR_W),
        .HYBRID_180NM_WEIGHTS (HYBRID_180NM_WEIGHTS),
        .BACKEND_RADIX        (BACKEND_RADIX)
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
        .reset_n              (reset_n),
        .adc_offset_out       (adc_offset_out),
        .nl_c3_pk_out         (nl_c3_pk_out),
        .nl_c5_pk_out         (nl_c5_pk_out),
        .nl_c7_pk_out         (nl_c7_pk_out),
        .lut_rho_out          (lut_rho_out),
        .lut_c3_out           (lut_c3_out),
        .lut_c5_out           (lut_c5_out),
        .lut_c7_out           (lut_c7_out),
        .tb_cfg_bits          (tb_cfg_bits),
        .snap_trig_pulse      (snap_trig_pulse),
        .snap_fifo_pop        (snap_fifo_pop),
        .diag_clear_pulse     (diag_clear_pulse),
        .cal_step_go_pulse    (cal_step_go_pulse),
        .snap_adc_in          (snap_adc_in),
        .snap_msb_in          (snap_msb_in),
        .snap_lsb_in          (snap_lsb_in),
        .diag_min_in          (diag_min_in),
        .diag_max_in          (diag_max_in),
        .stage_d00_in         (stage_d00_in),
        .stage_d01_in         (stage_d01_in),
        .stage_d10_in         (stage_d10_in),
        .stage_b11_in         (stage_b11_in),
        .fifo_status_in       (fifo_status_in),
        .step_status_in       (step_status_in),
        .step_meta_in         (step_meta_in),
        .step_meas_in         (step_meas_in),
        .ring_osc_cnt_in      (ring_osc_cnt_in),
        .core_nl_we           (core_nl_we),
        .core_nl_ch           (core_nl_ch),
        .core_nl_stg          (core_nl_stg),
        .core_nl_c3           (core_nl_c3),
        .core_nl_c5           (core_nl_c5),
        .core_nl_c7           (core_nl_c7),
        .core_nl_rho          (core_nl_rho)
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
