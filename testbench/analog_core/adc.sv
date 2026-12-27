//==============================================================================
// Module: adc
// Description: Standard SystemVerilog real-number model of the pipelined ADC
//              analog core (1.5-bit/stage, parameterized stage count).
//              Stage 0 uses adc_1p5b_stage_cal_first, stages 1..NUM_CAL_STAGES-1
//              use adc_1p5b_stage_cal, and remaining backend stages use
//              adc_1p5b_stage.
//==============================================================================
module adc #(
    parameter int  NUM_STAGES            = gigasphere_pkg::NUM_STAGES,
    parameter int  NUM_CAL_STAGES        = gigasphere_pkg::NUM_CAL_STAGES,
    parameter bit              HAS_FLASH_2B          = gigasphere_pkg::HAS_FLASH_2B,
    parameter real             STAGE_GAIN_INIT       = gigasphere_pkg::NOMINAL_STAGE_GAIN,
    parameter real             OTA_GAIN_DROP_DB_INIT = 0.0,
    parameter bit              ENABLE_NOISE          = 1'b0,
    parameter longint unsigned NOISE_SEED            = 64'hADC0_0000_0000_0001
) (
    output logic [0:NUM_STAGES-1]     msb,                    // Stage MSB decisions (0 = MSB stage)
    output logic [0:NUM_STAGES-1]     lsb,                    // Stage LSB decisions
    output logic                      clk1,                   // Phase 1 sampling clock
    output logic                      clk2,                   // Phase 2 sampling clock
    input  logic                      pd,                     // Power-down (active high)
    input  logic [0:NUM_CAL_STAGES-1] calibrate_stage,        // Per-stage calibration enable
    input  logic                      caldac_ctrl,            // CalDAC select (0: vth1, 1: vth2)
    input  logic                      force_cal_msb,          // Forced MSB during calibration
    input  logic                      force_cal_lsb,          // Forced LSB during calibration
    input  logic                      clk_adc,                // ADC sampling clock input
    input  logic                      force_cal_refp,         // Stage 0: force +vrefd
    input  logic                      force_cal_refn,         // Stage 0: force -vrefd
    input  logic                      force_cm,               // Stage 0: force differential 0
    input  logic                      adc_testmode,           // Stage 0: select test input
    input  logic                      adc_disable_gb,         // Disable op-amp gain boosters
    input  logic [2:0]                adc_bias,               // Bias programming bits
    input  real                       vip_r,                  // Positive analog input (V)
    input  real                       vin_r,                  // Negative analog input (V)
    input  real                       vrefp_r,                // Positive reference voltage (V)
    input  real                       vrefn_r,                // Negative reference voltage (V)
    input  real                       vcmo_r,                 // Output common-mode voltage (V)
    input  real                       ibias_50u_source_adc_r, // Master bias current source (A)
    input  real                       adc_test_in_p_r,        // Positive analog test input (V)
    input  real                       adc_test_in_n_r,        // Negative analog test input (V)
    input  real                       vdda2p5_r,              // Analog supply (3.3 V TSMC 180nm)
    input  real                       vddd2p5_r,              // Digital supply (1.8 V TSMC 180nm)
    input  real                       vssa_r,                 // Analog ground (V)
    input  real                       vssd_r,                 // Digital ground (V)
    // Mode 1 Sigma-Delta DAC calibration injection & aperture jitter inputs
    input  logic                      mcal_en  = 1'b0,
    input  real                       vcal_p_r = 1.65,
    input  real                       vcal_n_r = 1.65,
    input  real                       dv_dt_r  = 0.0
);
    timeunit 1ns;
    timeprecision 10ps;

    // Diagnostic stage decision view
    logic [1:0] stage_bits [0:NUM_STAGES-1];

    // Inter-stage differential residue signals
    real vop_r [0:NUM_STAGES];
    real von_r [0:NUM_STAGES];

    // Analog status & bias signals
    real is_powered_down_r;
    real is_gb_disabled_r;
    real master_current_r;
    real ibias_50u_sink_r [0:NUM_CAL_STAGES-1];
    real ibias_adc_monitor_source_r;
    real vbias1_r, vbias2_r, vbias3_r, vbias4_r, vbias5_r, vbias6_r;

    // Two-phase pipeline clocks
    assign #1 clk1 =  clk_adc;
    assign #1 clk2 = ~clk_adc;

    always_comb begin
        for (int idx = 0; idx < NUM_STAGES; idx++) begin
            stage_bits[idx] = {msb[idx], lsb[idx]};
        end

        is_gb_disabled_r  = adc_disable_gb ? 1.0 : 0.0;
        is_powered_down_r = pd             ? 1.0 : 0.0;

        // Backend op-amp bias generation
        if (ibias_50u_source_adc_r > 25e-6) begin
            vbias1_r = 0.2;
            vbias2_r = 0.2;
            vbias3_r = 0.2;
            vbias4_r = 0.2;
            vbias5_r = 0.2;
            vbias6_r = 0.2;
        end else begin
            vbias1_r = 0.0;
            vbias2_r = 0.0;
            vbias3_r = 0.0;
            vbias4_r = 0.0;
            vbias5_r = 0.0;
            vbias6_r = 0.0;
        end

        // Front-end stage current bias mirror
        master_current_r           = 80e-6 - (real'(adc_bias) * 10e-6);
        ibias_adc_monitor_source_r = -master_current_r;
        for (int idx = 0; idx < NUM_CAL_STAGES; idx++) begin
            ibias_50u_sink_r[idx] = master_current_r;
        end

        // Pipeline input feed
        vop_r[0] = vip_r;
        von_r[0] = vin_r;
    end

    // Instantiate pipeline stages
    genvar i;
    generate
        for (i = 0; i < NUM_STAGES; i++) begin : gen_stage
            logic stage_clk;
            assign stage_clk = (i % 2 == 0) ? clk1 : clk2;

            if (i == 0) begin : gen_first
                adc_1p5b_stage_cal_first #(
                    .STAGE_GAIN_INIT       (STAGE_GAIN_INIT),
                    .OTA_GAIN_DROP_DB_INIT (OTA_GAIN_DROP_DB_INIT),
                    .ENABLE_NOISE          (ENABLE_NOISE),
                    .NOISE_SEED            (NOISE_SEED + 64'(i * 1009))
                ) u_stage (
                    .msb              (msb[i]),
                    .lsb              (lsb[i]),
                    .vop_r            (vop_r[i+1]),
                    .von_r            (von_r[i+1]),
                    .clk              (stage_clk),
                    .calibrate_stage  (calibrate_stage[i]),
                    .caldac_ctrl      (caldac_ctrl),
                    .force_cal_msb    (force_cal_msb),
                    .force_cal_lsb    (force_cal_lsb),
                    .force_cal_refp   (force_cal_refp),
                    .force_cal_refn   (force_cal_refn),
                    .force_cm         (force_cm),
                    .adc_testmode     (adc_testmode),
                    .adc_disable_gb   (adc_disable_gb),
                    .pd               (pd),
                    .vip_r            (vop_r[i]),
                    .vin_r            (von_r[i]),
                    .vrefp_r          (vrefp_r),
                    .vrefn_r          (vrefn_r),
                    .vcmo_r           (vcmo_r),
                    .ibias_50u_sink_r (ibias_50u_sink_r[i]),
                    .adc_test_in_p_r  (adc_test_in_p_r),
                    .adc_test_in_n_r  (adc_test_in_n_r),
                    .vdda2p5_r        (vdda2p5_r),
                    .vddd2p5_r        (vddd2p5_r),
                    .vssa_r           (vssa_r),
                    .vssd_r           (vssd_r),
                    .mcal_en          (mcal_en),
                    .vcal_p_r         (vcal_p_r),
                    .vcal_n_r         (vcal_n_r),
                    .dv_dt_r          (dv_dt_r)
                );
            end else if (i < NUM_CAL_STAGES) begin : gen_cal
                adc_1p5b_stage_cal #(
                    .STAGE_GAIN_INIT       (STAGE_GAIN_INIT),
                    .OTA_GAIN_DROP_DB_INIT (OTA_GAIN_DROP_DB_INIT),
                    .ENABLE_NOISE          (ENABLE_NOISE),
                    .NOISE_SEED            (NOISE_SEED + 64'(i * 1009))
                ) u_stage (
                    .msb              (msb[i]),
                    .lsb              (lsb[i]),
                    .vop_r            (vop_r[i+1]),
                    .von_r            (von_r[i+1]),
                    .clk              (stage_clk),
                    .adc_disable_gb   (adc_disable_gb),
                    .calibrate_stage  (calibrate_stage[i]),
                    .caldac_ctrl      (caldac_ctrl),
                    .force_cal_msb    (force_cal_msb),
                    .force_cal_lsb    (force_cal_lsb),
                    .pd               (pd),
                    .vip_r            (vop_r[i]),
                    .vin_r            (von_r[i]),
                    .vrefp_r          (vrefp_r),
                    .vrefn_r          (vrefn_r),
                    .vcmo_r           (vcmo_r),
                    .ibias_50u_sink_r (ibias_50u_sink_r[i]),
                    .vdda2p5_r        (vdda2p5_r),
                    .vddd2p5_r        (vddd2p5_r),
                    .vssa_r           (vssa_r),
                    .vssd_r           (vssd_r)
                );
            end else if (HAS_FLASH_2B && (i == NUM_STAGES - 1)) begin : gen_flash
                adc_2b_flash #(
                    .ENABLE_NOISE (ENABLE_NOISE),
                    .NOISE_SEED   (NOISE_SEED + 64'(i * 1009))
                ) u_stage (
                    .msb       (msb[i]),
                    .lsb       (lsb[i]),
                    .clk       (stage_clk),
                    .pd        (pd),
                    .vip_r     (vop_r[i]),
                    .vin_r     (von_r[i]),
                    .vrefp_r   (vrefp_r),
                    .vrefn_r   (vrefn_r),
                    .vcmo_r    (vcmo_r),
                    .vdda2p5_r (vdda2p5_r),
                    .vddd2p5_r (vddd2p5_r),
                    .vssa_r    (vssa_r),
                    .vssd_r    (vssd_r)
                );
            end else begin : gen_backend
                adc_1p5b_stage #(
                    .STAGE_GAIN_INIT       (STAGE_GAIN_INIT),
                    .OTA_GAIN_DROP_DB_INIT (OTA_GAIN_DROP_DB_INIT),
                    .ENABLE_NOISE          (ENABLE_NOISE),
                    .NOISE_SEED            (NOISE_SEED + 64'(i * 1009))
                ) u_stage (
                    .msb            (msb[i]),
                    .lsb            (lsb[i]),
                    .vop_r          (vop_r[i+1]),
                    .von_r          (von_r[i+1]),
                    .clk            (stage_clk),
                    .adc_disable_gb (adc_disable_gb),
                    .vip_r          (vop_r[i]),
                    .vin_r          (von_r[i]),
                    .vrefp_r        (vrefp_r),
                    .vrefn_r        (vrefn_r),
                    .vcmo_r         (vcmo_r),
                    .vbias1_r       (vbias1_r),
                    .vbias2_r       (vbias2_r),
                    .vbias3_r       (vbias3_r),
                    .vbias4_r       (vbias4_r),
                    .vbias5_r       (vbias5_r),
                    .vbias6_r       (vbias6_r),
                    .vdda2p5_r      (vdda2p5_r),
                    .vddd2p5_r      (vddd2p5_r),
                    .vssa_r         (vssa_r),
                    .vssd_r         (vssd_r),
                    .pd             (pd)
                );
            end
        end
    endgenerate

endmodule : adc
