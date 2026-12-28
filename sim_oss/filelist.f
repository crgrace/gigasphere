//==============================================================================
// GigaSphere RTL & SV-RNM Analog Core Filelist (for Verilator / Open-Source Sim)
// Paths are relative to sim_oss/
//==============================================================================
+incdir+../src/config

// 1. Config Definitions (MUST be first so Verilator places localparams in $unit
//    and both regfile.sv and gigasphere_dig_top.sv see them despite the include guard)
../src/config/config_word_defs.sv

// 2. Packages
../src/pkg/gigasphere_pkg.sv

// 3. Analog Real-Number Models
../testbench/analog_core/analog_rnm_pkg.sv
../testbench/analog_core/adc_1p5b_stage.sv
../testbench/analog_core/adc_1p5b_stage_cal.sv
../testbench/analog_core/adc_1p5b_stage_cal_first.sv
../testbench/analog_core/adc_2b_flash.sv
../testbench/analog_core/adc.sv
../testbench/analog_core/csa.sv
../testbench/analog_core/bessel_s2d.sv
../testbench/analog_core/input_mux.sv
../testbench/analog_core/input_buffer.sv
../testbench/analog_core/refgen_cmos.sv
../testbench/analog_core/refgen_bjt.sv
../testbench/analog_core/sd_rc_filter.sv

// 4. RTL Modules - Calibration, Correction, Config & Interface
../src/cal/cal_engine_datapath.sv
../src/cal/cal_engine_fsm.sv
../src/cal/cal_engine.sv
../src/cal/overflow_monitor.sv
../src/cal/decision_sync.sv
../src/cal/data_capture.sv

../src/correction/correction_cell.sv
../src/correction/correction_logic.sv

../src/cal/cal_unit.sv

// 5. Separable Dual-Mode Nonlinear Calibration Subsystems
../src/nl_common/seq_div_64_32.sv
../src/nl_mode0_pwl/pwl_ml_lut.sv
../src/nl_mode0_pwl/pwl_nl_corr.sv
../src/nl_mode0_pwl/pwl_cal_ctrl.sv
../src/nl_mode0_pwl/nl_mode0_top.sv
../src/nl_mode1_sd/sd_dac_modulator.sv
../src/nl_mode1_sd/sd_dac_driver.sv
../src/nl_mode1_sd/sd_dac_top.sv
../src/nl_mode1_sd/nl_delta_lut.sv
../src/nl_mode1_sd/sd_legendre_cal.sv
../src/nl_mode1_sd/nl_mode1_top.sv
../src/nl_common/nl_cal_mux_top.sv

../src/config/regfile.sv
../src/interface/spi_peripheral.sv
../src/interface/external_interface.sv

../src/top/gigasphere_dig_top.sv
