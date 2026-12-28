#===============================================================================
# File: compile.do
# Description: Questa/ModelSim compilation script for GigaSphere RTL & TBs.
#              Run from the sim/ directory.
#===============================================================================

onerror {quit -code 1}

if {![file exists work]} {
    vlib work
}
vmap work work

set SRC_DIR "../src"
set TB_DIR  "../testbench"

#-------------------------------------------------------------------------------
# 1. Packages
#-------------------------------------------------------------------------------
vlog -sv -lint "$SRC_DIR/pkg/gigasphere_pkg.sv"

#-------------------------------------------------------------------------------
# 2. Analog Real-Number Models (Phase 1)
#-------------------------------------------------------------------------------
vlog -sv -lint "$TB_DIR/analog_core/analog_rnm_pkg.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage_cal.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage_cal_first.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_2b_flash.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc.sv"
vlog -sv -lint "$TB_DIR/analog_core/csa.sv"
vlog -sv -lint "$TB_DIR/analog_core/bessel_s2d.sv"
vlog -sv -lint "$TB_DIR/analog_core/input_mux.sv"
vlog -sv -lint "$TB_DIR/analog_core/input_buffer.sv"
vlog -sv -lint "$TB_DIR/analog_core/refgen_cmos.sv"
vlog -sv -lint "$TB_DIR/analog_core/refgen_bjt.sv"
vlog -sv -lint "$TB_DIR/analog_core/sd_rc_filter.sv"

#-------------------------------------------------------------------------------
# 3. RTL Modules - Calibration, Correction, Config & Interface
#-------------------------------------------------------------------------------
vlog -sv -lint "$SRC_DIR/cal/cal_engine_datapath.sv"
vlog -sv -lint "$SRC_DIR/cal/cal_engine_fsm.sv"
vlog -sv -lint "$SRC_DIR/cal/cal_engine.sv"
vlog -sv -lint "$SRC_DIR/cal/overflow_monitor.sv"
vlog -sv -lint "$SRC_DIR/cal/decision_sync.sv"
vlog -sv -lint "$SRC_DIR/cal/data_capture.sv"

vlog -sv -lint "$SRC_DIR/correction/correction_cell.sv"
vlog -sv -lint "$SRC_DIR/correction/correction_logic.sv"

vlog -sv -lint "$SRC_DIR/cal/cal_unit.sv"

# Separable Dual-Mode Nonlinear Calibration Modules
vlog -sv -lint "$SRC_DIR/nl_common/seq_div_64_32.sv"
vlog -sv -lint "$SRC_DIR/nl_mode0_pwl/pwl_ml_lut.sv"
vlog -sv -lint "$SRC_DIR/nl_mode0_pwl/pwl_nl_corr.sv"
vlog -sv -lint "$SRC_DIR/nl_mode0_pwl/pwl_cal_ctrl.sv"
vlog -sv -lint "$SRC_DIR/nl_mode0_pwl/nl_mode0_top.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/sd_dac_modulator.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/sd_dac_driver.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/sd_dac_top.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/nl_delta_lut.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/sd_legendre_cal.sv"
vlog -sv -lint "$SRC_DIR/nl_mode1_sd/nl_mode1_top.sv"
vlog -sv -lint "$SRC_DIR/nl_common/nl_cal_mux_top.sv"

vlog -sv -lint "+incdir+$SRC_DIR/config" "$SRC_DIR/config/regfile.sv"
vlog -sv -lint "$SRC_DIR/interface/spi_peripheral.sv"
vlog -sv -lint "$SRC_DIR/interface/external_interface.sv"

vlog -sv -lint "+incdir+$SRC_DIR/config" "$SRC_DIR/top/gigasphere_dig_top.sv"

#-------------------------------------------------------------------------------
# 4. Unit & Integration Testbenches
#-------------------------------------------------------------------------------
vlog -sv -lint "$TB_DIR/unit_tests/pkg_smoke_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/adc_1p5b_stage_cal_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/adc_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/analog_frontend_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_engine_datapath_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_engine_fsm_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_engine_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_support_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/correction_cell_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/correction_logic_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_unit_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/regfile_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/spi_peripheral_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/external_interface_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/gigasphere_top_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/gigasphere_crv_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/gigasphere_ota_nl_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/nl_mode1_sd_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/gigasphere_dual_nl_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/sd_dac_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/cal_mode_compare_tb.sv"
vlog -sv -lint "$TB_DIR/unit_tests/analog_rnm_p0p1_tb.sv"

quit -f
