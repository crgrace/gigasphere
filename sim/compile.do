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
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage_cal.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc_1p5b_stage_cal_first.sv"
vlog -sv -lint "$TB_DIR/analog_core/adc.sv"
vlog -sv -lint "$TB_DIR/analog_core/sha.sv"
vlog -sv -lint "$TB_DIR/analog_core/input_mux.sv"
vlog -sv -lint "$TB_DIR/analog_core/input_buffer.sv"
vlog -sv -lint "$TB_DIR/analog_core/refgen_cmos.sv"
vlog -sv -lint "$TB_DIR/analog_core/refgen_bjt.sv"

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

quit -f
