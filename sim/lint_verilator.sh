#!/usr/bin/env bash
#===============================================================================
# File: lint_verilator.sh
# Description: Fast local Verilator lint-only verification hook for GigaSphere RTL.
# Usage: ./lint_verilator.sh [top_module]
#===============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VERILATOR_BIN="${VERILATOR_BIN:-verilator}"
TOP="${1:-gigasphere_dig_top}"
SRC_DIR="$SCRIPT_DIR/../src"

if ! command -v "$VERILATOR_BIN" >/dev/null 2>&1; then
    echo "ERROR: verilator not found on PATH (set VERILATOR_BIN=/path/to/verilator)"
    exit 2
fi

"$VERILATOR_BIN" \
    --lint-only --sv -Wall -Wno-fatal \
    -I"$SRC_DIR/config" \
    --top-module "$TOP" \
    "$SRC_DIR/pkg/gigasphere_pkg.sv" \
    "$SRC_DIR/cal/cal_engine_datapath.sv" \
    "$SRC_DIR/cal/cal_engine_fsm.sv" \
    "$SRC_DIR/cal/cal_engine.sv" \
    "$SRC_DIR/cal/ml_pwl_lut.sv" \
    "$SRC_DIR/nl_common/seq_div_64_32.sv" \
    "$SRC_DIR/nl_mode1_sd/sd_dac_modulator.sv" \
    "$SRC_DIR/nl_mode1_sd/sd_dac_driver.sv" \
    "$SRC_DIR/nl_mode1_sd/sd_dac_top.sv" \
    "$SRC_DIR/nl_mode1_sd/nl_delta_lut.sv" \
    "$SRC_DIR/nl_mode1_sd/sd_legendre_cal.sv" \
    "$SRC_DIR/nl_mode1_sd/nl_mode1_top.sv" \
    "$SRC_DIR/cal/bootstrap_cal_ctrl.sv" \
    "$SRC_DIR/cal/overflow_monitor.sv" \
    "$SRC_DIR/cal/decision_sync.sv" \
    "$SRC_DIR/cal/data_capture.sv" \
    "$SRC_DIR/correction/correction_cell.sv" \
    "$SRC_DIR/correction/nl_poly_corrector.sv" \
    "$SRC_DIR/correction/correction_logic.sv" \
    "$SRC_DIR/correction/dnl_dither_gen.sv" \
    "$SRC_DIR/cal/cal_unit.sv" \
    "$SRC_DIR/config/regfile.sv" \
    "$SRC_DIR/diag/snap_capture_fifo.sv" \
    "$SRC_DIR/diag/dmon_mux_div.sv" \
    "$SRC_DIR/diag/ring_osc_counter.sv" \
    "$SRC_DIR/backend/lvds_ser_clk_div.sv" \
    "$SRC_DIR/backend/ser16_ddr_sdr.sv" \
    "$SRC_DIR/backend/lvds_backend_top.sv" \
    "$SRC_DIR/interface/spi_peripheral.sv" \
    "$SRC_DIR/interface/external_interface.sv" \
    "$SRC_DIR/top/gigasphere_dig_top.sv"
