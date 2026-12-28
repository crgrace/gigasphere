#!/usr/bin/env bash
#===============================================================================
# File: run_iverilog.sh
# Description: Companion Icarus Verilog (-g2012) runner for a single testbench.
#              NOTE: Icarus Verilog has partial SystemVerilog-2012 support
#              (e.g., unpacked array ports, packages, some SV constructs may fail
#              to compile). Use ./run_verilator.sh for the full 22-test
#              GigaSphere RTL + SV-RNM regression.
#
# Usage:
#   ./run_iverilog.sh <tb_name>
#   ./run_iverilog.sh --clean
#===============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$SCRIPT_DIR/../src"
TB_DIR="$SCRIPT_DIR/../testbench"
BUILD_DIR="$SCRIPT_DIR/build_iverilog"
LOG_DIR="$SCRIPT_DIR/logs"

if [[ $# -ne 1 ]]; then
    sed -n '2,12p' "$0"
    exit 1
fi

case "$1" in
    --clean)
        rm -rf "$BUILD_DIR" "$LOG_DIR"
        echo "Cleaned $BUILD_DIR and $LOG_DIR"
        exit 0
        ;;
    -h|--help)
        sed -n '2,12p' "$0"
        exit 0
        ;;
esac

TB_NAME="$1"
TB_FILE="$TB_DIR/unit_tests/${TB_NAME}.sv"

if ! command -v iverilog >/dev/null 2>&1 || ! command -v vvp >/dev/null 2>&1; then
    echo "ERROR: iverilog/vvp not found in PATH. Install with: brew install icarus-verilog" >&2
    exit 1
fi

if [[ ! -f "$TB_FILE" ]]; then
    echo "ERROR: testbench not found: $TB_FILE" >&2
    exit 1
fi

cd "$SCRIPT_DIR"
mkdir -p "$BUILD_DIR" "$LOG_DIR"

OUT_BIN="$BUILD_DIR/${TB_NAME}.vvp"
COMPILE_LOG="$LOG_DIR/${TB_NAME}_iverilog_compile.log"
RUN_LOG="$LOG_DIR/${TB_NAME}_iverilog.log"

RTL_FILES=(
    "$SRC_DIR/pkg/gigasphere_pkg.sv"
    "$TB_DIR/analog_core/analog_rnm_pkg.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage_cal.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage_cal_first.sv"
    "$TB_DIR/analog_core/adc_2b_flash.sv"
    "$TB_DIR/analog_core/adc.sv"
    "$TB_DIR/analog_core/csa.sv"
    "$TB_DIR/analog_core/bessel_s2d.sv"
    "$TB_DIR/analog_core/input_mux.sv"
    "$TB_DIR/analog_core/input_buffer.sv"
    "$TB_DIR/analog_core/refgen_cmos.sv"
    "$TB_DIR/analog_core/refgen_bjt.sv"
    "$TB_DIR/analog_core/sd_rc_filter.sv"
    "$SRC_DIR/cal/cal_engine_datapath.sv"
    "$SRC_DIR/cal/cal_engine_fsm.sv"
    "$SRC_DIR/cal/cal_engine.sv"
    "$SRC_DIR/cal/overflow_monitor.sv"
    "$SRC_DIR/cal/decision_sync.sv"
    "$SRC_DIR/cal/data_capture.sv"
    "$SRC_DIR/correction/correction_cell.sv"
    "$SRC_DIR/correction/correction_logic.sv"
    "$SRC_DIR/cal/cal_unit.sv"
    "$SRC_DIR/nl_common/seq_div_64_32.sv"
    "$SRC_DIR/nl_mode0_pwl/pwl_ml_lut.sv"
    "$SRC_DIR/nl_mode0_pwl/pwl_nl_corr.sv"
    "$SRC_DIR/nl_mode0_pwl/pwl_cal_ctrl.sv"
    "$SRC_DIR/nl_mode0_pwl/nl_mode0_top.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_modulator.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_driver.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_top.sv"
    "$SRC_DIR/nl_mode1_sd/nl_delta_lut.sv"
    "$SRC_DIR/nl_mode1_sd/sd_legendre_cal.sv"
    "$SRC_DIR/nl_mode1_sd/nl_mode1_top.sv"
    "$SRC_DIR/nl_common/nl_cal_mux_top.sv"
    "$SRC_DIR/config/regfile.sv"
    "$SRC_DIR/interface/spi_peripheral.sv"
    "$SRC_DIR/interface/external_interface.sv"
    "$SRC_DIR/top/gigasphere_dig_top.sv"
)

echo "========================================"
echo " GigaSphere Icarus Verilog Run: $TB_NAME"
echo "========================================"
echo "[1/2] Compiling with iverilog -g2012..."
if ! iverilog -g2012 -I"$SRC_DIR/config" -s "$TB_NAME" -o "$OUT_BIN" "${RTL_FILES[@]}" "$TB_FILE" > "$COMPILE_LOG" 2>&1; then
    echo "COMPILE FAILED (see sim_oss/logs/${TB_NAME}_iverilog_compile.log):"
    cat "$COMPILE_LOG"
    echo ""
    echo "Tip: Icarus Verilog has partial SystemVerilog-2012 support."
    echo "     Use ./run_verilator.sh $TB_NAME for full SV + RNM support."
    exit 1
fi

echo "[2/2] Running with vvp..."
if vvp "$OUT_BIN" > "$RUN_LOG" 2>&1; then
    cat "$RUN_LOG"
    if grep -q "TEST_PASSED" "$RUN_LOG" && ! grep -q "TEST_FAILED" "$RUN_LOG"; then
        echo "Result: PASS"
        exit 0
    else
        echo "Result: FAIL (missing TEST_PASSED or found TEST_FAILED)"
        exit 1
    fi
else
    cat "$RUN_LOG"
    echo "Result: FAIL (runtime error)"
    exit 1
fi
