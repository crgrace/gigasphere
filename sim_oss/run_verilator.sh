#!/usr/bin/env bash
#===============================================================================
# File: run_verilator.sh
# Description: Open-source Verilator compilation & regression runner for
#              GigaSphere RTL + SV-RNM testbenches on macOS / Linux.
#
# Usage:
#   ./run_verilator.sh                        # Compile & run all 22 tests
#   ./run_verilator.sh adc_tb gigasphere_top_tb
#   ./run_verilator.sh --trace adc_tb         # Enable FST waveform trace support
#   ./run_verilator.sh --clean                # Remove build_verilator/ and logs/
#===============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TB_DIR="$SCRIPT_DIR/../testbench/unit_tests"
BUILD_DIR="$SCRIPT_DIR/build_verilator"
LOG_DIR="$SCRIPT_DIR/logs"

ALL_TESTS=(
    "pkg_smoke_tb"
    "adc_1p5b_stage_cal_tb"
    "adc_tb"
    "analog_frontend_tb"
    "cal_engine_datapath_tb"
    "cal_engine_fsm_tb"
    "cal_engine_tb"
    "cal_support_tb"
    "correction_cell_tb"
    "correction_logic_tb"
    "cal_unit_tb"
    "regfile_tb"
    "spi_peripheral_tb"
    "external_interface_tb"
    "gigasphere_top_tb"
    "gigasphere_crv_tb"
    "gigasphere_ota_nl_tb"
    "nl_mode1_sd_tb"
    "gigasphere_dual_nl_tb"
    "sd_dac_tb"
    "cal_mode_compare_tb"
    "analog_rnm_p0p1_tb"
)

TRACE_FLAGS=()
TESTS=()
for arg in "$@"; do
    case "$arg" in
        --trace)
            TRACE_FLAGS=(--trace-fst)
            ;;
        --clean)
            rm -rf "$BUILD_DIR" "$LOG_DIR"
            echo "Cleaned $BUILD_DIR and $LOG_DIR"
            exit 0
            ;;
        -h|--help)
            sed -n '2,12p' "$0"
            exit 0
            ;;
        *)
            TESTS+=("$arg")
            ;;
    esac
done

if [[ ${#TESTS[@]} -eq 0 ]]; then
    TESTS=("${ALL_TESTS[@]}")
fi

if ! command -v verilator >/dev/null 2>&1; then
    echo "ERROR: verilator not found in PATH. Install with: brew install verilator" >&2
    exit 1
fi

cd "$SCRIPT_DIR"
mkdir -p "$BUILD_DIR" "$LOG_DIR"

JOBS="$(sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)"

echo "========================================"
echo " GigaSphere Verilator Regression"
echo " Verilator: $(verilator --version)"
echo " Running ${#TESTS[@]} test(s) (build -j $JOBS)"
echo "========================================"

PASS_COUNT=0
FAIL_COUNT=0
FAILED_TESTS=()

for tb in "${TESTS[@]}"; do
    tb_file="$TB_DIR/${tb}.sv"
    if [[ ! -f "$tb_file" ]]; then
        printf "  %-32s ... FAIL (missing %s)\n" "$tb" "$tb_file"
        FAIL_COUNT=$((FAIL_COUNT + 1))
        FAILED_TESTS+=("$tb")
        continue
    fi

    obj_dir="$BUILD_DIR/obj_${tb}"
    compile_log="$LOG_DIR/${tb}_compile.log"
    run_log="$LOG_DIR/${tb}.log"

    printf "  %-32s ... " "$tb"

    if ! verilator --binary --timing --assert -sv -Wno-fatal -Wno-ASCRANGE \
        --timescale 1ns/10ps \
        -j "$JOBS" \
        ${TRACE_FLAGS[@]+"${TRACE_FLAGS[@]}"} \
        --Mdir "$obj_dir" \
        --top-module "$tb" \
        -f "$SCRIPT_DIR/filelist.f" \
        "$tb_file" > "$compile_log" 2>&1; then
        echo "FAIL (compile error - see sim_oss/logs/${tb}_compile.log)"
        FAIL_COUNT=$((FAIL_COUNT + 1))
        FAILED_TESTS+=("$tb")
        continue
    fi

    if "$obj_dir/V${tb}" > "$run_log" 2>&1; then
        if grep -q "TEST_PASSED" "$run_log" && ! grep -q "TEST_FAILED" "$run_log"; then
            echo "PASS"
            PASS_COUNT=$((PASS_COUNT + 1))
        else
            echo "FAIL (missing TEST_PASSED or found TEST_FAILED - see sim_oss/logs/${tb}.log)"
            FAIL_COUNT=$((FAIL_COUNT + 1))
            FAILED_TESTS+=("$tb")
        fi
    else
        echo "FAIL (runtime error - see sim_oss/logs/${tb}.log)"
        FAIL_COUNT=$((FAIL_COUNT + 1))
        FAILED_TESTS+=("$tb")
    fi
done

echo "========================================"
echo " Summary: $PASS_COUNT passed, $FAIL_COUNT failed"
echo "========================================"

if [[ $FAIL_COUNT -ne 0 ]]; then
    echo "Failed tests: ${FAILED_TESTS[*]}"
    exit 1
fi

exit 0
