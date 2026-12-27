#!/usr/bin/env bash
#===============================================================================
# File: run_regression.sh
# Description: Automated Questa/ModelSim compilation and regression runner
#              for GigaSphere. Sources the tcsh EDA environment if vlog/vsim
#              are not already in PATH.
# Usage:
#   ./run_regression.sh              # Compile and run all registered tests
#   ./run_regression.sh <tb_name>    # Compile and run a specific testbench
#===============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EDA_ENV="/home/lxusers/c/crgrace/projects/65nm/cadence/Env231_RHELx_ADMS23p4CAL24_INVS22_TSMCN65_9lm"

# Registered unit and integration testbenches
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

if [[ $# -gt 0 ]]; then
    TESTS=("$@")
else
    TESTS=("${ALL_TESTS[@]}")
fi

# Helper to run a command in the current shell or via tcsh with EDA_ENV sourced
run_eda() {
    local cmd="$1"
    if command -v vlog >/dev/null 2>&1 && command -v vsim >/dev/null 2>&1; then
        bash -c "$cmd"
    else
        if [[ ! -f "$EDA_ENV" ]]; then
            echo "ERROR: vlog/vsim not in PATH and EDA env file not found: $EDA_ENV" >&2
            exit 1
        fi
        tcsh -c "source $EDA_ENV && $cmd"
    fi
}

cd "$SCRIPT_DIR"
mkdir -p logs

echo "========================================"
echo " GigaSphere Questa/ModelSim Regression"
echo "========================================"
echo "[1/2] Compiling design and testbenches..."
if ! run_eda "vsim -c -do compile.do" > logs/compile.log 2>&1; then
    echo "COMPILE FAILED! See sim/logs/compile.log:"
    cat logs/compile.log
    exit 1
fi
echo "Compile succeeded."

echo "[2/2] Running ${#TESTS[@]} test(s)..."
PASS_COUNT=0
FAIL_COUNT=0
FAILED_TESTS=()

for tb in "${TESTS[@]}"; do
    log_file="logs/${tb}.log"
    printf "  %-32s ... " "$tb"
    if run_eda "vsim -c -work work $tb -do 'onbreak {quit -code 1}; onerror {quit -code 1}; run -all; quit -f'" > "$log_file" 2>&1; then
        if grep -q "TEST_PASSED" "$log_file" && ! grep -q "TEST_FAILED" "$log_file"; then
            echo "PASS"
            PASS_COUNT=$((PASS_COUNT + 1))
        else
            echo "FAIL (missing TEST_PASSED or found TEST_FAILED - see sim/$log_file)"
            FAIL_COUNT=$((FAIL_COUNT + 1))
            FAILED_TESTS+=("$tb")
        fi
    else
        echo "FAIL (simulator error - see sim/$log_file)"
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
