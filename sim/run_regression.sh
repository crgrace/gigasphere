#!/usr/bin/env bash
#===============================================================================
# File: run_regression.sh
# Description: Unified RTL regression runner for GigaSphere supporting:
#              - Xcelium (xrun)
#              - Questa / ModelSim (vsim)
#              - Verilator 5.x (--binary --timing)
#              - Icarus Verilog (iverilog -g2012 + vvp)
#
# Usage:
#   ./run_regression.sh [--sim auto|xrun|vsim|verilator|iverilog]
#                       [--list] [--dry-run] [tb1 tb2 ...]
#
# Environment overrides:
#   SIM=verilator|iverilog|xrun|vsim|auto
#   VERILATOR_BIN=/path/to/verilator
#   IVERILOG_BIN=/path/to/iverilog
#   VVP_BIN=/path/to/vvp
#===============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ENV_180="/home/lxusers/c/crgrace/projects/180nm/Env618_RHEL7_ADMS21p4CAL22_TSMC018RF-GII_40K_mim1f0_ELDO2022p2_2"
XRUN_BIN="${XRUN_BIN:-/eda/cadence/XCELIUM2409/tools/bin/xrun}"
VERILATOR_BIN="${VERILATOR_BIN:-verilator}"
IVERILOG_BIN="${IVERILOG_BIN:-iverilog}"
VVP_BIN="${VVP_BIN:-vvp}"
SIM="${SIM:-auto}"
DRY_RUN=0
LIST_ONLY=0
USER_TESTS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --sim)
            [[ $# -ge 2 ]] || { echo "ERROR: --sim requires an argument"; exit 2; }
            SIM="$2"
            shift 2
            ;;
        --sim=*)
            SIM="${1#*=}"
            shift
            ;;
        --dry-run)
            DRY_RUN=1
            shift
            ;;
        --list)
            LIST_ONLY=1
            shift
            ;;
        -h|--help)
            sed -n '2,20p' "${BASH_SOURCE[0]}"
            exit 0
            ;;
        --)
            shift
            USER_TESTS+=("$@")
            break
            ;;
        *)
            USER_TESTS+=("$1")
            shift
            ;;
    esac
done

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
    "gigasphere_180nm_audit_tb"
    "test_bus_and_legendre_e2e_tb"
    "lvds_ser_clk_tb"
    "bootstrap_cal_tb"
)

if [[ $LIST_ONLY -eq 1 ]]; then
    printf "%s\n" "${ALL_TESTS[@]}"
    exit 0
fi

if [[ ${#USER_TESTS[@]} -gt 0 ]]; then
    TESTS=("${USER_TESTS[@]}")
else
    TESTS=("${ALL_TESTS[@]}")
fi

cd "$SCRIPT_DIR"
mkdir -p logs

SRC_DIR="../src"
TB_DIR="../testbench"

RTL_FILES=(
    "$SRC_DIR/pkg/gigasphere_pkg.sv"
    "$TB_DIR/analog_core/analog_rnm_pkg.sv"
    "$TB_DIR/analog_core/adc_2b_flash.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage_cal.sv"
    "$TB_DIR/analog_core/adc_1p5b_stage_cal_first.sv"
    "$TB_DIR/analog_core/adc.sv"
    "$TB_DIR/analog_core/adc_core_18stg_rnm.sv"
    "$TB_DIR/analog_core/sha.sv"
    "$TB_DIR/analog_core/bessel_s2d.sv"
    "$TB_DIR/analog_core/csa.sv"
    "$TB_DIR/analog_core/sd_rc_filter.sv"
    "$TB_DIR/analog_core/input_mux.sv"
    "$TB_DIR/analog_core/input_buffer.sv"
    "$TB_DIR/analog_core/refgen_cmos.sv"
    "$TB_DIR/analog_core/refgen_bjt.sv"
    "$SRC_DIR/cal/cal_engine_datapath.sv"
    "$SRC_DIR/cal/cal_engine_fsm.sv"
    "$SRC_DIR/cal/cal_engine.sv"
    "$SRC_DIR/cal/ml_pwl_lut.sv"
    "$SRC_DIR/nl_common/seq_div_64_32.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_modulator.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_driver.sv"
    "$SRC_DIR/nl_mode1_sd/sd_dac_top.sv"
    "$SRC_DIR/nl_mode1_sd/nl_delta_lut.sv"
    "$SRC_DIR/nl_mode1_sd/sd_legendre_cal.sv"
    "$SRC_DIR/nl_mode1_sd/nl_mode1_top.sv"
    "$SRC_DIR/cal/bootstrap_cal_ctrl.sv"
    "$SRC_DIR/cal/overflow_monitor.sv"
    "$SRC_DIR/cal/decision_sync.sv"
    "$SRC_DIR/cal/data_capture.sv"
    "$SRC_DIR/correction/correction_cell.sv"
    "$SRC_DIR/correction/nl_poly_corrector.sv"
    "$SRC_DIR/correction/correction_logic.sv"
    "$SRC_DIR/correction/dnl_dither_gen.sv"
    "$SRC_DIR/cal/cal_unit.sv"
    "$SRC_DIR/config/regfile.sv"
    "$SRC_DIR/diag/snap_capture_fifo.sv"
    "$SRC_DIR/diag/dmon_mux_div.sv"
    "$SRC_DIR/diag/ring_osc_counter.sv"
    "$SRC_DIR/backend/lvds_ser_clk_div.sv"
    "$SRC_DIR/backend/ser16_ddr_sdr.sv"
    "$SRC_DIR/backend/lvds_backend_top.sv"
    "$SRC_DIR/interface/spi_peripheral.sv"
    "$SRC_DIR/interface/external_interface.sv"
    "$SRC_DIR/top/gigasphere_dig_top.sv"
)

detect_sim() {
    if [[ "$SIM" != "auto" ]]; then
        echo "$SIM"
        return
    fi
    if [[ -x "$XRUN_BIN" ]]; then
        echo "xrun"
    elif command -v vsim >/dev/null 2>&1; then
        echo "vsim"
    elif command -v "$VERILATOR_BIN" >/dev/null 2>&1; then
        echo "verilator"
    elif command -v "$IVERILOG_BIN" >/dev/null 2>&1 && command -v "$VVP_BIN" >/dev/null 2>&1; then
        echo "iverilog"
    else
        echo "none"
    fi
}

SELECTED_SIM="$(detect_sim)"

check_pass_fail() {
    local log_file="$1"
    grep -q "TEST_PASSED" "$log_file" && ! grep -q "TEST_FAILED" "$log_file"
}

run_summary() {
    local label="$1"
    local pass_count=0
    local fail_count=0
    local failed_tests=()
    echo "========================================"
    echo " GigaSphere $label Regression"
    echo "========================================"
    for tb in "${TESTS[@]}"; do
        local tb_file="$TB_DIR/unit_tests/${tb}.sv"
        if [[ ! -f "$tb_file" ]]; then
            printf "  %-32s ... SKIP (missing %s)\n" "$tb" "$tb_file"
            fail_count=$((fail_count + 1))
            failed_tests+=("$tb")
            continue
        fi
        if [[ $DRY_RUN -eq 1 ]]; then
            echo "[DRY-RUN] $SELECTED_SIM: $tb ($tb_file)"
            continue
        fi
        local log_file="logs/${tb}_${SELECTED_SIM}.log"
        printf "  %-32s ... " "$tb"
        if "$2" "$tb" "$tb_file" "$log_file"; then
            if check_pass_fail "$log_file"; then
                echo "PASS"
                pass_count=$((pass_count + 1))
            else
                echo "FAIL (check $log_file)"
                fail_count=$((fail_count + 1))
                failed_tests+=("$tb")
            fi
        else
            echo "FAIL ($SELECTED_SIM error - check $log_file)"
            fail_count=$((fail_count + 1))
            failed_tests+=("$tb")
        fi
    done
    if [[ $DRY_RUN -eq 1 ]]; then
        exit 0
    fi
    echo "========================================"
    echo " Summary: $pass_count passed, $fail_count failed"
    echo "========================================"
    [[ $fail_count -eq 0 ]] || { echo "Failed: ${failed_tests[*]}"; exit 1; }
}

run_one_xrun() {
    local tb="$1" tb_file="$2" log_file="$3"
    local empty_cds="/tmp/gigasphere_empty_cds.lib"
    : > "$empty_cds"
    tcsh -c "source $ENV_180 && $XRUN_BIN -q -timescale 1ns/10ps -cdslib $empty_cds -xmlibdirname xcelium_${tb} -sv -incdir $SRC_DIR/config -top $tb -access +r ${RTL_FILES[*]} $tb_file" > "$log_file" 2>&1
}

run_one_vsim() {
    local tb="$1" _tb_file="$2" log_file="$3"
    vsim -c -work work "$tb" -do "onbreak {quit -code 1}; onerror {quit -code 1}; run -all; quit -f" > "$log_file" 2>&1
}

run_one_verilator() {
    local tb="$1" tb_file="$2" log_file="$3"
    local mdir="verilator_${tb}"
    rm -rf "$mdir"
    # Note: Verilator 5.x supports --binary --timing for SV testbenches.
    # For class-based CRV (gigasphere_crv_tb), a solver-enabled Verilator build is required.
    "$VERILATOR_BIN" \
        --binary --timing -j 0 \
        --sv --timescale-override 1ns/10ps \
        -Wno-fatal -Wno-WIDTH -Wno-LATCH -Wno-UNOPTFLAT \
        -Wno-BLKSEQ -Wno-TIMESCALEMOD -Wno-STMTDLY -Wno-ASSIGNDLY \
        -I"$SRC_DIR/config" \
        --top-module "$tb" \
        --Mdir "$mdir" \
        "${RTL_FILES[@]}" "$tb_file" > "$log_file" 2>&1 \
    && "./${mdir}/V${tb}" >> "$log_file" 2>&1
}

run_one_iverilog() {
    local tb="$1" tb_file="$2" log_file="$3"
    local vvp_out="iverilog_${tb}.vvp"
    # Note: Icarus Verilog -g2012 has partial SystemVerilog support (e.g., no SV
    # class randomization in gigasphere_crv_tb, limited package/struct features).
    "$IVERILOG_BIN" \
        -g2012 -Wall \
        -I"$SRC_DIR/config" \
        -s "$tb" \
        -o "$vvp_out" \
        "${RTL_FILES[@]}" "$tb_file" > "$log_file" 2>&1 \
    && "$VVP_BIN" "$vvp_out" >> "$log_file" 2>&1
}

case "$SELECTED_SIM" in
    xrun)
        if [[ $DRY_RUN -eq 0 && ! -x "$XRUN_BIN" ]]; then
            echo "ERROR: xrun not found at $XRUN_BIN"
            exit 2
        fi
        run_summary "Xcelium (xrun)" run_one_xrun
        ;;
    vsim)
        if [[ $DRY_RUN -eq 0 ]] && ! command -v vsim >/dev/null 2>&1; then
            echo "ERROR: vsim not found on PATH"
            exit 2
        fi
        if [[ $DRY_RUN -eq 0 ]]; then
            vsim -c -do compile.do > logs/compile.log 2>&1
        fi
        run_summary "Questa/ModelSim (vsim)" run_one_vsim
        ;;
    verilator)
        if [[ $DRY_RUN -eq 0 ]] && ! command -v "$VERILATOR_BIN" >/dev/null 2>&1; then
            echo "ERROR: verilator not found on PATH (set VERILATOR_BIN=/path/to/verilator)"
            exit 2
        fi
        run_summary "Verilator (--binary --timing)" run_one_verilator
        ;;
    iverilog)
        if [[ $DRY_RUN -eq 0 ]] && { ! command -v "$IVERILOG_BIN" >/dev/null 2>&1 || ! command -v "$VVP_BIN" >/dev/null 2>&1; }; then
            echo "ERROR: iverilog/vvp not found on PATH (set IVERILOG_BIN/VVP_BIN)"
            exit 2
        fi
        run_summary "Icarus Verilog (-g2012)" run_one_iverilog
        ;;
    *)
        echo "ERROR: No supported simulator found (tried xrun, vsim, verilator, iverilog)."
        echo "       Pass --sim <xrun|vsim|verilator|iverilog> or install Verilator/Icarus Verilog locally."
        exit 2
        ;;
esac
