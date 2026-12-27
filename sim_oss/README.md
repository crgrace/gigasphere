# GigaSphere Open-Source Simulation Scripts (`sim_oss/`)

Run the GigaSphere SystemVerilog RTL and SV-RNM (plain `real`-port) testbenches locally on macOS or Linux using **Verilator** (primary) or **Icarus Verilog** (companion).

## Prerequisites

On macOS via Homebrew:
```bash
brew install verilator icarus-verilog surfer
```

## Files

- `filelist.f` — Dependency-ordered filelist of `config_word_defs.sv`, `gigasphere_pkg.sv`, the 9 analog core RNM modules, and all 13 digital RTL modules.
- `run_verilator.sh` — Full 17-testbench Verilator (`--binary --timing -sv`) regression runner.
- `run_iverilog.sh` — Companion Icarus Verilog (`-g2012`) runner for individual testbenches.
- `.gitignore` — Excludes generated build directories, logs, and waveform traces.

> **Why `config_word_defs.sv` is listed first in `filelist.f`:** `config_word_defs.sv` has an `` `ifndef CONFIG_WORD_DEFS_SV `` include guard and is `` `include ``d in both `src/config/regfile.sv` and `src/top/gigasphere_dig_top.sv`. Verilator compiles files into a shared compilation unit, so listing `config_word_defs.sv` first places its `localparam` definitions in `$unit`, making them visible to both modules without modifying any RTL.

## Usage

Run commands from `sim_oss/` (or invoke via path):

```bash
cd /Users/tito/Projects/gigasphere/sim_oss

# Run all 17 registered testbenches with Verilator
./run_verilator.sh

# Run one or more specific testbenches
./run_verilator.sh pkg_smoke_tb adc_tb gigasphere_top_tb

# Compile with FST waveform tracing enabled (for testbenches that call $dumpfile/$dumpvars)
./run_verilator.sh --trace adc_tb

# View a generated waveform trace in Surfer
surfer <path-to-trace.fst>

# Clean Verilator build artifacts and logs
./run_verilator.sh --clean
```

### Icarus Verilog Companion Runner

```bash
./run_iverilog.sh pkg_smoke_tb
```

Note: Icarus Verilog has partial SystemVerilog-2012 support (for example, unpacked array ports and certain package/method constructs may fail to compile). Use `./run_verilator.sh` for the full regression suite.
