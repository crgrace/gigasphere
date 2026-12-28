# GigaSphere Dual-Mode Nonlinear Calibration Plan & TSMC 180nm MS G Area Estimate

**Target Process**: TSMC 180nm MS G (`1.8 V` core digital logic / `3.3 V` thick-oxide analog & I/O)  
**ADC Baseline**: 16 Channels, `17` × 1.5-bit MDAC Stages (`[0..16]`) + Stage-18 2-bit Flash (`[17]`) = `19` raw bits, `14-bit` nominal, `65–100 MS/s`, $V_{\text{ref,pp,diff}} = 3.6\text{ V}$ ($V_{\text{REFP}} = 2.55\text{ V}$, $V_{\text{REFN}} = 0.75\text{ V}$, $V_{\text{CMO}} = 1.65\text{ V}$)  
**Mode Selection Register**: `CAL_5` (`addr = 13'h1024`, `config_bits[36]`) — already wired in `src/top/gigasphere_dig_top.sv` and `src/config/regfile.sv`:
- `CAL_5[3:0]` = `nl_cal_stages` (`0..8`, default `4`) — number of front-end stages receiving nonlinear calibration (clamped to `NUM_CAL_STAGES = 8`).
- `CAL_5[4]` = `nl_cal_mode`:
  - **`0`** — **Mode 0: PWL OTA Nonlinear Calibration** (Grace–Hurst–Lewis 2-swing `force_cm` bootstrapping + 16-entry SPI-programmable PWL ML lookup table; see [`ml_nl_calibration_spec.md`](ml_nl_calibration_spec.md)).
  - **`1`** — **Mode 1: $\Sigma\Delta$ DAC Legendre / Delta-LUT Calibration** (Tier-1A/1B linear weights + $C_0, C_1$ + slow equilibrated 18-bit 1-bit-output $\Sigma\Delta$ DAC sweep extracting $L_2, L_3, L_5$ only + `512 × 9-bit` signed `sQ2.6` Delta LUT; see `gigasphere_sim/docs/SigmaDelta_DAC_Calibration_Spec.md`).
- `CAL_5[5]` = `nl_cal_en` (`0`: linear calibration only, both NL datapaths clock-gated; `1`: run & apply the mode selected by `nl_cal_mode`).

---

## 1. Unified Dual-Mode Architecture & Shared Hardware Strategy

The two nonlinear calibration schemes are **mutually exclusive at any point in time**, so the chip shares a **single chip-wide calibration solver** (`0 mW` run-time power during normal ADC conversion) and **clock-gates whichever run-time correction path is inactive**.

```text
                           CAL_5[4] (nl_cal_mode) & CAL_5[5] (nl_cal_en)
                                              │
                 ┌────────────────────────────┴────────────────────────────┐
                 ▼ (nl_cal_mode == 0)                                      ▼ (nl_cal_mode == 1)
   ┌─────────────────────────────────┐                       ┌─────────────────────────────────┐
   │  Mode 0: PWL OTA NL Cal         │                       │  Mode 1: ΣΔ DAC Legendre/LUT    │
   │  • 2-swing force_cm (J_qtr vs   │                       │  • 18b 1-bit ΣΔ DAC + RC LPF    │
   │    J_zero) on stages 0..N_nl-1  │                       │  • Slow eq. sweep -> L2, L3, L5 │
   │  • 16-entry PWL LUT -> c3,c5,c7 │                       │  • Endpoint-anchored g0..g5       │
   │  • Per-stage poly corr pipeline │                       │  • 512 × 9b Delta LUT/ch + add  │
   └────────────────┬────────────────┘                       └────────────────┬────────────────┘
                    └──────────────────┬───────────────────────────────────────┘
                                       ▼
                     ┌───────────────────────────────────────────┐
                     │ Shared Chip-Wide Calibration Solver (1×)  │
                     │ • 64b / 32b Sequential Shift-Sub Divider  │
                     │ • 32b × 32b -> 64b Shared MAC             │
                     │ • Round-robin arbiter over CH[0..15]      │
                     │ • Unified SPI config / diag / LUT bus     │
                     └───────────────────────────────────────────┘
```

### Shared Resources (Eliminating Duplicate Silicon)
1. **Sequential `64b / 32b` Shift-Subtract Divider (`1×` chip-wide, `~480 GE`)**:
   - Mode 0 uses it for `(J_qtr - J_zero) / J_qtr` and PWL fraction `t = (rho - knot[i]) / (knot[i+1] - knot[i])`.
   - Mode 1 uses it for 1 division in Tier 1B ($C_1 = S_{\text{ideal}} / S_{\text{meas}}$) and 3 divisions in Tier 2A ($c_k = M_k / D_k$ for $k \in \{2, 3, 5\}$).
2. **Shared `32 × 32 -> 64-bit` MAC (`1×` chip-wide, `~1,850 GE`)**:
   - Mode 0 uses it for linear interpolation of `(c3, c5, c7)`.
   - Mode 1 uses it for $C_1$ weight scaling, Legendre moment accumulation ($e \cdot L_k$), and Horner evaluation across all `512` LUT bins.
3. **Shared Analog Injection Node (`vbp_sip/n`, `MCAL_1p/n`)**:
   - Both modes reuse the bottom-plate calibration mux behind Stage-1 sampling switches `MB1/MB2` (zero extra capacitive loading on `V_in,p/n`).
4. **Power Management**:
   - During normal run-time operation, the shared solver is clock-gated (`0 mW`).
   - When `nl_cal_en = 0`: both NL run-time paths are bypassed and clock-gated.
   - When `nl_cal_mode = 0`: Mode 1's `512 × 9-bit` LUT SRAM stays in retention/disabled (`0 mW` dynamic).
   - When `nl_cal_mode = 1`: Mode 0's per-stage parallel polynomial pipeline is clock-gated (`0 mW` dynamic).

---

## 2. Detailed TSMC 180nm MS G Area Estimate (16 Channels)

Assumptions for **TSMC 180nm MS G (`1.8 V` standard cells / `3.3 V` thick-oxide analog)**:
- Routed standard-cell density: **`~10–14 µm² / GE`** (typical 180nm 1.8 V place-and-route with ~65–75% utilization).
- Flip-flop area: **`~45–60 µm² / FF`** (scan DFF).
- 180nm 6T SRAM / register-file macro: **`~6–9 µm² / bit`** for small `512 × 9-bit` (`4,608-bit`) blocks incl. periphery/decoder; flip-flop array alternative would be `~0.25 mm²/ch` (far larger — **use SRAM macro or latch-based RF macro!**).
- 180nm MIM capacitor density: **`~1.0–1.5 fF / µm²`**; high-res poly resistor (`rppoly`): **`~1 kΩ / □`**.

### 2.1 Digital Area Estimate (`16` Channels, `1.8 V` Logic)

| Block | Scope | Est. Gates / Storage | Est. Routed Area (`mm²`) | Active Mode |
| :--- | :---: | :---: | :---: | :---: |
| **Existing Linear Baseline (`dig_top` + 16× `cal_unit` + `regfile` + `spi`)** | `16×` Ch + Chip | `~45k–60k GE` *(incl. 18×24×2×16 weight FFs)* | **`~0.60–0.85 mm²`** *(baseline)* | Both |
| **Shared Dual-Mode Solver** (`64b/32b` divider + `32×32` MAC + FSM + arbiter) | `1×` Chip | `~2.8k–3.5k GE` + `~450 FFs` | `~0.05–0.07 mm²` | Shared (cal only) |
| **Mode 0: Shared 16-entry PWL ML LUT** (`16 × 64b` regs + knot search) | `1×` Chip | `~0.9k GE` + `~1,024 FFs` | `~0.07–0.08 mm²` | Mode 0 (cal only) |
| **Mode 0: Per-ch Phase B FSM & `force_cm` control** | `16×` Ch | `~450 GE` + `~40 FFs / ch` | `~0.11–0.14 mm²` | Mode 0 (cal only) |
| **Mode 0: Run-time Per-Stage Poly Pipeline (`nl_cal_stages = 4` [Stg `0..3`])** | `16×` Ch | `~2.4k GE` + `~240 FFs / ch` | `~0.46–0.55 mm²` | Mode 0 (run-time) |
| *(Mode 0: Optional `nl_cal_stages = 8` [Stg `0..7`])* | `16×` Ch | `~4.8k GE` + `~480 FFs / ch` | `~0.92–1.10 mm²` | Mode 0 (if 8 stg) |
| **Mode 1: Digital 18b 2nd-Order $\Sigma\Delta$ Modulator + LFSR Dither** | `1×` Chip | `~0.8k GE` + `~110 FFs` | `~0.015–0.02 mm²` | Mode 1 (cal only) |
| **Mode 1: Legendre Accumulators (`3×64b` `M_k` + `3×32b` `D_k` + `5×32b` `g_k`)** | `1×` Chip | `~1.0k GE` + `~450 FFs` | `~0.03–0.04 mm²` | Mode 1 (cal only) |
| **Mode 1: Per-ch `512 × 9-bit` Delta LUT (`4,608 b/ch` SRAM/RF macro)** | `16×` Ch | `73,728 bits` total + BIST/wrap | `~0.32–0.44 mm²` | Mode 1 (run-time) |
| **Mode 1: Per-ch Run-time Sub-LSB Adder + Round-to-Nearest-Even** | `16×` Ch | `~200 GE / ch` | `~0.03–0.04 mm²` | Mode 1 (run-time) |

#### Digital Area Summary (Incremental Overhead Over Current Linear Baseline)

| Configuration | Incremental Digital Area (`mm²`) | Notes |
| :--- | :---: | :--- |
| **Mode 0 Only** (PWL OTA NL, `nl_cal_stages = 4`) | **`+0.64 – 0.77 mm²`** | `~0.51–0.63 mm²` if `nl_cal_stages = 3` |
| **Mode 1 Only** ($\Sigma\Delta$ DAC + `512 × 9b` SRAM LUT) | **`+0.40 – 0.54 mm²`** | Uses 180nm SRAM/RF macros (avoid FF array for LUT) |
| **Dual-Mode (Mode 0 `4 stg` + Mode 1, Shared Solver)** | **`+1.03 – 1.27 mm²`** | **Saves `~0.05–0.07 mm²` vs. two separate solvers** |
| **Dual-Mode (Mode 0 `8 stg` + Mode 1, Shared Solver)** | **`+1.49 – 1.82 mm²`** | Full 8-stage hardware for Mode 0 |

*(Note: Because Mode 0 corrects stages `0..3` which contribute `~93–97%` of pipeline OTA nonlinearity, implementing `4` hardware stages with `nl_cal_stages` configurable `0..4` — or sharing time-multiplexed polynomial hardware at lower rates — saves `~0.46–0.55 mm²` over `8` full-speed parallel stage engines.)*

---

### 2.2 Analog Area Estimate (`3.3 V` Thick-Oxide Analog, Chip-Wide)

| Analog Block | Scope | Est. Area (`mm²`) | Active Mode |
| :--- | :---: | :---: | :---: |
| **Mode 0: `force_cm` switches on cal stages `0..3` (or `0..7`)** | `16×` Ch | `~0.004–0.008 mm²` | Mode 0 |
| **Mode 0: Standalone Stage-0 Replica Test OTA + `3.3 V` Output Buffer + ESD** | `1×` Chip | `~0.03–0.05 mm²` | Mode 0 (bench) |
| **Mode 1: 1-bit Diff Ref Switch Pair (`1.8 V -> 3.3 V` LS) + `MCAL` Routing** | `1×` Chip + `16×` Ch | `~0.01–0.02 mm²` | Mode 1 |
| **Mode 1: 2nd-Order Passive RC Reconstruction Filter (`f_-3dB ~ 20 kHz`)** | `1×` Chip | `~0.08–0.11 mm²` *(on-chip)* **OR** `< 0.005 mm²` *(off-chip cap)* | Mode 1 |

#### Analog Area Summary (Incremental Overhead Over Current 16-ch ADC Core)

| Configuration | Incremental Analog Area (`mm²`) | Notes |
| :--- | :---: | :--- |
| **Mode 0 Only** (incl. Test OTA & `3.3 V` buffer) | **`+0.034 – 0.058 mm²`** | Plus `4` dedicated test bondpads (`INP/N, OUTP/N, VCMFB`) |
| **Mode 1 Only** (on-chip RC LPF) | **`+0.090 – 0.130 mm²`** | Dominated by MIM caps (`~40–60 pF` total for 2nd-order LPF) |
| **Mode 1 Only** (external SMD cap via 2 pads) | **`+0.012 – 0.025 mm²`** | Recommended if die area is tight |
| **Dual-Mode (on-chip RC LPF + Test OTA)** | **`+0.124 – 0.188 mm²`** | |
| **Dual-Mode (off-chip RC cap + Test OTA)** | **`+0.046 – 0.083 mm²`** | Lowest-area dual-mode silicon option |

---

### 2.3 Run-Time Power & Calibration Time Comparison (`100 MS/s`, `1.8 V` Digital)

| Metric | Mode 0 (PWL OTA, `4 stg`) | Mode 1 ($\Sigma\Delta$ DAC + `512×9b` LUT) | Dual-Mode (`CAL_5[4]` Select) |
| :--- | :---: | :---: | :---: |
| **Run-Time Dynamic Power (16 ch)** | `~24–35 mW` (`1.5–2.2 mW/ch`) | **`~4–8 mW` (`0.25–0.5 mW/ch`)** | Same as **active** mode (other clock-gated) |
| **Calibration Solver Run-Time Power** | `0 mW` (gated) | `0 mW` (gated) | `0 mW` (gated) |
| **Calibration Time (16 ch sequential)** | `~10–30 ms` | `~0.4–1.4 s` *(slow thermally eq. sweep)* | Depends on active mode |
| **Handles CSA / Input S/H Nonlinearity?** | No (OTA MDAC only) | **Yes** (whole-path static INL) | Yes when `nl_cal_mode = 1` |
| **Handles Stage-by-Stage Dynamic Settling?** | Yes (per-stage model) | Partially (1D code LUT) | Yes when `nl_cal_mode = 0` |
| **Silicon Characterization Flexibility** | High (adjustable `VREFD` + Test OTA) | High (independent of $\Sigma\Delta$ DAC offset/gain) | **Maximum** (A/B test both on same die) |

---

## 3. Staged Implementation Plan

### Phase 1 — Shared Solver & Unified Register Map *(Current Baseline + Extension)*
- [x] `NUM_STAGES = 18` (`17` MDAC + Stage-18 2-bit Flash), `NUM_CAL_STAGES = 8`, `STAGE_W = 4`, `VREFP/VREFN/VCMO = 2.55/0.75/1.65 V` (`3.6 V_pp,diff`).
- [x] Configurable `cal_stages` (`0..8`), `nl_cal_stages` (`0..8`), `nl_cal_mode` (`CAL_5[4]`), and `nl_cal_en` (`CAL_5[5]`) decoded in `gigasphere_dig_top.sv` and `regfile.sv`.
- [ ] Implement shared `src/cal/shared_cal_solver.sv` (`64b/32b` sequential shift-subtract divider + `32×32 -> 64b` MAC + round-robin channel arbiter).
- [ ] Extend `regfile.sv` with Mode 0 PWL LUT bank (`13'h1080..13'h10FF`) and Mode 1 $\Sigma\Delta$ config/diagnostic registers (`SD_CFG_STEPS`, `SD_CFG_SETTLE`, `SD_CFG_AVG`, `LUT_DBG_ADDR/DATA`, `STATUS_NL_DONE/SAT`).

### Phase 2 — Mode 1 ($\Sigma\Delta$ DAC Legendre / `512 × 9-bit` Delta LUT)
- [ ] Add `src/cal/sd_dac_modulator.sv` (18-bit 2nd-order digital $\Sigma\Delta$ modulator + LFSR dither).
- [ ] Add `src/cal/legendre_solver.sv` (3 × `64b` accumulators for $L_2, L_3, L_5$ only, endpoint-anchored $g_0 = -g_2$, $g_1 = -(g_3 + g_5)$, Horner LUT fill).
- [ ] Add `src/correction/nl_delta_lut.sv` (`512 × 9-bit` behavioral memory / SRAM macro wrapper + single-cycle sub-LSB adder & round-to-nearest-even).
- [ ] Add SV-RNM passive 2nd-order RC filter model in `testbench/analog_core/sd_rc_filter.sv` and cross-verify `g0..g5` and all `512` LUT words bit-exact against `gigasphere_sim/src/adc.py`.

### Phase 3 — Mode 0 (PWL OTA Nonlinear Calibration)
- [ ] Add `force_cm` support during `calibrate_stage == 1` to `adc_1p5b_stage_cal.sv` and `adc_1p5b_stage_cal_first.sv`.
- [ ] Add Phase B 2-swing measurement (`J_qtr`, `J_zero`) to `cal_engine_fsm.sv` / `cal_engine_datapath.sv`.
- [ ] Add `src/cal/pwl_ml_infer.sv` (16-entry PWL knot search + linear interpolation via shared solver).
- [ ] Add `src/correction/pwl_nl_corr_pipe.sv` (pipelined per-stage odd-polynomial correction gated by `nl_cal_en && !nl_cal_mode`).

### Phase 4 — Integration & Dual-Mode Verification
- [ ] Mux run-time outputs in `cal_unit.sv` cleanly based on `{nl_cal_en, nl_cal_mode}`:
  - `2'b0x`: Bypass (linear `correction_logic` only; both NL paths clock-gated)
  - `2'b10`: Mode 0 (`pwl_nl_corr_pipe` active; Mode 1 LUT gated)
  - `2'b11`: Mode 1 (`nl_delta_lut` active; Mode 0 pipe gated)
- [ ] Add `testbench/unit_tests/gigasphere_dual_nl_tb.sv` testing both modes back-to-back on the **same** distorted 16-ch ADC instance (verifying mode switching, zero cross-mode leakage, and `< 0.3 LSB_14` INL in both modes across `0..20 dB` OTA compression).
- [ ] Run TSMC 180nm MS G synthesis (Design Compiler / Yosys) to replace estimated gate counts and area with real cell/macro numbers.
