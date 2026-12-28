# Analog RNM SystemVerilog Update To-Do & Realism Roadmap

**Scope**: All 11 SystemVerilog real-number models in [`testbench/analog_core/`](../testbench/analog_core/)  
**Target Process**: TSMC 180nm MS G (`VDDA = 3.3 V` thick-oxide analog / `VDDD = 1.8 V` digital, `VREFP = 2.55 V`, `VREFN = 0.75 V`, `VCMO = 1.65 V`, $V_{\text{ref,pp,diff}} = 3.6\text{ V}$, `65–100 MS/s`, `14-bit` nominal, `1 LSB_14 = 219.73 µV`)  
**Simulator Compatibility**: Verilator (`5.054+`, `--timing --assert -sv`) and Questa/ModelSim (`-sv`) — pure IEEE 1800 `real` ports (no `wreal` / `nettype` extensions required).  
**Related Specs**:
- [`docs/SigmaDelta_DAC_Analog_Spec.md`](SigmaDelta_DAC_Analog_Spec.md)
- [`docs/dual_mode_nl_calibration_plan.md`](dual_mode_nl_calibration_plan.md)
- `gigasphere_sim/docs/TSMC180_ADC_Parameters_Needed.md`

---

## 1. Current State Audit (`testbench/analog_core/`)

| Module | What It Models Today | Biggest Realism Gaps |
| :--- | :--- | :--- |
| [`adc.sv`](../testbench/analog_core/adc.sv) | Instantiates Stage 0 + `NUM_CAL_STAGES-1` cal stages + backend + Stage-18 2b flash; simple `#1` `clk1/clk2` | Legacy `vdda2p5_r/vddd2p5_r` names; `vbias1..6` stubbed to `0.2 V`; `adc_bias` & `ibias_50u_sink_r` unused; no clock skew/jitter/non-overlap |
| [`adc_1p5b_stage_cal_first.sv`](../testbench/analog_core/adc_1p5b_stage_cal_first.sv) | Stage 0: `cap_mm`, `voff1/2`, `a`, symmetric `ota_gain_drop_db`, `force_*` hooks, hard clamp `±vrefd` | No `kT/C` or OTA noise; no settling/slew rate; `cap_mm` couples signal & DAC identically; no `V_os,ota`, `HD2`, charge injection, or `adc_disable_gb` effect |
| [`adc_1p5b_stage_cal.sv`](../testbench/analog_core/adc_1p5b_stage_cal.sv) | Stages `1..7`: same static MDAC + symmetric OTA compression model | Same gaps as Stage 0; `ibias_50u_sink_r` & `vdda2p5_r` ignored |
| [`adc_1p5b_stage.sv`](../testbench/analog_core/adc_1p5b_stage.sv) | Stages `8..16`: same static MDAC + `GAIN_NOMINAL = 20000` | Same gaps as above; `vbias1..6` & `pd` unused; unrealistically high default `A_0 = 20000` compared to cal stages |
| [`adc_2b_flash.sv`](../testbench/analog_core/adc_2b_flash.sv) | Stage 17 (`2b` flash): 3 thresholds `-VREFD/2, 0, +VREFD/2` + `voff0..2` | No comparator thermal noise, hysteresis, kickback, or metastability window |
| [`sha.sv`](../testbench/analog_core/sha.sv) | Ideal sampled gain (`1.0` diff / `2.0` SE-to-diff) with optional range check | Legacy `MAX_INPUT = 1.7 V` (clips `3.3 V` / `2.55 V` swing!); no `kT/C` noise, aperture jitter, bandwidth, `HD2/HD3`, slew rate, or hold droop |
| [`input_buffer.sv`](../testbench/analog_core/input_buffer.sv) | Ideal combinational SE-to-diff, diff buffer, and bypass mux | Bias currents (`ili_*`, `ilo_*`), `ctrl`, `vdd`, `gnd` unused; no bandwidth pole, noise, offset, CM error, `HD2/HD3`, or rail clipping |
| [`input_mux.sv`](../testbench/analog_core/input_mux.sv) | Ideal combinational mux with force/test/sync overrides | No switch `R_on`, charge injection, bandwidth droop, or off-channel crosstalk (`-70` to `-90 dB`) |
| [`refgen_cmos.sv`](../testbench/analog_core/refgen_cmos.sv) | Static code-to-voltage DAC (`LSB = 8.82 mV`), BGR select, bias mux | Legacy TSMC 65nm nominal voltages (`1.95/0.45/1.2/0.9 V`); zero tempco, PSRR, noise, output impedance, or switching kickback droop |
| [`refgen_bjt.sv`](../testbench/analog_core/refgen_bjt.sv) | Static BJT refgen (`1.87 V` base + `40 kΩ` trim), bias sinks, monitor mux | Legacy TSMC 65nm voltages (`1.95/0.45/1.2/0.9 V`); `external_bgr ? 1.2 : 1.2` placeholder; no startup/RC settling, tempco, noise, or load droop |
| [`sd_rc_filter.sv`](../testbench/analog_core/sd_rc_filter.sv) | Discrete 1st-order-cascaded (`ALPHA`) differential filter driven by 1-bit `sd_bit_in` | Ignores `sw_refp_p/n`, `sw_refn_p/n`, `sw_rz_cm`, `sw_mcal_en`; no Hi-Z BBM deadtime, `R_on` mismatch, edge skew ISI, thermal noise, Class-AB buffer, or Stage-1 `R_SC` loading |

---

## 2. Prioritized To-Do Roadmap

### P0 — Technology Alignment (TSMC 180nm MS G) & Control Sanity
*Fix legacy 65nm assumptions and silent/dead control pins first.*

- [x] **Update legacy `2.5 V / 1.2 V` defaults to `3.3 V / 1.8 V`** *(completed for `refgen_cmos.sv`, `refgen_bjt.sv`, and `sha.sv` removed — port rename `vdda2p5_r` -> `vdda_r` deferred for backward compatibility)*.
- [x] **Honor functional analog control & supply pins** *(`adc_disable_gb`, `ibias_50u_sink_r` bias collapse, `pd` on backend stages, `V_headroom` clipping, and `refgen_bjt` `external_bgr` completed)*.

### P1 — Noise, Clock Jitter & Reproducible Monte Carlo Infrastructure
*Essential for realistic `SNR`, `ENOB`, calibration averaging (`avg_log2`), and yield analysis.*

- [x] **Create `testbench/analog_core/analog_rnm_pkg.sv`** *(xorshift64 + Box-Muller Gaussian, `K_B`/`Q_E`/`TEMP_K_NOM`, `pvt_corner_e`, `pvt_cfg_t`, and closed-form `apply_ota_nl` completed)*.
- [x] **Add `kT/C` sampling & thermal noise** *(opt-in `ENABLE_NOISE` completed in `adc_1p5b_stage*.sv`, `csa.sv`, and `bessel_s2d.sv`; `1/f` flicker noise remains future work)*.
- [x] **Add comparator noise & metastability** *(opt-in `sigma_cmp_v` in all stages + `v_meta` window in `adc_2b_flash.sv` completed)*.
- [x] **Add aperture clock jitter** *(Stage-0 `dv_dt_r` + `sigma_jitter_s` completed; `sha.sv` removed)*.

### P2 — Dynamic Settling, Slew Rate, Bandwidth & Realistic Nonlinearity
*Captures real pipeline errors that static DC gain sweeps miss.*

- [ ] **Separate MDAC capacitor mismatch terms** (`adc_1p5b_stage*.sv`):
  - Today a single `cap_mm` perturbs signal gain and DAC reference gain equally. Real 1.5-bit flip-around MDACs have independent sampling cap $C_S$ and feedback cap $C_F$ (or dual-cap $C_1, C_2$):
    $$V_{\text{od,ideal}} = \left(1 + \frac{C_S}{C_F}\right) V_{\text{id}} - D \cdot \frac{C_S}{C_F} V_{\text{ref,d}}$$
    Split `cap_mm` into `cap_cs_mm`, `cap_cf_mm`, and `cap_dac_mm` so residual DNL/INL asymmetry matches layout mismatch.
- [ ] **Add asymmetric / even-order OTA & MDAC nonlinearity** (`adc_1p5b_stage*.sv`):
  - Add `ota_hd2_coeff` (asymmetric gain compression for $+V_{\text{od}}$ vs. $-V_{\text{od}}$ due to PMOS/NMOS headroom mismatch), `v_os_ota` (OTA input-referred offset, distinct from comparator offsets `voff1/2`), and `v_cm_err` (CMFB drift).
  - Add `q_inj_const` + signal-dependent `q_inj_lin` (sampling switch charge injection & clock feedthrough pedestal).
  - Replace hardcoded `4`-iteration fixed-point loop in `solve_ota_vod` with a smooth hyperbolic/polynomial `a_eff(v_est)` model matching extracted Spectre curves (`VDDA = 3.3 V`).
- [ ] **Add finite GBW settling & slew-rate limiting** (`adc_1p5b_stage*.sv`):
  - Track previous residue `vod_prev` and compute step $\Delta V = V_{\text{od,target}} - V_{\text{od,prev}}$ over the available hold phase $t_{\text{hold}} = \frac{1}{2 f_s} - t_{\text{nonov}}$ (`~4.0–4.5 ns` at `100 MS/s`, `~6.7–7.2 ns` at `65 MS/s`).
  - Apply classic slew-then-linear settling:
    - If $|\Delta V| / \tau > SR$: slew linearly for $t_{\text{slew}} = \frac{|\Delta V| - SR \cdot \tau}{SR}$, then settle exponentially for $t_{\text{hold}} - t_{\text{slew}}$.
    - Else: $V_{\text{od}} = V_{\text{od,prev}} + \Delta V \cdot \left(1 - e^{-t_{\text{hold}}/\tau}\right)$.
  - **Why this matters**: Incomplete settling creates *code-dependent, history-dependent* distortion (memory effect) that static calibration cannot easily hide, and exposes `65 MS/s` vs. `100 MS/s` tradeoffs immediately.
- [ ] **Add `adc_1p5b_stage_cal*.sv` calibration DAC realism**:
  - Today `calibrate_stage == 1` injects exact `vth1`/`vth2` (`vid_next = caldac_ctrl ? vth2 : vth1`). Add `caldac_err_v` (offset/mismatch in the calibration injection node) and `force_cm_err_v` (residual offset when `force_cm == 1` in Mode 0).
- [ ] **Upgrade `sha.sv` and `input_buffer.sv` dynamics**:
  - Single-pole input tracking bandwidth ($\tau_{\text{bw}} = 1/(2\pi f_{-3\text{dB}})$), slew-rate limit, hold-mode droop (`I_leak / C_H`), and input-referred `HD2` / `HD3` coefficients matching the Bessel-to-ADC interface.
  - Add `v_os_buf` and `cmrr_db` (common-mode to differential conversion error).
- [ ] **Upgrade `input_mux.sv` analog switch effects**:
  - Finite switch `R_on` (creating RC settling pole with `sha` sampling cap), voltage-dependent `R_on(V)` distortion, and off-channel isolation / crosstalk (`-70` to `-90 dB` coupling from adjacent channels).
- [ ] **Add non-overlapping clock skew & duty-cycle error in `adc.sv`**:
  - Replace `assign #1 clk1 = clk_adc; assign #1 clk2 = ~clk_adc;` with parameterized `T_NONOV_NS` (non-overlap deadtime), `T_DUTY_ERR_PS`, and stage-to-stage `clk_skew_ps`.

### P3 — Realistic Sigma-Delta Calibration DAC Analog Chain
*Aligns RNM simulation with [`docs/SigmaDelta_DAC_Analog_Spec.md`](SigmaDelta_DAC_Analog_Spec.md) and the new `sd_dac_driver` switch outputs.*

- [ ] **Create `testbench/analog_core/sd_dac_analog_chain.sv`** (keeping `sd_rc_filter.sv` for fast legacy tests):
  - Consume all 6 digital driver outputs from `gigasphere_dig_top` / `sd_dac_top`: `sd_sw_refp_p`, `sd_sw_refn_p`, `sd_sw_refp_n`, `sd_sw_refn_n`, `sd_sw_rz_cm`, `sd_sw_mcal_en`.
  - **Hi-Z BBM deadtime**: Hold filter state `s1` during deadtime (all 4 ref switches off, `sw_rz_cm == 0`) instead of clamping toward `0 V`.
  - **Switch bridge non-idealities**: Configurable `R_on_p`, `R_on_n` (`100–200 Ω`, `±5%` mismatch), leakage current, and **level-shifter rise/fall skew (`Δt_skew ≈ 0–50 ps`)** to quantify NRZ ISI vs. RZ (`rz_en = 1`) immunity directly in simulation.
  - **Physical 2nd-order passive RC LPF**: Compute discrete coefficients directly from `(R1, R2, C1, C2, f_s)` for both **Option A** (on-chip `200 kΩ / 20 pF`) and **Option B** (external `100 kΩ / 1 nF`), including capacitor voltage coefficient (for comparing C0G vs. X7R) and `kT/C` thermal noise.
  - **`3.3 V` Class-AB calibration buffer model**: Finite DC open-loop gain `A_0` (`90–100 dB`), `HD2/HD3` distortion over `0.75–2.55 V`, input gate leakage (`< 100 pA`), GBW / slew rate, `kT/C` + broadband noise, reservoir cap (`5–10 pF`), and `0 mW` power-down when `sd_sw_mcal_en == 0`.
  - **Stage-1 switched-cap loading (`R_SC = 1/(f_s · C_S1)`)**: Model charge kickback onto the buffer output (and prove failure when bypassing the buffer directly from the `200 kΩ` RC filter).

### P4 — Reference Dynamics, PVT Corners & SPICE Correlation
*Connects RNM models to silicon reality before tapeout.*

- [ ] **Dynamic reference loading & kickback** (`refgen_cmos.sv`, `refgen_bjt.sv`):
  - Model reference buffer output impedance `R_out_ref(f)` + decoupling cap `C_dec_ref` (`VREFP`, `VREFN`, `VCMO`) with signal-dependent charge drawn by Stages `0..3` at `65–100 MS/s` (this is a leading source of real-world pipeline `HD3` and sparkle codes!).
  - Add finite PSRR (`PSRR(f)` droop from `vdda_r` ripple), bandgap temperature coefficient (`ppm/°C`), startup RC settling time constant, and reference buffer thermal noise.
  - Model dedicated Kelvin `VREFP_SD / VREFN_SD` tap isolation vs. shared reference coupling into Stage 1.
- [ ] **Add dynamic performance & Monte Carlo regression testbenches**:
  - **FFT dynamic TB** (`adc_dynamic_fft_tb.sv`): coherent sinewave sweep at `65 MS/s` and `100 MS/s` (`f_in = 1, 10, 30, 45 MHz`), reporting `SNR`, `SNDR`, `SFDR`, `HD2`, `HD3`, `ENOB` across **No Cal / Linear / PWL / Legendre / Both**.
  - **Calibration Yield Monte Carlo TB**: 100–200 randomized PVT + mismatch seeds verifying residual `Peak |INL| < 0.5 LSB_14` and `ENOB` distribution with `ENABLE_NOISE = 1` and `ENABLE_DYNAMICS = 1`.
- [ ] **Spectre-to-RNM parameter extraction workflow**:
  - Populate all TBD parameters from TSMC 180nm MS G post-layout Spectre simulations into a single parameter table (syncing with `gigasphere_sim/docs/TSMC180_ADC_Parameters_Needed.md`):
    - Per-stage `C_S`, `C_F`, `σ(cap_mm)`, `σ(voff1/2)`, `A_0`, `A(V_od)` curve, `GBW`, `SR`, `V_headroom`.
    - Reference buffer `R_out_ref`, `C_dec_ref`, noise density, PSRR.
    - Front-end `sha` / `input_buffer` bandwidth, `HD2/HD3`, `kT/C` noise, and aperture jitter.
    - ΣΔ DAC level-shifter skew, switch `R_on`, and Class-AB buffer `A_0` / `INL` / `GBW`.

---

## 3. Implementation Guidelines (Keep Existing Regressions Clean)

1. **Opt-in realism switches**: Default every new stochastic or dynamic parameter to **off** (`parameter bit ENABLE_NOISE = 1'b0`, `parameter bit ENABLE_DYNAMICS = 1'b0`, `HD2 = 0.0`, `T_SKEW_PS = 0.0`) so all 21 existing deterministic unit/integration tests remain bit-exact and fast.
2. **Runtime-tunable fields**: Keep new non-idealities (`cap_cs_mm`, `v_os_ota`, `sr_v_per_us`, `gbw_hz`, `ota_hd2_coeff`, `sigma_cmp_v`) as module-level `real` variables initialized from parameters so testbenches can sweep them hierarchically across Monte Carlo trials without recompiling.
3. **Verilator + Questa portability**:
   - Stick to standard IEEE 1800 `real` ports (avoid `wreal` / `nettype` / vendor-specific SV-RNM extensions).
   - Avoid `%+f`, `$abs` (use a small `rabs()` helper), and implicit static variables with initializers inside `initial` blocks.
   - Keep `timeunit 1ns; timeprecision 10ps;` and `ifndef SYNTHESIS` guards consistent across `testbench/analog_core/`.
4. **Watch simulation speed**: Run heavy dynamic FFT and 100-trial Monte Carlo sweeps under Verilator (`--binary -j`) with `ENABLE_NOISE`/`ENABLE_DYNAMICS` enabled only in those dedicated testbenches.

---

## 4. Most Efficient Way to Add OTA Nonlinearity to the 1.5-Bit Stages

Use a **single-pass closed-form polynomial perturbation** around the linear closed-loop gain (`analog_rnm_pkg::apply_ota_nl`) instead of iterating a fixed-point loop 4× per stage per clock (`68` iterations/clock across 17 stages):

$$v_{\text{lin}} = \frac{v_{\text{od,ideal}}}{1 + G / A_0}, \qquad x = \frac{v_{\text{lin}}}{V_{\text{ref,d}}}$$
$$v_{\text{od}} = v_{\text{lin}} - V_{\text{ref,d}} \cdot \frac{G / A_0}{1 + G / A_0} \cdot \left(\alpha_2 x^2 + \alpha_3 x^3 + \alpha_5 x^5\right)$$

- **Why**: ~4× faster (zero loops, zero `10**x` calls per sample), directly accepts Spectre-extracted even (`ota_alpha2` / `HD2`), odd (`ota_alpha3` / `HD3`), and 5th-order (`ota_alpha5` / `HD5`) coefficients, and is shared across all 3 MDAC stage models, `csa.sv`, and `bessel_s2d.sv`.
- **Legacy compatibility**: `ota_gain_drop_db` is preserved via `solve_ota_quad_drop` whenever `ota_alpha2/3/5 == 0`, keeping existing implicit-equation unit tests (`adc_1p5b_stage_cal_tb`) bit-exact.
