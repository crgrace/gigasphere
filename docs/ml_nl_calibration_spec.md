# GigaSphere ML-Assisted Bootstrapped Nonlinear OTA Calibration Specification

**Target Process:** TSMC 180nm G RF (`1.8 V` Core / `3.3 V` Thick-Oxide I/O)  
**Target ADC Architecture:** 16 Channels, 18-Stage 1.5-bit/Stage Pipeline (`NOMINAL_STAGE_GAIN = 1.9`, 14-bit Nominal, up to `100 MS/s`)  
**Scope:** Algorithm, Off-Chip ML Training Pipeline, Digital & Analog Hardware Requirements, On-Silicon Test OTA & Buffers, SPI Register/Diagnostic Map, and Fallback Modes

---

## 1. Executive Summary & Design Strategy

This specification defines an **experimental, zero-risk on-chip nonlinear calibration architecture** for GigaSphere. It builds on the existing refactored 18-stage digital calibration engine (`src/cal/`), parallel correction pipeline (`src/correction/`), core-writeable register file (`src/config/regfile.sv`), and Mode 0 SPI controller (`src/interface/spi_peripheral.sv`).

### Silicon Experiment Strategy (180nm @ 100 MS/s)
1. **Low-Risk Analog Target:** Design the front-end MDAC OTAs for **$A_0 \approx 60\text{ dB}$ ($1000\text{ V/V}$)** in TSMC 180nm G RF using a power-efficient single-stage topology without gain boosters or two-stage compensation.
2. **Adjustable Compression Knob (`VREFD` + `adc_bias`):** Adjust `VREFP` and `VREFN` symmetrically around `VCMO` (via internal reference DACs or `external_reference = 1`) to deliberately drive OTA output cascodes deeper into triode (`2 dB` $\to$ `6 dB` $\to$ `10 dB` $\to$ `14 dB` $\to$ `20 dB` gain compression) and verify INL, SFDR, SNDR, and FoM improvements on the **same silicon die** with nonlinear calibration toggled off vs. on.
3. **Grace-Hurst-Lewis Bootstrapping + ML Regularization:** Retain the proven alternating **A/B bootstrapping loop**, but replace ill-conditioned multi-swing deterministic nonlinear solving with a **16-entry SPI-programmable Piecewise-Linear (PWL) ML lookup table** trained off-chip on SPICE corners (and re-trainable post-silicon from an on-chip Test OTA).

### System Architecture Overview

```mermaid
flowchart LR
    subgraph AN["Analog Channel (x16) and Test Structure"]
        STG["Stages 0..3 (A0 ~ 60dB, force_cm hook)"]
        BE["Stages 4..17 (18 stages total, radix 1.9)"]
        TOTA["On-Silicon Test OTA + 3.3V Test Buffers"]
        STG --> BE
    end

    subgraph DIG_CH["Per-Channel Digital Core (x16)"]
        CL["correction_logic (10ns pipe + 8b parallel NL)"]
        CE["cal_engine (A/B Bootstrap FSM + 2-swing rho_s)"]
        DC["data_capture (synced_msb/lsb/adc_cal)"]
        CL --> DC
        CE <--> CL
    end

    subgraph SHARED["Shared Chip Control and ML Inference"]
        ML["Shared ML Engine (16-entry PWL LUT + Divider + Interp)"]
        RF["regfile (Config, Weights, LUT, NL Diags)"]
        SPI["spi_peripheral (Mode 0, posi/piso, 13b addr)"]
        SPI <--> RF
        ML <--> RF
    end

    BE -->|"msb, lsb"| DC
    CE -->|"force_cm, caldac, stage"| STG
    CE <-->|"rho_s, c3/c5/c7"| ML
```

---

## 2. Calibration Algorithm & Mathematical Formulation

### 2.1 Stage Residue Model with OTA Gain Compression

In [adc_1p5b_stage_cal_first.sv](file:///home/lxusers/c/crgrace/verilog/gigasphere/testbench/analog_core/adc_1p5b_stage_cal_first.sv), Stage $s$ forms an ideal closed-loop MDAC residue:

$$v_{\text{od,ideal}} = (G_s + \delta G_s)\,v_{\text{in}} + \frac{G_s + \delta G_s}{2} V_{\text{refd}} (1 - d_s), \qquad d_s \in \{0, 1, 2\}$$

where $G_s = 1.9$, $\delta G_s = \text{cap\_mm}_s$, and $V_{\text{refd}} = V_{\text{refp}} - V_{\text{refn}}$. Under finite, swing-dependent OTA open-loop gain $A(v_{\text{od}})$, the settled residue satisfies the implicit equation:

$$v_{\text{od,ideal}} = v_{\text{od}} \left[ 1 + \frac{G_s}{A(v_{\text{od}})} \right], \qquad A_{\text{quad}}(v_{\text{od}}) = A_0 \left[ 1 - \alpha \left(\frac{v_{\text{od}}}{V_{\text{refd}}}\right)^2 \right]$$

where $\alpha = 1 - 10^{-\text{drop\_dB}/20}$ for quadratic compression. Defining normalized backend output $y_s = v_{\text{od},s}/V_{\text{refd}} \in [-1, +1]$, the ideal linearized residue normalized to the small-signal gain slope $(1 + G_s/A_0)$ is an **odd polynomial** in $y_s$:

$$\hat{y}_{\text{lin},s} = y_s + c_{3,s} y_s^3 + c_{5,s} y_s^5 + c_{7,s} y_s^7$$

Because the stage error scales down exponentially as $G_s^{-s} = 1.9^{-s}$ (Stages `0..3` contribute `~93%` of total OTA distortion), correcting **Stages `0..3`** (or `0..2`) captures virtually all pipeline OTA nonlinearity.

---

### 2.2 Why 2 Swings Make OTA Compression Unambiguously Observable

1. **Single-swing failure:** Existing `PH_W0` and `PH_W2` inject $v_{\text{in}} = v_{\text{th1}}, v_{\text{th2}} \approx \pm V_{\text{refd}}/4$. For both forced-decision pairs (`01` vs. `00` and `01` vs. `10`), all output residues have identical magnitude $|v_{\text{od}}| \approx 0.475 V_{\text{refd}}$. Therefore, linear finite gain ($A_0$), capacitor mismatch ($\delta G_s$), and OTA compression ($\alpha$) all look identical — a pure scale factor on `(w0[s], w2[s])`.
2. **Symmetric 2-swing `force_cm` observable ($\rho_s$):** Comparing the backend-measured DAC jump at two distinct swing magnitudes isolates the odd-order compression:
   - **Quarter-scale jump ($v_{\text{in}} = v_{\text{th1}}, v_{\text{th2}} \approx \pm V_{\text{refd}}/4$, already measured in Phase A):**
     $$J_{\text{qtr},s} = \frac{1}{2}\Big[\big(B_{\text{corr}}(v_{\text{th1}}, 00) - B_{\text{corr}}(v_{\text{th1}}, 01)\big) + \big(B_{\text{corr}}(v_{\text{th2}}, 01) - B_{\text{corr}}(v_{\text{th2}}, 10)\big)\Big]$$
     All forced residues sit near $|y| \approx 0.475$, experiencing *low* gain compression.
   - **Zero-input full-swing jump ($v_{\text{in}} = 0$ via `force_cm = 1`):**
     $$J_{\text{zero},s} = \frac{1}{2}\Big[\big(B_{\text{corr}}(0, 01) - B_{\text{corr}}(0, 10)\big) + \big(B_{\text{corr}}(0, 00) - B_{\text{corr}}(0, 01)\big)\Big]$$
     Here `force 01` places the OTA near $y \approx 0$, while `force 00` and `force 10` drive it to $y \approx \pm 0.95$ — **staying strictly inside $\pm V_{\text{refd}}$ without clipping thanks to `NOMINAL_STAGE_GAIN = 1.9`**. Averaging `(01 - 10)` and `(00 - 01)` cancels comparator/OTA DC offset and cancels `(w0, w2)` asymmetry.
   - **Normalized ruler drop ratio:**
     $$\Delta\rho_s = \frac{J_{\text{qtr},s} - J_{\text{zero},s}}{J_{\text{qtr},s}}$$
     Linear gain $A_0$, capacitor mismatch $\delta G_s$, and first-order offset **cancel identically** in $\Delta\rho_s$, leaving a direct scalar measurement of OTA gain drop. *(Note: if `cap_mm` exceeds $+10\%$ at `v_in = 0`, `|vod|` can reach $\ge 1.0 V_{\text{refd}}$; optional `v_in = ±Vrefd/8` avoids clipping up to $+30\%$ mismatch at the expense of a slightly smaller signal-to-drop ratio.)*

---

### 2.3 Per-Stage Grace-Hurst-Lewis A/B Bootstrapping Loop

Evaluating `M1_NoBoot` in simulation confirmed that **applying nonlinear coefficients without re-calibrating linear weights `(w0, w2)` causes catastrophic INL degradation** (`2.18 LSB` at `A0=1000, 6 dB` vs. `0.85 LSB` uncalibrated; `22.51 LSB` at `500, 20 dB`). Because Phase A linear calibration at `±Vrefd/4` absorbs the cubic compression term at $y \approx 0.475$, adding $(c_3, c_5, c_7)$ without re-running Phase A creates a large threshold jump at $\pm V_{\text{refd}}/4$.

Alternating **Phase A** and **Phase B** resolves this coupling completely in **4–5 passes per stage**:

```text
Back-to-front calibration:
1. Stages s = (cal_stages - 1) down to NL_STAGES (e.g. 6 -> 4):
     Standard linear calibration (Phase A only) -> w0[s], w2[s].

2. Stages s = (NL_STAGES - 1) down to 0 (e.g. 3 -> 0):
     Initialize rho[s] = 0, (c3[s], c5[s], c7[s]) = (0, 0, 0)
     Repeat for p = 0 .. (nl_iters - 1):   [typical nl_iters = 5]
       a) PHASE A (Linear weights with current NL active):
            Measure and update w0[s], w2[s] using backend sum B_corr(s..17)
            (reusing Direct Avg or LMS engine).
            Also compute local scale_{s+1} = w2[s+1] - w0[s+1].
       b) PHASE B (2-swing NL ruler discrepancy & ML LUT update):
            Measure J_qtr,s (at caldac=0/1) and J_zero,s (at force_cm=1).
            Compute normalized discrepancy: d_rho = (J_qtr,s - J_zero,s) / J_qtr,s
            Update state: rho[s] = clamp(rho[s] + mu_nl * d_rho, 0, RHO_MAX)
            Query shared 16-entry PWL ML LUT: (c3[s], c5[s], c7[s]) = PWL_LUT(rho[s])
     c) Final PHASE A alignment pass for stage s so w0[s], w2[s] match final (c3,c5,c7).

3. Gain (PH_GAIN) and Offset (PH_OFFSET) calibration with Stage 0 linearized.
```

```mermaid
stateDiagram-v2
    [*] --> LIN_BACKEND: "cal_stages-1 down to NL_STAGES"
    LIN_BACKEND --> INIT_STG_NL: "Enter Stage s in 3..0"
    INIT_STG_NL --> PHASE_A: "p = 0, rho_s = 0"
    PHASE_A --> PHASE_B: "w0[s], w2[s] updated with c3/c5/c7"
    PHASE_B --> LUT_UPD: "Measure J_qtr, J_zero via force_cm"
    LUT_UPD --> PHASE_A: "p < nl_iters - 1"
    LUT_UPD --> FINAL_A: "p == nl_iters - 1"
    FINAL_A --> INIT_STG_NL: "Next stage s - 1"
    FINAL_A --> GAIN_OFFSET: "s == 0 complete"
    GAIN_OFFSET --> [*]: "DONE"
```

#### Key Algorithm Parameters & Cycle Budget at `100 MS/s`
- **Damping factor ($\mu_{\text{NL}}$):** Default `0.875` (`7/8`, implemented via `d_rho - (d_rho >>> 3)` with zero multiplier), programmable via SPI `CAL_6[3:0]` (`0.5` to `1.0`).
- **Two Topology Modes (`nl_shared_mode`):**
  - *Per-Stage (`nl_shared_mode = 0`, recommended):* Calibrates Stages `3, 2, 1, 0` independently. Essential if backend stages are power-scaled or suffer random `±25%` OTA mismatch.
  - *Shared Stage-0 (`nl_shared_mode = 1`):* Measures $\rho_0$ only on Stage 0 and copies `(c3, c5, c7)` across Stages `0..3` while re-calibrating `w0/w2` back-to-front in Phase A (`5–6` outer passes).
- **Calibration Duration at `100 MS/s` (`10 ns` cycle):**
  - With `meas_cycles = 4` (`16` averages per forced measurement), `latency = 32` cycles:
  - One Phase A + Phase B pass on one stage (`8` forced averages) takes `~400` cycles (`4 µs`).
  - `5` passes × `4` NL stages + `3` linear stages + gain/offset takes **`~12,000` cycles $\approx 120\,\mu\text{s}$** per channel — negligible foreground startup overhead.

---

### 2.4 Comparison vs. Grace, Hurst & Lewis (JSSC 2005)

| Aspect | Grace, Hurst & Lewis (JSSC 2005) | GigaSphere ML-Bootstrapped NL Cal |
| :--- | :--- | :--- |
| **Core Loop** | Alternating **A/B LMS bootstrapping** (bit weights $A$ vs. NL parameter $B$) | Same **A/B bootstrapping** loop (`Phase A` `w0/w2` vs. `Phase B` $\rho_s$) |
| **Target Compression** | Gentle (`0.25 µm`, `2.5 V`, 12-bit); well-modeled by single `c3 * y^3` | Severe (`180nm`/`65nm`, high swing, 14-bit, `6–20 dB` drop); requires `(c3, c5, c7)` |
| **Parameter Estimation** | Deterministic on-chip inversion (`1` parameter per NL measurement) | **ML-regularized manifold LUT**: maps `1` clean 2-swing drop $\rho_s$ to `(c3, c5, c7)` |
| **Why Needed** | Single cubic fails above `~6–10 dB` drop (`3.56 LSB` at `20 dB`) | 3-swing deterministic solver blows up on backend noise (`0.99 LSB` at `0 dB`, `19.96 LSB` under mismatch); ML LUT stays rock solid |

---

## 3. Role of Machine Learning & Off-Chip Training Pipeline

### 3.1 Why ML Is Essential Here
Attempting to measure $y^3$ and $y^5$ independently on-chip (`M3b_3Sw`) fails because $\{y^3, y^5, y^7\}$ are **strongly collinear** on $[-0.95, +0.95]$. Small quantization or thermal errors in two nearby swings get multiplied by a `~30×` inverse Jacobian condition number.

ML solves this by recognizing that real CMOS OTA gain compression across PVT does not occupy arbitrary 3D $(c_3, c_5, c_7)$ space — it lies near a **smooth 1D physics manifold parameterized by compression severity**. An off-chip ML regressor learns the exact joint mapping $\rho \mapsto (c_3, c_5, c_7)$ over all SPICE corners so on-chip calibration only has to track a **single scalar $\rho_s$** (never inverting an ill-conditioned matrix on silicon).

### 3.2 Off-Chip Training Data Generation (SPICE & Post-Silicon)

#### A. Pre-Tapeout SPICE Training Suite (TSMC 180nm G RF)
Run parametric Spectre/HSPICE sweeps of the actual extracted **Stage-0 MDAC cell** (OTA + switches + sampling/feedback caps):
1. **Corner Grid (~150–300 corners):**
   - Process: `TT`, `FF`, `SS`, `SF`, `FS`, plus Monte Carlo local mismatch samples (`±3σ`).
   - Supply & Temp: `VDD ∈ {1.62, 1.80, 1.98} V`, `T ∈ {-40, +25, +85, +125} °C`.
   - Design Knobs: `VREFD` across full planned bench range (`1.0 V` nominal up to `1.5–1.6 V` elevated swing) and `adc_bias` settings (`3'd0..3'd7`).
2. **Two Complementary Stimulus Types per Corner:**
   - **Quasi-static DC MDAC sweep:** Sweep `vid_in` across `45` points in `[-0.90*VREFD/G, +0.90*VREFD/G]` and record settled `vod_dc`.
   - **Transient `100 MS/s` (`5 ns` hold phase) MDAC sweep (critical for high speed):** Clock the switched-cap MDAC at `100 MHz`, sample `vod(t = 5 ns)` at the end of $\phi_2$ across the same 45 input levels so dynamic **slewing + incomplete settling nonlinearity** is automatically absorbed into the effective inverse curve.
3. **2-Swing Virtual Calibration Point Extraction:** For each corner, simulate the exact 2 calibration phases in transient SPICE (`force_cal` `01/00` at `±VREFD/4` vs. `force_cm=1` at `0 V`) to compute the corner's true observable drop ratio $\rho_{\text{SPICE}}$.

#### B. Optimal Coefficient Fitting & PWL Distillation
For each corner $m$:
1. Normalize settled output $y_k = v_{\text{od},k}/V_{\text{refd}}$ and ideal linearized target $y_{\text{ideal},k} = G_{\text{small-sig}} v_{\text{in},k}/V_{\text{refd}}$ (`error_k = y_ideal_k - y_k`).
2. Solve **Non-Negative Least Squares (NNLS)** (`c3 >= 0, c5 >= 0, c7 >= 0`) minimizing $\sum_k \big(c_3 y_k^3 + c_5 y_k^5 + c_7 y_k^7 - \text{error}_k\big)^2$ over $y_k \in [-0.90, +0.90]$.
3. Fit a **16-knot PWL lookup table** (`knots[0..15]`, quadratic spacing $\rho_i = \rho_{\max}(i/15)^{1.6}$ with knot `0` pinned to `(0, 0, 0)`): each knot `i = 1..15` computes a Gaussian-kernel weighted regression over $(\rho_{\text{SPICE}}, c_3, c_5, c_7)$ corners.
4. Quantize `knots` and `(c3, c5, c7)` to **12-bit unsigned fixed-point** (`Q0.16` or scaled `[0, 0.064)`) and embed as `regfile.sv` reset defaults (`64` 12-bit words = `96`–`128` bytes SPI-accessible).
5. **Post-Silicon Retraining:** After tapeout, measure real silicon OTA curves from the on-chip Test OTA (Section 5) and ADC raw decisions (`ADC_1[7:6]`), re-run steps 2–4 in Python in < 1 second, and overwrite the 16-entry LUT over SPI.

### 3.3 Quantitative Verification Summary ([ota_nl_pwl_ml_exp.py](file:///home/lxusers/c/crgrace/.gemini/antigravity/brain/a0690c48-d388-4207-90b8-8cafab37434d/scratch/ota_nl_pwl_ml_exp.py))

| Metric / Sweep Condition | `M0_Lin` (Baseline) | `M4b_PWL_PerStg` `(c3, c5)` | `M4c_HW_Par8b` (12b LUT + 8b Parallel) | `M4d_PWL3_PerStg` `(c3, c5, c7)` |
| :--- | :---: | :---: | :---: | :---: |
| **`< 0.5 LSB` max drop (`5/5`, $A_0=500/750/1000/1500/2000$)** | `0 / 0 / 2 / 4 / 4 dB` | `6 / 10 / 10 / 10 / 10 dB` | `6 / 10 / 10 / 10 / 10 dB` | **`4 / 14 / 14 / 14 / 14 dB`** |
| **`< 1.0 LSB` max drop (`5/5`, $A_0=500/750/1000/1500/2000$)** | `2 / 4 / 6 / 10 / 14 dB` | `10 / 10 / 14 / 14 / 14 dB` | `10 / 14 / 14 / 14 / 14 dB` | **`20 / 20 / 14 / 20 / 20 dB`** |
| **INL @ `A0=1000, Drop=14 dB` (Mean / Worst LSB)** | 1.54 / 1.71 | 0.62 / 0.89 | 0.64 / 0.93 | **0.27 / 0.41** |
| **INL @ `A0=750, Drop=20 dB` (Mean / Worst LSB)** | 2.44 / 2.75 | 1.38 / 1.81 | 1.45 / 1.81 | **0.63 / 0.94** |
| **Stress: Random `±25% A0, ±3 dB` @ `(1000, 14 dB)`** | 1.43 / 1.95 | 0.58 / 1.11 | 0.57 / 1.21 | **0.28 / 0.49** |
| **Stress: `0.5×` Backend Scaled (`A0_0=1000, 1..=500, 14 dB`)** | 1.46 / 1.62 | 0.75 / 0.86 | 0.74 / 0.95 | **0.49 / 0.56** |
| **OOD Shape (`quartic` $1-\alpha y^4$ @ `A0=1000, 10 dB`)** | 0.63 / 0.70 | 0.63 / 0.77 | — | **0.51 / 0.65** |

---

## 4. Hardware Implementation Architecture (TSMC 180nm G RF @ 100 MS/s)

### 4.1 Timing Adjustment for Existing `correction_logic.sv` at `100 MS/s`
In current [correction_logic.sv](file:///home/lxusers/c/crgrace/verilog/gigasphere/src/correction/correction_logic.sv#L51), even/odd `correction_cell`s alternate on `clk2` and `clk1` (half-cycle = `5 ns` at `100 MS/s`). While trivial in 65nm, a 24-bit carry-propagate add in a `5 ns` half-cycle is tight in TSMC 180nm worst-case slow corner (`1.62 V, 125 °C`). For `100 MS/s` 180nm synthesis:
- Retime all stage decisions onto a single `clk` domain right out of `decision_sync` and clock the `correction_cell` pipeline on `posedge clk` (**full `10 ns` per stage**, or pair 2 stages per `10 ns` cycle to cut FF count).

### 4.2 Pipelined Parallel Nonlinear Correction Block (Per Channel, Sample Rate)
Because nonlinear terms are $< 0.1\%$ of full scale, `M4c_HW_Par8b` proved that computing $\Delta_0 \dots \Delta_3$ **in parallel from the linear partial sums** matches recursive evaluation within `~0.02 LSB`:

1. **Stage-Weight Tap Delay Line:** Delay `w(0, d_0) .. w(3, d_3)` (already known from `msb/lsb`) using a small 2-bit shift register per stage (`~80 FFs/ch`) to align with `sum_in[18]`.
2. **3-Stage `100 MHz` Pipeline at Output of `correction_logic`:**
   - **Pipe 1 (`< 4 ns` in 180nm SS):** Compute partial backend sums `B_0 = S_tot - w_0`, ..., `B_3 = B_2 - w_3`, normalize `B_s` by `scale_{s+1} = w2[s+1] - w0[s+1]` using a precomputed `8`-bit reciprocal `inv_scale_{s+1}` stored at calibration time (`B_s[top 10] * inv_scale`), and extract **signed 8-bit `y_s`** (`sign + 7-bit magnitude`).
   - **Pipe 2 (`< 5 ns` in 180nm SS):** Look up `(|y|^3, |y|^5, |y|^7)` in a **64-entry × 24-bit combinational ROM** (7-bit signed magnitude mapped to 64 unsigned addresses) and multiply by `c3[s], c5[s], c7[s]` using tiny **`8×10`-bit** multipliers + apply `sign(y_s)` + scale back by `scale_{s+1}` top bits.
   - **Pipe 3 (`< 3 ns` in 180nm SS):** Sum `S_tot + (nl_corr_en ? (Δ0 + Δ1 + Δ2 + Δ3) : 0)` and feed `overflow_monitor`.

*Why ROM + Multiplier beats Per-Stage Latch LUTs in 180nm:* Storing per-stage pre-computed 32×10-bit correction tables in latches would require `1,280 latches/ch` **plus four 32:1 10-bit read muxes** (`~2.5k–3k GE/ch`), clock-gating cells, and non-standard latch STA/scan logic. Storing only the coefficients (`3 × 12 bits × 4 stages = 144 FFs/ch`) + combinational ROM + small `8×10` multipliers uses **fewer total gates, less area, cleaner `100 MHz` pipelining, and 100% standard scan DFT**.

### 4.3 Shared Calibration-Time ML Inference Engine (`1×` Chip-Wide)
- Round-robin arbiter services `cal_unit[0..15]` Phase B requests one channel at a time (takes `< 20` cycles per request; zero contention across 16 channels).
- Contains:
  - 16-cycle serial integer divider: computes `d_rho = (J_qtr - J_zero) / J_qtr` in `16`-bit fixed point (`~180 GE`).
  - PWL Knot Search + Linear Interpolator: scans `rho_knot[0..15]`, computes fraction `t = (rho - knot[i]) / (knot[i+1] - knot[i])`, and interpolates `c3, c5, c7` (`~650 GE`).
  - Writes calibrated `(c3[s], c5[s], c7[s], rho[s])` into `regfile` in a single cycle.

### 4.4 Estimated TSMC 180nm G RF Resource Budget (`16` Channels @ `100 MS/s`, `1.8 V`)

*(Engineering estimates assuming ~10–14 µm²/GE routed standard-cell density in TSMC 180nm; replace with actual Design Compiler synthesis metrics during implementation.)*

| Block | Scope | Est. Logic + FFs | Est. Routed Area | Est. Power (`100 MHz, 1.8 V`) |
| :--- | :---: | :---: | :---: | :---: |
| Shared ML PWL LUT (16×64b reg + divider + interp) | `1×` Chip | `~900 GE + ~1,024 FFs` | `~0.08 mm²` | `< 0.2 mW` (cal only) |
| Per-channel `cal_engine` Phase B FSM & accumulator reuse | `16×` Ch | `~450 GE + ~40 FFs / ch` | `~0.14 mm²` total | `< 0.1 mW` (cal only) |
| Sample-rate 3-pipe parallel NL addon (Stages `0..3`) | `16×` Ch | `~2.4k GE + ~240 FFs / ch` | `~0.55 mm²` total | `~1.5–2.2 mW / ch` |
| **Sample-rate 3-pipe NL addon (Stages `0..2` option)** | **`16×` Ch** | **`~1.8k GE + ~190 FFs / ch`** | **`~0.42 mm²` total** | **`~1.1–1.7 mW / ch`** |
| **Total 16-Channel Digital NL Overhead (`0..3` / `0..2`)** | **Chip** | **~50k–62k GE eq.** | **`~0.64–0.77 mm²`** | **~18–35 mW chip** |

### 4.5 Required Analog Modifications (`adc_1p5b_stage_cal*`)
1. **CM-Shorting Switch during Calibration (`Stages 0..3`):** Allow `force_cm` (`adc_force_cm[ch]`) to short the MDAC differential sampling input to `0 V` (`VCM`) even when `adc_calibrate_stage[s] == 1` (currently `adc_1p5b_stage_cal_first.sv` uses `caldac_ctrl` exclusively when `calibrate_stage == 1` and `adc_1p5b_stage_cal.sv` has no `force_cm` pin).
2. **Switch & Comparator Headroom for Elevated `VREFD`:** Size Stage-0 bootstrapped sampling switches and sub-ADC preamps/comparators cleanly up to `max(VREFD)` (`~1.5–1.6 V` diff on `1.8 V` supply) so switch $R_{\text{on}}$ distortion does not mask OTA compression during the bench sweep.
3. **Symmetric Reference Stepping:** Keep `VCMO = (VREFP + VREFN)/2` fixed (`~0.90 V`) as `VREFD` increases, preventing even-order ($y^2$) compression asymmetry.

---

## 5. On-Silicon Test OTA & Analog Test Buffer Specification

### 5.1 On-Silicon Test OTA Structure & Closed-Loop Topology
Include **one standalone copy of the Stage-0 MDAC OTA** near the pad ring / corner with dedicated test control:
- **Layout & Matching:** Exact identical transistor sizing, finger multiplicity, orientation, poly/OD dummies, and local guard-rings as the Stage-0 MDAC OTA. Connected to the same `adc_bias` current mirror (`ibias_50u`) with an optional external current-override pad.
- **Pins Brought Out to Bondpads:**
  - Differential summing nodes / OTA inputs: `tota_inp`, `tota_inn` $\to$ `PAD_INP`, `PAD_INN` (**do NOT put on-chip source followers on `tota_inp/n`**, see Caveat A below).
  - Differential outputs: `tota_outp`, `tota_outn` $\to$ buffered through the on-chip `3.3 V` unity-gain Main Output Buffer $\to$ `PAD_OUTP`, `PAD_OUTN`.
  - Common-mode control gate: `tota_vcmfb` $\to$ `PAD_VCMFB` (for **off-chip CMFB**, see Caveat C below).
  - Power-down control: `test_ota_en` (`SPARE` register bit).

- **Closed-Loop Resistive Feedback Topology & Virtual-Ground Sensing (Three Crucial Analog Rules):**
  At $A_0 = 1000\text{–}2000$ ($60\text{–}66\text{ dB}$), an unstabilized open-loop input offset of just `2 mV` saturates the output (`2 mV * 1000 = 2.0 V`). Instead, wrap the Test OTA in a **precision external resistive feedback loop** ($\beta \approx 0.5$, e.g., $R_{\text{in}} = 10\text{ k}\Omega, R_f = 20\text{ k}\Omega$ off-chip) obeying three circuit rules:
  1. **Caveat A — Put the `3.3 V` Buffer *Inside* the Output Loop, and Sense Inputs *Off-Chip* (No On-Chip Input Followers):**
     - A single-stage `60 dB` telescopic or folded-cascode OTA (`g_m ≈ 5–10 mS`) has high output impedance ($r_o = A_0 / g_m \approx 100\text{–}200\text{ k}\Omega$). Connecting `20 kΩ` $R_f$ directly to `tota_outp/n` loads $r_o$ in parallel and crushes $A_0$ (`60 -> ~46 dB`). Placing the pure-MOS-gate `3.3 V` unity-gain Class-AB Output Buffer (`C_in < 100 fF`, `I_leak < 1 nA`) **inside** the loop isolates the bare OTA from all resistive/pad loading.
     - Conversely, **no on-chip source-follower buffer is needed on `tota_inp/n`**: those summing nodes *already* connect directly to `PAD_INP`/`PAD_INN` for the external $R_{\text{in}}/R_f$ network! At `10 kHz`, a precision bench **instrumentation amplifier (INA)** (`Z_in > 10 MΩ || 10 pF`, $X_C \approx 1.6\text{ M}\Omega$) probing `PAD_INP/N` causes `< 0.4%` error against the `R_in || R_f ≈ 6.7 kΩ` node impedance, saves 2 bondpads, eliminates follower offset/attenuation error, and achieves **`~5×` lower input-referred noise** (`1–3 nV/√Hz`) than an on-chip MOS follower.
  2. **Caveat B — Stabilize Pad Capacitance with External $C_f \parallel R_f$:**
     The `~5 pF` parasitic capacitance of `PAD_INP/N` + ESD + PCB trace + INA input with `R_in || R_f ≈ 6.7 kΩ` introduces a feedback pole at `~4.7 MHz`, which can peak or ring inside a `60 dB` OTA loop. Place a small off-chip compensation capacitor $C_f$ across $R_f$ (e.g., `Cf = 100 pF` across `Rf = 20 kΩ` $\to$ `~80 kHz` closed-loop roll-off) so phase margin is `> 75°` while leaving the `10 kHz` open-loop gain ratio $A(v_{\text{od}}) = -v_{\text{od,ac}}/v_{\text{id,ac}}$ unaffected. *(If ESD capacitance at `PAD_INP/N` exceeds `2 pF`, use compact human-body-model diode clamps + a small `100 Ω` series isolation resistor on-chip only on the gate connection if needed, kept outside the differential feedback path.)*
  3. **Caveat C — Off-Chip CMFB via `PAD_VCMFB` (`tota_vcmfb`):**
     **Do NOT add an on-chip continuous-time CMFB**, and avoid SC-CMFB on the Test OTA:
     - *Why not on-chip CT-CMFB?* Resistive CM sensing on `tota_outp/n` loads the `100–200 kΩ` OTA $r_o$ (ruining $A_0$), while an active differential-pair CT-CMFB detector enters nonlinear compression at full `1.6 Vpp` swing and injects artificial CM-to-DM/even-order distortion.
     - *Why off-chip CMFB beats both CT- and SC-CMFB:* Because the `3.3 V` Main Output Buffer is a **unity-gain op-amp** (zero $V_{GS}$ level shift!), averaging `PAD_OUTP` and `PAD_OUTN` on the PCB with two matched `10 kΩ` resistors measures the exact OTA output CM without loading the OTA. A low-bandwidth off-chip op-amp integrator (`BW ≈ 10–50 kHz`) compares that average against `VCMO` and drives the OTA tail/load CMFB gate via `PAD_VCMFB` (`tota_vcmfb`). This introduces **zero switching clock feedthrough** into the `10 kHz` lock-in, lets you freely sweep `VCMO` on the bench, and provides direct visibility of the CMFB bias point. Include a `1 kΩ` on-chip series resistor + weak tie-off switch (`test_ota_en = 0`) on `tota_vcmfb` so the gate never floats when disabled.

```mermaid
flowchart LR
    EXT_DC["Bench Swept DC + Small 10kHz Tone"] --> RES_IN["External Rin (10 kOhm)"]
    RES_IN --> PAD_IN["PAD_INP / PAD_INN (~5 pF total)"]
    PAD_IN --> OTA["On-Chip Stage-0 Replica Test OTA"]
    PAD_IN -->|"high-Z tap (10 MOhm || 10pF)"| PCB_INA["Off-Chip Low-Noise PCB INA (40 dB) -> Lock-In"]
    VCMFB_EXT["Off-Chip PCB CMFB Integrator (10-50 kHz) -> PAD_VCMFB"] --> OTA
    OTA -->|"tota_outp, tota_outn (zero resistive load)"| BUF_OUT["On-Chip 3.3V Unity-Gain Class-AB Op-Amp Buffer"]
    BUF_OUT -->|"PAD_OUTP / PAD_OUTN"| PAD_O["Bench Analyzer / Scope"]
    BUF_OUT -->|"Rf (20 kOhm) || Cf (100 pF) from PAD_O"| PAD_IN
    BUF_OUT -->|"Two 10 kOhm CM average resistors"| VCMFB_EXT
```

### 5.2 Why a Standalone Switched-Cap Replica MDAC Is Not Used
While a full copy of the Stage-0 MDAC (`OTA + C_s/C_f + switches + forced 01`) is physically possible, **resistive feedback around the bare Test OTA + real ADC dynamic testing** is strongly preferred over a switched-cap replica on pads for two reasons:
1. **Return-to-Zero Buffer Slew:** During $\phi_1$ (`5 ns` at `100 MS/s`), an MDAC resets to `VCMO`, and during $\phi_2$ it steps to `v_od`. Driving a `100 MHz` return-to-zero `1.6 Vpp` pulse train straight into an output buffer forces violent slewing on every clock edge, masking the OTA's own `HD3/HD5` unless an extra on-chip Track-and-Hold circuit is added ahead of the buffer.
2. **Poor $A(v_{\text{od}})$ Observability:** Without direct virtual-ground access, a switched-cap replica only exposes closed-loop gain $G_{\text{CL}}(v_{\text{od}}) = G / (1 + G/A(v_{\text{od}}))$. At $A_0 = 1000$, finite-gain error is only `~0.19%`, making $A(v_{\text{od}})$ extraction fragile against capacitor mismatch and buffer gain drift compared to measuring $v_{\text{od,ac}}/v_{\text{id,ac}}$ directly across a resistive loop.

### 5.3 Combined Bench Strategy (Static Test OTA + Real ADC Dynamic Sweeps)
1. **Mode T1 — Quasi-Static $A_{\text{diff}}(v_{\text{od}})$ Sweep on Test OTA (Buffer-in-Loop + Off-Chip CMFB):**
   - Apply a slow stepped DC voltage (`±0.9 V`) to sweep the OTA output `v_od` across `[-VREFD, +VREFD]`, superimposed with a small low-frequency tone (`e.g. 5–20 mVpp` at `10 kHz`) with the off-chip CMFB holding `VCMO = 0.90 V` (and `Cf = 100 pF` across `Rf`).
   - Measure **both** the main output AC amplitude `v_od,ac` (at `PAD_OUTP/N`) **and** the virtual-ground AC error `v_id,ac` (at `PAD_INP/N` via the off-chip PCB INA). Direct open-loop gain at every swing point is:
     $$A(v_{\text{od}}) = -\frac{v_{\text{od,ac}}}{v_{\text{id,ac}}}$$
     Completely immune to DC input offset, $1/f$ noise, buffer gain, and external resistor ratio mismatch!
2. **Mode T2 — Closed-Loop Large-Signal Harmonic Test on Test OTA:**
   - Remove `Cf` (or reduce to `~10 pF` for `~800 kHz` closed-loop BW), apply a pure low-distortion sine (`100 kHz – 1 MHz` through external passive bandpass filter) at variable amplitude, and measure output `HD3 / HD5` vs. swing at `PAD_OUTP/N`, comparing directly against the ML-predicted `(c3, c5, c7)` inverse polynomial.
3. **Mode T3 — Dynamic `10 MS/s` vs. `100 MS/s` Pipeline Settling Isolation (Using Real ADC Ch 0):**
   - Rather than building a switched-cap replica MDAC, use **Channel 0 of the real ADC** (with `ADC_1[7:6]` raw-decision readout) to measure effective compression across clock rates (`10 MS/s` slow static limit vs. `100 MS/s` full speed) as `VREFD` and `adc_bias` are swept — isolating dynamic slewing/settling nonlinearity directly on real silicon with zero extra test circuitry.

### 5.4 On-Chip Output Buffer & Off-Chip PCB Analog Front-End Specifications

Because the core OTA runs on **`1.8 V`** (`VREFD` up to `1.5–1.6 V` differential around `VCMO = 0.9 V`, i.e., `0.15 V` to `1.65 V` per pin), building the **only required on-chip test buffer** (`Main Output Buffer`) in **TSMC 180nm G RF `3.3 V` thick-oxide I/O devices** (`VDD33 = 3.3 V`) places the entire `1.8 V` core swing inside the buffer's most linear mid-rail sweet spot (`> 0.75 V` headroom above/below rails, **zero** buffer cascode compression!). Using a **unity-gain op-amp** rather than a bare source follower guarantees zero $V_{GS}$ DC level shift between `tota_outp/n` and `PAD_OUTP/N`, keeping `VCMO` exact for the off-chip CMFB loop.

| Specification Parameter | **On-Chip Main Output Buffer (`tota_outp/n` -> `PAD_OUTP/N`)** | **Off-Chip PCB Instrumentation Amp + CMFB Loop (`PAD_INP/N`, `PAD_VCMFB`)** |
| :--- | :--- | :--- |
| **Supply Domain & Topology** | `3.3 V` thick-oxide CMOS (`VDD_TEST_33`); **Unity-gain PMOS-input Class-AB Op-Amp** (zero DC $V_{GS}$ offset) | Low-noise PCB **INA (`±5 V` or `±15 V`)** at `PAD_INP/N` + Precision **Integrator Op-Amp (`BW = 10–50 kHz`)** driving `PAD_VCMFB` |
| **Input Interface & Loading** | Pure MOS gate input (`C_in < 100 fF`, `I_leak < 1 nA`) — **zero resistive DC loading** on bare OTA $r_o$ | INA `Z_in ≥ 10 MΩ || 10 pF` (`< 0.4%` loading on `6.7 kΩ` at `10 kHz`); `Cf = 100 pF` across `Rf` stabilizes `PAD_INP/N` cap |
| **Linear Input / CM Range** | `0.10 V` to `1.70 V` single-ended (`≥ 1.6 V` diff around `0.9 V` `VCMO`) | Centered cleanly around `0.90 V` `VCMO`; off-chip `VCMO_REF` adjustable (`0.7 V – 1.1 V`) |
| **Small-Signal Bandwidth** | `≥ 150 MHz` (`-3 dB` driving bondpad + `Rf` + cable; phase margin `> 60°` in loop) | INA `BW ≥ 1 MHz` (for `10–100 kHz` lock-in); CMFB integrator `BW ≈ 10–50 kHz` (stable inside `> 5 MHz` OTA CM path) |
| **Intrinsic Linearity / Gain** | **`HD3 ≤ -85 dBc`** at `1.6 Vpp` diff @ `1 MHz` (`> 15–20 dB` cleaner than `60 dB` Test OTA) | INA gain `20–40 dB` (`10×–100×`), `CMRR ≥ 90 dB` at `10 kHz` (rejects common-mode feedthrough) |
| **Input-Referred Noise** | `< 20 nV/√Hz` (`> 10 kHz`) | **INA `< 2–3 nV/√Hz`** (`0.5 mVpp` virtual-ground tones resolve `> 70 dB` SNR in lock-in) |
| **Drive / ESD Protection** | Drives `Rf = 20–50 kΩ` + `10 kΩ` CM resistors + `12–15 pF` scope/cable | `PAD_VCMFB` includes `1 kΩ` on-chip series R + ESD + tie-off switch when `test_ota_en = 0` |
| **Power & Isolation** | `~2–4 mA` from dedicated `VDD_TEST_33` pad; `test_buf_en = 0` powers down cleanly | Completely off-chip; `test_ota_en = 0` clamps `tota_vcmfb` cleanly during ADC operation |

### 5.5 Silicon-to-ML Correlation Loop
1. Run Mode T1 on `Test OTA` across multiple `VREFD`, `VCMO`, and `adc_bias` settings to extract measured silicon static $A_{\text{meas}}(v_{\text{od}})$.
2. Run Mode T2 and Mode T3 (`10 MS/s` vs. `100 MS/s` on Channel 0 via `ADC_1[7:6]`) to quantify combined static + dynamic settling compression at `100 MS/s`.
3. Feed measured curves directly into `train_pwl_ml_lut()` off-chip, load the updated 16-entry LUT over SPI (`13'h1080..13'h10FF`), re-run on-chip calibration (`nl_cal_en = 1`), and compare **SPICE-trained** vs. **Silicon-trained** INL/SFDR.

---

## 6. Complete SPI Register Map, Controls & Diagnostics

All addresses extend the existing **13-bit flat host map** (`EXT_ADDR_W = 13`, Mode 0 SPI, `16-bit header {rw, 2'b00, addr[12:0]}` + 8-bit burst bytes) defined in [config_word_defs.sv](file:///home/lxusers/c/crgrace/verilog/gigasphere/src/config/config_word_defs.sv) and [regfile.sv](file:///home/lxusers/c/crgrace/verilog/gigasphere/src/config/regfile.sv). Existing addresses and reset defaults remain 100% backward compatible.

### 6.1 Global Control & Test Registers (`addr[12] == 1`)

| Register | Byte Addr | SPI Base Addr | Reset Default | Bit Fields & Description |
| :--- | :---: | :---: | :---: | :--- |
| **`ADC_1`** | `9` (`8'h09`) | `13'h1009` | `8'h00` | `[7:6]` `adc_output_select` (`00/01`: calibrated/diag; `10`: raw `synced_lsb`; `11`: raw `synced_msb`), `[5]` `adc_test_mode`, `[4]` `adc_sync_mode`, `[2]` `adc_disable_gb`, `[1:0]` `adc_pd` *(existing)* |
| **`CAL_0`** | `31` (`8'h1F`) | `13'h101F` | `8'h00` | `[7]` `lms_sign_only`, `[6]` `cal_mode` (`0`: Avg, `1`: LMS), `[5]` `edge_select`, `[4]` `test_correction_logic`, `[3]` `adc_output_format`, `[2]` `load_config_defaults`, `[1]` `load_calib_defaults`, `[0]` `calibrate` *(existing)* |
| **`CAL_1`** | `32` (`8'h20`) | `13'h1020` | `8'h7F` | `[7]` `lms_diag_mode` (`1`: stream each LMS step to `synced_adc_cal`), `[6:3]` `meas_cycles`, `[2:0]` `cal_stages[2:0]` *(combined with `CAL_8[7]` to support `0..8` stages)* |
| **`CAL_2`** | `33` (`8'h21`) | `13'h1021` | `8'h00` | `[7:4]` `lms_iters`, `[3:0]` `lms_mu_shift` *(existing)* |
| **`CAL_CH_EN_LO/HI`** | `34..35` | `13'h1022..1023` | `8'hFF, 8'hFF` | Per-channel calibration enable mask `[15:0]` *(existing)* |
| **`CAL_5`** *(New)* | `36` (`8'h24`) | `13'h1024` | `8'h00` | `[0]` `nl_cal_en` (`1`: run Phase B + ML LUT in cal), `[1]` `nl_corr_en` (`1`: enable parallel NL correction), `[2]` `nl_shared_mode` (`0`: per-stage, `1`: shared Stage 0), `[3]` `nl_lut_3term_en` (`0`: `c3,c5`, `1`: `c3,c5,c7`), `[5:4]` `nl_num_stages[1:0]` (`00`: 0/off, `01`: 1 [Stg 0], `10`: 2 [Stg 0..1], `11`: 3 [Stg 0..2]), `[7]` `nl_load_lut_defaults` |
| **`CAL_6`** *(New)* | `37` (`8'h25`) | `13'h1025` | `8'h57` | `[7:4]` `nl_iters` (A/B bootstrap passes per stage, default `5`), `[3:0]` `nl_mu_shift` ($\mu_{\text{NL}} = 1 - 2^{-\text{shift}}$; default `0.875`) |
| **`CAL_7`** *(New)* | `38` (`8'h26`) | `13'h1026` | `8'h20` | `[7:0]` `nl_rho_clamp_hi[11:4]` (upper safety clamp on $\rho_s$ to prevent divergence; default `8'h20` $\approx 0.031$) |
| **`CAL_8`** *(New)* | `39` (`8'h27`) | `13'h1027` | `8'h7F` | `[3:0]` `nl_override_en[3:0]` (`1`: freeze SPI NL coeffs during cal), `[6:4]` `nl_corr_stage_en[2:0]` (post-cal per-stage ablation mask, default `3'b111`), `[7]` `cal_stages[3]` (MSB extending `cal_stages` to `0..8`) |
| **`CAL_9`** *(New)* | `40` (`8'h28`) | `13'h1028` | `8'h08` | `[5:0]` `cal_settle_cycles[5:0]` (latency wait in 4-cycle units: `16..256` cycles, default `8` = `32` cycles), `[6]` `sw_cal_reset` (W1P soft reset of `cal_engine`), `[7]` `cal_abort` (W1P abort to `IDLE`) |
| **`SPARE`** *(New)* | `43` (`8'h2B`) | `13'h102B` | `8'h00` | `[0]` `test_ota_en`, `[1]` `test_buf_en`, `[2]` `dither_en`, `[5:3]` `th_dith_en[2:0]`, `[6]` `tpdf_dith_en`, `[7]` `readout_test_mode` (inject test pattern on `synced_adc_cal`) |
| **`FORCE_0..2`** | `44..46` | `13'h102C..102E` | `8'h00` | `[0]` `extern_force_enable`, `[4:2]` `extern_stage_select` (`0..6`), `[5]` `extern_force_refp`; `FORCE_1/2`: `refn`, `cm`, `msb`, `lsb`, `caldac_ctrl`, `clear_regs` *(existing)* |
| **`MONITOR`** | `47` (`8'h2F`) | `13'h102F` | `8'h00` | `[7:5]` `imonitor_select`, `[4:2]` `vmonitor_select`, `[1]` `imonitor_enable`, `[0]` `vmonitor_enable` *(existing)* |
| **`STEP_CTRL`** *(New)* | `56` (`8'h38`) | `13'h1038` | `8'h00` | `[0]` `cal_step_mode` (`1`: pause after every averaged measurement), `[1]` `cal_step_go` (W1P advance one step), `[2]` `snap_trig` (W1P atomic snapshot of ADC + raw MSBs/LSBs), `[3]` `snap_stride_en` (`1`: enable hardware-timed FIFO capture), `[4]` `snap_fifo_clr` (W1P flush FIFO & sticky overrun) |
| **`DIAG_SEL`** *(New)* | `57` (`8'h39`) | `13'h1039` | `8'h00` | `[3:0]` `diag_ch_sel[3:0]` (selects channel `0..15` for step/snap/telemetry readout), `[7:4]` `spi_avg_log2[3:0]` (`0..8`: average `2^k` consecutive samples into `SNAP_ADC` for DC sweeps) |
| **`SNAP_STRIDE_LO/HI`** *(New)* | `58..59` | `13'h103A..103B` | `8'hE8, 8'h03` | 16-bit decimation stride `N = 1..65535` (default `1000` $\to$ crystal-locked `100.000 kS/s` at `100 MS/s`) |
| **`STEP_STATUS`** *(New)* | `60` (`8'h3C`) | `13'h103C` | RO | `[0]` `cal_step_paused`, `[1]` `snap_ready` (FIFO non-empty), `[2]` `snap_overrun` (W1C), `[7:3]` `snap_fifo_level[4:0]` (`0..16`) |
| **`STEP_META`** *(New)* | `61` (`8'h3D`) | `13'h103D` | RO | `{phase[1:0], sub_step, weight_sel, is_nl_phase_b, current_stage[2:0]}` identifying paused measurement |
| **`SPI_SCRATCH`** *(New)* | `62` (`8'h3E`) | `13'h103E` | `8'hA5` | General-purpose R/W SPI loopback verification byte |
| **`CHIP_ID_REV`** *(New)* | `63` (`8'h3F`) | `13'h103F` | `8'h11` | Hardwired RO silicon ID & RTL revision (`{chip_id[3:0], rev[3:0]}`) |

### 6.2 Shared 16-Entry PWL ML LUT Bank (`addr[12] == 1`, `8'h80..8'hFF`)

Each entry `k = 0..15` occupies **8 bytes** (`addr = 13'h1080 + k*8 + byte_idx`):
- Bytes `0..1`: `rho_knot[k]` (`12-bit` unsigned, bits `[11:0]`)
- Bytes `2..3`: `c3_knot[k]` (`12-bit` unsigned)
- Bytes `4..5`: `c5_knot[k]` (`12-bit` unsigned)
- Bytes `6..7`: `c7_knot[k]` (`12-bit` unsigned)

Host R/W over SPI at any time when `busy == 0`; `CAL_5[7]` restores SPICE-trained reset defaults.

### 6.3 Status & Diagnostic Readback Registers

| Register / Slot | Address | Access | Contents / Diagnostic Meaning |
| :--- | :---: | :---: | :--- |
| **`STATUS_BUSY_LO/HI`** | `13'h1040..1041` | RO | Live `core_busy[15:0]` *(existing)* |
| **`STATUS_DONE_LO/HI`** | `13'h1042..1043` | W1C | Sticky `cal_done[15:0]` *(existing)* |
| **`STATUS_OVF_LO/HI`** | `13'h1044..1045` | W1C | Sticky `overflow_sticky[15:0]` (positive clamp) *(existing)* |
| **`STATUS_NL_DONE_LO/HI`** *(New)* | `13'h1046..1047` | W1C | Sticky `nl_cal_done[15:0]` confirming Phase B completed cleanly |
| **`STATUS_NL_SAT_LO/HI`** *(New)* | `13'h1048..1049` | W1C | Sticky `nl_rho_sat[15:0]` flagging any stage hitting `nl_rho_clamp_hi` |
| **`STATUS_UNF_LO/HI`** *(New)* | `13'h104A..104B` | W1C | Sticky `underflow_sticky[15:0]` (negative clamp; isolates `VCMI/VCMO` drift) |
| **`CAL_CYC_CNT_LO/HI`** *(New)* | `13'h104C..104D` | RO | Exact 16-bit cycle count (`clk2 / 16` or scaled) of last calibration run on `diag_ch_sel` |
| **`STEP_MEAS[23:0]`** *(New)* | `13'h1050..1052` | RO | Averaged 24-bit accumulator result (`acc >> meas_cycles`) held at `STEP_PAUSE` |
| **`SNAP_ADC[23:0]`** *(New)* | `13'h1053..1055` | RO (Pop) | Captured 24-bit ADC word for `diag_ch_sel` (pops 16-deep FIFO on byte-2 read in stride mode) |
| **`SNAP_MSB[17:0]`** *(New)* | `13'h1056..1058` | RO | Atomic snapshot of raw `synced_msb[diag_ch_sel][0:17]` (`6` zero MSB pad bits) |
| **`SNAP_LSB[17:0]`** *(New)* | `13'h1059..105B` | RO | Atomic snapshot of raw `synced_lsb[diag_ch_sel][0:17]` (`6` zero MSB pad bits) |
| **`FINAL_LMS_ERR[23:0]`** *(New)* | `13'h105C..105E` | RO | Last LMS residual `err_word` from final weight iteration (`diag_ch_sel`) |
| **`FINAL_DRHO_ERR[7:0]`** *(New)* | `13'h105F` | RO | Last signed Phase-B residual `d_rho` (`diag_ch_sel`) confirming NL convergence |
| **`CH_STATUS[0..15]`** | `13'h1060..106F` | RO | `{overflow, done, busy, nl_sat, nl_done, current_stage[2:0]}` |
| **`DIAG_MIN_CODE[23:0]`** *(New)* | `13'h1070..1072` | RO | Latched minimum ADC code observed on `diag_ch_sel` since clear |
| **`DIAG_MAX_CODE[23:0]`** *(New)* | `13'h1073..1075` | RO | Latched maximum ADC code observed on `diag_ch_sel` since clear |
| **`STAGE_D00_SEEN[17:0]`** *(New)* | `13'h1076..1078` | RO | Sticky per-stage flag: `2'b00` code observed during capture (`diag_ch_sel`) |
| **`STAGE_D01_SEEN[17:0]`** *(New)* | `13'h1079..107B` | RO | Sticky per-stage flag: `2'b01` code observed during capture (`diag_ch_sel`) |
| **`STAGE_D10_SEEN[17:0]`** *(New)* | `13'h107C..107E` | RO | Sticky per-stage flag: `2'b10` code observed during capture (`diag_ch_sel`) |
| **`DIAG_CTRL_CLR`** *(New)* | `13'h107F` | W1P | Clears `DIAG_MIN_CODE`, `DIAG_MAX_CODE`, and `STAGE_D00/D01/D10_SEEN` |
| **`lms_diag_valid` + `synced_adc_cal`** | Primary pins | Stream | When `CAL_1[7]=1`, streams every 24-bit LMS weight update step (`w0/w2`) directly to primary output *(existing)* |
| **Per-Ch Weights & Gain/Off** | `addr[12]=0`, `slot 0..17, 31` | R/W | 24-bit `w0[ch][s]`, `w2[ch][s]`, `adc_gain[ch]`, `adc_offset[ch]` *(existing)* |
| **Per-Ch NL Coeff (`s=0..3`)** *(New)* | `addr[12]=0`, `slot = 5'h18 + s`, `wsel=0` | R/W | 24-bit word `{c5[11:0], c3[11:0]}` for channel `ch`, stage `s` |
| **Per-Ch `c7` & $\rho_s$ (`s=0..3`)** *(New)* | `addr[12]=0`, `slot = 5'h18 + s`, `wsel=1` | R/W | 24-bit word `{rho_meas[11:0], c7[11:0]}` — direct bench visibility into each stage's gain drop |

### 6.4 SPI Single-Step Sequencer & LVDS-Free Verification Engine

To enable **100% chip characterization over SPI alone** if the high-speed LVDS link has bring-up issues, two shared lightweight engines (`< 1,200` GE + `~550` FFs across all 16 channels) are included in `regfile` / `cal_engine`:

1. **SPI Single-Step Calibration Sequencer (`cal_step_mode = 1`):**
   - Adds one pause state (`STEP_PAUSE`) in `cal_engine_fsm` immediately after `MEASURE` finishes averaging `2^meas_cycles` samples for **one single stimulus** (works identically for Direct Avg `01/00/10`, LMS iterations, Phase B `force_cm`, `PH_GAIN`, and `PH_OFFSET`).
   - Latches `acc >> meas_cycles` into `STEP_MEAS[23:0]` and tags `{phase, sub_step, weight_sel, is_nl_phase_b, stage}` into `STEP_META`, then asserts `STEP_STATUS[0] = 1` (`cal_step_paused`).
   - Host reads `STEP_MEAS` over SPI, verifies the analog residue jump, and writes `STEP_CTRL[1] = 1` (`cal_step_go`) to advance to the next single measurement (or clears `cal_step_mode = 0` mid-run to let calibration complete autonomously).
2. **Hardware-Timed Undersampled SPI Capture (`SNAP_STRIDE` + 16×24b FIFO):**
   - Software-polled SPI reads suffer variable host jitter, corrupting sine-wave FFTs. Instead, while the ADC runs at full **`100 MS/s`**, a shared hardware decimation counter captures **every $N$-th sample** (`SNAP_STRIDE[15:0]`, e.g., `N = 1000` $\to$ crystal-locked `100.000 kS/s`) on `diag_ch_sel` into a **16-deep × 24-bit FIFO** (`SNAP_ADC[23:0]`).
   - With zero software jitter, a `5–10 MHz` SPI master bursts continuous `100 kS/s` undersampled data (`16,384` samples in `0.16 s`) — enabling **full-speed `100 MS/s` coherent dynamic FFTs (`SNDR/SFDR/ENOB`), DC INL sweeps, and code-density DNL histograms with zero LVDS**.
   - Additionally, `snap_trig` captures an **atomic same-cycle snapshot** of `SNAP_ADC[23:0]`, `SNAP_MSB[17:0]`, and `SNAP_LSB[17:0]` so `correction_logic` math can be verified bit-for-bit against off-chip reconstruction.

---

## 7. Operating Modes & Fallback Matrix

Because nonlinear calibration, dither, and SPI step/capture sit behind independent enables (`nl_cal_en`, `nl_corr_en`, `ADC_1[7:6]`, `STEP_CTRL`), every legacy and diagnostic fallback remains bit-exact and risk-free:

| Mode | Description / When to Use | Exact SPI Settings (`CAL_0`, `CAL_1`, `CAL_5`, `CAL_8`, `STEP_CTRL`) |
| :--- | :--- | :--- |
| **1. No Calibration** *(Reset Power-On)* | Uses ideal radix-1.9 weights (`def_w2`, `w0 = -def_w2`), NL bypassed | `CAL_0=8'h00`, `CAL_5=8'h00`, `ADC_1=8'h00` (`CAL_0[1]=1->0` reloads defaults) |
| **2. Raw Decisions + Manual Force** *(Hardware Fallback)* | Bypasses digital calibration/correction; streams raw `synced_msb`/`synced_lsb` (or reads atomically via `SNAP_MSB/LSB`) | `ADC_1[7:6]=2'b10` (`lsb`) or `2'b11` (`msb`); optional `FORCE_0..2` |
| **3. Linear Direct Averaging** | Deterministic `2^meas_cycles` averaging (`0..8` stages); clears old weights and re-calibrates linearly | `CAL_0=8'h01`, `CAL_1={1'b0, meas_cycles, cal_stages[2:0]}`, `CAL_8[7]=cal_stages[3]`, `CAL_5=8'h00` |
| **4. Linear LMS (Proportional or Sign-Only)** | Iterative LMS from existing weights (`CAL_1[7]=1` streams every step on `synced_adc_cal`) | `CAL_0=8'h41` (Prop) or `8'hC1` (Sign-only), `CAL_2={iters, mu_shift}`, `CAL_5=8'h00` |
| **5. Linear Cal + Manual Off-Chip NL Coeffs** | Run Linear Avg/LMS (`nl_cal_en=0`), write bench-fitted `(c3,c5,c7)` via SPI slots `5'h18..5'h1B`, enable `nl_corr_en=1` | `CAL_5=8'h32` (`nl_num_stages=3`, `nl_corr_en=1`), `CAL_8=8'h7F`, `CAL_0=8'h01` or `8'h41` |
| **6. Full On-Chip ML-Bootstrapped NL Cal** *(Primary Experimental Mode)* | Per-stage (or shared) A/B bootstrapping with 16-entry PWL ML LUT + parallel 8-bit NL correction across Stages `0..2` (`0..3`) | `CAL_5=8'h3B` (3-term, 3 stages), `CAL_6=8'h57`, `CAL_0=8'h01` or `8'h41` |
| **7. LVDS-Free SPI Bring-Up & Step Sequencer** | Step calibration 1 averaged measurement at a time (`STEP_MEAS`), check `STAGE_D00/D01/D10_SEEN`, and stream `100 MS/s` undersampled data via `SNAP_ADC` FIFO | `STEP_CTRL=8'h01` (`cal_step_mode=1`, pulse `bit[1]` to step); `DIAG_SEL=ch`, `SNAP_STRIDE=1000`, `STEP_CTRL=8'h08` (`snap_stride_en=1`) |

---

## 8. Recommended Implementation Roadmap

1. **SPICE Characterization (180nm G RF):** Extract `rho_SPICE` and `100 MS/s` settled `vod` curves for the Stage-0 OTA across PVT + `VREFD` corners and generate the baseline 16-entry LUT.
2. **Analog Model & RTL Prototype:** Add `force_cm`-in-cal to `adc_1p5b_stage_cal*.sv`, implement `CAL_5..8` + PWL LUT + per-stage Phase B FSM in `cal_engine` / `regfile`, and add the 3-stage pipelined parallel NL addon in `correction_logic` (using full `10 ns` registers for `100 MS/s` in 180nm).
3. **Closed-Loop Verification:** Extend `gigasphere_ota_nl_tb.sv` and `gigasphere_top_tb.sv` to verify `0.27–0.41 LSB` at `A0=1000, 14 dB` in Questa/ModelSim RTL simulation alongside all 6 fallback modes.
4. **Tapeout & Silicon Sweep:** Run bench `Test OTA` characterization, sweep `VREFD` + `adc_bias` on silicon, compare `nl_cal_en = 0` vs `1`, and validate SPICE-trained vs. silicon-retrained LUT performance over SPI.
