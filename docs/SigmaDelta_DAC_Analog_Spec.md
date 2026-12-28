# Sigma-Delta Calibration DAC — Analog Component Specification

**Target Process**: TSMC 180nm MS G (`3.3 V` thick-oxide analog & I/O / `1.8 V` core digital logic)  
**Companion RTL**: [`src/nl_mode1_sd/`](../src/nl_mode1_sd/) (`sd_dac_modulator.sv`, `sd_dac_driver.sv`, `sd_dac_top.sv`)  
**ADC Baseline**: 16 Channels, `17` × 1.5-bit MDAC + Stage-18 2-bit Flash (`14-bit` nominal, `1 LSB_14 = 219.73 µV`), `65–100 MS/s`, $V_{\text{ref,pp,diff}} = 3.6\text{ V}$ ($V_{\text{REFP}} = 2.55\text{ V}$, $V_{\text{REFN}} = 0.75\text{ V}$, $V_{\text{CMO}} = 1.65\text{ V}$)  
**Active Mode**: Mode 1 (`CAL_5[4] = 1`, `CAL_5[5] = 1`), powered down (`0 mW`) during normal conversion and Mode 0 operation.

---

## 1. Signal Chain Overview

A **1-bit** differential Sigma-Delta calibration DAC is inherently monotonic and free of multi-bit DAC element mismatch (zero DEM required). Only **one** chip-wide DAC and analog filter/buffer chain is needed, multiplexed sequentially to the active channel's Stage-1 bottom-plate calibration node (`MCAL_1p/n`) during Mode 1 calibration.

```text
 1.8 V Digital Core (sd_dac_top)          3.3 V Thick-Oxide Analog Domain
 ┌─────────────────────────────┐          ┌──────────────────────────────────────────────────────────┐
 │ sd_dac_modulator            │          │                                                          │
 │  18-bit, 1st/2nd-ord CIFB   │          │  1.8V→3.3V      1-bit Diff      2nd-Order     3.3V       │
 │  24-bit LFSR TPDF dither    │  6 ctrl  │  Level Shift    CMOS Ref        Passive       Class-AB   │
 │             ▼               │ ───────► │  & Non-Overlap  Switch Bridge   RC LPF        Cal Buffer │
 │ sd_dac_driver               │  lines   │  Pre-Driver     (VREFP/VREFN/   (f_p~10-40k)  (unity-g)  │
 │  Retimed FF, NRZ/RZ, BBM    │          │                  VCMO)           ▼             ▼         │
 └─────────────────────────────┘          └──────────────────────────────────────────────────┬───────┘
                                                                                             │ Vcal_p/n
                                                                             ┌───────────────▼───────────┐
                                                                             │ 16× Ch Stage-1 Bottom-    │
                                                                             │ Plate Mux (MCAL_1p/n)     │
                                                                             │ gated by sw_mcal_en & ch  │
                                                                             └───────────────────────────┘
```

### Digital-to-Analog Control Interface (`1.8 V` → `3.3 V`)
| Signal | Polarity / State | Function |
| :--- | :---: | :--- |
| `sw_refp_p` | Active-High | Connects RC filter input `DAC_P` to `VREFP` (`2.55 V`) |
| `sw_refn_p` | Active-High | Connects RC filter input `DAC_P` to `VREFN` (`0.75 V`) |
| `sw_refp_n` | Active-High | Connects RC filter input `DAC_N` to `VREFP` (`2.55 V`) |
| `sw_refn_n` | Active-High | Connects RC filter input `DAC_N` to `VREFN` (`0.75 V`) |
| `sw_rz_cm` | Active-High | Clamps `DAC_P` and `DAC_N` to `VCMO` (`1.65 V`) during RZ phase or `!en` |
| `sw_mcal_en` | Active-High | Powers up Class-AB calibration buffer and enables Stage-1 `MCAL_1p/n` mux |

---

## 2. Key System Specifications

| Parameter | Min | Nom | Max | Unit | Notes |
| :--- | :---: | :---: | :---: | :---: | :--- |
| Analog supply (`VDDA`) | 3.15 | 3.30 | 3.45 | V | TSMC 180nm MS G thick-oxide |
| Digital supply (`VDDD`) | 1.62 | 1.80 | 1.98 | V | Core standard-cell logic |
| Reference high (`VREFP`) | — | 2.55 | — | V | Shared with ADC MDAC reference |
| Reference low (`VREFN`) | — | 0.75 | — | V | Shared with ADC MDAC reference |
| Common mode (`VCMO`) | — | 1.65 | — | V | `(VREFP + VREFN) / 2` |
| Differential full-scale (`V_ref,pp,diff`) | — | 3.60 | — | V | `1 LSB_14 = 219.73 µV` |
| DAC clock rate (`f_s`) | 65 | 100 | 100 | MHz | Matches ADC sample clock |
| Static resolution (digital) | — | 18 | — | bit | `1 LSB_18 = 13.7 µV` (`0.0625 LSB_14`) |
| Target calibrated linearity | — | `< 0.05` | `0.10` | `LSB_14` | Differential residual error over `[-0.9, +0.9] FS` |
| Output RMS ripple (at ADC input) | — | `< 0.05` | `0.25` | `LSB_14` | Further reduced by $2^{\text{avg\_log2}}$ averaging |
| Run-time power (`en = 0`) | — | `0` | `< 1` | µW | Clock-gated & buffer powered down |
| Calibration-time power (`en = 1`) | — | `2–5` | `8` | mW | Active only during Mode 1 cal |

---

## 3. Block-by-Block Analog Component Specifications

### 3.1 `1.8 V → 3.3 V` Level Shifters & Non-Overlapping Pre-Drivers
- **Device Type**: TSMC 180nm MS G `3.3 V` thick-oxide cross-coupled level shifters (`nch3` / `pch3`).
- **Count**: `6×` matched channels (`sw_refp_p`, `sw_refn_p`, `sw_refp_n`, `sw_refn_n`, `sw_rz_cm`, `sw_mcal_en`).
- **Skew Matching**: Differential rise/fall mismatch between `(sw_refp_p, sw_refn_n)` and `(sw_refn_p, sw_refp_n)` **`< 50 ps`**.
  - Any fixed edge asymmetry translates directly into a tiny gain/offset error (removed by Tier-1B $C_0, C_1$), whereas **data-dependent** asymmetry (ISI) creates even/odd nonlinearity. If NRZ ISI exceeds `0.05 LSB_14` on silicon, enable **RZ mode** (`rz_en = 1` in `sd_dac_driver.sv`).
- **Sub-Cycle Break-Before-Make (BBM)**: In addition to the RTL's optional 1-cycle digital deadtime (`deadtime_en = 1`), include a local `3.3 V` analog non-overlapping generator (`~0.5–1.0 ns` deadtime) directly ahead of each half-bridge gate driver to guarantee zero shoot-through current during PVT corners.
- **Power-Down Clamp**: Tie `sw_mcal_en` low to tri-state the buffer and pull the pre-driver outputs cleanly to `VSSD` (ref switches off) and `VDDA` (`sw_rz_cm` on) whenever `en = 0`.

### 3.2 1-Bit Differential CMOS Reference Switch Bridge
Each half-bridge (`P` and `N`) consists of three `3.3 V` switches connected to `DAC_P` / `DAC_N`:
- **Pull-up to `VREFP` (`2.55 V`)**: `pch3` PMOS switch (plus optional small `nch3` dummy/transmission gate).
- **Pull-down to `VREFN` (`0.75 V`)**: `nch3` NMOS switch.
- **CM clamp to `VCMO` (`1.65 V`)**: `3.3 V` CMOS transmission gate (`nch3 || pch3`), active during `sw_rz_cm = 1`.

**Sizing & Parasitic Targets**:
- **On-resistance ($R_{\text{on}}$)**: **`100 – 200 Ω`** per switch across corners (`VREFP` PMOS and `VREFN` NMOS matched to within **`±5%`** so pulse-area mismatch stays negligible).
  - Compared to the RC filter resistor ($R_1 = 100\text{–}200\text{ k}\Omega$), $R_{\text{on}} / R_1 \le 0.2\%$, so switch $R_{\text{on}}$ nonlinearity contributes **`< 0.01 LSB_14`** even across PVT.
- **Peak dynamic current** (into `100 kΩ` filter): $I_{\text{pk}} \approx 1.8\text{ V} / 100\text{ k}\Omega = 18\text{ µA}$ DC (plus transient gate/parasitic switching charge, `< 100 µA` RMS). Negligible drop on `VREFP`/`VREFN` buffers.
- **Dedicated Kelvin reference taps**: Route `VREFP_SD`, `VREFN_SD`, and `VCMO_SD` from the reference generator decoupling capacitors using separate Kelvin metal lines so high-frequency `100 MHz` switching does not couple into the MDAC reference bus.
- **Local decoupling**: `2–5 pF` MIM cap each on `VREFP_SD` and `VREFN_SD` to `VSSA` right at the switch bridge.

### 3.3 2nd-Order Passive Differential RC Reconstruction Filter
A symmetric differential 2nd-order passive RC ladder converts the 1-bit `±1.8 V` (single-ended `0.75–2.55 V`, differential `±1.8 V` -> `3.6 V_pp,diff`) bitstream into a clean DC-to-quasi-static voltage around `VCMO = 1.65 V`.

```text
  DAC_P ──[ R1 ]──┬──[ R2 ]──┬──► Vfilt_p (to Class-AB buffer +)
                  │          │
                 [C1]       [C2]    (Differential MIM or external C0G/NP0, or split to VCMO)
                  │          │
  DAC_N ──[ R1 ]──┴──[ R2 ]──┴──► Vfilt_n (to Class-AB buffer -)
```

Two implementation options are supported:

| Parameter | **Option A: On-Chip Integrated** (`rppoly` + MIM) | **Option B: Off-Chip Passive** (SMD `0402` + C0G/NP0) |
| :--- | :---: | :---: |
| Resistor values ($R_1 = R_2$, per leg) | **`200 kΩ`** (`rppoly`, `~1 kΩ/□`) | **`100 kΩ`** (`0.1%` thin-film) |
| Capacitor values ($C_1 = C_2$, diff eq.) | **`20 pF`** (MIM, `~1.0–1.5 fF/µm²`) | **`1 nF`** (`C0G/NP0` — **never X7R/X5R**) |
| Single-stage corner ($1/(2\pi R C)$) | `39.8 kHz` (`τ = 4.0 µs`) | `1.59 kHz` (`τ = 100 µs`) |
| 2nd-order `-3 dB` bandwidth | `~25.6 kHz` | `~1.02 kHz` |
| 2nd-order attenuation at `f_s / 2 = 32.5 MHz` | **`-116 dB`** | **`-172 dB`** |
| 2nd-order attenuation at `f_s = 100 MHz` | **`-136 dB`** | **`-192 dB`** |
| Filter `kT/C` thermal noise (diff, `C = 20 pF`) | `14.4 µV_rms` (`0.066 LSB_14`) | `2.0 µV_rms` (`0.009 LSB_14`) |
| Settling time to `0.05 LSB_14` (`~10.8 τ` eff.) | `~70 µs` (`~4,550–7,000` cyc) | `~1.7 ms` (`~110k–170k` cyc) |
| Die area (filter only) | **`~0.08–0.11 mm²`** | **`< 0.005 mm²`** (+ 2 bondpads) |
| External BOM | None | 4× `100 kΩ` + 2× `1 nF` C0G |

- **Voltage-coefficient requirement (Option B)**: **C0G/NP0** dielectric only (X7R/X5R exhibits ferroelectric capacitance drift and leakage that can bow the settled voltage).
- **On-chip resistor voltage linearity (Option A)**: Use wide `rppoly` (`W ≥ 2 µm`) to suppress self-heating, voltage coefficient, and edge-roughness mismatch. Match `R1_p/R1_n` and `R2_p/R2_n` in common-centroid layout.
- **Note on `sd_rc_filter.sv` RTL model**: The digital testbench uses `ALPHA = 0.01–0.08` (scaled faster than physical `4 µs` for fast simulation runtime). Physical settling register `CAL_7` (`sd_n_settle`, 16-bit) covers up to `65,535` cycles (`655 µs` at `100 MHz`) — for Option B (`1.7 ms`), wait in firmware/SPI or reduce `C` to `220–330 pF` (`~380–560 µs` settling, still `-150 dB` at `32.5 MHz`).

### 3.4 Switched-Capacitor Loading Analysis & `3.3 V` Class-AB Calibration Buffer

**Why a passive RC filter cannot drive Stage 1 directly**:  
During Mode 1 calibration, Stage 1's bottom-plate sampling capacitors $C_{S1}$ (`~0.25–0.80 pF` per side in a `14-bit` TSMC 180nm pipeline ADC) switch between `Vfilt` and `VCMO`/MDAC residue every clock cycle at $f_s = 65\text{–}100\text{ MHz}$. This creates an equivalent switched-capacitor load resistance:

$$R_{\text{SC}} = \frac{1}{f_s \cdot C_{S1}}$$

| $C_{S1}$ (per leg) | $f_s = 65\text{ MS/s}$ | $f_s = 100\text{ MS/s}$ | Passive `200 kΩ` Gain Error ($R_{\text{out}} / R_{\text{SC}}$) |
| :---: | :---: | :---: | :---: |
| `0.25 pF` | `61.5 kΩ` | `40.0 kΩ` | `> 76%` (**catastrophic**) |
| `0.50 pF` | `30.8 kΩ` | `20.0 kΩ` | `> 86%` (**catastrophic**) |
| `0.80 pF` | `19.2 kΩ` | `12.5 kΩ` | `> 91%` (**catastrophic**) |

Because $R_{\text{SC}} \approx 12.5\text{–}60\text{ k}\Omega$ is **smaller** than the passive filter resistance (`100–200 kΩ`), **a dedicated unity-gain `3.3 V` Class-AB calibration buffer is mandatory** between the RC filter and the Stage-1 `MCAL_1p/n` mux.

#### `3.3 V` Differential Class-AB Calibration Buffer Specification
- **Topology**: Fully differential rail-to-rail input/output `3.3 V` thick-oxide Class-AB unity-gain follower (or two matched single-ended rail-to-rail Class-AB op-amps around `VCMO = 1.65 V`), with explicit power-down (`en = sw_mcal_en`).
- **Output Swing**: `0.75 V` to `2.55 V` per side (`3.6 V_pp,diff`, `0.75 V` headroom to both `VDDA = 3.3 V` and `VSSA = 0 V` — easily achieved without extreme rail-to-rail distortion).
- **Linearity Requirement**: **CRITICAL** — any nonlinearity of the calibration buffer adds **directly** to the measured ADC nonlinearity error (since the ADC calibrates against the buffer's output!).
  - Target **THD / DC integral nonlinearity**: **`≤ -90 dBc` (or `< 0.05 LSB_14` = `11 µV` INL)** over `0.75–2.55 V` single-ended driving `C_L = 10 pF` + $R_{\text{SC}} = 12.5\text{ k}\Omega$.
  - Requires DC open-loop gain **`A_0 ≥ 90–100 dB`** (e.g., folded-cascode or two-stage Miller with high-swing cascode) across PVT and `0.75–2.55 V` output swing.
- **Settling / Output Impedance**:
  - Must settle Stage-1 sampling cap $C_{S1} \le 0.8\text{ pF}$ to **`< 0.05 LSB_14` (~15-bit, `10.4 τ`)** within half a clock cycle (`t_phase = 5.0 ns` at `100 MS/s`, `7.7 ns` at `65 MS/s`).
  - Closed-loop bandwidth / GBW target: **`GBW ≥ 350–450 MHz`** (with `C_L ≈ 2–5 pF` incl. mux routing), slew rate **`≥ 100 V/µs`**, and dynamic output impedance **`< 200 Ω`** at `100 MHz`.
  - Recommended **local reservoir cap**: place a `5–10 pF` MIM capacitor at the buffer output (`Vcal_p/n`) to supply the instantaneous Stage-1 sampling charge spike cleanly without starving the op-amp output stage.
- **Input Leakage**: `< 1 nA` (thick-oxide MOS gate input; `1 nA × 200 kΩ = 0.2 mV` offset, constant & absorbed by $C_0$, so keep input gate leakage well below `100 pA` at hot temp to avoid temperature drift/leakage nonlinearity).
- **Noise**: Input-referred density **`≤ 10 nV/√Hz`** (broadband RMS over `300 MHz` is well suppressed by $2^{\text{avg\_log2}}$ calibration averaging).
- **Power & Area**:
  - Active quiescent current (when `sw_mcal_en = 1`): **`~0.8–1.5 mA` (`2.6–5.0 mW`)**.
  - Idle current (when `sw_mcal_en = 0`): **`< 1 µA` (`0 mW`)** — bias switches fully off.
  - Estimated silicon area: **`~0.02–0.03 mm²`** (TSMC 180nm MS G `3.3 V` thick-oxide devices).

### 3.5 Stage-1 Bottom-Plate `MCAL_1p/n` Calibration Mux
- **Location**: Directly behind Stage-1 sampling switches `MB1/MB2`, sharing the same bottom-plate calibration node already used for linear / Mode 0 calibration.
- **Zero Extra Signal-Path Load**: When `sw_mcal_en = 0`, the Stage-1 `MCAL` mux switches are off and isolated from the `V_in,p/n` sampling plates.
- **Mux Sizing**: `3.3 V` CMOS transmission gate per channel (`16×` total), `R_on ≤ 150 Ω` so `R_on · C_S1 ≤ 120 ps` (negligible compared to `5 ns` half-cycle).
- **Channel Select Gating**: Decode `sw_mcal_en && ch_active[i]` so only **one** channel loads the buffer at a time.

---

## 4. Layout, Matching & Isolation Guidelines

1. **Digital-to-Analog Isolation**:
   - Place `sd_dac_modulator` and `sd_dac_driver` in the `1.8 V` digital block, separated from the `3.3 V` level shifters and switch bridge by at least `10–20 µm` and a **double guard ring** (substrate `P+` tied to `VSSA` + `N-well` tied to `VDDA`, or deep N-well `DNW` isolation if available in TSMC 180nm MS G).
   - Keep `100 MHz` digital switching lines strictly routed in low-level metal away from `Vfilt_p/n`, `Vcal_p/n`, and `VREFP/VREFN` Kelvin lines.
2. **Differential Symmetry**:
   - Route `sw_refp_p/sw_refn_p` and `sw_refn_n/sw_refp_n` as matched differential pairs with equal capacitance and trace length.
   - Use **common-centroid interdigitated** layout for `R1_p/R1_n`, `R2_p/R2_n`, `C1_p/C1_n`, `C2_p/C2_n`, and dummy resistors/capacitors around the perimeter.
3. **Shielding & Grounding**:
   - Shield `Vfilt_p/n` (high-impedance node, `100–200 kΩ`) with grounded `VSSA` side-shields and a bottom metal plane to block digital clock coupling and substrate noise.
   - Connect `Vcal_p/n` distribution bus across all 16 channels as a compact shielded differential pair (use a `3.3 V` buffer close to the center channel `CH7/CH8` to halve max wire length).
4. **Reference Bus Integrity**:
   - Star-connect `VREFP_SD`, `VREFN_SD`, and `VCMO_SD` from the main reference decoupling caps to avoid sharing IR drop with the MDAC switching currents.

---

## 5. Summary: Area, Power & External BOM

| Component | Scope | Option A (On-Chip RC) | Option B (External RC) |
| :--- | :---: | :---: | :---: |
| Digital `sd_dac_top` (`1.8 V`, ~1k GE + ~130 FFs) | `1×` Chip | `~0.015–0.020 mm²` | `~0.015–0.020 mm²` |
| `6×` Level Shifters + BBM Pre-Drivers (`3.3 V`) | `1×` Chip | `~0.004–0.006 mm²` | `~0.004–0.006 mm²` |
| 1-Bit Ref Switch Bridge + Decoupling (`3.3 V`) | `1×` Chip | `~0.006–0.010 mm²` | `~0.006–0.010 mm²` |
| 2nd-Order Passive RC LPF (`R1, R2, C1, C2`) | `1×` Chip | `~0.080–0.110 mm²` | `< 0.005 mm²` (+ 2 pads) |
| `3.3 V` Class-AB Calibration Buffer + Reservoir Cap | `1×` Chip | `~0.020–0.030 mm²` | `~0.020–0.030 mm²` |
| `16×` Stage-1 `MCAL_1p/n` Mux Switches | `16×` Ch | `~0.004–0.008 mm²` | `~0.004–0.008 mm²` |
| **Total Analog Overhead (ΣΔ DAC)** | — | **`~0.114–0.164 mm²`** | **`~0.034–0.059 mm²`** |
| **External BOM** | — | **None** | `4× 100 kΩ (0.1%)` + `2× 1 nF C0G/NP0` |
| **Calibration Power (active)** | — | `~3–6 mW` | `~3–6 mW` |
| **Run-Time Power (normal ADC)** | — | **`0 mW`** | **`0 mW`** |

> **Recommendation**: Use **Option A (on-chip `200 kΩ / 20 pF`)** if zero external components and fast `~70 µs` settling are prioritized (`~0.15 mm²` total analog overhead). Use **Option B (external `100 kΩ / 220 pF–1 nF C0G/NP0`)** if die area is tight or ultra-low filter noise (`< 0.01 LSB_14`) is desired — both options share the **exact same** `sd_dac_top` RTL, level shifters, switch bridge, Class-AB buffer, and Stage-1 `MCAL_1p/n` mux.

---

## 6. Verification Checklist (Pre-Tapeout)

- [x] Digital RTL lint & assertion-checked Verilator regression (`sd_dac_tb` + full 20-test suite).
- [ ] Transistor-level post-layout simulation of `3.3 V` level shifters + BBM pre-driver skew (`< 50 ps` across PVT).
- [ ] Transistor-level Class-AB buffer DC linearity sweep (`0.75–2.55 V` @ `R_SC = 12.5 kΩ`, target `< 0.05 LSB_14` INL) and transient settling (`< 5 ns` to `0.05 LSB_14`).
- [ ] Mixed-signal AMS / SpectreRF transient check of switch bridge + RC filter + buffer ripple and ISI (compare NRZ vs. RZ mode).
- [ ] Parasitic extraction (PEX) check on `Vfilt_p/n` shielding and `VREFP_SD / VREFN_SD` coupling into Stage-1 MDAC references.
