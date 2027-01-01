# GigaSphere Analog Front-End Specification: Polarity-Adaptive S2D 3rd-Order Bessel Anti-Aliasing Filter

**Technology:** TSMC 180 nm RF CMOS (`3.3 V` Thick-Oxide Analog)  
**Project:** GigaSphere (16-Channel `60–65 MS/s` Cryogenic / Commercial Readout ASIC)  
**Baseline Origin:** Adapted from HEPSTER (`~/projects/automation/hepster/docs/afe_csa_bessel_spec.md`)  
**Status:** Specification Complete — Pre-Schematic / Pre-Layout  
**Date:** December 29, 2026  

> **Confidentiality Guardrail:** This specification defines architecture, generic circuit topologies, and electrical targets only. No foundry PDK model parameters, rule decks, techfiles, or raw simulator logs are referenced.

---

## 1. Architectural Decisions

| Area | Specification Decision | Rationale |
| :--- | :--- | :--- |
| **Filter Order & Approximation** | **3rd-order Bessel-Thomson** low-pass anti-aliasing filter (AAF) | Maximally flat group delay preserves detector pulse shape and minimizes ringing/overshoot for timing and energy reconstruction |
| **Signaling & S2D Partition** | **Stage 1:** Single-ended active real pole ($\omega_{p1}$) + dual-polarity baseline normalization (`POL_SEL`). **Stage 2:** Fully differential **Multiple-Feedback (MFB)** complex pole pair ($\omega_{p2}, Q = 0.6910$) performing **single-ended-to-differential (S2D) conversion** | Adapts HEPSTER's S2D MFB architecture directly to GigaSphere's `65 MS/s` differential ADC input while cancelling `HD2`, supply noise, and kickback |
| **Dual-Polarity DC Input Support** | 1-bit SPI `POL_SEL` (`0` = hole / negative-going pulse from **high** DC baseline; `1` = electron / positive-going pulse from **low** DC baseline) | Matches HEPSTER's hole/electron readout: regardless of `POL_SEL`, the ADC always sees a consistent positive-going differential pulse |
| **Programmable Corner Frequency** | 2-bit SPI `AAF_BW[1:0]` controlling switched MIM capacitor banks: **`15, 20 (default), 25, 30 MHz`** (with separate `AAF_BYPASS` bit `AAF_0[5]`) | Tunes aliasing rejection vs. pulse rise-time/group delay across detector topologies and clock rates (`f_s = 60–65 MS/s`) |
| **Output Common-Mode & Range** | Output CM pinned to **`VCMO = 1.675 V`** (`±10 mV`, via CMFB in Stage 2; centered at mid-supply for maximum `0.775 ↔ 2.575 V` headroom); differential output swing `3.60 V_pp,diff` (`±1.80 V`) | Matches `adcpipe_mdac_ota_tierA` native operating point (`V_cm = 1.675 V`) and symmetric `VREFN = 0.775 V` / `VREFP = 2.575 V` headroom |
| **Output Kickback Isolation** | Matched `R_iso = 50 Ω`, `C_3 = 20 pF` per differential leg (`τ = 1.0 ns`) | Absorbs Stage-1 Tier-A (`C_s = 800 fF`) sampling kickback cleanly within `T_s/2 = 7.7 ns` without disturbing the Bessel pole |
| **Operating Temperature** | Commercial (`-40 °C` to `+85 °C`) and Cryogenic (`77 K`) | Consistent with GigaSphere core and dual-reference architecture |

---

## 2. Dual-Polarity Operation (`POL_SEL` SPI Bit)

Following the HEPSTER convention, each channel supports both **hole-collecting** (high DC baseline, negative-going pulse) and **electron-collecting** (low DC baseline, positive-going pulse) CSAs via **`POL_SEL` (`AAF_0[4]`)**.

For GigaSphere's `3.3 V` supply (`0.775 V` = `VREFN`, `2.575 V` = `VREFP`, `1.800 V` unipolar CSA swing — or `0.65 ↔ 2.65 V` if driven by an external `2.0 V`-swing CSA):

| `POL_SEL` | Carrier / Detector Pulse | CSA DC Baseline `V_base` | CSA Active Swing (FS) | Stage-1 Normalization | Stage-2 `V_diff` (Base → Peak) | Output `V_cm` |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| `0` | Hole (negative-going) | High (`2.575 V`, `VREFP`) | `2.575 V → 0.775 V` | `V_norm = V_base,hole − V_csa` | `-1.80 V → +1.80 V` (`3.60 V_pp,diff`) | `1.675 V` |
| `1` | Electron (positive-going) | Low (`0.775 V`, `VREFN`) | `0.775 V → 2.575 V` | `V_norm = V_csa − V_base,elec` | `-1.80 V → +1.80 V` (`3.60 V_pp,diff`) | `1.675 V` |

- **Polarity-adaptive Stage 1:** Analog switches route either `V_base,hole` (high DC) or `V_base,elec` (low DC) as the replica reference to Stage 1's summing/difference input so both carrier polarities produce the same positive-going normalized signal `V_norm` entering the Stage-2 S2D MFB filter.
- **Unipolar-to-bipolar mapping:** Stage 2 applies a differential baseline offset `V_diff,base = -1.80 V` (centered around `VCMI = 1.350 V`) so unipolar CSA pulses occupy the full `[-1.80, +1.80] V` ADC input range (`+6 dB` SNR advantage over single-ended conversion). An optional `AAF_BIPOLAR` bit (`AAF_0[6]`) removes the baseline offset for symmetric bipolar AC/sinewave bench testing.

---

## 3. Exact 3rd-Order Bessel-Thomson Prototype & Anti-Aliasing Rejection

For the normalized 3rd-order Bessel-Thomson denominator $B_3(s) = s^3 + 6s^2 + 15s + 15$ scaled to exact **`-3.01 dB`** at $f_c$ ($\omega_{\text{scale}} = 1.755672$):
- **Stage 1 real pole:** $\omega_{p1} = 1.322676 \cdot (2\pi f_c)$
- **Stage 2 complex pole pair:** $\omega_{p2} = 1.447617 \cdot (2\pi f_c)$, **$Q = 0.691047$**
- **Low-frequency group delay:** $\tau_{g0} = 0.279424 / f_c$

Rejection evaluated at GigaSphere's nominal **`f_s = 65 MS/s`** (`f_Nyq = 32.5 MHz`):

| `AAF_BW[1:0]` | `f_c` (`-3 dB`, MHz) | `f_p1` (MHz) | `f_p2` (MHz) | Group Delay `τ_g0` (ns) | `\|H(32.5 MHz)\|` (dB) | `\|H(f_s − f_c)\|` (dB) | `\|H(65 MHz)\|` (dB) | Recommended Use |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `00` | `15.0` | `19.84` | `21.71` | `18.63` | `-13.61` | `-23.38` | `-29.84` | Best anti-aliasing rejection (`f_s = 65 MS/s`) |
| **`01`** *(default)* | **`20.0`** | **`26.45`** | **`28.95`** | **`13.97`** | **`-8.32`** | **`-14.39`** | **`-22.77`** | **Balanced timing & anti-aliasing** |
| `10` | `25.0` | `33.07` | `36.19` | `11.18` | `-5.31` | `-8.08` | `-17.56` | Fast-pulse waveform readout |
| `11` | `30.0` | `39.68` | `43.43` | `9.31` | `-3.58` | `-4.21` | `-13.61` | Wideband / minimal filtering |

*(Bypass is controlled independently by `AAF_BYPASS`, `AAF_0[5]`.)*

---

## 4. Stage-2 S2D MFB Component Sizing (Baseline `G = 1.8 V/V`)

For the symmetrical differential Multiple-Feedback (MFB) Stage-2 topology with differential gain $G_2 = R_2 / R_1$, equal feedback resistors $R_3 = R_2$, and quality factor $Q = 0.691047$:

$$\omega_{p2} = \frac{1}{R_2 \sqrt{C_1 C_2}}, \qquad Q = \frac{\sqrt{C_1 / C_2}}{2 + 1/G_2}$$

Choosing **$R_1 = 2.5\text{ k}\Omega$**, **$R_2 = R_3 = 4.5\text{ k}\Omega$** (giving $G_2 = 1.8\text{ V/V}$ and $C_1 / C_2 = 3.1188$), and Stage-1 real-pole resistor **$R_{s1} = 2.5\text{ k}\Omega$** doubles the capacitor sizes relative to a `5 kΩ / 9 kΩ` baseline so even `30 MHz` stays well above routing and switch parasitics:

| `AAF_BW[1:0]` | `f_c` (MHz) | Stage-1 `C_s1` (pF @ `2.5 kΩ`) | Stage-2 `C_1` (pF) | Stage-2 `C_2` (pF) |
| :---: | :---: | :---: | :---: | :---: |
| `00` | `15.0` | `3.21` | `2.88` | `0.92` |
| **`01`** *(default)* | **`20.0`** | **`2.41`** | **`2.16`** | **`0.69`** |
| `10` | `25.0` | `1.93` | `1.73` | `0.55` |
| `11` | `30.0` | `1.60` | `1.44` | `0.46` |

*(For reference, with the original `R_s1 = R_1 = 5.0 kΩ, R_2 = R_3 = 9.0 kΩ`, all capacitor values halve to `C_s1 = 1.60 / 1.20 / 0.96 / 0.80 pF`, `C_1 = 1.44 / 1.08 / 0.86 / 0.72 pF`, and `C_2 = 0.46 / 0.35 / 0.28 / 0.23 pF`.)*

> **Implementation note:** Implement each capacitor as a binary-weighted switched MIM array with `3.3 V` low-$R_{\text{on}}$ TGATE switches placed on the low-swing / virtual-ground nodes to preserve `SFDR ≥ 75 dBc`. If higher gain is needed for low-charge sensors, add a `1× / 2× / 4×` gain select (`AAF_GAIN[1:0]`, `AAF_1[1:0]`) in Stage 1 (matching HEPSTER's `HG` option) while keeping Stage 2's MFB gain fixed at `1.8 V/V` so the `Q = 0.6910` capacitor ratio stays invariant.

---

## 5. Electrical Specification Targets (TSMC 180 nm `3.3 V`)

| Parameter | Target / Spec | Units | Notes / Conditions |
| :--- | :---: | :---: | :--- |
| Supply Voltage (`VDDA3P3`) | `3.3 ± 5%` | V | Thick-oxide analog (`≤ 3.4 V` steady SOA) |
| Operating Temperature | `-40 to +85` (comm.) / `77` (cryo) | °C / K | Verify switch $R_{\text{on}}$ and OTA PM at `77 K` |
| Programmable `-3 dB` Cutoff (`f_c`) | `15, 20, 25, 30` (plus bypass) | MHz | `±15%` across RC corners (MIM + rphpoly) |
| Passband Ripple (`f ≤ 0.5·f_c`) | `< 0.1` | dB | Monotonic Bessel roll-off, zero peaking |
| Group-Delay Flatness (`f ≤ f_c`) | `< ±5%` | — | Preserves pulse symmetry for timing |
| Differential DC Gain (`G_diff`) | `1.8` (`±0.2` dB) | V/V | Optional `2×`/`4×` in Stage 1 (`AAF_GAIN[1:0]`) |
| Input Baseline Range (`V_base`) | `0.65 – 0.85` (elec) / `2.50 – 2.70` (hole) | V | Selected via `POL_SEL`; matched to `VREFN`/`VREFP` |
| Output Common-Mode (`V_cm`) | `1.675 ± 0.010` | V | Stage-2 CMFB loop locks to `VCMO` (mid-supply) |
| Differential Output Swing | `3.60` (`±1.80`) | Vpp-diff | Matches GigaSphere ADC full-scale |
| Linearity (`SFDR`, `f_in ≤ 0.5·f_c`, `3.2 Vpp`) | `≥ 75` | dBc | Target `≥ 80 dBc` at `TT 27 °C` |
| Output-Referred Noise (`f_c = 20 MHz`) | `≤ 180` | µV RMS | Well below 14-bit / 12-ENOB ADC noise floor |
| Stage-2 OTA GBW (`f_c = 30 MHz` max) | `≥ 435` (PM `≥ 60°`) | MHz | `~10× f_p2` (`43.4 MHz`); keeps closed-loop pole error `< 5%` |
| Output Isolation (`R_iso`, `C_3`) | `50 Ω, 20 pF` per leg | — | `τ = 1.0 ns`; fast MDAC settling |
| Static Power / Channel (`3.3 V`) | `≤ 2.5` (nom. `~1.5–2.0`) | mW/ch | `< 5 µW` when `AAF_PD = 1` |

---

## 6. SPI Register Allocation (`AAF_0` / `AAF_1`, Renamed from Legacy `SHA_0` / `SHA_1`)

Because GigaSphere's pipelined ADC is SHA-less, legacy unused registers `SHA_0` (`13'h1001`) and `SHA_1` (`13'h1002`) are renamed to **`AAF_0`** and **`AAF_1`** in `src/config/config_word_defs.sv` and `src/config/regfile.sv`:

| Reg (Dec / Hex) | Name | Bits | Default | Field & Description |
| :---: | :--- | :---: | :---: | :--- |
| `1` / `13'h1001` | `AAF_0` | `[1:0]` | `2'b01` | `AAF_BW[1:0]`: `00`=15, `01`=20 (default), `10`=25, `11`=30 MHz. |
| | | `[2]` | `1'b0` | `AAF_BW_RSVD`: reserved (`0`; preserves `[6:3]` bit positions). |
| | | `[3]` | `1'b0` | `AAF_PD`: `1` = power down AAF & place outputs in Hi-Z/VCMI. |
| | | `[4]` | `1'b0` | `POL_SEL`: `0` = hole (high DC base `VREFP`), `1` = electron (low DC base `VREFN`). |
| | | `[5]` | `1'b0` | `AAF_BYPASS`: `1` = hard bypass around Stage 1 & Stage 2 for direct ADC test. |
| | | `[6]` | `1'b0` | `AAF_BIPOLAR`: `1` = disable `-1.80 V` unipolar baseline offset (for symmetric AC test). |
| | | `[7]` | `1'b0` | `AAF_RSVD`: reserved (`0`). |
| `2` / `13'h1002` | `AAF_1` | `[1:0]` | `2'b00` | `AAF_GAIN[1:0]`: Stage-1 gain (`00`=1×, `01`=2×, `10`=4×, `11`=8×). |
| | | `[7:2]` | `6'b000000` | `AAF_OFFSET_TRIM[5:0]`: optional baseline offset trim around `V_base`. |

---

## 7. Verification Plan (Before Layout)

1. **AC Transfer Function & Corner Sweep:** Verify `-3 dB` cutoff across all 4 `AAF_BW[1:0]` settings (`15, 20, 25, 30 MHz`), `Q = 0.691` (no peaking), group-delay flatness, and stopband attenuation at `32.5 MHz` / `f_s − f_c` / `65 MHz` across `TT/SS/FF/SF/FS` (`-40..+85 °C` and `77 K`).
2. **Dual-Polarity Transient Shaping:** Pulse Stage 1 with both hole (`2.575 → 0.775 V`, `POL_SEL = 0`) and electron (`0.775 → 2.575 V`, `POL_SEL = 1`) inputs; confirm Stage 2 always produces `-1.80 V → +1.80 V` differential with `V_cm = 1.350 V ± 10 mV`.
3. **Linearity, Noise & Power:** Two-tone / coherent sine FFT (`SFDR ≥ 75 dBc` up to `3.2 V_pp,diff`), integrated output noise (`≤ 180 µV RMS` at `20 MHz`), static power (`≤ 2.5 mW/ch`), and `AAF_PD = 1` leakage (`< 5 µW/ch`).
4. **MDAC Interface & Kickback:** Co-simulate `bessel_s2d` driving `adcpipe_stage_cal_1` (`C_s = 800 fF` bootstrapped sampling) at `65 MS/s` to confirm `R_iso = 50 Ω, C_3 = 20 pF` settles to `< LSB/2` within `T_s/2`.
5. **RNM Update:** Update `gigasphere/testbench/analog_core/bessel_s2d.sv` from 4th-order fixed `20 MHz` to match this 3rd-order programmable `AAF_BW[1:0]` (`15–30 MHz`) + `POL_SEL` + `VCMI = 1.350 V` spec.
