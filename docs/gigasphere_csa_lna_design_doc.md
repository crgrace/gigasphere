# GigaSphere Linear 2-Stage Charge-Sensitive Amplifier (CSA / LNA) — Analog Design Hand-Off Document

**Document Type:** Analog Designer Hand-Off Specification & Implementation Guide  
**Technology:** TSMC 180 nm RF CMOS (`3.3 V` Thick-Oxide Analog, `nmos3v_mis` / `pmos3v_mis`, `mimcap_2p0_mis`, `rphpoly_mis`)  
**Project:** GigaSphere (16-Channel `60–65 MS/s` Cryogenic `77 K` & Commercial `-40 °C..+85 °C` Readout ASIC)  
**Target Cell Name:** `gigasphere_cg/csa_lna_3p3` (Testbench: `gigasphere_tb/csa_lna_3p3_tb`)  
**Interfaces:** Detector Pad `QIN[k]`, External Feedback Pad `RF_FB[k]`, 3rd-Order Bessel S2D MFB AAF (`docs/gigasphere_bessel_aaf_spec.md`), 18-Stage Hybrid Pipelined ADC  
**Date:** December 29, 2026  

> **Confidentiality Guardrail:** All sizing values below are **first-principles pre-simulation starting points** derived from generic 180 nm thick-oxide CMOS physics. No foundry PDK model parameters, rule decks, techfiles, or raw simulator logs are included. Verify and re-center every device in Spectre across `TT/SS/FF/SF/FS` (`-40 °C..+85 °C` and `77 K`).

---

## 1. Executive Summary & System Context

This document specifies a **new, highly linear, 2-stage Charge-Sensitive Amplifier (CSA / LNA)** replacing the legacy GigaSphere CSA macro, which does not meet linearity and exponential-decay requirements when paired with the `15–30 MHz` 3rd-order Bessel S2D MFB AAF and `65 MS/s` 18-stage hybrid pipelined ADC.

### Hard System Requirements
- **Detector capacitance:** `C_det = 10–40 pF` (`30 pF` nominal; design must remain stable down to `10 pF`).
- **Charge range / feedback cap:** `C_f,tot = 150 fF` nominal (`Q_FS = 270 fC` at `1.80 V` unipolar swing); optional trim `100 / 150 / 200 fF`.
- **Exact exponential decay (`τ_f = 10–50 µs`):** **NO Krummenacher / triode-FET feedback.** Must use a pure passive feedback resistor **`R_f`** via a **dedicated per-channel `RF_FB[k]` bondpad** (see §4 for distributed-RC proof showing on-chip `rphpoly` fails by `5.6×–62.5×`).
- **Dual polarity (`POL_SEL`):** Supports both **hole** (`POL_SEL = 0`, baseline `2.575 V → 0.775 V`) and **electron** (`POL_SEL = 1`, baseline `0.775 V → 2.575 V`) readout with `1.80 V` unipolar swing driving the AAF's `R_1 = 2.5 kΩ` input resistor.
- **Noise target:** **`≤ 200 e⁻ RMS` at `C_det = 30 pF` after digital CR-RC / trapezoidal shaping** (`τ_shape ≥ 0.5 µs` at `77 K`, `τ_shape ≥ 2.0 µs` at `300 K`). See §7 for full wideband-vs-shaped analysis.
- **Linearity:** **`SFDR ≥ 80 dBc` (`HD3 < -85 dBc`)** across the full `1.80 V` output swing so the CSA does not limit the AAF or 14-bit calibrated ADC.
- **Operating temperatures:** Commercial (`-40 °C` to `+85 °C`) and Cryogenic (`77 K`).

```mermaid
flowchart LR
    QIN["QIN[k] Pad\n(C_det = 10-40 pF)"] --> SN["Summing Node\n(Virtual Ground)"]
    RF_EXT["External SMD R_f\n(66.7-333 MOhm, 0201)\nvia RF_FB[k] Pad"] -.-> SN
    CF["MIM C_f Array\n(100/150/200 fF)\n+ RST_CSA Switch"] -.-> SN
    SN --> STG1["Stage 1:\nGain-Boosted\nFolded-Cascode\n(3.3V PMOS In, gm=20mS)"]
    STG1 -->|"C_nd ~ 220 fF\n(dominant pole)"| STG2["Stage 2:\nClass-AB Super Source\nFollower (SSF)\n(I_q=0.8mA, r_o<5 Ohm)"]
    STG2 --> RF_EXT
    STG2 --> CF
    STG2 -->|"CSA_OUT[k]\n1.80 V swing\n(2.575 <-> 0.775 V)"| AAF["3rd-Order Bessel\nS2D MFB AAF\n(R1=2.5k, 15-30 MHz)"]
    AAF -->|"3.60 Vpp,diff\nV_cm=1.350 V"| ADC["18-Stage Hybrid\nPipelined ADC\n(65 MS/s, 14b)"]
```

---

## 2. Pin List & Block Interface (`gigasphere_cg/csa_lna_3p3`)

Follow `schematic_conventions.md` (`0.0625` grid, `iopin` rails, **no globals or inherited connections**, 4-terminal `nmos3v_mis`/`pmos3v_mis` with explicit bulk stubs):

| Pin Name | Direction | Domain / Level | Description |
| :--- | :---: | :---: | :--- |
| `vdda3p3` | `iopin` | `3.3 V` analog | Thick-oxide analog supply (`3.135–3.40 V`, SOA `≤ 3.4 V` steady) |
| `vssa` | `iopin` | `0.0 V` | Analog ground & substrate reference |
| `qin` | `input` | High-Z summing node | Detector bondpad (`C_det = 10–40 pF`, ESD diode-limited `C_pad ≤ 1 pF`) |
| `rf_fb` | `iopin` | Analog feedback | Dedicated per-channel pad for external SMD `R_f` (`66.7–333 MΩ`) |
| `csa_out` | `output` | `0.775–2.575 V` | Low-Z output driving Bessel AAF Stage-1 (`R_1 = 2.5 kΩ`) + `C_f` |
| `v_ref_pol` | `input` | `0.775 V` or `2.575 V` | Selected DC input/baseline reference via `POL_SEL` (`V_base` replica) |
| `ibias_50u` | `input` | `50 µA` current ref | Master bias current from `ibias_top_3p3` (locally mirrored to all legs) |
| `cf_sel<1:0>` | `input` | `3.3 V` digital | Feedback cap trim (`00`=100 fF, `01`=150 fF nom, `10`=200 fF, `11`=rsvd) |
| `rst_csa` | `input` | `3.3 V` digital | Active-high fast reset across `C_f` (overload recovery / bench test) |
| `pd` | `input` | `3.3 V` digital | Active-high power-down (`< 5 µW` leakage) |
| `vmon_tap` | `output` | Analog test | Buffered/Kelvin tap to `amux_ch_slice` (optional `PAD_VMON` check) |

---

## 3. Circuit Architecture: Gain-Boosted Folded-Cascode + Class-AB SSF

### 3.1 Why This Topology Beats a Miller-Compensated 2-Stage Op-Amp
- **Miller-compensated 2-stage op-amp (`C_c ≥ 0.5 pF`):** At `C_det = 30 pF` and `C_f = 150 fF` (`1/β = 274`), achieving `f_-3dB = 50 MHz` requires **`g_m1 ≥ 43 mS`** (`> 13 mW` in Stage 1 alone).
- **Gain-boosted folded-cascode + Class-AB SSF:** The single dominant pole sits at the high-impedance cascode node (`C_nd ≈ 220 fF`), isolated from the AAF's `R_1 = 2.5 kΩ` load by the SSF. Only **`g_m1 = 20 mS`** (`1.80 mA`) is needed to reach **`f_-3dB = 52.7 MHz` (`30 pF`)** / **`42.4 MHz` (`40 pF`)**, while local gain-boost amps (`2 × 50 µA`) raise `A_OL` to **`≥ 100 dB`**.

### 3.2 Conceptual Signal Path
1. **Input Device (`M1`, thick-oxide `3.3 V` PMOS):** Single-ended common-source input (or differential pair with non-inverting gate tied to a clean quiet `V_bias_in` / `POL_SEL` DC reference for easier baseline control and CMRR — *recommended* if `≤ 3 dB` thermal noise penalty is acceptable; for **lowest ENC**, use a **single-ended PMOS input** biased with a dedicated low-noise well tied to source to eliminate body effect and reduce `1/f` noise).
2. **Folded-Cascode Branch (`M2` NMOS current sink, `M3` NMOS cascode, `M4`/`M5` PMOS cascode current-mirror load):** Carries **`I_casc = 0.45 mA`** (`25%` of `I_D1`), maximizing output-node swing and keeping `C_nd` low (`~220 fF`).
3. **Gain-Boosting Auxiliary Amps (`A_bn`, `A_bp`):** Simple single-stage `5T` OTAs (`50–100 µA` each) regulating the gate of `M3` (NMOS cascode) and `M5` (PMOS cascode). Boosts `r_out` by `~30–40 dB`, lifting total `A_OL` from `~65 dB` to **`100–115 dB`**. Keep auxiliary amp GBW `< f_p2 / 2` (and `> f_p1 × 2`, ~`5–30 MHz`) to avoid gain-boost doublet settling tails!
4. **Stage 2: Class-AB Super Source Follower (`M_SSF`, `M_FB`, `M_AB`):**
   - **Critical load check:** At full `1.80 V` swing across the AAF's **`R_1 = 2.5 kΩ`** input resistor, peak DC load current is **`I_Rload = 1.80 / 2500 = 0.72 mA`**.
   - A pure Class-A SF with `I_q = 0.80 mA` would nearly starve at peak swing. Use a **Class-AB Super Source Follower** (`I_q = 0.80 mA`, **peak sourcing/sinking `≥ 2.5 mA`**) so `r_o < 5 Ω` and distortion remains negligible across the entire `0.775 ↔ 2.575 V` range.
5. **High-Impedance Feedback & Fast Reset:**
   - On-chip MIM capacitor array `C_f` (`50 / 100 / 150 fF` selectable units; budget `~50 fF` external `R_f` shunt cap to achieve `100 / 150 / 200 fF` total).
   - Minimum-size, low-leakage `3.3 V` NMOS/TGATE reset switch `M_RST` in parallel with `C_f` (`rst_csa = 0` in normal acquisition).

### 3.3 Initial Pre-Simulation Device Sizing Starting Points (`VDDA3P3 = 3.3 V`)

> [!NOTE]
> Verify all `W / L / nf / m` values in Spectre with `tsmc18rf` CDF callbacks (`simM = fingers * m`). The large input PMOS (`W ≈ 1000 µm, L = 0.50 µm`) gives `C_gs ≈ 1.7 pF` — well below the classic `C_det / 3 ≈ 10 pF` upper limit — which **lowers `C_tot` from `41 pF` to `~33 pF`** and gives `~25%` better `ENC` and `1/β` margin!

| Device | Type (`3.3 V` Thick-Ox) | Role | Starting `W / L` (`µm`) | `nf × m` | `I_D` | Target Metric / Note |
| :--- | :--- | :--- | :---: | :---: | :---: | :--- |
| `M1` | `pmos3v_mis` (isolated N-well → source) | Input transconductor | `1000 / 0.50` | `50 × 10` (`2 µm`/f) | `1.80 mA` | `g_m1 ≈ 20 mS`, `V_OV ≈ 0.18 V`, low `1/f`, `C_gs ≈ 1.7 pF` |
| `M_T` | `pmos3v_mis` | Input current source (top) | `240 / 1.0` | `20 × 6` | `1.80 mA` | High `r_o`, `V_OV ≈ 0.25 V` (headroom check!) |
| `M2` | `nmos3v_mis` | Folded-cascode bottom sink | `120 / 1.0` | `12 × 5` | `2.25 mA` | Carries `I_D1 + I_casc = 1.80 + 0.45 mA` |
| `M3` | `nmos3v_mis` | NMOS folded cascode | `60 / 0.50` | `12 × 2` | `0.45 mA` | Gate driven by `A_bn` boost amp |
| `M4` | `pmos3v_mis` | PMOS top load current source | `120 / 1.0` | `12 × 5` | `0.45 mA` | Matched to `M_T` bias |
| `M5` | `pmos3v_mis` | PMOS folded cascode | `80 / 0.50` | `16 × 2` | `0.45 mA` | Gate driven by `A_bp` boost amp |
| `A_bn, A_bp` | `5T` OTA (`nmos3v`/`pmos3v`) | Gain-boost auxiliary amps | `L = 0.50–1.0` | — | `2 × 100 µA` | `A_boost ≈ 35–40 dB`, GBW `~10–25 MHz` |
| `M_SSF` | `nmos3v_mis` (or `pmos3v_mis`) | Class-AB SSF output device | `160 / 0.35` | `16 × 5` | `0.80 mA` q | Peak `≥ 2.5 mA` for `R_1 = 2.5 kΩ` AAF load |
| `M_RST` | `nmos3v_mis` (low-leakage) | Fast reset across `C_f` | `1.0 / 0.50` | `1 × 1` | `0` (off) | Keep `C_gd` small (`< 1 fF`); dummy switch optional |
| `C_f` bank | `mimcap_2p0_mis` | Feedback integration cap | `50 / 100 / 150 fF` | — | — | Budget `~50 fF` external `R_f` shunt cap |

---

## 4. Feedback Resistor (`R_f`): Why External Per-Channel Is Mandatory

For pure exponential decay **`τ_f = 10–50 µs`** at `C_f = 100–200 fF`, **`R_f = 50–500 MΩ`**. Using generic 180 nm high-resistance poly (`R_sh ≈ 1 kΩ/sq`, `W = 0.5 µm` min width, `C_sub ≈ 50 aF/µm²`):

| `C_f` (fF) | `τ_f` (µs) | Required `R_f` (MΩ) | On-Chip Length (mm) | On-Chip Area (µm²) | Distributed `C_dist` (pF) | Parasitic `R_f · C_dist` (µs) | Verdict |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `100` | `10` | `100.0` | `50.0` | `25,000` | `1.25` | `125` | **Fails (12.5× too slow)** |
| `100` | `20` | `200.0` | `100.0` | `50,000` | `2.50` | `500` | **Fails (25× too slow)** |
| `100` | `50` | `500.0` | `250.0` | `125,000` | `6.25` | `3,125` | **Fails (62.5× too slow)** |
| **`150`** | **`10`** | **`66.7`** | **`33.3`** | **`16,667`** | **`0.83`** | **`56`** | **Fails (5.6× too slow)** |
| **`150`** | **`20`** | **`133.3`** | **`66.7`** | **`33,333`** | **`1.67`** | **`222`** | **Fails (11× too slow)** |
| **`150`** | **`50`** | **`333.3`** | **`166.7`** | **`83,333`** | **`4.17`** | **`1,389`** | **Fails (28× too slow)** |
| `200` | `10` | `50.0` | `25.0` | `12,500` | `0.62` | `31` | **Fails (3.1× too slow)** |
| `200` | `20` | `100.0` | `50.0` | `25,000` | `1.25` | `125` | **Fails (6.3× too slow)** |
| `200` | `50` | `250.0` | `125.0` | `62,500` | `3.12` | `781` | **Fails (15.6× too slow)** |

### PCB & Pad Implementation Guide for `RF_FB[k]`
1. **External part:** Use a small, low-capacitance **`0201` or `0402` thick-film / thin-film SMD resistor** (e.g., **`100 MΩ ± 1%`**, giving `τ_f = 15 µs` at `C_f = 150 fF`, cryo-qualified for `77 K` drift/tolerance — note thick-film value shift at `77 K` is typically `+2% to +15%`).
2. **Shunt capacitance control:** Typical `0201`/`0402` + pad parasitic shunt capacitance is **`50–100 fF`**. Place the resistor immediately adjacent to the die/bondpad with **ground-plane cut-out underneath the resistor body** and a clean guard trace around `QIN[k]`.
3. **Wirebond isolation:** Route `RF_FB[k]` and `QIN[k]` on adjacent pads (short bondwire loop), separated from `VDDA3P3`, `CLK`, and `LVDS` pads by quiet `VSSA` guard pads.

---

## 5. Dual-Polarity (`POL_SEL`) & Headroom Check (`VDDA3P3 = 3.135–3.40 V`)

| `POL_SEL` | Carrier | `V_out` Baseline | `V_out` Full-Scale Peak | Headroom to `VSSA` / `VDDA3P3` (Nom `3.3 V`) | Headroom @ `VDDA3P3 = 3.135 V` |
| :---: | :--- | :---: | :---: | :---: | :---: |
| **`0`** | Hole (neg-going) | `2.575 V` (`VREFP`) | `0.775 V` (`VREFN`) | `0.725 V` top / `0.775 V` bot | `0.560 V` top / `0.775 V` bot |
| **`1`** | Electron (pos-going) | `0.775 V` (`VREFN`) | `2.575 V` (`VREFP`) | `0.775 V` bot / `0.725 V` top | `0.775 V` bot / `0.560 V` top |

- **Watch `V_out` headroom at `SS_85C` (`3.135 V`):** With only **`0.560 V`** headroom at the top rail (`2.575 V`), Stage 1's cascode node (`V_nd`) and Stage 2's Class-AB SSF output must keep `V_OV` compact (`≤ 0.20 V` on `M4/M5`, and note an NMOS SSF drops `V_GS` below `V_nd`, which requires `V_nd ≈ 2.575 + V_GS,n ≈ 3.2 V` — **too tight!**).
  - **Design instruction:** Either use a **PMOS-input / flipped-polarity Class-AB SSF** (or **push-pull rail-to-rail Class-AB output buffer** similar to `testbuf_rr_ab_3p3`) so the output comfortably reaches **`2.575 V` at `3.135 V` supply** without pushing `M4/M5` into triode! Verify `dcOp` saturation margins at `V_out = 0.775 V` and `2.575 V` across all corners.

---

## 6. Bandwidth, Loop Gain, Stability & Slew Rate (`C_det = 10–40 pF`)

Assuming `C_in = 10 pF` conservative budget (`~1.7–3 pF` actual `C_gs` + routing gives extra margin), `C_pad = 1 pF`, `C_f = 150 fF`, `C_nd = 220 fF`, `g_m1 = 20 mS`, `A_OL = 100 dB`, and non-dominant pole `f_p2 = 280 MHz`:

| `C_det` (pF) | `1/β` | DC Loop Gain `T_0` | `f_-3dB` (MHz) | `τ_rise` (ns) | `t_10–90%` (ns) | Phase Margin (°) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `10` *(min)* | `141.0` | `709 (57.0 dB)` | `102.6` | `1.55` | `3.41` | `69.9°` |
| `20` | `207.7` | `482 (53.7 dB)` | `69.7` | `2.28` | `5.03` | `76.0°` |
| **`30`** *(nom)* | **`274.3`** | **`365 (51.2 dB)`** | **`52.7`** | **`3.02`** | **`6.64`** | **`79.3°`** |
| `40` *(max)* | `341.0` | `293 (49.3 dB)` | `42.4` | `3.75` | `8.25` | `81.4°` |

- **Slew rate:**
  - Stage 1 cascode node: `SR_1 = I_casc / C_nd = 0.45 mA / 220 fF = 2,045 V/µs` (**`0.88 ns`** for full `1.80 V` step — completely non-slewing!).
  - Stage 2 output into AAF (`R_1 = 2.5 kΩ`, `C_L ≈ 1 pF`): peak DC current `0.72 mA`; Class-AB peak `≥ 2.5 mA` gives `SR_2 ≥ 2,500 V/µs`.

---

## 7. Noise Analysis: Raw Wideband vs. Shaped Spectroscopy (`ENC`)

### 7.1 Raw Wideband Noise Inside the AAF Passband (`ENBW = 1.0736 · f_c`, `C_tot = 41.15 pF`, `g_m1 = 18 mS`, `R_f = 100 MΩ`)

| Temp | `f_c` (MHz) | `ENBW` (MHz) | `ENC_s` (`30 pF`, e⁻) | `ENC_s` (`40 pF`, e⁻) | `ENC_Rf` (e⁻) | `V_out,n` (`30 pF`, µV RMS) | SNR (`30 pF`, dB) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`300 K`** | `15` | `16.10` | `938` | `1,166` | `220` | `1,002` | `62.1` |
| **`300 K`** | **`20`** *(def)* | **`21.47`** | **`1,083`** | **`1,346`** | **`220`** | **`1,157`** | **`60.8`** |
| **`300 K`** | `25` | `26.84` | `1,211` | `1,505` | `220` | `1,294` | `59.9` |
| **`300 K`** | `30` | `32.21` | `1,327` | `1,649` | `220` | `1,417` | `59.1` |
| **`77 K`** | `15` | `16.10` | `475` | `591` | `111` | `508` | `68.0` |
| **`77 K`** | **`20`** *(def)* | **`21.47`** | **`549`** | **`682`** | **`111`** | **`586`** | **`66.7`** |
| **`77 K`** | `25` | `26.84` | `614` | `763` | `111` | `655` | `65.8` |
| **`77 K`** | `30` | `32.21` | `672` | `835` | `111` | `718` | `65.0` |

### 7.2 Why `200 e⁻ RMS` Is Achieved via Digital Shaping (Not Raw Wideband)
Hitting `200 e⁻ RMS` *raw* inside `f_c = 20 MHz` would require **`g_m1 = 528 mS` (`145 mW/ch`!) at `300 K`** or **`g_m1 = 136 mS` (`37 mW/ch`!) at `77 K`** in the input device alone. With standard **digital CR-RC / trapezoidal shaping** after the ADC, our `18–20 mS` (`10.7 mW/ch`) design beats `200 e⁻ RMS` easily:

| Digital Shaping `τ_shape` (µs) | `ENC_tot` @ **`77 K`** (`e⁻ RMS`) | `ENC_tot` @ **`300 K`** (`e⁻ RMS`) |
| :---: | :---: | :---: |
| `0.1` | `360` | `711` |
| `0.2` | `255` | `504` |
| **`0.5`** | **`163`** | `322` |
| **`1.0`** | **`120`** | `238` |
| **`2.0`** | **`98`** | **`193`** |

*(With actual `C_gs ≈ 1.7 pF` instead of the conservative `10 pF` budget, `C_tot` drops to `~33 pF`, improving every `ENC` figure above by an additional **`~20%`**. Remember to verify `1/f` noise in Spectre — thick-oxide PMOS at `L = 0.50 µm` keeps the flicker corner low.)*

---

## 8. Power Budget (`VDDA3P3 = 3.3 V`)

| Sub-Block | Current / Ch | Power / Ch (mW) | 16-Ch Total (mW) |
| :--- | :---: | :---: | :---: |
| PMOS Input Stage (`M1`, `g_m1 ≈ 20 mS`) | `1.80 mA` | `5.94` | `95.0` |
| Folded-Cascode Leg (`M3`–`M5`) | `0.45 mA` | `1.49` | `23.8` |
| Gain-Boost Auxiliary Amps (`A_bn, A_bp`) | `0.20 mA` | `0.66` | `10.6` |
| Class-AB SSF / Output Buffer | `0.80 mA` | `2.64` | `42.2` |
| **CSA / LNA Total** | **`3.25 mA`** | **`10.73`** | **`171.6`** |

Full channel estimate: **`10.7 mW` (CSA) + `≤ 2.5 mW` (AAF) + `37.2 mW` (ADC incl. clock) ≈ `50.4 mW/ch`**.

---

## 9. Layout & Signal-Integrity Guidelines
1. **Ultra-low-leakage summing node (`qin`, `rf_fb`):** Surround `qin` and `rf_fb` metal with a dedicated quiet shield/guard ring; keep over-top routing strictly zero (avoid digital clocks or `csa_out` crossing over `qin` to prevent parasitic `C_f` inflation!).
2. **Input device (`M1`):** Lay out as multi-finger interdigitated array with **2 dummy fingers per side**, local well tie connected to source (if isolated N-well) or clean `vdda3p3` substrate contact ring.
3. **`C_f` MIM array:** Keep `TOP` plate on `csa_out` (low-Z driven node) and `BOT` plate on `qin` (or verify lowest substrate coupling per PDK) to minimize parasitic loading on the summing node.
4. **Wide metal / electromigration:** `M1` / `M2` / `M_T` carry `1.8–2.25 mA` continuously — size metal widths and via arrays accordingly.
5. **Channel-to-channel isolation:** Place double guard rings between adjacent CSAs and route `vdda3p3` / `vssa` as star/low-IR trunks from the pad ring.

---

## 10. Spectre Verification Checklist & Acceptance Criteria

Run across **`TT_27C`, `SS_85C (3.135 V)`, `FF_m40C (3.40 V)`, `FS_27C`, `SF_27C`**, and **`TT_77K (-200 °C)`** for `C_det = 10, 20, 30, 40 pF`:

| Test | Analysis | Acceptance Criterion |
| :--- | :---: | :--- |
| DC Operating Point | `dcOp` | All core FETs in `SAT` (`V_DS - V_DSAT ≥ 50 mV`) at both `V_out = 0.775 V` and `2.575 V` |
| Open-Loop Gain & Poles | `ac` + `stb` | `A_OL ≥ 100 dB`, `f_-3dB ≥ 42 MHz` (`40 pF`), **`PM ≥ 65°`** (`10–40 pF`) |
| Gain-Boost Doublet Check | `tran` step | Clean single-pole exponential rise/settling; zero slow doublet tail (`< 0.1%` error at `50 ns`) |
| Exponential Decay Purity | `tran` (`R_f = 100 MΩ`) | Fit `V(t) = V_0 · exp(-t / τ_f)` over `0.1–50 µs`; residual `< 0.1%` of `Q_FS` |
| Linearity / `HD3` | `tran` + FFT / multi-amplitude step | `INL < 0.02%` (`±1.80 V` swing); `SFDR ≥ 80 dBc` (`HD3 < -85 dBc`) |
| Thermal & `1/f` Noise | `noise` | `e_n ≤ 1.0 nV/√Hz` (`300 K`) / `≤ 0.5 nV/√Hz` (`77 K`); shaped `ENC ≤ 200 e⁻` @ `30 pF, 1 µs` (`77 K`) |
| Full-Chain Co-Simulation | `tran` | Cascade `csa_lna_3p3` → Bessel S2D MFB AAF → `adcpipe_stage_cal_1` (`65 MS/s`); verify no clipping, ringing, or kickback |
| Power-Down Leakage | `dcOp` (`pd = 1`) | Static current `< 1.5 µA/ch` (`< 5 µW/ch`) |
