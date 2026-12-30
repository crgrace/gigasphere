# GigaSphere Analog Front-End Specification: Linear 2-Stage Charge-Sensitive Amplifier (CSA / LNA)

**Technology:** TSMC 180 nm RF CMOS (`3.3 V` Thick-Oxide Analog)  
**Project:** GigaSphere (16-Channel `60–65 MS/s` Cryogenic / Commercial Readout ASIC)  
**Interfaces With:** Polarity-Adaptive 3rd-Order Bessel S2D MFB AAF (`docs/gigasphere_bessel_aaf_spec.md`) & 18-Stage Hybrid Pipelined ADC  
**Status:** Architecture & Sizing Spec Complete — Pre-Schematic / Pre-Layout  
**Date:** December 29, 2026  

> **Confidentiality Guardrail:** This specification defines architecture, generic circuit topologies, first-principles sizing, and electrical targets only. No foundry PDK model parameters, rule decks, techfiles, or raw simulator logs are referenced.

---

## 1. Architectural Decisions

| Area | Specification Decision | Rationale |
| :--- | :--- | :--- |
| **Topology (2-Stage Linear CSA)** | **Stage 1:** Gain-boosted **Folded-Cascode** (thick-oxide `3.3 V` PMOS input, `g_m1 ≈ 20 mS`, `I_D1 = 1.8 mA`). **Stage 2:** Class-AB **Super Source Follower (SSF)** output buffer (`I_SSF = 0.8 mA`) | Delivers `A_OL = 100–115 dB` (`T_0 = 49–57 dB` at `C_det = 10–40 pF`), single dominant pole at the cascode node (`C_nd ≈ 220 fF`), low output impedance (`r_o < 5 Ω`) to drive the AAF's `R_1 = 2.5 kΩ` input, and `> 12`-bit linearity across the full `1.80 V` swing |
| **Detector Capacitance (`C_det`)** | **`10–40 pF`** (`30 pF` nominal) | Includes 33% margin above the `30 pF` nominal detector; stability verified down to `10 pF` |
| **Feedback Capacitor (`C_f`)** | **`150 fF` nominal** (`Q_FS = 270 fC` @ `1.80 V`); optional switched trim **`100 / 150 / 200 fF`** (`180–360 fC`) | Matches `csa.sv` (`108 fF` baseline) while keeping `1/β = 274` at `30 pF` and reducing sensitivity to external `R_f` parasitic shunt capacitance |
| **Exponential Decay (`τ_f`)** | **Pure passive resistor `R_f`** — **NO Krummenacher / triode reset** — targeting **`τ_f = 10–50 µs`** (`R_f = 66.7–333 MΩ` @ `150 fF`) | Guarantees exact, signal-independent exponential decay required for downstream pole-zero cancellation and energy reconstruction |
| **External `R_f` Pin per Channel** | **Dedicated `RF_FB[k]` bondpad per channel** for external SMD resistor (`0201`/`0402`, e.g., `100 MΩ` → `τ_f = 15 µs`) + on-chip `RST_CSA` fast-reset switch | On-chip `rphpoly` fails catastrophically due to distributed substrate capacitance (see §2) |
| **Dual-Polarity Support** | Thick-oxide `3.3 V` PMOS input stage; DC output baseline **`2.575 V`** (hole, `POL_SEL = 0`) or **`0.775 V`** (electron, `POL_SEL = 1`), **`1.80 V` unipolar swing** | Aligns directly with `VREFP`/`VREFN` and the Stage-2 S2D MFB AAF (`G_2 = 1.8 V/V` → `±1.80 V` / `3.60 V_pp,diff` at the ADC) |
| **Operating Temperature** | Commercial (`-40 °C` to `+85 °C`) and Cryogenic (`77 K`) | Noise improves by `~2×` (`+6 dB` SNR) at `77 K` |

### Why Gain-Boosted Folded-Cascode + SSF (vs. Miller-Compensated 2-Stage)?
- With a Miller-compensated 2-stage op-amp (`C_c ≥ 0.5 pF`), achieving `f_-3dB = 50 MHz` at `1/β = 274` (`C_det = 30 pF`) requires **`g_m1 ≥ 43 mS`** (`> 13 mW` in Stage 1 alone).
- With a **Gain-Boosted Folded-Cascode + SSF**, the dominant high-impedance node (`C_nd ≈ 220 fF`) is decoupled from the `2.5 kΩ` AAF load by the SSF buffer. Only **`g_m1 = 20 mS`** (`1.8 mA`) is needed to achieve **`f_-3dB = 52.7 MHz` at `30 pF`** (`42.4 MHz` at `40 pF`), while local auxiliary gain-boost amps (`2 × 50 µA`) lift `A_OL` to **`≥ 100 dB`** for ultra-low distortion (`HD3 < -85 dBc`).

---

## 2. External vs. On-Chip Feedback Resistor (`R_f`) Analysis

Using generic 180 nm high-resistance poly parameters (`R_sh ≈ 1 kΩ/sq`, `W = 0.5 µm` minimum width, substrate capacitance `C_sub ≈ 50 aF/µm²`):

| `C_f` (fF) | Target `τ_f` (µs) | Required `R_f` (MΩ) | On-Chip Length (mm) | On-Chip Area (µm²) | Distributed `C_dist` (pF) | Parasitic `R_f · C_dist` (µs) | Verdict |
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

**Decision:** Place a **dedicated `RF_FB[k]` feedback pad per channel** to mount a low-parasitic external SMD resistor (`0201` / `0402` thick-film or thin-film, e.g., **`100 MΩ`** for `τ_f = 15 µs` at `C_f = 150 fF`) directly between `CSA_OUT[k]` (or `RF_FB[k]`) and `QIN[k]`.
- **Shunt capacitance budgeting:** Budget `C_par,ext ≈ 50–100 fF` across the external resistor body and bondpads, and size on-chip MIM `C_f,int` accordingly (e.g., `C_f,int = 100 fF` + `50 fF` external ≈ `150 fF` total, or provide `50 / 100 / 150 fF` trim options).
- **On-chip overload recovery / test hook:** Include a minimum-leakage `3.3 V` reset switch (`RST_CSA`, off in normal operation) across `C_f` for fast baseline recovery after saturation or during AAF/ADC bench bring-up.

---

## 3. Closed-Loop Bandwidth, Loop Gain & Stability (`C_det = 10–40 pF`)

Assuming `C_in = 10 pF` (PMOS input gate cap, near optimal noise match `C_det/3`), `C_pad = 1 pF` (bondpad + ESD), `C_f = 150 fF`, `C_nd = 220 fF`, `g_m1 = 20 mS`, `A_OL = 100 dB` (`10^5 V/V`), and non-dominant pole `f_p2 = 280 MHz`:

| `C_det` (pF) | `1/β` | DC Loop Gain `T_0` | Closed-Loop `f_-3dB` (MHz) | `τ_rise` (ns) | `t_10–90%` (ns) | Phase Margin (°) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `10` *(min)* | `141.0` | `709 (57.0 dB)` | `102.6` | `1.55` | `3.41` | `69.9°` |
| `20` | `207.7` | `482 (53.7 dB)` | `69.7` | `2.28` | `5.03` | `76.0°` |
| **`30`** *(nom)* | **`274.3`** | **`365 (51.2 dB)`** | **`52.7`** | **`3.02`** | **`6.64`** | **`79.3°`** |
| `40` *(max)* | `341.0` | `293 (49.3 dB)` | `42.4` | `3.75` | `8.25` | `81.4°` |

- Across the entire `10–40 pF` detector range, `f_-3dB` stays **above the maximum `30 MHz` AAF corner**, and phase margin remains **`≥ 70°`** without external compensation changes.
- With `T_0 = 49–57 dB`, closed-loop static gain error is **`< 0.34%`**, and open-loop gain compression is suppressed by `~51 dB`, keeping **`HD3 < -85 dBc`** at full `1.80 V` swing.

---

## 4. Noise Performance (`e_n` & `ENC`) Across AAF Settings

For `g_m1 = 20 mS` (estimated here at `18 mS` conservative corner, `γ = 0.9`), exact 3rd-order Bessel-Thomson noise bandwidth is **`ENBW = 1.0736 · f_c`**, and external `R_f = 100 MΩ` (`τ_f = 15 µs`):

### `T = 300 K` (Commercial; `e_n = 0.91 nV/√Hz`, `ENC_Rf = 220 e⁻ RMS`)

| `AAF_BW[1:0]` | `f_c` (MHz) | `ENBW` (MHz) | `ENC_s` (`30 pF`, e⁻) | `ENC_s` (`40 pF`, e⁻) | `V_out,n` (`30 pF`, µV RMS) | System SNR (`30 pF`, dB) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `00` | `15` | `16.10` | `938` | `1,166` | `1,002` | `62.1` |
| **`01`** *(default)* | **`20`** | **`21.47`** | **`1,083`** | **`1,346`** | **`1,157`** | **`60.8`** |
| `10` | `25` | `26.84` | `1,211` | `1,505` | `1,294` | `59.9` |
| `11` | `30` | `32.21` | `1,327` | `1,649` | `1,417` | `59.1` |

### `T = 77 K` (Cryogenic; `e_n = 0.46 nV/√Hz`, `ENC_Rf = 111 e⁻ RMS`)

| `AAF_BW[1:0]` | `f_c` (MHz) | `ENBW` (MHz) | `ENC_s` (`30 pF`, e⁻) | `ENC_s` (`40 pF`, e⁻) | `V_out,n` (`30 pF`, µV RMS) | System SNR (`30 pF`, dB) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `00` | `15` | `16.10` | `475` | `591` | `508` | `68.0` |
| **`01`** *(default)* | **`20`** | **`21.47`** | **`549`** | **`682`** | **`586`** | **`66.7`** |
| `10` | `25` | `26.84` | `614` | `763` | `655` | `65.8` |
| `11` | `30` | `32.21` | `672` | `835` | `718` | `65.0` |

> **System noise note:** As expected for a wide-bandwidth (`15–30 MHz`) waveform digitizer with `C_det = 30 pF` and `C_f = 150 fF`, the **input-referred thermal noise of the CSA dominates the full-chain noise floor** (`~586 µV RMS` at `77 K`, `~1.16 mV RMS` at `300 K`), well above the AAF (`≤ 180 µV RMS`) and 14-bit ADC quantization floor (`~125 µV RMS`). The external `100 MΩ` resistor contributes `< 4%` of total noise power (`ENC_Rf = 111–220 e⁻`). If higher SNR is required in offline spectroscopy, digital trapezoidal / pulse-shaping filtering after the ADC recovers the standard `√f_c` noise reduction.

---

## 5. Power Budget & Summary Electrical Specifications

### Branch Current Allocation (`VDDA3P3 = 3.3 V`)

| Sub-Block | Nominal Current / Ch | Power / Ch (mW) | 16-Channel Total (mW) |
| :--- | :---: | :---: | :---: |
| PMOS Input Stage (`g_m1 ≈ 20 mS`) | `1.80 mA` | `5.94` | `95.0` |
| Folded-Cascode Leg | `0.45 mA` | `1.49` | `23.8` |
| Gain-Boost Auxiliary Amps (`2×`) | `0.20 mA` | `0.66` | `10.6` |
| Class-AB Super Source Follower (`SSF`) | `0.80 mA` | `2.64` | `42.2` |
| **CSA / LNA Total** | **`3.25 mA`** | **`10.73`** | **`171.6`** |

Combined with the **AAF (`≤ 2.5 mW/ch`)** and **18-stage pipelined ADC (`~37.2 mW/ch` incl. clock)**, the full per-channel analog chain is **`~50.4 mW/ch`**.

### Key Target Summary

| Parameter | Target | Units | Conditions / Notes |
| :--- | :---: | :---: | :--- |
| Supply Voltage (`VDDA3P3`) | `3.3 ± 5%` | V | Thick-oxide SOA (`≤ 3.4 V` steady) |
| Detector Capacitance (`C_det`) | `10 – 40` (`30` nom.) | pF | `PM ≥ 70°` down to `10 pF` |
| Feedback Cap (`C_f,tot`) | `150` (`100/150/200` trim) | fF | Includes `~50 fF` external `R_f` shunt cap |
| Feedback Resistor (`R_f`, external) | `66.7 – 333` (`100` nom.) | MΩ | Dedicated `RF_FB[k]` pad per channel |
| Exponential Decay (`τ_f`) | `10 – 50` (`15` nom.) | µs | Pure passive RC, zero Krummenacher |
| Open-Loop DC Gain (`A_OL`) | `≥ 100` | dB | Gain-boosted folded-cascode + SSF |
| Closed-Loop Bandwidth (`f_-3dB`) | `42.4 – 102.6` (`52.7` nom.) | MHz | `30 pF` nominal, `40 pF` worst case |
| Output Baseline & Swing | `2.575 → 0.775` / `0.775 → 2.575` | V | `1.80 V` unipolar, `POL_SEL` compatible |
| Linearity (`SFDR` @ `1.80 V` swing) | `≥ 80` (`HD3 < -85`) | dBc | Supports full AAF + 14b ADC linearity |
| Full-Chain `ENC` (`30 pF`, `20 MHz`) | `549` (`77 K`) / `1,083` (`300 K`) | e⁻ RMS | Dominated by CSA thermal noise |

---

## 6. Next Steps & Verification Plan

1. **Build Cadence Schematic (`gigasphere_cg/csa_lna_3p3`):** Follow `schematic_conventions.md` (`0.0625` grid, 4-terminal `nmos3v_mis`/`pmos3v_mis`, explicit bulk stubs, `iopin` rails).
   - Dedicated `RF_FB` pin, `RST_CSA` switch, and programmable `C_f` (`100 / 150 / 200 fF` MIM array).
2. **Testbench (`gigasphere_tb/csa_lna_3p3_tb`):**
   - **AC / Stability (`stb` + `ac`):** Sweep `C_det = 10, 20, 30, 40 pF` across `TT/SS/FF/SF/FS` (`-40..+85 °C` & `77 K`); verify `A_OL ≥ 100 dB`, `f_-3dB ≥ 42 MHz`, `PM ≥ 65°`.
   - **Transient Exponential Decay & Linearity:** Inject charge steps spanning `5%–100% Q_FS` for both hole (`POL_SEL=0`) and electron (`POL_SEL=1`) polarities; fit exponential decay residual (`< 0.1%` deviation) and integral nonlinearity (`INL < 0.02%`).
   - **Noise (`noise`):** Confirm `e_n ≤ 1.0 nV/√Hz` (`300 K`) and `ENC` at `15, 20, 25, 30 MHz` Bessel shaping.
   - **Full-Chain Co-Simulation:** Cascade `csa_lna_3p3` → Bessel S2D MFB AAF → `adcpipe_stage_cal_1` (`65 MS/s`).
3. **Update RNM (`testbench/analog_core/csa.sv`):** Update defaults from `108 fF` / `100 MΩ` to `150 fF` / `100 MΩ` (`15 µs`), `V_BASE_HOLE = 2.575 V`, `V_BASE_ELEC = 0.775 V`, and `GBW_HZ = 52.7e6`.
