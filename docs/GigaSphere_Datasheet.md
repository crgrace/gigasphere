<div align="right">

**LBNL IC GROUP DESIGN NOTE**

| | |
| :--- | :--- |
| **Author:** | Carl Grace (`crgrace@lbl.gov`) |
| **Date:** | December 28, 2026 |
| **Revision:** | 1.2 (Preliminary Draft) |

</div>

---

# GigaSphere Datasheet

The **GigaSphere** readout ASIC is a 16-channel, high-resolution, digitally calibrated data acquisition ASIC intended for precision cryogenic (`77 K`) and commercial (`-40 °C` to `+85 °C`) radiation detector readout. Each channel integrates an analog front-end Charge-Sensitive Amplifier (CSA, placeholder for an existing LBNL CSA macro), an 18-stage hybrid 1.5-bit/stage + 2-bit flash pipelined ADC operating at `60–65 MS/s`, and a comprehensive on-chip digital calibration and nonlinear correction engine. GigaSphere is implemented in TSMC `180 nm` RF CMOS using `3.3 V` thick-oxide analog devices and `1.8 V` digital core logic. This datasheet communicates the architecture, theory of operation, calibration methodology, draft pad ring, electrical interfaces, test modes, and configuration register map of GigaSphere.

---

### Table 1. GigaSphere Datasheet Revision History

| Revision Number | Key Changes | Date | Engineer |
| :--- | :--- | :--- | :--- |
| 1.0 | Initial comprehensive datasheet draft modeled on LArPix-v3 template. Includes tutorial Theory of Operation (hybrid pipeline, Phase-A linear/LMS calibration, Phase-B Legendre nonlinear calibration, dual cryogenic references), draft bare-die pad ring, SPI & LVDS interfaces, all operating/test modes, and full 13-bit configuration register map. | 12/28/2026 | CRG |
| 1.1 | Added configurable Linear ↔ Nonlinear Bootstrapping Calibration (§3.4.4, §7.3, §8.3, §9.2–9.5, §11), integrated `16:1` DDR/SDR LVDS Serializer and `1.04 GHz → ÷2 (520 MHz) → ÷8 (65 MHz)` Clock Divider (§2, §6.1, §6.4, §7.3, §8.12, §11), and added Chapter 12: Pre-Layout To-Do Checklist (Path to Layout). | 12/28/2026 | CRG |
| 1.2 | Added polarity-adaptive 3rd-order Bessel-Thomson S2D MFB anti-aliasing filter specification (§2, §3.1, §7.2, §9.2 `AAF_0/1` renamed from legacy `SHA_0/1`, §12.1–12.2); full standalone spec in `docs/gigasphere_bessel_aaf_spec.md`. | 12/29/2026 | CRG |

---

## Table of Contents

1. [Document Description](#1-document-description)
2. [GigaSphere Concept & Architecture](#2-gigasphere-concept--architecture)
3. [Theory of Operation (Tutorial)](#3-theory-of-operation-tutorial)
   - [3.1 Analog Front-End (CSA Placeholder & Input Interface)](#31-analog-front-end-csa-placeholder--input-interface)
   - [3.2 18-Stage Hybrid Pipelined ADC Architecture](#32-18-stage-hybrid-pipelined-adc-architecture)
   - [3.3 Phase-A Digital Linear Radix, Gain, and Offset Calibration](#33-phase-a-digital-linear-radix-gain-and-offset-calibration)
   - [3.4 Phase-B Nonlinear OTA Gain-Compression Calibration](#34-phase-b-nonlinear-ota-gain-compression-calibration)
     - [3.4.4 Alternating Linear ↔ Nonlinear Bootstrapping Calibration](#344-alternating-linear--nonlinear-bootstrapping-calibration-bootstrap_cal_ctrl)
   - [3.5 Dual-Reference, Biasing, and Cryogenic (`77 K – 358 K`) Operation](#35-dual-reference-biasing-and-cryogenic-77-k--358-k-operation)
   - [3.6 Tier-4 TPDF Rounding Dither](#36-tier-4-tpdf-rounding-dither)
4. [GigaSphere Pads (Draft Bare Die Pad Ring)](#4-gigasphere-pads-draft-bare-die-pad-ring)
   - [4.1 Draft Pad Ring Allocation](#41-draft-pad-ring-allocation)
   - [4.2 Pad Functional Descriptions and Bypassing](#42-pad-functional-descriptions-and-bypassing)
5. [GigaSphere Package](#5-gigasphere-package)
6. [Digital Electrical Interface](#6-digital-electrical-interface)
   - [6.1 Clock Definition](#61-clock-definition)
   - [6.2 SPI Configuration & Diagnostic Interface](#62-spi-configuration--diagnostic-interface)
   - [6.3 Reset & Default-Reload Timing](#63-reset--default-reload-timing)
   - [6.4 High-Speed LVDS Data I/O & 16:1 DDR/SDR Serializer](#64-high-speed-lvds-data-io--161-ddrsdr-serializer)
7. [GigaSphere Specifications](#7-gigasphere-specifications)
   - [7.1 Power Supplies](#71-power-supplies)
   - [7.2 Analog Specifications](#72-analog-specifications)
   - [7.3 Digital & Calibration Specifications](#73-digital--calibration-specifications)
8. [Operating Modes & Test Modes](#8-operating-modes--test-modes)
   - [8.1 Normal Acquisition & Output Formatting](#81-normal-acquisition--output-formatting)
   - [8.2 Phase-A Calibration Modes (Direct Averaging vs. Iterative LMS)](#82-phase-a-calibration-modes-direct-averaging-vs-iterative-lms)
   - [8.3 Phase-B Nonlinear Correction Mode](#83-phase-b-nonlinear-correction-mode)
   - [8.4 External Manual Stage-Force & Correction-Logic Test Modes](#84-external-manual-stage-force--correction-logic-test-modes)
   - [8.5 Single-Step Calibration Debug Mode (`STEP_PAUSE`)](#85-single-step-calibration-debug-mode-step_pause)
   - [8.6 LVDS-Free SPI Snapshot, `SNAP_STRIDE` FIFO & Coverage Diagnostics](#86-lvds-free-spi-snapshot-snap_stride-fifo--coverage-diagnostics)
   - [8.7 Analog Voltage Monitor (`PAD_VMON_P/N`), Chop, and Raw Kelvin Bypass](#87-analog-voltage-monitor-pad_vmon_pn-chop-and-raw-kelvin-bypass)
   - [8.8 Current Monitor (`PAD_IMON`)](#88-current-monitor-pad_imon)
   - [8.9 Dual-Mode Digital Monitor (`PAD_DMON_0/1`)](#89-dual-mode-digital-monitor-pad_dmon_01)
   - [8.10 On-Chip `77 K – 360 K` Die Temperature Sensor & Process Ring Oscillator](#810-on-chip-77-k--360-k-die-temperature-sensor--process-ring-oscillator)
   - [8.11 Isolated Tier-A Test OTA (`test_ota_tierA_macro`) Measurement Protocol](#811-isolated-tier-a-test-ota-test_ota_tiera_macro-measurement-protocol)
9. [Configuration Register Map](#9-configuration-register-map)
   - [9.1 Flat 13-Bit Address Space Overview](#91-flat-13-bit-address-space-overview)
   - [9.2 Global Configuration Registers (`13'h1000 – 13'h103F`)](#92-global-configuration-registers-13h1000--13h103f)
   - [9.3 Status, Diagnostic & Snapshot Registers (`13'h1040 – 13'h107F`)](#93-status-diagnostic--snapshot-registers-13h1040--13h107f)
   - [9.4 Shared 16-Knot PWL ML LUT Bank (`13'h1080 – 13'h10FF`)](#94-shared-16-knot-pwl-ml-lut-bank-13h1080--13h10ff)
   - [9.5 Per-Channel Weight, Gain/Offset & NL Coefficient Bank (`addr[12] = 0`)](#95-per-channel-weight-gainoffset--nl-coefficient-bank-addr12--0)
10. [Reference & Biasing Programming](#10-reference--biasing-programming)
11. [Bring-Up & Calibration Quick-Start Sequence](#11-bring-up--calibration-quick-start-sequence)
12. [Pre-Layout To-Do Checklist (Path to Layout)](#12-pre-layout-to-do-checklist-path-to-layout)

---

## 1. Document Description

This datasheet describes the functionality, operating principles, electrical specifications, draft pad ring, test infrastructure, and software-visible configuration register map of the **GigaSphere** 16-channel readout ASIC. It is intended both as a system-integration reference and as a practical tutorial for physicists and engineers bringing up GigaSphere at room temperature (`300 K`) and liquid-nitrogen/liquid-argon cryogenic temperatures (`77 K – 88 K`).

---

## 2. GigaSphere Concept & Architecture

GigaSphere is a 16-channel mixed-signal waveform-digitizing ASIC designed in TSMC `180 nm` RF CMOS. Whereas event-driven pixel ASICs such as LArPix-v3 digitize discrete charge hits with a 10-bit asynchronous SAR ADC, GigaSphere continuously digitizes 16 analog channels at `60–65 MS/s` with `> 12`-bit effective linearity (14-bit nominal calibrated output, 24-bit internal fixed-point arithmetic) across both commercial (`-40 °C` to `+85 °C`) and cryogenic (`-200 °C` / `77 K`) environments.

Each of the 16 channels comprises:
1. **Analog Front-End (CSA Placeholder):** An existing Charge-Sensitive Amplifier (CSA) and single-ended-to-differential driver (to be integrated at top-level assembly; treated as an opaque front-end block in this revision) with an input bypass mux allowing direct external ADC characterization.
2. **18-Stage Hybrid Pipelined ADC Core (`adcpipe_core_18stg`):** Eight front-end calibrated 1.5-bit/stage MDACs (nominal radix $G = 1.9$), nine backend uncalibrated nominal gain-of-2 ruler stages ($G = 2.0$), and a final 2-bit flash stage (`stage_last`). Each channel has a dedicated local bias block (`adcpipe_mdac_bias_tc`) and `3.3 V` non-overlapping clock generator (`adcpipe_clkgen`), with per-stage `3.3 V → 1.8 V` decision level shifters and a shared `1.8 V → 3.3 V` calibration control level-shifter bank (`ls_1p8_to_3p3`).
3. **Digital Calibration & Correction Unit (`cal_unit`):** A per-channel synchronous `1.8 V` digital processor performing decision time-alignment (`decision_sync`), 24-bit digital weight reconstruction (`correction_logic`), sample-rate odd-polynomial OTA nonlinearity correction (`nl_poly_corrector`), offset subtraction, overflow clamping (`overflow_monitor`), and autonomous Phase-A linear/LMS calibration (`cal_engine`).
4. **Shared Auxiliary & Test Infrastructure:**
   - **Dual `1.25 V` Voltage Reference (`vref_1p25v_dual_top`):** Parallel BJT bandgap (`bgr_3p3_top_pd`) and weak-inversion CMOS reference (`cmos_ref_1p25v_top`, cryo-capable to `77 K`) with output disconnect for external overdrive.
   - **Programmable Reference & CM Generator (`refgen_vref_vcmo_top`, `refgen_vcmi_buf`, `refgen_opt3_extcap_ldo`):** Generates programmable `VCMO` (`1.675 V` nominal), symmetric `VREFP`/`VREFN` (`2.575 V / 0.775 V`, `VREFD = 1.800 V`), and `VCMI` (`1.350 V`).
   - **Programmable Master Bias Distribution (`ibias_top_3p3`):** Digitally programmable `5 µA – 75 µA` (`5 µA` steps) current source distributing bias currents to all 16 ADC channels and `50 µA` to the LVDS I/O bias.
   - **Unified SPI Peripheral & Register File (`external_interface`):** Mode-0 SPI (`CS_N`, `SCLK`, `POSI`, `PISO`) providing 13-bit flat access to all 16 channels' weights, global configuration, status, diagnostics, and the shared 16-knot PWL ML LUT.
   - **10-Pad Analog/Digital Test Ring & Isolated Tier-A Test OTA:** Enables zero-loading DC voltage/current monitoring, dual-mode CMOS/LVDS digital probing, `77 K – 360 K` die temperature sensing, LVDS-free SPI waveform capture, and direct Stage-1 OTA gain-vs-swing characterization for Legendre calibration.

```mermaid
flowchart LR
    subgraph CH["Per-Channel Slice (x16)"]
        QIN["QIN[k]"] --> CSA["CSA\n(Placeholder)"]
        CSA --> AAF["3rd-Order Bessel\nS2D MFB AAF\n(POL_SEL, 15-30 MHz)"]
        AAF --> ADC["18-Stage Hybrid\nPipelined ADC\n(3.3 V Analog)"]
        ADC -->|"msb/lsb [0:17]\n(1.8 V)"| CAL["cal_unit\n(Sync + 24b Corr +\nNL Poly + Cal FSM)"]
        CAL -->|"cal/force ctrl\n(ls_1p8_to_3p3)"| ADC
        CAL -->|"synced_adc_cal[23:0]"| SER["16:1 DDR/SDR\nSerializer\n(520 MHz / 1.04 GHz)"]
        SER --> DOUT["LVDS Data TX\n(1.8 V / 3.3 V)"]
    end

    subgraph AUX["Shared Analog Aux"]
        REF["Dual 1.25 V Ref\n(BJT + Cryo CMOS)"] --> VGEN["VREFP/VREFN/VCMO\n& VCMI Buffers"]
        REF --> IBIAS["Prog. Bias Dist.\n(5-75 uA + 50 uA LVDS)"]
        PLL["1.04 GHz PLL\n(/2 DDR, /8 Word)\n+ Bypass"] --> SER
        VGEN --> ADC
        IBIAS --> ADC
    end

    subgraph DIG["Shared Digital Core (1.8 V)"]
        SPI["SPI Mode-0\n(CS_N, SCLK, POSI, PISO)"] <--> REG["Unified 13-bit\nRegfile + 16-Knot LUT"]
        REG <--> CAL
        BOOT["bootstrap_cal_ctrl\n(Linear <-> NL Loop)"] <--> CAL
        BOOT <--> REG
        CAL --> DIAG["snap_capture_fifo\n(16x24b) + dmon_mux_div\n+ ring_osc_counter"]
    end

    subgraph TEST["10-Pad Test Ring"]
        TOTA["Isolated Tier-A\nTest OTA Macro\n(5 Pads)"]
        VMON["AMUX + 2x RR Class-AB\n+ Chop + Kelvin\n(PAD_VMON_P/N)"]
        IMON["Current-Steering\nIMON + 20k\n(PAD_IMON)"]
        DMON["Dual-Mode CMOS/LVDS\nDMON I/O\n(PAD_DMON_0/1)"]
        TSENS["77K-360K Temp\nSensor"] --> VMON
        DIAG --> DMON
    end
```

---

## 3. Theory of Operation (Tutorial)

This section provides a self-contained tutorial on how GigaSphere digitizes analog waveforms, how its two-phase digital calibration removes both linear radix/capacitor-mismatch errors and nonlinear OTA gain-compression errors, and how the chip operates reliably from room temperature down to `77 K`.

### 3.1 Analog Front-End (CSA Placeholder & S2D 3rd-Order Bessel Anti-Aliasing Filter)

In the final detector readout integration, each channel's sensor pad (`QIN[k]`) feeds an existing LBNL Charge-Sensitive Amplifier (CSA) followed by a **polarity-adaptive 3rd-order Bessel-Thomson anti-aliasing filter (AAF)** with **single-ended-to-differential (S2D) conversion in the 2nd-stage Multiple-Feedback (MFB) block** (adapted from HEPSTER). Because the CSA macro is inherited from an existing design and will be integrated at full-chip assembly, its internal circuit details remain unspecified in this revision.

- **Dual-Polarity DC Input (`POL_SEL`, `AAF_0[4]`):** Supports both **hole** (`POL_SEL = 0`, high DC baseline `V_base ≈ 2.575 V` / `VREFP`, negative-going pulse) and **electron** (`POL_SEL = 1`, low DC baseline `V_base ≈ 0.775 V` / `VREFN`, positive-going pulse) CSAs. Stage 1 performs the real pole ($\omega_{p1} = 1.3227\,\omega_c$) and baseline normalization so Stage 2 always outputs a positive-going differential pulse (`-1.80 V → +1.80 V`, `3.60 Vpp-diff`) centered at mid-supply **`VCMO = 1.675 V`**.
- **Stage-2 S2D MFB Complex Pole:** Implements the 2nd-order complex pole pair ($\omega_{p2} = 1.4476\,\omega_c$, $Q = 0.6910$) and S2D conversion with matched `R_iso = 50 Ω, C_3 = 20 pF` output isolation (`τ = 1.0 ns`) to absorb Stage-1 Tier-A MDAC sampling kickback.
- **Programmable Corner Frequency (`AAF_BW[1:0]`, `AAF_0[1:0]`):** Switched MIM capacitor bank selects **`15, 20 (default), 25, 30 MHz`** (with separate `AAF_BYPASS` bit `AAF_0[5]`), giving `-8.3 dB` at Nyquist (`32.5 MHz`) and `-14.4 dB` at `f_s − f_c = 45 MHz` in the default `20 MHz` mode (or `-13.6 dB` / `-23.4 dB` at `15 MHz`). See `docs/gigasphere_bessel_aaf_spec.md` for exact component sizing, aliasing rejection, and verification plan.
- **Front-End Bypass:** An input mux ahead of Stage 0 (`AAF_BYPASS`, `AAF_0[5]`) permits bypassing the CSA and AAF during bench characterization so an external differential waveform generator (or calibration DAC) can drive the pipelined ADC directly.

### 3.2 18-Stage Hybrid Pipelined ADC Architecture

#### 3.2.1 Why 1.5-Bit/Stage with Nominal Radix $G = 1.9$?
A classic 1-bit/stage pipelined ADC has zero tolerance for sub-ADC comparator offset: any offset pushes the amplified residue outside $[-V_{\text{refd}}, +V_{\text{refd}}]$ and causes irrecoverable missing codes. GigaSphere uses a **1.5-bit/stage** Multiplying DAC (MDAC) topology in Stages 0 through 16. Each stage resolves three decision regions using two switched-capacitor comparators (`adcpipe_adsc_sc_comp`, `4:1` capacitor divider ratio) placed at ideal thresholds:

$$V_{\text{th},-} = -\frac{V_{\text{refd}}}{4} = -0.450\text{ V}, \qquad V_{\text{th},+} = +\frac{V_{\text{refd}}}{4} = +0.450\text{ V}$$

The 2-bit thermometer/binary stage decision $D_s = \{\text{msb}_s, \text{lsb}_s\}$ selects the MDAC DAC feedback level $d_s \in \{-1, 0, +1\}$:

| Region | Input Range $V_{\text{in},s}$ | Decision `{msb, lsb}` | MDAC Path | Ideal Residue $V_{\text{out},s}$ |
| :---: | :---: | :---: | :---: | :--- |
| Low (`X`) | $V_{\text{in},s} < -V_{\text{refd}}/4$ | `2'b00` | $d_s = -1$ | $G_s \cdot V_{\text{in},s} + (G_s - 1) V_{\text{refd}}$ (or $G_s V_{\text{in},s} + V_{\text{refd}}$ for $G=2$) |
| Mid (`Z`) | $-V_{\text{refd}}/4 \le V_{\text{in},s} \le +V_{\text{refd}}/4$ | `2'b01` | $d_s = 0$ | $G_s \cdot V_{\text{in},s}$ |
| High (`Y`) | $V_{\text{in},s} > +V_{\text{refd}}/4$ | `2'b10` | $d_s = +1$ | $G_s \cdot V_{\text{in},s} - (G_s - 1) V_{\text{refd}}$ |
| Bubble | *(invalid)* | `2'b11` | — | Treated as `0` in 1.5b stages; flagged by sticky `stage_bubble11_seen` |

For Stages `0–7` (the calibrated front-end), the nominal closed-loop stage gain is set to **$G_{\text{nom}} = 1.9$** rather than $2.0$. A sub-2 radix provides two major benefits in a digitally calibrated pipeline:
1. **Saturation Headroom:** Even with capacitor mismatch, finite OTA gain, and up to $\pm 50\text{ mV}$ of comparator trip error (out of the $\pm 450\text{ mV}$ redundancy window), the residue remains safely inside $[-0.95\,V_{\text{refd}}, +0.95\,V_{\text{refd}}]$ and never clips the downstream stages.
2. **Exact Digital Radix Recovery:** Because digital calibration measures the true effective bit weights $(w_0[s], w_2[s])$ of Stages `0–7` directly against the backend ruler, the exact capacitor ratio $(C_s + C_f)/C_f$ need not equal `2.000` — the digital reconstruction engine absorbs the true radix automatically.

#### 3.2.2 Hybrid Tiered Scaling (Stages 0–17)
Because thermal $kT/C$ noise and linearity requirements relax by a factor of $G^2 \approx 3.6\times$ per stage down the pipeline, GigaSphere scales both sampling capacitors and OTA bias currents across four power tiers (`Tier A` through `Tier D`), stopping at a `50 fF` unit floor to preserve matching:

| Pipeline Stages | Cell / Tier | Sampling / FB Cap ($C_s, C_f$) | Nominal Gain $G$ | Sampling Switch | Calibration Hook | Role |
| :--- | :--- | :---: | :---: | :--- | :---: | :--- |
| **Stage 0** (STG 1) | `Tier A` (`stage_cal_1`) | `800 fF` | `1.9` | 11T Hi-Rel Bootstrapped (`phi1` input) + non-bootstrapped cal mux | Yes (`cal_vcm` + `vthresh`) | Noise & linearity anchor |
| **Stages 1–2** (STG 2–3) | `Tier B` (`stage_cal_2..3`) | `400 fF`, `200 fF` | `1.9` | `3.3 V` TGATE mux | Yes | High-precision front-end |
| **Stages 3–5** (STG 4–6) | `Tier C` (`stage_cal_4..6`) | `100 fF`, `50 fF`, `50 fF` | `1.9` | `3.3 V` TGATE mux | Yes | Mid-pipeline |
| **Stages 6–7** (STG 7–8) | `Tier D Cal` (`stage_cal_7..8`) | `50 fF` | `1.9` | `3.3 V` TGATE mux | Yes | Last calibrated stages |
| **Stages 8–16** (STG 9–17) | `Tier D G=2` (`even`/`odd`) | `50 fF` | `2.0` (`~1.973` TT) | `3.3 V` TGATE (`2u/6u`) | No | Uncalibrated high-resolution backend **ruler** |
| **Stage 17** (STG 18) | `stage_last` (2-bit Flash) | — | — | 4 comparators (`-Vref/2, 0, +Vref/2`) | No | Terminates pipeline without an 18th MDAC |

- **Alternating Clocking:** Even stages sample on `clk1` (`phi1`) and amplify on `clk2` (`phi2`); odd stages sample on `clk2` and amplify on `clk1`. Non-overlapping gap `T_12 / T_21 ≈ 644 / 658 ps` prevents charge sharing across phases.
- **Digital Reconstruction Equation:** After `decision_sync` time-aligns the 18 stage decisions `{msb[s], lsb[s]}` across the alternating pipeline latency, `correction_logic` computes the 24-bit signed linear output code:

$$D_{\text{lin}} = -D_{\text{off}} + \sum_{s=0}^{16} w(s, D_s) + w_{\text{flash}}(D_{17})$$

where for 1.5-bit stages $s \in [0, 16]$:
- $w(s, \text{2'b00}) = w_0[s]$ (negative weight),
- $w(s, \text{2'b01}) = 0$,
- $w(s, \text{2'b10}) = w_2[s]$ (positive weight),

and for the final 2-bit flash stage $s = 17$ (enabled via `CAL_8[5] = 1`):
- $w_{\text{flash}}(\text{2'b00}) = w_0[17] + (w_0[17] \gg 1) \approx -1.5\,w_2[17]$,
- $w_{\text{flash}}(\text{2'b01}) = w_0[17] \gg 1 \approx -0.5\,w_2[17]$,
- $w_{\text{flash}}(\text{2'b10}) = w_2[17] \gg 1 \approx +0.5\,w_2[17]$,
- $w_{\text{flash}}(\text{2'b11}) = w_2[17] + (w_2[17] \gg 1) \approx +1.5\,w_2[17]$.

When `HYBRID_180NM_WEIGHTS` (`CAL_8[6] = 1`) is enabled, reset/default weights use the hybrid radix law:

$$w_{2,\text{def}}[s] = \begin{cases} \left\lfloor \dfrac{2^{21}}{1.9^s} \right\rfloor, & 0 \le s < 8 \\[8pt] \left\lfloor \dfrac{2^{21}}{1.9^8 \cdot 2.0^{s-8}} \right\rfloor, & 8 \le s \le 17 \end{cases}, \qquad w_{0,\text{def}}[s] = -w_{2,\text{def}}[s]$$

### 3.3 Phase-A Digital Linear Radix, Gain, and Offset Calibration

#### 3.3.1 Principle of Back-to-Front Residue-Jump Calibration
Because Stages `8–17` form a fine, monotonic `~11`-bit backend ruler whose quantization noise is far below the 14-bit target, GigaSphere calibrates Stages `7` down to `0` **sequentially from back to front** (`current_stage = cal_stages - 1` down to `0`). Once stage $k+1 \dots 17$ are calibrated, the entire backend from stage $k+1$ onward acts as an accurate digital voltmeter measuring stage $k$'s residue!

To measure the true digital weight $w_0[k]$ (the exact step produced by stage $k$'s `2'b00` DAC branch):
1. Stage $k$ enters calibration mode (`adc_calibrate_stage[k] = 1`). Its input mux samples a quiet, locally buffered DC calibration voltage $V_{\text{cal},-} \approx -V_{\text{refd}}/4$ (`adc_caldac_ctrl = 0`, generated by the `3:1:1:3` `adcpipe_threshold_gen` ladder and buffered by `ota_p`/`ota_n`).
2. **Sub-step 0 (`alu_sub = 0`, add):** The sub-ADC of stage $k$ is forced to `2'b01` ($d_k = 0$), so stage $k$ outputs residue $V_{\text{res},A} = G_k V_{\text{cal},-}$. The calibrated backend digitizes this as $B_A$, accumulated over $N = 2^{\text{meas\_cycles}}$ samples.
3. **Sub-step 1 (`alu_sub = 1`, subtract):** With the *exact same DC input* $V_{\text{cal},-}$, stage $k$'s sub-ADC is forced to `2'b00` ($d_k = -1$), so stage $k$ outputs $V_{\text{res},B} = G_k V_{\text{cal},-} + V_{\text{step},0}$. The backend digitizes this as $B_B$, subtracted from the accumulator over $N$ samples.
4. Because $G_k V_{\text{cal},-}$ is identical in both sub-steps, it cancels **exactly** — meaning $V_{\text{cal},-}$ does **not** need to be accurate, only quiet and within the non-clipping window! The averaged difference equals the exact digital weight of stage $k$'s negative DAC step:

$$w_0[k] = \frac{1}{N} \sum_{n=0}^{N-1} \left(B_A[n] - B_B[n]\right)$$

5. The engine immediately repeats the procedure with `adc_caldac_ctrl = 1` ($V_{\text{cal},+} \approx +V_{\text{refd}}/4$) comparing forced `2'b01` vs. `2'b10` to extract $w_2[k]$.
6. After Stage `0` completes (`stage_cnt_zero == 1`), the engine runs two final global measurements:
   - **`PH_GAIN` (`force_refp = 1`):** Measures the full-scale reference response into `adc_gain[ch]`.
   - **`PH_OFFSET` (`force_cm = 1`):** Shorts Stage `0`'s inputs together to `VCM` via `SW_VCM_P/N` (when `CAL_5[6] = 1` asserts `calibrate_stage[0]` during `PH_OFFSET`) and averages the zero-input code into `adc_offset[ch]`, which `correction_logic` automatically subtracts during normal operation.

#### 3.3.2 Direct Averaging vs. Iterative LMS Mode
GigaSphere supports two weight-update algorithms selected by `CAL_0[6]` (`cal_mode`):
- **Direct Averaging (`cal_mode = 0`, recommended for fast startup):** Zeroes the target weights in `INIT_ADC`, measures $B_A - B_B$ directly over $2^{\text{meas\_cycles}}$ cycles, and writes the averaged result into `w0[ch][k]` / `w2[ch][k]` in a single pass.
- **Iterative LMS (`cal_mode = 1`):** Retains the current weights as initial estimates and performs $2^{\text{lms\_iters}}$ incremental gradient updates with step size $\mu = 2^{-\text{lms\_mu\_shift}}$:
  $$w_{\text{new}} = w_{\text{old}} + \mu \cdot e_{\text{avg}} \quad (\text{or } w_{\text{old}} + \mu \cdot \text{sgn}(e_{\text{avg}}) \text{ when } \text{lms\_sign\_only}=1)$$
  Setting `lms_diag_mode = 1` (`CAL_1[7]`) inserts a 1-cycle `DIAG_OUT` strobe (`lms_diag_valid`) after each weight write so convergence trajectories can be streamed out in real time.

#### 3.3.3 `cal_engine_fsm` State Diagram (11 States)
```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> INIT_ADC: calibrate == 1
    INIT_ADC --> LOAD_CFG
    LOAD_CFG --> STAGE_START
    STAGE_START --> DONE: stage_cnt_zero
    STAGE_START --> WAIT_LATENCY: start PH_W0 (sub=0)
    WAIT_LATENCY --> MEASURE: latency_cnt_max
    MEASURE --> WAIT_LATENCY: cycle_cnt_zero & sub==0 (W0/W2)
    MEASURE --> WRITE_LD: cycle_cnt_zero & (sub==1 or GAIN/OFF)
    WRITE_LD --> WRITE_EN
    WRITE_EN --> STEP_PAUSE: cal_step_mode == 1
    WRITE_EN --> DIAG_OUT: cal_mode & lms_diag_mode
    WRITE_EN --> WAIT_LATENCY: next phase / LMS iter
    WRITE_EN --> STAGE_START: next stage (PH_W2 done)
    WRITE_EN --> DONE: PH_OFFSET done
    STEP_PAUSE --> WAIT_LATENCY: cal_step_go (next phase)
    STEP_PAUSE --> STAGE_START: cal_step_go (next stage)
    STEP_PAUSE --> DONE: cal_step_go (PH_OFFSET)
    DIAG_OUT --> WAIT_LATENCY: next phase / LMS iter
    DIAG_OUT --> STAGE_START: next stage
    DONE --> IDLE: calibrate == 0
```

### 3.4 Phase-B Nonlinear OTA Gain-Compression Calibration

#### 3.4.1 Physics of OTA Gain-Compression Nonlinearity
Phase-A calibration removes **all** linear inter-stage gain errors ($G_s \neq 2.0$), capacitor mismatch, and constant finite OTA gain ($A_0 = \text{const}$). However, in `180 nm` thick-oxide CMOS at `3.3 V`, a single-stage folded-cascode OTA (`adcpipe_mdac_ota_tierA`) experiences finite, swing-dependent open-loop gain $A(v_{\text{od}})$ as the output approaches the cascode saturation boundaries (`[0.775, 2.575] V`). As $|v_{\text{od}}|$ increases, $A(v_{\text{od}})$ compresses symmetrically (e.g., from `42.1 dB` near mid-swing to `34.5 dB` at `±1.64 V` at `27 °C`, and from `55.2 dB` to `41.3 dB` at `77 K`), producing an odd-symmetric residue error:

$$v_{\text{od,ideal}} - v_{\text{od}} = e(v_{\text{od}}) = \int_0^{v_{\text{od}}} \frac{G_{\text{nom}}}{A(v)}\,dv \approx c_1 y + c_3 y^3 + c_5 y^5 + c_7 y^7$$

where $y = v_{\text{od}} / V_{\text{refd}} \in [-1, +1]$. The linear term $c_1 y$ is absorbed completely by Phase-A weights `w0/w2`, leaving an uncompensated odd-polynomial INL bow ($c_3 y^3 + c_5 y^5 + c_7 y^7$) that manifests as 3rd-, 5th-, and 7th-order harmonic distortion (HD3/HD5/HD7).

#### 3.4.2 Mode 0: Isolated Test OTA → Orthogonal Legendre Extraction → SPI 16-Knot PWL ML LUT
GigaSphere includes an **exact `1×` replica of the Stage-1 Tier-A OTA** (`test_ota_tierA_macro`, isolated on 5 dedicated test pads) so $A(v_{\text{od}})$ can be measured directly at both `300 K` and `77 K` without touching the live ADC signal path:

1. **16-Point Gauss-Legendre Sweep:** Place `test_ota_tierA_macro` in a passive-only inverting feedback loop (`R_in = 10 kΩ`, `R_f = 20 kΩ`, `C_f = 220 pF`) with external drive common-mode set to:
   $$V_{\text{drive,cm}} = V_{\text{cmi}} + \frac{R_{\text{in}}}{R_f}(V_{\text{cmi}} - V_{\text{cmo}}) = 1.350 + 0.5(1.350 - 1.675) = 1.1875\text{ V}$$
   This locks the bare OTA pins to the exact Stage-1 operating point (`vip/vin = 1.350 V`, `vop/von = 1.675 V`). Sweep DC input across the 16 Gauss-Legendre nodes spanning $v_{\text{od}} \in [-1.71, +1.71]\text{ V}$ while measuring $A(v_{\text{od}}) = |v_{\text{od,ac}}|/|v_{\text{id,ac}}|$ at `1 kHz`.
2. **Orthogonal Legendre Projection (`scripts/python/fit_legendre_nl_lut.py`):** Fit the even part of $G_{\text{nom}}/A(u)$ on $u = y / y_{\max}$ ($y_{\max} = 0.95$) to even Legendre polynomials $(P_0, P_2, P_4, P_6)$ and integrate analytically using $\int_0^u P_{2k}(t)\,dt = \frac{P_{2k+1}(u) - P_{2k-1}(u)}{4k+1}$ to obtain orthogonal odd Legendre coefficients $(\alpha_1, \alpha_3, \alpha_5, \alpha_7)$.
3. **Exact Conversion to Hardware Monomials:**
   $$c_3 = \frac{1}{y_{\max}^3}\!\left(\frac{5}{2}\alpha_3 - \frac{35}{4}\alpha_5 + \frac{315}{16}\alpha_7\right), \quad c_5 = \frac{1}{y_{\max}^5}\!\left(\frac{63}{8}\alpha_5 - \frac{693}{16}\alpha_7\right), \quad c_7 = \frac{1}{y_{\max}^7}\!\left(\frac{429}{16}\alpha_7\right)$$
   Coefficients are projected onto non-negative 12-bit unsigned `Q0.14` integers (`c_q14 = round(c * 16384)`) and packaged into a 16-knot PWL ML LUT (`13'h1080 – 13'h10FF`, indexed by the 2-swing gain-drop observable $\rho$ in `Q0.16`) plus direct per-channel Stage `0–3` registers (`slot 5'h18 – 5'h1B`), then loaded into GigaSphere over Mode-0 SPI.
4. **Sample-Rate Parallel Correction (`nl_poly_corrector.sv`):** On every ADC clock cycle when `nl_corr_en = 1` (`CAL_5[1]`), for each enabled front-end stage $k \in \{0, 1, 2, 3\}$ (`nl_stage_en` via `CAL_5[5:4]`), the hardware computes the partial backend sum $B_k = D_{\text{lin}} - \sum_{j=0}^{k} w(j, D_j)$, normalizes $y_k = B_k / (w_2[k+1] - w_0[k+1])$ in `Q1.14`, and adds:
   $$\Delta_k = \left(w_2[k+1] - w_0[k+1]\right) \cdot \left(c_{3,k}\, y_k^3 + c_{5,k}\, y_k^5 + c_{7,k}\, y_k^7\right)$$
   In closed-loop Spectre-to-Xcelium verification (`TT 27 °C`), loading `c3 = 14, c5 = 92, c7 = 0` over SPI reduced 18-stage Peak INL16 from `18.29 LSB` to `6.02 LSB` (`3.0×`) and improved coherent FFT SNDR/SFDR by `+6.02 dB` / `+5.54 dBc`.

#### 3.4.3 Mode 1 (Optional): On-Chip Sigma-Delta Calibration DAC Path
The repository also contains a separable RTL subsystem (`src/nl_mode1_sd/` — `sd_dac_top`, `sd_legendre_cal`, `nl_delta_lut`) capable of sweeping a 1-bit/2nd-order Sigma-Delta calibration DAC through an external RC filter into the ADC front-end to measure INL and fit Legendre polynomials entirely on-chip without a Test OTA. Refer to `docs/dual_mode_nl_calibration_plan.md` and `docs/SigmaDelta_DAC_Analog_Spec.md` for details on enabling that optional build configuration.

#### 3.4.4 Alternating Linear ↔ Nonlinear ("Bootstrapping") Calibration (`bootstrap_cal_ctrl`)
Loading nonlinear coefficients (`c3, c5, c7`) after a single `nl_corr_en = 0` Phase-A linear calibration flattens intra-segment curvature, **but leaves a sharp `±2·Δ_0(0.475)` chord discontinuity right at the Stage-0 sub-ADC thresholds (`V_in = ±0.25·V_refd`)**, because Phase-A measured `w2[0] = B_A - B_B` without the nonlinear term active.

GigaSphere's synthesizable bootstrapping controller (`src/cal/bootstrap_cal_ctrl.sv`, enabled via `CAL_5[0] = 1`) solves this automatically by alternating **Phase-A Linear (`w0/w2`)** and **Phase-B Nonlinear** passes until either a fixed iteration count (`CAL_6[7:4]`, `1..15`) or an early-stopping convergence criterion (`CAL_9[4] = 1`, `|d_rho| ≤ CAL_9[3:0]` in `Q0.16` and `|Δw2| ≤ tol × 16`) is met:

1. **Mode 0 Fixed-NL / Test-OTA Re-Linearization (`CAL_5[2]=0, CAL_9[5]=1`):** Keeps SPI-loaded `(c3, c5, c7)` fixed and re-runs Phase-A linear calibration with `nl_corr_en = 1`, eliminating the threshold step jump in `1–2` passes.
2. **Mode 0 Autonomous 2-Swing PWL ML LUT (`CAL_5[2]=0, CAL_9[5]=0`):** Measures each stage's `V_cm` differential residual drop $d\rho_s = (M_{10,\text{cm}} - M_{00,\text{cm}}) / (w_2[s] - w_0[s])$ via `seq_div_64_32`, updates $\rho_s \leftarrow \text{clamp}(\rho_s + \frac{\mu}{8} d\rho_s)$ (`μ = CAL_6[3:0]`), queries `ml_pwl_lut`, writes `(c3, c5, c7, rho)` into `regfile`, and ends with a final aligned Phase-A pass.
3. **Mode 1 ΣΔ DAC Legendre Bootstrap (`CAL_5[2]=1`):** Alternates Phase-A linear calibration with `nl_mode1_top` ΣΔ-DAC sweeps and `512×9b` `nl_delta_lut` updates.

| Study Case (18-Stg Hybrid, `4%` cap MM) | Linear-Only (`LSB14`) | 1-Shot NL (`LSB14`) | Bootstrapped (`LSB14`) | Converged Iter (`tol=8..15`) |
| :--- | :---: | :---: | :---: | :---: |
| **`TT_27C` Spectre OTA (Test-OTA Fixed-NL, Python)** | `4.943` | `1.463` (`5.85 LSB16`) | **`0.809`** (`3.24 LSB16`) | `2` (`dw2 = 0`) |
| **`TT_77K` Spectre OTA (Test-OTA Fixed-NL, Python)** | `9.051` | `4.196` (`16.79 LSB16`) | **`1.652`** (`6.61 LSB16`) | `2` (`dw2 = 2`) |
| **`SS_85C` Spectre OTA (Test-OTA Fixed-NL, Python)** | `12.998` | `5.481` (`21.92 LSB16`) | **`2.825`** (`11.30 LSB16`) | `2` (`dw2 = 0`) |
| **`TT_27C` Fixed-NL (Xcelium `bootstrap_cal_tb`)** | `4.805` | `1.468` (`5.87 LSB16`) | **`1.010`** (`4.04 LSB16`) | `2` (`ST = 0x32`) |
| **Severe `A0=750, 18 dB` Mode-0 (Xcelium `bootstrap_cal_tb`)** | `5.498` | — | **`1.862`** (`rho=640`) | **`4` of `8`** (`ST = 0x34`) |
| **Severe `A0=750, 18 dB` + SHA NL (Mode-0+Mode-1 Cascade, Python)** | `11.114` | `4.115` (M0) / `3.022` (M1) | **`0.524`** | `4` (M0) + `1` (M1) |

### 3.5 Dual-Reference, Biasing, and Cryogenic (`77 K – 358 K`) Operation

Cryogenic (`77 K`) operation in `180 nm` CMOS poses a specific risk to standard BJT bandgap references: substrate PNP current gain $\beta$ collapses and base-emitter junction models lose accuracy below `~110 K`. GigaSphere mitigates this risk with a **redundant dual-reference architecture** (`vref_1p25v_dual_top`):
- **BJT Bandgap (`bgr_3p3_top_pd`):** Primary room-temperature / commercial `1.25 V` reference using `vpnp3` devices with a dedicated startup circuit and room/cryo trim bits.
- **Weak-Inversion CMOS Reference (`cmos_ref_1p25v_top`):** Parallel all-CMOS `1.25 V` reference verified down to `77 K` (`-200 °C`, cryo mode `ctrim = 2'b10`).
- **Output Disconnect & External Overdrive:** Independent power-down bits (`pd_bgr`, `pd_cmos`) disconnect the powered-down core from the `VREF_1P25` node. Powering down **both** cores places `VREF_1P25` in true **Hi-Z**, allowing an external lab reference to cleanly overdrive the chip via the `VREF_1P25` bypass pad.
- **Programmable `VCMO`, `VREFP`, `VREFN` & `VCMI`:** `refgen_vref_vcmo_top` generates a programmable output common-mode `VCMO` (`1.675 V` nominal) and symmetrically expands `VREFP = VCMO + VREFD/2` (`2.575 V`) and `VREFN = VCMO - VREFD/2` (`0.775 V`) around `VCMO`, buffered by low-power external-decap LDO buffers (`refgen_opt3_extcap_ldo`, `100 nF` single-ended + `1 µF` differential external caps). `refgen_vcmi_buf` derives `VCMI = 1.250 V × 27/25 = 1.350 V` with on-chip critically damped `200 pF + 1.51 kΩ` decoupling.
- **Bias Distribution (`ibias_top_3p3`):** Generates a digitally programmable `5 µA – 75 µA` (`5 µA` step, 4-bit + power-down) master bias current distributed to all 16 ADC channels plus a dedicated `50 µA` sink to the LVDS bias block.

### 3.6 Tier-4 TPDF Rounding Dither

When truncating the 24-bit calibrated internal word (`synced_adc_cal[23:0]`) to a 14-bit or 16-bit external output word, deterministic round-to-nearest introduces small periodic DNL spurs whenever the non-binary radix weights ($1.9^{-s}$) alias against binary output quantization levels. GigaSphere includes a lightweight **Triangular Probability Density Function (TPDF) rounding dither generator** (`src/correction/dnl_dither_gen.sv`, controlled via `SPARE[2]` and `SPARE[6]`) that adds two independent uniform LFSR noise words prior to truncation, cutting peak DNL by `~2×` (`0.1006 → 0.0521 LSB` verified in Xcelium).

---

## 4. GigaSphere Pads (Draft Bare Die Pad Ring)

> [!NOTE]
> **Draft Pad Ring:** The pad ring below is a **Preliminary Revision 1.0** floorplan for a 16-channel GigaSphere bare die (~`144` pads on a `92 µm` pitch, numbered counter-clockwise starting from Pad 1 at the top of the West edge, following the LArPix-v3 convention). Exact pad coordinates and final ESD cell assignments will be frozen after CSA macro integration and full-chip floorplanning.

### 4.1 Draft Pad Ring Allocation

The die is organized cleanly by noise domain to isolate sensitive analog charge inputs from high-speed digital switching while keeping the total count at **exactly `144` pads** (standard `LQFP-144` / `QFN-144` or `144`-pad bare die, **`~3.8–4.0 mm` per side** at `92 µm` pitch):
- **West Edge (Pads 1–36):** Analog Channel Inputs **`QIN<0:7>` paired immediately adjacent to `RF_FB<0:7>`** (minimum bondwire loop for external `0201`/`0402` `R_f`), grouped in pairs with `VSSA`/`VDDA3P3` guards, plus `ADC_TEST_P/N` and External Reference Bypass (`VREF_1P25`, `VREFP_EXT`, `VREFN_EXT`, `VCMO_EXT`, `VCMI_EXT`).
- **South Edge (Pads 37–72):** Analog Channel Inputs **`QIN<8:15>` paired with `RF_FB<8:15>`**, Master Bias (`RBIAS`), the **3-Pad Analog Monitor** (`PAD_VMON_P/N`, `PAD_IMON`), and the **5-Pad Isolated Tier-A Test OTA** (`PAD_TOTA_INP/N`, `PAD_TOTA_OUTP/N`, `PAD_TOTA_VCMFB`; its separated `ibias_bufp/n_20u` feeds are generated internally from `ibias_top_3p3` to save 2 pads).
- **East Edge (Pads 73–108):** High-Speed LVDS Data Outputs (`DOUT_P/N[0:7]`, `DCLK_P/N`) and `VDD_IO_3P3` / `VDD_IO_1P8` / `VDDD1P8` / `VDDD3P3` / `VSSD` power pairs.
- **North Edge (Pads 109–144):** High-Speed LVDS Data Outputs (`DOUT_P/N[8:15]`), Master Clock (`CLK_P/N`), Global Reset (`RST_N`), Mode-0 SPI Control (`SPI_CS_N`, `SPI_SCLK`, `SPI_POSI`, `SPI_PISO`), **2-Pad Dual-Mode Digital Monitor** (`PAD_DMON_0/1`), and Digital Core Power (`VDDD3P3`, `VDDD1P8`, `VDD_IO_3P3/1P8`, `VSSD`).

#### Table 2. GigaSphere Updated Pad Ring (144 Pads, Counter-Clockwise, with `16× RF_FB<0:15>`)

| West (1–36) | Pad Name | South (37–72) | Pad Name | East (73–108) | Pad Name | North (109–144) | Pad Name |
| :---: | :--- | :---: | :--- | :---: | :--- | :---: | :--- |
| 1 | `VDDA3P3` | 37 | `VSSA` | 73 | `VSSD` | 109 | `VSSD` |
| 2 | `VSSA` | 38 | `QIN<8>` | 74 | `VDD_IO_1P8` | 110 | `VDDD1P8` |
| 3 | `QIN<0>` | 39 | `RF_FB<8>` | 75 | `DOUT0_P` | 111 | `DOUT8_P` |
| 4 | `RF_FB<0>` | 40 | `QIN<9>` | 76 | `DOUT0_N` | 112 | `DOUT8_N` |
| 5 | `QIN<1>` | 41 | `RF_FB<9>` | 77 | `DOUT1_P` | 113 | `DOUT9_P` |
| 6 | `RF_FB<1>` | 42 | `VSSA` | 78 | `DOUT1_N` | 114 | `DOUT9_N` |
| 7 | `VSSA` | 43 | `QIN<10>` | 79 | `VSSD` | 115 | `DOUT10_P` |
| 8 | `QIN<2>` | 44 | `RF_FB<10>` | 80 | `DOUT2_P` | 116 | `DOUT10_N` |
| 9 | `RF_FB<2>` | 45 | `QIN<11>` | 81 | `DOUT2_N` | 117 | `VSSD` |
| 10 | `QIN<3>` | 46 | `RF_FB<11>` | 82 | `DOUT3_P` | 118 | `DOUT11_P` |
| 11 | `RF_FB<3>` | 47 | `VSSA` | 83 | `DOUT3_N` | 119 | `DOUT11_N` |
| 12 | `VDDA3P3` | 48 | `QIN<12>` | 84 | `VDD_IO_1P8` | 120 | `DOUT12_P` |
| 13 | `QIN<4>` | 49 | `RF_FB<12>` | 85 | `VSSD` | 121 | `DOUT12_N` |
| 14 | `RF_FB<4>` | 50 | `QIN<13>` | 86 | `DCLK_P` | 122 | `VDD_IO_1P8` |
| 15 | `QIN<5>` | 51 | `RF_FB<13>` | 87 | `DCLK_N` | 123 | `DOUT13_P` |
| 16 | `RF_FB<5>` | 52 | `VDDA3P3` | 88 | `VSSD` | 124 | `DOUT13_N` |
| 17 | `VSSA` | 53 | `QIN<14>` | 89 | `DOUT4_P` | 125 | `DOUT14_P` |
| 18 | `QIN<6>` | 54 | `RF_FB<14>` | 90 | `DOUT4_N` | 126 | `DOUT14_N` |
| 19 | `RF_FB<6>` | 55 | `QIN<15>` | 91 | `DOUT5_P` | 127 | `DOUT15_P` |
| 20 | `QIN<7>` | 56 | `RF_FB<15>` | 92 | `DOUT5_N` | 128 | `DOUT15_N` |
| 21 | `RF_FB<7>` | 57 | `VSSA` | 93 | `VDD_IO_3P3` | 129 | `VSSD` |
| 22 | `VSSA` | 58 | `RBIAS` | 94 | `VSSD` | 130 | `CLK_P` |
| 23 | `ADC_TEST_P` | 59 | `PAD_VMON_P` | 95 | `DOUT6_P` | 131 | `CLK_N` |
| 24 | `ADC_TEST_N` | 60 | `PAD_VMON_N` | 96 | `DOUT6_N` | 132 | `VDDD3P3` |
| 25 | `VSSA` | 61 | `VSSA` | 97 | `DOUT7_P` | 133 | `VSSD` |
| 26 | `VREF_1P25` | 62 | `PAD_IMON` | 98 | `DOUT7_N` | 134 | `RST_N` |
| 27 | `VREFP_EXT` | 63 | `VDDA3P3` | 99 | `VDDD1P8` | 135 | `SPI_CS_N` |
| 28 | `VREFN_EXT` | 64 | `PAD_TOTA_INP` | 100 | `VSSD` | 136 | `SPI_SCLK` |
| 29 | `VSSA` | 65 | `PAD_TOTA_INN` | 101 | `VDDD1P8` | 137 | `SPI_POSI` |
| 30 | `VCMO_EXT` | 66 | `VSSA` | 102 | `VSSD` | 138 | `SPI_PISO` |
| 31 | `VCMI_EXT` | 67 | `PAD_TOTA_VCMFB` | 103 | `VDDD3P3` | 139 | `VSSD` |
| 32 | `VSSA` | 68 | `PAD_TOTA_OUTP` | 104 | `VSSD` | 140 | `VDD_IO_3P3` |
| 33 | `VDDA3P3` | 69 | `PAD_TOTA_OUTN` | 105 | `VDDD1P8` | 141 | `PAD_DMON_0` |
| 34 | `VDDA3P3` | 70 | `VSSA` | 106 | `VSSD` | 142 | `PAD_DMON_1` |
| 35 | `VSSA` | 71 | `VDDA3P3` | 107 | `VDDD3P3` | 143 | `VDDD1P8` |
| 36 | `VDDA3P3` | 72 | `VSSA` | 108 | `VSSD` | 144 | `VSSD` |

### 4.2 Pad Functional Descriptions and Bypassing

#### Table 3. GigaSphere Pad Functional Summary

| Pad Name | Dir | Type | Description | Count | Recommended External Bypass / Termination |
| :--- | :---: | :---: | :--- | :---: | :--- |
| `QIN[15:0]` | IN | Analog | Sensor charge inputs to per-channel `csa_lna_3p3` front-end. | 16 | Guard-ringed to `VSSA`; adjacent to `RF_FB[k]` |
| `RF_FB[15:0]` | INOUT | Analog | Dedicated external SMD feedback resistor pad paired with each `QIN[k]`. | 16 | `0201`/`0402` `100 MΩ` (`τ_f=15 µs`), GND cut-out under body |
| `ADC_TEST_{P,N}` | IN | Analog | Differential test input to ADC when CSA/AAF bypass mux is enabled. | 2 | AC/DC coupled `V_cm = 1.675 V` |
| `VDDA3P3` | INOUT | Power | `3.3 V` nominal analog supply (CSAs, AAFs, ADC OTAs, references, test OTA). | 8 | `0.1 µF` C0G \|\| `10 µF` to `VSSA` |
| `VSSA` | INOUT | Ground | Quiet analog ground and channel input shielding (`2:1` ratio vs `VDDA3P3`). | 16 | Low-inductance star/plane return |
| `VDDD3P3` | INOUT | Power | `3.3 V` analog-domain clockgen (`adcpipe_clkgen`) & `3.3 V` MDAC switch logic supply. | 3 | `0.1 µF` \|\| `1 µF` to `VSSD` |
| `VDDD1P8` | INOUT | Power | `1.8 V` synthesized digital core supply (`gigasphere_dig_top`, SPI, calibration). | 5 | `0.1 µF` \|\| `1 µF` to `VSSD` |
| `VDD_IO_3P3` | INOUT | Power | `3.3 V` I/O supply for `3.3 V` LVDS / `PAD_DMON_0/1` CMOS drivers. | 2 | `0.1 µF` to `VSSD` |
| `VDD_IO_1P8` | INOUT | Power | `1.8 V` I/O supply for `1.8 V` LVDS-like data outputs and SPI pins. | 3 | `0.1 µF` to `VSSD` |
| `VSSD` | INOUT | Ground | Digital core and I/O ground return. | 16 | Tied to `VSSA` at single PCB star point |
| `VREF_1P25` | INOUT | Analog | Dual BJT/CMOS `1.25 V` reference output; Hi-Z external overdrive when both cores PD. | 1 | `100 nF` C0G to `VSSA` |
| `VREFP_EXT` | INOUT | Analog | `2.575 V` positive ADC reference output (`refgen_opt3_extcap_ldo`). | 1 | `100 nF` to `VSSA` + `1 µF` diff to `VREFN_EXT` |
| `VREFN_EXT` | INOUT | Analog | `0.775 V` negative ADC reference output (`refgen_opt3_extcap_ldo`). | 1 | `100 nF` to `VSSA` + `1 µF` diff to `VREFP_EXT` |
| `VCMO_EXT` | INOUT | Analog | `1.675 V` nominal ADC output common-mode bypass/sense pin. | 1 | Optional `10 nF` (damped on-chip) |
| `VCMI_EXT` | INOUT | Analog | `1.350 V` nominal ADC input common-mode bypass/sense pin. | 1 | Optional `10 nF` (damped on-chip) |
| `RBIAS` | INOUT | Analog | Optional external bias resistor / current injection hook (nominally NC). | 1 | NC in internal-bias mode |
| `CLK_{P,N}` | IN | Digital | Differential LVDS master sampling clock (`60–65 MHz` nominal). | 2 | `100 Ω` diff termination |
| `RST_N` | IN | Digital | Active-low asynchronous global reset (`1.8 V` CMOS). | 1 | `10 kΩ` pull-up to `VDDD1P8` |
| `SPI_CS_N` | IN | Digital | SPI Mode-0 active-low chip select (`1.8 V` CMOS). | 1 | `10 kΩ` pull-up to `VDDD1P8` |
| `SPI_SCLK` | IN | Digital | SPI Mode-0 clock (`f_sclk ≤ f_clk / 8`, `≤ 8 MHz` at `65 MHz` sysclk). | 1 | Series `33 Ω` optional |
| `SPI_POSI` | IN | Digital | SPI Primary-Out Secondary-In data (`1.8 V` CMOS). | 1 | — |
| `SPI_PISO` | OUT | Digital | SPI Primary-In Secondary-Out data (`1.8 V` CMOS). | 1 | — |
| `DOUT[15:0]_{P,N}` | OUT | Digital | High-speed differential LVDS serialized ADC data lanes (1 pair per channel). | 32 | `100 Ω` diff at FPGA RX |
| `DCLK_{P,N}` | OUT | Digital | Source-synchronous differential LVDS data clock. | 2 | `100 Ω` diff at FPGA RX |
| `PAD_VMON_{P,N}` | INOUT | Analog | Differential analog voltage monitor (`2×` RR Class-AB buffers + `P↔N` chop + Raw Kelvin). | 2 | `> 1 MΩ` DMM/scope; stable to `> 150 pF` |
| `PAD_IMON` | INOUT | Analog | Current-steering replica bias monitor (`20 kΩ` selectable on-chip I-to-V load). | 1 | External TIA or `10–20 kΩ` to `VSSA` |
| `PAD_DMON_{0,1}` | OUT | Digital | Dual-mode digital monitor (`2× 50 Ω` `3.3 V` CMOS OR `1× 3.3 V` cryo LVDS pair). | 2 | `50 Ω` coax or `100 Ω` diff in LVDS mode |
| `PAD_TOTA_IN{P,N}` | IN | Analog | Isolated Stage-1 Tier-A Test OTA differential inputs (`vip`/`vin`, `1.350 V` CM). | 2 | Cold PCB `R_in=10 MΩ`, `R_f=20 MΩ`, `C_f=22 pF` C0G (`10 Hz` AC) |
| `PAD_TOTA_OUT{P,N}` | OUT | Analog | Isolated Tier-A Test OTA buffered outputs (`vop`/`von`, `1.675 V` CM). | 2 | Connects to `R_f/C_f` and warm INA |
| `PAD_TOTA_VCMFB` | IN | Analog | External CMFB control input to Test OTA (`2 kΩ + 20 pF` on-chip filter; bypassable via on-chip `77 K` CMOS CMFB). | 1 | Warm CMFB integrator or tie `1.675 V` when `int_cmfb_en=1` |

---

## 5. GigaSphere Package

**TBD** — Initial prototype evaluation will be performed using wire-bonded bare die on a custom cryogenic/room-temperature characterization carrier PCB. A packaged variant (e.g., QFN/BGA) will be documented in a future revision.

---

## 6. Digital Electrical Interface

### 6.1 Clock Definition

GigaSphere receives a differential LVDS reference clock on `CLK_P` / `CLK_N` at **`65 MHz`** (`T_s = 15.38 ns`, operating range `60–65 MHz`), paired with an on-chip **`1.04 GHz` PLL** (`16 × 65 MHz`) and synchronous clock divider (`src/backend/lvds_ser_clk_div.sv`):
- **PLL Mode (`BACKEND_0[1] = 0`, default):** The `1.04 GHz` PLL clock (`pll_clk_1g04`) drives the `16:1` serializer in SDR mode, is divided by **`÷2`** to generate the **`520 MHz` DDR clock** (`clk_520m_ddr`), and is divided by **`÷8`** (`÷16` total) to generate the **`65 MHz` ADC / word clock** (`clk_65m_adc`).
- **PLL Bypass Mode (`BACKEND_0[1] = 1`):** Bypasses the PLL and routes the external clock directly into the divider (`ext_clk = clk`), supporting lower-rate bench bring-up or direct external fast-clock injection (DDR clock = `ext_clk / 2`, word clock = `ext_clk / 16`).
- **Per-Channel Sampling Phases:** Each channel's `adcpipe_clkgen` (`3.3 V` domain) generates non-overlapping two-phase sampling clocks `phi1`/`phi2` (plus advanced bottom-plate sampling phases `phi1p`/`phi2p`, nominal non-overlap `~650 ps`) and exports `1.8 V` level-shifted `clk1`/`clk2` to the digital core.
- **Digital Core:** `gigasphere_dig_top` (`1.8 V` domain) runs synchronously on `clk`, with `cal_engine` clocked on `clk2` and `correction_logic` alternating across `clk2`/`clk1` to match the physical pipeline stages.

### 6.2 SPI Configuration & Diagnostic Interface

All configuration, calibration control, status polling, weight/LUT loading, and LVDS-free waveform readout occur over a standard **4-wire SPI Mode-0 (`CPOL = 0, CPHA = 0`)** peripheral interface (`SPI_CS_N`, `SPI_SCLK`, `SPI_POSI`, `SPI_PISO`):
- **Clock Rate Constraint:** External `SPI_SCLK` is synchronized onto `clk` via a 2-FF synchronizer inside `spi_peripheral.sv`; therefore:
  $$f_{\text{SCLK}} \le \frac{f_{\text{clk}}}{8} \quad (\text{e.g., } f_{\text{SCLK}} \le 8.125\text{ MHz at } f_{\text{clk}} = 65\text{ MHz})$$
- **24-Bit Single-Byte Frame (MSB-First):**
  - `Bit [23]` — `RW`: `1'b1` = Write, `1'b0` = Read.
  - `Bits [22:21]` — Reserved (`2'b00`).
  - `Bits [20:8]` — `ADDR[12:0]`: Flat 13-bit register address.
  - `Bits [7:0]` — `DATA[7:0]`: Write payload on `SPI_POSI` (for writes) or readback byte shifted out on `SPI_PISO` (for reads).
- **Multi-Byte Auto-Increment Burst:** Keeping `SPI_CS_N` asserted low after bit 23 automatically increments `ADDR` by `+1` for every additional 8 `SPI_SCLK` cycles. This enables fast bulk loading of the 128-byte 16-knot PWL ML LUT (`13'h1080–13'h10FF`) or 3-byte calibration weights in a single SPI transaction.

```
SPI_CS_N  ‾‾\_______________________________________________________________________/‾‾
SPI_SCLK  ____/‾\_/‾\_/‾\_ ... _/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_/‾\_ ... (burst +8 clks)
SPI_POSI  ----<RW><0><0><   ADDR[12:0] (13 bits)   ><  WDATA[7:0] (or 8'h00 on RD) >---
SPI_PISO  ------------------------------------------<  RDATA[7:0] (on RD, MSB->LSB) >---
          |<----------- 16-bit Header ------------->|<------- 8-bit Data Byte ------>|
```

### 6.3 Reset & Default-Reload Timing

- **Hardware Reset (`RST_N`):** Active-low asynchronous reset (`assert ≥ 4 clk cycles`). Clears all calibration FSMs, FIFOs, sticky status flags, and loads all configuration registers (`0..63`), default hybrid/uniform weights (`w0`, `w2`), and the SPICE-seeded 16-knot PWL ML LUT defaults.
- **Soft Reloads (SPI-Triggered):**
  - `CAL_0[1]` (`load_calib_defaults`): Asserting `1` reloads all channels' `w0`/`w2` weights to their default radix table (respecting `CAL_8[6]` hybrid mode) and clears `adc_gain`/`adc_offset`. Must be cleared back to `0` before starting calibration.
  - `CAL_0[2]` (`load_config_defaults`): Asserting `1` resets `config_bits[0:55]` and `tb_cfg_bits[0:7]` to power-on defaults.
  - `CAL_5[7]` (write `1`): Reloads the 16-knot PWL ML LUT (`13'h1080–13'h10FF`) to its factory SPICE-seeded defaults.

### 6.4 High-Speed LVDS Data I/O & 16:1 DDR/SDR Serializer

Each ADC channel's calibrated 24-bit output is sliced to 16 bits (`BACKEND_0[7:6]`) and serialized by `lvds_backend_top` (`src/backend/ser16_ddr_sdr.sv` + `lvds_ser_clk_div.sv`):
- **DDR Mode (`BACKEND_0[2] = 1`, default):** Transmits 16 bits per `65 MHz` ADC word on **both edges** of the **`520 MHz` `lvds_dclk`** (`1.04 Gbps/ch`).
- **SDR Mode (`BACKEND_0[2] = 0`):** Transmits 16 bits per word on rising edges of the **`1.04 GHz` `lvds_dclk`**.
- **Framing & Link Bring-Up:** Supports MSB-first (`BACKEND_0[3]=0`, default) or LSB-first (`1`), plus programmable 16-bit training pattern injection (`BACKEND_0[4]=1`, pattern `0` = `{BACKEND_4, BACKEND_3}` default `16'hABCD`, pattern `1` = `{BACKEND_6, BACKEND_5}` default `16'h1234`).

GigaSphere provides two cryo-verified LVDS transceiver families biased from a single `50 µA` current sink (`lvds_bias`):
1. **Standard `3.3 V` LVDS (`lvds_3p3_tx`/`rx`):** Standards-compliant (`±350 mV` across `100 Ω`), programmable output common-mode (`cm_sel[1:0]`, nominal `1.65 V`), verified down to `-200 °C` (`77 K`). Used on `PAD_DMON_0/1` (in LVDS mode) and high-swing long-coax links.
2. **Low-Power `1.8 V` LVDS-Like (`lvds_1p8_tx`/`rx`):** Uses `1.8 V` devices with programmable common-mode (`0.90 V` nominal) for low-power per-channel serialized ADC data transmission (`DOUT[15:0]_{P,N}`) inside the cryostat.

---

## 7. GigaSphere Specifications

> [!IMPORTANT]
> Values below reflect **verified pre-silicon TSMC `180 nm` Spectre & Xcelium simulation results** (TT `27 °C`, commercial `-40 °C..+85 °C`, and cryogenic `-200 °C / 77 K` corners). Update after silicon characterization.

### 7.1 Power Supplies

#### Table 4. GigaSphere Power Supply Specifications

| Specification | Pad Name | Nominal | Operating Range | Units | Notes |
| :--- | :--- | :---: | :---: | :---: | :--- |
| Analog Core Supply | `VDDA3P3` | `3.3` | `3.135 – 3.40` | V | Thick-oxide SOA `< 3.4 V` steady, `< 3.6 V` transient |
| Analog Clockgen Supply | `VDDD3P3` | `3.3` | `3.135 – 3.40` | V | Powers `adcpipe_clkgen` & `3.3 V` MDAC switch drivers |
| Digital Core Supply | `VDDD1P8` | `1.8` | `1.62 – 1.98` | V | Synthesized `gigasphere_dig_top`, SPI, cal engines |
| Digital I/O Supplies | `VDD_IO_3P3` / `1P8` | `3.3` / `1.8` | `±5%` | V | LVDS & `DMON` pad drivers |
| Per-Channel ADC Core Power | `VDDA3P3` + `VDDD3P3` | `~13.3` (analog) / `~37.2` (tot w/ clk) | — | mW/ch | Verified `adcpipe_core_18stg` TT `27 °C` (`60–65 MS/s`) |
| Test-Bus Standby Power | `VDDA3P3` | `< 0.01` | — | mW | All test blocks (`VMON`, `TOTA`, `TEMP`, `DMON`) power down cleanly (`en = 0`) |

### 7.2 Analog Specifications

#### Table 5. GigaSphere Analog Specifications (Pre-Silicon Verified)

| Specification | Value | Units | Notes / Conditions |
| :--- | :---: | :---: | :--- |
| Number of Channels | `16` | ch | Independent 18-stage pipelined ADCs + shared aux |
| Target Sampling Rate | `60 – 65` | MS/s | `T_s = 15.38 – 16.67 ns`; non-overlap `~650 ps` |
| Differential Full-Scale Input (`V_FS`) | `3.60` (`±1.80`) | Vpp-diff | `VREFP = 2.575 V`, `VREFN = 0.775 V`, `VREFD = 1.800 V` |
| Input / Output Common-Mode (`VCMI` / `VCMO`) | `1.350` / `1.675` | V | Critically damped on-chip decoupling (`1.51 kΩ + 200 pF`) |
| AAF Filter (`3rd-Order Bessel S2D MFB`) | `15, 20, 25, 30` | MHz | `-3 dB` prog. via `AAF_BW[1:0]`; `POL_SEL` hole/elec; `G=1.8 V/V`; `≤ 2.5 mW/ch` |
| Stage-1 Sub-ADC Thresholds (`V_th±`) | `±0.450` (`4:1` SC) | V | Measured `+0.460..+0.508 / -0.416 V` across 5 PVT corners |
| Calibration Threshold Diff (`V_thresh_diff`) | `0.423 – 0.436` | V | `5/5` PVT corners PASS (`12.5 mV` spread) |
| Stage-1 MDAC Linearity (Mode Z, `0.35 V` amp) | `70.0 – 97.0` dBc / `11.3 – 15.2` b | SFDR / ENOB | `TT = 97.04 dBc / 15.21 b`; `SS_85C = 93.23 dBc / 13.38 b` |
| Isolated Test OTA Open-Loop Gain (`TT 27 °C`) | `42.1 → 34.5` | dB | Over `±1.64 V` swing; `vip_cm = 1.348 V`, `vop_cm = 1.669 V` |
| Isolated Test OTA Open-Loop Gain (`TT 77 K`) | `55.2 → 41.3` | dB | Over `±1.67 V` swing; converged at `-200 °C` w/ on-chip CMFB |
| `VMON` Buffer (`testbuf_rr_ab_3p3`, `150 pF`) | `2.52` MHz, `0.000` dB peak | BW / Peaking | `< ±1.5 mV` error over `[0.775, 2.575] V`; `DC gain = -0.0029 dB` |
| Temp Sensor PTAT Slope (`113–358 K`) | `0.259` (MOS) / `0.176` (BJT) | mV/K | Dual `1:8 nmos3v_mis` (`250 nA`) + `1:8 vpnp3` (`5 µA`) |
| Process Monitor Ring Osc (`ring_osc_3p3_procmon`) | `5.81` (`TT 27°C`), `8.33` (`77 K`) | MHz (`÷64`) | `31`-stage `3.3 V` ring (`372 MHz` raw TT) + `6`-stage `÷64` static CMOS divider; `3.75–7.96 MHz` SS–FF, `0.3 nA` standby |
| Operating Temperature Range | `77 – 358` (`-196` to `+85`) | K (°C) | Cryo mode uses CMOS reference (`ctrim = 2'b10`) & MOS temp sensor |

### 7.3 Digital & Calibration Specifications

#### Table 6. GigaSphere Digital & Calibration Specifications

| Specification | Value | Units | Notes |
| :--- | :---: | :---: | :--- |
| Pipeline Stages / Calibrated Stages | `18` / `8` (default `7` or `8`) | stages | `STG 0..7` cal (`G=1.9`), `STG 8..16` ruler (`G=2.0`), `STG 17` 2b flash |
| Internal Weight / Accumulator Width | `24` / `40` | bits | Signed 24-bit weights (`1 sign + 1 headroom + 18 stg + 4 frac`) |
| Nominal Calibrated Resolution | `14` (`> 12` ENOB target) | bits | `16-bit` / `24-bit` internal diagnostic precision |
| Phase-A Averaging Range | `2^0 – 2^15` (`1 – 32,768`) | cycles/sub-step | Programmable via `CAL_1[6:3]` (`meas_cycles`) |
| Phase-B NL Corrector | `c3·y³ + c5·y⁵ + c7·y⁷` | `Q0.14` (12-bit) | Parallel sample-rate on Stages `0–3`; 16-knot PWL ML LUT |
| Closed-Loop SPI Legendre Improvement | `18.29 → 6.02` LSB16 INL | `3.0×` | Coherent FFT via SPI `SNAP`: SNDR `+6.02 dB`, SFDR `+5.54 dBc` |
| Bootstrapping Calibration (`bootstrap_cal_ctrl`) | `1–15` iters or auto-stop | `CAL_5/6/9` | `TT_27C`: `1.468 → 1.010 LSB14`; Severe: `5.498 → 1.862 LSB14` (`4` iters) |
| High-Speed Serializer (`lvds_backend_top`) | `16:1` DDR / SDR | `1.04 Gbps/ch` | `1.04 GHz` PLL → `÷2` (`520 MHz` DDR) → `÷8` (`65 MHz` word) + bypass |
| SPI Mode & Max Clock | Mode-0, `f_clk / 8` | — | Flat 13-bit address space; auto-increment burst R/W |
| On-Chip SPI Capture FIFO (`snap_capture_fifo`) | `16 × 24` | bits | Programmable `16-bit` `SNAP_STRIDE` decimation (`1 – 65,536`) |
| Silicon / RTL Revision ID (`CHIP_ID_REV`) | `8'h12` | hex | Read-only at `13'h1046` |

---

## 8. Operating Modes & Test Modes

### 8.1 Normal Acquisition & Output Formatting

During normal operation (`CAL_0[0] = 0`, `FORCE_0[0] = 0`), each enabled channel continuously converts `QIN[k]` at `clk` and outputs the 24-bit calibrated word on `synced_adc_cal[ch]` (serialized over LVDS). Two register fields control output formatting:
- **`adc_output_format` (`CAL_0[3]`):** `0` = signed two's-complement (default); `1` = offset binary (MSB inverted).
- **`adc_output_select` (`ADC_1[7:6]`):**
  - `2'b00` / `2'b01`: Calibrated ADC word (`cal_unit_adc_out`, or LMS diagnostic weight stream when `lms_diag_mode = 1` during calibration).
  - `2'b10`: Raw time-aligned `synced_lsb[0:17]` placed on `synced_adc_cal[17:0]` (for sub-ADC debug).
  - `2'b11`: Raw time-aligned `synced_msb[0:17]` placed on `synced_adc_cal[17:0]`.

### 8.2 Phase-A Calibration Modes (Direct Averaging vs. Iterative LMS)

1. Select channels to calibrate via the 16-bit mask `CAL_CH_EN_LO` (`13'h1022`) and `CAL_CH_EN_HI` (`13'h1023`) (default `16'hFFFF`, all channels enabled).
2. Configure `CAL_8` (`13'h1027 = 8'hFF` for 8 calibrated stages, hybrid `G=2.0` backend defaults, and Stage-17 2-bit flash enabled) and `CAL_1` (`meas_cycles = CAL_1[6:3]`, `cal_stages[2:0] = CAL_1[2:0]`).
3. Enable `V_cm` offset calibration & subtraction via `CAL_5[6] = 1`.
4. Choose `CAL_0[6] = 0` (Direct Averaging) or `1` (Iterative LMS, setting `CAL_2[3:0] = lms_mu_shift`, `CAL_2[7:4] = lms_iters`, `CAL_0[7] = lms_sign_only`, `CAL_1[7] = lms_diag_mode`).
5. Write `CAL_0[0] = 1` to start calibration. Poll `STATUS_BUSY_LO/HI` (`13'h1040–1041`) or sticky `STATUS_DONE_LO/HI` (`13'h1042–1043`, W1C). Once `done == 1`, deassert `CAL_0[0] = 0` to return `cal_engine_fsm` to `IDLE`.

### 8.3 Phase-B Nonlinear Correction & Bootstrapping Calibration Modes

**Manual Nonlinear Correction (`CAL_5[0] = 0`):**
1. Load the 16-knot PWL ML LUT (`13'h1080 – 13'h10FF`, 8 bytes/knot: `{rho, c3, c5, c7}`) and/or per-channel Stage `0–3` coefficients (`addr[12] = 0`, `slot = 5'h18..5'h1B`) over SPI.
2. Select which front-end stages are corrected via `CAL_5[5:4]`:
   - `2'b01` → Stage `0` only (`4'b0001`)
   - `2'b10` → Stages `0–1` (`4'b0011`)
   - `2'b11` → Stages `0–2` (`4'b0111`)
   - `2'b00` → Stages `0–3` (`4'b1111`)
3. Set `CAL_5[1] = 1` (`nl_corr_en`) to activate sample-rate parallel polynomial correction in `nl_poly_corrector` (and/or `CAL_5[3] = 1` to enable the Mode-1 `512×9b` `nl_delta_lut`).

**Autonomous Bootstrapping Calibration (`CAL_5[0] = 1`, `bootstrap_cal_ctrl`):**
- **Mode 0 Fixed-NL / Test-OTA Re-Linearization (`CAL_5[2]=0, CAL_9[5]=1`):** Preload `(c3, c5, c7)` via SPI, set `CAL_6 = 8'h27` (`2` passes), `CAL_9 = 8'h28`, `CAL_5 = 8'h51`, and pulse `CAL_0 = 8'h01`.
- **Mode 0 Autonomous 2-Swing PWL ML LUT (`CAL_5[2]=0, CAL_9[5]=0`):** Configure max iterations (`CAL_6[7:4]`, e.g., `4` or `8`), damping (`CAL_6[3:0]`, default `7` = `7/8`), and optional early-stop (`CAL_9[4]=1`, `tol = CAL_9[3:0]` in `Q0.16` LSBs); set `CAL_5 = 8'h41` and pulse `CAL_0 = 8'h01`. Poll `STEP_STATUS` (`13'h1047`: `[6] boot_busy`, `[5] boot_converged`, `[4] boot_done`, `[3:0] boot_iters_taken`). Read back converged `(c3, c5, c7, rho)` from slots `5'h18..5'h1B`.
- **Mode 1 ΣΔ-DAC Legendre Bootstrap (`CAL_5[2]=1`):** Configure `CAL_7` (`[7:6]` settle, `[5:4]` `n_steps_log2 = 4+val`, `[3:0]` `avg_log2`), set `CAL_5 = 8'h45`, and pulse `CAL_0 = 8'h01`.

**LVDS Serializer & Training Pattern Mode (`BACKEND_0..6`):**
- Select slice (`BACKEND_0[7:6]`), bit order (`BACKEND_0[3]`), `ddr_mode` (`BACKEND_0[2]=1` for `520 MHz` DDR / `0` for `1.04 GHz` SDR), and `pll_bypass` (`BACKEND_0[1]`).
- For FPGA word alignment, write `BACKEND_0[4] = 1` (`test_pat_en`) and `BACKEND_0[5] = 0` (`16'hABCD` from `BACKEND_4/3`) or `1` (`16'h1234` from `BACKEND_6/5`), then clear `BACKEND_0[4] = 0` for live ADC data.

### 8.4 External Manual Stage-Force & Correction-Logic Test Modes

- **Manual Stage Force (`FORCE_0..2`, `13'h102C – 13'h102E`):** Setting `FORCE_0[0] = 1` (`extern_force_enable`) overrides the internal `cal_engine` and directly drives `adc_calibrate_stage[FORCE_0[4:2]]`, `force_refp`, `force_refn`, `force_cm`, `force_msb`, `force_lsb`, `caldac_ctrl`, and `clear_regs` from SPI. Useful for static DC bench verification of individual MDAC X/Y/Z paths.
- **Correction-Logic Self-Test (`CAL_0[4]`):** Setting `test_correction_logic = 1` multiplexes internal test patterns into `correction_logic` in place of live ADC decisions.

### 8.5 Single-Step Calibration Debug Mode (`STEP_PAUSE`)

To inspect every intermediate weight measurement during silicon bring-up:
1. Select the target channel in `DIAG_SEL[3:0]` (`13'h103A`).
2. Set `STEP_CTRL[0] = 1` (`cal_step_mode`, `13'h1039`) before starting Phase-A calibration (`CAL_0[0] = 1`).
3. After every `WRITE_EN` strobe, `cal_engine_fsm` halts in `STEP_PAUSE` and sets `STEP_STATUS[7] = 1` (`13'h1047`).
4. Read `STEP_META` (`13'h1048`: `{1'b0, phase[1:0], sub_step, stage[3:0]}`) and the 24-bit written word `STEP_MEAS_B0..B2` (`13'h104C – 104E`) over SPI.
5. Write `STEP_CTRL = 8'h03` (`cal_step_go_w1p = 1`) to advance exactly one calibration step, or write `STEP_CTRL = 8'h00` to resume free-running calibration.

### 8.6 LVDS-Free SPI Snapshot, `SNAP_STRIDE` FIFO & Coverage Diagnostics

GigaSphere can capture full-resolution ADC codes, raw stage decisions, and coherent FFT waveforms **entirely over SPI without bringing up the high-speed LVDS links**:
- **Atomic Snapshot (`snap_trig`):** Select channel in `DIAG_SEL[3:0]` and write `STEP_CTRL[5] = 1` (`snap_trig_w1p`). This atomically latches `{synced_adc_cal, synced_msb, synced_lsb}` on a single clock edge into `SNAP_ADC_B0..B2` (`13'h1070–1072`), `SNAP_MSB_B0..B2` (`13'h1073–1075`), and `SNAP_LSB_B0..B2` (`13'h1076–1078`).
- **`SNAP_STRIDE` Decimated `16×24b` FIFO:** Program 16-bit stride $S$ in `SNAP_STRIDE_LO/HI` (`13'h103B–103C`, captures 1 sample every $S + 1$ clocks — e.g., coherent undersampling of a continuous sinewave!), pulse `STEP_CTRL[7] = 1` (`diag_clear_w1p`), and set `STEP_CTRL[6] = 1` (`snap_fifo_en`). Poll `FIFO_STATUS` (`13'h104B`: `{ovf, 2'b0, count[4:0]}`). Reading `SNAP_ADC_B0`, `B1`, then `B2` (`13'h1072`) pops one 24-bit entry from the FIFO.
- **Min/Max & Sticky Stage Decision Coverage:** Continuously updated for `diag_ch_sel` (cleared via `STEP_CTRL[7] = 1`):
  - `DIAG_MIN_B0..B2` (`13'h1079–107B`) and `DIAG_MAX_B0..B2` (`13'h107C–107E`): signed 24-bit minimum and maximum codes observed.
  - `STAGE_COV_DATA` (`13'h107F`): reads byte `DIAG_SEL[5:4]` (`0, 1, 2`) of the 18-bit sticky flag word selected by `DIAG_SEL[7:6]` (`00 = d00_seen`, `01 = d01_seen`, `10 = d10_seen`, `11 = bubble11_seen`). Healthy operation shows `d00/d01/d10` active across exercised stages and `bubble11 == 18'd0`.

### 8.7 Analog Voltage Monitor (`PAD_VMON_P/N`), Chop, and Raw Kelvin Bypass

The analog voltage monitor observes **strictly DC / quasi-static references, biases, thresholds, and temperature-sensor voltages** (zero switches ever touch high-speed MDAC signal nodes) through 2-level `5 kΩ` T-switch muxes (`t_switch_amux_cell` → `amux_ch_slice` → `amux_global_top`):
- **Buffered Mode (Default):** Dual matched `3.3 V` rail-to-rail-input Class-AB unity-gain buffers (`testbuf_rr_ab_3p3`) with selectable `100 Ω` cable-isolation resistor (`AMON_1[0] = amux_riso_en`) drive `> 150 pF` cryostat coax with `0.000 dB` peaking.
- **`P↔N` Polarity Chop:** Toggling `vmon_chop` swaps `BUF_P` and `BUF_N` inputs; taking $\frac{1}{2}(V_{\text{diff,norm}} - V_{\text{diff,chop}})$ cancels buffer offset $V_{\text{os}}$ to `< 50 µV`.
- **Hi-Z Raw Kelvin Bypass (`AMON_1[1] = amux_raw_en`):** Disables both buffers (`en = 0` → true Hi-Z output disconnect) and closes parallel raw Kelvin TGATE switches directly to `PAD_VMON_P/N` for `6.5`-digit DMM reference verification (`> 10 GΩ` input impedance).

### 8.8 Current Monitor (`PAD_IMON`)

`imon_mux_top` steers `1:1` replica bias currents (master reference, channel OTA bias, LVDS bias, reference buffer bias) either to `PAD_IMON` (when selected via `AMON_1[4:2]`) or to an internal dump rail (`vdump`) so unselected replicas never saturate. Setting `AMON_1[5] = 1` (`imon_rload_en`) connects a `20 kΩ` on-chip `rphpoly_mis` I-to-V load (`20 mV/µA`) directly to `VSSA` for direct voltage readout.

### 8.9 Dual-Mode Digital Monitor (`PAD_DMON_0/1`)

`dmon_mux_div` routes any 2 of 19 internal digital signals (`clk`, `clk1`, `clk2`, `busy`, `core_we`, `overflow`, `force_*`, `caldac_ctrl`, `synced_msb[ch][stg]`, `synced_lsb[ch][stg]`, `cal_step_paused`, `ring_osc_pulse`, `sclk`, `|busy`) through independent synchronous frequency dividers (`/1, /4, /16, /64` via `DMON_0_CFG[6:5]` and `DMON_1_CFG[6:5]`) to `dmon_io_dual_3p3`:
- **CMOS Mode (`DMON_1_CFG[7] = 0`):** `PAD_DMON_0` and `PAD_DMON_1` operate as **two independent `50 Ω` source-terminated `3.3 V` CMOS outputs**.
- **Cryo LVDS Mode (`DMON_1_CFG[7] = 1`):** `PAD_DMON_0/1` switch to a **single cryo-verified `3.3 V` differential LVDS TX pair (`lvds_3p3_tx`)** streaming `dmon_out0` at full `65–100 MHz` over long cryostat coax.

### 8.10 On-Chip `77 K – 360 K` Die Temperature Sensor & Process Ring Oscillator

- **Temperature Sensor (`temp_sensor_77k_360k`):** Routed to `PAD_VMON_P/N`. Combines a `1:8` `vpnp3` BJT PTAT core (`5 µA` bias, `0.176 mV/K` over `130–360 K`) and a `1:8` weak-inversion `nmos3v_mis` core (`250 nA` bias, `0.259 mV/K`, functional down to `77 K`).
- **Process / Cryo Ring Oscillator (`ring_osc_3p3_procmon` & `RING_OSC`, `13'h102A`):** Setting `RING_OSC[0] = 1` enables the physical 31-stage `3.3 V` gated ring oscillator (`1× logic3p3_NAND2X1` + `30× logic3p3_INVX1`, `0.3 nA` standby when `en = 0`) followed by a 6-stage static CMOS `÷64` ripple divider (`dff_div2_3p3`). The divided monitor output `ro_clk_div64` (`5.81 MHz` at `TT 27 °C`, `8.33 MHz` at `TT 77 K`, `3.75 MHz` at `SS 85 °C`, `7.96 MHz` at `FF -40 °C`) routes directly through `PAD_DMON_0/1` (`sel = 16`, optionally further divided by `/4, /16, /64` inside `dmon_mux_div` for low-BW cryostat coax) and clocks the 16-bit SPI-readable `RING_OSC_CNT` (`13'h1049–104A`, cleared via `STEP_CTRL[7] = 1`).

### 8.11 Isolated Tier-A Test OTA (`test_ota_tierA_macro`) Measurement Protocol

Enable via `AMON_1[6] = 1` (`tota_en`) and select internal `77 K` CMOS CMFB via `AMON_1[7] = 1` (`tota_int_cmfb_en`) or external warm CMFB integrator via `AMON_1[7] = 0` (`PAD_TOTA_VCMFB`). Connect the passive-only cold PCB (`R_in = 10 kΩ`, `R_f = 20 kΩ`, `C_f = 220 pF` C0G), set drive common-mode to **`1.1875 V`**, sweep 16 Gauss-Legendre points across `vid_dc ∈ [-0.855, +0.855] V` with a `10 mV` `1 kHz` AC tone, run `fit_legendre_nl_lut.py`, and load the resulting `.hex` table over SPI into `13'h1080–13'h10FF` and `slot 5'h18`.

---

## 9. Configuration Register Map

> **Notation:** Reset defaults use Verilog HDL notation (e.g., `8'hA3`, `1'b0`, `4'd8`), matching the LArPix-v3 convention.

### 9.1 Flat 13-Bit Address Space Overview

| Address Range (`ADDR[12:0]`) | Bank | Access | Description |
| :--- | :--- | :---: | :--- |
| `13'h0000 – 13'h0FFF` (`addr[12] = 0`) | **Per-Channel Bank** | R/W | `{1'b0, ch[3:0], wsel, slot[4:0], byte[1:0]}`: 16 channels × 18-stage weights (`w0`/`w2`), `adc_gain`/`adc_offset` (`slot 5'h1F`), and Stage `0–3` NL coeffs (`slot 5'h18–5'h1B`). |
| `13'h1000 – 13'h1037` (`0..55`) | **Global Config** | R/W | Core analog front-end, references, calibration, overflow, ring osc, manual force, monitor, and backend controls. |
| `13'h1038 – 13'h103F` (`56..63`) | **Test-Bus Config** | R/W | `AMON_1`, `STEP_CTRL`, `DIAG_SEL`, `SNAP_STRIDE_LO/HI`, `DMON_0_CFG`, `DMON_1_CFG`, `DMON_STG_CFG`. |
| `13'h1040 – 13'h107F` (`64..127`) | **Status & Diagnostics** | RO / W1C | `BUSY`, `DONE`, `OVF`, `CHIP_ID_REV (0x12)`, `STEP_*`, `RING_OSC_CNT`, `FIFO_STATUS`, `DIAG_BASE`, `CH_STATUS`, `SNAP_ADC/MSB/LSB`, `DIAG_MIN/MAX`, `STAGE_COV_DATA`. |
| `13'h1080 – 13'h10FF` (`128..255`) | **16-Knot PWL ML LUT** | R/W | 16 knots × 8 bytes/knot (`rho, c3, c5, c7` as 12-bit little-endian pairs). |

### 9.2 Global Configuration Registers (`13'h1000 – 13'h103F`)

#### Table 7. Global & Test-Bus Configuration Registers

| Reg (Dec / Hex) | Name | Bits | Default | Description |
| :---: | :--- | :---: | :---: | :--- |
| `0` / `13'h1000` | `BUFFER` | `[7:0]` | `8'hA3` | Input buffer bias and mode configuration. |
| `1` / `13'h1001` | `AAF_0` | `[7:0]` | `8'h01` | `{[7] rsvd, [6] AAF_BIPOLAR, [5] AAF_BYPASS, [4] POL_SEL (0=hole,1=elec), [3] AAF_PD, [2] rsvd, [1:0] AAF_BW (15/20/25/30 MHz)}` (renamed from legacy `SHA_0`). |
| `2` / `13'h1002` | `AAF_1` | `[7:0]` | `8'h00` | `{[7:2] AAF_OFFSET_TRIM[5:0], [1:0] AAF_GAIN (00=1x, 01=2x, 10=4x, 11=8x)}` (renamed from legacy `SHA_1`). |
| `3–7` / `13'h1003–1007` | `SHA_2..6` | `[7:0]` | `8'h00`/`8'h33` | Legacy reserved/spare registers (unused in SHA-less ADC). |
| `8` / `13'h1008` | `ADC_0` | `[7:0]` | `8'h0B` | ADC core analog bias & mode configuration. |
| `9` / `13'h1009` | `ADC_1` | `[7:6]` | `2'b00` | `adc_output_select`: `00/01` = calibrated/LMS diag, `10` = raw `synced_lsb`, `11` = raw `synced_msb`. |
| `10–23` / `13'h100A–1017` | `REF_0..13` | `[7:0]` | *See Note 1* | BJT bandgap (`bgr_3p3_top_pd`), `VCMO`/`VREFD` DACs, `VREFP`/`VREFN` buffer trims, `ibias_top_3p3` (`5–75 µA`). |
| `24–30` / `13'h1018–101E` | `CMOS_REF_0..6` | `[7:0]` | *See Note 2* | Cryo CMOS reference (`cmos_ref_1p25v_top`) enable, `ctrim[1:0]` (`2'b10` for `77 K`), and trim bits. |
| `31` / `13'h101F` | `CAL_0` | `[0]` | `1'b0` | `calibrate`: `1` = start Phase-A calibration on unmasked channels. |
| | | `[1]` | `1'b0` | `load_calib_defaults`: `1` = reload default `w0`/`w2` & zero `adc_gain`/`adc_offset`. |
| | | `[2]` | `1'b0` | `load_config_defaults`: `1` = reload all config registers to reset defaults. |
| | | `[3]` | `1'b0` | `adc_output_format`: `0` = two's complement, `1` = offset binary. |
| | | `[4]` | `1'b0` | `test_correction_logic`: `1` = inject internal test pattern into `correction_logic`. |
| | | `[5]` | `1'b0` | `edge_select`: `0` = nominal sampling edge, `1` = `180°` phase shift. |
| | | `[6]` | `1'b0` | `cal_mode`: `0` = Direct Averaging, `1` = Iterative LMS. |
| | | `[7]` | `1'b0` | `lms_sign_only`: `0` = sign×magnitude LMS, `1` = sign-only LMS. |
| `32` / `13'h1020` | `CAL_1` | `[2:0]` | `3'd7` | `cal_stages[2:0]`: lower 3 bits of calibrated stage count (MSB in `CAL_8[7]`). |
| | | `[6:3]` | `4'd15` | `meas_cycles`: $\log_2$ averaging cycles per sub-step ($2^{\text{meas\_cycles}}$). |
| | | `[7]` | `1'b0` | `lms_diag_mode`: `1` = pause 1 cycle (`DIAG_OUT`) to stream LMS weights. |
| `33` / `13'h1021` | `CAL_2` | `[3:0]` | `4'd0` | `lms_mu_shift`: $\log_2(1/\mu)$ LMS step-size shift. |
| | | `[7:4]` | `4'd0` | `lms_iters`: $\log_2$ LMS iteration count ($2^{\text{lms\_iters}}$). |
| `34` / `13'h1022` | `CAL_CH_EN_LO` | `[7:0]` | `8'hFF` | Per-channel calibration enable mask for Channels `0–7` (`CAL_3`). |
| `35` / `13'h1023` | `CAL_CH_EN_HI` | `[7:0]` | `8'hFF` | Per-channel calibration enable mask for Channels `8–15` (`CAL_4`). |
| `36` / `13'h1024` | `CAL_5` | `[0]` | `1'b0` | `boot_cal_en`: `1` = enable alternating Linear ↔ NL bootstrapping sequencer (`bootstrap_cal_ctrl`). |
| | | `[1]` | `1'b0` | `nl_corr_en`: `1` = enable sample-rate `nl_poly_corrector` (`c3/c5/c7`) in manual mode. |
| | | `[2]` | `1'b0` | `boot_nl_mode`: `0` = Mode 0 (2-swing PWL / fixed Test-OTA), `1` = Mode 1 (ΣΔ DAC Legendre). |
| | | `[3]` | `1'b0` | `m1_corr_en`: `1` = enable `512×9b` Mode-1 `nl_delta_lut` in manual mode. |
| | | `[5:4]` | `2'b00` | `nl_stage_en` select: `01`=Stg0, `10`=Stg0–1, `11`=Stg0–2, `00`=Stg0–3. |
| | | `[6]` | `1'b0` | `ph_offset_cal_vcm_en` & `offset_corr_en`: `1` = close `SW_VCM_P/N` in `PH_OFFSET` & subtract `adc_offset`. |
| | | `[7]` | `1'b0` | Write `1` to reload 16-knot PWL ML LUT to factory SPICE-seeded defaults. |
| `37` / `13'h1025` | `CAL_6` | `[7:4]` / `[3:0]` | `8'h57` | `[7:4]` `boot_max_iters` (`1..15`, default `5`); `[3:0]` `boot_mu_num` (`μ = num/8`, default `7/8`). |
| `38` / `13'h1026` | `CAL_7` | `[7:0]` | `8'h20` | Mode-1 ΣΔ-DAC sweep: `[7:6]` settle (`256×val+64`), `[5:4]` `n_steps_log2 = 4+val`, `[3:0]` `avg_log2`. |
| `39` / `13'h1027` | `CAL_8` | `[5]` | `1'b1`* | `last_stage_2bit_en`: `1` = Stage-17 2-bit flash decoding (`{-1.5,-0.5,+0.5,+1.5}·w2`). |
| | | `[6]` | `1'b1`* | Hybrid 180 nm default weight mode (`1` = `G=1.9` Stg0–7, `G=2.0` Stg8–17). |
| | | `[7]` | `1'b1`* | `cal_stages[3]`: MSB of `cal_stages` (enables full 8-stage calibration). *Default `8'hFF` when `HYBRID_180NM_WEIGHTS=1`, else `8'h1F`.* |
| `40` / `13'h1028` | `CAL_9` | `[7:0]` | `8'h08` | `[6]` `boot_shared_s0_en`, `[5]` `boot_fixed_nl_en`, `[4]` `boot_conv_en`, `[3:0]` `boot_conv_tol` (`Q0.16` LSBs). |
| `41` / `13'h1029` | `OVERFLOW` | `[0]` | `1'b1` | `enable_overflow_mon`: `1` = saturate/clamp out-of-range outputs & set `STATUS_OVF`. |
| `42` / `13'h102A` | `RING_OSC` | `[0]` | `1'b0` | `ring_osc_en`: `1` = enable 16-bit process/cryo ring-oscillator counter. |
| `43` / `13'h102B` | `SPARE` | `[2]`, `[6]` | `1'b0` | Tier-4 TPDF rounding dither enable & control (`dnl_dither_gen`). |
| `44` / `13'h102C` | `FORCE_0` | `[0]`, `[4:2]`, `[5]` | `8'h00` | `[0]` `extern_force_enable`, `[4:2]` `extern_stage_select[2:0]`, `[5]` `extern_force_refp`. |
| `45` / `13'h102D` | `FORCE_1` | `[0]`, `[2]`, `[4]` | `8'h00` | `[0]` `extern_force_refn`, `[2]` `extern_force_cm`, `[4]` `extern_force_msb`. |
| `46` / `13'h102E` | `FORCE_2` | `[0]`, `[2]`, `[4]` | `8'h00` | `[0]` `extern_force_lsb`, `[2]` `extern_caldac_ctrl`, `[4]` `extern_clear_regs`. |
| `47` / `13'h102F` | `MONITOR` | `[7:0]` | `8'h00` | `AMON_0`: Analog `VMON` channel/node select, `vmon_en`, and `vmon_chop` (`amon_cfg0_out`). |
| `48` / `13'h1030` | `BACKEND_0` | `[7:0]` | `8'h04` | `{[7:6] word_slice_sel (00=[22:7],01=[23:8],10=[19:4],11=[15:0]), [5] pat_sel, [4] test_pat_en, [3] lsb_first, [2] ddr_mode (1=DDR), [1] pll_bypass, [0] ser_en}`. |
| `49–54` / `13'h1031–1036` | `BACKEND_1..6` | `[7:0]` | *See Note 3* | `BACKEND_3/4` = Pattern 0 (`16'hABCD`), `BACKEND_5/6` = Pattern 1 (`16'h1234`), `BACKEND_1..2` = framing/reserved. |
| `56` / `13'h1038` | `AMON_1` | `[7:0]` | `8'h00` | `{[7] tota_int_cmfb_en, [6] tota_en, [5] imon_rload_en, [4:2] imon_sel, [1] amux_raw_en, [0] amux_riso_en}`. |
| `57` / `13'h1039` | `STEP_CTRL` | `[7:0]` | `8'h00` | `{[7] diag_clear_w1p, [6] snap_fifo_en, [5] snap_trig_w1p, [4:2] 3'b0, [1] cal_step_go_w1p, [0] cal_step_mode}`. W1P bits auto-clear. |
| `58` / `13'h103A` | `DIAG_SEL` | `[7:0]` | `8'h00` | `{[7:6] cov_word_sel (00=d00,01=d01,10=d10,11=b11), [5:4] cov_byte_sel (0..2), [3:0] diag_ch_sel}`. |
| `59–60` / `13'h103B–103C` | `SNAP_STRIDE_LO/HI` | `[7:0]` | `8'h00` | 16-bit `SNAP_STRIDE` decimation factor (push 1 sample every `SNAP_STRIDE + 1` clocks). |
| `61` / `13'h103D` | `DMON_0_CFG` | `[7:0]` | `8'h00` | `{[7] dmon_en, [6:5] dmon0_div (00=/1,01=/4,10=/16,11=/64), [4:0] dmon0_sel (0..18)}`. |
| `62` / `13'h103E` | `DMON_1_CFG` | `[7:0]` | `8'h00` | `{[7] dmon_lvds_en (0=2xCMOS,1=LVDS), [6:5] dmon1_div, [4:0] dmon1_sel (0..18)}`. |
| `63` / `13'h103F` | `DMON_STG_CFG` | `[4:0]` | `5'd0` | `dmon_stg_sel[4:0]`: selects pipeline stage `0..17` for `DMON` inputs `13/14` (`synced_msb`/`lsb`). |

*Note 1 (`REF_0..13` reset defaults):* `REF_0=8'hF1, REF_1=8'h29, REF_2=8'h8D, REF_3=8'h65, REF_4=8'h55, REF_5..8=8'hFF, REF_9=8'h04, REF_10..11=8'h00, REF_12=8'hFF, REF_13=8'h2F`.  
*Note 2 (`CMOS_REF_0..6` reset defaults):* `CMOS_REF_0=8'hDF, CMOS_REF_1=8'h33, CMOS_REF_2=8'h89, CMOS_REF_3=8'h67, CMOS_REF_4=8'h15, CMOS_REF_5..6=8'hFF`.  
*Note 3 (`BACKEND_0..6` reset defaults):* `BACKEND_0=8'h04, BACKEND_1=8'h10, BACKEND_2=8'h00, BACKEND_3=8'hCD, BACKEND_4=8'hAB, BACKEND_5=8'h34, BACKEND_6=8'h12`.

### 9.3 Status, Diagnostic & Snapshot Registers (`13'h1040 – 13'h107F`)

#### Table 8. Status, Diagnostic & LVDS-Free Snapshot Registers

| Reg (Dec / Hex) | Name | Access | Description |
| :---: | :--- | :---: | :--- |
| `64–65` / `13'h1040–1041` | `STATUS_BUSY_LO/HI` | RO | Live `core_busy[7:0]` and `core_busy[15:8]`. |
| `66–67` / `13'h1042–1043` | `STATUS_DONE_LO/HI` | W1C | Sticky `cal_done[7:0]` and `cal_done[15:8]` (set on `busy` falling edge). |
| `68–69` / `13'h1044–1045` | `STATUS_OVF_LO/HI` | W1C | Sticky `overflow_sticky[7:0]` and `overflow_sticky[15:8]`. |
| `70` / `13'h1046` | `CHIP_ID_REV` | RO | Hardwired silicon/RTL revision ID: **`8'h12`**. |
| `71` / `13'h1047` | `STEP_STATUS` | RO | `{[7] cal_step_paused, [6] boot_busy, [5] boot_converged, [4] boot_done, [3:0] boot_iters_taken}`. |
| `72` / `13'h1048` | `STEP_META` | RO | `{1'b0, step_phase[1:0], step_sub, core_stage[3:0]}` during `STEP_PAUSE`. |
| `73–74` / `13'h1049–104A` | `RING_OSC_CNT_LO/HI` | RO | 16-bit `ring_osc_counter` value (`[7:0]`, `[15:8]`). |
| `75` / `13'h104B` | `FIFO_STATUS` | RO | `{fifo_ovf_sticky, 2'b00, fifo_count[4:0]}` (`0..16`). |
| `76–78` / `13'h104C–104E` | `STEP_MEAS_B0..B2` | RO | 24-bit last written calibration weight on `diag_ch_sel` (`[7:0]`, `[15:8]`, `[23:16]`). |
| `80–95` / `13'h1050–105F` | `DIAG_BASE` | RO | 16-byte core-writeable diagnostic scratchpad. |
| `96–111` / `13'h1060–106F` | `CH_STATUS_BASE` | RO | Per-channel status byte `ch 0..15`: `{ovf, done, busy, 2'b00, core_stage[2:0]}`. |
| `112–114` / `13'h1070–1072` | `SNAP_ADC_B0..B2` | RO | 24-bit captured ADC word (FIFO head if `snap_fifo_en=1`, else atomic snapshot). **Reading `B2` pops FIFO.** |
| `115–117` / `13'h1073–1075` | `SNAP_MSB_B0..B2` | RO | Atomic snapshot `synced_msb[17:0]` (zero-extended to 24 bits). |
| `118–120` / `13'h1076–1078` | `SNAP_LSB_B0..B2` | RO | Atomic snapshot `synced_lsb[17:0]` (zero-extended to 24 bits). |
| `121–123` / `13'h1079–107B` | `DIAG_MIN_B0..B2` | RO | Signed 24-bit minimum ADC code seen since `diag_clear_w1p`. |
| `124–126` / `13'h107C–107E` | `DIAG_MAX_B0..B2` | RO | Signed 24-bit maximum ADC code seen since `diag_clear_w1p`. |
| `127` / `13'h107F` | `STAGE_COV_DATA` | RO | Sticky 18-bit per-stage coverage byte selected by `DIAG_SEL[7:4]`. |

### 9.4 Shared 16-Knot PWL ML LUT Bank (`13'h1080 – 13'h10FF`)

Each knot $k \in \{0 \dots 15\}$ occupies 8 consecutive bytes starting at `base = 13'h1080 + 8*k`:
- `+0 / +1`: `lut_rho[k]` (`12-bit Q0.16`, little-endian: `{4'd0, rho[11:8]}`, `rho[7:0]`)
- `+2 / +3`: `lut_c3[k]` (`12-bit Q0.14`, little-endian)
- `+4 / +5`: `lut_c5[k]` (`12-bit Q0.14`, little-endian)
- `+6 / +7`: `lut_c7[k]` (`12-bit Q0.14`, little-endian)

### 9.5 Per-Channel Weight, Gain/Offset & NL Coefficient Bank (`addr[12] = 0`)

Address bit encoding: `ADDR[12:0] = {1'b0, ch[3:0], wsel, slot[4:0], bsel[1:0]}` (all multi-byte words are little-endian: `bsel = 0` is `[7:0]`, `1` is `[15:8]`, `2` is `[23:16]`):

| `slot[4:0]` | `wsel = 0` | `wsel = 1` | Format / Description |
| :---: | :--- | :--- | :--- |
| `5'h00 – 5'h11` (`0..17`) | `w0[ch][slot]` (3 bytes) | `w2[ch][slot]` (3 bytes) | 24-bit signed stage calibration weights (core writes have priority over host). |
| `5'h18 – 5'h1B` (`24..27`) | `nl_c3` & `nl_c5` (3 bytes packed) | `nl_c7` & `nl_rho` (3 bytes packed) | Stage `0..3` NL coeffs (R/W via SPI): `bsel0=c3[7:0]`, `bsel1={c5[3:0],c3[11:8]}`, `bsel2=c5[11:4]` (same packing for `c7`/`rho` at `wsel=1`). |
| `5'h1F` (`31`) | `adc_gain[ch]` (3 bytes) | `adc_offset[ch]` (3 bytes) | 24-bit signed full-scale gain measurement & `V_cm` offset (`subtracted when CAL_5[6]=1`). |

---

## 10. Reference & Biasing Programming

1. **Dual `1.25 V` Reference Selection:**
   - **Room Temp / Commercial (`-40 °C..+85 °C`):** Power up `bgr_3p3_top_pd` (`pd_bgr = 0`) and power down `cmos_ref_1p25v_top` (`pd_cmos = 1`).
   - **Cryogenic (`77 K` / `-200 °C`):** Power down `bgr_3p3_top_pd` (`pd_bgr = 1`) and power up `cmos_ref_1p25v_top` (`pd_cmos = 0`, `ctrim = 2'b10`).
   - **External Overdrive:** Assert **both** `pd_bgr = 1` and `pd_cmos = 1` → `VREF_1P25` goes Hi-Z and can be driven directly with a lab `1.250 V` source.
2. **Symmetric `VREFP / VREFN` Around `VCMO`:** Program `VCMO` first (`1.675 V` nominal), then program `VREFD` (`1.800 V` nominal) — the reference DAC automatically raises `VREFP` and lowers `VREFN` symmetrically around `VCMO`.
3. **Master Bias Current (`ibias_top_3p3`):** Programmable from `5 µA` to `75 µA` in `5 µA` steps (`30 µA` nominal per channel OTA bias, `50 µA` dedicated to `lvds_bias`). Verify via `PAD_IMON` with `AMON_1[5] = 1` (`20 mV/µA` across the on-chip `20 kΩ` load).

---

## 11. Bring-Up & Calibration Quick-Start Sequence

Follow this verified sequence when bringing up a bare GigaSphere die for the first time (at `300 K` or `77 K`):

1. **Power & Reset:** Apply `VDDA3P3 = VDDD3P3 = 3.3 V`, `VDDD1P8 = 1.8 V`, apply `CLK_P/N` (`60–65 MHz`), pulse `RST_N` low for `≥ 10` clock cycles.
2. **SPI Liveness & Revision Check:** Read `13'h1046` (`CHIP_ID_REV`) over Mode-0 SPI (`f_sclk ≤ 5 MHz`) and confirm **`8'h12`**.
3. **Analog Reference & Temperature Verification (`PAD_VMON_P/N` & `PAD_IMON`):**
   - Enable `AMON_0/1` (`amux_riso_en = 1` for cryostat coax) and verify `VREF_1P25 ≈ 1.250 V`, `VCMI ≈ 1.350 V`, `VCMO ≈ 1.675 V`, `VREFP - VREFN ≈ 1.800 V`, and `V_thresh_diff ≈ 0.43 V` (toggle `vmon_chop` or use `amux_raw_en = 1` for `< 50 µV` DMM checks).
   - Read `temp_sensor_77k_360k` (`ΔV_GS` at `77 K`, `ΔV_BE` at `300 K`) and enable `RING_OSC` (`13'h102A = 8'h01`) to log `RING_OSC_CNT` (`13'h1049–104A`).
4. **Clock & Digital Sanity (`PAD_DMON_0/1`):** Write `DMON_0_CFG = 8'hA1` (`clk / 4`, CMOS mode) and verify `f_clk / 4` on `PAD_DMON_0` with an oscilloscope.
5. **Phase-A Linear & Offset Calibration:**
   - Write `CAL_8 = 8'hFF` (8 cal stages, hybrid `G=2.0` backend, 2b flash), `CAL_5 = 8'h40` (enable `V_cm` offset cal & subtraction), `CAL_1 = 8'h50` (`2^10 = 1024` avg cycles).
   - Write `CAL_0 = 8'h01` (`calibrate = 1`), poll `STATUS_DONE_LO/HI` (`13'h1042–1043`) until `16'hFFFF`, then write `CAL_0 = 8'h00`. *(Optional: set `STEP_CTRL = 8'h01` first to single-step through `STEP_PAUSE` and inspect `STEP_MEAS`.)*
6. **Phase-B Legendre Nonlinearity & Bootstrapping Calibration:**
   - *Option A (Test-OTA Fixed-NL Re-Linearization):* Enable `test_ota_tierA_macro` (`AMON_1[7:6] = 2'b11`), run the 16-point Gauss-Legendre sweep (`V_drive,cm = 1.1875 V`), extract `legendre_lut_16knot.hex` and `legendre_stage0_coeffs.hex` via `fit_legendre_nl_lut.py`, burst-write them to `13'h1080–13'h10FF` and `slot 5'h18`, set `CAL_6 = 8'h27`, `CAL_9 = 8'h28`, `CAL_5 = 8'h51`, and pulse `CAL_0 = 8'h01` to re-linearize Stage-0 weights with `nl_corr_en = 1` (eliminating the `±0.25·V_refd` threshold jump). Poll `STEP_STATUS` (`13'h1047`) for `boot_done == 1`, then write `CAL_0 = 8'h00`.
   - *Option B (Autonomous 2-Swing PWL Bootstrap):* Write `CAL_6 = 8'h87` (`max_iters=8, μ=7/8`), `CAL_9 = 8'h18` (`boot_conv_en=1, tol=8`), `CAL_5 = 8'h41`, and pulse `CAL_0 = 8'h01`. Poll `STEP_STATUS` (`13'h1047`) for `boot_done == 1` and verify `boot_converged == 1`.
7. **LVDS-Free Waveform & FFT Verification:** Inject a coherent sinewave into `ADC_TEST_P/N` (CSA bypass), program `SNAP_STRIDE_LO/HI`, enable `STEP_CTRL[6] = 1`, pop 64+ samples from `SNAP_ADC_B0..B2` (`13'h1070–1072`) over SPI, confirm `bubble11 == 0` via `STAGE_COV_DATA` (`13'h107F`), and verify INL/SFDR before enabling the high-speed LVDS output lanes.
8. **High-Speed LVDS Serializer Link Bring-Up:** Write `BACKEND_0 = 8'h15` (`ser_en=1, ddr_mode=1, test_pat_en=1, pat_sel=0`) to stream the `16'hABCD` training pattern at `520 MHz` DDR (`1.04 Gbps/ch`), lock FPGA deskew/word-alignment, optionally verify `8'h35` (`16'h1234`), then write `BACKEND_0 = 8'h05` to begin live calibrated data streaming.

---

## 12. Pre-Layout To-Do Checklist (Path to Layout)

This chapter lists all remaining engineering tasks required to transition GigaSphere from pre-layout schematics and RTL to physical layout and tapeout readiness.

### 12.1 Analog Schematic Closure & Missing Blocks

- [ ] **Complete `SW_VCM` calibration switch wiring:** Manually integrate the added `VCM` sampling switches into the main schematic bodies of `adcpipe_stage_cal_1` through `adcpipe_stage_cal_8` (currently placed offset for manual routing).
- [ ] **Finalize `1.04 GHz` PLL & clock-divider macro:** Complete transistor-level schematic (or select/integrate IP) for the `65 MHz → 1.04 GHz` PLL and implement the `÷2` (`520 MHz` DDR) / `÷8` (`65 MHz` word) divider and `pll_bypass` mux (`lvds_ser_clk_div`) in `3.3 V`/`1.8 V` CMOS.
- [ ] **Integrate CSA front-end macro:** Connect the existing LBNL CSA into the channel top-level schematic, verify `0.775 ↔ 2.575 V` (`POL_SEL` hole/electron) output swing, and verify the front-end bypass mux (`ADC_TEST_P/N`).
- [ ] **Design & integrate 3rd-order Bessel S2D MFB anti-aliasing filter:** Build schematic adapted from HEPSTER (`docs/gigasphere_bessel_aaf_spec.md`): Stage-1 real pole + `POL_SEL` baseline normalization, Stage-2 S2D MFB complex pole (`Q = 0.691`, `V_cm = 1.675 V`), switched MIM bank for `AAF_BW[1:0]` (`15–30 MHz`), and `R_iso = 50 Ω / C_3 = 20 pF` output isolation.
- [ ] **Verify level-shifter & I/O boundaries:** Confirm `3.3 V → 1.8 V` per-stage decision level shifters, shared `1.8 V → 3.3 V` calibration control level shifters (`ls_1p8_to_3p3`), and both `lvds_1p8` / `lvds_3p3` transceiver bias connections.
- [ ] **Wire top-level test ring & process monitors:** Instantiate and connect `amux_ch_slice` ×16, `amux_global_top`, `imon_mux_top`, `dmon_io_dual_3p3`, `temp_sensor_77k_360k`, `ring_osc_3p3_procmon`, and `test_ota_tierA_macro` at full-chip top level.
- [ ] **Schematic hygiene & `schCheck` signoff:** Verify every schematic passes `schCheck` with zero errors/warnings against `schematic_conventions.md` (4-terminal MOSFETs with explicit bulk ties, `iopin` rails with no globals, `noConn` on unused outputs, layouter matching notes, and DC branch-current annotations).

### 12.2 Analog & Cryogenic Verification Signoff

- [ ] **Full 18-stage transistor-level pipeline transient run:** Run multi-cycle transient simulation of `adcpipe_core_18stg` (Stages `0–17`) including calibration forcing (`X`, `Y`, `Z`, and `VCM` offset modes) to verify stage-to-stage sampling phase alignment and residue headroom.
- [ ] **PVT & Monte Carlo corner closure:** Complete transistor-level corner sweeps (`TT`, `SS`, `FF`, `SF`, `FS`, `-40 °C` to `+85 °C`, `±5%` supply) plus local mismatch Monte Carlo on `Tier A–D` MDACs, comparators, dual references, and `lvds_1p8`/`3p3`.
- [ ] **Cryogenic (`77 K`) reliability signoff:** Re-verify `cmos_ref_1p25v_top`, `adcpipe_core_18stg`, `lvds_1p8`/`3p3`, `ring_osc_3p3_procmon`, `temp_sensor_77k_360k`, and `test_ota_tierA_macro` convergence and margin at `77 K` (`-200 °C` / `-196 °C`), documenting any hot-carrier/SOA limits (`VDDA3P3 ≤ 3.4 V` steady).
- [ ] **Reference buffer stability & external-decap signoff:** Verify `VREFP`, `VREFN`, `VCMO`, and `VCMI` settling (`< LSB/4` in `T_s/2` at `65 MS/s`) and phase margin with realistic bondwire inductance (`1–3 nH`), ESR, and `100 nF`/`1 µF` external capacitor models.
- [ ] **Re-train `DEF_LUT_RHO / C3 / C5 / C7` on extracted OTA curves:** Run full corner/temp/bias Spectre sweeps of the final Stage-1 MDAC (including dynamic `65 MS/s` settling nonlinearity) and regenerate the default 16-knot PWL ML LUT constants in `regfile.sv`.
- [ ] **Verify `PAD_VMON` & `PAD_IMON` stability:** Confirm `testbuf_rr_ab_3p3` stability across `0–200 pF` cable load and `0.775–2.575 V` swing, and confirm `PAD_IMON` replica accuracy and `vdump` behavior across PVT.
- [ ] **Verify AAF + MDAC co-simulation:** Run AC/BW, dual-polarity (`POL_SEL = 0/1`) transient, SFDR (`≥ 75 dBc`), noise (`≤ 180 µV RMS`), `77 K` cryo margin, and `65 MS/s` Stage-1 Tier-A MDAC kickback settling with the new Bessel S2D MFB filter.

### 12.3 Digital RTL, Synthesis & Timing Closure

- [ ] **Pipeline `correction_logic.sv` for `180 nm` `65 MHz` (if needed):** Evaluate `clk1`/`clk2` half-cycle (`7.7 ns`) 24-bit carry-propagate path at SS `1.62 V / 85 °C`; if tight, retime stage decisions onto a single `clk` domain (`15.4 ns` full cycle) right after `decision_sync`.
- [ ] **RTL lint & code freeze:** Run `sim/lint_verilator.sh` cleanly with zero critical warnings and verify `sim/run_regression.sh` (`21/21 PASS` in Xcelium and Verilator/Icarus if used locally).
- [ ] **Logic synthesis & DFT insertion:** Synthesize `gigasphere_dig_top` (including `bootstrap_cal_ctrl`, `lvds_backend_top`, `nl_mode1_top` if included in tapeout build, and `spi_peripheral`) in TSMC `180 nm` `1.8 V` standard cells; confirm gate count, dynamic/leakage power, and scan-chain coverage.
- [ ] **Static Timing Analysis (STA) & GLS:** Close setup/hold STA across SS `1.62 V / 85 °C` and FF `1.98 V / -40 °C` (including `spi_peripheral` CDC constraints and `ser16_ddr_sdr` `520 MHz` / `1.04 GHz` high-speed clock paths), then run SDF-annotated gate-level simulations of key tests (`gigasphere_top_tb`, `bootstrap_cal_tb`, `lvds_ser_clk_tb`).

### 12.4 Mixed-Signal (AMS) Integration & Co-Simulation

- [ ] **Build Verilog-AMS / connect-module wrappers:** Create accurate behavioral/AMS wrappers and `3.3 V ↔ 1.8 V` connect modules for `adcpipe_core_18stg`, `adcpipe_clkgen`, `vref_1p25v_dual_top`, `refgen_vref_vcmo_top`, and `lvds_1p8_tx`.
- [ ] **Closed-loop AMS verification:** Simulate `gigasphere_dig_top` connected to the real transistor-level `adcpipe_core_18stg` (or hybrid Stage-1 transistor + Stages `2–17` RNM) executing SPI configuration, Phase-A calibration, `bootstrap_cal_ctrl` re-linearization, and `lvds_backend_top` serialization.
- [ ] **Verify clock-domain skew & `ls_1p8_to_3p3` timing:** Confirm non-overlapping clock phase margins and control-signal setup/hold across `3.3 V` analog switches and `1.8 V` digital capture registers over PVT.

### 12.5 Physical Layout Preparation & Floorplanning

- [ ] **Freeze bare-die pad ring & ESD strategy:** Finalize the pad ring coordinates (updating the 144-pad draft to add **`16× RF_FB[k]`** external CSA feedback resistor pads and separated `ibias_bufp/n_20u` test-OTA buffer bias pins or an internal mirror), pitch, bondpad openings, corner pads, power/ground pad ratios, `3.3 V`/`1.8 V` ESD clamp cells, and low-leakage ESD options for `QIN[k]`, `RF_FB[k]`, `PAD_TOTA_*`, and `PAD_VMON_*`.
- [ ] **Full-chip floorplan & isolation:** Define channel-slice abutment pitch (`×16`), separate quiet analog/CSA/ADC domains from `VDDD1P8` digital core and `520 MHz`/`1.04 GHz` LVDS drivers using deep N-well, double guard rings, and substrate keep-out channels.
- [ ] **Power grid, IR-drop & star ground:** Size `VDDA3P3`, `VDDD3P3`, `VDDD1P8`, `VDD_IO_3P3/1P8`, `VSSA`, and `VSSD` trunks for `< 1%` IR drop and low electromigration at `85 °C` (note `77 K` reduces resistance but design for commercial worst case).
- [ ] **Precision matching & critical routing constraints:** Apply common-centroid/interdigitated layouts with dummy fingers for `Tier A–D` capacitor arrays (`800/400/200/100/50 fF`), diff pairs, current mirrors, `adcpipe_threshold_gen` `3:1:1:3` ladder, and `temp_sensor_77k_360k` `1:8` ratios; Kelvin-sense `VREFP`/`VREFN`/`VCMO`/`VCMI` and shield `QIN[k]` and `PAD_TOTA_INP/N`.
- [ ] **High-speed & clock routing:** Route matched differential `100 Ω` LVDS pairs (`DOUT[15:0]_{P,N}`, `DCLK_{P,N}`), balanced `1.04 GHz` / `520 MHz` / `65 MHz` clock tree with shielding, and matched `50 Ω` `PAD_DMON_0/1` traces.
- [ ] **Physical verification flow readiness:** Confirm DRC, LVS, Antenna, Density, and PEX RC extraction decks are configured and clean on representative macros (`adcpipe_stage_cal_1`, `test_ota_tierA_macro`, `lvds_1p8_tx`).

### 12.6 Test & Bring-Up Readiness

- [ ] **Characterization PCB design:** Design cold/warm test carrier with `100 nF`/`1 µF` external reference decoupling, `100 Ω` LVDS terminations, `50 Ω` coax headers for `PAD_DMON`, `16×` low-parasitic `0201`/`0402` external CSA feedback resistors (`RF_FB[k]`, `100 MΩ` nom., ground cut-out underneath), separated buffer bias feeds (`ibias_bufp_20u` / `ibias_bufn_20u`) for `test_ota_tierA_macro`, and the high-Z cold passive feedback loop (`R_in = 10 MΩ`, `R_f = 20 MΩ`, `C_f = 22 pF` C0G, `10 Hz` AC) for `test_ota_tierA_macro`.
- [ ] **FPGA DAQ receiver & deskew firmware:** Implement `16:1` DDR `520 MHz` (`1.04 Gbps/ch`) LVDS deserializers with IDELAY/BITSLIP locking onto `16'hABCD` / `16'h1234` training patterns (`BACKEND_0[4] = 1`).
- [ ] **Automated silicon bring-up scripts:** Package Python scripts for SPI liveness (`CHIP_ID_REV = 8'h12`), `STEP_PAUSE` debug, `SNAP_STRIDE` FFT acquisition, `test_ota_tierA_macro` Gauss-Legendre extraction (`fit_legendre_nl_lut.py`), and `bootstrap_cal_ctrl` verification.
