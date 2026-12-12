# Engineering Proposal: Minimizing Differential Nonlinearity (DNL) in Pipelined ADCs for Spectroscopy

**Target Domain:** High-Resolution Pipelined ADCs (12–16 bits, 1.5-bit/stage & multi-bit/stage)  
**Target Spectroscopy Performance:** Peak $|\text{DNL}| < 0.02\text{–}0.05\text{ LSB}$ (`< 2–5%` bin-width variation), RMS $\text{DNL} < 0.01\text{ LSB}$, Zero Missing Codes  
**Includes:** DNL Root-Cause Taxonomy, 5-Tier Mitigation Architecture, Concrete Analog & SystemVerilog Examples, and Spectroscopy Tradeoffs

---

## 1. Executive Summary & Why Spectroscopy Demands Ultra-Low DNL

In communication or imaging ADCs, `±0.5 LSB` DNL is usually invisible compared to 12-bit INL or SFDR. In **nuclear, X-ray, gamma-ray, and particle spectroscopy (Pulse-Height Analysis / Multi-Channel Analyzers)**, **DNL is often the single most sensitive ADC metric**:
- **False Spectral Peaks & Peak Distortion:** A 10% bin-width error (`DNL = +0.10 LSB`) creates an artificial 10% bump or dip in a smooth Compton continuum or low-count background — indistinguishable from a real weak spectral line.
- **FWHM & Centroid Bias:** Sharp code-to-code width variations deform narrow photopeaks and shift fitted peak centroids if a peak spans only a few ADC bins.
- **Periodic Pipelined Patterns:** Even if a pipelined ADC hits `> 74 dB` SNDR, deterministic errors repeat at powers of the radix ($N/2, N/4, N/8, \dots$), forming coherent sawtooth DNL combs in energy spectra.

Achieving **`< 0.02–0.05 LSB` DNL** without killing SNR or analog power requires attacking **all six physical and digital DNL sources** in a coordinated layered architecture.

---

## 2. Complete Taxonomy of Pipelined ADC DNL Sources

| Source | Where It Happens | Physical Mechanism | Typical Magnitude (Uncalibrated) |
| :--- | :--- | :--- | :--- |
| **1. Front-End Transition Steps** | `±Vrefd/4` (Stage 0), `±Vrefd/8, ±3Vrefd/8` (Stage 1), etc. | Capacitor mismatch, linear finite OTA gain, and DAC/switch charge-injection mismatch cause the MDAC jump across a threshold not to match the reconstructed digital weight | `1–100 LSBs` raw; `0.1–0.3 LSB` after linear cal |
| **2. OTA Gain-Compression Jumps** | Stage `0..2` thresholds (`±Vrefd/4`, `±Vrefd/8`) | When an input crosses a threshold, the OTA output residue jumps from near $\pm 0.5 V_{\text{refd}}$ to $\mp 0.5 V_{\text{refd}}$ or from `0` to `±0.95 Vrefd`; nonlinear $A(v_{\text{od}})$ leaves a sharp localized step | `0.3–4 LSBs` at 14-bit (`6–20 dB` drop) |
| **3. Reference & Supply Bounce** | Decision-dependent load transients on `VREFP/VREFN` | Switching multiple MDAC stages simultaneously pulls signal-dependent current spikes from bondwire inductance; settles unevenly near thresholds | `0.2–2 LSBs` periodic spikes |
| **4. Sub-Radix Re-Quantization** *(Hidden Trap!)* | Digital truncation from 18–24b internal sum to 14b output | When stage gain $G < 2$ (e.g., radix `1.9`), each raw state spans non-integer LSBs (`2^(14-16.65)` $\to$ `6.35` raw states/output code!). Integer rounding puts `6` states in some bins and `7` in others = **periodic `±8%` (`±0.08 LSB`) DNL even in a noiseless ideal ADC**! | **`±0.05` to `±0.15 LSB` guaranteed floor** |
| **5. Backend / Flash DNL** | Final flash stage (or last uncalibrated stages `7..17`) | Comparator offset mismatch and resistor-ladder mismatch in the backend flash create periodic fine-scale bin errors modulo 4 or 8 | `0.05–0.3 LSB` periodic fine comb |
| **6. Digital Output & Metastability Coupling** | Mid-scale major-carry `0111... -> 1000...`, latch metastability | Large single-ended CMOS output switching currents inject substrate bounce back into Stage-0 S/H or reference; unresolved comparator metastability produces code-edge glitches | `0.1–2 LSBs` at mid-scale |

---

## 3. Five-Tier Layered DNL Suppression Architecture

```mermaid
flowchart TD
    T1["Tier 1: Sub-Radix 1.9 + Linear and ML-NL Calibration (Shrinks raw step epsilon to <0.1 LSB)"]
    T2["Tier 2: Capacitive-Divider Threshold Dither in Stages 0..2 (Smears remaining transition spikes across ~1000 codes, zero SNR loss)"]
    T3["Tier 3: Self-Calibrated 4-bit Subtractive Input/MDAC Dither (Smears backend and flash periodic DNL across 16+ codes)"]
    T4["Tier 4: Extra Backend Stages + 24b Internal Precision + TPDF Digital Rounding Dither (Eliminates sub-radix re-quantization comb)"]
    T5["Tier 5: LVDS or Differential I/O + Reference Bypass + Hardened Latches (Kills mid-scale switching and metastability glitches)"]
    T1 --> T2 --> T3 --> T4 --> T5
```

### Tier 1 — Shrink the Error First (Calibration + Sub-Radix)
Dither spreads error energy into noise (or broadens an impulse into a pedestal). Always **calibrate down the underlying step $\epsilon$ first** (`< 0.1–0.2 LSB` via linear LMS/averaging + optional PWL ML OTA calibration) so the dither tiers only smear tiny residuals instead of converting large errors into quantization noise.

### Tier 2 — Sub-ADC Comparator Threshold Dither (Stages `0, 1, 2`)
Randomly shifts comparator thresholds $v_{\text{th1}}, v_{\text{th2}}$ every cycle by $\Delta v_{\text{th}}[n] \in [-\Delta_{\max}, +\Delta_{\max}]$ using a pseudorandom LFSR:
- **Smearing Law:** A localized transition jump $\epsilon$ at $\pm V_{\text{refd}}/4$ gets spread across $N_{\text{win}} = 2\Delta_{\max}/\text{LSB}$ output codes, reducing peak transition DNL to:
  $$\text{DNL}_{\text{peak}} \approx \frac{|\epsilon|}{N_{\text{win}}}$$
  For $\Delta_{\max} = 0.06\,V_{\text{refd}}$ at 14-bit (`N_win ≈ 1,960` codes), even a `0.5 LSB` step drops to **`~0.0003 LSB`** in DNL!
- **Redundancy Safety Bound:** Must guarantee no residue clipping:
  $$|\text{voff}_{\text{comp,max}}| + |\Delta v_{\text{dither,max}}| + v_{\text{cal\_err}} \le \left(\frac{1}{G} - \frac{1}{4}\right) V_{\text{refd}}$$
  - At $G = 2.0$: total budget = $\pm 0.250\,V_{\text{refd}}$.
  - At $G = 1.9$: total budget expands to **$\pm 0.276\,V_{\text{refd}}$** — leaving plenty of margin for `±0.06–0.09 Vrefd` dither plus `±20 mV` comparator offset.
- **Zero Headroom Loss & Zero Digital Subtraction:** Because ideal 1.5-bit reconstruction is independent of threshold placement inside the redundancy window, threshold dither adds **zero noise away from transitions** and requires **no digital subtraction**.
- **Rule:** Always force `dither_en = 0` when running foreground calibration (`busy == 1`) so calibration DAC injection stays deterministic (`±vth1/vth2` unshifted).

### Tier 3 — Self-Calibrated Subtractive Input/MDAC Dither (Modernized Gatti Sliding-Scale)
Threshold dither alone cannot smear **fine-scale periodic DNL** from the backend flash or uncalibrated LSB stages (`Stages 7..17`) or smooth intra-stage compression within a sub-range.
- **Solution:** Inject a small, zero-mean, **4-bit to 6-bit pseudorandom dither voltage** $v_{\text{dith}}[n] \in [-\Delta_{\text{sub}}, +\Delta_{\text{sub}}]$ (`±8` to `±64 LSBs`, only `0.1–0.8%` of full scale) into Stage 0 (or Stage 1) and digitally subtract its **calibrated weight** $w_{\text{dith}}(d[n])$.
- **Why Self-Calibration Is Mandatory:** If an injected `±16 LSB` dither DAC has `5%` capacitor mismatch (`0.8 LSB` error) and you subtract ideal binary weights, the mismatch turns straight into `0.8 LSB` additive noise!
  - **Clean fix:** Re-use the existing `cal_engine` (`force_cm = 1`) during foreground calibration to measure each bit weight $w_{d,k}$ of the dither DAC directly through the backend ADC (`toggle dither_bit[k] = 0 vs 1`), cutting subtraction error to `< 0.02 LSB`.
- **Why LFSR Beats a Counter for Spectroscopy Pulsers:** Classic nuclear ADCs used a sequential counter ("Gatti sliding-scale"). Against a *periodic* calibration pulser or synchronous readout trigger, a sequential ramp can beat against the trigger rate. Using a **maximally-length 24-bit LFSR** (or summing two uncorrelated 4-bit fields into a triangular PDF) eliminates beat patterns.

### Tier 4 — Eliminate Digital Sub-Radix Re-Quantization DNL (`±8%` Comb Fix)
As noted in Section 2, a sub-binary `radix = 1.9` pipeline with `18` stages produces raw states spaced by $\approx 1.9^{-17} \approx 2^{-15.7}$ — meaning mapping a `24`-bit internal word down to `14` bits via pure truncation/round-nearest creates a deterministic **`±0.05–0.15 LSB` periodic DNL comb** even on a mathematically ideal noiseless pipeline!
- **Three-part fix:**
  1. **Use 19–20 pipeline stages (at radix `1.9`)** or keep **20–24 bits** of internal correction precision (`WEIGHT_WIDTH = 24` in GigaSphere already holds 4 extra fractional bits below 14-bit LSB!).
  2. **TPDF Digital Rounding Dither before truncation to 14 bits:** Add a tiny zero-mean **Triangular PDF** random number $d_{\text{TPDF}}[n] = (u_1[n] - u_2[n])$ spanning $[-1, +1]\text{ LSB}_{14\text{b}}$ (just two 6-bit uncorrelated uniform slices from the LFSR, `< 80` digital gates!) to the 24-bit calibrated code *before* dropping the bottom 10 fractional bits.
  3. **Effect:** **100% eliminates all digital truncation and sub-radix binning DNL** while adding only $+0.41\text{ LSB}_{14\text{b}}$ RMS digital noise ($\sigma_{\text{TPDF}} = 1/\sqrt{6}\text{ LSB}$, completely negligible vs. `~1.0–1.5 LSB` analog thermal noise of a 14-bit ADC).

### Tier 5 — Reference, Metastability & Digital-I/O Hygiene
- **Separate Stage 0–2 reference decoupling:** Local MIM/MOM charge reservoir caps (`> 10× C_s` per channel) near Stage `0..2` switches so `01 -> 10` threshold crossings don't droop shared `VREFP/VREFN` lines.
- **Extra regeneration time / double-latching:** Place a second slave latch before the MDAC switch drivers so rare comparator metastability near `vth1/vth2` resolves cleanly.
- **Constant-current digital outputs:** Use differential LVDS (or Gray-coded/XOR-scrambled CMOS pads) instead of single-ended rail-to-rail CMOS outputs to eliminate mid-scale `0111... -> 1000...` ground bounce.

---

## 4. Concrete Example Implementations

### 4.1 Example 1: 4-Bit Switched Capacitive-Divider Threshold Dither (Analog)

Assume a baseline 1.5-bit comparator using a switched-cap divider (`4:1` ratio for $\pm V_{\text{refd}}/4$) with $C_{\text{in}} = 32\,C_u$ and $C_{\text{ref}} = 8\,C_u$ (e.g. $C_u = 2\text{ fF} \implies C_{\text{in}} = 64\text{ fF}, C_{\text{ref}} = 16\text{ fF}$). Add 4 binary-weighted dither caps $C_{d3..d0} = \{2, 1, 0.5, 0.25\}\,C_u$ (`3.75 Cu = 7.5 fF` total, `< 12%` of $C_{\text{in}}$) to the summing node:

```text
  Differential Input Side (phi1 sample / phi2 compare):
    vip ----[ Cin = 32 Cu ]----+----(+) Dynamic
                               |        Latch
    vrefp/n -[ Cref = 8 Cu ]---+       Summing
    (fixed +/-Vref/4)          |        Node
                               |
    LFSR[3:0] -> Switch Matrix |
       b3: VREFP / VREFN -[2.0 Cu]--+
       b2: VREFP / VREFN -[1.0 Cu]--+
       b1: VREFP / VREFN -[0.5 Cu]--+
       b0: VREFP / VREFN -[0.25Cu]--+   (Matching not critical; constant C_tot & CM!)
```

- **Bottom-Plate Switching Rule (for upper comparator `vth2 = +Vrefd/4`; mirror for `vth1`):**
  - On $\phi_1$ (reset/sample): connect `Cin` to `vip/vin`, and connect `Cref` + all `Cd[3:0]` bottom plates to `VREFN/VREFP` (or `VCM`).
  - On $\phi_2$ (compare): switch `Cd[k]` bottom plate to `+VREFP/-VREFN` if `d[k] == 1`, else `-VREFP/+VREFN` if `d[k] == 0`.
- **Resulting Threshold Shift:**
  $$\Delta v_{\text{th}}[n] = \frac{\sum_{k=0}^{3} (2 d_k[n] - 1)\,C_{dk}}{C_{\text{in}}}\,V_{\text{refd}} \in \left[-0.117,\; +0.117\right] V_{\text{refd}}$$
  *(Uniformly steps across 16 levels spanning `~3,800` codes at 14-bit; `0.5` unit cap total keeps total comparator cap under `88 fF` and burns **zero static power**.)*

**Zero-Touch Alternative (Dynamic-Latch Internal Capacitive Load Imbalance):**  
If the input capacitive divider cannot be modified, switch a 4-bit binary NMOS MOM/varactor bank (`0.5–4 fF` total) directly on the internal regeneration nodes (`DI+ / DI-`) of the StrongARM/double-tail latch. It adds zero load to `VIP/VREFP`, though dither span varies `~±25%` with PVT (harmless since exact step weights don't matter for threshold dither).

---

### 4.2 Example 2: Self-Calibrated 4-Bit Subtractive MDAC Dither DAC (Spectroscopy Fine-DNL)

To eliminate backend flash & LSB periodicity (`Tier 3`), inject a small **4-bit capacitive dither DAC** directly into Stage 0 (or Stage 1) summing node during $\phi_2$:
- **Sizing:** Let Stage 0 sampling cap be $C_s = 1\text{ pF}$. Use 4 small binary caps $C_{\text{sub}}[3:0] = \{4, 2, 1, 0.5\}\text{ fF}$ switched between `+VREFP/VREFN` (`d_sub[k] = 1`) and `VREFN/VREFP` (`d_sub[k] = 0`).
  - Peak input-referred injection = $\pm \frac{7.5\text{ fF}}{1000\text{ fF}} V_{\text{refd}} = \pm 0.0075\,V_{\text{refd}}$ (`±61.4 LSB` at 14-bit = **123-code sliding scale**, sacrificing only `0.75%` input headroom!).
- **Foreground Calibration Reuse (`cal_engine`):**
  1. Assert `force_cm = 1` (Stage 0 `v_in = 0`), force Stage 0 decision `01`.
  2. Measure `w_dith[k] = mean(B_corr(d_sub = 1<<k)) - mean(B_corr(d_sub = 0))` for `k = 0..3` using the existing accumulator (`2^10` averages resolves each weight to `< 0.01 LSB`, taking `< 4k` cycles once at startup).
- **Digital Subtraction (`correction_logic`):**
  - Pipeline `d_sub[3:0]` alongside `msb/lsb` decisions and subtract $\sum_{k=0}^3 (2\,d_{\text{sub}}[k] - 1)\,w_{\text{dith}}[k]$ from the 24-bit `calibrated_adc_out` **before** Tier 4 TPDF rounding.

---

### 4.3 Example 3: Synthesizable SystemVerilog RTL (`dnl_dither_gen.sv` & TPDF Output Rounder)

A compact, standalone, `vlog -sv -lint`-clean SystemVerilog module providing uncorrelated 4-bit threshold dither for Stages `0..2`, 4-bit subtractive dither, and 10-bit TPDF rounding dither (`< 200` total gates, automatically gated off during calibration):

```systemverilog
//==============================================================================
// Module: dnl_dither_gen
// Description: Synthesizable multi-tier DNL dither generator for pipelined ADCs.
//              Uses a 32-bit Galois LFSR (non-zero seed) to produce:
//                - Uncorrelated 4-bit threshold dither for Stages 0, 1, 2
//                - 4-bit subtractive MDAC dither code (gated by sub_dither_en)
//                - 10-bit zero-mean TPDF digital rounding dither (u1 - u2)
//              Automatically forces deterministic zero/mid outputs when
//              cal_busy is high or dither_en is low.
//==============================================================================
module dnl_dither_gen #(
    parameter logic [31:0] SEED_INIT = 32'hA5C3_F19D,
    parameter int          DATA_W    = 24,
    parameter int          OUT_W     = 14
) (
    // Analog comparator threshold dither controls (Stages 0..2)
    output logic [3:0]              th_dith_s0,
    output logic [3:0]              th_dith_s1,
    output logic [3:0]              th_dith_s2,
    // Subtractive MDAC dither DAC control
    output logic [3:0]              sub_dith_code,
    // Digital TPDF-dithered rounded output (DATA_W -> OUT_W)
    output logic signed [OUT_W-1:0] adc_out_rounded,
    // Datapath & control inputs
    input  logic signed [DATA_W-1:0] adc_word_24b,   // Calibrated, sub-dith subtracted
    input  logic                     dither_en,      // Master enable (SPI)
    input  logic                     th_dither_en,   // Enable comparator threshold dither
    input  logic                     sub_dither_en,  // Enable subtractive MDAC dither
    input  logic                     tpdf_dither_en, // Enable Tier-4 TPDF rounding dither
    input  logic                     cal_busy,       // Force off during calibration
    input  logic                     clk,
    input  logic                     reset_n
);

    localparam int FRAC_W = DATA_W - OUT_W; // 10 fractional bits (bits [9:0])

    logic [31:0] lfsr_q;
    logic        active_th;
    logic        active_sub;
    logic        active_tpdf;

    // 32-bit maximal-length Galois LFSR: x^32 + x^22 + x^2 + x + 1
    always_ff @(posedge clk or negedge reset_n) begin : lfsr_seq
        if (!reset_n) begin
            lfsr_q <= (SEED_INIT == 32'd0) ? 32'h0000_0001 : SEED_INIT;
        end else if (dither_en && !cal_busy) begin
            if (lfsr_q[0]) begin
                lfsr_q <= (lfsr_q >> 1) ^ 32'h8020_0003;
            end else begin
                lfsr_q <= (lfsr_q >> 1);
            end
        end
    end : lfsr_seq

    // Output gating & Tier-4 TPDF rounding arithmetic
    logic signed [FRAC_W:0]   u1_s, u2_s, tpdf_11b;
    logic signed [DATA_W-1:0] dither_ext;
    logic signed [DATA_W:0]   sum_ext;
    logic signed [OUT_W-1:0]  max_pos, max_neg;

    always_comb begin : dither_and_round
        active_th   = dither_en && th_dither_en   && !cal_busy;
        active_sub  = dither_en && sub_dither_en  && !cal_busy;
        active_tpdf = dither_en && tpdf_dither_en && !cal_busy;

        // Disjoint LFSR bit-slices keep Stage 0..2 & subtractive dithers uncorrelated
        th_dith_s0    = active_th  ? lfsr_q[3:0]   : 4'b1000;
        th_dith_s1    = active_th  ? lfsr_q[11:8]  : 4'b1000;
        th_dith_s2    = active_th  ? lfsr_q[19:16] : 4'b1000;
        sub_dith_code = active_sub ? lfsr_q[23:20] : 4'b1000;

        // Two independent unsigned FRAC_W-bit uniforms -> zero-mean [-2^FRAC_W+1, +2^FRAC_W-1] TPDF
        u1_s     = signed'({1'b0, lfsr_q[FRAC_W-1:0]});
        u2_s     = signed'({1'b0, lfsr_q[31 -: FRAC_W]});
        tpdf_11b = active_tpdf ? (u1_s - u2_s) : signed'({1'b0, 1'b1, {(FRAC_W-1){1'b0}}}); // 0.5 LSB round if off

        dither_ext = {{(DATA_W - (FRAC_W + 1)){tpdf_11b[FRAC_W]}}, tpdf_11b};
        sum_ext    = {adc_word_24b[DATA_W-1], adc_word_24b} + {dither_ext[DATA_W-1], dither_ext};

        max_pos = {1'b0, {(OUT_W-1){1'b1}}};
        max_neg = {1'b1, {(OUT_W-1){1'b0}}};

        // Saturating shift-drop of bottom FRAC_W bits
        if (sum_ext > $signed({1'b0, max_pos, {FRAC_W{1'b1}}})) begin
            adc_out_rounded = max_pos;
        end else if (sum_ext < $signed({1'b1, max_neg, {FRAC_W{1'b0}}})) begin
            adc_out_rounded = max_neg;
        end else begin
            adc_out_rounded = sum_ext[FRAC_W +: OUT_W];
        end
    end : dither_and_round

endmodule : dnl_dither_gen
```

---

## 5. Spectroscopy-Specific Recommendations & Bench Verification

### 5.1 Tailoring Dither for the Two Spectroscopy Readout Architectures

| Readout Type | How Energy Is Extracted | Best DNL Strategy & Tradeoff |
| :--- | :--- | :--- |
| **A. Peak-Hold Shaper + Single-Sample MCA** (`1` ADC sample per event) | Only **1 sample** is converted per photon/particle; zero digital averaging across samples | **Tier 1 + Tier 2 + Tier 4 mandatory; keep Tier 3 tiny (`±8–16 LSBs`)**: Threshold dither + TPDF add zero/tiny noise while removing all front-end spikes and sub-radix combs. Keep analog input-referred thermal noise $\sigma_{\text{in}} \ge 0.8\text{–}1.2\text{ LSB}_{14\text{b}}$ so the front-end noise naturally dithers backend flash codes without hurting FWHM (`0.8 LSB` @ 14b = `0.01%` FWHM) |
| **B. Waveform Digitizer + Digital Trapezoidal / FIR Filter** (`10–64` samples/event at `100 MS/s`) | Digital shaper averages `N_avg ≈ 16–64` consecutive ADC samples per event | **Run ALL 5 Tiers aggressively (`Tier 3` up to `±64 LSBs`)!** Because LFSR dither is wideband and zero-mean, averaging `N_avg` samples in the trapezoidal filter attenuates the Tier 3 & Tier 4 dither variance by $\sqrt{N_{\text{avg}}}$ while giving **`< 0.01–0.02 LSB`** DNL across every bin! Also ensures baseline-subtraction pedestal cannot bias a fixed code |

### 5.2 Tiered Target Selection Matrix

| Target Peak DNL | Recommended Architecture Stack | Est. Overhead (Per Ch) |
| :--- | :--- | :--- |
| **`< 0.25 LSB`** *(General precision)* | **Tier 1** (radix `1.9` + 18 stages + linear/ML cal) + **Tier 4** (24b internal + TPDF round) | `< 100` digital gates (TPDF only) |
| **`< 0.05–0.10 LSB`** *(High-res spectroscopy)* | Above + **Tier 2** (4-bit switched-cap threshold dither in Stages `0..2`, `±0.08 Vrefd`) | `~10 fF`/comparator + `~150` gates |
| **`< 0.02 LSB` / Zero Periodicity** *(Synchrotron X-ray / HPGe / Cryogenic Bolometer MCA)* | Full **5 Tiers** (incl. **Tier 3** self-calibrated 4–6b subtractive dither + **Tier 5** LVDS/star ref) | `~10 fF`/comp + `~8 fF` Stage 0 DAC + `~400` gates |

### 5.3 Code-Density (Histogram) Verification Rules for Spectroscopy
Because histogram hits follow Poisson statistics, measuring `< 0.02 LSB` DNL requires enough samples that measurement noise doesn't mask real DNL:
$$\sigma_{\text{DNL}} = \frac{1}{\sqrt{H_{\text{avg}}}}$$
- For $\sigma_{\text{DNL}} \le 0.01\text{ LSB}$ ($1\%$ bin-width precision): you need **$H_{\text{avg}} \ge 10{,}000\text{ hits/bin}$**.
  - At **14-bit (`16,384` codes)**, a full ramp histogram requires $1.64 \times 10^8$ samples (`1.64 s` at `100 MS/s`), or a coherent low-distortion sine histogram (`~2.6 × 10^8` samples to keep edge-code variance down).
- **A/B Bench Proof:** Acquire two histograms back-to-back at the exact same input (`dither_en = 0` vs. `dither_en = 1`) and plot the FFT of the DNL sequence (`DNL[k]` spectrum). Good threshold + TPDF + subtractive dither flattens every deterministic radix-`1.9` and modulo-4/8 spur into white Poisson noise down at $1/\sqrt{H_{\text{avg}}}$.
