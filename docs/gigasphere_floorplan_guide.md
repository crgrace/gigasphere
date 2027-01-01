# GigaSphere Full-Chip Floorplanning Guide (`144`-Pad Standard Package)

**Technology:** TSMC 180 nm RF CMOS (`3.3 V` thick-oxide analog + `1.8 V` digital core)  
**Package / Die Target:** **144 pads** (`36` per side @ `92 µm` pad pitch → **~`3.8–4.0 mm × 3.8–4.0 mm`** die, `~15–16 mm²`)  
**Channels:** `16` identical abutment slices (`csa_lna_3p3 → afe_interstage_buf_3p3 → bessel_s2d_mfb_3p3 → adcpipe_core_18stg`)  
**Date:** December 31, 2026  

---

## 1. Macro Floorplan & Noise-Domain Partitioning

The chip flows strictly **quiet analog (West/South) → switched-cap ADC (center) → digital calibration/SPI (North-East) → high-speed LVDS (East/North-East)**, maximizing physical distance between `QIN<0:15>`/`RF_FB<0:15>` and `520 MHz / 1.04 GHz` LVDS toggling:

```mermaid
flowchart LR
    subgraph W["WEST EDGE (Pads 1-36): QIN/RF_FB 0..7 + Refs"]
        AFE0["Ch 0..7 AFE\nCSA + Buf + Monticelli AAF\n(Guard-Ringed)"]
        REFS["Shared Aux:\nDual 1.25V Ref + VREFP/N\n+ VCMO/I + IBIAS"]
    end

    subgraph C["CENTER: 16x ADC Core Strip + Isolation Trench"]
        ADC0["adcpipe_core_18stg\nCh 0..7\n(Tier A -> B -> C -> D -> Flash)"]
        ADC1["adcpipe_core_18stg\nCh 8..15\n(Mirrored/Abutted)"]
    end

    subgraph E["EAST / NORTH-EAST (Pads 73-144): Digital + LVDS"]
        DIG["gigasphere_dig_top (1.8 V)\n16x cal_unit + bootstrap_cal_ctrl\n+ Regfile + SPI + Snap FIFO"]
        SER["1.04 GHz PLL\n+ lvds_ser_clk_div_3p3\n+ 16x lvds_1p8_tx / DCLK"]
    end

    subgraph S["SOUTH EDGE (Pads 37-72): QIN/RF_FB 8..15 + Test"]
        AFE1["Ch 8..15 AFE\nCSA + Buf + Monticelli AAF"]
        TEST["Test Ring:\nAMUX + IMON + Temp Sensor\n+ test_ota_tierA_macro"]
    end

    AFE0 --> ADC0
    AFE1 --> ADC1
    REFS --> ADC0
    REFS --> ADC1
    ADC0 -->|"3.3V->1.8V LS"| DIG
    ADC1 -->|"3.3V->1.8V LS"| DIG
    DIG --> SER
```

---

## 2. Die-Size & Channel-Slice Pitch Budget

| Dimension / Block | Estimate | Notes |
| :--- | :---: | :--- |
| **Pad ring outer span (`36 × 92 µm` + corners)** | **`3.8–4.0 mm` / side** | Fits standard **`LQFP-144`** / **`QFN-144`** or bare-die carrier |
| **Core usable area (inside `~250 µm` pad ring)** | **`~3.3 × 3.3 mm` (`10.9 mm²`)** | Plenty of headroom for 16 channels + shared aux + digital |
| **Per-channel analog pitch (`8` stacked along West/South)** | **`~180–200 µm` height × `~1.3–1.5 mm` length** | `csa_lna_3p3` (`~200 µm`) → `afe_interstage_buf_3p3` (`~150 µm`) → `bessel_s2d_mfb_3p3` (`~250 µm`) → `adcpipe_core_18stg` (`~800 µm`) |
| **Shared References + `ibias_top_3p3` + `test_ota_tierA_macro`** | **`~0.6 × 1.2 mm`** | Placed near South-West corner adjacent to `VREF_*` & `PAD_TOTA_*` pads |
| **Digital Core (`gigasphere_dig_top`, `1.8 V` std cells)** | **`~1.0 × 2.6 mm`** | East-center, behind double guard-ring moat |
| **PLL + `lvds_ser_clk_div_3p3` + `16×` LVDS TX** | **`~0.4 × 2.8 mm`** | Directly behind East/North-East `DOUT[15:0]` pads |

*(Recommended geometry check: keep **two `8`-channel banks** — Ch `0..7` feeding West pads `3..21`, Ch `8..15` feeding South pads `38..56` — **or** rotate/abut symmetrically so every `QIN<k>, RF_FB<k>` pair routes straight out to its pad with zero crossings!)*

---

## 3. Critical Isolation, Guard-Ring & Routing Rules

1. **`QIN<k>` & `RF_FB<k>` Pairs (Ultra-Low-Leakage / Parasitic Control):**
   - Route `QIN<k>` and `RF_FB<k>` side-by-side straight to adjacent pads (see updated `144`-pad Table 2 in `GigaSphere_Datasheet.md`).
   - Surround every `csa_lna_3p3` summing node with a quiet `VSSA` guard ring; **zero metal crossover** from `csa_out` or clocks over `qin`.
   - On the PCB, place each `0201`/`0402` external `R_f` (`100 MΩ`) directly across the adjacent `QIN<k>`–`RF_FB<k>` bondfingers with a **ground-plane cut-out underneath the resistor body** (`C_par,ext ≤ 50–100 fF`).
2. **Analog ↔ Digital Isolation Moat:**
   - Insert a **`≥ 30–50 µm` substrate keep-out trench** with **double guard rings** (`P+` tied to quiet `VSSA`, `N+` in N-well tied to `VDDA3P3`) separating the `adcpipe_core_18stg` bank from `gigasphere_dig_top` (`1.8 V`).
   - Place **`3.3 V → 1.8 V` decision level shifters** at the eastern boundary of each ADC slice so long buses run at `1.8 V` only inside the digital domain.
3. **Power Grid & Star Ground (`< 1%` IR Drop at `85 °C`):**
   - Full-chip current estimate: `~50 mW/ch × 16 ≈ 0.80 W` analog + `~0.15 W` digital/LVDS (`~0.95 W` total, **`~240 mA`** on `VDDA3P3`).
   - Distribute `VDDA3P3` / `VSSA` on top-level thick metal (`M5/M6`) trunks from all `8` `VDDA3P3` and `16` `VSSA` pads (`2:1` ground ratio).
   - Keep **`VSSA` and `VSSD` strictly separated on-die**; join them at a single star point on the PCB.
4. **High-Speed Clocks & LVDS (`1.04 GHz` / `520 MHz`):**
   - Shield `clk_1g04`, `clk_520m_ddr`, and `clk_65m_word` with `VSSD` coplanar shields.
   - Route all `16 × DOUT[k]_{P,N}` and `DCLK_{P,N}` as length-matched `100 Ω` differential pairs straight out to the East/North-East edge.
5. **Reference & Decoupling Placement:**
   - Place `VREF_1P25`, `VREFP_EXT`, `VREFN_EXT`, `VCMO_EXT`, `VCMI_EXT` right at the South-West corner between Ch `0..7` and Ch `8..15` to minimize reference IR drop and Kelvin-sense symmetrically to both 8-channel banks!
   - Pack on-chip MIM decap into every spare corner inside `refgen_*`, `adcpipe_core_18stg`, and the `VDDD1P8` power mesh.
