//==============================================================================
// File: config_word_defs.sv
// Description: Configuration register address indices (0..54) for config_regfile.
//   Note: Intentionally unguarded because constants are module-scoped localparams
//   included inside multiple modules (required for Xcelium single-file compile unit).
//==============================================================================

localparam int BUFFER     = 0;
localparam int AAF_0      = 1;  // Bessel-Thomson S2D MFB AAF control (was legacy SHA_0)
localparam int AAF_1      = 2;  // Bessel-Thomson S2D MFB AAF gain & offset trim (was legacy SHA_1)
localparam int SHA_2      = 3;  // Legacy spare (SHA-less ADC)
localparam int SHA_3      = 4;  // Legacy spare (SHA-less ADC)
localparam int SHA_4      = 5;  // Legacy spare (SHA-less ADC)
localparam int SHA_5      = 6;  // Legacy spare (SHA-less ADC)
localparam int SHA_6      = 7;  // Legacy spare (SHA-less ADC)
localparam int ADC_0      = 8;
localparam int ADC_1      = 9;
localparam int REF_0      = 10;
localparam int REF_1      = 11;
localparam int REF_2      = 12;
localparam int REF_3      = 13;
localparam int REF_4      = 14;
localparam int REF_5      = 15;
localparam int REF_6      = 16;
localparam int REF_7      = 17;
localparam int REF_8      = 18;
localparam int REF_9      = 19;
localparam int REF_10     = 20;
localparam int REF_11     = 21;
localparam int REF_12     = 22;
localparam int REF_13     = 23;
localparam int CMOS_REF_0 = 24;
localparam int CMOS_REF_1 = 25;
localparam int CMOS_REF_2 = 26;
localparam int CMOS_REF_3 = 27;
localparam int CMOS_REF_4 = 28;
localparam int CMOS_REF_5 = 29;
localparam int CMOS_REF_6 = 30;
localparam int CAL_0      = 31;
localparam int CAL_1      = 32;
localparam int CAL_2      = 33;
localparam int CAL_3      = 34;
localparam int CAL_4      = 35;
localparam int CAL_CH_EN_LO = 34; // Alias for CAL_3: ch 0..7 calibration enable
localparam int CAL_CH_EN_HI = 35; // Alias for CAL_4: ch 8..15 calibration enable
localparam int CAL_5      = 36;
localparam int CAL_6      = 37;
localparam int CAL_7      = 38;
localparam int CAL_8      = 39;
localparam int CAL_9      = 40;
localparam int OVERFLOW   = 41;
localparam int RING_OSC   = 42;
localparam int SPARE      = 43;
localparam int FORCE_0    = 44;
localparam int FORCE_1    = 45;
localparam int FORCE_2    = 46;
localparam int MONITOR    = 47;
localparam int BACKEND_0  = 48;
localparam int BACKEND_1  = 49;
localparam int BACKEND_2  = 50;
localparam int BACKEND_3  = 51;
localparam int BACKEND_4  = 52;
localparam int BACKEND_5  = 53;
localparam int BACKEND_6  = 54;

// Core-writeable status & diagnostic offsets (when addr[12] == 1, offset = addr[7:0])
localparam int AMON_1          = 56;  // 8'h38 R/W: {tota_int_cmfb_en, tota_en, imon_rload_en, imon_sel[2:0], amux_raw_en, amux_riso_en}
localparam int STEP_CTRL       = 57;  // 8'h39 R/W: {diag_clear_w1p, snap_fifo_en, snap_trig_w1p, 3'b0, cal_step_go_w1p, cal_step_mode}
localparam int DIAG_SEL        = 58;  // 8'h3A R/W: {cov_word_sel[1:0], 2'b0, diag_ch_sel[3:0]}
localparam int SNAP_STRIDE_LO  = 59;  // 8'h3B R/W: SNAP_STRIDE[7:0]
localparam int SNAP_STRIDE_HI  = 60;  // 8'h3C R/W: SNAP_STRIDE[15:8]
localparam int DMON_0_CFG      = 61;  // 8'h3D R/W: {dmon_en, dmon0_div[1:0], dmon0_sel[4:0]}
localparam int DMON_1_CFG      = 62;  // 8'h3E R/W: {dmon_lvds_en, dmon1_div[1:0], dmon1_sel[4:0]}
localparam int DMON_STG_CFG    = 63;  // 8'h3F R/W: {3'b0, dmon_stg_sel[4:0]}

localparam int STATUS_BUSY_LO  = 64;  // 8'h40 RO: live core_busy[7:0]
localparam int STATUS_BUSY_HI  = 65;  // 8'h41 RO: live core_busy[15:8]
localparam int STATUS_DONE_LO  = 66;  // 8'h42 W1C: sticky cal_done[7:0]
localparam int STATUS_DONE_HI  = 67;  // 8'h43 W1C: sticky cal_done[15:8]
localparam int STATUS_OVF_LO   = 68;  // 8'h44 W1C: sticky overflow_sticky[7:0]
localparam int STATUS_OVF_HI   = 69;  // 8'h45 W1C: sticky overflow_sticky[15:8]
localparam int CHIP_ID_REV     = 70;  // 8'h46 RO: Silicon/RTL rev ID = 8'h12
localparam int STEP_STATUS     = 71;  // 8'h47 RO: {cal_step_paused, 7'd0}
localparam int STEP_META       = 72;  // 8'h48 RO: {1'b0, phase[1:0], sub_step, stage[3:0]}
localparam int RING_OSC_CNT_LO = 73;  // 8'h49 RO: ring_osc_cnt[7:0]
localparam int RING_OSC_CNT_HI = 74;  // 8'h4A RO: ring_osc_cnt[15:8]
localparam int FIFO_STATUS     = 75;  // 8'h4B RO: {fifo_ovf_sticky, 2'b0, fifo_count[4:0]}
localparam int STEP_MEAS_B0    = 76;  // 8'h4C RO: step_meas_word[7:0]
localparam int STEP_MEAS_B1    = 77;  // 8'h4D RO: step_meas_word[15:8]
localparam int STEP_MEAS_B2    = 78;  // 8'h4E RO: step_meas_word[23:16]
localparam int DIAG_BASE       = 80;  // 8'h50..8'h5F RO: 16-byte core diag scratchpad
localparam int CH_STATUS_BASE  = 96;  // 8'h60..8'h6F RO: per-ch {ovf, done, busy, 2'b0, stage[2:0]}
localparam int SNAP_ADC_B0     = 112; // 8'h70 RO: snap_adc[7:0]
localparam int SNAP_ADC_B1     = 113; // 8'h71 RO: snap_adc[15:8]
localparam int SNAP_ADC_B2     = 114; // 8'h72 RO: snap_adc[23:16] (pops FIFO in FIFO mode)
localparam int SNAP_MSB_B0     = 115; // 8'h73 RO: snap_msb[7:0]
localparam int SNAP_MSB_B1     = 116; // 8'h74 RO: snap_msb[15:8]
localparam int SNAP_MSB_B2     = 117; // 8'h75 RO: {6'b0, snap_msb[17:16]}
localparam int SNAP_LSB_B0     = 118; // 8'h76 RO: snap_lsb[7:0]
localparam int SNAP_LSB_B1     = 119; // 8'h77 RO: snap_lsb[15:8]
localparam int SNAP_LSB_B2     = 120; // 8'h78 RO: {6'b0, snap_lsb[17:16]}
localparam int DIAG_MIN_B0     = 121; // 8'h79 RO: diag_min_code[7:0]
localparam int DIAG_MIN_B1     = 122; // 8'h7A RO: diag_min_code[15:8]
localparam int DIAG_MIN_B2     = 123; // 8'h7B RO: diag_min_code[23:16]
localparam int DIAG_MAX_B0     = 124; // 8'h7C RO: diag_max_code[7:0]
localparam int DIAG_MAX_B1     = 125; // 8'h7D RO: diag_max_code[15:8]
localparam int DIAG_MAX_B2     = 126; // 8'h7E RO: diag_max_code[23:16]
localparam int STAGE_COV_DATA  = 127; // 8'h7F RO: stage_cov byte (DIAG_SEL[7:6]=00/01/10/11, DIAG_SEL[5:4]=byte 0/1/2)
localparam int NL_LUT_BASE     = 128; // 8'h80..8'hFF R/W: 16-knot x 8B PWL ML LUT (rho, c3, c5, c7)
localparam logic [4:0] NL_COEFF_SLOT_BASE = 5'h18; // Per-ch NL coeff slots 5'h18..5'h1B (stg 0..3)
