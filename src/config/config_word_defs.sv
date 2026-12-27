//==============================================================================
// File: config_word_defs.sv
// Description: Configuration register address indices (0..54) for config_regfile.
//==============================================================================
`ifndef CONFIG_WORD_DEFS_SV
`define CONFIG_WORD_DEFS_SV

localparam int BUFFER     = 0;
localparam int SHA_0      = 1;
localparam int SHA_1      = 2;
localparam int SHA_2      = 3;
localparam int SHA_3      = 4;
localparam int SHA_4      = 5;
localparam int SHA_5      = 6;
localparam int SHA_6      = 7;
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
localparam int CAL_5      = 36; // [3:0] nl_cal_stages, [4] nl_cal_mode, [5] nl_cal_en, [6] nl_cal_start, [7] nl_cal_both (PWL->SD cascade)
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

// Sigma-Delta Calibration DAC control & static override registers (13'h1038..13'h103B)
localparam int SD_DAC_CFG      = 56; // 8'h38: [0] order_sel, [1] dither_en, [3:2] dither_bits, [4] rz_en, [5] deadtime_en, [6] ext_code_en, [7] ext_en
localparam int SD_DAC_CODE_LO  = 57; // 8'h39: ext_code_in[7:0]
localparam int SD_DAC_CODE_MID = 58; // 8'h3A: ext_code_in[15:8]
localparam int SD_DAC_CODE_HI  = 59; // 8'h3B: [1:0] ext_code_in[17:16]

// Core-writeable status & diagnostic offsets (when addr[12] == 1, offset = addr[7:0])
localparam int STATUS_BUSY_LO = 64; // 8'h40 RO: live core_busy[7:0]
localparam int STATUS_BUSY_HI = 65; // 8'h41 RO: live core_busy[15:8]
localparam int STATUS_DONE_LO = 66; // 8'h42 W1C: sticky cal_done[7:0]
localparam int STATUS_DONE_HI = 67; // 8'h43 W1C: sticky cal_done[15:8]
localparam int STATUS_OVF_LO  = 68; // 8'h44 W1C: sticky overflow_sticky[7:0]
localparam int STATUS_OVF_HI  = 69; // 8'h45 W1C: sticky overflow_sticky[15:8]
localparam int DIAG_BASE      = 80; // 8'h50..8'h5F RO: 16-byte core diag scratchpad
localparam int CH_STATUS_BASE = 96; // 8'h60..8'h6F RO: per-ch {ovf, done, busy, 2'b0, stage[2:0]}

`endif // CONFIG_WORD_DEFS_SV
