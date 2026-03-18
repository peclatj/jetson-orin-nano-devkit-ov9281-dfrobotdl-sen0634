/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ov9281_mode_tbls.h - OV9281 sensor mode tables
 *
 * Copyright (c) 2025, Jonathan Peclat. All rights reserved.
 *
 * Register values derived from:
 *   - OV9281 datasheet
 *   - Rockchip/ArduCAM RPi driver (ov9281.c)
 *   - NXP i.MX8MP driver (ov9281_mipi.c)
 */

#ifndef __OV9281_MODE_TBLS_H__
#define __OV9281_MODE_TBLS_H__

#include <media/camera_common.h>

/* ---- Sentinel values for register tables ---- */
#define OV9281_TABLE_WAIT_MS    0xFFFF  /* special addr: val = delay in ms */
#define OV9281_TABLE_END        0xFFFE  /* marks end of register table     */

/* Reuse kernel reg_8 struct: { u16 addr; u8 val; } */
typedef struct reg_8 ov9281_reg;

/*
 * Mode indices - must match mode_table[] array order below.
 * Used by set_mode() via s_data->mode_prop_idx.
 */
enum {
    OV9281_MODE_1280X800 = 0,
    OV9281_MODE_640X400,
    OV9281_MODE_START_STREAM,
    OV9281_MODE_STOP_STREAM,
    OV9281_MODE_TEST_PATTERN,
};

/*
 * Common initialization registers - written for every mode before
 * mode-specific registers. Values from OmniVision reference design,
 * many registers are undocumented internal analog tuning values.
 */
static const ov9281_reg ov9281_common_regs[] = {
    /* ---- Software reset ---- */
    {0x0103, 0x01},  /* SC_SOFTWARE_RESET: bit[0]=1 triggers reset */
    {OV9281_TABLE_WAIT_MS, 10}, /* wait 10ms for reset to complete */

    /* ---- PLL1 configuration (drives MIPI pixel clock) ----
     * See PLL1 diagram (figure 2-11 in datasheet):
     * XVCLK=24MHz -> pre_div0(0x030A)=1 -> pre_div(0x0300)=/2 -> 12MHz
     * -> multiplier(0x0302)=50 -> VCO=600MHz
     * -> M_div(0x0303)=/1 -> MIPI_div(0x0304)=/4 -> PLL1 pix clk=150MHz
     */
    {0x0302, 0x32},  /* PLL_CTRL_02: pll1_multiplier[7:0] = 0x32 = 50 */
    {0x030e, 0x02},  /* PLL_CTRL_0E: pll2_sys_div = 2 */

    /* ---- System/IO pad control ---- */
    {0x3001, 0x00},  /* IO_CTRL0: pd_data_en/pd_pk = 0 (pads enabled) */
    {0x3004, 0x00},  /* IO_CTRL3: IO pad output enable[17:16] = disabled */
    {0x3005, 0x00},  /* IO_CTRL4: IO pad output enable[15:8]  = disabled */
    {0x3006, 0x04},  /* IO_CTRL5: IO pad output enable[7:0], bit[2]=1 (STROBE output enabled) */
    {0x3011, 0x0a},  /* MIPI_PHY_CTRL: bit[3]=1 mipi_pad_en, bit[1]=1 */
    {0x3013, 0x18},  /* MIPI_PHY_CTRL2: bit[4]=1 pgm_lptx drive strength, bit[3]=1 */
    {0x3022, 0x01},  /* SC_SCCB_ID3: SCCB misc control */
    {0x3023, 0x00},  /* SC_PWR_DOWN: power down control = all active */

    /* ---- Low power / sleep mode ---- */
    {0x302c, 0x00},  /* SC_SLEEP_CTR: sleep period[31:24] = 0 (disabled) */
    {0x302f, 0x00},  /* SC_SLEEP_CTR3: sleep period[7:0]  = 0 (disabled) */
    {0x3030, 0x04},  /* SC_SNAP_CTR: bit[2]=1 external trigger snapshot mode */
    {0x3039, 0x32},  /* SC_MIPI_LANE: bits[7:5]=001 (2-lane), bit[4]=1 (MIPI en), bit[1]=1 */
    {0x303a, 0x00},  /* SC_MIPI_LANE2: MIPI lane disable = none (all lanes active) */
    {0x303f, 0x01},  /* SC_FRAME_ON: frame_on_number = 1 frame per trigger */

    /* ---- AEC/AGC exposure defaults ----
     * Exposure = (0x3500[3:0] << 16) | (0x3501 << 8) | 0x3502
     * Low 4 bits of 0x3502 are fractional (always 0 here)
     * Default = 0x002a90 >> 4 = 0x2a9 = 681 lines
     */
    {0x3500, 0x00},  /* EXPO[19:16] = 0 */
    {0x3501, 0x2a},  /* EXPO[15:8]  = 0x2a */
    {0x3502, 0x90},  /* EXPO[7:0]   = 0x90 (low 4 bits = fraction = 0) */
    {0x3503, 0x08},  /* AEC_MANUAL: bit[3]=1 gain_prec16_en (real gain format) */
    {0x3505, 0x8c},  /* GCVT_OPTION: bit[7]=1, bits[3:2]=11 (required by OV) */
    {0x3507, 0x03},  /* GAIN_SHIFT: bits[1:0]=11 = left shift 3 bits (8x internal gain multiplier)
                      * TODO: may need to compensate in set_gain() if image is overexposed */
    {0x3508, 0x00},  /* GAIN[10:8] = 0 */
    {0x3509, 0x10},  /* GAIN[7:0]  = 0x10 = 1x gain (real gain format, factor=16) */

    /* ---- Analog tuning (undocumented internal registers) ----
     * These values are from OmniVision reference design.
     * Do not modify without OmniVision guidance.
     */
    {0x3610, 0x80},  /* analog control (undocumented) */
    {0x3611, 0xa0},  /* analog control (undocumented) */
    {0x3620, 0x6f},  /* analog control (undocumented) */
    {0x3632, 0x56},  /* analog control (undocumented) */
    {0x3633, 0x78},  /* analog control (undocumented) */
    {0x3666, 0x00},  /* FSIN_CTRL: bit[0]=0 FSIN/VSYNC pin = input from FSIN pin */
    {0x366f, 0x5a},  /* analog control (undocumented) */
    {0x3680, 0x84},  /* analog control (undocumented) */
    {0x3712, 0x80},  /* analog control (undocumented) */
    {0x372d, 0x22},  /* analog control (undocumented) */
    {0x3731, 0x80},  /* analog control (undocumented) */
    {0x3732, 0x30},  /* analog control (undocumented) */
    {0x377d, 0x22},  /* analog control (undocumented) */
    {0x3788, 0x02},  /* analog control (undocumented) */
    {0x3789, 0xa4},  /* analog control (undocumented) */
    {0x378a, 0x00},  /* analog control (undocumented) */
    {0x378b, 0x4a},  /* analog control (undocumented) */
    {0x3799, 0x20},  /* analog control (undocumented) */
    {0x3881, 0x42},  /* analog control (undocumented) */
    {0x38b1, 0x00},  /* analog control (undocumented) */

    /* ---- Strobe / PWM control ---- */
    {0x3920, 0xff},  /* STROBE_CTRL: PWM strobe pattern = 0xff */

    /* ---- BLC (Black Level Calibration) ---- */
    {0x4010, 0x40},  /* BLC_CTRL: bit[6]=1 gain_chg_trig_en (recalibrate on gain change) */
    {0x4043, 0x40},  /* BLC_CTRL2: bit[6]=1 bot_blk_ln_en */

    /* ---- Output format control ---- */
    {0x4307, 0x30},  /* EMBED_CTRL: bits[7:4]=0011 embed_st (embedded data line start) */
    {0x4317, 0x00},  /* DVP_CTRL: DVP interface disabled (MIPI mode) */
    {0x4501, 0x00},  /* output control */
    {0x450a, 0x08},  /* output control */

    /* ---- VFIFO control ---- */
    {0x4601, 0x04},  /* VFIFO_CTRL: read start low = 4 */
    {0x470f, 0x00},  /* DVP bypass select = 0 */

    /* ---- Power charge control ---- */
    {0x4f07, 0x00},  /* PCHG_ST_OFFS: power charge start offset = 0 */

    /* ---- MIPI control ---- */
    {0x4800, 0x00},  /* MIPI_CTRL: normal operation */

    /* ---- ISP control ---- */
    {0x5000, 0x9f},  /* ISP_CTRL0: BLC on, WC on, DPC buffer on, AWB gain on, BLC all on */
    {0x5001, 0x00},  /* ISP_CTRL1: all functions in normal mode */
    {0x5e00, 0x00},  /* PRE_ISP_TEST: test pattern disabled (bit[7]=0) */
    {0x5d00, 0x07},  /* undocumented */
    {0x5d01, 0x00},  /* undocumented */

    {OV9281_TABLE_END, 0x00},
};

/*
 * 1280x800 full resolution mode
 * HTS = 0x02D8 = 728 pixels/line
 * VTS = 0x038E = 910 lines/frame
 * pixel_clock = 150MHz
 * max_fps = 150MHz / (728 * 910) = ~226fps
 * (actual max fps limited by PLL and MIPI bandwidth to 120fps)
 */
static const ov9281_reg ov9281_1280x800_regs[] = {
    {0x3778, 0x00},  /* timing control (undocumented) */

    /* ---- Sensor window start/end ---- */
    {0x3800, 0x00},  /* TIMING_HS[11:8]: horizontal start = 0 */
    {0x3801, 0x00},  /* TIMING_HS[7:0]:  horizontal start low */
    {0x3802, 0x00},  /* TIMING_VS[10:8]: vertical start = 0 */
    {0x3803, 0x00},  /* TIMING_VS[7:0]:  vertical start low */
    {0x3804, 0x05},  /* TIMING_HW[11:8]: horizontal end high */
    {0x3805, 0x0f},  /* TIMING_HW[7:0]:  horizontal end = 1295 */
    {0x3806, 0x03},  /* TIMING_VH[10:8]: vertical end high */
    {0x3807, 0x2f},  /* TIMING_VH[7:0]:  vertical end = 815 */

    /* ---- ISP output size ---- */
    {0x3808, 0x05},  /* TIMING_DVPHO[11:8]: output width high */
    {0x3809, 0x00},  /* TIMING_DVPHO[7:0]:  output width = 1280 */
    {0x380a, 0x03},  /* TIMING_DVPVO[10:8]: output height high */
    {0x380b, 0x20},  /* TIMING_DVPVO[7:0]:  output height = 800 */

    /* ---- Horizontal/Vertical timing ---- */
    {0x380c, 0x02},  /* TIMING_HTS[11:8]: HTS high byte */
    {0x380d, 0xd8},  /* TIMING_HTS[7:0]:  HTS low  = 728 total pixels/line */
    {0x380e, 0x03},  /* TIMING_VTS[15:8]: VTS high byte */
    {0x380f, 0x8e},  /* TIMING_VTS[7:0]:  VTS low  = 910 total lines/frame */

    /* ---- ISP window offset (border pixels) ---- */
    {0x3810, 0x00},  /* TIMING_HOFFS[11:8]: H offset high */
    {0x3811, 0x08},  /* TIMING_HOFFS[7:0]:  H offset = 8 pixels */
    {0x3812, 0x00},  /* TIMING_VOFFS[10:8]: V offset high */
    {0x3813, 0x08},  /* TIMING_VOFFS[7:0]:  V offset = 8 lines */

    /* ---- Subsampling (no binning for full resolution) ---- */
    {0x3814, 0x11},  /* TIMING_X_INC: H subsample = 1 (no skip), bits[7:4]=odd, [3:0]=even */
    {0x3815, 0x11},  /* TIMING_Y_INC: V subsample = 1 (no skip) */

    /* ---- Format control ---- */
    {0x3820, 0x40},  /* TIMING_FORMAT1: bit[6]=1 vbin_en disabled, no vflip */
    {0x3821, 0x00},  /* TIMING_FORMAT2: no hflip, no hmirror */

    /* ---- BLC window ---- */
    {0x4003, 0x40},  /* BLC_CTRL3: bit[6]=1 */
    {0x4008, 0x04},  /* BLC_ST_LINE: BLC start line = 4 */
    {0x4009, 0x0b},  /* BLC_END_LINE: BLC end line = 11 */
    {0x400c, 0x00},  /* BLC_ST_COL: BLC start column high */
    {0x400d, 0x07},  /* BLC_END_COL: BLC end column = 7 */
    {0x4507, 0x00},  /* output control */
    {0x4509, 0x00},  /* output control */

    {OV9281_TABLE_END, 0x00},
};

/*
 * 640x400 binned mode
 * 2x2 binning from full array
 * HTS = 0x02D8 = 728, VTS = 0x0208 = 520
 * lower resolution but higher frame rate possible
 */
static const ov9281_reg ov9281_640x400_regs[] = {
    {0x3778, 0x10},  /* timing control: bit[4]=1 enables binning mode */

    /* ---- Sensor window (full array for binning input) ---- */
    {0x3800, 0x00},  /* TIMING_HS[11:8]: horizontal start = 0 */
    {0x3801, 0x00},  /* TIMING_HS[7:0]:  horizontal start low */
    {0x3802, 0x00},  /* TIMING_VS[10:8]: vertical start = 0 */
    {0x3803, 0x00},  /* TIMING_VS[7:0]:  vertical start low */
    {0x3804, 0x05},  /* TIMING_HW[11:8]: horizontal end high */
    {0x3805, 0x0f},  /* TIMING_HW[7:0]:  horizontal end = 1295 */
    {0x3806, 0x03},  /* TIMING_VH[10:8]: vertical end high */
    {0x3807, 0x2f},  /* TIMING_VH[7:0]:  vertical end = 815 */

    /* ---- ISP output size (half of full resolution) ---- */
    {0x3808, 0x02},  /* TIMING_DVPHO[11:8]: output width high */
    {0x3809, 0x80},  /* TIMING_DVPHO[7:0]:  output width = 640 */
    {0x380a, 0x01},  /* TIMING_DVPVO[10:8]: output height high */
    {0x380b, 0x90},  /* TIMING_DVPVO[7:0]:  output height = 400 */

    /* ---- Timing ---- */
    {0x380c, 0x02},  /* TIMING_HTS[11:8]: HTS high */
    {0x380d, 0xd8},  /* TIMING_HTS[7:0]:  HTS = 728 */
    {0x380e, 0x02},  /* TIMING_VTS[15:8]: VTS high */
    {0x380f, 0x08},  /* TIMING_VTS[7:0]:  VTS = 520 lines/frame */

    /* ---- ISP window offset ---- */
    {0x3810, 0x00},  /* TIMING_HOFFS[11:8]: H offset high */
    {0x3811, 0x04},  /* TIMING_HOFFS[7:0]:  H offset = 4 pixels */
    {0x3812, 0x00},  /* TIMING_VOFFS[10:8]: V offset high */
    {0x3813, 0x04},  /* TIMING_VOFFS[7:0]:  V offset = 4 lines */

    /* ---- 2x2 binning ---- */
    {0x3814, 0x31},  /* TIMING_X_INC: H subsample step = 3/1 (2x binning) */
    {0x3815, 0x22},  /* TIMING_Y_INC: V subsample step = 2/2 (2x binning) */

    /* ---- Format control ---- */
    {0x3820, 0x60},  /* TIMING_FORMAT1: bit[6]=1 vbin_en, bit[5]=1 vskip_en */
    {0x3821, 0x01},  /* TIMING_FORMAT2: bit[0]=1 hbin_en */

    /* ---- BLC window (adjusted for binned resolution) ---- */
    {0x4008, 0x02},  /* BLC_ST_LINE:  start = 2 */
    {0x4009, 0x05},  /* BLC_END_LINE: end   = 5 */
    {0x400c, 0x00},  /* BLC_ST_COL:  start column high */
    {0x400d, 0x03},  /* BLC_END_COL: end   = 3 */
    {0x4507, 0x03},  /* output control */
    {0x4509, 0x80},  /* output control */

    {OV9281_TABLE_END, 0x00},
};

/*
 * Start streaming table
 * Written after set_mode() to begin frame output.
 * Selects 10-bit output format then releases standby.
 */
static const ov9281_reg ov9281_start_stream[] = {
    /* ---- Select 10-bit output format ----
     * Alternative: use 0x030d=0x60 and 0x3662=0x07 for 8-bit output
     */
    {0x030d, 0x50},  /* PLL_CTRL_0D: pll2_multiplier[7:0] = 0x50 = 80 (10-bit PLL config) */
    {0x3662, 0x05},  /* MIPI_CTRL: bit[2:0]=101 selects 10-bit mode */

    /* ---- Exit software standby ---- */
    {0x0100, 0x01},  /* SC_CTRL0100: bit[0]=1 streaming, 0=standby */

    {OV9281_TABLE_END, 0x00},
};

/*
 * Stop streaming table
 * Enter software standby — sensor stops outputting frames.
 * After writing this table the driver issues a SW reset (0x0103=0x01)
 * and waits one frame period for clean shutdown.
 */
static const ov9281_reg ov9281_stop_stream[] = {
    {0x0100, 0x00},  /* SC_CTRL0100: bit[0]=0 software standby */

    {OV9281_TABLE_END, 0x00},
};

/*
 * Test pattern table
 * Enables color bar pattern for pipeline validation during bring-up.
 * Use test_mode=1 module parameter to activate.
 *
 * 0x5E00 PRE_ISP_TEST_SETTING:
 *   bit[7]=1   enable test pattern
 *   bit[3:2]   pattern select:
 *              00 = color bar
 *              01 = random data
 *              10 = square
 *              11 = black image
 */
static const ov9281_reg ov9281_test_pattern[] = {
    {0x5e00, 0x80},  /* PRE_ISP_TEST: bit[7]=1 color bar enabled */

    {OV9281_TABLE_END, 0x00},
};

/*
 * mode_table - indexed by OV9281_MODE_* enum values
 * Used by set_mode() and start/stop_streaming() via mode_table[idx]
 */
static const ov9281_reg * const mode_table[] = {
    [OV9281_MODE_1280X800]     = ov9281_1280x800_regs,
    [OV9281_MODE_640X400]      = ov9281_640x400_regs,
    [OV9281_MODE_START_STREAM] = ov9281_start_stream,
    [OV9281_MODE_STOP_STREAM]  = ov9281_stop_stream,
    [OV9281_MODE_TEST_PATTERN] = ov9281_test_pattern,
};

/*
 * Supported frame rates per mode
 * OV9281 can run 1280x800 up to 120fps (10-bit) or 144fps (8-bit)
 * 640x400 binned mode can run faster due to lower data rate
 */
static const int ov9281_120fps[] = { 120 };
static const int ov9281_60fps[]  = { 60  };

/*
 * ov9281_frmfmt - frame format table
 * Consumed by camera_common framework to populate V4L2 format enumeration.
 * Must match mode_table[] entries.
 */
static const struct camera_common_frmfmt ov9281_frmfmt[] = {
    {
        .size           = {1280, 800},
        .framerates     = ov9281_120fps,
        .num_framerates = 1,
        .hdr_en         = false,
        .mode           = OV9281_MODE_1280X800,
    },
    {
        .size           = {640, 400},
        .framerates     = ov9281_60fps,
        .num_framerates = 1,
        .hdr_en         = false,
        .mode           = OV9281_MODE_640X400,
    },
};

#endif /* __OV9281_MODE_TBLS_H__ */
