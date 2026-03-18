/*
 * nv_ov9281.c - ov9281 sensor driver
 * author: Jonathan Peclat peclatj@bluewin.ch
 *
 */

#include <nvidia/conftest.h>

#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/version.h>

#include <media/tegra_v4l2_camera.h>
#include <media/tegracam_core.h>
#include "ov9281_mode_tbls.h"
//#define CREATE_TRACE_POINTS
//#include <trace/events/ov9281.h>

/* ---- Chip identification ---- */
#define OV9281_CHIP_ID_HIGH_ADDR    0x300A
#define OV9281_CHIP_ID_LOW_ADDR     0x300B
#define OV9281_CHIP_ID              0x9281

/* ---- Software reset ---- */
#define OV9281_SW_RESET_ADDR        0x0103

/* ---- Group hold ---- */
#define OV9281_GROUP_ACCESS_ADDR    0x3208
#define OV9281_GROUP_HOLD_START     0x00
#define OV9281_GROUP_HOLD_END       0x10
#define OV9281_GROUP_LAUNCH         0xA0

/* ---- Gain registers (11-bit, low 4 bits = fraction) ---- */
#define OV9281_GAIN_REG_COUNT        2
#define OV9281_GAIN_H_ADDR          0x3508  // bits [10:8]
#define OV9281_GAIN_L_ADDR          0x3509  // bits [7:0]
#define OV9281_GAIN_H_MASK          0x07
#define OV9281_GAIN_MIN     0x10   /* 1.0x — matches min_gain_val/gain_factor */
#define OV9281_GAIN_MAX     0xF8   /* 15.5x — matches max_gain_val/gain_factor */

/* ---- Exposure registers (20-bit, low 4 bits = fraction) ---- */
#define OV9281_EXPOSURE_REG_COUNT    3
#define OV9281_EXPOSURE_ADDR_H      0x3500  // bits [19:16]
#define OV9281_EXPOSURE_ADDR_MID    0x3501  // bits [15:8]
#define OV9281_EXPOSURE_ADDR_L      0x3502  // bits [7:0]

/* ---- Frame length registers ---- */
#define OV9281_FRAME_LENGTH_REG_COUNT 2
#define OV9281_FRAME_LENGTH_ADDR_H  0x380E
#define OV9281_FRAME_LENGTH_ADDR_L  0x380F

/* ---- Flip registers ---- */
#define OV9281_TIMING_FORMAT1_ADDR  0x3820  // vflip
#define OV9281_TIMING_FORMAT2_ADDR  0x3821  // hflip
#define OV9281_FLIP_BIT             BIT(2)

/* ---- Test pattern ---- */
#define OV9281_TEST_PATTERN_ADDR    0x5E00

/* ---- Sensor limits ---- */
#define OV9281_MIN_FRAME_LENGTH     0x0320
#define OV9281_MAX_FRAME_LENGTH     0x7FFF
#define OV9281_EXPOSURE_OFFSET      25      // lines margin below frame length

/* ---- Fuse ID ---- */
#define OV9281_FUSE_ID_ADDR         0x300A  // reuse chip ID as simple unique ID
#define OV9281_FUSE_ID_SIZE         2       // 2 bytes (high + low chip ID)
#define OV9281_FUSE_ID_STR_SIZE     (OV9281_FUSE_ID_SIZE * 2)

/* ---- Streaming ---- */
#define OV9281_REG_MODE_SELECT  0x0100
#define OV9281_MODE_STANDBY     0x00
#define OV9281_MODE_STREAMING   0x01

// Inform Kernel of this module compatibily,
// should match device tree compatible field
static const struct of_device_id ov9281_of_match[] = {
	{ .compatible = "ovti,ov9281",},
	{ },
};
MODULE_DEVICE_TABLE(of, ov9281_of_match);

static const u32 ctrl_cid_list[] = {
    TEGRA_CAMERA_CID_GAIN,
    TEGRA_CAMERA_CID_EXPOSURE,
    TEGRA_CAMERA_CID_FRAME_RATE,
    TEGRA_CAMERA_CID_FUSE_ID,
};

struct ov9281 {
    struct i2c_client          *i2c_client;
    struct v4l2_subdev         *subdev;
    u8                         fuse_id[OV9281_FUSE_ID_SIZE];
    u32                        frame_length;
    bool                       v_flip;
    bool                       h_mirror;
    struct camera_common_data  *s_data;
    struct tegracam_device     *tc_dev;
};

static const struct regmap_config sensor_regmap_config = {
    .reg_bits = 16,   /* OV9281 uses 16-bit register addresses */
    .val_bits = 8,    /* and 8-bit register values */
    /*
     * No register caching for now — simpler and safer during bring-up.
     * Avoids stale cached values if registers change due to sensor
     * internal state machine. Can be changed to REGCACHE_RBTREE later
     * for performance once the driver is stable.
     */
    .cache_type = REGCACHE_NONE,
    .use_single_read = true,
    .use_single_write = true,
};

/* ---- Helper function to combine values into registers ---- */

static inline void ov9281_get_frame_length_regs(ov9281_reg *regs,
				u32 frame_length)
{
	regs->addr = OV9281_FRAME_LENGTH_ADDR_H;
    regs->val  = (frame_length >> 8) & 0x7f;  /* bits [14:8], max 0x7F */

    (regs + 1)->addr = OV9281_FRAME_LENGTH_ADDR_L;
    (regs + 1)->val  = frame_length & 0xff;    /* bits [7:0] */
}

static inline void ov9281_get_coarse_time_regs(ov9281_reg *regs,
                                                u32 coarse_time)
{
    regs->addr = OV9281_EXPOSURE_ADDR_H;
    regs->val  = (coarse_time >> 12) & 0x0f;  /* bits [19:16] */

    (regs + 1)->addr = OV9281_EXPOSURE_ADDR_MID;
    (regs + 1)->val  = (coarse_time >> 4) & 0xff; /* bits [15:8] */

    (regs + 2)->addr = OV9281_EXPOSURE_ADDR_L;
    (regs + 2)->val  = (coarse_time & 0x0f) << 4; /* bits [7:4], low 4 bits are fraction = 0 */
}

static inline void ov9281_get_gain_regs(ov9281_reg *regs,
                                         u16 gain)
{
    regs->addr = OV9281_GAIN_H_ADDR;
    regs->val  = (gain >> 8) & OV9281_GAIN_H_MASK;  /* bits [10:8], mask=0x07 */

    (regs + 1)->addr = OV9281_GAIN_L_ADDR;
    (regs + 1)->val  = gain & 0xff;                  /* bits [7:0] */
}

static int test_mode;
module_param(test_mode, int, 0644);

static inline int ov9281_read_reg(struct camera_common_data *s_data,
				u16 addr, u8 *val)
{
	int err = 0;
	u32 reg_val = 0;

	err = regmap_read(s_data->regmap, addr, &reg_val);
	*val = reg_val & 0xFF;

	return err;
}

static int ov9281_write_reg(struct camera_common_data *s_data,
				u16 addr, u8 val)
{
	int err = 0;
	struct device *dev = s_data->dev;

	err = regmap_write(s_data->regmap, addr, val);
	if (err)
		dev_err(dev, "%s: i2c write failed, 0x%x = %x\n",
			__func__, addr, val);

	return err;
}

static int ov9281_write_table(struct ov9281 *priv,
				const ov9281_reg table[])
{
	struct camera_common_data *s_data = priv->s_data;

	return regmap_util_write_table_8(s_data->regmap,
					 table,
					 NULL, 0,
					 OV9281_TABLE_WAIT_MS,
					 OV9281_TABLE_END);
}

static int ov9281_set_group_hold(struct tegracam_device *tc_dev, bool val)
{
	struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    int err = 0;

    if (val) {
        /* Start group hold — buffer subsequent register writes */
        err = ov9281_write_reg(s_data, OV9281_GROUP_ACCESS_ADDR,
                               OV9281_GROUP_HOLD_START);
    } else {
        /* End group hold — mark end of buffered writes */
        err = ov9281_write_reg(s_data, OV9281_GROUP_ACCESS_ADDR,
                               OV9281_GROUP_HOLD_END);
        if (err)
            goto fail;

        /* Launch — apply all buffered writes atomically at next frame */
        err = ov9281_write_reg(s_data, OV9281_GROUP_ACCESS_ADDR,
                               OV9281_GROUP_LAUNCH);
    }

fail:
    if (err)
        dev_dbg(dev, "%s: group hold control error\n", __func__);
    return err;
}

static int ov9281_set_gain(struct tegracam_device *tc_dev, s64 val)
{
	    struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    const struct sensor_mode_properties *mode =
        &s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
    ov9281_reg reg_list[OV9281_GAIN_REG_COUNT];
    int err = 0;
    u16 gain;
    int i;

    if (mode->control_properties.gain_factor == 0) {
        dev_err(dev, "%s: gain_factor is 0\n", __func__);
        return -EINVAL;
    }

	/*
     * Framework passes val in Q format scaled by gain_factor (16).
     * OV9281 gain register uses the same 16x scaling in real gain format
     * (0x3503[2] = 0, which is the default).
     * So register value = val / gain_factor * 16 = val directly.
     * Clamp to valid register range [OV9281_GAIN_MIN, OV9281_GAIN_MAX].
     *
     * TODO: The common init table sets 0x3507 = 0x03 (GAIN SHIFT register)
     * which applies a 3-bit left shift internally, effectively multiplying
     * all gain values by 8. If the image appears overexposed or the gain
     * range feels wrong, this shift may need to be accounted for here.
     * Options:
     *   1. Divide gain by 8 before writing to compensate
     *   2. Set 0x3507 = 0x00 in the init table to disable the shift
     *   3. Adjust min_gain_val/max_gain_val in the device tree
     */
    gain = (u16)(val * 16 / mode->control_properties.gain_factor);
    gain = clamp_t(u16, gain, OV9281_GAIN_MIN, OV9281_GAIN_MAX);

    dev_dbg(dev, "%s: gain reg: %d\n", __func__, gain);

    ov9281_get_gain_regs(reg_list, gain);

    for (i = 0; i < OV9281_GAIN_REG_COUNT; i++) {
        err = ov9281_write_reg(s_data, reg_list[i].addr, reg_list[i].val);
        if (err) {
            dev_dbg(dev, "%s: gain control error\n", __func__);
            return err;
        }
    }

    return 0;
}

static int ov9281_set_frame_rate(struct tegracam_device *tc_dev, s64 val)
{
    struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    struct ov9281 *priv = (struct ov9281 *)tc_dev->priv;
    const struct sensor_mode_properties *mode =
        &s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
    ov9281_reg reg_list[OV9281_FRAME_LENGTH_REG_COUNT];
    int err = 0;
    u32 frame_length;
    int i;

    if (mode->image_properties.line_length == 0 || val == 0) {
        dev_err(dev, "%s: line_length=%d frame_rate=%lld\n",
                __func__, mode->image_properties.line_length, val);
        return -EINVAL;
    }

    /*
     * frame_length (lines) = pixel_clock / (line_length * frame_rate)
     * val is in Q format scaled by framerate_factor (1000000)
     */
    frame_length = mode->signal_properties.pixel_clock.val *
                   mode->control_properties.framerate_factor /
                   mode->image_properties.line_length / val;

    /* Clamp to valid range */
    frame_length = clamp_t(u32, frame_length,
                           OV9281_MIN_FRAME_LENGTH,
                           OV9281_MAX_FRAME_LENGTH);

    priv->frame_length = frame_length;

    dev_dbg(dev, "%s: val=%lld frame_length=%d\n",
            __func__, val, frame_length);

    ov9281_get_frame_length_regs(reg_list, frame_length);

    for (i = 0; i < OV9281_FRAME_LENGTH_REG_COUNT; i++) {
        err = ov9281_write_reg(s_data, reg_list[i].addr, reg_list[i].val);
        if (err) {
            dev_dbg(dev, "%s: frame rate control error\n", __func__);
            return err;
        }
    }

    return 0;
}

static int ov9281_set_exposure(struct tegracam_device *tc_dev, s64 val)
{
	struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    struct ov9281 *priv = (struct ov9281 *)tc_dev->priv;
    const struct sensor_mode_properties *mode =
        &s_data->sensor_props.sensor_modes[s_data->mode_prop_idx];
    ov9281_reg reg_list[OV9281_EXPOSURE_REG_COUNT];
    int err = 0;
    u32 coarse_time;
    u32 max_coarse_time;
    int i;

    if (mode->control_properties.exposure_factor == 0 ||
        mode->image_properties.line_length == 0) {
        dev_err(dev, "%s: line_length=%d exposure_factor=%d\n",
                __func__,
                mode->image_properties.line_length,
                mode->control_properties.exposure_factor);
        return -EINVAL;
    }

    /*
     * coarse_time (lines) = pixel_clock * exposure_us / line_length / 1000000
     * val is in Q format scaled by exposure_factor (1000000)
     * Multiply first to avoid integer precision loss.
     */
    coarse_time = (u32)(mode->signal_properties.pixel_clock.val *
                        val / mode->image_properties.line_length /
                        mode->control_properties.exposure_factor);

    /*
     * Maximum exposure = frame_length - OV9281_EXPOSURE_OFFSET
     * Datasheet states sensor needs 25 lines margin before frame end.
     */
    if (priv->frame_length == 0)
        priv->frame_length = OV9281_MIN_FRAME_LENGTH;

    max_coarse_time = priv->frame_length - OV9281_EXPOSURE_OFFSET;

    coarse_time = clamp_t(u32, coarse_time, 1, max_coarse_time);

    dev_dbg(dev, "%s: val=%lld coarse_time=%d frame_length=%d\n",
            __func__, val, coarse_time, priv->frame_length);

    ov9281_get_coarse_time_regs(reg_list, coarse_time);

    for (i = 0; i < OV9281_EXPOSURE_REG_COUNT; i++) {
        err = ov9281_write_reg(s_data, reg_list[i].addr, reg_list[i].val);
        if (err) {
            dev_dbg(dev, "%s: exposure control error\n", __func__);
            return err;
        }
    }

    return 0;
}

static int ov9281_fill_string_ctrl(struct tegracam_device *tc_dev,
				struct v4l2_ctrl *ctrl)
{
	struct ov9281 *priv = tc_dev->priv;
    int i, ret;

    switch (ctrl->id) {
    case TEGRA_CAMERA_CID_FUSE_ID:
        for (i = 0; i < OV9281_FUSE_ID_SIZE; i++) {
            ret = sprintf(&ctrl->p_new.p_char[i * 2], "%02x",
                          priv->fuse_id[i]);
            if (ret < 0)
                return -EINVAL;
        }
        break;
    default:
        return -EINVAL;
    }

    ctrl->p_cur.p_char = ctrl->p_new.p_char;
    return 0;
}

static struct tegracam_ctrl_ops ov9281_ctrl_ops = {
    .numctrls       = ARRAY_SIZE(ctrl_cid_list),
    .ctrl_cid_list  = ctrl_cid_list,
	/* string_ctrl_size slots: [0]=EEPROM, [1]=FUSE_ID, [2]=OTP */
    .string_ctrl_size = {0, OV9281_FUSE_ID_STR_SIZE, 0},
    .set_gain       = ov9281_set_gain,
    .set_exposure   = ov9281_set_exposure,
    .set_frame_rate = ov9281_set_frame_rate,
    .set_group_hold = ov9281_set_group_hold,
    .fill_string_ctrl = ov9281_fill_string_ctrl,
};

static int ov9281_power_on(struct camera_common_data *s_data)
{
	int err = 0;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	struct device *dev = s_data->dev;

	dev_dbg(dev, "%s: power on\n", __func__);
	if (pdata && pdata->power_on) {
		err = pdata->power_on(pw);
		if (!err)
			goto power_on_done;
		else
			dev_err(dev, "%s failed.\n", __func__);
		return err;
	}

	/* MCLK must be running before releasing XSHUTDOWN */
    /* This is handled by camera_common_mclk_enable() called before power_on */

    /* Release XSHUTDOWN — exit hardware standby */
    if (pw->reset_gpio)
        gpio_set_value(pw->reset_gpio, 1);

    /*
     * Datasheet section 2.4: after XSHUTDOWN goes high the sensor
     * needs 8192 XVCLK cycles before first SCCB transaction.
     * At 24MHz: 8192 / 24000000 = ~341us, round up to 500us.
     */
    usleep_range(500, 600);

power_on_done:
	pw->state = SWITCH_ON;

	return 0;

}

static int ov9281_power_off(struct camera_common_data *s_data)
{
	int err = 0;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	struct device *dev = s_data->dev;

	dev_dbg(dev, "%s: power off\n", __func__);

	if (pdata && pdata->power_off) {
		err = pdata->power_off(pw);
		if (!err)
			goto power_off_done;
		else
			dev_err(dev, "%s failed.\n", __func__);
		return err;
	}
	/* Assert XSHUTDOWN — enter hardware standby */
    usleep_range(1, 2);
    if (pw->reset_gpio)
        gpio_set_value(pw->reset_gpio, 0);

power_off_done:
	pw->state = SWITCH_OFF;

	return 0;
}

static int ov9281_power_get(struct tegracam_device *tc_dev)
{
	struct device *dev = tc_dev->dev;
	struct camera_common_data *s_data = tc_dev->s_data;
	struct camera_common_power_rail *pw = s_data->power;
	struct camera_common_pdata *pdata = s_data->pdata;
	const char *mclk_name;
	struct clk *parent;
	int ret = 0;

	mclk_name = pdata->mclk_name ?
		    pdata->mclk_name : "extperiph1"; // CAM0 default clock
	pw->mclk = devm_clk_get(dev, mclk_name);
	if (IS_ERR(pw->mclk)) {
		dev_err(dev, "unable to get clock %s\n", mclk_name);
		return PTR_ERR(pw->mclk);
	}
	dev_info(dev, "Got clock %s successfully\n", mclk_name);

	parent = devm_clk_get(dev, "pllp_grtba");
	if (IS_ERR(parent))
		dev_err(dev, "devm_clk_get failed for pllp_grtba");
	else {
		if (clk_set_parent(pw->mclk, parent) < 0)
			dev_dbg(dev, "%s failed to set parent clock\n", __func__);
	}

    /* XSHUTDOWN GPIO from device tree reset-gpios property */
	pw->reset_gpio = pdata->reset_gpio;

	if (gpio_is_valid(pw->reset_gpio)) {
		ret = gpio_request(pw->reset_gpio, "cam_reset_gpio");
		if (ret < 0)
			dev_dbg(dev, "%s: can't request reset_gpio %d\n",
					__func__, ret);
		else
			gpio_direction_output(pw->reset_gpio, 1);
	}

	pw->state = SWITCH_OFF;
	return ret;
}

static int ov9281_power_put(struct tegracam_device *tc_dev)
{
	struct camera_common_data *s_data = tc_dev->s_data;
	struct camera_common_power_rail *pw = s_data->power;

	if (gpio_is_valid(pw->reset_gpio))
    	gpio_free(pw->reset_gpio);

	if (unlikely(!pw))
		return -EFAULT;

	return 0;
}

static struct camera_common_pdata *ov9281_parse_dt(struct tegracam_device *tc_dev)
{
    struct device *dev = tc_dev->dev;
    struct device_node *np = dev->of_node;
    struct camera_common_pdata *board_priv_pdata;
    const struct of_device_id *match;
    struct camera_common_pdata *ret = NULL;
    int gpio;

    if (!np)
        return NULL;

    match = of_match_device(ov9281_of_match, dev);
    if (!match) {
        dev_err(dev, "Failed to find matching dt id\n");
        return NULL;
    }

    board_priv_pdata = devm_kzalloc(dev,
                        sizeof(*board_priv_pdata), GFP_KERNEL);
    if (!board_priv_pdata)
        return NULL;

    /* Read mclk name — defaults to "extperiph2" for CAM1 if not specified */
    if (of_property_read_string(np, "mclk",
                                &board_priv_pdata->mclk_name))
        dev_dbg(dev, "mclk not in DT, using default\n");

    /* Read XSHUTDOWN GPIO — required, sensor cannot respond without it */
    gpio = of_get_named_gpio(np, "reset-gpios", 0);
    if (gpio < 0) {
        if (gpio == -EPROBE_DEFER)
            ret = ERR_PTR(-EPROBE_DEFER);
        dev_err(dev, "reset-gpios not found: %d\n", gpio);
        goto error;
    }
    board_priv_pdata->reset_gpio = (unsigned int)gpio;

    /* Read optional flip/mirror properties */
    board_priv_pdata->v_flip = of_property_read_bool(np, "vertical-flip");
    board_priv_pdata->h_mirror = of_property_read_bool(np,
                                                    "horizontal-mirror");

    return board_priv_pdata;

error:
    devm_kfree(dev, board_priv_pdata);
    return ret;
}

static int ov9281_set_mode(struct tegracam_device *tc_dev)
{
    struct ov9281 *priv = (struct ov9281 *)tegracam_get_privdata(tc_dev);
    struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    int err = 0;

    if (s_data->mode_prop_idx < 0)
        return -EINVAL;

    dev_dbg(dev, "%s: mode %d\n", __func__, s_data->mode_prop_idx);

    /* Write common registers first */
    err = ov9281_write_table(priv, ov9281_common_regs);
    if (err)
        return err;

    /* Then write mode specific registers */
    return ov9281_write_table(priv, mode_table[s_data->mode_prop_idx]);
}

static int ov9281_start_streaming(struct tegracam_device *tc_dev)
{
	struct ov9281 *priv = (struct ov9281 *)tegracam_get_privdata(tc_dev);
    struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = tc_dev->dev;
    int err = 0;
    u8 val;

    dev_dbg(dev, "%s:\n", __func__);

    /*
     * Apply flip/mirror settings before streaming starts.
     * Read-modify-write to preserve other bits in the register.
     */
    err = ov9281_read_reg(s_data, OV9281_TIMING_FORMAT1_ADDR, &val);
    if (err)
        goto fail;
    if (priv->v_flip)
        val |= OV9281_FLIP_BIT;
    else
        val &= ~OV9281_FLIP_BIT;
    err = ov9281_write_reg(s_data, OV9281_TIMING_FORMAT1_ADDR, val);
    if (err)
        goto fail;

    err = ov9281_read_reg(s_data, OV9281_TIMING_FORMAT2_ADDR, &val);
    if (err)
        goto fail;
    if (priv->h_mirror)
        val |= OV9281_FLIP_BIT;
    else
        val &= ~OV9281_FLIP_BIT;
    err = ov9281_write_reg(s_data, OV9281_TIMING_FORMAT2_ADDR, val);
    if (err)
        goto fail;

    /* Optionally enable test pattern for bring-up validation */
    if (test_mode) {
        err = ov9281_write_table(priv,
                mode_table[OV9281_MODE_TEST_PATTERN]);
        if (err)
            goto fail;
    }

    /* Start streaming */
    err = ov9281_write_table(priv, mode_table[OV9281_MODE_START_STREAM]);
    if (err)
        goto fail;

    return 0;

fail:
    dev_err(dev, "%s: error starting stream\n", __func__);
    return err;
}

static int ov9281_stop_streaming(struct tegracam_device *tc_dev)
{
	struct ov9281 *priv = (struct ov9281 *)tegracam_get_privdata(tc_dev);
    struct camera_common_data *s_data = tc_dev->s_data;
    struct device *dev = s_data->dev;
    int err = 0;

    dev_dbg(dev, "%s:\n", __func__);

    err = ov9281_write_table(priv, mode_table[OV9281_MODE_STOP_STREAM]);
    if (err)
        goto fail;

    /*
     * SW reset to cleanly stop the sensor.
     * Note: sensor will not ACK this write — do not check return value.
     * Wait one frame period for sensor to enter standby in V-blank.
     * frame_time = frame_length * line_length / pixel_clock
     *            = frame_length * 728 / 150000000
     * Use frame_length * 5us as a safe approximation (1 line ~ 4.85us).
     */
    ov9281_write_reg(s_data, OV9281_SW_RESET_ADDR, 0x01);
    usleep_range(priv->frame_length * 5,
                 priv->frame_length * 5 + 1000);

    return 0;

fail:
    dev_err(dev, "%s: error stopping stream\n", __func__);
    return err;
}

static struct camera_common_sensor_ops ov9281_common_ops = {
    .numfrmfmts      = ARRAY_SIZE(ov9281_frmfmt),
    .frmfmt_table    = ov9281_frmfmt,
    .power_on        = ov9281_power_on,
    .power_off       = ov9281_power_off,
    .write_reg       = ov9281_write_reg,
    .read_reg        = ov9281_read_reg,
    .parse_dt        = ov9281_parse_dt,
    .power_get       = ov9281_power_get,
    .power_put       = ov9281_power_put,
    .set_mode        = ov9281_set_mode,
    .start_streaming = ov9281_start_streaming,
    .stop_streaming  = ov9281_stop_streaming,
};

static int ov9281_fuse_id_setup(struct ov9281 *priv)
{
    struct camera_common_data *s_data = priv->s_data;
    struct device *dev = s_data->dev;
    u16 chip_id;
    int err = 0;

    /*
     * Read chip ID registers.
     * Serves dual purpose:
     *   1. Verifies I2C communication is working and correct
     *      sensor is connected (chip_id must equal OV9281_CHIP_ID)
     *   2. Stores bytes as fuse ID — unique per chip identifier
     *
     * Expected: 0x300A = 0x92, 0x300B = 0x81 -> chip_id = 0x9281
     *
     * TODO: implement full OTP reading if per-unit calibration
     * data is needed in the future.
     */
    err = ov9281_read_reg(s_data, OV9281_CHIP_ID_HIGH_ADDR,
                          &priv->fuse_id[0]);
    if (err) {
        dev_err(dev, "Failed to read chip ID high byte\n");
        return err;
    }

    err = ov9281_read_reg(s_data, OV9281_CHIP_ID_LOW_ADDR,
                          &priv->fuse_id[1]);
    if (err) {
        dev_err(dev, "Failed to read chip ID low byte\n");
        return err;
    }

    chip_id = ((u16)priv->fuse_id[0] << 8) | priv->fuse_id[1];
    if (chip_id != OV9281_CHIP_ID) {
        dev_err(dev, "Chip ID mismatch: expected 0x%04x got 0x%04x\n",
                OV9281_CHIP_ID, chip_id);
        return -ENODEV;
    }

    dev_info(dev, "OV9281 detected - chip ID 0x%04x confirmed\n",
             chip_id);
    return 0;
}

static int ov9281_board_setup(struct ov9281 *priv)
{
    struct camera_common_data *s_data = priv->s_data;
    struct camera_common_pdata *pdata = s_data->pdata;
    struct device *dev = s_data->dev;
    int err = 0;

    dev_dbg(dev, "%s++\n", __func__);

    priv->v_flip   = pdata->v_flip;
    priv->h_mirror = pdata->h_mirror;

    err = camera_common_mclk_enable(s_data);
    if (err) {
        dev_err(dev, "Error %d turning on mclk\n", err);
        return err;
    }
	dev_info(dev, "MCLK enabled successfully\n");

    err = ov9281_power_on(s_data);
    if (err) {
        dev_err(dev, "Error %d during power on\n", err);
        goto disable_mclk;
    }

    err = ov9281_fuse_id_setup(priv);
    if (err)
        goto power_off;

power_off:
    ov9281_power_off(s_data);
disable_mclk:
    camera_common_mclk_disable(s_data);
    return err;
}

static int ov9281_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	dev_dbg(&client->dev, "%s:\n", __func__);

	return 0;
}

static const struct v4l2_subdev_internal_ops ov9281_subdev_internal_ops = {
	.open = ov9281_open,
};

#if defined(NV_I2C_DRIVER_STRUCT_PROBE_WITHOUT_I2C_DEVICE_ID_ARG)
static int ov9281_probe(struct i2c_client *client)
#else
static int ov9281_probe(struct i2c_client *client,
                         const struct i2c_device_id *id)
#endif
{
    struct device *dev = &client->dev;
    struct tegracam_device *tc_dev;
    struct ov9281 *priv;
    int err = 0;

    dev_info(dev, "probing OV9281 sensor\n");

    if (!IS_ENABLED(CONFIG_OF) || !client->dev.of_node)
        return -EINVAL;

    /* Allocate private data */
    priv = devm_kzalloc(dev, sizeof(struct ov9281), GFP_KERNEL);
    if (!priv)
        return -ENOMEM;

    /* Allocate tegracam device */
    tc_dev = devm_kzalloc(dev, sizeof(struct tegracam_device),
                           GFP_KERNEL);
    if (!tc_dev)
        return -ENOMEM;

    /* Initialize tegracam device */
    priv->i2c_client = tc_dev->client = client;
    tc_dev->dev = dev;
    strncpy(tc_dev->name, "ov9281", sizeof(tc_dev->name));
    tc_dev->dev_regmap_config = &sensor_regmap_config;
    tc_dev->sensor_ops        = &ov9281_common_ops;
    tc_dev->v4l2sd_internal_ops = &ov9281_subdev_internal_ops;
    tc_dev->tcctrl_ops        = &ov9281_ctrl_ops;

    /* Register with tegracam framework */
    err = tegracam_device_register(tc_dev);
    if (err) {
        dev_err(dev, "tegra camera driver registration failed\n");
        return err;
    }

    /* Link private data */
    priv->tc_dev = tc_dev;
    priv->s_data  = tc_dev->s_data;
    priv->subdev  = &tc_dev->s_data->subdev;
    tegracam_set_privdata(tc_dev, (void *)priv);

    /* Run board setup — verifies chip ID and reads fuse ID */
    err = ov9281_board_setup(priv);
    if (err) {
        tegracam_device_unregister(tc_dev);
        dev_err(dev, "board setup failed\n");
        return err;
    }

    /* Register V4L2 subdevice */
    err = tegracam_v4l2subdev_register(tc_dev, true);
    if (err) {
        dev_err(dev, "tegra camera subdev registration failed\n");
        tegracam_device_unregister(tc_dev);
        return err;
    }

    dev_info(dev, "OV9281 sensor detected and registered\n");
    return 0;
}

#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT)
static int ov9281_remove(struct i2c_client *client)
#else
static void ov9281_remove(struct i2c_client *client)
#endif
{
    struct camera_common_data *s_data =
        to_camera_common_data(&client->dev);
    struct ov9281 *priv;

    if (!s_data)
#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT)
        return -EINVAL;
#else
        return;
#endif

    priv = (struct ov9281 *)s_data->priv;

    tegracam_v4l2subdev_unregister(priv->tc_dev);
    tegracam_device_unregister(priv->tc_dev);

#if defined(NV_I2C_DRIVER_STRUCT_REMOVE_RETURN_TYPE_INT)
    return 0;
#endif
}

static const struct i2c_device_id ov9281_id[] = {
	{ "ov9281", 0 },
	{ }
};

MODULE_DEVICE_TABLE(i2c, ov9281_id);

static struct i2c_driver ov9281_i2c_driver = {
	.driver = {
		.name = "ov9281",
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(ov9281_of_match),
	},
	.probe = ov9281_probe,
	.remove = ov9281_remove,
	.id_table = ov9281_id,
};

module_i2c_driver(ov9281_i2c_driver);

MODULE_DESCRIPTION("Media Controller driver for OV9281");
MODULE_AUTHOR("Jonathan Peclat");
MODULE_LICENSE("GPL v2");
