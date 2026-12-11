// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung EA8061S AMS498QV01 540x960 AMOLED panel driver.
 * Used in Samsung Galaxy J2 (SM-J200).
 *
 * Derived from downstream dsi_panel_EA8061S_AMS498QV01_QHD.dtsi and
 * Samsung MDSS smart-dimming driver.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * Brightness level definitions.
 *
 * The panel IC uses an AID (Analog In-pixel Dimming) scheme together with
 * ELVSS (External Supply Voltage) adjustment to achieve smooth dimming across
 * the full luminance range.  Backlight values exposed to userspace are in the
 * range [1, 365] where 365 corresponds to 360 nit and values above 365 select
 * HBM (500 nit).
 *
 * The candela map converts a raw backlight level into a canonical candela step;
 * the AID and ELVSS tables are then indexed by that step.
 */
#define EA8061S_BL_MIN		1
#define EA8061S_BL_MAX		365
#define EA8061S_BL_HBM		500	/* sentinel: HBM enabled above BL_MAX */
#define EA8061S_NUM_CANDELA	62	/* entries in candela_map */
#define EA8061S_NUM_AID		45	/* entries in aid_cmds */
#define EA8061S_NUM_ELVSS	29	/* entries in elvss_cmds */

/*
 * Candela map: { from, till, candela }.
 * "from" and "till" are inclusive raw bl_level ranges that map to the given
 * canonical candela value.  The index into this table is the candela step used
 * to look up AID and ELVSS entries.
 */
struct candela_entry {
	u16 cd;		/* canonical candela value (nit) — up to 360, needs u16 */
	u8  from;	/* first raw bl_level in this bucket  */
	u8  till;	/* last  raw bl_level in this bucket  */
};

static const struct candela_entry candela_map[EA8061S_NUM_CANDELA] = {
	{   5,   0,   0 }, {   6,   1,   4 }, {   7,   5,   8 }, {   8,   9,  12 },
	{   9,  13,  16 }, {  10,  17,  20 }, {  11,  21,  24 }, {  12,  25,  28 },
	{  13,  29,  32 }, {  14,  33,  36 }, {  15,  37,  40 }, {  16,  41,  42 },
	{  17,  43,  44 }, {  19,  45,  46 }, {  20,  47,  48 }, {  21,  49,  50 },
	{  22,  51,  52 }, {  24,  53,  54 }, {  25,  55,  56 }, {  27,  57,  58 },
	{  29,  59,  60 }, {  30,  61,  62 }, {  32,  63,  64 }, {  34,  65,  66 },
	{  37,  67,  68 }, {  39,  69,  70 }, {  41,  71,  72 }, {  44,  73,  74 },
	{  47,  75,  76 }, {  50,  77,  78 }, {  53,  79,  80 }, {  56,  81,  82 },
	{  60,  83,  84 }, {  64,  85,  86 }, {  68,  87,  88 }, {  72,  89,  90 },
	{  77,  91,  92 }, {  82,  93,  94 }, {  87,  95,  96 }, {  93,  97,  98 },
	{  98,  99, 100 }, { 105, 101, 102 }, { 111, 103, 104 }, { 119, 105, 106 },
	{ 126, 107, 108 }, { 134, 109, 111 }, { 143, 112, 114 }, { 152, 115, 117 },
	{ 162, 118, 120 }, { 172, 121, 124 }, { 183, 125, 128 }, { 195, 129, 139 },
	{ 207, 140, 150 }, { 220, 151, 161 }, { 234, 162, 172 }, { 249, 173, 183 },
	{ 265, 184, 194 }, { 282, 195, 206 }, { 300, 207, 218 }, { 316, 219, 229 },
	{ 333, 230, 241 }, { 360, 242, 255 },
};

/*
 * AID command table: each entry is the B2h payload (4 bytes) that sets the
 * AOR ratio for the corresponding candela step.  Index comes from aid_map.
 */
struct aid_entry {
	u8 b2[4];
};

/* aid_map[candela_idx] = index into aid_cmds[] */
static const u8 aid_map[EA8061S_NUM_CANDELA] = {
	 0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
	10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
	20, 21, 22, 23, 24, 25, 26, 27, 28, 29,
	30, 31, 32, 33, 34, 34, 34, 34, 34, 34,
	34, 34, 34, 34, 34, 35, 36, 37, 38, 39,
	40, 41, 42, 43, 44, 44, 44, 44, 44, 44,
	44, 44,
};

static const struct aid_entry aid_cmds[EA8061S_NUM_AID] = {
	{ { 0x00, 0x00, 0x03, 0xB3 } }, /* 0  5  nit  97.03% AOR */
	{ { 0x00, 0x00, 0x03, 0xAC } }, /* 1  6  nit  96.31% AOR */
	{ { 0x00, 0x00, 0x03, 0xA5 } }, /* 2  7  nit  95.59% AOR */
	{ { 0x00, 0x00, 0x03, 0x9F } }, /* 3  8  nit  94.98% AOR */
	{ { 0x00, 0x00, 0x03, 0x98 } }, /* 4  9  nit  94.26% AOR */
	{ { 0x00, 0x00, 0x03, 0x91 } }, /* 5  10 nit  93.55% AOR */
	{ { 0x00, 0x00, 0x03, 0x8B } }, /* 6  11 nit  92.93% AOR */
	{ { 0x00, 0x00, 0x03, 0x84 } }, /* 7  12 nit  92.21% AOR */
	{ { 0x00, 0x00, 0x03, 0x7F } }, /* 8  13 nit  91.70% AOR */
	{ { 0x00, 0x00, 0x03, 0x76 } }, /* 9  14 nit  90.78% AOR */
	{ { 0x00, 0x00, 0x03, 0x6F } }, /* 10 15 nit  90.06% AOR */
	{ { 0x00, 0x00, 0x03, 0x69 } }, /* 11 16 nit  89.45% AOR */
	{ { 0x00, 0x00, 0x03, 0x60 } }, /* 12 17 nit  88.52% AOR */
	{ { 0x00, 0x00, 0x03, 0x55 } }, /* 13 19 nit  87.40% AOR */
	{ { 0x00, 0x00, 0x03, 0x4E } }, /* 14 20 nit  86.68% AOR */
	{ { 0x00, 0x00, 0x03, 0x45 } }, /* 15 21 nit  85.76% AOR */
	{ { 0x00, 0x00, 0x03, 0x3C } }, /* 16 22 nit  84.84% AOR */
	{ { 0x00, 0x00, 0x03, 0x2D } }, /* 17 24 nit  83.30% AOR */
	{ { 0x00, 0x00, 0x03, 0x22 } }, /* 18 25 nit  82.17% AOR */
	{ { 0x00, 0x00, 0x03, 0x12 } }, /* 19 27 nit  80.53% AOR */
	{ { 0x00, 0x00, 0x03, 0x02 } }, /* 20 29 nit  78.89% AOR */
	{ { 0x00, 0x00, 0x02, 0xF8 } }, /* 21 30 nit  77.87% AOR */
	{ { 0x00, 0x00, 0x02, 0xE8 } }, /* 22 32 nit  76.23% AOR */
	{ { 0x00, 0x00, 0x02, 0xD8 } }, /* 23 34 nit  74.59% AOR */
	{ { 0x00, 0x00, 0x02, 0xC5 } }, /* 24 37 nit  72.64% AOR */
	{ { 0x00, 0x00, 0x02, 0xB5 } }, /* 25 39 nit  71.00% AOR */
	{ { 0x00, 0x00, 0x02, 0xA5 } }, /* 26 41 nit  69.36% AOR */
	{ { 0x00, 0x00, 0x02, 0x8D } }, /* 27 44 nit  66.91% AOR */
	{ { 0x00, 0x00, 0x02, 0x76 } }, /* 28 47 nit  64.55% AOR */
	{ { 0x00, 0x00, 0x02, 0x60 } }, /* 29 50 nit  62.30% AOR */
	{ { 0x00, 0x00, 0x02, 0x50 } }, /* 30 53 nit  60.66% AOR */
	{ { 0x00, 0x00, 0x02, 0x30 } }, /* 31 56 nit  57.38% AOR */
	{ { 0x00, 0x00, 0x02, 0x12 } }, /* 32 60 nit  54.30% AOR */
	{ { 0x00, 0x00, 0x01, 0xF4 } }, /* 33 64 nit  51.23% AOR */
	{ { 0x00, 0x00, 0x01, 0xD2 } }, /* 34 68-134 nit 47.75% AOR */
	{ { 0x00, 0x00, 0x01, 0xC3 } }, /* 35 143 nit  46.21% AOR */
	{ { 0x00, 0x00, 0x01, 0x9C } }, /* 36 152 nit  42.21% AOR */
	{ { 0x00, 0x00, 0x01, 0x74 } }, /* 37 162 nit  38.11% AOR */
	{ { 0x00, 0x00, 0x01, 0x4F } }, /* 38 172 nit  34.32% AOR */
	{ { 0x00, 0x00, 0x01, 0x22 } }, /* 39 183 nit  29.71% AOR */
	{ { 0x00, 0x00, 0x00, 0xF0 } }, /* 40 195 nit  24.59% AOR */
	{ { 0x00, 0x00, 0x00, 0xBF } }, /* 41 207 nit  19.57% AOR */
	{ { 0x00, 0x00, 0x00, 0x88 } }, /* 42 220 nit  13.93% AOR */
	{ { 0x00, 0x00, 0x00, 0x52 } }, /* 43 234 nit   8.40% AOR */
	{ { 0x00, 0x00, 0x00, 0x0A } }, /* 44 249-360 nit 1.02% AOR */
};

/*
 * ELVSS (B6h) command table.
 * Byte 0 of payload is always 0xCC (MPS on).
 * Byte 1 controls the external supply voltage offset.
 */
struct elvss_entry {
	u8 b6[2];
};

/* elvss_map[candela_idx] = index into elvss_cmds[] */
static const u8 elvss_map[EA8061S_NUM_CANDELA] = {
	 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
	 0,  0,  0,  0,  0,  1,  2,  3,  4,  5,
	 6,  7,  7,  7,  7,  7,  7,  7,  7,  7,
	 7,  7,  7,  7,  7,  7,  7,  8,  8,  8,
	 8,  8,  9, 10, 11, 12, 13, 14, 15, 16,
	17, 18, 19, 20, 21, 22, 23, 24, 25, 26,
	27, 28,
};

static const struct elvss_entry elvss_cmds[EA8061S_NUM_ELVSS] = {
	{ { 0xCC, 0x87 } }, /*  0   5-20 nit */
	{ { 0xCC, 0x89 } }, /*  1   21 nit */
	{ { 0xCC, 0x8B } }, /*  2   22 nit */
	{ { 0xCC, 0x8D } }, /*  3   24 nit */
	{ { 0xCC, 0x8F } }, /*  4   25 nit */
	{ { 0xCC, 0x91 } }, /*  5   27 nit */
	{ { 0xCC, 0x93 } }, /*  6   29 nit */
	{ { 0xCC, 0x95 } }, /*  7   30-77 nit */
	{ { 0xCC, 0x94 } }, /*  8   82-105 nit */
	{ { 0xCC, 0x93 } }, /*  9   111 nit */
	{ { 0xCC, 0x93 } }, /* 10   119 nit */
	{ { 0xCC, 0x93 } }, /* 11   126 nit */
	{ { 0xCC, 0x92 } }, /* 12   134 nit */
	{ { 0xCC, 0x92 } }, /* 13   143 nit */
	{ { 0xCC, 0x92 } }, /* 14   152 nit */
	{ { 0xCC, 0x92 } }, /* 15   162 nit */
	{ { 0xCC, 0x91 } }, /* 16   172 nit */
	{ { 0xCC, 0x91 } }, /* 17   183 nit */
	{ { 0xCC, 0x91 } }, /* 18   195 nit */
	{ { 0xCC, 0x90 } }, /* 19   207 nit */
	{ { 0xCC, 0x90 } }, /* 20   220 nit */
	{ { 0xCC, 0x8F } }, /* 21   234 nit */
	{ { 0xCC, 0x8F } }, /* 22   249 nit */
	{ { 0xCC, 0x8D } }, /* 23   265 nit */
	{ { 0xCC, 0x8C } }, /* 24   282 nit */
	{ { 0xCC, 0x8B } }, /* 25   300 nit */
	{ { 0xCC, 0x8A } }, /* 26   316 nit */
	{ { 0xCC, 0x89 } }, /* 27   333 nit */
	{ { 0xCC, 0x87 } }, /* 28   360 nit */
};

/*
 * Fixed 360-nit 2.2-gamma register payload (CA command).
 * Smart dimming (reading MTP and interpolating) is not implemented;
 * the panel ships from factory pre-calibrated at this point.
 */
static const u8 gamma_360nit[] = {
	0xCA,
	0x01, 0x00, 0x01, 0x00, 0x01, 0x00,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
	0x00, 0x00, 0x00,
};

/* ------------------------------------------------------------------ */

struct ea8061s_ams498qv01 {
	struct drm_panel	 panel;
	struct mipi_dsi_device	*dsi;
	struct backlight_device	*backlight;

	struct gpio_desc	*enable_gpio;	/* LCD VDDR enable (active-high) */
	struct gpio_desc	*reset_gpio;	/* panel reset (active-low logic) */

	struct regulator	*vdd;		/* 3.0 V analog */
	struct regulator	*vddio;		/* 1.8 V I/O */

	bool			 prepared;
	bool			 enabled;

	/* Current brightness state */
	int			 brightness;	/* raw bl_level [1..365] */
	int			 candela_idx;	/* index into candela_map */
	bool			 hbm_enabled;
	bool			 acl_enabled;
};

static inline struct ea8061s_ams498qv01 *to_ea8061s(struct drm_panel *panel)
{
	return container_of(panel, struct ea8061s_ams498qv01, panel);
}

static void ea8061s_dcs_write_long_multi(struct mipi_dsi_multi_context *ctx,
					 const void *data, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.tx_buf = data,
		.tx_len = len,
	};
	ssize_t ret;

	if (ctx->accum_err)
		return;

	if (dsi->mode_flags & MIPI_DSI_MODE_LPM)
		msg.flags |= MIPI_DSI_MSG_USE_LPM;

	ret = dsi->host->ops->transfer(dsi->host, &msg);
	if (ret < 0) {
		ctx->accum_err = ret;
		dev_err(&dsi->dev, "sending long dcs data %*ph failed: %d\n",
			(int)len, data, ctx->accum_err);
	}
}

/* ------------------------------------------------------------------ */
/* Helpers                                                              */
/* ------------------------------------------------------------------ */

/**
 * ea8061s_candela_lookup - map a raw bl_level to a candela table index.
 * @bl: raw backlight value [0, 255] (kernel internal scale)
 *
 * Returns the index into candela_map[], or the last valid index when @bl
 * exceeds the maximum entry.
 */
static int ea8061s_candela_lookup(int bl)
{
	int i;

	for (i = 0; i < EA8061S_NUM_CANDELA; i++) {
		if (bl >= candela_map[i].from && bl <= candela_map[i].till)
			return i;
	}
	/* Above the last bucket → highest normal brightness step */
	return EA8061S_NUM_CANDELA - 1;
}

/**
 * ea8061s_write_brightness - push AID + ELVSS + gamma for @ctx->candela_idx.
 *
 * Must be called with the TEST KEY (F0) already unlocked.
 */
static int ea8061s_write_brightness(struct ea8061s_ams498qv01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ci = ctx->candela_idx;
	int ai = aid_map[ci];
	int ei = elvss_map[ci];
	/* Build on-stack buffers so mipi_dsi_dcs_write_buffer_multi gets a
	 * plain pointer; mipi_dsi_dcs_write_seq_multi requires compile-time
	 * constant initialisers for its internal static array and cannot
	 * accept runtime values from these table lookups.
	 */
	u8 aid_buf[5]  = { 0xB2,
			   aid_cmds[ai].b2[0], aid_cmds[ai].b2[1],
			   aid_cmds[ai].b2[2], aid_cmds[ai].b2[3] };
	u8 elvss_buf[3] = { 0xB6,
			    elvss_cmds[ei].b6[0], elvss_cmds[ei].b6[1] };

	/* AID (AOR ratio) */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, aid_buf, sizeof(aid_buf));

	/* ELVSS supply voltage */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, elvss_buf, sizeof(elvss_buf));

	/* Gamma register (fixed 360-nit curve; smart dimming not implemented) */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, gamma_360nit,
					sizeof(gamma_360nit));

	/* Latch all timing/gamma updates */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF7, 0x03);

	return dsi_ctx.accum_err;
}

/* ------------------------------------------------------------------ */
/* Panel reset / power sequences                                        */
/* ------------------------------------------------------------------ */

static void ea8061s_reset(struct ea8061s_ams498qv01 *ctx)
{
	/*
	 * Downstream "panelrst" sequence: physical reset line goes
	 * high → low → high with 20 ms hold at each step.
	 * The descriptor is GPIOD_OUT_LOW (active-low), so logical
	 * 0 = physical high and logical 1 = physical low.
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);	/* phys high */
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);	/* phys low  */
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);	/* phys high */
	msleep(20);
}

/* ------------------------------------------------------------------ */
/* Initialisation command sequence                                      */
/* ------------------------------------------------------------------ */

static int ea8061s_init(struct ea8061s_ams498qv01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long saved_flags = ctx->dsi->mode_flags;
	const u8 ba_cmd[] = { 0xBA, 0xC4 };
	const u8 upd_cmd[] = { 0xF7, 0x03 };

	/*
	 * Downstream sends the panel init sequence in HS mode with 2-byte
	 * 0xBA/0xF7 commands framed as DCS Long Writes (0x39) and the 0xCA
	 * gamma curve programmed before the first 0xF7 latch. Doing so avoids
	 * the green tint on cold init and allows full blank/unblank recovery.
	 */
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* Unlock level-1 test key */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0x5A, 0x5A);

	/* Source slew rate (DCS Long Write 0x39) */
	ea8061s_dcs_write_long_multi(&dsi_ctx, ba_cmd, sizeof(ba_cmd));

	/* 360-nit 2.2 default Gamma */
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, gamma_360nit,
					sizeof(gamma_360nit));

	/* AID: default to minimum AOR (1.02% → 360-nit setting) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB2, 0x00, 0x00, 0x00, 0x0A);

	/* ELVSS at 360-nit level */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB6, 0xCC, 0x87);

	/* Latch gamma + AID (DCS Long Write 0x39) */
	ea8061s_dcs_write_long_multi(&dsi_ctx, upd_cmd, sizeof(upd_cmd));

	/* A-swire (ELVSS swire pin control) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB8, 0x19, 0x00);

	/* Sleep Out – panel requires >= 20 ms before further commands */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	/* Lock level-1 test key; wait >= 120 ms for ELVSS to stabilise */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0xA5, 0xA5);
	mipi_dsi_msleep(&dsi_ctx, 120);

	ctx->dsi->mode_flags = saved_flags;

	return dsi_ctx.accum_err;
}

/* ------------------------------------------------------------------ */
/* drm_panel callbacks                                                  */
/* ------------------------------------------------------------------ */

static int ea8061s_prepare(struct drm_panel *panel)
{
	struct ea8061s_ams498qv01 *ctx = to_ea8061s(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	if (ctx->prepared)
		return 0;

	/* Power: bring up optional VDDIO first, then VDD */
	if (ctx->vddio) {
		ret = regulator_enable(ctx->vddio);
		if (ret) {
			dev_err(dev, "Failed to enable vddio: %d\n", ret);
			return ret;
		}
	}

	if (ctx->vdd) {
		ret = regulator_enable(ctx->vdd);
		if (ret) {
			dev_err(dev, "Failed to enable vdd: %d\n", ret);
			goto err_vdd;
		}
	}

	/* LCD enable GPIO (GPIO64 in downstream) */
	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	usleep_range(100, 200);

	ea8061s_reset(ctx);

	/*
	 * Downstream "panelrst" supply specifies 150 ms post-on settling
	 * time before the first DSI command.
	 */
	msleep(150);

	ret = ea8061s_init(ctx);
	if (ret) {
		dev_err(dev, "Panel init sequence failed: %d\n", ret);
		goto err_init;
	}

	ctx->prepared = true;
	return 0;

err_init:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	if (ctx->vdd)
		regulator_disable(ctx->vdd);
err_vdd:
	if (ctx->vddio)
		regulator_disable(ctx->vddio);
	return ret;
}

static int ea8061s_unprepare(struct drm_panel *panel)
{
	struct ea8061s_ams498qv01 *ctx = to_ea8061s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->prepared)
		return 0;

	/* Sleep In */
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	/* Assert reset, disable power */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);	/* phys low = reset asserted */
	gpiod_set_value_cansleep(ctx->enable_gpio, 0);

	if (ctx->vdd)
		regulator_disable(ctx->vdd);
	if (ctx->vddio)
		regulator_disable(ctx->vddio);

	ctx->prepared = false;
	ctx->enabled  = false;

	return dsi_ctx.accum_err;
}

static int ea8061s_enable(struct drm_panel *panel)
{
	struct ea8061s_ams498qv01 *ctx = to_ea8061s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long saved_flags = ctx->dsi->mode_flags;

	if (ctx->enabled)
		return 0;

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	ctx->dsi->mode_flags = saved_flags;
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ctx->enabled = true;

	/* Sync panel brightness with the current backlight state */
	if (ctx->backlight) {
		ctx->backlight->props.state &= ~BL_CORE_FBBLANK;
		backlight_update_status(ctx->backlight);
	}

	return 0;
}

static int ea8061s_disable(struct drm_panel *panel)
{
	struct ea8061s_ams498qv01 *ctx = to_ea8061s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->enabled)
		return 0;

	if (ctx->backlight) {
		ctx->backlight->props.state |= BL_CORE_FBBLANK;
		backlight_update_status(ctx->backlight);
	}

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);

	ctx->enabled = false;
	return dsi_ctx.accum_err;
}

static const struct drm_display_mode ea8061s_mode = {
	/*
	 * clock = htotal * vtotal * fps
	 *       = (540 + 126 + 1 + 43) * (960 + 4 + 1 + 11) * 60
	 *       = 710 * 976 * 60 = 41 577 600 Hz → 41578 kHz
	 */
	.clock		= 41578,
	.hdisplay	= 540,
	.hsync_start	= 540 + 126,		/* + HFP */
	.hsync_end	= 540 + 126 + 1,	/* + HSW */
	.htotal		= 540 + 126 + 1 + 43,	/* + HBP */
	.vdisplay	= 960,
	.vsync_start	= 960 + 4,		/* + VFP */
	.vsync_end	= 960 + 4 + 1,		/* + VSW */
	.vtotal		= 960 + 4 + 1 + 11,	/* + VBP */
	.width_mm	= 62,
	.height_mm	= 110,
	.type		= DRM_MODE_TYPE_DRIVER,
};

static int ea8061s_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ea8061s_mode);
}

static const struct drm_panel_funcs ea8061s_panel_funcs = {
	.prepare   = ea8061s_prepare,
	.enable    = ea8061s_enable,
	.disable   = ea8061s_disable,
	.unprepare = ea8061s_unprepare,
	.get_modes = ea8061s_get_modes,
};

/* ------------------------------------------------------------------ */
/* Backlight                                                            */
/* ------------------------------------------------------------------ */

/**
 * ea8061s_set_brightness - update AID/ELVSS/gamma for a new brightness level.
 * @bd: backlight device; brightness is in [0, EA8061S_BL_MAX].
 *
 * Brightness 0 is treated as "dim but not off" at the minimum candela step.
 * HBM is activated when brightness > EA8061S_BL_MAX (not currently exposed
 * through the standard backlight interface, but wired up for future use via
 * the panel's connector properties or a sysfs knob).
 */
static int __maybe_unused ea8061s_set_brightness(struct backlight_device *bd)
{
	struct ea8061s_ams498qv01 *ctx = bl_get_data(bd);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int brightness = backlight_get_brightness(bd);
	int ret;

	if (!ctx->prepared || !ctx->enabled)
		return 0;

	/* Clamp to the raw bl_level range used by the candela table (0-255) */
	brightness = min(brightness, 255);

	if (ctx->hbm_enabled) {
		/*
		 * HBM: disable AID (minimum AOR), set ELVSS to 360-nit level,
		 * use ACL 8% duty (0x0A) with 32-frame average and 60% start.
		 */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0x5A, 0x5A);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB2,
					     0x00, 0x00, 0x00, 0x0A);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB6, 0xCC, 0x87);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB5,
					     0x0A, 0x9A, 0x0A, 0x0A, 0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0xC0); /* HBM on */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF7, 0x03);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0xA5, 0xA5);
		return dsi_ctx.accum_err;
	}

	/* Normal brightness path */
	ctx->candela_idx = ea8061s_candela_lookup(brightness);
	ctx->brightness  = brightness;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0x5A, 0x5A);

	/* HBM off if it was previously on */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x00);

	/* ACL */
	if (ctx->acl_enabled) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB5,
					     0x0A, 0x7F, 0x0A, 0x12, 0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x02); /* ACL 15% */
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xB5,
					     0x08, 0x7F, 0x0A, 0x00, 0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00); /* ACL off */
	}

	ret = dsi_ctx.accum_err;
	if (ret)
		return ret;

	ret = ea8061s_write_brightness(ctx);
	if (ret)
		return ret;

	/* Re-lock test key */
	dsi_ctx.accum_err = 0;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xF0, 0xA5, 0xA5);
	return dsi_ctx.accum_err;
}

static const struct backlight_ops __maybe_unused ea8061s_bl_ops = {
	.update_status = ea8061s_set_brightness,
};

static struct backlight_device *
ea8061s_create_backlight(struct ea8061s_ams498qv01 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	const struct backlight_properties props = {
		.type		= BACKLIGHT_RAW,
		.brightness	= EA8061S_BL_MAX,
		.max_brightness	= EA8061S_BL_MAX,
	};

	/*
	 * devm_backlight_device_register lives in the BACKLIGHT_CLASS_DEVICE
	 * subsystem.  The Kconfig entry for this driver selects that symbol,
	 * so it is always present when this driver is enabled.  The
	 * IS_REACHABLE guard below is a belt-and-suspenders defence: if for
	 * any reason the backlight class is absent at link time we return NULL
	 * and the panel still works (at a fixed brightness).
	 */
	if (!IS_REACHABLE(CONFIG_BACKLIGHT_CLASS_DEVICE))
		return NULL;

	return devm_backlight_device_register(dev, dev_name(dev), dev,
					      ctx, &ea8061s_bl_ops, &props);
}

/* ------------------------------------------------------------------ */
/* Probe / remove                                                       */
/* ------------------------------------------------------------------ */

static int ea8061s_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ea8061s_ams498qv01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ea8061s_ams498qv01, panel,
				   &ea8061s_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	/* Regulators are optional: some boards use always-on fixed rails. */
	ctx->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(ctx->vdd)) {
		if (PTR_ERR(ctx->vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->vdd),
					     "Failed to get vdd regulator\n");
		ctx->vdd = NULL;
	}

	ctx->vddio = devm_regulator_get_optional(dev, "vddio");
	if (IS_ERR(ctx->vddio)) {
		if (PTR_ERR(ctx->vddio) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->vddio),
					     "Failed to get vddio regulator\n");
		ctx->vddio = NULL;
	}

	/*
	 * Enable GPIO (LCD VDDR / GPIO64 in downstream).
	 * The bootloader may have already asserted this; we initialise
	 * it high so we don't glitch the supply on probe.
	 */
	ctx->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "Failed to get LCD enable GPIO\n");

	/*
	 * Reset GPIO: declared active-low so GPIOD_OUT_LOW holds the
	 * panel *out* of reset (physical line high) at probe time.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get panel reset GPIO\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	/* DSI host parameters from downstream DTS */
	dsi->lanes      = 2;
	dsi->format     = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO       |
			  MIPI_DSI_MODE_VIDEO_BURST  |
			  MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_MODE_LPM;

	/* Default state */
	ctx->brightness  = EA8061S_BL_MAX;
	ctx->candela_idx = EA8061S_NUM_CANDELA - 1;
	ctx->acl_enabled = false;
	ctx->hbm_enabled = false;

	ctx->backlight = ea8061s_create_backlight(ctx);
	if (IS_ERR(ctx->backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight),
				     "Failed to register backlight\n");

	/*
	 * prepare_prev_first: the DSI host must be powered and clocked
	 * before we can send the init sequence.
	 */
	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = ctx->backlight;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret,
				     "Failed to attach to DSI host\n");
	}

	return 0;
}

static void ea8061s_remove(struct mipi_dsi_device *dsi)
{
	struct ea8061s_ams498qv01 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ea8061s_of_match[] = {
	{ .compatible = "samsung,ea8061s-ams498qv01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ea8061s_of_match);

static struct mipi_dsi_driver ea8061s_driver = {
	.probe  = ea8061s_probe,
	.remove = ea8061s_remove,
	.driver = {
		.name		= "panel-samsung-ea8061s-ams498qv01",
		.of_match_table	= ea8061s_of_match,
	},
};
module_mipi_dsi_driver(ea8061s_driver);

MODULE_AUTHOR("Your Name <you@example.com>");
MODULE_DESCRIPTION("Samsung EA8061S AMS498QV01 540x960 AMOLED panel driver");
MODULE_LICENSE("GPL");