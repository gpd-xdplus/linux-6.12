// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for Himax HX8392a-based DSI panels
 *
 * Init sequence extracted from the GPD XD+ BSP LCM dtsi
 * (hx8392a_dsi_cmd.dtsi), converted to standard DRM DSI calls.
 *
 * Panel: 720x1280, 4-lane DSI, command mode, 24-bit RGB
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct hx8392a_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator *supply;
	bool prepared;
};

static inline struct hx8392a_panel *to_hx8392a(struct drm_panel *panel)
{
	return container_of(panel, struct hx8392a_panel, panel);
}

static int hx8392a_init(struct hx8392a_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;

	/* Sleep out */
	mipi_dsi_dcs_write_seq(dsi, 0x11);
	msleep(120);

	/* HX8392a init sequence from BSP */
	mipi_dsi_dcs_write_seq(dsi, 0xB9, 0xFF, 0x83, 0x92);
	msleep(10);

	mipi_dsi_dcs_write_seq(dsi, 0xB0, 0x01, 0x08);
	mipi_dsi_dcs_write_seq(dsi, 0xBA, 0x13, 0x83, 0x00, 0xD6,
			       0xC5, 0x10, 0x09, 0xFF, 0x0F, 0x27, 0x03,
			       0x21, 0x27, 0x25, 0x20, 0x00, 0x10);
	mipi_dsi_dcs_write_seq(dsi, 0xB1, 0x7C, 0x00, 0x43, 0xBB,
			       0x00, 0x1A, 0x1A, 0x2F, 0x36, 0x3F, 0x3F,
			       0x42, 0x7A);
	mipi_dsi_dcs_write_seq(dsi, 0xB2, 0x08, 0xC8, 0x06, 0x18,
			       0x04, 0x84, 0x00, 0xFF, 0x06, 0x06, 0x04,
			       0x20);
	mipi_dsi_dcs_write_seq(dsi, 0xB4, 0x00, 0x00, 0x05, 0x0A,
			       0x8F, 0x06, 0x0A, 0x95, 0x01, 0x07, 0x06,
			       0x0C, 0x02, 0x08, 0x08, 0x21, 0x04,
			       0x02, 0x08, 0x01, 0x04, 0x1A, 0x95);
	mipi_dsi_dcs_write_seq(dsi, 0x35, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xBF, 0x05, 0x60, 0x02, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xB6, 0x6A);
	mipi_dsi_dcs_write_seq(dsi, 0x36, 0x08);
	mipi_dsi_dcs_write_seq(dsi, 0xC0, 0x03, 0x94);
	mipi_dsi_dcs_write_seq(dsi, 0xC2, 0x08);
	mipi_dsi_dcs_write_seq(dsi, 0xC6, 0x35, 0x00, 0x20, 0x04);
	mipi_dsi_dcs_write_seq(dsi, 0xCC, 0x09);
	mipi_dsi_dcs_write_seq(dsi, 0xD4, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xD5, 0x00, 0x01, 0x04, 0x00,
			       0x01, 0x67, 0x89, 0xAB, 0x45,
			       0xCC, 0xCC, 0xCC, 0x00, 0x10,
			       0x54, 0xBA, 0x98, 0x76,
			       0xCC, 0xCC, 0xCC, 0x00, 0x00);
	mipi_dsi_dcs_write_seq(dsi, 0xD8, 0x00, 0x00, 0x05, 0x00,
			       0x9A, 0x00, 0x02, 0x95, 0x01, 0x07,
			       0x06, 0x00, 0x08, 0x08, 0x00, 0x1D,
			       0x08, 0x08, 0x08, 0x00, 0x00, 0x00, 0x77);
	mipi_dsi_dcs_write_seq(dsi, 0xE0, 0x00, 0x12, 0x19, 0x33,
			       0x36, 0x3F, 0x28, 0x47, 0x06, 0x0C,
			       0x0E, 0x12, 0x14, 0x12, 0x14, 0x12,
			       0x1A, 0x00, 0x12, 0x19, 0x33, 0x36,
			       0x3F, 0x28, 0x47, 0x06, 0x0C, 0x0E,
			       0x12, 0x14, 0x12, 0x14, 0x12, 0x1A);
	mipi_dsi_dcs_write_seq(dsi, 0xE1, 0x00, 0x12, 0x19, 0x33,
			       0x36, 0x3F, 0x28, 0x47, 0x06, 0x0C,
			       0x0E, 0x12, 0x14, 0x12, 0x14, 0x12,
			       0x1A, 0x00, 0x12, 0x19, 0x33, 0x36,
			       0x3F, 0x28, 0x47, 0x06, 0x0C, 0x0E,
			       0x12, 0x14, 0x12, 0x14, 0x12, 0x1A);
	mipi_dsi_dcs_write_seq(dsi, 0xE2, 0x00, 0x12, 0x19, 0x33,
			       0x36, 0x3F, 0x28, 0x47, 0x06, 0x0C,
			       0x0E, 0x12, 0x14, 0x12, 0x14, 0x12,
			       0x1A, 0x00, 0x12, 0x19, 0x33, 0x36,
			       0x3F, 0x28, 0x47, 0x06, 0x0C, 0x0E,
			       0x12, 0x14, 0x12, 0x14, 0x12, 0x1A);
	mipi_dsi_dcs_write_seq(dsi, 0x3A, 0x77);

	/* Display on */
	mipi_dsi_dcs_write_seq(dsi, 0x29);

	return 0;
}

static int hx8392a_prepare(struct drm_panel *panel)
{
	struct hx8392a_panel *ctx = to_hx8392a(panel);
	int ret;

	if (ctx->prepared)
		return 0;

	ret = regulator_enable(ctx->supply);
	if (ret)
		return ret;

	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value(ctx->reset_gpio, 1);
	msleep(20);

	ret = hx8392a_init(ctx);
	if (ret) {
		gpiod_set_value(ctx->reset_gpio, 0);
		regulator_disable(ctx->supply);
		return ret;
	}

	ctx->prepared = true;
	return 0;
}

static int hx8392a_unprepare(struct drm_panel *panel)
{
	struct hx8392a_panel *ctx = to_hx8392a(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;

	if (!ctx->prepared)
		return 0;

	mipi_dsi_dcs_write_seq(dsi, 0x10);
	msleep(120);

	gpiod_set_value(ctx->reset_gpio, 0);
	regulator_disable(ctx->supply);
	ctx->prepared = false;

	return 0;
}

static const struct drm_display_mode hx8392a_mode = {
	.clock = 74250,
	.hdisplay = 720,
	.hsync_start = 720 + 20,
	.hsync_end = 720 + 20 + 12,
	.htotal = 720 + 20 + 12 + 40,
	.vdisplay = 1280,
	.vsync_start = 1280 + 4,
	.vsync_end = 1280 + 4 + 8,
	.vtotal = 1280 + 4 + 8 + 16,
	.flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC,
};

static int hx8392a_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &hx8392a_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;

	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = 62;
	connector->display_info.height_mm = 110;
	connector->display_info.bpc = 8;

	return 1;
}

static const struct drm_panel_funcs hx8392a_panel_funcs = {
	.prepare = hx8392a_prepare,
	.unprepare = hx8392a_unprepare,
	.get_modes = hx8392a_get_modes,
};

static int hx8392a_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct hx8392a_panel *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->supply = devm_regulator_get(dev, "power");
	if (IS_ERR(ctx->supply))
		return dev_err_probe(dev, PTR_ERR(ctx->supply),
				     "Failed to get power supply\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset gpio\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_HSE |
			  MIPI_DSI_MODE_LPM;

	drm_panel_init(&ctx->panel, dev, &hx8392a_panel_funcs,
		       DRM_MODE_CONNECTOR_DSI);

	drm_panel_add(&ctx->panel);

	return mipi_dsi_attach(dsi);
}

static void hx8392a_remove(struct mipi_dsi_device *dsi)
{
	struct hx8392a_panel *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&ctx->panel);
	mipi_dsi_detach(dsi);
}

static const struct of_device_id hx8392a_of_match[] = {
	{ .compatible = "himax,hx8392a", },
	{ }
};
MODULE_DEVICE_TABLE(of, hx8392a_of_match);

static struct mipi_dsi_driver hx8392a_driver = {
	.probe = hx8392a_probe,
	.remove = hx8392a_remove,
	.driver = {
		.name = "panel-himax-hx8392a",
		.of_match_table = hx8392a_of_match,
	},
};
module_mipi_dsi_driver(hx8392a_driver);

MODULE_DESCRIPTION("Himax HX8392a DSI panel driver");
MODULE_LICENSE("GPL v2");