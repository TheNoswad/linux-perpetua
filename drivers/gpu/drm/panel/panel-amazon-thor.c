// SPDX-License-Identifier: GPL-2.0-only
/*
 * Panel of the Amazon Kindle Fire HDX 7 (2013, "thor"): a 1200x1920 LCD
 * behind a Novatek timing controller, MIPI DSI video mode.
 *
 * The sequences are those of the "novatek 1080p video mode dsi panel" node
 * in Amazon's kernel. The controller has no reset line; its enable line
 * powers it, and it then needs about 100 ms (reset, then loading its
 * settings from SPI flash) before it accepts commands.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct thor_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *enable_gpio;
};

static const struct regulator_bulk_data thor_panel_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vdd" },
};

static inline struct thor_panel *to_thor_panel(struct drm_panel *panel)
{
	return container_of(panel, struct thor_panel, panel);
}

static int thor_panel_on(struct thor_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_turn_on_peripheral_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 5);

	/*
	 * Register page 8: Amazon's comment says these settings are about
	 * a garbage screen. A generic write without parameters locks the
	 * page again.
	 */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0xa8);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x7a, 0x2b);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x7b, 0x63);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x7c, 0x0d);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x7e, 0x60);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x80, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x81, 0x00);
	mipi_dsi_generic_write_multi(&dsi_ctx, NULL, 0);
	mipi_dsi_usleep_range(&dsi_ctx, 1000, 2000);

	/* Register page 1. */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf3, 0xa1);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x53, 0x80);
	mipi_dsi_generic_write_multi(&dsi_ctx, NULL, 0);
	mipi_dsi_usleep_range(&dsi_ctx, 1000, 2000);

	return dsi_ctx.accum_err;
}

static int thor_panel_prepare(struct drm_panel *panel)
{
	struct thor_panel *ctx = to_thor_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(thor_panel_supplies),
				    ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	msleep(100);

	ret = thor_panel_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->enable_gpio, 0);
		regulator_bulk_disable(ARRAY_SIZE(thor_panel_supplies),
				       ctx->supplies);
		return ret;
	}

	return 0;
}

static int thor_panel_unprepare(struct drm_panel *panel)
{
	struct thor_panel *ctx = to_thor_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_shutdown_peripheral_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 5);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "Failed to shut the panel down: %d\n",
			dsi_ctx.accum_err);

	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(thor_panel_supplies), ctx->supplies);

	return 0;
}

static const struct drm_display_mode thor_panel_mode = {
	.clock = (1200 + 32 + 24 + 16) * (1920 + 10 + 2 + 25) * 60 / 1000,
	.hdisplay = 1200,
	.hsync_start = 1200 + 32,
	.hsync_end = 1200 + 32 + 24,
	.htotal = 1200 + 32 + 24 + 16,
	.vdisplay = 1920,
	.vsync_start = 1920 + 10,
	.vsync_end = 1920 + 10 + 2,
	.vtotal = 1920 + 10 + 2 + 25,
	.width_mm = 94,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int thor_panel_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &thor_panel_mode);
}

static const struct drm_panel_funcs thor_panel_funcs = {
	.prepare = thor_panel_prepare,
	.unprepare = thor_panel_unprepare,
	.get_modes = thor_panel_get_modes,
};

static int thor_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct thor_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct thor_panel, panel,
				   &thor_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(thor_panel_supplies),
					    thor_panel_supplies,
					    &ctx->supplies);
	if (ret < 0)
		return ret;

	/*
	 * Driving the line low here turns off a panel the bootloader left
	 * on, so that prepare starts it from a known state.
	 */
	ctx->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "Failed to get enable-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * The timing controller shows nothing with EoT packets or a clock
	 * lane held in HS; the bootloader and Amazon's kernel use neither.
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM |
			  MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void thor_panel_remove(struct mipi_dsi_device *dsi)
{
	struct thor_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id thor_panel_of_match[] = {
	{ .compatible = "amazon,thor-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, thor_panel_of_match);

static struct mipi_dsi_driver thor_panel_driver = {
	.probe = thor_panel_probe,
	.remove = thor_panel_remove,
	.driver = {
		.name = "panel-amazon-thor",
		.of_match_table = thor_panel_of_match,
	},
};
module_mipi_dsi_driver(thor_panel_driver);

MODULE_DESCRIPTION("DRM driver for the Amazon Kindle Fire HDX 7 (2013) panel");
MODULE_LICENSE("GPL");
