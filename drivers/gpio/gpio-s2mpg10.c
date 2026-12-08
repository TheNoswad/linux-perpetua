// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO driver for the Samsung S2MPG10 and S2MPG11 PMICs
 *
 * Each PMIC has six general purpose pins. Their control registers hold one
 * bit per pin: CTRL1 is the input level, CTRL2 the output level and CTRL3
 * the output enable. The pins are described by the PMIC's own node, which is
 * the GPIO controller.
 */

#include <linux/gpio/regmap.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpg10.h>
#include <linux/mfd/samsung/s2mpg11.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define S2MPG10_GPIO_NGPIO	6

static int s2mpg10_gpio_probe(struct platform_device *pdev)
{
	const struct platform_device_id *id = platform_get_device_id(pdev);
	struct sec_pmic_dev *pmic = dev_get_drvdata(pdev->dev.parent);
	struct gpio_regmap_config config = { };
	unsigned int base = id->driver_data;

	if (!pmic || !pmic->regmap_pmic)
		return dev_err_probe(&pdev->dev, -ENODEV, "no PMIC regmap\n");

	config.parent = &pdev->dev;
	config.fwnode = dev_fwnode(pdev->dev.parent);
	config.regmap = pmic->regmap_pmic;
	config.ngpio = S2MPG10_GPIO_NGPIO;
	config.reg_dat_base = GPIO_REGMAP_ADDR(base);
	config.reg_set_base = GPIO_REGMAP_ADDR(base + 1);
	config.reg_dir_out_base = GPIO_REGMAP_ADDR(base + 2);

	return PTR_ERR_OR_ZERO(devm_gpio_regmap_register(&pdev->dev, &config));
}

static const struct platform_device_id s2mpg10_gpio_id[] = {
	{ "s2mpg10-gpio", S2MPG10_PMIC_GPIO_CTRL1 },
	{ "s2mpg11-gpio", S2MPG11_PMIC_GPIO_CTRL1 },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpg10_gpio_id);

static struct platform_driver s2mpg10_gpio_driver = {
	.driver = {
		.name = "s2mpg10-gpio",
	},
	.probe = s2mpg10_gpio_probe,
	.id_table = s2mpg10_gpio_id,
};
module_platform_driver(s2mpg10_gpio_driver);

MODULE_DESCRIPTION("Samsung S2MPG10/S2MPG11 PMIC GPIO driver");
MODULE_LICENSE("GPL");
