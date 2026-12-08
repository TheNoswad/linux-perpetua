// SPDX-License-Identifier: GPL-2.0-only
/*
 * Camera MIPI D-PHY receiver driver for the Google gs101 SoC
 *
 * The CSIS receivers of gs101 sit behind a Samsung MIPI D/C-PHY block, the
 * same IP as the RK3588 DC-PHY (phy-rockchip-samsung-dcphy.c): one bias
 * block, and lane blocks of 0x100 bytes with the same registers. Here it has
 * eight receiver ports, each a clock lane followed by its data lanes.
 *
 * The bias values are the ones that driver names. The lane values are those
 * the stock camera HAL writes, which the M8 gs101 tree decoded; that tree was
 * read as documentation, no code is taken from it. The HS settle values are
 * the vendor's per-rate table, which is also the one posted for the RK3588
 * receiver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define GS101_DCPHY_PORTS		8
#define GS101_DCPHY_LANE_SIZE		0x100

/* PMU isolation register */
#define PMU_DCPHY_ISOLATION_OFF		BIT(0)

/* Bias block, shared by all ports */
#define BIAS_BASE			0x1000
#define BIAS_CON0			0x0000
#define   I_RES_100_2UA			FIELD_PREP(GENMASK(6, 4), 1)
#define   I_DEV_DIV_6			FIELD_PREP(GENMASK(1, 0), 0)
#define BIAS_CON1			0x0004
#define   I_VBG_SEL_820MV		FIELD_PREP(GENMASK(9, 8), 1)
#define   I_BGR_VREF_820MV		FIELD_PREP(GENMASK(5, 4), 1)
#define   I_LADDER_1_00V		FIELD_PREP(GENMASK(2, 0), 0)
#define BIAS_CON2			0x0008
#define   REG_325M_325MV		FIELD_PREP(GENMASK(14, 12), 3)
#define   REG_LP_400M_400MV		FIELD_PREP(GENMASK(10, 8), 2)
#define   REG_400M_400MV		FIELD_PREP(GENMASK(6, 4), 2)
#define   REG_645M_645MV		FIELD_PREP(GENMASK(2, 0), 3)
#define BIAS_CON3			0x000c
#define BIAS_CON4			0x0010
/* bit 9 is set by the stock HAL for D-PHY, undocumented */
#define   BIAS_CON4_DPHY		(BIT(9) | FIELD_PREP(GENMASK(6, 5), 0))

/* Lane registers, relative to the lane block */
#define GNR_CON0			0x0000
#define   PHY_READY			BIT(1)
#define   PHY_ENABLE			BIT(0)
#define GNR_CON1			0x0004
#define   T_PHY_READY(x)		FIELD_PREP(GENMASK(15, 0), x)
#define ANA_CON0			0x0008
#define ANA_CON1			0x000c
#define ANA_CON2			0x0010
#define   SKEW_DLYSEL(x)		FIELD_PREP(GENMASK(9, 8), x)
#define   TERM_SW(x)			FIELD_PREP(GENMASK(2, 0), x)
#define ANA_CON3			0x0014
#define ANA_CON4			0x0018
#define ANA_CON5			0x001c
#define ANA_CON6			0x0020
#define ANA_CON7			0x0024
#define   CLK_DBL_CTRL(x)		FIELD_PREP(GENMASK(7, 6), x)
#define TIME_CON0			0x0030
#define   T_CLK_SETTLE(x)		FIELD_PREP(GENMASK(7, 0), x)
#define   T_CLK_MISS(x)			FIELD_PREP(GENMASK(11, 8), x)
#define   T_HS_SETTLE_MASK		GENMASK(7, 0)
#define   SETTLE_CLK_SEL		BIT(8)
#define TIME_CON1			0x0034
#define   T_ERR_SOT_SYNC(x)		FIELD_PREP(GENMASK(7, 0), x)
#define SC_DATA_CON0			0x0040
#define SD_DESKEW_CON0			0x0040
#define   SKEW_CAL_EN			BIT(0)
#define SD_DESKEW_CON4			0x0050

/* Analog values the stock HAL writes, in fields not documented */
#define ANA_CON0_VAL			0x0009
#define ANA_CON1_VAL			0xea40
#define ANA_CON3_VAL			0x8600
#define ANA_CON4_VAL			0x4000
#define SD_DESKEW_CON4_VAL		0x081a

struct gs101_dcphy_port_desc {
	u32 offset;		/* clock lane */
	u8 max_lanes;
};

static const struct gs101_dcphy_port_desc gs101_dcphy_ports[GS101_DCPHY_PORTS] = {
	{ 0x1300, 4 }, { 0x1b00, 4 }, { 0x2300, 4 }, { 0x2600, 2 },
	{ 0x2b00, 4 }, { 0x2e00, 2 }, { 0x3300, 4 }, { 0x3600, 2 },
};

/* Upper bound in Mbps, and SETTLE_CLK_SEL | T_HS_SETTLE for the data lanes */
static const struct {
	u16 max_mbps;
	u16 settle;
} gs101_dcphy_settle_table[] = {
	{ 80, 0x105 }, { 100, 0x106 }, { 120, 0x107 }, { 140, 0x108 },
	{ 160, 0x109 }, { 180, 0x10a }, { 200, 0x10b }, { 220, 0x10c },
	{ 240, 0x10d }, { 270, 0x10e }, { 290, 0x10f }, { 310, 0x110 },
	{ 330, 0x111 }, { 350, 0x112 }, { 370, 0x113 }, { 390, 0x114 },
	{ 410, 0x115 }, { 430, 0x116 }, { 450, 0x117 }, { 470, 0x118 },
	{ 490, 0x119 }, { 510, 0x11a }, { 540, 0x11b }, { 560, 0x11c },
	{ 580, 0x11d }, { 600, 0x11e }, { 620, 0x11f }, { 640, 0x120 },
	{ 660, 0x121 }, { 680, 0x122 }, { 700, 0x123 }, { 720, 0x124 },
	{ 740, 0x125 }, { 760, 0x126 }, { 790, 0x127 }, { 810, 0x128 },
	{ 830, 0x129 }, { 850, 0x12a }, { 870, 0x12b }, { 890, 0x12c },
	{ 910, 0x12d }, { 930, 0x12e }, { 950, 0x12f }, { 970, 0x130 },
	{ 990, 0x131 }, { 1010, 0x132 }, { 1030, 0x133 }, { 1060, 0x134 },
	{ 1080, 0x135 }, { 1100, 0x136 }, { 1120, 0x137 }, { 1140, 0x138 },
	{ 1160, 0x139 }, { 1180, 0x13a }, { 1200, 0x13b }, { 1220, 0x13c },
	{ 1240, 0x13d }, { 1260, 0x13e }, { 1280, 0x13f }, { 1310, 0x140 },
	{ 1330, 0x141 }, { 1350, 0x142 }, { 1370, 0x143 }, { 1390, 0x144 },
	{ 1410, 0x145 }, { 1430, 0x146 }, { 1450, 0x147 }, { 1470, 0x148 },
	{ 1490, 0x149 }, { 1580, 0x007 }, { 1740, 0x008 }, { 1910, 0x009 },
	{ 2070, 0x00a }, { 2240, 0x00b }, { 2410, 0x00c }, { 2570, 0x00d },
	{ 2740, 0x00e }, { 2910, 0x00f }, { 3070, 0x010 }, { 3240, 0x011 },
	{ 3410, 0x012 }, { 3570, 0x013 }, { 3740, 0x014 }, { 3890, 0x015 },
	{ 4070, 0x016 }, { 4240, 0x017 }, { 4400, 0x018 }, { 4500, 0x019 },
};

struct gs101_dcphy;

struct gs101_dcphy_port {
	struct gs101_dcphy *dcphy;
	struct phy *phy;
	unsigned int index;
	unsigned int lanes;
	u32 mbps;
	bool powered;
};

struct gs101_dcphy {
	struct device *dev;
	void __iomem *base;
	struct regmap *pmu;
	u32 pmu_offset;
	struct regmap *sysreg;
	u32 reset_offset;
	struct mutex lock;	/* power state of the ports and shared blocks */
	unsigned int users;
	struct gs101_dcphy_port ports[GS101_DCPHY_PORTS];
};

static void __iomem *gs101_dcphy_lane(struct gs101_dcphy_port *port,
				      unsigned int lane)
{
	return port->dcphy->base + gs101_dcphy_ports[port->index].offset +
	       lane * GS101_DCPHY_LANE_SIZE;
}

/* Byte range of a port's lane blocks: its clock lane and data lanes. */
static bool gs101_dcphy_overlaps(struct gs101_dcphy_port *a, unsigned int a_lanes,
				 struct gs101_dcphy_port *b, unsigned int b_lanes)
{
	u32 a_start = gs101_dcphy_ports[a->index].offset;
	u32 b_start = gs101_dcphy_ports[b->index].offset;
	u32 a_end = a_start + (a_lanes + 1) * GS101_DCPHY_LANE_SIZE;
	u32 b_end = b_start + (b_lanes + 1) * GS101_DCPHY_LANE_SIZE;

	return a_start < b_end && b_start < a_end;
}

static int gs101_dcphy_settle(u32 mbps, u32 *settle)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gs101_dcphy_settle_table); i++) {
		if (mbps <= gs101_dcphy_settle_table[i].max_mbps) {
			*settle = gs101_dcphy_settle_table[i].settle;
			return 0;
		}
	}

	return -ERANGE;
}

static u32 gs101_dcphy_skew_dlysel(u32 mbps)
{
	if (mbps >= 1500 && mbps < 2000)
		return SKEW_DLYSEL(3);
	if (mbps >= 2000 && mbps < 3000)
		return SKEW_DLYSEL(2);
	return 0;
}

static void gs101_dcphy_bias_enable(struct gs101_dcphy *dcphy)
{
	void __iomem *bias = dcphy->base + BIAS_BASE;

	writel(I_RES_100_2UA | I_DEV_DIV_6, bias + BIAS_CON0);
	writel(I_VBG_SEL_820MV | I_BGR_VREF_820MV | I_LADDER_1_00V,
	       bias + BIAS_CON1);
	writel(REG_325M_325MV | REG_LP_400M_400MV | REG_400M_400MV |
	       REG_645M_645MV, bias + BIAS_CON2);
	writel(0, bias + BIAS_CON3);
	writel(BIAS_CON4_DPHY, bias + BIAS_CON4);
}

static void gs101_dcphy_lanes_disable(struct gs101_dcphy_port *port)
{
	unsigned int i;

	for (i = 0; i <= port->lanes; i++)
		writel(0, gs101_dcphy_lane(port, i) + GNR_CON0);
}

static void gs101_dcphy_lane_common(void __iomem *lane, u32 ana_con2)
{
	writel(T_PHY_READY(0x1450), lane + GNR_CON1);
	writel(ANA_CON0_VAL, lane + ANA_CON0);
	writel(ANA_CON1_VAL, lane + ANA_CON1);
	writel(ana_con2, lane + ANA_CON2);
	writel(ANA_CON3_VAL, lane + ANA_CON3);
	writel(ANA_CON4_VAL, lane + ANA_CON4);
	writel(0, lane + ANA_CON5);
}

static int gs101_dcphy_lanes_enable(struct gs101_dcphy_port *port, u32 settle)
{
	struct gs101_dcphy *dcphy = port->dcphy;
	void __iomem *lane = gs101_dcphy_lane(port, 0);
	unsigned int i;
	u32 val;
	int ret;

	/* Clock lane */
	gs101_dcphy_lane_common(lane, TERM_SW(2));
	writel(T_CLK_SETTLE(1) | T_CLK_MISS(3), lane + TIME_CON0);
	writel(1, lane + SC_DATA_CON0);
	writel(PHY_ENABLE, lane + GNR_CON0);

	/* Data lanes */
	for (i = 1; i <= port->lanes; i++) {
		lane = gs101_dcphy_lane(port, i);

		gs101_dcphy_lane_common(lane, TERM_SW(2) |
					gs101_dcphy_skew_dlysel(port->mbps));
		writel(0, lane + ANA_CON6);
		writel(CLK_DBL_CTRL(1), lane + ANA_CON7);
		val = readl(lane + TIME_CON0);
		val &= ~(SETTLE_CLK_SEL | T_HS_SETTLE_MASK);
		writel(val | settle, lane + TIME_CON0);
		writel(T_ERR_SOT_SYNC(3), lane + TIME_CON1);
		val = readl(lane + SD_DESKEW_CON0);
		writel(val | SKEW_CAL_EN, lane + SD_DESKEW_CON0);
		writel(SD_DESKEW_CON4_VAL, lane + SD_DESKEW_CON4);
		writel(PHY_ENABLE, lane + GNR_CON0);
	}

	for (i = 0; i <= port->lanes; i++) {
		ret = readl_poll_timeout(gs101_dcphy_lane(port, i) + GNR_CON0,
					 val, val & PHY_READY, 10, 2000);
		if (ret) {
			dev_err(dcphy->dev, "port %u: %s lane %u not ready\n",
				port->index, i ? "data" : "clock", i ? i - 1 : 0);
			gs101_dcphy_lanes_disable(port);
			return ret;
		}
	}

	return 0;
}

static int gs101_dcphy_isolate(struct gs101_dcphy *dcphy, bool isolate)
{
	return regmap_update_bits(dcphy->pmu, dcphy->pmu_offset,
				  PMU_DCPHY_ISOLATION_OFF,
				  isolate ? 0 : PMU_DCPHY_ISOLATION_OFF);
}

static int gs101_dcphy_reset(struct gs101_dcphy_port *port, bool assert)
{
	struct gs101_dcphy *dcphy = port->dcphy;

	return regmap_update_bits(dcphy->sysreg, dcphy->reset_offset,
				  BIT(port->index),
				  assert ? 0 : BIT(port->index));
}

static int gs101_dcphy_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct gs101_dcphy_port *port = phy_get_drvdata(phy);
	unsigned int lanes = opts->mipi_dphy.lanes;
	u32 mbps = div_u64(opts->mipi_dphy.hs_clk_rate, 1000000);
	u32 settle;
	int ret;

	if (!lanes || lanes > gs101_dcphy_ports[port->index].max_lanes)
		return -EINVAL;

	ret = gs101_dcphy_settle(mbps, &settle);
	if (ret)
		return ret;

	mutex_lock(&port->dcphy->lock);
	if (port->powered) {
		ret = -EBUSY;
	} else {
		port->lanes = lanes;
		port->mbps = mbps;
	}
	mutex_unlock(&port->dcphy->lock);

	return ret;
}

static int gs101_dcphy_power_on(struct phy *phy)
{
	struct gs101_dcphy_port *port = phy_get_drvdata(phy);
	struct gs101_dcphy *dcphy = port->dcphy;
	unsigned int i;
	u32 settle;
	int ret;

	if (!port->lanes)
		return -EINVAL;

	ret = gs101_dcphy_settle(port->mbps, &settle);
	if (ret)
		return ret;

	mutex_lock(&dcphy->lock);

	for (i = 0; i < GS101_DCPHY_PORTS; i++) {
		struct gs101_dcphy_port *other = &dcphy->ports[i];

		if (other != port && other->powered &&
		    gs101_dcphy_overlaps(port, port->lanes, other, other->lanes)) {
			dev_err(dcphy->dev, "port %u: lanes in use by port %u\n",
				port->index, i);
			ret = -EBUSY;
			goto out_unlock;
		}
	}

	if (!dcphy->users) {
		ret = gs101_dcphy_isolate(dcphy, false);
		if (ret)
			goto out_unlock;
	}

	ret = gs101_dcphy_reset(port, false);
	if (ret)
		goto err_isolate;

	gs101_dcphy_lanes_disable(port);
	if (!dcphy->users)
		gs101_dcphy_bias_enable(dcphy);

	ret = gs101_dcphy_lanes_enable(port, settle);
	if (ret)
		goto err_reset;

	port->powered = true;
	dcphy->users++;
	mutex_unlock(&dcphy->lock);

	return 0;

err_reset:
	gs101_dcphy_reset(port, true);
err_isolate:
	if (!dcphy->users)
		gs101_dcphy_isolate(dcphy, true);
out_unlock:
	mutex_unlock(&dcphy->lock);
	return ret;
}

static int gs101_dcphy_power_off(struct phy *phy)
{
	struct gs101_dcphy_port *port = phy_get_drvdata(phy);
	struct gs101_dcphy *dcphy = port->dcphy;

	mutex_lock(&dcphy->lock);
	if (port->powered) {
		gs101_dcphy_lanes_disable(port);
		gs101_dcphy_reset(port, true);
		port->powered = false;
		if (!--dcphy->users)
			gs101_dcphy_isolate(dcphy, true);
	}
	mutex_unlock(&dcphy->lock);

	return 0;
}

static const struct phy_ops gs101_dcphy_ops = {
	.configure	= gs101_dcphy_configure,
	.power_on	= gs101_dcphy_power_on,
	.power_off	= gs101_dcphy_power_off,
	.owner		= THIS_MODULE,
};

static struct phy *gs101_dcphy_xlate(struct device *dev,
				     const struct of_phandle_args *args)
{
	struct gs101_dcphy *dcphy = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= GS101_DCPHY_PORTS)
		return ERR_PTR(-EINVAL);

	return dcphy->ports[args->args[0]].phy;
}

static int gs101_dcphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct gs101_dcphy *dcphy;
	unsigned int i;
	int ret;

	dcphy = devm_kzalloc(dev, sizeof(*dcphy), GFP_KERNEL);
	if (!dcphy)
		return -ENOMEM;

	dcphy->dev = dev;
	ret = devm_mutex_init(dev, &dcphy->lock);
	if (ret)
		return ret;

	dcphy->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dcphy->base))
		return PTR_ERR(dcphy->base);

	dcphy->pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							  "samsung,pmu-syscon",
							  1, &dcphy->pmu_offset);
	if (IS_ERR(dcphy->pmu))
		return dev_err_probe(dev, PTR_ERR(dcphy->pmu),
				     "failed to get the PMU\n");

	dcphy->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							     "samsung,sysreg",
							     1, &dcphy->reset_offset);
	if (IS_ERR(dcphy->sysreg))
		return dev_err_probe(dev, PTR_ERR(dcphy->sysreg),
				     "failed to get the CSIS sysreg\n");

	for (i = 0; i < GS101_DCPHY_PORTS; i++) {
		struct gs101_dcphy_port *port = &dcphy->ports[i];

		port->dcphy = dcphy;
		port->index = i;
		port->phy = devm_phy_create(dev, NULL, &gs101_dcphy_ops);
		if (IS_ERR(port->phy))
			return dev_err_probe(dev, PTR_ERR(port->phy),
					     "failed to create port %u\n", i);
		phy_set_drvdata(port->phy, port);
	}

	platform_set_drvdata(pdev, dcphy);

	provider = devm_of_phy_provider_register(dev, gs101_dcphy_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id gs101_dcphy_of_match[] = {
	{ .compatible = "google,gs101-mipi-dcphy" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_dcphy_of_match);

static struct platform_driver gs101_dcphy_driver = {
	.probe = gs101_dcphy_probe,
	.driver = {
		.name = "gs101-mipi-dcphy",
		.of_match_table = gs101_dcphy_of_match,
	},
};
module_platform_driver(gs101_dcphy_driver);

MODULE_DESCRIPTION("Google gs101 camera MIPI D-PHY receiver driver");
MODULE_LICENSE("GPL");
