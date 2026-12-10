// SPDX-License-Identifier: GPL-2.0-only
/*
 * max77759_charger.c - Battery charger driver for MAX77759 charger device.
 *
 * Copyright 2025 Google LLC.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/linear_range.h>
#include <linux/mfd/max77759.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

/* Default values for Fast Charge Current & Float Voltage */
#define CHG_CC_DEFAULT_UA			2266770
#define CHG_FV_DEFAULT_MV			4300
/* USB 2.0 configured-device current, for a Default-USB-power source */
#define CHGIN_ILIM_USB_DEFAULT_UA		500000

/*
 * Top-off: once the charge current has tapered under TO_ITH, keep charging at
 * the float voltage for this long (code 1 of TO_TIME) before reporting done.
 */
#define CHG_CNFG_03_TO_TIME			GENMASK(5, 3)
#define CHG_TO_TIME_10MIN			1

#define MAX_NUM_RETRIES				3
#define PSY_WORK_RETRY_DELAY_MS			10

/* Temperature-dependent step charging */
#define TEMP_WORK_INTERVAL_MS			30000
#define CV_TIER_MARGIN_UV			20000
#define CV_TIER_DEBOUNCE_MS			60000
#define ROOM_TEMP_DECI_C			250

/* Long_Life charging: stop at this state of charge, resume at or under the other */
#define CHARGE_LIMIT_STOP_PCT			80
#define CHARGE_LIMIT_RESUME_PCT			75

/*
 * Aged batteries: after this many cycles, the step charging currents follow
 * the capacity the fuel gauge has learned, down to a floor in % of design.
 */
#define AGED_GRACE_CYCLES			400
#define AGED_MIN_CAPACITY_PCT			80
#define AGED_CAPACITY_STEP_UAH			50000

#define FOREACH_IRQ(S)			\
	S(AICL),			\
	S(CHGIN),			\
	S(CHG),				\
	S(INLIM),			\
	S(BAT_OILO),			\
	S(CHG_STA_CC),			\
	S(CHG_STA_CV),			\
	S(CHG_STA_TO),			\
	S(CHG_STA_DONE)

#define GENERATE_ENUM(e)		e
#define GENERATE_STRING(s)		#s

enum {
	FOREACH_IRQ(GENERATE_ENUM)
};

static const char *const chgr_irqs_str[] = {
	FOREACH_IRQ(GENERATE_STRING)
};

#define NUM_IRQS			ARRAY_SIZE(chgr_irqs_str)

/* Fast charge current limits (in uA) */
static const struct linear_range chgcc_limit_ranges[] = {
	LINEAR_RANGE(133330, 0x0, 0x2, 0),
	LINEAR_RANGE(200000, 0x3, 0x3C, 66670),
};

/* Charge Termination Voltage Limits (in mV) */
static const struct linear_range chg_cv_prm_ranges[] = {
	LINEAR_RANGE(3800, 0x38, 0x39, 100),
	LINEAR_RANGE(4000, 0x0, 0x32, 10),
};

/* USB input current limits (in uA) */
static const struct linear_range chgin_ilim_ranges[] = {
	LINEAR_RANGE(100000, 0x3, 0x7F, 25000),
};

struct max77759_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct regulator_dev *chgin_otg_rdev;
	struct notifier_block nb;
	struct power_supply *tcpm_psy;
	struct delayed_work psy_work;
	struct mutex retry_lock; /* Protects psy_work_retry_cnt */
	u32 psy_work_retry_cnt;
	int irqs[NUM_IRQS];
	struct mutex lock; /* protects the state below */
	enum max77759_chgr_mode mode;

	/* Step charging by battery temperature, see max77759_temp_work() */
	struct power_supply *bat_psy;
	struct work_struct bat_work;
	bool bat_ext;		/* charge_types registered on bat_psy */
	bool long_life;		/* stop at CHARGE_LIMIT_STOP_PCT */
	bool limit_hold;	/* stopped at the charge limit */
	struct delayed_work temp_work;
	int *temp_limits;	/* tenths of a degree C, n_temps entries */
	u32 *cv_limits;		/* uV, n_tiers entries */
	u32 *cc_limits;		/* % of capacity, (n_temps - 1) x n_tiers */
	int n_temps;
	int n_tiers;		/* usable tiers, up to fv_max_mv */
	int cc_stride;		/* tiers per cc_limits row */
	u32 capacity_uah;	/* design */
	u32 charge_capacity_uah; /* what the step currents are a % of */
	u32 cc_max_ua;
	u32 fv_max_mv;
	int tier;
	unsigned long tier_since; /* jiffies the next tier became due, or 0 */
	int band;
	int cc_ua;		/* last current set, to log changes */
	int temp_health;	/* POWER_SUPPLY_HEALTH_UNKNOWN when charging is allowed */
	bool charge_inhibit;
};

static inline int unlock_prot_regs(struct max77759_charger *chg, bool unlock)
{
	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_06,
				  MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT, unlock
				  ? MAX77759_CHGR_REG_CHG_CNFG_06_CHGPROT : 0);
}

static int charger_input_valid(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_INT_OK, &val);
	if (ret)
		return ret;

	/*
	 * Only the input: CHG_OK clears once charging is done, while the
	 * charger still runs the system from it.
	 */
	return !!(val & MAX77759_CHGR_REG_CHG_INT_CHGIN);
}

static int get_online(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = charger_input_valid(chg);
	if (ret <= 0)
		return ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_02, &val);
	if (ret)
		return ret;

	guard(mutex)(&chg->lock);

	return (val & MAX77759_CHGR_REG_CHG_DETAILS_02_CHGIN_STS) &&
		(chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
		 chg->mode == MAX77759_CHGR_MODE_BUCK_ON);
}

static int get_status(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	scoped_guard(mutex, &chg->lock)
		if (chg->mode == MAX77759_CHGR_MODE_BUCK_ON)
			return POWER_SUPPLY_STATUS_NOT_CHARGING;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_STATUS_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_DONE:
		return POWER_SUPPLY_STATUS_FULL;
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	default:
		break;
	}

	return POWER_SUPPLY_STATUS_UNKNOWN;
}

static int get_charge_type(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_PREQUAL:
		return POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
	case MAX77759_CHGR_CHG_DTLS_CC:
	case MAX77759_CHGR_CHG_DTLS_CV:
		return POWER_SUPPLY_CHARGE_TYPE_FAST;
	case MAX77759_CHGR_CHG_DTLS_TO:
		return POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	case MAX77759_CHGR_CHG_DTLS_DONE:
	case MAX77759_CHGR_CHG_DTLS_TIMER_FAULT:
	case MAX77759_CHGR_CHG_DTLS_SUSP_BATT_THM:
	case MAX77759_CHGR_CHG_DTLS_OFF_WDOG_TIMER:
	case MAX77759_CHGR_CHG_DTLS_SUSP_JEITA:
	case MAX77759_CHGR_CHG_DTLS_OFF:
		return POWER_SUPPLY_CHARGE_TYPE_NONE;
	default:
		break;
	}

	return POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
}

static int get_chg_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_00, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_00_CHGIN_DTLS, val)) {
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_UNDERVOLTAGE:
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_MARGINAL_VOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_CHGIN_DTLS_VBUS_VALID:
		return POWER_SUPPLY_HEALTH_GOOD;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_batt_health(struct max77759_charger *chg)
{
	u32 val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_BAT_DTLS, val)) {
	case MAX77759_CHGR_BAT_DTLS_NO_BATT_CHG_SUSP:
		return POWER_SUPPLY_HEALTH_NO_BATTERY;
	case MAX77759_CHGR_BAT_DTLS_DEAD_BATTERY:
		return POWER_SUPPLY_HEALTH_DEAD;
	case MAX77759_CHGR_BAT_DTLS_BAT_CHG_TIMER_FAULT:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OKAY:
	case MAX77759_CHGR_BAT_DTLS_BAT_ONLY_MODE:
		return POWER_SUPPLY_HEALTH_GOOD;
	case MAX77759_CHGR_BAT_DTLS_BAT_UNDERVOLTAGE:
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERVOLTAGE:
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	case MAX77759_CHGR_BAT_DTLS_BAT_OVERCURRENT:
		return POWER_SUPPLY_HEALTH_OVERCURRENT;
	default:
		break;
	}

	return POWER_SUPPLY_HEALTH_UNKNOWN;
}

static int get_health(struct max77759_charger *chg)
{
	int ret;

	ret = get_online(chg);
	if (ret < 0)
		return ret;

	if (ret) {
		ret = get_chg_health(chg);
		if (ret < 0 || ret != POWER_SUPPLY_HEALTH_GOOD)
			return ret;

		scoped_guard(mutex, &chg->lock)
			if (chg->temp_health != POWER_SUPPLY_HEALTH_UNKNOWN)
				return chg->temp_health;
	}

	return get_batt_health(chg);
}

static int get_fast_charge_current(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
	ret = linear_range_get_value_array(chgcc_limit_ranges,
					   ARRAY_SIZE(chgcc_limit_ranges),
					   regval, &val);
	return ret ? ret : val;
}

static int set_fast_charge_current_limit(struct max77759_charger *chg,
					 u32 cc_max_ua)
{
	bool found;
	u32 regval;

	linear_range_get_selector_high_array(chgcc_limit_ranges,
					     ARRAY_SIZE(chgcc_limit_ranges),
					     cc_max_ua, &regval, &found);
	if (!found)
		return -EINVAL;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_02,
				  MAX77759_CHGR_REG_CHG_CNFG_02_CHGCC, regval);
}

static int get_float_voltage(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM, regval);
	ret = linear_range_get_value_array(chg_cv_prm_ranges,
					   ARRAY_SIZE(chg_cv_prm_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_float_voltage_limit(struct max77759_charger *chg, u32 fv_mv)
{
	u32 regval;
	bool found;

	linear_range_get_selector_high_array(chg_cv_prm_ranges,
					     ARRAY_SIZE(chg_cv_prm_ranges),
					     fv_mv, &regval, &found);
	if (!found)
		return -EINVAL;

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_04,
				  MAX77759_CHGR_REG_CHG_CNFG_04_CHG_CV_PRM,
				  regval);
}

static int get_input_current_limit(struct max77759_charger *chg)
{
	u32 regval, val;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09, &regval);
	if (ret)
		return ret;

	regval = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM, regval);
	regval = umax(regval, chgin_ilim_ranges[0].min_sel);

	ret = linear_range_get_value_array(chgin_ilim_ranges,
					   ARRAY_SIZE(chgin_ilim_ranges),
					   regval, &val);

	return ret ? ret : val;
}

static int set_input_current_limit(struct max77759_charger *chg, int ilim_ua)
{
	u32 regval;

	if (ilim_ua < 0)
		return -EINVAL;

	linear_range_get_selector_within(chgin_ilim_ranges, ilim_ua, &regval);

	return regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_09,
				  MAX77759_CHGR_REG_CHG_CNFG_09_CHGIN_ILIM,
				  regval);
}

/* The USB types TCPM reports, which this charger passes on */
#define MAX77759_CHGR_USB_TYPES	(BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | \
				 BIT(POWER_SUPPLY_USB_TYPE_C) | \
				 BIT(POWER_SUPPLY_USB_TYPE_PD) | \
				 BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) | \
				 BIT(POWER_SUPPLY_USB_TYPE_PD_SPR_AVS) | \
				 BIT(POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS))

/* What kind of USB source feeds the charger, as TCPM negotiated it */
static int get_usb_type(struct max77759_charger *chg)
{
	struct power_supply *tcpm_psy = READ_ONCE(chg->tcpm_psy);
	union power_supply_propval val;

	if (!tcpm_psy ||
	    power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_USB_TYPE,
				      &val) ||
	    val.intval < 0 || val.intval >= 32 ||
	    !(MAX77759_CHGR_USB_TYPES & BIT(val.intval)))
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;

	return val.intval;
}

static const enum power_supply_property max77759_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int max77759_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *pval)
{
	struct max77759_charger *chg = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = get_online(chg);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = charger_input_valid(chg);
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = get_status(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = get_charge_type(chg);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = get_health(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = get_fast_charge_current(chg);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		ret = get_float_voltage(chg);
		if (ret > 0)
			ret *= 1000;	/* mV to uV */
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = get_input_current_limit(chg);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		ret = get_usb_type(chg);
		break;
	default:
		ret = -EINVAL;
	}

	pval->intval = ret;
	return ret < 0 ? ret : 0;
}

static const struct power_supply_desc max77759_charger_desc = {
	.name = "max77759-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = MAX77759_CHGR_USB_TYPES,
	.properties = max77759_charger_props,
	.num_properties = ARRAY_SIZE(max77759_charger_props),
	.get_property = max77759_charger_get_property,
};

static int charger_set_mode(struct max77759_charger *chg,
			    enum max77759_chgr_mode mode)
{
	int ret;

	guard(mutex)(&chg->lock);

	if (chg->mode == mode)
		return 0;

	/* Charging can be switched on and off while the buck stays on */
	if ((mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
	     mode == MAX77759_CHGR_MODE_BUCK_ON ||
	     mode == MAX77759_CHGR_MODE_OTG_BOOST_ON) &&
	    chg->mode != MAX77759_CHGR_MODE_OFF &&
	    !(mode != MAX77759_CHGR_MODE_OTG_BOOST_ON &&
	      (chg->mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
	       chg->mode == MAX77759_CHGR_MODE_BUCK_ON))) {
		dev_err(chg->dev, "Invalid mode transition from %d to %d\n",
			chg->mode, mode);
		return -EINVAL;
	}

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00,
				 MAX77759_CHGR_REG_CHG_CNFG_00_MODE, mode);
	if (ret)
		return ret;

	chg->mode = mode;
	return 0;
}

static int enable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	return charger_set_mode(chg, MAX77759_CHGR_MODE_OTG_BOOST_ON);
}

static int disable_chgin_otg(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	return charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
}

static int chgin_otg_status(struct regulator_dev *rdev)
{
	struct max77759_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);

	return chg->mode == MAX77759_CHGR_MODE_OTG_BOOST_ON;
}

static const struct regulator_ops chgin_otg_reg_ops = {
	.enable = enable_chgin_otg,
	.disable = disable_chgin_otg,
	.is_enabled = chgin_otg_status,
};

static const struct regulator_desc chgin_otg_reg_desc = {
	.name = "chgin-otg",
	.of_match = of_match_ptr("chgin-otg-regulator"),
	.owner = THIS_MODULE,
	.ops = &chgin_otg_reg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static irqreturn_t irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static irqreturn_t bat_oilo_irq_handler(int irq, void *data)
{
	struct max77759_charger *chg = data;

	dev_warn_ratelimited(chg->dev,
			     "Battery over-current threshold crossed\n");

	return irq_handler(irq, data);
}

static int max77759_init_irqhandler(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	irq_handler_t thread_fn;
	char *name;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(chgr_irqs_str); i++) {
		ret = platform_get_irq_byname(to_platform_device(dev),
					      chgr_irqs_str[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "Failed to get irq resource for %s\n",
					     chgr_irqs_str[i]);

		chg->irqs[i] = ret;
		name = devm_kasprintf(dev, GFP_KERNEL, "%s:%s", dev_name(dev),
				      chgr_irqs_str[i]);
		if (!name)
			return dev_err_probe(dev, -ENOMEM,
					     "Failed to allocate space for irqname: %s\n",
					     chgr_irqs_str[i]);

		if (i == BAT_OILO)
			thread_fn = bat_oilo_irq_handler;
		else
			thread_fn = irq_handler;

		ret = devm_request_threaded_irq(dev, chg->irqs[i], NULL,
						thread_fn, 0, name, chg);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Optional step-charging table, in the format of Google's charger driver:
 * google,chg-temp-limits are the battery temperature band edges (tenths of
 * a degree C), google,chg-cv-limits the float voltage of each tier (uV) and
 * google,chg-cc-limits one row per band of the charge current of each tier,
 * in percent of the battery capacity. Charging stops outside the bands and
 * in tiers with a zero current.
 */
static int max77759_parse_step_charging(struct max77759_charger *chg)
{
	struct device *dev = chg->dev;
	int n_temps, n_tiers, n_cc, ret;

	n_temps = device_property_count_u32(dev, "google,chg-temp-limits");
	if (n_temps <= 0)
		return 0;

	n_tiers = device_property_count_u32(dev, "google,chg-cv-limits");
	n_cc = device_property_count_u32(dev, "google,chg-cc-limits");
	if (n_temps < 2 || n_tiers <= 0 || n_cc != (n_temps - 1) * n_tiers ||
	    !chg->capacity_uah)
		return dev_err_probe(dev, -EINVAL,
				     "invalid step charging table\n");

	chg->temp_limits = devm_kcalloc(dev, n_temps, sizeof(u32), GFP_KERNEL);
	chg->cv_limits = devm_kcalloc(dev, n_tiers, sizeof(u32), GFP_KERNEL);
	chg->cc_limits = devm_kcalloc(dev, n_cc, sizeof(u32), GFP_KERNEL);
	if (!chg->temp_limits || !chg->cv_limits || !chg->cc_limits)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, "google,chg-temp-limits",
					     (u32 *)chg->temp_limits, n_temps);
	if (!ret)
		ret = device_property_read_u32_array(dev, "google,chg-cv-limits",
						     chg->cv_limits, n_tiers);
	if (!ret)
		ret = device_property_read_u32_array(dev, "google,chg-cc-limits",
						     chg->cc_limits, n_cc);
	if (ret)
		return dev_err_probe(dev, ret, "invalid step charging table\n");

	/* Tiers above the battery's maximum float voltage are never used */
	while (n_tiers > 1 && chg->cv_limits[n_tiers - 1] / 1000 > chg->fv_max_mv)
		n_tiers--;

	chg->cc_stride = n_cc / (n_temps - 1);
	chg->n_temps = n_temps;
	chg->n_tiers = n_tiers;
	return 0;
}

static int max77759_cc_limit(struct max77759_charger *chg, int band, int tier)
{
	u64 cc = (u64)chg->charge_capacity_uah *
		 chg->cc_limits[band * chg->cc_stride + tier];

	return min_t(u64, div_u64(cc, 100), chg->cc_max_ua);
}

static int max77759_find_bat_psy(struct power_supply *psy, void *data)
{
	struct max77759_charger *chg = data;
	int i;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;

	for (i = 0; i < psy->num_supplies; i++) {
		if (!strcmp(psy->supplied_from[i], chg->psy->desc->name)) {
			WRITE_ONCE(chg->bat_psy,
				   power_supply_get_by_name(psy->desc->name));
			return 1;
		}
	}

	return 0;
}

static void max77759_put_bat_psy(void *data)
{
	struct max77759_charger *chg = data;

	if (chg->bat_psy)
		power_supply_put(chg->bat_psy);
}

/*
 * The charge limit belongs to the battery, where userspace (UPower) looks
 * for it: Standard charges to full, Long_Life holds the battery at
 * CHARGE_LIMIT_STOP_PCT, with the step charging table's temperature polling.
 */
static const enum power_supply_property max77759_bat_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_TYPES,
};

static int max77759_bat_ext_get(struct power_supply *psy,
				const struct power_supply_ext *ext, void *data,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct max77759_charger *chg = data;

	if (psp != POWER_SUPPLY_PROP_CHARGE_TYPES)
		return -EINVAL;

	val->intval = READ_ONCE(chg->long_life) ?
		      POWER_SUPPLY_CHARGE_TYPE_LONGLIFE :
		      POWER_SUPPLY_CHARGE_TYPE_STANDARD;
	return 0;
}

static int max77759_bat_ext_set(struct power_supply *psy,
				const struct power_supply_ext *ext, void *data,
				enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct max77759_charger *chg = data;

	if (psp != POWER_SUPPLY_PROP_CHARGE_TYPES)
		return -EINVAL;

	switch (val->intval) {
	case POWER_SUPPLY_CHARGE_TYPE_STANDARD:
		WRITE_ONCE(chg->long_life, false);
		break;
	case POWER_SUPPLY_CHARGE_TYPE_LONGLIFE:
		WRITE_ONCE(chg->long_life, true);
		break;
	default:
		return -EINVAL;
	}

	/* Apply it now if a charger is attached */
	if (delayed_work_pending(&chg->temp_work))
		mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);

	return 0;
}

static int max77759_bat_ext_writeable(struct power_supply *psy,
				      const struct power_supply_ext *ext,
				      void *data, enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_TYPES;
}

static const struct power_supply_ext max77759_bat_ext = {
	.name			= "max77759-charge-limit",
	.charge_types		= BIT(POWER_SUPPLY_CHARGE_TYPE_STANDARD) |
				  BIT(POWER_SUPPLY_CHARGE_TYPE_LONGLIFE),
	.properties		= max77759_bat_ext_props,
	.num_properties		= ARRAY_SIZE(max77759_bat_ext_props),
	.get_property		= max77759_bat_ext_get,
	.set_property		= max77759_bat_ext_set,
	.property_is_writeable	= max77759_bat_ext_writeable,
};

/* Find the battery this charger supplies, once it is registered */
static void max77759_bat_work(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, bat_work);
	int ret;

	if (chg->bat_psy)
		return;

	power_supply_for_each_psy(chg, max77759_find_bat_psy);
	if (!chg->bat_psy)
		return;

	ret = power_supply_register_extension(chg->bat_psy, &max77759_bat_ext,
					      chg->dev, chg);
	if (ret) {
		dev_warn(chg->dev, "no charge limit for the battery: %d\n", ret);
		return;
	}

	chg->bat_ext = true;
	/* Tell userspace the battery now has charge_types */
	power_supply_changed(chg->bat_psy);
}

static void max77759_unregister_bat_ext(void *data)
{
	struct max77759_charger *chg = data;

	if (chg->bat_ext)
		power_supply_unregister_extension(chg->bat_psy,
						  &max77759_bat_ext);
}

static void max77759_set_charge_inhibit(struct max77759_charger *chg,
					bool inhibit, int health,
					const char *why)
{
	enum max77759_chgr_mode mode;

	scoped_guard(mutex, &chg->lock) {
		chg->temp_health = health;
		if (chg->charge_inhibit == inhibit)
			return;
		chg->charge_inhibit = inhibit;
		mode = chg->mode;
	}

	dev_info(chg->dev, "battery charging %s\n", inhibit ? why : "resumed");

	if (mode == MAX77759_CHGR_MODE_CHG_BUCK_ON ||
	    mode == MAX77759_CHGR_MODE_BUCK_ON)
		charger_set_mode(chg, inhibit ? MAX77759_CHGR_MODE_BUCK_ON :
					MAX77759_CHGR_MODE_CHG_BUCK_ON);
	power_supply_changed(chg->psy);
}

/*
 * The capacity the step charging currents are a percentage of: the design
 * capacity, or for an aged battery the full capacity the fuel gauge has
 * learned, so that a worn battery is charged proportionally gentler. This
 * follows the lower-bound variant of Google's aged adjusted charging rate.
 */
static u32 max77759_charge_capacity(struct max77759_charger *chg)
{
	u32 design = chg->capacity_uah;
	u32 floor = design / 100 * AGED_MIN_CAPACITY_PCT;
	union power_supply_propval cycles, full;

	if (power_supply_get_property(chg->bat_psy,
				      POWER_SUPPLY_PROP_CYCLE_COUNT, &cycles) ||
	    cycles.intval <= AGED_GRACE_CYCLES)
		return design;

	if (power_supply_get_property(chg->bat_psy,
				      POWER_SUPPLY_PROP_CHARGE_FULL, &full) ||
	    full.intval <= 0)
		return design;

	return rounddown(clamp_t(u32, full.intval, floor, design),
			 AGED_CAPACITY_STEP_UAH);
}

/*
 * The charger regulates its float voltage where it measures it, ahead of
 * the battery connector and the sense resistor, so the gauge can read tens
 * of mV less while the charger already holds the tier voltage.
 */
static bool charger_at_float_voltage(struct max77759_charger *chg)
{
	u32 val;

	if (regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_DETAILS_01, &val))
		return false;

	switch (FIELD_GET(MAX77759_CHGR_REG_CHG_DETAILS_01_CHG_DTLS, val)) {
	case MAX77759_CHGR_CHG_DTLS_CV:
	case MAX77759_CHGR_CHG_DTLS_TO:
		return true;
	default:
		return false;
	}
}

/*
 * While a charger is attached, follow the battery temperature: pick the
 * band, then charge each voltage tier at its current until the battery
 * reaches the tier voltage, or the charger holds it, and the current
 * tapers to what the next tier allows.
 */
static void max77759_temp_work(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, temp_work.work);
	union power_supply_propval temp, vbat, ibat, soc;
	int band, cc, next_cc, health;
	u32 capacity;

	if (!READ_ONCE(chg->bat_psy))
		goto out;

	if (power_supply_get_property(chg->bat_psy, POWER_SUPPLY_PROP_TEMP,
				      &temp) ||
	    power_supply_get_property(chg->bat_psy,
				      POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat) ||
	    power_supply_get_property(chg->bat_psy,
				      POWER_SUPPLY_PROP_CURRENT_NOW, &ibat))
		goto out;

	if (temp.intval < chg->temp_limits[0] ||
	    temp.intval >= chg->temp_limits[chg->n_temps - 1]) {
		health = temp.intval < chg->temp_limits[0] ?
			 POWER_SUPPLY_HEALTH_COLD : POWER_SUPPLY_HEALTH_OVERHEAT;
		max77759_set_charge_inhibit(chg, true, health,
					    "stopped by temperature");
		goto out;
	}

	for (band = 0; temp.intval >= chg->temp_limits[band + 1]; band++)
		;

	if (!READ_ONCE(chg->long_life))
		chg->limit_hold = false;
	else if (!power_supply_get_property(chg->bat_psy,
					    POWER_SUPPLY_PROP_CAPACITY, &soc))
		chg->limit_hold = soc.intval >= CHARGE_LIMIT_STOP_PCT ||
				  (chg->limit_hold &&
				   soc.intval > CHARGE_LIMIT_RESUME_PCT);
	if (chg->limit_hold) {
		max77759_set_charge_inhibit(chg, true,
					    POWER_SUPPLY_HEALTH_UNKNOWN,
					    "held at the charge limit");
		goto out;
	}

	/*
	 * The learned capacity moves a little with temperature and load: take
	 * it once per charging session, so the currents stay put meanwhile.
	 */
	if (chg->tier < 0) {
		capacity = max77759_charge_capacity(chg);
		if (capacity != chg->charge_capacity_uah)
			dev_info(chg->dev, "step charging for %u mAh of %u mAh design\n",
				 capacity / 1000, chg->capacity_uah / 1000);
		chg->charge_capacity_uah = capacity;
	}

	if (chg->tier < 0) {
		/* Just plugged in: start at the tier the battery is in */
		for (chg->tier = 0; chg->tier < chg->n_tiers - 1; chg->tier++)
			if (vbat.intval < chg->cv_limits[chg->tier])
				break;
		chg->tier_since = 0;
	} else if (chg->tier < chg->n_tiers - 1) {
		next_cc = max77759_cc_limit(chg, band, chg->tier + 1);
		if (next_cc && ibat.intval <= next_cc &&
		    (vbat.intval >= chg->cv_limits[chg->tier] -
				    CV_TIER_MARGIN_UV ||
		     charger_at_float_voltage(chg))) {
			/*
			 * Power supply changes run this early, so debounce by
			 * time rather than by runs.
			 */
			if (!chg->tier_since) {
				chg->tier_since = jiffies ?: 1;
			} else if (time_after_eq(jiffies, chg->tier_since +
						 msecs_to_jiffies(CV_TIER_DEBOUNCE_MS))) {
				chg->tier++;
				chg->tier_since = 0;
			}
		} else {
			chg->tier_since = 0;
		}
	}

	cc = max77759_cc_limit(chg, band, chg->tier);
	if (!cc) {
		max77759_set_charge_inhibit(chg, true,
					    temp.intval < ROOM_TEMP_DECI_C ?
					    POWER_SUPPLY_HEALTH_COOL :
					    POWER_SUPPLY_HEALTH_WARM,
					    "stopped by temperature");
		goto out;
	}

	if (band != chg->band || cc != chg->cc_ua)
		dev_info(chg->dev, "battery %d.%d C: charging at %d mA to %u mV\n",
			 temp.intval / 10, abs(temp.intval % 10), cc / 1000,
			 chg->cv_limits[chg->tier] / 1000);
	chg->band = band;
	chg->cc_ua = cc;
	set_fast_charge_current_limit(chg, cc);
	set_float_voltage_limit(chg, chg->cv_limits[chg->tier] / 1000);
	max77759_set_charge_inhibit(chg, false, POWER_SUPPLY_HEALTH_UNKNOWN,
				    NULL);

out:
	schedule_delayed_work(&chg->temp_work,
			      msecs_to_jiffies(TEMP_WORK_INTERVAL_MS));
}

static int max77759_charger_init(struct max77759_charger *chg)
{
	struct power_supply_battery_info *info;
	u32 regval, fast_chg_curr, fv;
	int ret;

	ret = regmap_read(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_00, &regval);
	if (ret)
		return ret;

	chg->mode = FIELD_GET(MAX77759_CHGR_REG_CHG_CNFG_00_MODE, regval);
	ret = charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	if (ret)
		return ret;

	if (power_supply_get_battery_info(chg->psy, &info)) {
		fv = CHG_FV_DEFAULT_MV;
		fast_chg_curr = CHG_CC_DEFAULT_UA;
	} else {
		fv = info->constant_charge_voltage_max_uv / 1000;
		fast_chg_curr = info->constant_charge_current_max_ua;
		if (info->charge_full_design_uah > 0)
			chg->capacity_uah = info->charge_full_design_uah;
	}
	chg->fv_max_mv = fv;
	chg->cc_max_ua = fast_chg_curr;

	ret = max77759_parse_step_charging(chg);
	if (ret)
		return ret;

	ret = set_fast_charge_current_limit(chg, fast_chg_curr);
	if (ret)
		return ret;

	ret = set_float_voltage_limit(chg, fv);
	if (ret)
		return ret;

	ret = unlock_prot_regs(chg, true);
	if (ret)
		return ret;

	/* Disable wireless charging input */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_12,
				 MAX77759_CHGR_REG_CHG_CNFG_12_WCINSEL, 0);
	if (ret)
		goto relock;

	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_18,
				 MAX77759_CHGR_REG_CHG_CNFG_18_WDTEN, 0);
	if (ret)
		goto relock;

	/*
	 * The fuel gauge detects a full battery, and learns its capacity, only
	 * while a small charge current still flows once its voltage-based
	 * estimate has reached its full threshold. On an aged battery that can
	 * come later than the charger ends a short top-off, leaving the gauge
	 * short of 100 % on a finished charge. Top off long enough for it.
	 */
	ret = regmap_update_bits(chg->regmap, MAX77759_CHGR_REG_CHG_CNFG_03,
				 CHG_CNFG_03_TO_TIME,
				 FIELD_PREP(CHG_CNFG_03_TO_TIME,
					    CHG_TO_TIME_10MIN));
	if (ret)
		goto relock;

	return unlock_prot_regs(chg, false);

relock:
	(void)unlock_prot_regs(chg, false);
	return ret;
}

static void psy_work_item(struct work_struct *work)
{
	struct max77759_charger *chg =
		container_of(work, struct max77759_charger, psy_work.work);
	union power_supply_propval current_limit, online;
	bool inhibit;
	int ret;

	ret = power_supply_get_property(chg->tcpm_psy,
					POWER_SUPPLY_PROP_CURRENT_MAX,
					&current_limit);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get CURRENT_MAX psy property, ret=%d\n",
			ret);
		goto err;
	}

	ret = power_supply_get_property(chg->tcpm_psy, POWER_SUPPLY_PROP_ONLINE,
					&online);
	if (ret) {
		dev_err(chg->dev,
			"Failed to get ONLINE psy property, ret=%d\n",
			ret);
		goto err;
	}

	/*
	 * TCPM reports no current limit for a Default-USB-power source (a
	 * PC port or a USB-A charger) when the TCPC cannot detect BC1.2
	 * chargers. Draw the USB 2.0 configured-device current from it
	 * rather than leaving the buck off. Whether the gadget is configured
	 * is not known here: a port strict about the 100 mA allowed before
	 * that may cut its power.
	 */
	if (online.intval && !current_limit.intval)
		current_limit.intval = CHGIN_ILIM_USB_DEFAULT_UA;

	if (online.intval && current_limit.intval) {
		ret = set_input_current_limit(chg, current_limit.intval);
		if (ret) {
			dev_err(chg->dev,
				"Unable to set current limit, ret=%d\n", ret);
			goto err;
		}

		scoped_guard(mutex, &chg->lock)
			inhibit = chg->charge_inhibit;
		charger_set_mode(chg, inhibit ? MAX77759_CHGR_MODE_BUCK_ON :
				 MAX77759_CHGR_MODE_CHG_BUCK_ON);
		if (chg->n_temps)
			mod_delayed_work(system_percpu_wq, &chg->temp_work, 0);
	} else {
		charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
		if (chg->n_temps) {
			cancel_delayed_work(&chg->temp_work);
			chg->tier = -1;
			chg->band = -1;
			chg->limit_hold = false;
		}
	}

	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt)
			dev_dbg(chg->dev,
				"chg psy_work succeeded after %u tries\n",
				chg->psy_work_retry_cnt);
		chg->psy_work_retry_cnt = 0;
	}

	return;

err:
	charger_set_mode(chg, MAX77759_CHGR_MODE_OFF);
	scoped_guard(mutex, &chg->retry_lock) {
		if (chg->psy_work_retry_cnt >= MAX_NUM_RETRIES) {
			dev_err(chg->dev, "chg psy work failed, giving up\n");
			return;
		}

		++chg->psy_work_retry_cnt;
		dev_dbg(chg->dev, "Retrying %u/%u chg psy_work\n",
			chg->psy_work_retry_cnt, MAX_NUM_RETRIES);
		schedule_delayed_work(&chg->psy_work,
				      msecs_to_jiffies(PSY_WORK_RETRY_DELAY_MS));
	}
}

static int psy_changed(struct notifier_block *nb, unsigned long evt, void *data)
{
	struct max77759_charger *chg = container_of(nb, struct max77759_charger,
						    nb);
	static const char *psy_name = "tcpm-source";
	struct power_supply *psy = data;

	if (chg->n_temps && !READ_ONCE(chg->bat_psy) &&
	    psy->desc->type == POWER_SUPPLY_TYPE_BATTERY)
		schedule_work(&chg->bat_work);

	if (!strnstr(psy->desc->name, psy_name, strlen(psy_name)) ||
	    evt != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;

	chg->tcpm_psy = psy;
	scoped_guard(mutex, &chg->retry_lock)
		chg->psy_work_retry_cnt = 0;

	schedule_delayed_work(&chg->psy_work, 0);

	return NOTIFY_OK;
}

static void max_tcpci_unregister_psy_notifier(void *nb)
{
	power_supply_unreg_notifier(nb);
}

static int max77759_charger_probe(struct platform_device *pdev)
{
	struct regulator_config chgin_otg_reg_cfg;
	struct power_supply_config psy_cfg;
	struct device *dev = &pdev->dev;
	struct max77759_charger *chg;
	int ret;

	device_set_of_node_from_dev(dev, dev->parent);
	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	platform_set_drvdata(pdev, chg);
	chg->dev = dev;
	chg->regmap = dev_get_regmap(dev->parent, "charger");
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "Missing regmap\n");

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize lock\n");

	ret = devm_mutex_init(dev, &chg->retry_lock);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize retry_lock\n");

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = chg;
	chg->psy = devm_power_supply_register(dev, &max77759_charger_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register psy\n");

	ret = max77759_charger_init(chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to initialize max77759 charger\n");

	chgin_otg_reg_cfg.dev = dev;
	chgin_otg_reg_cfg.driver_data = chg;
	chgin_otg_reg_cfg.of_node = dev_of_node(dev);
	chg->chgin_otg_rdev = devm_regulator_register(dev, &chgin_otg_reg_desc,
						      &chgin_otg_reg_cfg);
	if (IS_ERR(chg->chgin_otg_rdev))
		return dev_err_probe(dev, PTR_ERR(chg->chgin_otg_rdev),
				     "Failed to register chgin otg regulator\n");

	chg->tier = -1;
	chg->band = -1;
	chg->temp_health = POWER_SUPPLY_HEALTH_UNKNOWN;
	ret = devm_add_action_or_reset(dev, max77759_put_bat_psy, chg);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, max77759_unregister_bat_ext, chg);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &chg->bat_work, max77759_bat_work);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize bat work\n");

	ret = devm_delayed_work_autocancel(dev, &chg->temp_work,
					   max77759_temp_work);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize temp work\n");

	ret = devm_delayed_work_autocancel(dev, &chg->psy_work, psy_work_item);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize psy work\n");

	chg->nb.notifier_call = psy_changed;
	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Unable to register psy notifier\n");

	ret = devm_add_action_or_reset(dev, max_tcpci_unregister_psy_notifier,
				       &chg->nb);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to add devm action to unregister psy notifier\n");

	/* The battery may have registered before the notifier */
	if (chg->n_temps)
		schedule_work(&chg->bat_work);

	return max77759_init_irqhandler(chg);
}

static const struct platform_device_id max77759_charger_id[] = {
	{ .name = "max77759-charger" },
	{ }
};
MODULE_DEVICE_TABLE(platform, max77759_charger_id);

static struct platform_driver max77759_charger_driver = {
	.driver = {
		.name = "max77759-charger",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = max77759_charger_probe,
	.id_table = max77759_charger_id,
};
module_platform_driver(max77759_charger_driver);

MODULE_AUTHOR("Amit Sunil Dhamne <amitsd@google.com>");
MODULE_DESCRIPTION("Maxim MAX77759 charger driver");
MODULE_LICENSE("GPL");
