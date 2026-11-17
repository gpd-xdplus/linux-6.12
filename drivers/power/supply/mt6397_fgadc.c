// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6397 PMIC FGADC hardware coulomb counter.
 *
 * Reports battery current and accumulated charge. It is not a battery in
 * its own right: it knows nothing about voltage or capacity, so it
 * registers with an unknown supply type and a board gauge consumes it.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/registers.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#include "mt6397_fgadc.h"

/* FGADC_CON0 high byte: the command field, written as a whole */
#define MT6397_FG_CMD			GENMASK(15, 8)
#define MT6397_FG_CHARGE_RST		BIT(14)
#define MT6397_FG_TIME_RST		BIT(13)
#define MT6397_FG_OFFSET_RST		BIT(12)
#define MT6397_FG_SW_CLEAR		BIT(11)
#define MT6397_FG_LATCHDATA_ST		BIT(10)
#define MT6397_FG_SW_READ_PRE		BIT(9)
#define MT6397_FG_SW_CR			BIT(8)

/* FGADC_CON0 low byte: mode, written once at init */
#define MT6397_FG_CFG			GENMASK(7, 0)
#define MT6397_FG_CLKSRC_RTC32K		0
#define MT6397_FG_AUTOCALRATE		GENMASK(6, 4)
#define MT6397_FG_CAL			GENMASK(3, 2)
#define MT6397_FG_VMODE			BIT(1)
#define MT6397_FG_ON			BIT(0)

/* TOP_CKPDN, both power-down bits: write 0 to run */
#define MT6397_FGADC_ANA_CK_PDN		BIT(6)
#define MT6397_FGADC_CK_PDN		BIT(5)

#define MT6397_FG_CAR_35_32		GENMASK(3, 0)
#define MT6397_FG_CAR_BITS		36
#define MT6397_FG_CAR_FRAC_BITS		14

#define MT6397_FG_POLL_DELAY_US		100
#define MT6397_FG_TIMEOUT_US		32000

/*
 * Hardware LSBs, both specified for a 20 mOhm sense resistor. The charge
 * LSB is the vendor's constant and has not been confirmed against a
 * measured charge; the current LSB has, against the board charger.
 */
#define MT6397_FG_CUR_LSB_NA		158122
#define MT6397_FG_CAR_LSB_NAH		359860
#define MT6397_FG_REF_SENSE_UOHM	20000

struct mt6397_fgadc {
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;	/* one latch/read/clear cycle at a time */
	u32 sense_uohm;
	u32 tune;		/* per-pack gain, percent */
};

static int mt6397_fgadc_cmd(struct mt6397_fgadc *fg, unsigned int cmd)
{
	return regmap_update_bits(fg->regmap, MT6397_FGADC_CON0,
				  MT6397_FG_CMD, cmd);
}

static int mt6397_fgadc_wait_latch(struct mt6397_fgadc *fg, bool want)
{
	unsigned int val;

	return regmap_read_poll_timeout(fg->regmap, MT6397_FGADC_CON0, val,
					!!(val & MT6397_FG_LATCHDATA_ST) == want,
					MT6397_FG_POLL_DELAY_US,
					MT6397_FG_TIMEOUT_US);
}

/*
 * The counters are only coherent while latched, so every read is a
 * latch, read, clear, release cycle. Only the command byte is touched,
 * which leaves the mode and the enable bit alone.
 */
static int mt6397_fgadc_latched_read(struct mt6397_fgadc *fg,
				     unsigned int *regs, int nregs,
				     unsigned int *out)
{
	int i, ret;

	ret = mt6397_fgadc_cmd(fg, MT6397_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = mt6397_fgadc_wait_latch(fg, true);
	if (ret)
		goto release;

	for (i = 0; i < nregs; i++) {
		ret = regmap_read(fg->regmap, regs[i], &out[i]);
		if (ret)
			goto release;
	}

	ret = mt6397_fgadc_cmd(fg, MT6397_FG_SW_CLEAR);
	if (ret)
		goto release;

	ret = mt6397_fgadc_wait_latch(fg, false);
release:
	mt6397_fgadc_cmd(fg, 0);
	return ret;
}

/*
 * The vendor gauge drives the counter itself: a command byte, and a latch
 * cycle reading the current and the three charge registers as raw values.
 */
int mt6397_fgadc_vendor_cmd(struct power_supply *psy, u16 cmd)
{
	struct mt6397_fgadc *fg = power_supply_get_drvdata(psy);

	guard(mutex)(&fg->lock);
	return mt6397_fgadc_cmd(fg, cmd);
}
EXPORT_SYMBOL_GPL(mt6397_fgadc_vendor_cmd);

int mt6397_fgadc_vendor_latch(struct power_supply *psy, u16 cmd, u16 regs[4])
{
	struct mt6397_fgadc *fg = power_supply_get_drvdata(psy);
	unsigned int addr[] = { MT6397_FGADC_CON8, MT6397_FGADC_CON1,
				MT6397_FGADC_CON2, MT6397_FGADC_CON3 };
	unsigned int val;
	int i, ret, latched;

	guard(mutex)(&fg->lock);

	ret = mt6397_fgadc_cmd(fg, cmd);
	if (ret)
		return ret;
	/* On a timeout the vendor reads the registers anyway. */
	latched = mt6397_fgadc_wait_latch(fg, true);
	for (i = 0; i < 4; i++) {
		ret = regmap_read(fg->regmap, addr[i], &val);
		if (ret)
			goto release;
		regs[i] = val;
	}
	ret = mt6397_fgadc_cmd(fg, MT6397_FG_SW_CLEAR);
	if (!ret)
		ret = mt6397_fgadc_wait_latch(fg, false);
release:
	mt6397_fgadc_cmd(fg, 0);
	return ret ? ret : latched;
}
EXPORT_SYMBOL_GPL(mt6397_fgadc_vendor_latch);

/* Apply the board's sense resistor and per-pack gain to a hardware LSB. */
static s64 mt6397_fgadc_scale(struct mt6397_fgadc *fg, s64 counts, u32 lsb_n)
{
	s64 v = counts * lsb_n;

	v = v * MT6397_FG_REF_SENSE_UOHM;
	v = div_s64(v, fg->sense_uohm);
	v = v * fg->tune;
	return div_s64(v, 100 * 1000);	/* nano -> micro */
}

static int mt6397_fgadc_current(struct mt6397_fgadc *fg, int *ua)
{
	unsigned int reg = MT6397_FGADC_CON8, raw;
	int ret;

	guard(mutex)(&fg->lock);

	ret = mt6397_fgadc_latched_read(fg, &reg, 1, &raw);
	if (ret)
		return ret;

	/* Two's complement; positive is charge going into the pack. */
	*ua = mt6397_fgadc_scale(fg, sign_extend32(raw, 15),
				 MT6397_FG_CUR_LSB_NA);
	return 0;
}

static int mt6397_fgadc_charge(struct mt6397_fgadc *fg, int *uah)
{
	unsigned int regs[] = { MT6397_FGADC_CON3, MT6397_FGADC_CON2,
				MT6397_FGADC_CON1 };
	unsigned int val[3];
	s64 car;
	int ret;

	guard(mutex)(&fg->lock);

	ret = mt6397_fgadc_latched_read(fg, regs, ARRAY_SIZE(regs), val);
	if (ret)
		return ret;

	car = (s64)(val[2] & MT6397_FG_CAR_35_32) << 32 |
	      (s64)val[1] << 16 | val[0];
	/*
	 * The accumulator is two's complement over its full width, so
	 * sign-extend before discarding the sub-LSB fraction. The vendor
	 * instead slices a window out and takes the sign from bit 35,
	 * which stops being true as soon as the window wraps.
	 */
	car = sign_extend64(car, MT6397_FG_CAR_BITS - 1);
	car >>= MT6397_FG_CAR_FRAC_BITS;

	*uah = mt6397_fgadc_scale(fg, car, MT6397_FG_CAR_LSB_NAH);
	return 0;
}

static enum power_supply_property mt6397_fgadc_props[] = {
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
};

static int mt6397_fgadc_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6397_fgadc *fg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6397_fgadc_current(fg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return mt6397_fgadc_charge(fg, &val->intval);
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc mt6397_fgadc_desc = {
	.name = "mt6397-fgadc",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.properties = mt6397_fgadc_props,
	.num_properties = ARRAY_SIZE(mt6397_fgadc_props),
	.get_property = mt6397_fgadc_get_property,
};

static int mt6397_fgadc_hw_init(struct mt6397_fgadc *fg)
{
	unsigned int cfg;
	int ret;

	ret = regmap_update_bits(fg->regmap, MT6397_TOP_CKPDN,
				 MT6397_FGADC_ANA_CK_PDN | MT6397_FGADC_CK_PDN,
				 0);
	if (ret)
		return ret;

	/* 32 kHz RTC clock, auto-calibration, current mode. */
	cfg = MT6397_FG_CLKSRC_RTC32K |
	      FIELD_PREP(MT6397_FG_AUTOCALRATE, 2) |
	      FIELD_PREP(MT6397_FG_CAL, 2);

	ret = regmap_update_bits(fg->regmap, MT6397_FGADC_CON0,
				 MT6397_FG_CFG, cfg);
	if (ret)
		return ret;

	/* Latch the mode before running the block. */
	ret = regmap_update_bits(fg->regmap, MT6397_FGADC_CON0,
				 MT6397_FG_CFG, cfg | MT6397_FG_ON);
	if (ret)
		return ret;

	ret = mt6397_fgadc_cmd(fg, MT6397_FG_CHARGE_RST | MT6397_FG_TIME_RST |
				   MT6397_FG_OFFSET_RST | MT6397_FG_SW_CR);
	if (ret)
		return ret;

	/* The vendor leaves the reset bits set; drop them once they took. */
	return mt6397_fgadc_cmd(fg, 0);
}

static int mt6397_fgadc_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = { };
	struct device *dev = &pdev->dev;
	struct mt6397_fgadc *fg;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->regmap = dev_get_regmap(dev->parent->parent, NULL);
	if (!fg->regmap)
		return -ENODEV;

	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	fg->sense_uohm = MT6397_FG_REF_SENSE_UOHM;
	device_property_read_u32(dev, "mediatek,sense-resistor-micro-ohms",
				 &fg->sense_uohm);
	if (!fg->sense_uohm)
		return dev_err_probe(dev, -EINVAL, "sense resistor is zero\n");

	fg->tune = 100;
	device_property_read_u32(dev, "mediatek,gain-percent", &fg->tune);

	ret = mt6397_fgadc_hw_init(fg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the counter\n");

	cfg.drv_data = fg;
	cfg.fwnode = dev_fwnode(dev);

	fg->psy = devm_power_supply_register(dev, &mt6397_fgadc_desc, &cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy),
				     "failed to register\n");

	return 0;
}

static const struct of_device_id mt6397_fgadc_of_match[] = {
	{ .compatible = "mediatek,mt6397-fgadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_fgadc_of_match);

static struct platform_driver mt6397_fgadc_driver = {
	.probe = mt6397_fgadc_probe,
	.driver = {
		.name = "mt6397-fgadc",
		.of_match_table = mt6397_fgadc_of_match,
	},
};
module_platform_driver(mt6397_fgadc_driver);

MODULE_DESCRIPTION("MediaTek MT6397 PMIC coulomb counter");
MODULE_LICENSE("GPL");
