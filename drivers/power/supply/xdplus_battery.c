// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voltage-derived battery gauge for the GPD XD+.
 *
 * The board has a charger (bq25892) but no fuel gauge: the vendor kernel
 * reads charge level through the PMIC's own ADC, which has no mainline
 * driver. The charger does report battery voltage, so capacity is derived
 * from that against the OCV table in the battery node.
 *
 * This is an estimate, not a coulomb counter. It is least accurate while
 * charging, when terminal voltage sits above the cell's open-circuit
 * voltage and the reading reads high.
 */

#include <linux/iio/consumer.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

struct xdplus_battery {
	struct power_supply *psy;
	struct power_supply *charger;
	struct power_supply_battery_info *info;
	struct power_supply *fg;
	struct iio_channel *vbat;
	struct iio_channel *ocv;
	int charge_offset_uah;	/* counter reading that means "empty" */
	bool coulomb;
	unsigned long reanchor_at;	/* jiffies of the last re-anchor */
};

/* At rest, how far the counter may drift from the voltage estimate. */
#define XDPLUS_REST_UA		60000
#define XDPLUS_DRIFT_POINTS	10
#define XDPLUS_REANCHOR_GAP	(60 * HZ)

/*
 * The charger's own battery ADC steps 20 mV, and the OCV curve is flat
 * enough here that one step moves the reported capacity by three points.
 * The PMIC's battery sense channel steps about 4.7 mV, so prefer it and
 * keep the charger only as a fallback.
 */
static int xdplus_battery_voltage(struct xdplus_battery *bat, int *uv)
{
	union power_supply_propval v;
	int mv, ret;

	if (bat->vbat) {
		ret = iio_read_channel_processed(bat->vbat, &mv);
		if (!ret) {
			*uv = mv * 1000;
			return 0;
		}
	}

	ret = power_supply_get_property(bat->charger,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &v);
	if (ret)
		return ret;

	*uv = v.intval;
	return 0;
}

static enum power_supply_property xdplus_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
};

/* Pass a property straight through from the charger. */
static int xdplus_battery_from_charger(struct xdplus_battery *bat,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	return power_supply_get_property(bat->charger, psp, val);
}

static int xdplus_battery_charge(struct xdplus_battery *bat, int *uah)
{
	union power_supply_propval c;
	int ret;

	if (!bat->fg)
		return -ENODATA;

	ret = power_supply_get_property(bat->fg,
					POWER_SUPPLY_PROP_CHARGE_COUNTER, &c);
	if (ret)
		return ret;

	*uah = c.intval - bat->charge_offset_uah;
	return 0;
}

/*
 * Coulomb counting once the counter has been seeded, because the OCV curve
 * is flat enough here that terminal voltage alone swings several points
 * under load. Voltage remains the fallback and the seed.
 */
static int xdplus_battery_capacity(struct xdplus_battery *bat, int *capacity)
{
	union power_supply_propval t;
	int temp = 20, uv, ret;

	ret = xdplus_battery_voltage(bat, &uv);
	if (ret)
		return ret;

	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_TEMP, &t))
		temp = t.intval / 10;

	ret = power_supply_batinfo_ocv2cap(bat->info, uv, temp);
	if (ret < 0)
		return ret;

	*capacity = ret;
	return 0;
}

/*
 * Move the counter's zero so that "now" means @cap percent. The seed is only
 * as good as the power-on latch it came from, and that latch is not refreshed
 * by a warm reset — it has been observed identical across a reboot, a kernel
 * swap and hours of real charge movement, leaving the reported capacity wrong
 * for the whole boot because a full battery moves no charge to correct it.
 */
static void xdplus_battery_reanchor(struct xdplus_battery *bat, int cap,
				    int counter_uah, const char *why)
{
	int full = bat->info->charge_full_design_uah;

	bat->charge_offset_uah = (counter_uah + bat->charge_offset_uah) -
				 (int)div_u64((u64)full * cap, 100);
	bat->reanchor_at = jiffies;
	dev_info(&bat->psy->dev, "re-anchored to %d%% (%s)\n", cap, why);
}

/*
 * Terminal voltage sits above the cell's open-circuit voltage while current
 * flows, so a voltage estimate is only trustworthy at rest. Both rules below
 * are gated on that, and the charger's own "full" is trusted outright.
 */
static void xdplus_battery_check_anchor(struct xdplus_battery *bat, int coulomb,
					int uah)
{
	union power_supply_propval v;
	int rest_cap, ua;

	if (bat->reanchor_at &&
	    time_before(jiffies, bat->reanchor_at + XDPLUS_REANCHOR_GAP))
		return;

	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_STATUS,
				       &v) &&
	    v.intval == POWER_SUPPLY_STATUS_FULL && coulomb < 99) {
		xdplus_battery_reanchor(bat, 100, uah, "charger reports full");
		return;
	}

	if (!bat->fg || power_supply_get_property(bat->fg,
						  POWER_SUPPLY_PROP_CURRENT_NOW,
						  &v))
		return;
	ua = v.intval < 0 ? -v.intval : v.intval;
	if (ua > XDPLUS_REST_UA)
		return;

	if (xdplus_battery_capacity(bat, &rest_cap))
		return;
	if (abs(rest_cap - coulomb) <= XDPLUS_DRIFT_POINTS)
		return;

	xdplus_battery_reanchor(bat, rest_cap, uah, "at rest, counter adrift");
}

static int xdplus_battery_capacity_now(struct xdplus_battery *bat, int *capacity)
{
	int full = bat->info->charge_full_design_uah;
	int uah, ret;

	if (!bat->coulomb || full <= 0)
		return xdplus_battery_capacity(bat, capacity);

	ret = xdplus_battery_charge(bat, &uah);
	if (ret)
		return xdplus_battery_capacity(bat, capacity);

	*capacity = clamp(DIV_ROUND_CLOSEST(uah / 100, full / 10000), 0, 100);

	xdplus_battery_check_anchor(bat, *capacity, uah);
	return 0;
}

static int xdplus_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct xdplus_battery *bat = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_HEALTH:
	case POWER_SUPPLY_PROP_TEMP:
		return xdplus_battery_from_charger(bat, psp, val);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return xdplus_battery_voltage(bat, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!bat->fg)
			return -ENODATA;
		return power_supply_get_property(bat->fg, psp, val);
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return xdplus_battery_charge(bat, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return xdplus_battery_capacity_now(bat, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = bat->info->technology;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = bat->info->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = bat->info->voltage_min_design_uv;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc xdplus_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = xdplus_battery_props,
	.num_properties = ARRAY_SIZE(xdplus_battery_props),
	.get_property = xdplus_battery_get_property,
};

/*
 * Anchor the counter to a real charge. The PMIC latches the battery
 * voltage at power-on, before any load, so that reading is a true
 * open-circuit voltage and the OCV table converts it honestly. Without
 * it the counter only ever reports charge moved since boot.
 */
static void xdplus_battery_seed(struct xdplus_battery *bat)
{
	struct device *dev = &bat->psy->dev;
	union power_supply_propval c, st;
	int full = bat->info->charge_full_design_uah;
	int mv, cap, ret;

	if (!bat->fg || !bat->ocv || full <= 0)
		return;

	ret = iio_read_channel_processed(bat->ocv, &mv);
	if (ret) {
		dev_info(dev, "no boot OCV, capacity stays voltage based\n");
		return;
	}

	cap = power_supply_batinfo_ocv2cap(bat->info, mv * 1000, 20);
	if (cap < 0)
		return;

	/*
	 * The latch is only as good as the power-on it was taken at: a warm
	 * reset does not refresh it, and a seed that contradicts the charger
	 * is wrong for the whole boot because a full battery moves no charge
	 * for the counter to correct itself with. Live VBAT settles it.
	 */
	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_STATUS,
				       &st) &&
	    st.intval == POWER_SUPPLY_STATUS_FULL && cap < 95) {
		int live = cap, uv = 0;

		if (!xdplus_battery_voltage(bat, &uv))
			live = power_supply_batinfo_ocv2cap(bat->info, uv, 20);
		dev_info(dev, "charger reports full at a %d%% latch (%d mV); seeding %d%% from live %d mV instead\n",
			 cap, mv, live < 0 ? 100 : live, uv / 1000);
		cap = live < 0 ? 100 : live;
	}

	ret = power_supply_get_property(bat->fg,
					POWER_SUPPLY_PROP_CHARGE_COUNTER, &c);
	if (ret)
		return;

	bat->charge_offset_uah = c.intval - (int)div_u64((u64)full * cap, 100);
	bat->coulomb = true;
	dev_info(dev, "seeded at %d%% from a %d mV boot OCV\n", cap, mv);
}

static int xdplus_battery_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = { };
	struct device *dev = &pdev->dev;
	struct xdplus_battery *bat;
	int table_len, ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	/*
	 * Deliberately not "power-supplies": that name makes the core register
	 * this battery as a supplicant of the charger, and the notification
	 * churn between the two starved CPU0 badly enough to stall RCU and
	 * time out every i2c and mmc transfer on the system. A private
	 * property gets the same phandle without the supplicant link.
	 */
	bat->charger = devm_power_supply_get_by_phandle(dev, "gpd,charger");
	if (IS_ERR(bat->charger))
		return dev_err_probe(dev, PTR_ERR(bat->charger),
				     "no charger to read voltage from\n");
	if (!bat->charger)
		return dev_err_probe(dev, -EPROBE_DEFER, "charger not ready\n");

	/* The coulomb counter is optional: without it capacity is voltage only. */
	bat->fg = devm_power_supply_get_by_phandle(dev, "gpd,fuel-gauge");
	if (IS_ERR(bat->fg)) {
		if (PTR_ERR(bat->fg) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(bat->fg),
					     "bad fuel gauge\n");
		bat->fg = NULL;
	} else if (!bat->fg) {
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "fuel gauge not ready\n");
	}

	bat->ocv = devm_iio_channel_get(dev, "batsns_ocv");
	if (IS_ERR(bat->ocv))
		bat->ocv = NULL;

	bat->vbat = devm_iio_channel_get(dev, "batsns");
	if (IS_ERR(bat->vbat)) {
		if (PTR_ERR(bat->vbat) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		bat->vbat = NULL;
		dev_info(dev, "no PMIC battery sense channel, using the charger\n");
	}

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);

	bat->psy = devm_power_supply_register(dev, &xdplus_battery_desc, &cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register battery\n");

	ret = power_supply_get_battery_info(bat->psy, &bat->info);
	if (ret)
		return dev_err_probe(dev, ret, "no monitored-battery info\n");

	if (!power_supply_find_ocv2cap_table(bat->info, 20, &table_len)) {
		power_supply_put_battery_info(bat->psy, bat->info);
		return dev_err_probe(dev, -EINVAL,
				     "battery node has no OCV table\n");
	}

	xdplus_battery_seed(bat);

	platform_set_drvdata(pdev, bat);
	return 0;
}

static void xdplus_battery_remove(struct platform_device *pdev)
{
	struct xdplus_battery *bat = platform_get_drvdata(pdev);

	power_supply_put_battery_info(bat->psy, bat->info);
}

static const struct of_device_id xdplus_battery_of_match[] = {
	{ .compatible = "gpd,xdplus-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, xdplus_battery_of_match);

static struct platform_driver xdplus_battery_driver = {
	.probe = xdplus_battery_probe,
	.remove = xdplus_battery_remove,
	.driver = {
		.name = "xdplus-battery",
		.of_match_table = xdplus_battery_of_match,
	},
};
module_platform_driver(xdplus_battery_driver);

MODULE_DESCRIPTION("GPD XD+ voltage-derived battery gauge");
MODULE_LICENSE("GPL");
