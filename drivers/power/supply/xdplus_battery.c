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

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

struct xdplus_battery {
	struct power_supply *psy;
	struct power_supply *charger;
	struct power_supply_battery_info *info;
};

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
};

/* Pass a property straight through from the charger. */
static int xdplus_battery_from_charger(struct xdplus_battery *bat,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	return power_supply_get_property(bat->charger, psp, val);
}

static int xdplus_battery_capacity(struct xdplus_battery *bat, int *capacity)
{
	union power_supply_propval v, t;
	int temp = 20, ret;

	ret = power_supply_get_property(bat->charger,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &v);
	if (ret)
		return ret;

	if (!power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_TEMP, &t))
		temp = t.intval / 10;

	ret = power_supply_batinfo_ocv2cap(bat->info, v.intval, temp);
	if (ret < 0)
		return ret;

	*capacity = ret;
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
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_TEMP:
		return xdplus_battery_from_charger(bat, psp, val);
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = xdplus_battery_capacity(bat, &val->intval);
		return ret;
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
	dev_info(dev, "xdbat: probe enter\n");
	bat->charger = devm_power_supply_get_by_phandle(dev, "gpd,charger");
	if (IS_ERR(bat->charger))
		return dev_err_probe(dev, PTR_ERR(bat->charger),
				     "no charger to read voltage from\n");
	if (!bat->charger)
		return dev_err_probe(dev, -EPROBE_DEFER, "charger not ready\n");

	dev_info(dev, "xdbat: charger ok\n");
	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);

	bat->psy = devm_power_supply_register(dev, &xdplus_battery_desc, &cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register battery\n");

	dev_info(dev, "xdbat: psy registered\n");
	ret = power_supply_get_battery_info(bat->psy, &bat->info);
	if (ret)
		return dev_err_probe(dev, ret, "no monitored-battery info\n");

	if (!power_supply_find_ocv2cap_table(bat->info, 20, &table_len)) {
		power_supply_put_battery_info(bat->psy, bat->info);
		return dev_err_probe(dev, -EINVAL,
				     "battery node has no OCV table\n");
	}

	dev_info(dev, "xdbat: probe done\n");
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
