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

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/iio/consumer.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

struct xdplus_battery {
	struct power_supply *psy;
	struct power_supply *charger;
	struct power_supply_battery_info *info;
	struct power_supply *fg;
	struct iio_channel *vbat;
	struct iio_channel *ocv;
	struct mutex lock;	/* the zero moves under the capacity readers */
	int charge_offset_uah;	/* counter reading that means "empty" */
	bool coulomb;
	int saved_cap;		/* level last written to the PMIC, -1 if none */
	unsigned long reanchor_at;	/* jiffies of the last re-anchor */
	ktime_t rest_since;		/* boottime the battery went quiet, 0 if not */
	unsigned long low_at;		/* jiffies of the last read at the empty voltage */
	int low_reads;			/* consecutive reads there, off the charger */
	bool empty;			/* the voltage said empty: 0 % may be reported */
	struct device *dev;
	struct regmap *pmic;
	void __iomem *u2phy;
	struct notifier_block nb;
	struct delayed_work bc12_work;
	bool online;
};

/*
 * The reported level is kept in the spare bits of the RTC's alarm-hour
 * register, where the vendor kernel kept it too: the PMIC holds them through
 * a warm reset, and the RTC driver preserves them when it sets an alarm.
 * Stored as level + 1, so a register nobody wrote reads as "nothing".
 */
#define XDPLUS_RTC_BBPU		0xe000
#define XDPLUS_RTC_BBPU_CBUSY	BIT(6)
#define XDPLUS_RTC_AL_HOU	0xe01c
#define XDPLUS_RTC_SOC		GENMASK(14, 8)
#define XDPLUS_RTC_WRTGR	0xe03c

/* The bootloader's boot_reason values that mean the PMIC stayed powered. */
#define XDPLUS_BR_WDT			3
#define XDPLUS_BR_WDT_BY_PASS_PWK	4
#define XDPLUS_BR_2SEC_REBOOT		6

/*
 * After a cold power-on the saved level wins over the latch unless they are
 * this far apart or the latch says nearly empty, as the vendor gauge had it.
 */
#define XDPLUS_SAVED_TRUST	45
#define XDPLUS_SAVED_LOW	5

/* At rest, how far the counter may drift from the voltage estimate. */
#define XDPLUS_REST_UA		60000
#define XDPLUS_DRIFT_POINTS	10
#define XDPLUS_REANCHOR_GAP	(60 * HZ)
/* Terminal voltage only nears OCV after this long quiet, suspend included. */
#define XDPLUS_REST_MIN		(10 * 60)
/* Empty is the design minimum under load, as the vendor gauge had it. */
#define XDPLUS_EMPTY_READS	2
#define XDPLUS_EMPTY_GAP	(10 * HZ)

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
	POWER_SUPPLY_PROP_CHARGE_FULL,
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
 * Off the charger, the design minimum read twice some seconds apart means
 * empty, whatever the counter says: one load spike must not end the battery.
 */
static bool xdplus_battery_check_empty(struct xdplus_battery *bat)
{
	int uv;

	if (bat->online) {
		bat->low_reads = 0;
		bat->empty = false;
		return false;
	}
	if (bat->empty)
		return true;
	if (xdplus_battery_voltage(bat, &uv) ||
	    uv > bat->info->voltage_min_design_uv) {
		bat->low_reads = 0;
		return false;
	}
	if (bat->low_reads && time_before(jiffies, bat->low_at + XDPLUS_EMPTY_GAP))
		return false;
	bat->low_at = jiffies;
	if (++bat->low_reads < XDPLUS_EMPTY_READS)
		return false;
	bat->empty = true;
	return true;
}

/*
 * Keep the counter inside what it can mean: never past full, never at 100 %
 * before the charger says full, never at 0 % before the voltage says empty.
 * Moving the zero keeps the overshoot from piling up on the far side.
 */
static void xdplus_battery_clip(struct xdplus_battery *bat, int *uah)
{
	int full = bat->info->charge_full_design_uah;
	union power_supply_propval v;
	int hi = full, lo = full / 100;

	if (bat->online &&
	    !power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_STATUS, &v) &&
	    v.intval != POWER_SUPPLY_STATUS_FULL)
		hi = full - full / 100;
	if (bat->empty)
		lo = 0;

	if (*uah > hi) {
		bat->charge_offset_uah += *uah - hi;
		*uah = hi;
	} else if (*uah < lo) {
		bat->charge_offset_uah -= lo - *uah;
		*uah = lo;
	}
}

/*
 * Terminal voltage sits above the cell's open-circuit voltage while current
 * flows, so a voltage estimate is only trusted after a long rest off the
 * charger. The charger's own "full" is trusted outright.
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
	    v.intval == POWER_SUPPLY_STATUS_FULL &&
	    abs(uah - bat->info->charge_full_design_uah) >
	    bat->info->charge_full_design_uah / 100) {
		xdplus_battery_reanchor(bat, 100, uah, "charger reports full");
		return;
	}

	if (xdplus_battery_check_empty(bat)) {
		if (coulomb > 0)
			xdplus_battery_reanchor(bat, 0, uah, "empty by voltage");
		return;
	}

	if (!bat->fg || power_supply_get_property(bat->fg,
						  POWER_SUPPLY_PROP_CURRENT_NOW,
						  &v))
		return;
	ua = v.intval < 0 ? -v.intval : v.intval;
	if (ua > XDPLUS_REST_UA || bat->online) {
		bat->rest_since = 0;
		return;
	}
	if (!bat->rest_since)
		bat->rest_since = ktime_get_boottime();
	if (ktime_ms_delta(ktime_get_boottime(), bat->rest_since) <
	    XDPLUS_REST_MIN * MSEC_PER_SEC)
		return;

	if (xdplus_battery_capacity(bat, &rest_cap))
		return;
	if (abs(rest_cap - coulomb) <= XDPLUS_DRIFT_POINTS)
		return;

	xdplus_battery_reanchor(bat, rest_cap, uah, "at rest, counter adrift");
}

static void xdplus_battery_save(struct xdplus_battery *bat, int cap)
{
	unsigned int busy;

	if (!bat->pmic || cap == bat->saved_cap)
		return;

	if (regmap_update_bits(bat->pmic, XDPLUS_RTC_AL_HOU, XDPLUS_RTC_SOC,
			       FIELD_PREP(XDPLUS_RTC_SOC, cap + 1)) ||
	    regmap_write(bat->pmic, XDPLUS_RTC_WRTGR, 1))
		return;
	regmap_read_poll_timeout(bat->pmic, XDPLUS_RTC_BBPU, busy,
				 !(busy & XDPLUS_RTC_BBPU_CBUSY), 100, 10000);
	bat->saved_cap = cap;
}

static int xdplus_battery_saved(struct xdplus_battery *bat)
{
	unsigned int val;

	if (!bat->pmic || regmap_read(bat->pmic, XDPLUS_RTC_AL_HOU, &val))
		return -ENODATA;

	val = FIELD_GET(XDPLUS_RTC_SOC, val);
	if (val < 1 || val > 101)
		return -ENODATA;
	return val - 1;
}

static bool xdplus_battery_charger_online(struct xdplus_battery *bat)
{
	union power_supply_propval v;

	return !power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_ONLINE,
					  &v) && v.intval;
}

static bool xdplus_battery_warm_reset(void)
{
	const char *p = strstr(saved_command_line, "boot_reason=");
	int reason;

	if (!p || sscanf(p, "boot_reason=%d", &reason) != 1)
		return false;
	return reason == XDPLUS_BR_WDT ||
	       reason == XDPLUS_BR_WDT_BY_PASS_PWK ||
	       reason == XDPLUS_BR_2SEC_REBOOT;
}

static int xdplus_battery_capacity_now(struct xdplus_battery *bat, int *capacity)
{
	int full = bat->info->charge_full_design_uah;
	int uah, ret;

	if (!bat->coulomb || full <= 0)
		return xdplus_battery_capacity(bat, capacity);

	guard(mutex)(&bat->lock);
	ret = xdplus_battery_charge(bat, &uah);
	if (ret)
		return xdplus_battery_capacity(bat, capacity);

	*capacity = clamp(DIV_ROUND_CLOSEST(uah / 100, full / 10000), 0, 100);
	xdplus_battery_check_anchor(bat, *capacity, uah);

	/* An anchor moved the zero: read the counter against it again. */
	ret = xdplus_battery_charge(bat, &uah);
	if (ret)
		return ret;
	xdplus_battery_clip(bat, &uah);
	*capacity = clamp(DIV_ROUND_CLOSEST(uah / 100, full / 10000), 0, 100);

	xdplus_battery_save(bat, *capacity);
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
		ret = xdplus_battery_charge(bat, &val->intval);
		if (!ret && bat->coulomb)
			val->intval = clamp(val->intval, 0,
					    bat->info->charge_full_design_uah);
		return ret;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = bat->info->charge_full_design_uah;
		return 0;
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

/*
 * Charger-type detection. The bq25892 has no D+/D- detector of its own (its
 * PSEL pin is strapped for 500 mA), so the PMIC's BC1.1 block does it, as on
 * the vendor kernel, with the USB PHY's switch routing D+/D- to that block.
 * Data contact detection is skipped: the gadget's D+ pull-up makes a host
 * look like a dumb charger. Anything not echoing D- stays at 500 mA.
 */
#define MT6397_CHR_CON18		0x0024
#define  BC11_CMP_OUT			BIT(7)
#define  BC11_VSRC_EN			GENMASK(3, 2)
#define  BC11_RST			BIT(1)
#define  BC11_BB_CTRL			BIT(0)
#define MT6397_CHR_CON19		0x0026
#define  BC11_BIAS_EN			BIT(8)
#define  BC11_IPU_EN			GENMASK(7, 6)
#define  BC11_IPD_EN			GENMASK(5, 4)
#define  BC11_CMP_EN			GENMASK(3, 2)
#define  BC11_VREF_VTH			GENMASK(1, 0)
#define U2PHY_ACR6			0x018
#define  U2PHY_BC11_SW_EN		BIT(23)

#define XDPLUS_BC12_DELAY		msecs_to_jiffies(300)

enum { XDPLUS_SDP, XDPLUS_CDP, XDPLUS_DCP };

static void xdplus_bc12_con19(struct xdplus_battery *bat, u32 val)
{
	regmap_update_bits(bat->pmic, MT6397_CHR_CON19,
			   BC11_IPU_EN | BC11_IPD_EN | BC11_CMP_EN | BC11_VREF_VTH,
			   val);
}

static bool xdplus_bc12_sample(struct xdplus_battery *bat)
{
	u32 val = 0;

	msleep(80);
	regmap_read(bat->pmic, MT6397_CHR_CON18, &val);
	return val & BC11_CMP_OUT;
}

static int xdplus_bc12_detect(struct xdplus_battery *bat)
{
	bool primary, secondary = false;
	u32 acr6;

	acr6 = readl(bat->u2phy + U2PHY_ACR6);
	writel(acr6 | U2PHY_BC11_SW_EN, bat->u2phy + U2PHY_ACR6);
	udelay(1);

	regmap_update_bits(bat->pmic, MT6397_CHR_CON19, BC11_BIAS_EN,
			   BC11_BIAS_EN);
	xdplus_bc12_con19(bat, 0);
	regmap_update_bits(bat->pmic, MT6397_CHR_CON18,
			   BC11_VSRC_EN | BC11_RST | BC11_BB_CTRL,
			   BC11_RST | BC11_BB_CTRL);
	msleep(50);

	/* Primary: source on D+, does D- follow? */
	regmap_update_bits(bat->pmic, MT6397_CHR_CON18, BC11_VSRC_EN,
			   FIELD_PREP(BC11_VSRC_EN, 2));
	xdplus_bc12_con19(bat, FIELD_PREP(BC11_IPD_EN, 1) |
			       FIELD_PREP(BC11_CMP_EN, 1));
	primary = xdplus_bc12_sample(bat);
	regmap_update_bits(bat->pmic, MT6397_CHR_CON18, BC11_VSRC_EN, 0);
	xdplus_bc12_con19(bat, 0);

	/* Secondary: a DCP shorts D+ to D-, a CDP does not. */
	if (primary) {
		xdplus_bc12_con19(bat, FIELD_PREP(BC11_IPU_EN, 2) |
				       FIELD_PREP(BC11_CMP_EN, 1) |
				       FIELD_PREP(BC11_VREF_VTH, 1));
		secondary = xdplus_bc12_sample(bat);
		xdplus_bc12_con19(bat, 0);
	}

	regmap_update_bits(bat->pmic, MT6397_CHR_CON19, BC11_BIAS_EN, 0);
	writel(readl(bat->u2phy + U2PHY_ACR6) & ~U2PHY_BC11_SW_EN,
	       bat->u2phy + U2PHY_ACR6);
	udelay(1);

	if (!primary)
		return XDPLUS_SDP;
	return secondary ? XDPLUS_DCP : XDPLUS_CDP;
}

static void xdplus_bc12_work(struct work_struct *work)
{
	static const char * const names[] = { "SDP", "CDP", "DCP" };
	static const int limits_ua[] = { 500000, 1500000, 2000000 };
	struct xdplus_battery *bat = container_of(to_delayed_work(work),
						  struct xdplus_battery,
						  bc12_work);
	union power_supply_propval v;
	int type;

	if (power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_ONLINE,
				      &v))
		return;
	if (!v.intval || bat->online) {
		bat->online = v.intval;
		return;
	}
	bat->online = true;

	type = xdplus_bc12_detect(bat);
	v.intval = limits_ua[type];
	power_supply_set_property(bat->charger,
				  POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &v);
	dev_info(bat->dev, "charger type %s, input limit %d mA\n",
		 names[type], limits_ua[type] / 1000);
}

/* Called in atomic context: only queue the check. */
static int xdplus_bc12_notify(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct xdplus_battery *bat = container_of(nb, struct xdplus_battery, nb);

	if (data == bat->charger)
		mod_delayed_work(system_wq, &bat->bc12_work, XDPLUS_BC12_DELAY);
	return NOTIFY_OK;
}

static void xdplus_bc12_stop(void *data)
{
	struct xdplus_battery *bat = data;

	power_supply_unreg_notifier(&bat->nb);
	cancel_delayed_work_sync(&bat->bc12_work);
	iounmap(bat->u2phy);
}

static int xdplus_bc12_init(struct xdplus_battery *bat, struct device *dev)
{
	struct device_node *np;
	struct platform_device *pmic;

	np = of_parse_phandle(dev->of_node, "gpd,pmic", 0);
	if (!np)
		return 0;
	pmic = of_find_device_by_node(np);
	of_node_put(np);
	if (!pmic)
		return -EPROBE_DEFER;
	bat->pmic = dev_get_regmap(pmic->dev.parent, NULL);
	put_device(&pmic->dev);
	if (!bat->pmic)
		return -EPROBE_DEFER;

	np = of_parse_phandle(dev->of_node, "gpd,usb-phy", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "gpd,pmic without gpd,usb-phy\n");
	bat->u2phy = of_iomap(np, 0);
	of_node_put(np);
	if (!bat->u2phy)
		return -ENOMEM;

	bat->dev = dev;
	INIT_DELAYED_WORK(&bat->bc12_work, xdplus_bc12_work);
	bat->nb.notifier_call = xdplus_bc12_notify;
	power_supply_reg_notifier(&bat->nb);
	schedule_delayed_work(&bat->bc12_work, 0);
	return devm_add_action_or_reset(dev, xdplus_bc12_stop, bat);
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
	int mv, cap, saved, ret;
	const char *from = "boot OCV";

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
	 * A warm reset leaves the latch at whatever the last power-on saw,
	 * so the level reported just before the reset is the better seed.
	 */
	saved = xdplus_battery_saved(bat);
	if (saved >= 0 && xdplus_battery_warm_reset()) {
		dev_info(dev, "warm reset: last reported %d%%, power-on latch says %d%%\n",
			 saved, cap);
		cap = saved;
		from = "boot OCV, level kept over the reset";
	} else if (saved > 0 && abs(saved - cap) <= XDPLUS_SAVED_TRUST &&
		   (cap > XDPLUS_SAVED_LOW || xdplus_battery_charger_online(bat))) {
		/*
		 * A cold power-on latches a cell still sagging from its last
		 * load, low by many points on the flat middle of the curve.
		 */
		dev_info(dev, "power-on: last reported %d%%, power-on latch says %d%%\n",
			 saved, cap);
		cap = saved;
		from = "boot OCV, saved level kept";
	}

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
	dev_info(dev, "seeded at %d%%, %d mV %s\n", cap, mv, from);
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
	ret = devm_mutex_init(dev, &bat->lock);
	if (ret)
		return ret;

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

	ret = xdplus_bc12_init(bat, dev);
	if (ret)
		return ret;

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

	bat->saved_cap = -1;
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
