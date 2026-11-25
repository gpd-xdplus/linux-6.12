// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery gauge for the GPD XD+: MediaTek's own MT8173 fuel gauge.
 *
 * The level comes from the vendor kernel's HW_FG algorithm with this board's
 * battery data (mtkfg_*, extracted from the vendor 3.18 driver and kept
 * identical to a host replay harness): the PMIC coulomb counter against a
 * depth of discharge seeded at boot from the RTC-saved level or an OCV
 * estimate, the vendor's UI-level tracking, and the level saved to the RTC
 * spare bits every 10 s. This file is the hardware side the algorithm expects
 * (struct mtkfg_hal), the 10 s thread, charger-type detection (the PMIC's
 * BC1.1 block) and the power_supply the rest of the system reads.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/iio/consumer.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "mt6397_fgadc.h"
#include "mtkfg_core.h"

#define MT6397_CHR_CON0			0x0000
#define  RGS_CHRDET			BIT(5)
/* AUXADC_ADC20: the switching-charger power-on VBAT latch, trimmed. */
#define MT6397_AUXADC_ADC20		0x053c
#define  ADC20_OUT			GENMASK(9, 0)
#define XDPLUS_RTC_BASE			0xe000
#define XDPLUS_RTC_BBPU			0xe000
#define  XDPLUS_RTC_BBPU_CBUSY		BIT(6)
#define XDPLUS_RTC_WRTGR		0xe03c

/* The vendor's PMIC_IMM_GetOneChannelValue() channels and dividers. */
enum { ADC_VSENSE, ADC_ISENSE, ADC_VCDT, ADC_BATON, ADC_NUM };
static const char * const xdplus_adc_names[ADC_NUM] = {
	"batsns", "isense", "vcdt", "baton",
};
static const int xdplus_adc_r[ADC_NUM] = {
	4, 4, ((330 + 39) * 100) / 39, 1,
};

#define XDPLUS_TICK			msecs_to_jiffies(1000)

struct xdplus_battery {
	struct power_supply *psy;
	struct power_supply *charger;
	struct power_supply *fg;
	struct power_supply_battery_info *info;
	struct iio_channel *adc[ADC_NUM];
	struct mutex lock;		/* the gauge core is not reentrant */
	struct device *dev;
	struct regmap *pmic;
	void __iomem *u2phy;
	struct notifier_block nb;
	struct delayed_work bc12_work;
	struct delayed_work gauge_work;
	struct work_struct chrdet_work;
	bool online;
	int chr_type;
	bool chrdet;
	int ichg_ua;			/* charge current to restore */
	const struct mt_battery_charging_custom_data *chg_data;
	bool chg_off;
	bool started;
};

/* ---- the hardware side of the vendor gauge -------------------------- */

static void xdplus_fg_hw_init(void *ctx)
{
	struct xdplus_battery *bat = ctx;

	/* The block is already on (mt6397_fgadc probe); reset it as the vendor does. */
	mt6397_fgadc_vendor_cmd(bat->fg, 0x7100);
}

static void xdplus_fg_cmd(void *ctx, u16 cmd)
{
	struct xdplus_battery *bat = ctx;

	mt6397_fgadc_vendor_cmd(bat->fg, cmd);
}

static bool xdplus_fg_latch_read(void *ctx, u16 cmd, struct mtkfg_fg_regs *regs)
{
	struct xdplus_battery *bat = ctx;
	u16 r[4] = { };
	int ret;

	ret = mt6397_fgadc_vendor_latch(bat->fg, cmd, r);
	regs->fg_current_out = r[0];
	regs->fg_car_35_32 = r[1];
	regs->fg_car_31_16 = r[2];
	regs->fg_car_15_00 = r[3];
	return ret == 0;
}

static u32 xdplus_hw_ocv_raw(void *ctx)
{
	struct xdplus_battery *bat = ctx;
	unsigned int val = 0;

	regmap_read(bat->pmic, MT6397_AUXADC_ADC20, &val);
	return FIELD_GET(ADC20_OUT, val);
}

/* Mean of @times raw samples, then the vendor's per-channel scaling. */
static s32 xdplus_auxadc_mv(void *ctx, int channel, int times)
{
	struct xdplus_battery *bat = ctx;
	int i, raw, n = 0;
	s64 sum = 0;

	if (channel < 0 || channel >= ADC_NUM || !bat->adc[channel])
		return 0;
	if (times < 1)
		times = 1;
	for (i = 0; i < times; i++) {
		if (iio_read_channel_raw(bat->adc[channel], &raw) < 0)
			continue;
		sum += raw;
		n++;
	}
	if (!n)
		return 0;
	return div_s64(sum, n) * xdplus_adc_r[channel] * 1200 / 1024;
}

static u16 xdplus_rtc_read(void *ctx, u16 reg)
{
	struct xdplus_battery *bat = ctx;
	unsigned int val = 0;

	regmap_read(bat->pmic, XDPLUS_RTC_BASE + reg, &val);
	return val;
}

static void xdplus_rtc_write(void *ctx, u16 reg, u16 val)
{
	struct xdplus_battery *bat = ctx;

	regmap_write(bat->pmic, XDPLUS_RTC_BASE + reg, val);
}

static void xdplus_rtc_write_trigger(void *ctx)
{
	struct xdplus_battery *bat = ctx;
	unsigned int busy;

	regmap_write(bat->pmic, XDPLUS_RTC_WRTGR, 1);
	regmap_read_poll_timeout(bat->pmic, XDPLUS_RTC_BBPU, busy,
				 !(busy & XDPLUS_RTC_BBPU_CBUSY), 100, 10000);
}

/*
 * VBUS present, as the vendor read it (true in Hi-Z with the cable in), unless
 * it is our own OTG boost: the charger then reports no power-good input.
 */
static bool xdplus_chr_detect(void *ctx)
{
	struct xdplus_battery *bat = ctx;
	union power_supply_propval v;
	unsigned int val = 0;

	regmap_read(bat->pmic, MT6397_CHR_CON0, &val);
	if (!(val & RGS_CHRDET))
		return false;
	if (bat->charger &&
	    !power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_ONLINE, &v))
		return v.intval;
	return true;
}

static bool xdplus_chr_charging_done(void *ctx)
{
	struct xdplus_battery *bat = ctx;
	union power_supply_propval v;

	return !power_supply_get_property(bat->charger, POWER_SUPPLY_PROP_STATUS, &v) &&
	       v.intval == POWER_SUPPLY_STATUS_FULL;
}

static int xdplus_chr_type(void *ctx)
{
	struct xdplus_battery *bat = ctx;

	return xdplus_chr_detect(ctx) ? bat->chr_type : CHARGER_UNKNOWN;
}

static int xdplus_chr_battery_status(void *ctx)
{
	return 0;
}

static bool xdplus_chr_is_pcm_timer_trigger(void *ctx)
{
	return false;
}

/* Charging off is a zero charge current: the system stays on USB power. */
static void xdplus_chr_enable(void *ctx, bool en)
{
	struct xdplus_battery *bat = ctx;
	union power_supply_propval v = { .intval = en ? bat->ichg_ua : 0 };

	if (bat->chg_off == !en)
		return;
	if (!power_supply_set_property(bat->charger,
				       POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &v))
		bat->chg_off = !en;
}

/* Power path off is Hi-Z: the battery carries the system (boot OCV estimate). */
static void xdplus_chr_enable_power_path(void *ctx, bool en)
{
	struct xdplus_battery *bat = ctx;
	union power_supply_propval v = { .intval = en };

	power_supply_set_property(bat->charger, POWER_SUPPLY_PROP_ONLINE, &v);
}

static bool xdplus_usb_is_device(void *ctx)
{
	return true;
}

static int xdplus_cmdline_int(const char *key, int def)
{
	const char *p = strstr(saved_command_line, key);
	int v;

	if (!p || sscanf(p + strlen(key), "%d", &v) != 1)
		return def;
	return v;
}

static int xdplus_get_boot_reason(void *ctx)
{
	return xdplus_cmdline_int("boot_reason=", 0);
}

static int xdplus_get_boot_mode(void *ctx)
{
	if (strstr(saved_command_line, "androidboot.mode=charger"))
		return KERNEL_POWER_OFF_CHARGING_BOOT;
	return NORMAL_BOOT;
}

static void xdplus_msleep(void *ctx, unsigned int ms)
{
	msleep(ms);
}

static long xdplus_boottime_s(void *ctx)
{
	return ktime_get_boottime_seconds();
}

static void xdplus_power_off(void *ctx, bool reset)
{
	if (reset)
		orderly_reboot();
	else
		orderly_poweroff(true);
}

static void xdplus_log(void *ctx, int level, const char *fmt, ...)
{
	struct xdplus_battery *bat = ctx;
	char buf[192];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (level == BAT_LOG_ERROR)
		dev_warn(bat->dev, "%s", buf);
	else
		dev_dbg(bat->dev, "%s", buf);
}

static struct mtkfg_hal xdplus_hal = {
	.fg_hw_init = xdplus_fg_hw_init,
	.fg_cmd = xdplus_fg_cmd,
	.fg_latch_read = xdplus_fg_latch_read,
	.hw_ocv_raw = xdplus_hw_ocv_raw,
	.auxadc_mv = xdplus_auxadc_mv,
	.rtc_read = xdplus_rtc_read,
	.rtc_write = xdplus_rtc_write,
	.rtc_write_trigger = xdplus_rtc_write_trigger,
	.chr_detect = xdplus_chr_detect,
	.chr_charging_done = xdplus_chr_charging_done,
	.chr_type = xdplus_chr_type,
	.chr_battery_status = xdplus_chr_battery_status,
	.chr_is_pcm_timer_trigger = xdplus_chr_is_pcm_timer_trigger,
	.chr_enable = xdplus_chr_enable,
	.chr_enable_power_path = xdplus_chr_enable_power_path,
	.usb_is_device = xdplus_usb_is_device,
	.get_boot_reason = xdplus_get_boot_reason,
	.get_boot_mode = xdplus_get_boot_mode,
	.msleep = xdplus_msleep,
	.boottime_s = xdplus_boottime_s,
	.power_off = xdplus_power_off,
	.log = xdplus_log,
};

static long xdplus_now_ms(void)
{
	return ktime_to_ms(ktime_get_boottime());
}

static void xdplus_observer(void *octx, long t_ms, char why)
{
	struct xdplus_battery *bat = octx;

	if (bat->psy)
		power_supply_changed(bat->psy);
}

static void xdplus_gauge_work(struct work_struct *work)
{
	struct xdplus_battery *bat = container_of(to_delayed_work(work),
						  struct xdplus_battery, gauge_work);

	scoped_guard(mutex, &bat->lock)
		mtkfg_periodic(xdplus_now_ms());
	queue_delayed_work(system_freezable_power_efficient_wq, &bat->gauge_work,
			   XDPLUS_TICK);
}

/* The vendor's charger-detect interrupt: VBUS came or went. */
static void xdplus_chrdet_work(struct work_struct *work)
{
	struct xdplus_battery *bat = container_of(work, struct xdplus_battery,
						  chrdet_work);
	bool now;

	/* The notifier is live before the gauge: probe queues one check after it. */
	if (!READ_ONCE(bat->started))
		return;
	now = xdplus_chr_detect(bat);
	if (now == bat->chrdet)
		return;
	bat->chrdet = now;
	scoped_guard(mutex, &bat->lock)
		mtkfg_chrdet_irq();
}

/* The gauge's state, read-only, for checking it against the host replay. */
static int xdplus_state_show(struct seq_file *m, void *unused)
{
	struct xdplus_battery *bat = dev_get_drvdata(m->private);
	struct mtkfg_state *st;

	st = kmalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;
	scoped_guard(mutex, &bat->lock)
		mtkfg_get_state(st);
	seq_printf(m, "ui_soc %d soc_by_c %d soc_by_v %d dod0 %d dod1 %d columb_mah %d\n",
		   st->BMT_status.UI_SOC, st->gFG_capacity_by_c, st->gFG_capacity_by_v,
		   st->gFG_DOD0, st->gFG_DOD1, st->gFG_columb);
	seq_printf(m, "current_0.1ma %d charging %d vbat_mv %d ocv_mv %d qmax_mah %d\n",
		   st->gFG_current, st->gFG_Is_Charging, st->BMT_status.bat_vol,
		   st->gFG_voltage, st->gFG_BATT_CAPACITY_aging);
	seq_printf(m, "boot hw_ocv %d hw_soc %d sw_soc %d rtc_soc %d rtc_now %d resets %d\n",
		   st->g_hw_ocv_debug, st->g_hw_soc_debug, st->g_sw_soc_debug,
		   st->g_rtc_soc_debug, st->rtc_spare, st->reset_count);
	seq_printf(m, "status %d charger_exist %d bat_full %d charging_state 0x%x temp_c %d\n",
		   st->BAT_STATUS, st->BMT_status.charger_exist, st->BMT_status.bat_full,
		   st->BMT_status.bat_charging_state, st->BMT_status.temperature);
	kfree(st);
	return 0;
}

/* Writing 1 forgets the saved level: the next boot seeds from the voltage. */
static ssize_t xdplus_forget_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct xdplus_battery *bat = file->private_data;
	bool yes;
	u16 v;

	if (kstrtobool_from_user(buf, count, &yes))
		return -EINVAL;
	if (yes) {
		guard(mutex)(&bat->lock);
		v = xdplus_rtc_read(bat, MTKFG_RTC_AL_HOU) & ~GENMASK(14, 8);
		xdplus_rtc_write(bat, MTKFG_RTC_AL_HOU, v);
		xdplus_rtc_write_trigger(bat);
	}
	return count;
}

static const struct file_operations xdplus_forget_fops = {
	.open = simple_open,
	.write = xdplus_forget_write,
};

/* ---- power_supply ---------------------------------------------------- */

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

static int xdplus_status(int s)
{
	switch (s) {
	case MTKFG_PS_STATUS_CHARGING:
		return POWER_SUPPLY_STATUS_CHARGING;
	case MTKFG_PS_STATUS_DISCHARGING:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	case MTKFG_PS_STATUS_NOT_CHARGING:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case MTKFG_PS_STATUS_FULL:
		return POWER_SUPPLY_STATUS_FULL;
	default:
		return POWER_SUPPLY_STATUS_UNKNOWN;
	}
}

static int xdplus_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct xdplus_battery *bat = power_supply_get_drvdata(psy);
	struct mtkfg_state *st;
	int cap, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_HEALTH:
		/* The charger's own health first; temperature from the battery's NTC. */
		ret = power_supply_get_property(bat->charger, psp, val);
		if (ret || val->intval != POWER_SUPPLY_HEALTH_GOOD)
			return ret;
		break;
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
		break;
	}

	st = kmalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;
	scoped_guard(mutex, &bat->lock)
		mtkfg_get_state(st);
	cap = clamp(st->BMT_status.UI_SOC, 0, 100);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = xdplus_status(st->BAT_STATUS);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = cap;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* The gauge's NTC reading; the charger's TS input has no thermistor. */
		val->intval = st->BMT_status.temperature * 10;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		/* The vendor's charge limits, the ones its charging state machine applies. */
		if (st->BMT_status.temperature >= bat->chg_data->max_charge_temperature)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (st->BMT_status.temperature < bat->chg_data->min_charge_temperature)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = st->BMT_status.bat_vol * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* 0.1 mA magnitude, sign apart; positive is charging. */
		val->intval = st->gFG_current * 100 * (st->gFG_Is_Charging ? 1 : -1);
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = cap * (st->gFG_BATT_CAPACITY_aging * 1000 / 100);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = st->gFG_BATT_CAPACITY_aging * 1000;
		break;
	default:
		kfree(st);
		return -EINVAL;
	}
	kfree(st);
	return 0;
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
		if (!v.intval)
			bat->chr_type = CHARGER_UNKNOWN;
		return;
	}
	bat->online = true;

	type = xdplus_bc12_detect(bat);
	bat->chr_type = (int[]){ STANDARD_HOST, CHARGING_HOST, STANDARD_CHARGER }[type];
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

	if (data == bat->charger) {
		mod_delayed_work(system_wq, &bat->bc12_work, XDPLUS_BC12_DELAY);
		queue_work(system_freezable_wq, &bat->chrdet_work);
	}
	return NOTIFY_OK;
}

static void xdplus_bc12_stop(void *data)
{
	struct xdplus_battery *bat = data;

	power_supply_unreg_notifier(&bat->nb);
	cancel_delayed_work_sync(&bat->bc12_work);
	cancel_work_sync(&bat->chrdet_work);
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
	INIT_WORK(&bat->chrdet_work, xdplus_chrdet_work);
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

static int xdplus_battery_suspend(struct device *dev)
{
	struct xdplus_battery *bat = dev_get_drvdata(dev);

	if (!bat->started)
		return 0;
	cancel_delayed_work_sync(&bat->gauge_work);
	scoped_guard(mutex, &bat->lock)
		mtkfg_suspend(xdplus_now_ms());
	return 0;
}

static int xdplus_battery_resume(struct device *dev)
{
	struct xdplus_battery *bat = dev_get_drvdata(dev);

	if (!bat->started)
		return 0;
	scoped_guard(mutex, &bat->lock)
		mtkfg_resume(xdplus_now_ms());
	queue_delayed_work(system_freezable_power_efficient_wq, &bat->gauge_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(xdplus_battery_pm, xdplus_battery_suspend,
				xdplus_battery_resume);

static void xdplus_gauge_stop(void *data)
{
	struct xdplus_battery *bat = data;

	bat->started = false;
	cancel_delayed_work_sync(&bat->gauge_work);
	cancel_work_sync(&bat->chrdet_work);
}

static int xdplus_battery_probe(struct platform_device *pdev)
{
	struct mt_battery_meter_custom_data *meter;
	struct mt_battery_charging_custom_data *charging;
	struct power_supply_config cfg = { };
	struct device *dev = &pdev->dev;
	union power_supply_propval v;
	struct xdplus_battery *bat;
	int i, ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;
	ret = devm_mutex_init(dev, &bat->lock);
	if (ret)
		return ret;
	bat->dev = dev;
	platform_set_drvdata(pdev, bat);

	/*
	 * Deliberately not "power-supplies": that name makes the core register
	 * this battery as a supplicant of the charger, and the notification
	 * churn between the two starved CPU0 badly enough to stall RCU and
	 * time out every i2c and mmc transfer on the system. A private
	 * property gets the same phandle without the supplicant link.
	 */
	bat->charger = devm_power_supply_get_by_phandle(dev, "gpd,charger");
	if (IS_ERR(bat->charger))
		return dev_err_probe(dev, PTR_ERR(bat->charger), "no charger\n");
	if (!bat->charger)
		return dev_err_probe(dev, -EPROBE_DEFER, "charger not ready\n");

	bat->fg = devm_power_supply_get_by_phandle(dev, "gpd,fuel-gauge");
	if (IS_ERR_OR_NULL(bat->fg))
		return dev_err_probe(dev, bat->fg ? PTR_ERR(bat->fg) : -EPROBE_DEFER,
				     "no coulomb counter\n");

	for (i = 0; i < ADC_NUM; i++) {
		bat->adc[i] = devm_iio_channel_get(dev, xdplus_adc_names[i]);
		if (IS_ERR(bat->adc[i]))
			return dev_err_probe(dev, PTR_ERR(bat->adc[i]),
					     "no %s channel\n", xdplus_adc_names[i]);
	}

	bat->chr_type = CHARGER_UNKNOWN;
	ret = xdplus_bc12_init(bat, dev);
	if (ret)
		return ret;
	if (!bat->pmic)
		return dev_err_probe(dev, -EINVAL, "no gpd,pmic\n");

	if (power_supply_get_property(bat->charger,
				      POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &v) ||
	    v.intval <= 0)
		v.intval = 1984000;
	bat->ichg_ua = v.intval;
	bat->chrdet = xdplus_chr_detect(bat);

	INIT_DEFERRABLE_WORK(&bat->gauge_work, xdplus_gauge_work);
	ret = devm_add_action_or_reset(dev, xdplus_gauge_stop, bat);
	if (ret)
		return ret;

	/* The first pass sets the level, so nothing reads -1 as empty. */
	xdplus_hal.ctx = bat;
	mtkfg_p1v1_data(&meter, &charging);
	bat->chg_data = charging;
	scoped_guard(mutex, &bat->lock) {
		mtkfg_set_observer(xdplus_observer, bat);
		mtkfg_probe(&xdplus_hal, meter, charging);
		mtkfg_start(xdplus_now_ms());
	}
	WRITE_ONCE(bat->started, true);
	queue_work(system_freezable_wq, &bat->chrdet_work);

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);
	bat->psy = devm_power_supply_register(dev, &xdplus_battery_desc, &cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register battery\n");

	ret = power_supply_get_battery_info(bat->psy, &bat->info);
	if (ret)
		return dev_err_probe(dev, ret, "no monitored-battery info\n");

	debugfs_create_devm_seqfile(dev, "xdplus-battery-state", NULL, xdplus_state_show);
	debugfs_create_file("xdplus-battery-forget", 0200, NULL, bat, &xdplus_forget_fops);
	queue_delayed_work(system_freezable_power_efficient_wq, &bat->gauge_work,
			   XDPLUS_TICK);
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
		.pm = pm_sleep_ptr(&xdplus_battery_pm),
	},
};
module_platform_driver(xdplus_battery_driver);

MODULE_DESCRIPTION("GPD XD+ battery gauge (MediaTek HW_FG)");
MODULE_LICENSE("GPL");
