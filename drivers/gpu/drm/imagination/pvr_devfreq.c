// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * GPU utilisation from the firmware's own counters, and a devfreq device that
 * reports it with the core clock.
 *
 * The firmware stamps its idle/active/blocked transitions in OS time, which it
 * derives from ROGUE_CR_TIMER through the timer correlation the host writes in
 * the GPU utilisation buffer; without one every period reads zero. The host
 * writes one before each firmware start and refreshes it while powered, and
 * closes the open period itself while the GPU is off.
 *
 * With an OPP table in the device tree the devfreq device scales the core
 * clock (and its supply) on that load, and is a cooling device. Without one it
 * has a single step at the current clock and only reports.
 */

#include "pvr_ccb.h"
#include "pvr_devfreq.h"
#include "pvr_device.h"
#include "pvr_fw.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_rogue_fwif.h"

#include <drm/drm_drv.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/pm_runtime.h>

#define UTIL_TIME(word) ((word) & ~(u64)PVR_FWIF_GPU_UTIL_STATE_MASK)
#define UTIL_STATE(word) ((word) & PVR_FWIF_GPU_UTIL_STATE_MASK)

/* Refresh well inside the ~5 h a CR delta stays in range for. */
#define TIME_CORR_REFRESH_NS (60 * NSEC_PER_SEC)
#define LOAD_MIN_WINDOW_NS (100 * NSEC_PER_MSEC)

#define SCALING_POLL_MS 20
/* A lull this short does not lower the step: the next burst would start slow. */
#define SCALING_DOWN_HOLD_NS (300 * NSEC_PER_MSEC)
/* Off this long is idle, not the gap between two frames of a light load. */
#define SCALING_BOOST_MIN_OFF_NS NSEC_PER_SEC
/* Half the frame time stays free: a vsync-paced app must not miss on a low step. */
#define SCALING_UP_THRESHOLD 50
#define SCALING_DOWN_DIFFERENTIAL 10

static u64 pvr_util_cr_timer(struct pvr_device *pvr_dev)
{
	u64 t = pvr_cr_read64(pvr_dev, ROGUE_CR_TIMER);

	/* Bit 63 mirrors bit 31: a mismatch means the low word wrapped mid-read. */
	if ((t ^ (t << 32)) & ROGUE_CR_TIMER_BIT31_EN)
		t = pvr_cr_read64(pvr_dev, ROGUE_CR_TIMER);

	return t & ~ROGUE_CR_TIMER_VALUE_CLRMSK;
}

/**
 * pvr_util_time_corr() - Write a timer correlation for the firmware
 * @pvr_dev: Target PowerVR device; the GPU must be powered.
 */
void pvr_util_time_corr(struct pvr_device *pvr_dev)
{
	struct rogue_fwif_gpu_util_fwcb *cb = pvr_dev->fw_dev.gpu_util_fwcb;
	struct rogue_fwif_time_corr *tc;
	unsigned long clk = clk_get_rate(pvr_dev->core_clk);
	unsigned long flags;
	u32 seq;

	if (!cb || clk < 1000)
		return;

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	seq = cb->time_corr_seq_count + 1;
	tc = &cb->time_corr[ROGUE_FWIF_TIME_CORR_CURR_INDEX(seq)];
	tc->cr_timestamp = pvr_util_cr_timer(pvr_dev);
	tc->os_timestamp = ktime_get_ns();
	tc->os_mono_timestamp = tc->os_timestamp;
	tc->core_clock_speed = clk;
	tc->cr_delta_to_os_delta_kns =
		div_u64(256000000ULL << ROGUE_FWIF_CRDELTA_TO_OSDELTA_ACCURACY_SHIFT,
			(clk + 500) / 1000);
	/* The entry must be complete before the firmware can select it. */
	wmb();
	WRITE_ONCE(cb->time_corr_seq_count, seq);
	pvr_dev->util.corr_at = tc->os_timestamp;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);
}

/**
 * pvr_util_time_corr_refresh() - Refresh the correlation if it is getting old
 * @pvr_dev: Target PowerVR device; the GPU must be powered.
 */
void pvr_util_time_corr_refresh(struct pvr_device *pvr_dev)
{
	if (ktime_get_ns() - READ_ONCE(pvr_dev->util.corr_at) > TIME_CORR_REFRESH_NS)
		pvr_util_time_corr(pvr_dev);
}

/**
 * pvr_util_power_off() - Close the firmware's open period at power-off
 * @pvr_dev: Target PowerVR device; the firmware must be stopped.
 */
void pvr_util_power_off(struct pvr_device *pvr_dev)
{
	struct rogue_fwif_gpu_util_fwcb *cb = pvr_dev->fw_dev.gpu_util_fwcb;
	unsigned long flags;
	u64 now, word;

	if (!cb)
		return;

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	now = ktime_get_ns();
	word = cb->last_word;
	if (now > UTIL_TIME(word))
		cb->stats_counters[UTIL_STATE(word)] += now - UTIL_TIME(word);
	cb->last_word = UTIL_TIME(now) | PVR_FWIF_GPU_UTIL_STATE_IDLE;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);
}

/* Cumulative active and total time in ns; util.lock held. */
static void pvr_util_sample(struct pvr_device *pvr_dev, u64 *busy, u64 *total)
{
	struct rogue_fwif_gpu_util_fwcb *cb = pvr_dev->fw_dev.gpu_util_fwcb;
	u64 c[PVR_FWIF_GPU_UTIL_STATE_NUM];
	u64 now = ktime_get_ns();
	u64 word;
	int i, tries = 0;

	/* The firmware may update the counters while they are read. */
	do {
		word = READ_ONCE(cb->last_word);
		for (i = 0; i < PVR_FWIF_GPU_UTIL_STATE_NUM; i++)
			c[i] = READ_ONCE(cb->stats_counters[i]);
	} while (word != READ_ONCE(cb->last_word) && ++tries < 8);

	if (now > UTIL_TIME(word))
		c[UTIL_STATE(word)] += now - UTIL_TIME(word);

	*busy = c[PVR_FWIF_GPU_UTIL_STATE_ACTIVE];
	*total = c[PVR_FWIF_GPU_UTIL_STATE_IDLE] + c[PVR_FWIF_GPU_UTIL_STATE_ACTIVE] +
		 c[PVR_FWIF_GPU_UTIL_STATE_BLOCKED];
}

static struct pvr_device *pvr_devfreq_to_pvr(struct device *dev)
{
	return to_pvr_device(dev_get_drvdata(dev));
}

static unsigned long pvr_devfreq_rate(struct pvr_device *pvr_dev)
{
	/* The PLL rounds; a scaling device reports the step it asked for. */
	if (pvr_dev->util.scaling)
		return pvr_dev->util.cur_freq;

	return clk_get_rate(pvr_dev->core_clk);
}

/* The frequency QoS ceiling in Hz; the thermal cap arrives through it, in kHz. */
static unsigned long pvr_devfreq_qos_max(struct device *dev)
{
	s32 max_khz = dev_pm_qos_read_value(dev, DEV_PM_QOS_MAX_FREQUENCY);

	return max_khz >= S32_MAX / 1000 ? ULONG_MAX : (unsigned long)max_khz * 1000;
}

/* Move a powered GPU to an OPP and, if it runs, tell the firmware. */
static int pvr_devfreq_set_rate(struct pvr_device *pvr_dev, unsigned long freq, bool fw_running)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	struct rogue_fwif_kccb_cmd cmd = {};
	u32 rate;
	int err;

	err = dev_pm_opp_set_rate(dev, freq);
	if (err)
		return err;

	pvr_dev->util.cur_freq = freq;
	rate = clk_get_rate(pvr_dev->core_clk);
	if (pvr_dev->util.runtime_cfg)
		pvr_dev->util.runtime_cfg->core_clock_speed = rate;

	if (!fw_running || !READ_ONCE(pvr_dev->fw_dev.initialised))
		return 0;

	/* The firmware's timers and the utilisation stamps follow the clock. */
	pvr_util_time_corr(pvr_dev);
	cmd.cmd_type = ROGUE_FWIF_KCCB_CMD_CORECLKSPEEDCHANGE;
	cmd.cmd_data.core_clk_speed_change_data.new_clock_speed = rate;
	err = pvr_kccb_send_cmd_powered(pvr_dev, &cmd, NULL);
	if (err)
		dev_warn_ratelimited(dev, "devfreq: clock change not sent: %d\n", err);

	return 0;
}

/*
 * The highest step at the same supply voltage, within the cap. A slower clock
 * at the same voltage saves next to nothing and delays every frame.
 */
static unsigned long pvr_devfreq_top_of_voltage(struct device *dev, struct dev_pm_opp *opp,
						unsigned long freq, unsigned long max)
{
	unsigned long volt = dev_pm_opp_get_voltage(opp);
	unsigned long next = freq + 1;
	struct dev_pm_opp *up;

	while (!IS_ERR(up = dev_pm_opp_find_freq_ceil(dev, &next))) {
		bool same = dev_pm_opp_get_voltage(up) == volt;

		dev_pm_opp_put(up);
		if (!same || next > max)
			break;
		freq = next++;
	}

	return freq;
}

static int pvr_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct pvr_device *pvr_dev = pvr_devfreq_to_pvr(dev);
	unsigned long max = pvr_devfreq_qos_max(dev);
	struct dev_pm_opp *opp;
	int err = 0;

	if (!pvr_dev->util.scaling) {
		*freq = clk_get_rate(pvr_dev->core_clk);
		return 0;
	}

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	*freq = pvr_devfreq_top_of_voltage(dev, opp, *freq, max);
	dev_pm_opp_put(opp);

	/* The governor's own way down waits out the hold; a cap does not. */
	if (*freq >= pvr_dev->util.cur_freq) {
		pvr_dev->util.busy_at = ktime_get_ns();
	} else if (pvr_dev->util.cur_freq <= max &&
		   ktime_get_ns() - pvr_dev->util.busy_at < SCALING_DOWN_HOLD_NS) {
		*freq = pvr_dev->util.cur_freq;
		return 0;
	}

	/* Only a running GPU is retuned; a stopped one keeps its step. */
	if (*freq != pvr_dev->util.cur_freq && pm_runtime_get_if_active(dev) > 0) {
		if (down_read_trylock(&pvr_dev->reset_sem)) {
			if (!pvr_dev->lost)
				err = pvr_devfreq_set_rate(pvr_dev, *freq, true);
			up_read(&pvr_dev->reset_sem);
		}
		pm_runtime_put(dev);
	}

	*freq = pvr_dev->util.cur_freq;
	return err;
}

static int pvr_devfreq_cur_freq(struct device *dev, unsigned long *freq)
{
	*freq = pvr_devfreq_rate(pvr_devfreq_to_pvr(dev));
	return 0;
}

static int pvr_devfreq_status(struct device *dev, struct devfreq_dev_status *stat)
{
	struct pvr_device *pvr_dev = pvr_devfreq_to_pvr(dev);
	unsigned long flags;
	u64 busy, total;

	stat->current_frequency = pvr_devfreq_rate(pvr_dev);

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	pvr_util_sample(pvr_dev, &busy, &total);
	stat->busy_time = busy - pvr_dev->util.df_busy;
	stat->total_time = total - pvr_dev->util.df_total;
	pvr_dev->util.df_busy = busy;
	pvr_dev->util.df_total = total;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);

	return 0;
}

/* Percent busy since the previous read, the "load" system tools look for. */
static ssize_t load_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pvr_device *pvr_dev = pvr_devfreq_to_pvr(dev->parent);
	unsigned long flags;
	u64 busy, total;
	u32 load;

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	pvr_util_sample(pvr_dev, &busy, &total);
	if (total - pvr_dev->util.prev_total >= LOAD_MIN_WINDOW_NS) {
		pvr_dev->util.load = min_t(u64, 100,
					   div64_u64((busy - pvr_dev->util.prev_busy) * 100,
						     total - pvr_dev->util.prev_total));
		pvr_dev->util.prev_busy = busy;
		pvr_dev->util.prev_total = total;
	}
	load = pvr_dev->util.load;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);

	return sysfs_emit(buf, "%u\n", load);
}
static DEVICE_ATTR_RO(load);

static struct devfreq_dev_profile pvr_devfreq_profile = {
	.target = pvr_devfreq_target,
	.get_dev_status = pvr_devfreq_status,
	.get_cur_freq = pvr_devfreq_cur_freq,
};

/**
 * pvr_devfreq_suspend() - Stop load sampling and release the supply at power-off
 * @pvr_dev: Target PowerVR device.
 *
 * The power domain holds the supply for as long as it is on.
 */
void pvr_devfreq_suspend(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	int err;

	if (!pvr_dev->util.scaling || !pvr_dev->util.devfreq)
		return;

	devfreq_suspend_device(pvr_dev->util.devfreq);
	pvr_dev->util.off_at = ktime_get_ns();

	err = dev_pm_opp_set_opp(dev, NULL);
	if (err) {
		dev_warn_ratelimited(dev, "devfreq: supply not released: %d\n", err);
	}
}

/**
 * pvr_devfreq_boost() - Take the supply back, from idle at the highest step allowed
 * @pvr_dev: Target PowerVR device, clocks on and firmware not yet started.
 *
 * Work that wakes an idle GPU is not made to wait for the first load sample.
 */
void pvr_devfreq_boost(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	unsigned long freq = pvr_dev->util.cur_freq;
	bool boost;
	int err;

	if (!pvr_dev->util.scaling || !pvr_dev->util.devfreq) {
		return;
	}

	boost = ktime_get_ns() - pvr_dev->util.off_at >= SCALING_BOOST_MIN_OFF_NS;
	if (boost) {
		unsigned long max = pvr_devfreq_qos_max(dev);
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_floor(dev, &max);

		if (IS_ERR(opp)) {
			boost = false;
		} else {
			dev_pm_opp_put(opp);
			freq = max;
		}
	}

	err = pvr_devfreq_set_rate(pvr_dev, freq, false);
	if (err) {
		dev_warn_ratelimited(dev, "devfreq: step not restored: %d\n", err);
	}
	if (boost) {
		pvr_dev->util.busy_at = ktime_get_ns();
	}
}

/**
 * pvr_devfreq_resume() - Restart load sampling at power-on
 * @pvr_dev: Target PowerVR device.
 */
void pvr_devfreq_resume(struct pvr_device *pvr_dev)
{
	if (!pvr_dev->util.scaling || !pvr_dev->util.devfreq)
		return;

	/* The first sample spans the time off: short bursts are a light load. */
	devfreq_resume_device(pvr_dev->util.devfreq);
}

/* Returns the top OPP rate with the GPU moved onto it, or 0 without a table. */
static unsigned long pvr_devfreq_scaling_init(struct pvr_device *pvr_dev)
{
	static const char * const supplies[] = { "gpu", NULL };
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	unsigned long freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	int err;

	if (!of_property_present(dev->of_node, "operating-points-v2"))
		return 0;

	if (of_property_present(dev->of_node, "gpu-supply")) {
		err = devm_pm_opp_set_regulators(dev, supplies);
		if (err)
			goto err_out;
	}

	err = devm_pm_opp_set_clkname(dev, "core");
	if (!err)
		err = devm_pm_opp_of_add_table(dev);
	if (err)
		goto err_out;

	opp = dev_pm_opp_find_freq_floor(dev, &freq);
	if (IS_ERR(opp)) {
		err = PTR_ERR(opp);
		goto err_out;
	}
	dev_pm_opp_put(opp);

	pvr_dev->util.runtime_cfg = pvr_fw_object_vmap(pvr_dev->fw_dev.mem.runtime_cfg_obj);
	if (IS_ERR(pvr_dev->util.runtime_cfg))
		pvr_dev->util.runtime_cfg = NULL;

	/* The boot clock need not be a table step: start from the top one. */
	err = pm_runtime_resume_and_get(dev);
	if (err)
		goto err_out;
	err = pvr_devfreq_set_rate(pvr_dev, freq, true);
	pm_runtime_put(dev);
	if (err)
		goto err_out;

	return freq;

err_out:
	dev_warn(dev, "devfreq: no scaling: %d\n", err);
	return 0;
}

/**
 * pvr_devfreq_init() - Register the devfreq device
 * @pvr_dev: Target PowerVR device, with firmware initialised.
 *
 * Failure leaves the GPU working without it.
 */
void pvr_devfreq_init(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	unsigned long rate = clk_get_rate(pvr_dev->core_clk);
	struct devfreq_simple_ondemand_data *gov = &pvr_dev->util.gov_data;
	struct devfreq *df;
	unsigned long flags;
	unsigned long top;
	int err;

	if (!pvr_dev->fw_dev.gpu_util_fwcb || !rate)
		return;

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	pvr_util_sample(pvr_dev, &pvr_dev->util.prev_busy, &pvr_dev->util.prev_total);
	pvr_dev->util.df_busy = pvr_dev->util.prev_busy;
	pvr_dev->util.df_total = pvr_dev->util.prev_total;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);

	top = pvr_devfreq_scaling_init(pvr_dev);
	if (top) {
		rate = top;
		pvr_dev->util.scaling = true;
		pvr_devfreq_profile.polling_ms = SCALING_POLL_MS;
		/* A deferrable sample can wait on an idle CPU while the GPU is busy. */
		pvr_devfreq_profile.timer = DEVFREQ_TIMER_DELAYED;
		gov->upthreshold = SCALING_UP_THRESHOLD;
		gov->downdifferential = SCALING_DOWN_DIFFERENTIAL;
	} else if (dev_pm_opp_get_opp_count(dev) > 0) {
		/* A table that could not be used: no single step to add to it. */
		return;
	} else {
		err = dev_pm_opp_add(dev, rate, 0);
		if (err) {
			dev_warn(dev, "devfreq: OPP at %lu Hz: %d\n", rate, err);
			return;
		}
		pvr_dev->util.opp_rate = rate;
	}

	pvr_devfreq_profile.initial_freq = rate;
	df = devfreq_add_device(dev, &pvr_devfreq_profile, DEVFREQ_GOV_SIMPLE_ONDEMAND,
				top ? gov : NULL);
	if (IS_ERR(df)) {
		dev_warn(dev, "devfreq: %ld\n", PTR_ERR(df));
		pvr_dev->util.scaling = false;
		if (pvr_dev->util.opp_rate)
			dev_pm_opp_remove(dev, pvr_dev->util.opp_rate);
		pvr_dev->util.opp_rate = 0;
		return;
	}
	if (device_create_file(&df->dev, &dev_attr_load))
		dev_warn(dev, "devfreq: no load attribute\n");

	pvr_dev->util.devfreq = df;

	if (top && of_property_present(dev->of_node, "#cooling-cells")) {
		pvr_dev->util.cooling = devfreq_cooling_em_register(df, NULL);
		if (IS_ERR(pvr_dev->util.cooling)) {
			dev_warn(dev, "devfreq: no cooling device: %ld\n",
				 PTR_ERR(pvr_dev->util.cooling));
			pvr_dev->util.cooling = NULL;
		}
	}
}

/**
 * pvr_devfreq_fini() - Remove the devfreq device
 * @pvr_dev: Target PowerVR device.
 */
void pvr_devfreq_fini(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;

	if (pvr_dev->util.devfreq) {
		if (pvr_dev->util.cooling)
			devfreq_cooling_unregister(pvr_dev->util.cooling);
		pvr_dev->util.cooling = NULL;

		device_remove_file(&pvr_dev->util.devfreq->dev, &dev_attr_load);
		devfreq_remove_device(pvr_dev->util.devfreq);
		pvr_dev->util.devfreq = NULL;
		if (pvr_dev->util.opp_rate)
			dev_pm_opp_remove(dev, pvr_dev->util.opp_rate);
	}

	pvr_dev->util.scaling = false;
	if (pvr_dev->util.runtime_cfg)
		pvr_fw_object_vunmap(pvr_dev->fw_dev.mem.runtime_cfg_obj);
	pvr_dev->util.runtime_cfg = NULL;
}
