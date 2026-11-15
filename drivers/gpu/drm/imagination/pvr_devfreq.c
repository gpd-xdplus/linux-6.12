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
 * The devfreq device has one step at the current core clock: it exposes the
 * clock and load where system tools look for a GPU, it does not scale.
 */

#include "pvr_devfreq.h"
#include "pvr_device.h"
#include "pvr_fw.h"
#include "pvr_rogue_cr_defs.h"
#include "pvr_rogue_fwif.h"

#include <drm/drm_drv.h>
#include <linux/clk.h>
#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/pm_opp.h>

#define UTIL_TIME(word) ((word) & ~(u64)PVR_FWIF_GPU_UTIL_STATE_MASK)
#define UTIL_STATE(word) ((word) & PVR_FWIF_GPU_UTIL_STATE_MASK)

/* Refresh well inside the ~5 h a CR delta stays in range for. */
#define TIME_CORR_REFRESH_NS (60 * NSEC_PER_SEC)
#define LOAD_MIN_WINDOW_NS (100 * NSEC_PER_MSEC)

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

static int pvr_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	*freq = clk_get_rate(pvr_devfreq_to_pvr(dev)->core_clk);
	return 0;
}

static int pvr_devfreq_cur_freq(struct device *dev, unsigned long *freq)
{
	*freq = clk_get_rate(pvr_devfreq_to_pvr(dev)->core_clk);
	return 0;
}

static int pvr_devfreq_status(struct device *dev, struct devfreq_dev_status *stat)
{
	struct pvr_device *pvr_dev = pvr_devfreq_to_pvr(dev);
	unsigned long flags;
	u64 busy, total;

	stat->current_frequency = clk_get_rate(pvr_dev->core_clk);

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
 * pvr_devfreq_init() - Register the devfreq device
 * @pvr_dev: Target PowerVR device, with firmware initialised.
 *
 * Failure leaves the GPU working without it.
 */
void pvr_devfreq_init(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;
	unsigned long rate = clk_get_rate(pvr_dev->core_clk);
	struct devfreq *df;
	unsigned long flags;
	int err;

	if (!pvr_dev->fw_dev.gpu_util_fwcb || !rate)
		return;

	spin_lock_irqsave(&pvr_dev->util.lock, flags);
	pvr_util_sample(pvr_dev, &pvr_dev->util.prev_busy, &pvr_dev->util.prev_total);
	pvr_dev->util.df_busy = pvr_dev->util.prev_busy;
	pvr_dev->util.df_total = pvr_dev->util.prev_total;
	spin_unlock_irqrestore(&pvr_dev->util.lock, flags);

	err = dev_pm_opp_add(dev, rate, 0);
	if (err) {
		dev_warn(dev, "devfreq: OPP at %lu Hz: %d\n", rate, err);
		return;
	}

	pvr_devfreq_profile.initial_freq = rate;
	df = devfreq_add_device(dev, &pvr_devfreq_profile, DEVFREQ_GOV_SIMPLE_ONDEMAND, NULL);
	if (IS_ERR(df)) {
		dev_warn(dev, "devfreq: %ld\n", PTR_ERR(df));
		dev_pm_opp_remove(dev, rate);
		return;
	}
	if (device_create_file(&df->dev, &dev_attr_load))
		dev_warn(dev, "devfreq: no load attribute\n");

	pvr_dev->util.devfreq = df;
	pvr_dev->util.opp_rate = rate;
}

/**
 * pvr_devfreq_fini() - Remove the devfreq device
 * @pvr_dev: Target PowerVR device.
 */
void pvr_devfreq_fini(struct pvr_device *pvr_dev)
{
	struct device *dev = from_pvr_device(pvr_dev)->dev;

	if (!pvr_dev->util.devfreq)
		return;

	device_remove_file(&pvr_dev->util.devfreq->dev, &dev_attr_load);
	devfreq_remove_device(pvr_dev->util.devfreq);
	pvr_dev->util.devfreq = NULL;
	dev_pm_opp_remove(dev, pvr_dev->util.opp_rate);
}
