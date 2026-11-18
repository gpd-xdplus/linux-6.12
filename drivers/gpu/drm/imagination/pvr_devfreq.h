/* SPDX-License-Identifier: GPL-2.0-only OR MIT */

#ifndef PVR_DEVFREQ_H
#define PVR_DEVFREQ_H

struct pvr_device;

void pvr_util_time_corr(struct pvr_device *pvr_dev);
void pvr_util_time_corr_refresh(struct pvr_device *pvr_dev);
void pvr_util_power_off(struct pvr_device *pvr_dev);
void pvr_devfreq_suspend(struct pvr_device *pvr_dev);
void pvr_devfreq_boost(struct pvr_device *pvr_dev);
void pvr_devfreq_resume(struct pvr_device *pvr_dev);
void pvr_devfreq_init(struct pvr_device *pvr_dev);
void pvr_devfreq_fini(struct pvr_device *pvr_dev);

#endif /* PVR_DEVFREQ_H */
