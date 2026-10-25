/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * The upstream pvr driver on the 6.12 DRM core: 7.x helper names and
 * signatures mapped onto their 6.12 equivalents. Include after the DRM headers.
 */

#ifndef PVR_COMPAT_612_H
#define PVR_COMPAT_612_H

#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_gpuvm.h>
#include <drm/gpu_scheduler.h>
#include <linux/xarray.h>

/* 7.x renamed the resv-held shmem vmap helpers; 6.12's already expect the lock. */
#define drm_gem_shmem_vmap_locked drm_gem_shmem_vmap
#define drm_gem_shmem_vunmap_locked drm_gem_shmem_vunmap

#define drm_gpuvm_bo_obtain_locked drm_gpuvm_bo_obtain

struct drm_gpuvm_map_req {
	struct {
		struct {
			u64 addr;
			u64 range;
		} va;
		struct {
			struct drm_gem_object *obj;
			u64 offset;
		} gem;
	} map;
};

#define drm_gpuvm_sm_map(gpuvm, priv, req) \
	(drm_gpuvm_sm_map)((gpuvm), (priv), (req)->map.va.addr, \
			   (req)->map.va.range, (req)->map.gem.obj, \
			   (req)->map.gem.offset)

/* 7.x drm_sched_start() takes an errno for the jobs it resubmits. */
#define drm_sched_start(sched, errno) (drm_sched_start)(sched)

#define DRM_GPU_SCHED_STAT_RESET DRM_GPU_SCHED_STAT_NOMINAL

static inline bool
drm_sched_job_has_dependency(struct drm_sched_job *job, struct dma_fence *fence)
{
	struct dma_fence *f;
	unsigned long index;

	xa_for_each(&job->dependencies, index, f) {
		if (f == fence)
			return true;
	}

	return false;
}

/*
 * 7.x NO_HANG puts the job back on the pending list; 6.12's timeout handler
 * has already taken it off, so do that here.
 */
static inline enum drm_gpu_sched_stat
pvr_sched_no_hang(struct drm_sched_job *s_job)
{
	struct drm_gpu_scheduler *sched = s_job->sched;

	spin_lock(&sched->job_list_lock);
	list_add(&s_job->list, &sched->pending_list);
	spin_unlock(&sched->job_list_lock);

	return DRM_GPU_SCHED_STAT_NOMINAL;
}

#define pwrseq_enable pwrseq_power_on
#define pwrseq_disable pwrseq_power_off

#endif /* PVR_COMPAT_612_H */
