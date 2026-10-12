// SPDX-License-Identifier: GPL-2.0-only
/*
 * MTK in-house TEE (MTEE) client device: /dev/trustzone, the ioctl surface
 * libtz_uree drives (sessions, TEE service calls, shared memory), and the
 * platform driver that brings the TEE up from the "mediatek,mtee" DT node.
 *
 * Ported from the vendor 3.18 tz_mod.c. Dropped: PlayReady/secure-time
 * threads, the debug counter, ndbg, the block-device tzmem and the CMA
 * secure chunk pool (never declared in this device's DT).
 *
 * Copyright (C) 2015 MediaTek Inc.
 */

#define pr_fmt(fmt) "mtee: " fmt

#include <linux/arm-smccc.h>
#include <linux/module.h>
#include <linux/sched/debug.h>
#include <asm/sysreg.h>
#include <linux/init.h>
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/cdev.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/uaccess.h>
#include <linux/ioctl.h>
#include <linux/pagemap.h>
#include <linux/platform_device.h>
#include <linux/clk.h>
#include <linux/irqdomain.h>
#include <linux/of_platform.h>
#include <linux/of_irq.h>
#include <linux/compat.h>
#include <linux/list.h>
#include <linux/mutex.h>

#include "trustzone/kree/tz_mod.h"
#include "trustzone/kree/mem.h"
#include "trustzone/kree/system.h"
#include "trustzone/kree/tz_pm.h"
#include "trustzone/kree/tz_irq.h"
#include "trustzone/tz_cross/ta_mem.h"
#include "kree_int.h"
#include "tz_counter.h"
int tz_gcpu_init_done(void);
#include "tz_secure_clock.h"
#include <linux/kthread.h>
#include "tz_cross/ta_pm.h"

#define TZ_DEVNAME "mtk_tz"

/* Pinned user pages backing one registered shared-memory range */
struct MTIOMMU_PIN_RANGE_T {
	void *start;
	void *pageArray;
	uint32_t size;
	uint32_t nrPages;
	uint32_t isPage;
};

#define CLK_NAME_LEN 16
struct mtee_clk {
	struct list_head list;
	char clk_name[CLK_NAME_LEN];
	struct clk *clk;
};
static LIST_HEAD(mtee_clk_list);

static int mtee_clks_init(struct platform_device *pdev)
{
	int clks_num;
	int idx;

	clks_num = of_property_count_strings(pdev->dev.of_node, "clock-names");
	for (idx = 0; idx < clks_num; idx++) {
		const char *clk_name;
		struct clk *clk;
		struct mtee_clk *mtee_clk;

		if (of_property_read_string_index(pdev->dev.of_node,
						  "clock-names", idx,
						  &clk_name)) {
			pr_warn("get clk_name failed, index:%d\n", idx);
			continue;
		}
		clk = devm_clk_get(&pdev->dev, clk_name);
		if (IS_ERR(clk)) {
			if (PTR_ERR(clk) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			pr_warn("devm_clk_get failed, clk_name:%s\n", clk_name);
			continue;
		}

		mtee_clk = kzalloc(sizeof(*mtee_clk), GFP_KERNEL);
		if (!mtee_clk)
			return -ENOMEM;
		strscpy(mtee_clk->clk_name, clk_name, CLK_NAME_LEN);
		mtee_clk->clk = clk;

		list_add(&mtee_clk->list, &mtee_clk_list);
	}
	return 0;
}

struct clk *mtee_clk_get(const char *clk_name)
{
	struct mtee_clk *cur;

	list_for_each_entry(cur, &mtee_clk_list, list) {
		if (strncmp(cur->clk_name, clk_name, strlen(cur->clk_name)) == 0)
			return cur->clk;
	}
	return NULL;
}

static struct cdev tz_client_cdev;
static dev_t tz_client_dev;

#define TZ_CLIENT_INIT_HANDLE_SPACE  32
#define TZ_CLIENT_INIT_SHAREDMEM_SPACE  32

struct tz_sharedmem_info {
	KREE_SHAREDMEM_HANDLE mem_handle;
	KREE_SESSION_HANDLE session_handle;
	uint32_t *resouce;
};

struct tz_client_info {
	int handle_num;
	struct mutex mux;
	KREE_SESSION_HANDLE *handles;
	struct tz_sharedmem_info *shm_info;
	int shm_info_num;
};

/* control -> 0 = write, 1 = read only memory */
static long _map_user_pages(struct MTIOMMU_PIN_RANGE_T *pinRange,
			    unsigned long uaddr, uint32_t size,
			    uint32_t control)
{
	int nr_pages;
	unsigned long first, last;
	struct page **pages;
	struct vm_area_struct *vma;
	int res, j;
	unsigned int gup_flags;

	if ((uaddr == 0) || (size == 0))
		return -EFAULT;

	/* Android's allocator tags heap pointers in the top byte once the
	 * kernel supports tagged addresses; the VMA walk needs them bare.
	 */
	uaddr = untagged_addr(uaddr);
	pinRange->start = (void *)uaddr;
	pinRange->size = size;

	first = (uaddr & PAGE_MASK) >> PAGE_SHIFT;
	last = ((uaddr + size + PAGE_SIZE - 1) & PAGE_MASK) >> PAGE_SHIFT;
	nr_pages = last - first;
	pages = kcalloc(nr_pages, sizeof(struct page *), GFP_KERNEL);
	if (pages == NULL)
		return -ENOMEM;

	pinRange->pageArray = (void *)pages;
	gup_flags = FOLL_LONGTERM | ((control == 0) ? FOLL_WRITE : 0);

	mmap_read_lock(current->mm);
	vma = find_vma_intersection(current->mm, uaddr, uaddr + size);
	if (!vma) {
		res = -EFAULT;
		goto out;
	}
	if (!(vma->vm_flags & (VM_IO | VM_PFNMAP))) {
		pinRange->isPage = 1;
		res = pin_user_pages(uaddr, nr_pages, gup_flags, pages);
	} else {
		/* pfn-mapped memory (ION and the like): record raw pfns, no
		 * page structs to hold. The buffer's owner keeps it alive.
		 */
		unsigned long *pfns = (void *)pages;

		pinRange->isPage = 0;
		res = 0;
		do {
			while (res < nr_pages &&
			       uaddr + PAGE_SIZE <= vma->vm_end) {
				struct follow_pfnmap_args args = {
					.vma = vma, .address = uaddr,
				};

				j = follow_pfnmap_start(&args);
				if (j) {
					res = j;
					goto out;
				}
				pfns[res] = args.pfn;
				follow_pfnmap_end(&args);
				uaddr += PAGE_SIZE;
				res++;
			}
			if (res >= nr_pages || uaddr < vma->vm_end)
				break;
			vma = find_vma_intersection(current->mm, uaddr,
						    uaddr + 1);
		} while (vma && vma->vm_flags & (VM_IO | VM_PFNMAP));
	}
 out:
	mmap_read_unlock(current->mm);
	if (res < 0) {
		pr_warn("_map_user_pages error = %d (uaddr %#lx size %u flags %#lx)\n",
			res, pinRange ? (unsigned long)pinRange->start : 0, size,
			vma ? (unsigned long)vma->vm_flags : 0);
		goto out_free;
	}

	pinRange->nrPages = res;
	if (res < nr_pages)
		goto out_unmap;

	return 0;

 out_unmap:
	pr_warn("_map_user_pages fail\n");
	if (pinRange->isPage) {
		for (j = 0; j < res; j++)
			unpin_user_page(pages[j]);
	}
	res = -EFAULT;

 out_free:
	kfree(pages);
	return res;
}

static void _unmap_user_pages(struct MTIOMMU_PIN_RANGE_T *pinRange)
{
	int j;
	struct page **pages = (struct page **)pinRange->pageArray;

	if (pinRange->isPage) {
		for (j = 0; j < pinRange->nrPages; j++)
			unpin_user_page(pages[j]);
	}

	kfree(pages);
}

static struct tz_sharedmem_info *tz_get_sharedmem(struct tz_client_info *info,
						  KREE_SHAREDMEM_HANDLE handle)
{
	int i;

	for (i = 0; i < info->shm_info_num; i++) {
		if (info->shm_info[i].mem_handle == handle)
			return &info->shm_info[i];
	}

	return NULL;
}

static int tz_client_register_session(struct file *file,
				      KREE_SESSION_HANDLE handle)
{
	struct tz_client_info *info = file->private_data;
	int i, num, nspace, ret = -1;
	void *ptr;

	mutex_lock(&info->mux);

	num = info->handle_num;
	for (i = 0; i < num; i++) {
		if (info->handles[i] == 0) {
			ret = i;
			break;
		}
	}

	if (ret == -1) {
		nspace = num * 2;
		ptr = krealloc(info->handles,
			       nspace * sizeof(KREE_SESSION_HANDLE),
			       GFP_KERNEL);
		if (ptr == 0) {
			mutex_unlock(&info->mux);
			return -ENOMEM;
		}

		ret = num;
		info->handle_num = nspace;
		info->handles = (KREE_SESSION_HANDLE *)ptr;
		memset(&info->handles[num], 0,
		       (nspace - num) * sizeof(KREE_SESSION_HANDLE));
	}

	if (ret >= 0)
		info->handles[ret] = handle;

	mutex_unlock(&info->mux);
	return ret + 1;
}

static KREE_SESSION_HANDLE tz_client_get_session(struct file *file, int handle)
{
	struct tz_client_info *info = file->private_data;
	KREE_SESSION_HANDLE rhandle;

	mutex_lock(&info->mux);

	if (handle <= 0 || handle > info->handle_num)
		rhandle = (KREE_SESSION_HANDLE)0;
	else
		rhandle = info->handles[handle - 1];

	mutex_unlock(&info->mux);
	return rhandle;
}

static int tz_client_unregister_session(struct file *file, int handle)
{
	struct tz_client_info *info = file->private_data;
	int ret = 0;

	mutex_lock(&info->mux);

	if (handle <= 0 || handle > info->handle_num ||
	    info->handles[handle - 1] == 0)
		ret = -EINVAL;
	else
		info->handles[handle - 1] = (KREE_SESSION_HANDLE)0;

	mutex_unlock(&info->mux);
	return ret;
}

static int
tz_client_register_sharedmem(struct file *file, KREE_SESSION_HANDLE handle,
			     KREE_SHAREDMEM_HANDLE mem_handle,
			     uint32_t *resource)
{
	struct tz_client_info *info = file->private_data;
	int i, num, nspace, ret = -1;
	void *ptr;

	mutex_lock(&info->mux);

	num = info->shm_info_num;
	for (i = 0; i < num; i++) {
		if ((int)info->shm_info[i].mem_handle == 0) {
			ret = i;
			break;
		}
	}

	if (ret == -1) {
		nspace = num * 2;
		ptr = krealloc(info->shm_info,
			       nspace * sizeof(struct tz_sharedmem_info),
			       GFP_KERNEL);
		if (ptr == 0) {
			mutex_unlock(&info->mux);
			return -ENOMEM;
		}

		ret = num;
		info->shm_info_num = nspace;
		info->shm_info = (struct tz_sharedmem_info *)ptr;
		memset(&info->shm_info[num], 0,
		       (nspace - num) * sizeof(struct tz_sharedmem_info));
	}

	if (ret >= 0) {
		info->shm_info[ret].mem_handle = mem_handle;
		info->shm_info[ret].session_handle = handle;
		info->shm_info[ret].resouce = resource;
	}
	mutex_unlock(&info->mux);

	return ret;
}

static int tz_client_unregister_sharedmem(struct file *file,
					  KREE_SHAREDMEM_HANDLE handle)
{
	struct tz_client_info *info = file->private_data;
	struct tz_sharedmem_info *shm_info;
	struct MTIOMMU_PIN_RANGE_T *pin;
	int ret = 0;

	mutex_lock(&info->mux);

	shm_info = tz_get_sharedmem(info, handle);

	if ((shm_info == NULL) || (shm_info->mem_handle == 0)) {
		ret = -EINVAL;
	} else {
		pin = (struct MTIOMMU_PIN_RANGE_T *)shm_info->resouce;
		_unmap_user_pages(pin);
		kfree(pin);
		memset(shm_info, 0, sizeof(struct tz_sharedmem_info));
	}

	mutex_unlock(&info->mux);

	return ret;
}

static int tz_client_open(struct inode *inode, struct file *file)
{
	struct tz_client_info *info;

	info = kmalloc(sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->handles = kcalloc(TZ_CLIENT_INIT_HANDLE_SPACE,
				sizeof(KREE_SESSION_HANDLE), GFP_KERNEL);
	if (!info->handles) {
		kfree(info);
		return -ENOMEM;
	}
	info->handle_num = TZ_CLIENT_INIT_HANDLE_SPACE;

	info->shm_info = kcalloc(TZ_CLIENT_INIT_SHAREDMEM_SPACE,
				 sizeof(struct tz_sharedmem_info), GFP_KERNEL);
	if (!info->shm_info) {
		kfree(info->handles);
		kfree(info);
		return -ENOMEM;
	}
	info->shm_info_num = TZ_CLIENT_INIT_SHAREDMEM_SPACE;

	mutex_init(&info->mux);
	file->private_data = info;
	return 0;
}

static int tz_client_release(struct inode *inode, struct file *file)
{
	struct tz_client_info *info = file->private_data;
	struct tz_sharedmem_info *shm_info;
	struct MTIOMMU_PIN_RANGE_T *pin;
	int i, num;

	mutex_lock(&info->mux);

	num = info->handle_num;
	for (i = 0; i < num; i++) {
		if (info->handles[i] == 0)
			continue;

		KREE_CloseSession(info->handles[i]);
		info->handles[i] = (KREE_SESSION_HANDLE)0;
	}

	num = info->shm_info_num;
	for (i = 0; i < num; i++) {
		if (info->shm_info[i].mem_handle == 0)
			continue;

		shm_info = tz_get_sharedmem(info, info->shm_info[i].mem_handle);
		if (shm_info == NULL)
			continue;

		pin = (struct MTIOMMU_PIN_RANGE_T *)shm_info->resouce;

		_unmap_user_pages(pin);
		kfree(pin);
	}

	file->private_data = 0;
	mutex_unlock(&info->mux);
	kfree(info->handles);
	kfree(info->shm_info);
	kfree(info);
	return 0;
}

static long tz_client_open_session(struct file *file, unsigned long arg)
{
	struct kree_session_cmd_param param;
	unsigned long cret;
	char uuid[40];
	long len;
	TZ_RESULT ret;
	KREE_SESSION_HANDLE handle;

	cret = copy_from_user(&param, (void __user *)arg, sizeof(param));
	if (cret)
		return -EFAULT;

	len = strncpy_from_user(uuid, (void __user *)(unsigned long)param.data,
				sizeof(uuid));
	if (len <= 0)
		return -EFAULT;

	uuid[sizeof(uuid) - 1] = 0;
	ret = KREE_CreateSession(uuid, &handle);
	param.ret = ret;

	if (ret == TZ_RESULT_SUCCESS) {
		param.handle = tz_client_register_session(file, handle);
		if (param.handle < 0)
			goto error_register;
	}

	cret = copy_to_user((void __user *)arg, &param, sizeof(param));
	if (cret)
		goto error_copy;

	return 0;

 error_copy:
	tz_client_unregister_session(file, param.handle);
 error_register:
	KREE_CloseSession(handle);
	return -EFAULT;
}

static long tz_client_close_session(struct file *file, unsigned long arg)
{
	struct kree_session_cmd_param param;
	unsigned long cret;
	TZ_RESULT ret;
	KREE_SESSION_HANDLE handle;

	cret = copy_from_user(&param, (void __user *)arg, sizeof(param));
	if (cret)
		return -EFAULT;

	handle = tz_client_get_session(file, param.handle);
	if (handle == 0)
		return -EINVAL;

	tz_client_unregister_session(file, param.handle);
	ret = KREE_CloseSession(handle);
	param.ret = ret;

	cret = copy_to_user((void __user *)arg, &param, sizeof(param));
	if (cret)
		return -EFAULT;

	return 0;
}

static long tz_client_tee_service(struct file *file, unsigned long arg,
				  unsigned int compat)
{
	struct kree_tee_service_cmd_param cparam;
	unsigned long cret;
	uint32_t tmpTypes;
	MTEEC_PARAM param[4], oparam[4];
	int i;
	TZ_RESULT ret;
	KREE_SESSION_HANDLE handle;
	void __user *ubuf;
	uint32_t ubuf_sz;

	cret = copy_from_user(&cparam, (void __user *)arg, sizeof(cparam));
	if (cret)
		return -EFAULT;

	memset(oparam, 0, sizeof(oparam));
	if (cparam.paramTypes != TZPT_NONE || cparam.param) {
		cret = copy_from_user(oparam,
				      (void __user *)(unsigned long)cparam.param,
				      sizeof(oparam));
		if (cret)
			return -EFAULT;
	}
	handle = tz_client_get_session(file, cparam.handle);
	if (handle <= 0)
		return -EINVAL;

	memset(param, 0, sizeof(param));
	tmpTypes = cparam.paramTypes;
	for (i = 0; tmpTypes; i++) {
		TZ_PARAM_TYPES type = tmpTypes & 0xff;

		tmpTypes >>= 8;
		switch (type) {
		case TZPT_VALUE_INPUT:
		case TZPT_VALUE_INOUT:
			param[i] = oparam[i];
			break;

		case TZPT_VALUE_OUTPUT:
		case TZPT_NONE:
			break;

		case TZPT_MEM_INPUT:
		case TZPT_MEM_OUTPUT:
		case TZPT_MEM_INOUT:
#ifdef CONFIG_COMPAT
			if (compat) {
				ubuf = compat_ptr(oparam[i].mem32.buffer);
				ubuf_sz = oparam[i].mem32.size;
			} else
#endif
			{
				ubuf = oparam[i].mem.buffer;
				ubuf_sz = oparam[i].mem.size;
			}

			if (!access_ok(ubuf, ubuf_sz)) {
				cret = -EFAULT;
				goto error;
			}
			if (ubuf_sz > TEE_PARAM_MEM_LIMIT) {
				cret = -ENOMEM;
				goto error;
			}

			param[i].mem.size = ubuf_sz;
			param[i].mem.buffer = kmalloc(param[i].mem.size,
						      GFP_KERNEL);
			if (!param[i].mem.buffer) {
				cret = -ENOMEM;
				goto error;
			}

			if (type != TZPT_MEM_OUTPUT) {
				cret = copy_from_user(param[i].mem.buffer,
						      ubuf,
						      param[i].mem.size);
				if (cret) {
					cret = -EFAULT;
					goto error;
				}
			}
			break;

		case TZPT_MEMREF_INPUT:
		case TZPT_MEMREF_OUTPUT:
		case TZPT_MEMREF_INOUT:
			param[i] = oparam[i];
			break;

		default:
			cret = -EINVAL;
			goto error;
		}
	}

	ret = KREE_TeeServiceCallNoCheck(handle, cparam.command,
					 cparam.paramTypes, param);

	cparam.ret = ret;
	tmpTypes = cparam.paramTypes;
	for (i = 0; tmpTypes; i++) {
		TZ_PARAM_TYPES type = tmpTypes & 0xff;

		tmpTypes >>= 8;
		switch (type) {
		case TZPT_VALUE_OUTPUT:
		case TZPT_VALUE_INOUT:
			oparam[i] = param[i];
			break;

		case TZPT_MEM_INPUT:
		case TZPT_MEM_OUTPUT:
		case TZPT_MEM_INOUT:
#ifdef CONFIG_COMPAT
			if (compat)
				ubuf = compat_ptr(oparam[i].mem32.buffer);
			else
#endif
				ubuf = oparam[i].mem.buffer;

			if (type != TZPT_MEM_INPUT) {
				cret = copy_to_user(ubuf,
						    param[i].mem.buffer,
						    param[i].mem.size);
				if (cret) {
					cret = -EFAULT;
					goto error;
				}
			}

			kfree(param[i].mem.buffer);
			param[i].mem.buffer = NULL;
			break;

		default:
			break;
		}
	}

	if (cparam.paramTypes != TZPT_NONE) {
		cret = copy_to_user((void __user *)(unsigned long)cparam.param,
				    oparam, sizeof(oparam));
		if (cret)
			return -EFAULT;
	}

	cret = copy_to_user((void __user *)arg, &cparam, sizeof(cparam));
	if (cret)
		return -EFAULT;
	return 0;

 error:
	tmpTypes = cparam.paramTypes;
	for (i = 0; tmpTypes; i++) {
		TZ_PARAM_TYPES type = tmpTypes & 0xff;

		tmpTypes >>= 8;
		switch (type) {
		case TZPT_MEM_INPUT:
		case TZPT_MEM_OUTPUT:
		case TZPT_MEM_INOUT:
			kfree(param[i].mem.buffer);
			break;

		default:
			break;
		}
	}

	return cret;
}

static long __tz_reg_sharedmem(struct file *file, unsigned long arg,
			       struct kree_sharedmemory_tag_cmd_param *cparam)
{
	unsigned long cret;
	KREE_SESSION_HANDLE session;
	uint32_t mem_handle;
	struct MTIOMMU_PIN_RANGE_T *pin;
	uint64_t *map_p;
	TZ_RESULT ret;
	struct page **page;
	int i;
	long errcode;
	char *tag = NULL;

	if (cparam->tag != 0 && cparam->tag_size != 0) {
		if (cparam->tag_size > 256)
			return -EINVAL;
		tag = kmalloc(cparam->tag_size + 1, GFP_KERNEL);
		if (tag == NULL)
			return -ENOMEM;
		cret = copy_from_user(tag,
				      (void __user *)(unsigned long)cparam->tag,
				      cparam->tag_size);
		if (cret) {
			kfree(tag);
			return -EFAULT;
		}
		tag[cparam->tag_size] = '\0';
	}

	session = tz_client_get_session(file, cparam->session);
	if (session <= 0) {
		kfree(tag);
		return -EINVAL;
	}

	pin = kzalloc(sizeof(*pin), GFP_KERNEL);
	if (pin == NULL) {
		errcode = -ENOMEM;
		goto client_regshm_mapfail;
	}
	cret = _map_user_pages(pin, (unsigned long)cparam->buffer,
			       cparam->size, cparam->control);
	if (cret != 0) {
		pr_warn("reg_sharedmem fail: map user pages = 0x%x\n",
			(uint32_t)cret);
		errcode = -EFAULT;
		goto client_regshm_mapfail_1;
	}
	map_p = kzalloc(sizeof(uint64_t) * (pin->nrPages + 1), GFP_KERNEL);
	if (map_p == NULL) {
		errcode = -ENOMEM;
		goto client_regshm_mapfail_2;
	}
	map_p[0] = pin->nrPages;
	if (pin->isPage) {
		page = (struct page **)pin->pageArray;
		for (i = 0; i < pin->nrPages; i++)
			map_p[1 + i] = PFN_PHYS(page_to_pfn(page[i]));
	} else {
		unsigned long *pfns = (unsigned long *)pin->pageArray;

		for (i = 0; i < pin->nrPages; i++)
			map_p[1 + i] = PFN_PHYS(pfns[i]);
	}

	pr_info("reg_sharedmem: %u pages, pa[0]=%#llx pa[last]=%#llx isPage=%u\n",
		pin->nrPages, (unsigned long long)map_p[1],
		(unsigned long long)map_p[pin->nrPages], pin->isPage);
	ret = kree_register_sharedmem(session, &mem_handle, pin->start,
				      pin->size, (void *)map_p, tag);
	if (ret != TZ_RESULT_SUCCESS) {
		pr_warn("reg_sharedmem fail: register shm 0x%x\n", ret);
		kfree(map_p);
		kfree(tag);
		errcode = -EFAULT;
		goto client_regshm_free;
	}
	kfree(map_p);
	kfree(tag);

	cret = tz_client_register_sharedmem(file, session,
					    (KREE_SHAREDMEM_HANDLE)mem_handle,
					    (uint32_t *)pin);
	if (cret < 0) {
		pr_warn("reg_sharedmem fail: register fd 0x%x\n",
			(uint32_t)cret);
		errcode = -EFAULT;
		goto client_regshm_free_1;
	}

	cparam->mem_handle = mem_handle;
	cparam->ret = ret;
	cret = copy_to_user((void __user *)arg, cparam,
			    sizeof(struct kree_sharedmemory_cmd_param));
	if (cret)
		return -EFAULT;

	return TZ_RESULT_SUCCESS;

client_regshm_free_1:
	kree_unregister_sharedmem(session, mem_handle);
client_regshm_free:
	_unmap_user_pages(pin);
	kfree(pin);
	cparam->ret = ret;
	cret = copy_to_user((void __user *)arg, cparam,
			    sizeof(struct kree_sharedmemory_cmd_param));
	pr_warn("reg_sharedmem fail: shm reg\n");
	return errcode;

client_regshm_mapfail_2:
	_unmap_user_pages(pin);
client_regshm_mapfail_1:
	kfree(pin);
client_regshm_mapfail:
	kfree(tag);
	pr_warn("reg_sharedmem fail: map memory\n");
	return errcode;
}

static long tz_client_reg_sharedmem_with_tag(struct file *file,
					     unsigned long arg)
{
	unsigned long cret;
	struct kree_sharedmemory_tag_cmd_param cparam;

	cret = copy_from_user(&cparam, (void __user *)arg, sizeof(cparam));
	if (cret)
		return -EFAULT;

	return __tz_reg_sharedmem(file, arg, &cparam);
}

static long tz_client_reg_sharedmem(struct file *file, unsigned long arg)
{
	unsigned long cret;
	struct kree_sharedmemory_tag_cmd_param cparam;

	cret = copy_from_user(&cparam, (void __user *)arg,
			      sizeof(struct kree_sharedmemory_cmd_param));
	if (cret)
		return -EFAULT;

	cparam.tag = 0;
	cparam.tag_size = 0;

	return __tz_reg_sharedmem(file, arg, &cparam);
}

static long tz_client_unreg_sharedmem(struct file *file, unsigned long arg)
{
	unsigned long cret;
	struct kree_sharedmemory_cmd_param cparam;
	KREE_SESSION_HANDLE session;
	TZ_RESULT ret;

	cret = copy_from_user(&cparam, (void __user *)arg, sizeof(cparam));
	if (cret)
		return -EFAULT;

	session = tz_client_get_session(file, cparam.session);
	if (session <= 0)
		return -EINVAL;

	ret = kree_unregister_sharedmem(session, (uint32_t)cparam.mem_handle);
	if (ret != TZ_RESULT_SUCCESS) {
		pr_warn("unreg_sharedmem: 0x%x\n", ret);
		cparam.ret = ret;
		cret = copy_to_user((void __user *)arg, &cparam, sizeof(cparam));
		return -EFAULT;
	}

	ret = tz_client_unregister_sharedmem(file, cparam.mem_handle);
	if (ret != TZ_RESULT_SUCCESS) {
		pr_warn("unreg_sharedmem: unregister shm = 0x%x\n", ret);
		return -EFAULT;
	}

	cparam.ret = ret;
	cret = copy_to_user((void __user *)arg, &cparam, sizeof(cparam));
	if (cret)
		return -EFAULT;

	return TZ_RESULT_SUCCESS;
}

static long do_tz_client_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg, unsigned int compat)
{
	if (_IOC_TYPE(cmd) != MTEE_IOC_MAGIC)
		return -ENOTTY;
	if (_IOC_NR(cmd) > DEV_IOC_MAXNR)
		return -ENOTTY;
	if (!access_ok((void __user *)arg, _IOC_SIZE(cmd)))
		return -EFAULT;

	switch (cmd) {
	case MTEE_CMD_OPEN_SESSION:
		return tz_client_open_session(file, arg);

	case MTEE_CMD_CLOSE_SESSION:
		return tz_client_close_session(file, arg);

	case MTEE_CMD_TEE_SERVICE:
		return tz_client_tee_service(file, arg, compat);

	case MTEE_CMD_SHM_REG:
		return tz_client_reg_sharedmem(file, arg);

	case MTEE_CMD_SHM_REG_WITH_TAG:
		return tz_client_reg_sharedmem_with_tag(file, arg);

	case MTEE_CMD_SHM_UNREG:
		return tz_client_unreg_sharedmem(file, arg);

	default:
		return -ENOTTY;
	}
}

static long tz_client_ioctl(struct file *file, unsigned int cmd,
			    unsigned long arg)
{
	return do_tz_client_ioctl(file, cmd, arg, 0);
}

#ifdef CONFIG_COMPAT
static long tz_client_ioctl_compat(struct file *file, unsigned int cmd,
				   unsigned long arg)
{
	return do_tz_client_ioctl(file, cmd, (unsigned long)compat_ptr(arg), 1);
}
#endif

static const struct file_operations tz_client_fops = {
	.open = tz_client_open,
	.release = tz_client_release,
	.unlocked_ioctl = tz_client_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tz_client_ioctl_compat,
#endif
	.owner = THIS_MODULE,
};

#ifdef CONFIG_PM_SLEEP
static int tz_suspend(struct device *pdev)
{
	TZ_RESULT tzret = kree_pm_device_ops(MTEE_SUSPEND);

	return (tzret != TZ_RESULT_SUCCESS) ? -EBUSY : 0;
}

static int tz_resume(struct device *pdev)
{
	TZ_RESULT tzret = kree_pm_device_ops(MTEE_RESUME);

	return (tzret != TZ_RESULT_SUCCESS) ? -EBUSY : 0;
}

static int tz_suspend_late(struct device *pdev)
{
	TZ_RESULT tzret = kree_pm_device_ops(MTEE_SUSPEND_LATE);

	return (tzret != TZ_RESULT_SUCCESS) ? -EBUSY : 0;
}

static int tz_resume_early(struct device *pdev)
{
	TZ_RESULT tzret = kree_pm_device_ops(MTEE_RESUME_EARLY);

	return (tzret != TZ_RESULT_SUCCESS) ? -EBUSY : 0;
}
#endif

static const struct dev_pm_ops tz_pm_ops = {
#ifdef CONFIG_PM_SLEEP
	.suspend_late = tz_suspend_late,
	.freeze_late = tz_suspend_late,
	.resume_early = tz_resume_early,
	.thaw_early = tz_resume_early,
	SET_SYSTEM_SLEEP_PM_OPS(tz_suspend, tz_resume)
#endif
};

static struct class *pTzClass;
static struct device *pTzDevice;

/* Bring-up watcher: the first SMC has hung once with every other CPU
 * alive, so a CPU other than the caller's reports the pending call.
 */
static struct task_struct *tz_init_task;
static int tz_init_cpu;

static int tz_other_cpu(void)
{
	int cpu = cpumask_next(tz_init_cpu, cpu_online_mask);

	return cpu < nr_cpu_ids ? cpu : cpumask_first(cpu_online_mask);
}

static void tz_init_watch(struct work_struct *w)
{
	pr_warn("init: SYS_INIT still pending after 5 s, caller cpu %d, watcher cpu %d\n",
		tz_init_cpu, smp_processor_id());
	sched_show_task(tz_init_task);
}
static DECLARE_DELAYED_WORK(tz_init_watch_work, tz_init_watch);

static long tz_init_on_cpu0(void *arg)
{
	return KREE_InitTZ();
}

/* SYS_INIT itself, done once. The vendor kernel issues it at 0.3 s from
 * arch_initcall, before any other driver has touched the SoC; ours ran
 * from the platform probe seconds later. Keep it as early as 3.18's.
 */
static TZ_RESULT tz_sys_init_result = TZ_RESULT_ERROR_GENERIC;
static bool tz_sys_init_done;

static TZ_RESULT tz_sys_init_once(void)
{
	int ret;

	if (tz_sys_init_done)
		return tz_sys_init_result;
	tz_sys_init_done = true;

	ret = tz_window_init();
	if (ret)
		return TZ_RESULT_ERROR_GENERIC;

	pr_info("init: SMC into the TEE from cpu %d at EL%lu\n",
		smp_processor_id(), read_sysreg(CurrentEL) >> 2);
	tz_init_task = current;
	tz_init_cpu = smp_processor_id();
	schedule_delayed_work_on(tz_other_cpu(), &tz_init_watch_work, 5 * HZ);
	tz_sys_init_result = work_on_cpu(0, tz_init_on_cpu0, NULL);
	cancel_delayed_work_sync(&tz_init_watch_work);
	return tz_sys_init_result;
}

static int mtee_probe(struct platform_device *pdev)
{
	int ret;
	TZ_RESULT tzret;
	struct device_node *parent_node;

	parent_node = of_irq_find_parent(pdev->dev.of_node);
	if (parent_node)
		kree_set_sysirq_node(parent_node);
	else
		pr_warn("can't find interrupt-parent device node from mtee\n");

	ret = mtee_clks_init(pdev);
	if (ret)
		return ret;

	tz_client_dev = MKDEV(MAJOR_DEV_NUM, 0);

	ret = register_chrdev_region(tz_client_dev, 1, TZ_DEV_NAME);
	if (ret) {
		pr_warn("register device failed, ret:%d\n", ret);
		return ret;
	}

	cdev_init(&tz_client_cdev, &tz_client_fops);
	tz_client_cdev.owner = THIS_MODULE;

	ret = cdev_add(&tz_client_cdev, tz_client_dev, 1);
	if (ret < 0) {
		pr_warn("could not allocate chrdev, ret:%d\n", ret);
		return ret;
	}

	tzret = tz_sys_init_once();
	if (tzret != TZ_RESULT_SUCCESS) {
		pr_err("TZ init failed: %d (%s)\n", (int)tzret,
		       TZ_GetErrorString(tzret));
		return -ENODEV;
	}
	pr_info("init: TEE answered, sessions next\n");

	kree_irq_init();
	kree_pm_init();

	/* The vendor kernel keeps these two helpers running beside the TEE:
	 * a monotonic-counter heartbeat and the secure-clock updater.
	 */
	kthread_run(update_counter_thread, NULL, "update_tz_counter");
	kthread_run(update_securetime_thread_gb, NULL, "update_securetime_gb");
	tz_gcpu_init_done();

	pTzClass = class_create(TZ_DEV_NAME);
	if (IS_ERR(pTzClass)) {
		ret = PTR_ERR(pTzClass);
		pr_warn("could not create class, ret:%d\n", ret);
		return ret;
	}
	pTzDevice = device_create(pTzClass, NULL, tz_client_dev, NULL,
				  TZ_DEV_NAME);
	pr_info("ready: /dev/%s\n", TZ_DEV_NAME);

	return 0;
}

static const struct of_device_id mtee_of_match[] = {
	{ .compatible = "mediatek,mtee", },
	{ }
};
MODULE_DEVICE_TABLE(of, mtee_of_match);

static struct platform_driver tz_driver = {
	.probe = mtee_probe,
	.driver = {
		.name = TZ_DEVNAME,
		.pm = &tz_pm_ops,
		.of_match_table = mtee_of_match,
	},
};

/* Control experiment: no SMC at all, to see whether the bad-boot class
 * needs the TEE. Leaves FBE and the larb TEE config unavailable.
 */
extern bool tz_no_mtee;
static bool tz_disable;
module_param_named(disable, tz_disable, bool, 0444);

static int __init tz_client_init(void)
{
	struct arm_smccc_res res;

	if (tz_disable) {
		pr_info("init: disabled by parameter, no TEE this boot\n");
		return 0;
	}
	/* MTEE's BL31 predates SMCCC 1.0; upstream TF-A runs OP-TEE instead */
	arm_smccc_smc(ARM_SMCCC_VERSION_FUNC_ID, 0, 0, 0, 0, 0, 0, 0, &res);
	if ((s32)res.a0 >= 0x10000) {
		pr_info("init: firmware SMCCC %#lx is not MTEE's, no TEE client\n", res.a0);
		tz_no_mtee = true;
		return 0;
	}
	tz_sys_init_once();
	return platform_driver_register(&tz_driver);
}
arch_initcall(tz_client_init);
