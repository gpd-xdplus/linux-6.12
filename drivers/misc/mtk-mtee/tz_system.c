// SPDX-License-Identifier: GPL-2.0-only
/*
 * MTK in-house TEE (MTEE) session layer: the SMC into the secure world and
 * the REE-service loop the TEE drives back through it.
 *
 * Ported from the vendor 3.18 tz_system.c. The SMC contract is unchanged:
 * x0 = SMC_MTEE_SERVICE_CALL, x1 = session, x2 = command, x3 = paramTypes,
 * x4 = MTEEC_PARAM[4] (kernel VA), x5 = REE service buffer (kernel VA).
 * On return x1 != 0 means the TEE wants a REE service (op in x2) before the
 * call can complete; the answer goes back in x1 with x2/x3 preserved.
 * x3 carries the TZ_RESULT once x1 is 0.
 *
 * Every pointer the TEE receives is a kernel virtual address that the
 * vendor kernel took from its linear map. Whether the TEE walks our page
 * tables or subtracts the 3.18 linear-map offset is not known, so every
 * buffer that crosses lives in one reserved physical window that this
 * driver maps at exactly the VA the 3.18 kernel would have used for it.
 * Both readings of the firmware then land on the same bytes.
 *
 * Copyright (C) 2015 MediaTek Inc.
 */

#define pr_fmt(fmt) "mtee: " fmt

#include <linux/arm-smccc.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/uaccess.h>
#include <linux/spinlock.h>
#include <linux/bitmap.h>
#include <linux/io.h>
#include <asm/pgtable.h>

#include "tz_cross/trustzone.h"
#include "tz_cross/ta_system.h"
#include "trustzone/kree/system.h"
#include "kree_int.h"
#include "sys_ipc.h"
#include "kree/mem.h"

#define SMC_MTEE_SERVICE_CALL	0x32000008
#define SMC_UNK			0xffffffff

/* The reserved "mtee-window" node in the DTS, and where the vendor 3.18
 * kernel (39-bit VA, PAGE_OFFSET 0xffffffc000000000, DRAM at 0x40000000)
 * would have mapped it.
 */
#define TZ_WIN_PHYS		0x61000000UL
#define TZ_WIN_SIZE		SZ_2M
#define TZ_318_LINEAR_DELTA	(0xffffffc000000000UL - 0x40000000UL)
#define TZ_WIN_VIRT		(TZ_WIN_PHYS + TZ_318_LINEAR_DELTA)

/* One call's worth of TEE-visible memory */
struct tz_slot {
	u8 ree[REE_SERVICE_BUFFER_SIZE];
	MTEEC_PARAM param[4];
	u8 bounce[4][TEE_PARAM_MEM_LIMIT];
} __aligned(64);

#define TZ_SLOT_SIZE		ALIGN(sizeof(struct tz_slot), SZ_32K)
#define TZ_NSLOTS		(TZ_WIN_SIZE / TZ_SLOT_SIZE)

static struct tz_slot *tz_win;
static DECLARE_BITMAP(tz_slot_used, 64);
static DEFINE_SPINLOCK(tz_slot_lock);

static bool tz_trace;
module_param_named(trace, tz_trace, bool, 0644);

static struct tz_slot *tz_slot_get(void)
{
	unsigned long flags;
	int i;

	if (!tz_win)
		return NULL;

	spin_lock_irqsave(&tz_slot_lock, flags);
	i = find_first_zero_bit(tz_slot_used, TZ_NSLOTS);
	if (i < TZ_NSLOTS)
		set_bit(i, tz_slot_used);
	spin_unlock_irqrestore(&tz_slot_lock, flags);

	if (i >= TZ_NSLOTS) {
		pr_warn_ratelimited("no free call slot (%d in flight)\n",
				    (int)TZ_NSLOTS);
		return NULL;
	}
	return (struct tz_slot *)((u8 *)tz_win + i * TZ_SLOT_SIZE);
}

static void tz_slot_put(struct tz_slot *s)
{
	unsigned long flags;
	int i = ((u8 *)s - (u8 *)tz_win) / TZ_SLOT_SIZE;

	spin_lock_irqsave(&tz_slot_lock, flags);
	clear_bit(i, tz_slot_used);
	spin_unlock_irqrestore(&tz_slot_lock, flags);
}

/* Raw kernel page-table mapping at a chosen VA. create_pgd_mapping()
 * refuses init_mm, and the vmalloc allocator cannot hand out a fixed
 * address, so use the helper the ioremap path itself is built on.
 */
int vmap_page_range(unsigned long addr, unsigned long end,
		    phys_addr_t phys_addr, pgprot_t prot);

int tz_window_init(void)
{
	int ret;

	BUILD_BUG_ON(TZ_NSLOTS > 64);

	ret = vmap_page_range(TZ_WIN_VIRT, TZ_WIN_VIRT + TZ_WIN_SIZE,
			      TZ_WIN_PHYS, PAGE_KERNEL);
	if (ret) {
		pr_err("call window map failed: %d\n", ret);
		return ret;
	}
	tz_win = (struct tz_slot *)TZ_WIN_VIRT;
	memset(tz_win, 0, TZ_WIN_SIZE);

	pr_info("call window: phys %#lx at va %#lx, %d slots of %lu\n",
		TZ_WIN_PHYS, TZ_WIN_VIRT, (int)TZ_NSLOTS,
		(unsigned long)TZ_SLOT_SIZE);
	return 0;
}

static TZ_RESULT KREE_ServPuts(u32 op, u8 param[REE_SERVICE_BUFFER_SIZE]);
static TZ_RESULT KREE_ServUSleep(u32 op, u8 param[REE_SERVICE_BUFFER_SIZE]);
static TZ_RESULT tz_ree_service(u32 op, u8 param[REE_SERVICE_BUFFER_SIZE]);
static TZ_RESULT KREE_ServThread_Create(u32 op,
					u8 uparam[REE_SERVICE_BUFFER_SIZE]);
static TZ_RESULT KREE_ServGetChunkmemPool(u32 op,
					  u8 uparam[REE_SERVICE_BUFFER_SIZE]);
static TZ_RESULT KREE_ServReleaseChunkmemPool(u32 op,
					      u8 uparam[REE_SERVICE_BUFFER_SIZE]);

/* Indexed by enum ReeServiceCommand; the TEE picks the slot, so the order
 * is ABI and must stay exactly the vendor one.
 */
static const KREE_REE_Service_Func ree_service_funcs[] = {
	0,
	KREE_ServPuts,
	KREE_ServUSleep,
	KREE_ServMutexCreate,
	KREE_ServMutexDestroy,
	KREE_ServMutexLock,
	KREE_ServMutexUnlock,
	KREE_ServMutexTrylock,
	KREE_ServMutexIslock,
	KREE_ServSemaphoreCreate,
	KREE_ServSemaphoreDestroy,
	KREE_ServSemaphoreDown,
	KREE_ServSemaphoreDownTimeout,
	KREE_ServSemaphoreDowntrylock,
	KREE_ServSemaphoreUp,
	KREE_ServRequestIrq,
	KREE_ServEnableIrq,
	KREE_ServEnableClock,
	KREE_ServDisableClock,
	KREE_ServThread_Create,
	KREE_ServSemaphoreDownInterruptible,
	KREE_ServGetChunkmemPool,
	KREE_ServReleaseChunkmemPool,
};

#define ree_service_funcs_num ARRAY_SIZE(ree_service_funcs)

static u32 tz_smc(u32 handle, u32 op, u32 types, struct tz_slot *s)
{
	struct arm_smccc_res res;

	if (tz_trace)
		pr_info("smc h=%#x cmd=%u types=%#x\n", handle, op, types);

	arm_smccc_smc(SMC_MTEE_SERVICE_CALL, handle, op, types,
		      (unsigned long)s->param, (unsigned long)s->ree,
		      0, 0, &res);

	while (res.a1 != 0 && res.a0 != SMC_UNK) {
		/* REE service requested: a2 is the op, data in the buffer */
		u32 sret = tz_ree_service(res.a2, s->ree);

		if (tz_trace)
			pr_info("ree op=%lu -> %#x\n", res.a2, sret);

		arm_smccc_smc(SMC_MTEE_SERVICE_CALL, sret, res.a2, res.a3,
			      0, 0, 0, 0, &res);
	}

	if (tz_trace)
		pr_info("smc h=%#x cmd=%u -> a0=%#lx a1=%#lx ret=%#lx\n",
			handle, op, res.a0, res.a1, res.a3);

	return res.a3;
}

/* The one call path: stage the parameters into a window slot, SMC, copy
 * back. MEM params are bounced whatever memory they point at; VALUE and
 * MEMREF params cross by value.
 */
static TZ_RESULT tz_call(KREE_SESSION_HANDLE handle, uint32_t command,
			 uint32_t paramTypes, MTEEC_PARAM oparam[4])
{
	struct tz_slot *s;
	uint32_t tmpTypes;
	TZ_RESULT ret;
	int i;

	s = tz_slot_get();
	if (!s)
		return TZ_RESULT_ERROR_OUT_OF_MEMORY;

	memset(s->param, 0, sizeof(s->param));
	tmpTypes = paramTypes;
	for (i = 0; tmpTypes; i++) {
		TZ_PARAM_TYPES type = tmpTypes & 0xff;

		tmpTypes >>= 8;
		switch (type) {
		case TZPT_VALUE_INPUT:
		case TZPT_VALUE_INOUT:
		case TZPT_MEMREF_INPUT:
		case TZPT_MEMREF_OUTPUT:
		case TZPT_MEMREF_INOUT:
			s->param[i] = oparam[i];
			break;
		case TZPT_VALUE_OUTPUT:
		case TZPT_NONE:
			break;

		case TZPT_MEM_INPUT:
		case TZPT_MEM_OUTPUT:
		case TZPT_MEM_INOUT:
			if (oparam[i].mem.size > TEE_PARAM_MEM_LIMIT) {
				ret = TZ_RESULT_ERROR_OUT_OF_MEMORY;
				goto out;
			}
			s->param[i].mem.buffer = s->bounce[i];
			s->param[i].mem.size = oparam[i].mem.size;
			if (type != TZPT_MEM_OUTPUT && oparam[i].mem.buffer)
				memcpy(s->bounce[i], oparam[i].mem.buffer,
				       oparam[i].mem.size);
			break;

		default:
			ret = TZ_RESULT_ERROR_BAD_FORMAT;
			goto out;
		}
	}

	ret = tz_smc(handle, command, paramTypes, s);

	tmpTypes = paramTypes;
	for (i = 0; tmpTypes; i++) {
		TZ_PARAM_TYPES type = tmpTypes & 0xff;

		tmpTypes >>= 8;
		switch (type) {
		case TZPT_VALUE_OUTPUT:
		case TZPT_VALUE_INOUT:
			oparam[i] = s->param[i];
			break;
		case TZPT_MEM_OUTPUT:
		case TZPT_MEM_INOUT:
			if (oparam[i].mem.buffer)
				memcpy(oparam[i].mem.buffer, s->bounce[i],
				       oparam[i].mem.size);
			break;
		default:
			break;
		}
	}

out:
	tz_slot_put(s);
	return ret;
}

TZ_RESULT KREE_TeeServiceCallNoCheck(KREE_SESSION_HANDLE handle,
				     uint32_t command, uint32_t paramTypes,
				     MTEEC_PARAM param[4])
{
	return tz_call(handle, command, paramTypes, param);
}

TZ_RESULT KREE_TeeServiceCall(KREE_SESSION_HANDLE handle, uint32_t command,
			      uint32_t paramTypes, MTEEC_PARAM oparam[4])
{
	return tz_call(handle, command, paramTypes, oparam);
}
EXPORT_SYMBOL(KREE_TeeServiceCall);

static TZ_RESULT KREE_ServPuts(u32 op, u8 param[REE_SERVICE_BUFFER_SIZE])
{
	param[REE_SERVICE_BUFFER_SIZE - 1] = 0;
	pr_warn("tee: %s", param);
	return TZ_RESULT_SUCCESS;
}

static TZ_RESULT KREE_ServUSleep(u32 op, u8 uparam[REE_SERVICE_BUFFER_SIZE])
{
	struct ree_service_usleep *param = (struct ree_service_usleep *)uparam;

	usleep_range(param->ustime - 1, param->ustime);
	return TZ_RESULT_SUCCESS;
}

static int kree_thread_function(void *arg)
{
	MTEEC_PARAM param[4];
	uint32_t paramTypes;
	int ret;
	struct REE_THREAD_INFO *info = arg;

	paramTypes = TZ_ParamTypes2(TZPT_VALUE_INPUT, TZPT_VALUE_OUTPUT);
	param[0].value.a = info->handle;
	kfree(info);

	ret = KREE_TeeServiceCall(MTEE_SESSION_HANDLE_SYSTEM,
				  TZCMD_SYS_THREAD_CREATE, paramTypes, param);
	return ret;
}

static TZ_RESULT KREE_ServThread_Create(u32 op,
					u8 uparam[REE_SERVICE_BUFFER_SIZE])
{
	struct REE_THREAD_INFO *info;

	info = kmalloc(sizeof(*info), GFP_KERNEL);
	if (!info)
		return TZ_RESULT_ERROR_OUT_OF_MEMORY;

	memcpy(info, uparam, sizeof(*info));
	info->name[MTEE_THREAD_NAME_NUM - 1] = 0;

	if (IS_ERR(kthread_run(kree_thread_function, info, "%s", info->name)))
		return TZ_RESULT_ERROR_GENERIC;

	return TZ_RESULT_SUCCESS;
}

/* The vendor tree backed these with a "shared-secure-pool" CMA region that
 * this device's DT never declared, so the 3.18 build answered them with a
 * failure too. Keep the slots so the table indices stay the TEE's.
 */
static TZ_RESULT KREE_ServGetChunkmemPool(u32 op,
					  u8 uparam[REE_SERVICE_BUFFER_SIZE])
{
	pr_warn("secure chunk memory pool requested; none configured\n");
	return TZ_RESULT_ERROR_OUT_OF_MEMORY;
}

static TZ_RESULT KREE_ServReleaseChunkmemPool(u32 op,
					      u8 uparam[REE_SERVICE_BUFFER_SIZE])
{
	return TZ_RESULT_ERROR_GENERIC;
}

static TZ_RESULT tz_ree_service(u32 op, u8 param[REE_SERVICE_BUFFER_SIZE])
{
	KREE_REE_Service_Func func;

	if (op >= ree_service_funcs_num)
		return TZ_RESULT_ERROR_BAD_PARAMETERS;

	func = ree_service_funcs[op];
	if (!func)
		return TZ_RESULT_ERROR_BAD_PARAMETERS;

	return func(op, param);
}

TZ_RESULT KREE_InitTZ(void)
{
	MTEEC_PARAM param[4];

	return KREE_TeeServiceCall(MTEE_SESSION_HANDLE_SYSTEM, TZCMD_SYS_INIT,
				   TZPT_NONE, param);
}

TZ_RESULT KREE_CreateSession(const char *ta_uuid, KREE_SESSION_HANDLE *pHandle)
{
	uint32_t paramTypes;
	MTEEC_PARAM param[4];
	TZ_RESULT ret;

	if (!ta_uuid || !pHandle)
		return TZ_RESULT_ERROR_BAD_PARAMETERS;

	param[0].mem.buffer = (char *)ta_uuid;
	param[0].mem.size = strlen(ta_uuid) + 1;
	paramTypes = TZ_ParamTypes2(TZPT_MEM_INPUT, TZPT_VALUE_OUTPUT);

	ret = KREE_TeeServiceCall(MTEE_SESSION_HANDLE_SYSTEM,
				  TZCMD_SYS_SESSION_CREATE, paramTypes, param);
	if (ret == TZ_RESULT_SUCCESS)
		*pHandle = (KREE_SESSION_HANDLE)param[1].value.a;

	return ret;
}
EXPORT_SYMBOL(KREE_CreateSession);

TZ_RESULT KREE_CloseSession(KREE_SESSION_HANDLE handle)
{
	MTEEC_PARAM param[4];

	param[0].value.a = handle;
	return KREE_TeeServiceCall(MTEE_SESSION_HANDLE_SYSTEM,
				   TZCMD_SYS_SESSION_CLOSE,
				   TZ_ParamTypes1(TZPT_VALUE_INPUT), param);
}
EXPORT_SYMBOL(KREE_CloseSession);

#include "tz_cross/tz_error_strings.h"

const char *TZ_GetErrorString(TZ_RESULT res)
{
	return _TZ_GetErrorString(res);
}
EXPORT_SYMBOL(TZ_GetErrorString);
