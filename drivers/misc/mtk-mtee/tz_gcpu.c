// SPDX-License-Identifier: GPL-2.0
/*
 * GCPU (crypto engine) REE-side hook. The GCPU trusted application waits
 * for the kernel to report "init done" before it serves any client; the
 * vendor kernel's whole GCPU driver is this call plus suspend/resume.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include "trustzone/kree/system.h"
#include "tz_cross/ta_gcpu.h"

int tz_gcpu_call(uint32_t cmd)
{
	KREE_SESSION_HANDLE session;
	TZ_RESULT ret;

	ret = KREE_CreateSession(TZ_TA_GCPU_UUID, &session);
	if (ret != TZ_RESULT_SUCCESS) {
		pr_err("gcpu: create session failed: %#x\n", ret);
		return -ENODEV;
	}
	ret = KREE_TeeServiceCall(session, cmd, 0, NULL);
	if (ret != TZ_RESULT_SUCCESS)
		pr_err("gcpu: cmd %u failed: %#x\n", cmd, ret);
	KREE_CloseSession(session);
	return ret == TZ_RESULT_SUCCESS ? 0 : -EIO;
}

int tz_gcpu_init_done(void)
{
	int ret = tz_gcpu_call(TZCMD_GCPU_KERNEL_INIT_DONE);

	pr_info("gcpu: kernel init done reported: %d\n", ret);
	return ret;
}
