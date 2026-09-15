# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src)/include -I$(src)/include/trustzone -I$(src) -DTZ_SECURETIME_SUPPORT

obj-$(CONFIG_MTK_IN_HOUSE_TEE_SUPPORT) += tz_module.o
tz_module-y := tz_mod.o tz_system.o kree_mem.o tz_sys_ipc.o tz_irq.o tz_pm.o tz_clock.o tz_counter.o tz_secure_clock.o tz_fileio.o tz_gcpu.o
