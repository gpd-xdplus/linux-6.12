/* SPDX-License-Identifier: GPL-2.0-only */
/* Raw MT6397 FGADC access for the vendor gauge (xdplus_battery). */
#ifndef __MT6397_FGADC_H__
#define __MT6397_FGADC_H__

#include <linux/power_supply.h>
#include <linux/types.h>

int mt6397_fgadc_vendor_cmd(struct power_supply *psy, u16 cmd);
int mt6397_fgadc_vendor_latch(struct power_supply *psy, u16 cmd, u16 regs[4]);

#endif
