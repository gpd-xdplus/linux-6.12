// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8173 dynamic clock management (DCM): clock gating for the CPU clusters,
 * the bus fabric, the CCI and the infra/peri buses, programmed once at boot
 * as the vendor 3.18 kernel's mt_dcm.c does. Mainline has no MT8173 DCM code,
 * and without it these clocks run ungated at idle.
 */

#define pr_fmt(fmt) "mt8173-dcm: " fmt

#include <linux/init.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/regmap.h>

#define BUS_FABRIC_DCM_CTRL	0x0668
#define L2C_SRAM_CTRL		0x0648
#define CCI_CLK_CTRL		0x0660
#define MP0_SYNC_DCM_DIV	0x0080
#define MP1_SYNC_DCM_DIV	0x029c
#define INFRA_TOPCKGEN_DCMCTL	0x0010
#define PERI_GLOBALCON_DCMCTL	0x0050

static int __init mt8173_dcm_init(void)
{
	struct regmap *mcu, *infra, *peri;

	if (!of_machine_is_compatible("mediatek,mt8173"))
		return 0;

	mcu = syscon_regmap_lookup_by_compatible("mediatek,mt8173-mcucfg");
	infra = syscon_regmap_lookup_by_compatible("mediatek,mt8173-infracfg");
	peri = syscon_regmap_lookup_by_compatible("mediatek,mt8173-pericfg");
	if (IS_ERR(mcu) || IS_ERR(infra) || IS_ERR(peri)) {
		pr_err("syscon lookup failed\n");
		return 0;
	}

	regmap_write(mcu, BUS_FABRIC_DCM_CTRL, 0xffeffdaf);
	regmap_set_bits(mcu, L2C_SRAM_CTRL, 0x1);
	regmap_set_bits(mcu, CCI_CLK_CTRL, 0x100);

	/* Cluster sync DCM: set the divider, then pulse the update bit. */
	regmap_set_bits(mcu, MP0_SYNC_DCM_DIV, 0x6);
	regmap_set_bits(mcu, MP0_SYNC_DCM_DIV, 0x40);
	regmap_clear_bits(mcu, MP0_SYNC_DCM_DIV, 0x40);
	regmap_set_bits(mcu, MP0_SYNC_DCM_DIV, 0x1);
	regmap_set_bits(mcu, MP1_SYNC_DCM_DIV, 0xc0000);
	regmap_set_bits(mcu, MP1_SYNC_DCM_DIV, 0x20000);
	regmap_clear_bits(mcu, MP1_SYNC_DCM_DIV, 0x20000);
	regmap_set_bits(mcu, MP1_SYNC_DCM_DIV, 0x10000);

	regmap_set_bits(infra, INFRA_TOPCKGEN_DCMCTL, 0x771);
	regmap_update_bits(peri, PERI_GLOBALCON_DCMCTL, 0x1ff3, 0xf3);

	pr_info("enabled\n");
	return 0;
}
late_initcall(mt8173_dcm_init);
