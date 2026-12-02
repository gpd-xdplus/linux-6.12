// SPDX-License-Identifier: GPL-2.0
/*
 * LK reports its boot mode in /chosen atag,boot; the vendor kernel turns
 * power-off charging into androidboot.mode=charger. Do the same here.
 */
#include <linux/init.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>

#define LK_ATAG_BOOT		0x41000802
#define LK_BOOT_KPOC		8

static int __init mtk_lk_bootmode_init(void)
{
	static const char arg[] = " androidboot.mode=charger";
	struct device_node *np;
	const __le32 *tag;
	char *cmd;
	int len;

	np = of_find_node_by_path("/chosen");
	if (!np)
		return 0;
	tag = of_get_property(np, "atag,boot", &len);
	of_node_put(np);
	/* LK writes { size, tag, mode } little-endian, not as DT cells. */
	if (!tag || len < 12 || le32_to_cpu(tag[1]) != LK_ATAG_BOOT ||
	    le32_to_cpu(tag[2]) != LK_BOOT_KPOC)
		return 0;

	cmd = kmalloc(saved_command_line_len + sizeof(arg), GFP_KERNEL);
	if (!cmd)
		return 0;
	strcpy(cmd, saved_command_line);
	strcat(cmd, arg);
	saved_command_line = cmd;
	saved_command_line_len = strlen(cmd);
	pr_info("mtk-lk-bootmode: LK boot mode KPOC, appended androidboot.mode=charger\n");
	return 0;
}
core_initcall(mtk_lk_bootmode_init);
