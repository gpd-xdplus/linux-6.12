// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8173 per-device serial number. The stock LK passes the fixed placeholder
 * androidboot.serialno=0123456789ABCDEF on every unit, so every device shares
 * one adb/USB/Build serial. Replace the placeholder in the saved command line,
 * before init reads it, with 16 hex digits hashed from the efuse hardware
 * random ID (HRID). Any other serial LK passes is left alone.
 */

#define pr_fmt(fmt) "mt8173-serialno: " fmt

#include <crypto/sha2.h>
#include <linux/hex.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>

#define EFUSE_HRID0	0x140
#define EFUSE_HRID1	0x144

static const char placeholder[] = "androidboot.serialno=0123456789ABCDEF";

static int __init mt8173_serialno_init(void)
{
	static const char domain[] = "xdplus-serialno";
	u8 digest[SHA256_DIGEST_SIZE];
	struct sha256_state sctx;
	struct device_node *np;
	void __iomem *base;
	char *p, *val;
	__le32 hrid[2];
	int i;

	p = strstr(saved_command_line, placeholder);
	if (!p)
		return 0;
	p += sizeof(placeholder) - 1;
	if (*p && *p != ' ')
		return 0;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt8173-efuse");
	if (!np)
		return 0;
	base = of_iomap(np, 0);
	of_node_put(np);
	if (!base)
		return -ENOMEM;
	hrid[0] = cpu_to_le32(readl(base + EFUSE_HRID0));
	hrid[1] = cpu_to_le32(readl(base + EFUSE_HRID1));
	iounmap(base);

	if (!hrid[0] && !hrid[1]) {
		pr_warn("HRID is blank, keeping the placeholder\n");
		return 0;
	}

	sha256_init(&sctx);
	sha256_update(&sctx, (const u8 *)domain, sizeof(domain) - 1);
	sha256_update(&sctx, (u8 *)hrid, sizeof(hrid));
	sha256_final(&sctx, digest);

	/* Same length as the placeholder: rewrite it in place. */
	val = p - 16;
	for (i = 0; i < 8; i++) {
		val[2 * i] = hex_asc_upper_hi(digest[i]);
		val[2 * i + 1] = hex_asc_upper_lo(digest[i]);
	}

	pr_info("serial %.16s\n", val);
	return 0;
}
late_initcall(mt8173_serialno_init);
