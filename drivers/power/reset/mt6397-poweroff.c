// SPDX-License-Identifier: GPL-2.0
/*
 * MT6397 RTC power-off, after the vendor mt_power_off(): pull PWRBB low through the
 * MT6397 RTC. With a charger in, mark KPOC and reset through the RGU without
 * the bypass-power-key bit, as the vendor "kpoc" reboot does, so LK shows the
 * charging screen. PSCI SYSTEM_OFF parks in wfi instead.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/memremap.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

#define MT6397_BBPU_AUTO		BIT(3)
#define MT6397_BBPU_PWREN		BIT(0)
#define MT6397_CHR_CON0		0x0000
#define MT6397_RGS_CHRDET		BIT(5)
#define MT6397_RTC_PDN1		0x2c
#define MT6397_PDN1_KPOC		BIT(14)

#define RGU_MODE		0x00
#define RGU_MODE_KEY		0x22000000
#define RGU_MODE_EXTEN	BIT(2)
#define RGU_MODE_KEEP	~(BIT(0) | BIT(3) | BIT(4) | BIT(6) | 0xff000000)
#define RGU_RESTART		0x08
#define RGU_RESTART_KEY	0x1971
#define RGU_SWRST		0x14
#define RGU_SWRST_KEY	0x1209

struct mt6397_poweroff {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	void __iomem *rgu;
	u32 *minidump;
};

/* LK skips boot-mode select, KPOC included, to dump unless this reads 0. */
static void mt6397_poweroff_clear_minidump(struct mt6397_poweroff *p)
{
	if (p->minidump)
		WRITE_ONCE(*p->minidump, 0);
}

static int mt6397_poweroff_restart_prepare(struct sys_off_data *data)
{
	mt6397_poweroff_clear_minidump(data->cb_data);
	return NOTIFY_DONE;
}

static int mt6397_do_poweroff(struct sys_off_data *data)
{
	struct mt6397_poweroff *p = data->cb_data;
	unsigned int val;
	u32 mode;
	bool charger;

	mt6397_poweroff_clear_minidump(p);
	regmap_read(p->regmap, MT6397_CHR_CON0, &val);
	charger = val & MT6397_RGS_CHRDET;
	if (charger)
		goto kpoc;

	dev_emerg(p->dev, "pulling PWRBB low\n");
	regmap_write(p->regmap, p->base + RTC_BBPU,
		     RTC_BBPU_KEY | MT6397_BBPU_AUTO | MT6397_BBPU_PWREN);
	regmap_write(p->regmap, p->base + RTC_WRTGR_MT6397, 1);
	regmap_read_poll_timeout_atomic(p->regmap, p->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
	mdelay(1000);

	/* Still powered, or a charger: mark KPOC so LK boots power-off charging. */
kpoc:
	dev_emerg(p->dev, "charger=%d, resetting into power-off charging\n", charger);
	regmap_update_bits(p->regmap, p->base + MT6397_RTC_PDN1, MT6397_PDN1_KPOC, MT6397_PDN1_KPOC);
	regmap_write(p->regmap, p->base + RTC_WRTGR_MT6397, 1);
	regmap_read_poll_timeout_atomic(p->regmap, p->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
	writel(RGU_RESTART_KEY, p->rgu + RGU_RESTART);
	mode = readl(p->rgu + RGU_MODE) & RGU_MODE_KEEP;
	writel(mode | RGU_MODE_KEY | RGU_MODE_EXTEN, p->rgu + RGU_MODE);
	udelay(100);
	for (;;) {
		writel(RGU_SWRST_KEY, p->rgu + RGU_SWRST);
		mdelay(100);
	}
	return NOTIFY_DONE;
}

static int mt6397_poweroff_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6397_poweroff *p;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct resource *res, rgu;
	int ret;

	p = devm_kzalloc(&pdev->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	p->base = res->start;
	p->regmap = chip->regmap;
	p->dev = &pdev->dev;
	np = of_parse_phandle(pdev->dev.of_node, "mediatek,toprgu", 0);
	if (!np)
		return dev_err_probe(&pdev->dev, -EINVAL, "no mediatek,toprgu\n");
	ret = of_address_to_resource(np, 0, &rgu);
	of_node_put(np);
	if (ret)
		return ret;
	/* Mapped, not requested: the region belongs to the watchdog driver. */
	p->rgu = devm_ioremap(&pdev->dev, rgu.start, resource_size(&rgu));
	if (!p->rgu)
		return -ENOMEM;

	/* Optional: the bootloader's crash dump header. */
	np = of_parse_phandle(pdev->dev.of_node, "memory-region", 0);
	rmem = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (rmem) {
		p->minidump = devm_memremap(&pdev->dev, rmem->base, PAGE_SIZE, MEMREMAP_WC);
		if (IS_ERR(p->minidump))
			p->minidump = NULL;
	}

	ret = devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_RESTART_PREPARE,
					    SYS_OFF_PRIO_DEFAULT, mt6397_poweroff_restart_prepare, p);
	if (ret)
		return ret;

	return devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF,
					     SYS_OFF_PRIO_HIGH, mt6397_do_poweroff, p);
}

static const struct of_device_id mt6397_poweroff_of_match[] = {
	{ .compatible = "mediatek,mt6397-poweroff" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_poweroff_of_match);

static struct platform_driver mt6397_poweroff_driver = {
	.probe = mt6397_poweroff_probe,
	.driver = {
		.name = "mt6397-poweroff",
		.of_match_table = mt6397_poweroff_of_match,
	},
};
module_platform_driver(mt6397_poweroff_driver);

MODULE_DESCRIPTION("MT6397 RTC power-off");
MODULE_LICENSE("GPL");
