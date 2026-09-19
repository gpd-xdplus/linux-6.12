// SPDX-License-Identifier: GPL-2.0
/*
 * XD+ power-off, after the vendor mt_power_off(): pull PWRBB low through the
 * MT6397 RTC. With a charger present the PMIC stays up, so after a second
 * reset through the RGU without the bypass-power-key bit; LK then powers off
 * or enters power-off charging. PSCI SYSTEM_OFF parks in wfi instead.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

#define XD_BBPU_AUTO		BIT(3)
#define XD_BBPU_PWREN		BIT(0)
#define XD_RTC_PDN1		0x2c
#define XD_PDN1_KPOC		BIT(14)

#define XD_RGU_BASE		0x10007000
#define XD_WDT_MODE		0x00
#define XD_WDT_MODE_KEY		0x22000000
#define XD_WDT_MODE_EXTEN	BIT(2)
#define XD_WDT_MODE_KEEP	~(BIT(0) | BIT(3) | BIT(4) | BIT(6) | 0xff000000)
#define XD_WDT_RESTART		0x08
#define XD_WDT_RESTART_KEY	0x1971
#define XD_WDT_SWRST		0x14
#define XD_WDT_SWRST_KEY	0x1209

struct xd_pwroff {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	void __iomem *rgu;
};

static int xd_pwroff_do(struct sys_off_data *data)
{
	struct xd_pwroff *p = data->cb_data;
	unsigned int val;
	u32 mode;

	dev_emerg(p->dev, "pulling PWRBB low\n");
	regmap_write(p->regmap, p->base + RTC_BBPU,
		     RTC_BBPU_KEY | XD_BBPU_AUTO | XD_BBPU_PWREN);
	regmap_write(p->regmap, p->base + RTC_WRTGR_MT6397, 1);
	regmap_read_poll_timeout_atomic(p->regmap, p->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
	mdelay(1000);

	/* Still powered: charger in. Mark KPOC so LK boots power-off charging. */
	dev_emerg(p->dev, "still powered, resetting into power-off charging\n");
	regmap_update_bits(p->regmap, p->base + XD_RTC_PDN1, XD_PDN1_KPOC, XD_PDN1_KPOC);
	regmap_write(p->regmap, p->base + RTC_WRTGR_MT6397, 1);
	regmap_read_poll_timeout_atomic(p->regmap, p->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US, MTK_RTC_POLL_TIMEOUT);
	writel(XD_WDT_RESTART_KEY, p->rgu + XD_WDT_RESTART);
	mode = readl(p->rgu + XD_WDT_MODE) & XD_WDT_MODE_KEEP;
	writel(mode | XD_WDT_MODE_KEY | XD_WDT_MODE_EXTEN, p->rgu + XD_WDT_MODE);
	udelay(100);
	for (;;) {
		writel(XD_WDT_SWRST_KEY, p->rgu + XD_WDT_SWRST);
		mdelay(100);
	}
	return NOTIFY_DONE;
}

static int xd_pwroff_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct xd_pwroff *p;
	struct resource *res;

	p = devm_kzalloc(&pdev->dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	p->base = res->start;
	p->regmap = chip->regmap;
	p->dev = &pdev->dev;
	p->rgu = devm_ioremap(&pdev->dev, XD_RGU_BASE, 0x20);
	if (!p->rgu)
		return -ENOMEM;

	return devm_register_sys_off_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF,
					     SYS_OFF_PRIO_HIGH, xd_pwroff_do, p);
}

static struct platform_driver xd_pwroff_driver = {
	.probe = xd_pwroff_probe,
	.driver = {
		.name = "xd612-poweroff",
	},
};
module_platform_driver(xd_pwroff_driver);

MODULE_DESCRIPTION("XD+ MT6397 RTC power-off");
MODULE_LICENSE("GPL");
