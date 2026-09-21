// SPDX-License-Identifier: GPL-2.0-only
/*
 * LED driver for the three ISINK current sinks of the MediaTek MT6397 PMIC.
 *
 * The sinks run in PWM mode at a fixed 4 mA step; brightness maps onto the
 * 5-bit dimming duty. The register layout is per function, not per channel,
 * so this does not share code with leds-mt6323.
 */
#include <linux/bitfield.h>
#include <linux/leds.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define MT6397_TOP_CKPDN_CLR		0x0106
#define MT6397_TOP_CKPDN2_CLR		0x010c
#define MT6397_DRV_CK_PDN		BIT(7)

/* Duty and frequency of channel n, plus the RSV2 bits in the third one */
#define MT6397_ISINKS_DIM(n)		(0x056c + 2 * (n))
#define MT6397_ISINK_DUTY_MASK		GENMASK(12, 8)
#define MT6397_ISINK_FSEL_MASK		GENMASK(4, 0)
#define MT6397_ISINKS_CON2		0x0570
#define MT6397_ISINK_RSV2(n)		BIT(13 + (n))
#define MT6397_ISINKS_CON3		0x0572
#define MT6397_ISINK_CH_EN(n)		BIT(8 + (n))
#define MT6397_ISINKS_MODE(n)		(0x0574 + 2 * (n))
#define MT6397_ISINK_STEP_MASK		GENMASK(14, 12)
#define MT6397_ISINK_MODE_MASK		GENMASK(9, 8)

#define MT6397_ISINK_STEP_4MA		3
#define MT6397_ISINK_FSEL_250HZ		11
#define MT6397_MAX_BRIGHTNESS		32
#define MT6397_MAX_LEDS			3

struct mt6397_leds;

struct mt6397_led {
	struct led_classdev cdev;
	struct mt6397_leds *parent;
	unsigned int ch;
};

struct mt6397_leds {
	struct regmap *regmap;
	/*
	 * The indicator anode sits on the panel rail, which the display
	 * pipeline drops when it runtime-suspends. An enabled sink then
	 * lights nothing, so the rail is held for as long as any channel is.
	 */
	struct regulator *vled;
	unsigned int lit;
	/* ISINKS_CON2 is shared between channels, as is the rail above */
	struct mutex lock;
	struct mt6397_led led[MT6397_MAX_LEDS];
};

static int mt6397_led_supply(struct mt6397_leds *leds, unsigned int ch, bool on)
{
	bool was = leds->lit;
	int ret = 0;

	if (!leds->vled)
		return 0;
	if (on)
		leds->lit |= BIT(ch);
	else
		leds->lit &= ~BIT(ch);
	if (!was && leds->lit)
		ret = regulator_enable(leds->vled);
	else if (was && !leds->lit)
		ret = regulator_disable(leds->vled);
	return ret;
}

static int mt6397_led_set(struct led_classdev *cdev,
			  enum led_brightness brightness)
{
	struct mt6397_led *led = container_of(cdev, struct mt6397_led, cdev);
	struct regmap *map = led->parent->regmap;
	unsigned int ch = led->ch;
	int ret;

	mutex_lock(&led->parent->lock);

	if (brightness) {
		ret = mt6397_led_supply(led->parent, ch, true);
		if (ret)
			goto out;
	}

	if (!brightness) {
		ret = regmap_update_bits(map, MT6397_ISINKS_CON3,
					 MT6397_ISINK_CH_EN(ch), 0);
		if (!ret)
			ret = regmap_update_bits(map, MT6397_ISINKS_CON2,
						 MT6397_ISINK_RSV2(ch), 0);
		mt6397_led_supply(led->parent, ch, false);
		goto out;
	}

	ret = regmap_update_bits(map, MT6397_ISINKS_MODE(ch),
				 MT6397_ISINK_STEP_MASK | MT6397_ISINK_MODE_MASK,
				 FIELD_PREP(MT6397_ISINK_STEP_MASK,
					    MT6397_ISINK_STEP_4MA));
	if (ret)
		goto out;

	ret = regmap_update_bits(map, MT6397_ISINKS_DIM(ch),
				 MT6397_ISINK_DUTY_MASK | MT6397_ISINK_FSEL_MASK,
				 FIELD_PREP(MT6397_ISINK_DUTY_MASK,
					    brightness - 1) |
				 FIELD_PREP(MT6397_ISINK_FSEL_MASK,
					    MT6397_ISINK_FSEL_250HZ));
	if (ret)
		goto out;

	ret = regmap_write(map, MT6397_TOP_CKPDN_CLR, MT6397_DRV_CK_PDN);
	if (ret)
		goto out;
	ret = regmap_write(map, MT6397_TOP_CKPDN2_CLR, MT6397_DRV_CK_PDN);
	if (ret)
		goto out;

	ret = regmap_update_bits(map, MT6397_ISINKS_CON2,
				 MT6397_ISINK_RSV2(ch), MT6397_ISINK_RSV2(ch));
	if (!ret)
		ret = regmap_update_bits(map, MT6397_ISINKS_CON3,
					 MT6397_ISINK_CH_EN(ch),
					 MT6397_ISINK_CH_EN(ch));
out:
	mutex_unlock(&led->parent->lock);
	return ret;
}

static int mt6397_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *hw = dev_get_drvdata(dev->parent);
	struct mt6397_leds *leds;
	struct device_node *child;
	int ret;

	leds = devm_kzalloc(dev, sizeof(*leds), GFP_KERNEL);
	if (!leds)
		return -ENOMEM;

	leds->regmap = hw->regmap;
	mutex_init(&leds->lock);

	leds->vled = devm_regulator_get_optional(dev, "vled");
	if (IS_ERR(leds->vled)) {
		if (PTR_ERR(leds->vled) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		leds->vled = NULL;
	}

	for_each_available_child_of_node(dev_of_node(dev), child) {
		struct led_init_data init_data = {
			.fwnode = of_fwnode_handle(child),
		};
		struct mt6397_led *led;
		u32 reg;

		ret = of_property_read_u32(child, "reg", &reg);
		if (ret || reg >= MT6397_MAX_LEDS || leds->led[reg].parent) {
			dev_err(dev, "bad or duplicate reg in %pOF\n", child);
			of_node_put(child);
			return -EINVAL;
		}

		led = &leds->led[reg];
		led->parent = leds;
		led->ch = reg;
		led->cdev.max_brightness = MT6397_MAX_BRIGHTNESS;
		led->cdev.brightness_set_blocking = mt6397_led_set;

		ret = devm_led_classdev_register_ext(dev, &led->cdev,
						     &init_data);
		if (ret) {
			of_node_put(child);
			return dev_err_probe(dev, ret, "register %pOF\n",
					     child);
		}
	}

	return 0;
}

static const struct of_device_id mt6397_led_dt_match[] = {
	{ .compatible = "mediatek,mt6397-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_led_dt_match);

static struct platform_driver mt6397_led_driver = {
	.probe = mt6397_led_probe,
	.driver = {
		.name = "mt6397-led",
		.of_match_table = mt6397_led_dt_match,
	},
};
module_platform_driver(mt6397_led_driver);

MODULE_DESCRIPTION("LED driver for the MediaTek MT6397 PMIC current sinks");
MODULE_LICENSE("GPL");
