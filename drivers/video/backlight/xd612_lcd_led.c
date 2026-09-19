// SPDX-License-Identifier: GPL-2.0
/*
 * XD+ Android lights HAL writes 0-255 to /sys/class/leds/lcd-backlight;
 * expose that LED and forward it to the panel's backlight device.
 */
#include <linux/backlight.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

struct xd_lcd_led {
	struct led_classdev cdev;
	struct backlight_device *bl;
};

static int xd_lcd_led_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct xd_lcd_led *p = container_of(cdev, struct xd_lcd_led, cdev);
	int max = p->bl->props.max_brightness;
	int level = DIV_ROUND_CLOSEST((int)value * max, LED_FULL);

	/* Any non-zero request stays visible. */
	if (value && !level)
		level = 1;
	return backlight_device_set_brightness(p->bl, level);
}

static int xd_lcd_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xd_lcd_led *p;
	int max;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->bl = devm_of_find_backlight(dev);
	if (IS_ERR_OR_NULL(p->bl))
		return p->bl ? PTR_ERR(p->bl) : -EPROBE_DEFER;

	max = p->bl->props.max_brightness;
	p->cdev.name = "lcd-backlight";
	p->cdev.max_brightness = LED_FULL;
	p->cdev.brightness = max ? DIV_ROUND_CLOSEST(p->bl->props.brightness * LED_FULL, max) : 0;
	p->cdev.brightness_set_blocking = xd_lcd_led_set;
	return devm_led_classdev_register(dev, &p->cdev);
}

static const struct of_device_id xd_lcd_led_of_match[] = {
	{ .compatible = "gpd,xdplus-lcd-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, xd_lcd_led_of_match);

static struct platform_driver xd_lcd_led_driver = {
	.probe = xd_lcd_led_probe,
	.driver = {
		.name = "xd612-lcd-led",
		.of_match_table = xd_lcd_led_of_match,
	},
};
module_platform_driver(xd_lcd_led_driver);

MODULE_DESCRIPTION("XD+ lcd-backlight LED bridge");
MODULE_LICENSE("GPL");
