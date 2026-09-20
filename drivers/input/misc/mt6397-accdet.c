// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6397 PMIC accessory (headset) detect.
 *
 * Two independent signals decide what is in the jack. A board GPIO is the
 * jack's presence switch and says whether anything is plugged in at all;
 * the PMIC's own comparator then says whether that something has a
 * microphone. The PMIC alone cannot tell "unplugged" from "plugged with a
 * button held", so the GPIO is the authority on presence.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/registers.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

/* TOP_CKPDN / TOP_RST_CON / INT_CON1 bits, written through set/clr aliases */
#define MT6397_ACCDET_CK_PDN		BIT(14)
#define MT6397_ACCDET_RST		BIT(4)
#define MT6397_ACCDET_INT_EN		BIT(2)

/* CON1: enable */
#define MT6397_ACCDET_EN		BIT(0)

/* CON2: comparator, threshold and mic-bias PWM, plus their idle bits */
#define MT6397_ACCDET_PWM_EN		GENMASK(2, 0)
#define MT6397_ACCDET_PWM_IDLE		GENMASK(6, 4)

/* CON5 */
#define MT6397_ACCDET_FALL_DELAY	BIT(15)
#define MT6397_ACCDET_RISE_DELAY	GENMASK(14, 0)

/* CON11: bit 0 reports, bit 8 is a clear latch, bit 15 must be preserved */
#define MT6397_ACCDET_IRQ		BIT(0)
#define MT6397_ACCDET_IRQ_CLR		BIT(8)
#define MT6397_ACCDET_IRQ_KEEP		BIT(15)

/* CON13: the debounced two-bit comparator result */
#define MT6397_ACCDET_MEM_IN		GENMASK(7, 6)

/*
 * Comparator states. The hardware cannot distinguish a 3-pole plug from a
 * 4-pole one with its button held: both pull the sense line low.
 */
#define MT6397_ACCDET_AB_LOW		0	/* no mic, or a button down */
#define MT6397_ACCDET_AB_MIC		1	/* mic bias loaded: 4-pole */
#define MT6397_ACCDET_AB_OPEN		3	/* open circuit */

/*
 * CON0 doubles as the mode register the vendor calls ACCDET_RSV. Bit 5
 * routes the sense line into AUXADC channel 5 for a button read.
 */
#define MT6397_ACCDET_RSV_ADC_ON	0x10b0
#define MT6397_ACCDET_RSV_ADC_OFF	0x1090

/*
 * Button thresholds in millivolts, from the vendor. A press pulls the
 * sense line down by an amount the button's series resistor picks.
 */
#define MT6397_ACCDET_KEY_MAX_MV	500
#define MT6397_ACCDET_KEY_NEXT_MV	240
#define MT6397_ACCDET_KEY_PREV_MV	90

#define MT6397_ACCDET_IRQ_POLL_US	200
#define MT6397_ACCDET_IRQ_TIMEOUT_US	60000
/*
 * Armed from the first edge and never re-armed, so contact chatter cannot
 * postpone the update indefinitely.
 */
#define MT6397_ACCDET_SETTLE_MS		150

struct mt6397_accdet {
	struct regmap *regmap;
	struct input_dev *input;
	struct device *dev;
	struct gpio_desc *jack_gpio;
	struct iio_channel *key_adc;
	struct delayed_work jack_work;
	bool plugged;
	bool has_mic;
	/* Key currently held, 0 when none. */
	unsigned int key_down;
	/* PWM and debounce timings, from firmware */
	u32 pwm_width;
	u32 pwm_thresh;
	u32 fall_delay;
	u32 rise_delay;
	u32 debounce0;
	u32 debounce1;
	u32 debounce3;
};

static void mt6397_accdet_hw_init(struct mt6397_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_write(map, MT6397_TOP_CKPDN_CLR, MT6397_ACCDET_CK_PDN);

	regmap_write(map, MT6397_TOP_RST_CON_SET, MT6397_ACCDET_RST);
	regmap_write(map, MT6397_TOP_RST_CON_CLR, MT6397_ACCDET_RST);

	/* Both PWM values are programmed as "period minus one". */
	regmap_write(map, MT6397_ACCDET_CON3, accdet->pwm_width - 1);
	regmap_write(map, MT6397_ACCDET_CON4, accdet->pwm_thresh - 1);
	regmap_write(map, MT6397_ACCDET_CON2, MT6397_ACCDET_PWM_EN);
	regmap_write(map, MT6397_ACCDET_CON5,
		     FIELD_PREP(MT6397_ACCDET_FALL_DELAY, accdet->fall_delay) |
		     FIELD_PREP(MT6397_ACCDET_RISE_DELAY, accdet->rise_delay));

	regmap_write(map, MT6397_ACCDET_CON6, accdet->debounce0);
	regmap_write(map, MT6397_ACCDET_CON7, accdet->debounce1);
	regmap_write(map, MT6397_ACCDET_CON9, accdet->debounce3);

	regmap_update_bits(map, MT6397_ACCDET_CON11, MT6397_ACCDET_IRQ_CLR, 0);
	regmap_write(map, MT6397_INT_CON1_SET, MT6397_ACCDET_INT_EN);
}

static void mt6397_accdet_enable(struct mt6397_accdet *accdet, bool on)
{
	struct regmap *map = accdet->regmap;

	if (on) {
		regmap_write(map, MT6397_TOP_CKPDN_CLR, MT6397_ACCDET_CK_PDN);
		regmap_update_bits(map, MT6397_ACCDET_CON2,
				   MT6397_ACCDET_PWM_IDLE | MT6397_ACCDET_PWM_EN,
				   MT6397_ACCDET_PWM_IDLE | MT6397_ACCDET_PWM_EN);
		regmap_update_bits(map, MT6397_ACCDET_CON1,
				   MT6397_ACCDET_EN, MT6397_ACCDET_EN);
	} else {
		regmap_update_bits(map, MT6397_ACCDET_CON1,
				   MT6397_ACCDET_EN, 0);
		regmap_update_bits(map, MT6397_ACCDET_CON2,
				   MT6397_ACCDET_PWM_IDLE | MT6397_ACCDET_PWM_EN,
				   0);
		regmap_write(map, MT6397_TOP_CKPDN_SET, MT6397_ACCDET_CK_PDN);
	}
}

static int mt6397_accdet_read_ab(struct mt6397_accdet *accdet, unsigned int *ab)
{
	unsigned int val;
	int ret;

	ret = regmap_read(accdet->regmap, MT6397_ACCDET_CON13, &val);
	if (ret)
		return ret;

	*ab = FIELD_GET(MT6397_ACCDET_MEM_IN, val);
	return 0;
}

/*
 * The button sits on the mic line, so a press is only distinguishable from
 * an empty jack on a headset that declared a microphone at insertion.
 */
static unsigned int mt6397_accdet_keycode(struct mt6397_accdet *accdet)
{
	int mv, ret;

	if (!accdet->key_adc)
		return 0;

	ret = regmap_write(accdet->regmap, MT6397_ACCDET_CON0,
			   MT6397_ACCDET_RSV_ADC_ON);
	if (ret)
		return 0;

	ret = iio_read_channel_processed(accdet->key_adc, &mv);

	regmap_write(accdet->regmap, MT6397_ACCDET_CON0,
		     MT6397_ACCDET_RSV_ADC_OFF);

	if (ret < 0) {
		dev_dbg(accdet->dev, "button adc read failed: %d\n", ret);
		return 0;
	}

	if (mv >= MT6397_ACCDET_KEY_MAX_MV)
		return 0;
	if (mv >= MT6397_ACCDET_KEY_NEXT_MV)
		return KEY_NEXTSONG;
	if (mv >= MT6397_ACCDET_KEY_PREV_MV)
		return KEY_PREVIOUSSONG;
	return KEY_PLAYPAUSE;
}

static void mt6397_accdet_key_release(struct mt6397_accdet *accdet)
{
	if (!accdet->key_down)
		return;

	input_report_key(accdet->input, accdet->key_down, 0);
	input_sync(accdet->input);
	accdet->key_down = 0;
}

static void mt6397_accdet_key_update(struct mt6397_accdet *accdet,
				     unsigned int ab)
{
	unsigned int key;

	if (!accdet->plugged || !accdet->has_mic) {
		mt6397_accdet_key_release(accdet);
		return;
	}

	/* The comparator only leaves the mic state while a button is held. */
	if (ab != MT6397_ACCDET_AB_LOW) {
		mt6397_accdet_key_release(accdet);
		return;
	}

	if (accdet->key_down)
		return;

	key = mt6397_accdet_keycode(accdet);
	if (!key)
		return;

	accdet->key_down = key;
	input_report_key(accdet->input, key, 1);
	input_sync(accdet->input);
}

static void mt6397_accdet_report(struct mt6397_accdet *accdet)
{
	input_report_switch(accdet->input, SW_HEADPHONE_INSERT,
			    accdet->plugged);
	input_report_switch(accdet->input, SW_MICROPHONE_INSERT,
			    accdet->plugged && accdet->has_mic);
	input_sync(accdet->input);

	dev_dbg(accdet->dev, "jack %s%s\n",
		accdet->plugged ? "in" : "out",
		accdet->plugged && accdet->has_mic ? ", mic" : "");
}

/*
 * The comparator only means anything while something is in the jack. The
 * block stays powered either way: gating its clock freezes the result.
 */
static void mt6397_accdet_jack_work(struct work_struct *work)
{
	struct mt6397_accdet *accdet = container_of(work, struct mt6397_accdet,
						    jack_work.work);
	unsigned int ab;
	bool plugged;

	plugged = gpiod_get_value_cansleep(accdet->jack_gpio) > 0;

	if (!plugged) {
		accdet->plugged = false;
		accdet->has_mic = false;
		mt6397_accdet_key_release(accdet);
		mt6397_accdet_report(accdet);
		return;
	}

	accdet->plugged = true;

	/*
	 * The comparator is not trustworthy on this board: AB reads MIC with
	 * the jack empty as readily as with a headset in, so every jack is
	 * reported 3-pole until it is understood.
	 */
	if (mt6397_accdet_read_ab(accdet, &ab))
		return;

	mt6397_accdet_report(accdet);
}

static irqreturn_t mt6397_accdet_jack_irq(int irq, void *data)
{
	struct mt6397_accdet *accdet = data;

	queue_delayed_work(system_wq, &accdet->jack_work,
			   msecs_to_jiffies(MT6397_ACCDET_SETTLE_MS));
	return IRQ_HANDLED;
}

/*
 * The clear is a latch rather than a strobe: set it, wait for the status
 * to drop, then release it. Leaving it set blocks every later interrupt.
 */
static int mt6397_accdet_clear_irq(struct mt6397_accdet *accdet)
{
	unsigned int val;
	int ret;

	ret = regmap_read(accdet->regmap, MT6397_ACCDET_CON11, &val);
	if (ret)
		return ret;

	ret = regmap_write(accdet->regmap, MT6397_ACCDET_CON11,
			   (val & MT6397_ACCDET_IRQ_KEEP) |
			   MT6397_ACCDET_IRQ_CLR);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(accdet->regmap, MT6397_ACCDET_CON11,
				       val, !(val & MT6397_ACCDET_IRQ),
				       MT6397_ACCDET_IRQ_POLL_US,
				       MT6397_ACCDET_IRQ_TIMEOUT_US);
	if (ret)
		dev_warn(accdet->dev, "interrupt did not clear\n");

	return regmap_update_bits(accdet->regmap, MT6397_ACCDET_CON11,
				  MT6397_ACCDET_IRQ_CLR, 0);
}

static irqreturn_t mt6397_accdet_irq(int irq, void *data)
{
	struct mt6397_accdet *accdet = data;
	unsigned int val, ab;

	if (regmap_read(accdet->regmap, MT6397_ACCDET_CON11, &val))
		return IRQ_NONE;

	if (!(val & MT6397_ACCDET_IRQ))
		return IRQ_NONE;

	if (mt6397_accdet_clear_irq(accdet))
		return IRQ_HANDLED;

	/* Presence is the GPIO's to decide; this only refines mic or no mic. */
	if (!accdet->plugged)
		return IRQ_HANDLED;

	if (mt6397_accdet_read_ab(accdet, &ab))
		return IRQ_HANDLED;

	/*
	 * Buttons ride on the mic line and need a comparator that moves; this
	 * one does not, so the key path stays inert until has_mic can be set.
	 */
	mt6397_accdet_key_update(accdet, ab);

	return IRQ_HANDLED;
}

static void mt6397_accdet_read_timings(struct mt6397_accdet *accdet)
{
	struct device *dev = accdet->dev;

	accdet->pwm_width = 0x500;
	accdet->pwm_thresh = 0x200;
	accdet->fall_delay = 1;
	accdet->rise_delay = 0x1f0;
	accdet->debounce0 = 0x800;
	accdet->debounce1 = 0x800;
	accdet->debounce3 = 0x20;

	device_property_read_u32(dev, "mediatek,pwm-width", &accdet->pwm_width);
	device_property_read_u32(dev, "mediatek,pwm-threshold",
				 &accdet->pwm_thresh);
	device_property_read_u32(dev, "mediatek,fall-delay",
				 &accdet->fall_delay);
	device_property_read_u32(dev, "mediatek,rise-delay",
				 &accdet->rise_delay);
	device_property_read_u32(dev, "mediatek,debounce-plug",
				 &accdet->debounce0);
	device_property_read_u32(dev, "mediatek,debounce-mic",
				 &accdet->debounce1);
	device_property_read_u32(dev, "mediatek,debounce-unplug",
				 &accdet->debounce3);
}

static int mt6397_accdet_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct mt6397_accdet *accdet;
	int irq, jack_irq, ret;

	accdet = devm_kzalloc(dev, sizeof(*accdet), GFP_KERNEL);
	if (!accdet)
		return -ENOMEM;

	accdet->dev = dev;
	accdet->regmap = chip->regmap;
	mt6397_accdet_read_timings(accdet);

	accdet->jack_gpio = devm_gpiod_get(dev, "jack", GPIOD_IN);
	if (IS_ERR(accdet->jack_gpio))
		return dev_err_probe(dev, PTR_ERR(accdet->jack_gpio),
				     "no jack presence gpio\n");

	/* Without the ADC the jack still works; only its buttons are lost. */
	accdet->key_adc = devm_iio_channel_get(dev, "accdet");
	if (IS_ERR(accdet->key_adc)) {
		if (PTR_ERR(accdet->key_adc) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_info(dev, "no button adc channel: %ld\n",
			 PTR_ERR(accdet->key_adc));
		accdet->key_adc = NULL;
	}

	accdet->input = devm_input_allocate_device(dev);
	if (!accdet->input)
		return -ENOMEM;

	accdet->input->name = "mt6397-accdet";
	accdet->input->id.bustype = BUS_HOST;
	input_set_capability(accdet->input, EV_SW, SW_HEADPHONE_INSERT);
	input_set_capability(accdet->input, EV_SW, SW_MICROPHONE_INSERT);
	input_set_capability(accdet->input, EV_KEY, KEY_PLAYPAUSE);
	input_set_capability(accdet->input, EV_KEY, KEY_PREVIOUSSONG);
	input_set_capability(accdet->input, EV_KEY, KEY_NEXTSONG);

	INIT_DELAYED_WORK(&accdet->jack_work, mt6397_accdet_jack_work);

	mt6397_accdet_hw_init(accdet);
	mt6397_accdet_enable(accdet, true);

	irq = platform_get_irq_byname(pdev, "accdet");
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6397_accdet_irq,
					IRQF_ONESHOT, "mt6397-accdet", accdet);
	if (ret)
		return dev_err_probe(dev, ret, "cannot claim the pmic irq\n");

	jack_irq = gpiod_to_irq(accdet->jack_gpio);
	if (jack_irq < 0)
		return dev_err_probe(dev, jack_irq, "jack gpio has no irq\n");

	/*
	 * Both edges, and the level is read back rather than tracked: the
	 * vendor toggles a flag per interrupt, which inverts permanently if
	 * one is ever missed.
	 */
	ret = devm_request_threaded_irq(dev, jack_irq, NULL,
					mt6397_accdet_jack_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"mt6397-accdet-jack", accdet);
	if (ret)
		return dev_err_probe(dev, ret, "cannot claim the jack irq\n");

	ret = input_register_device(accdet->input);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, accdet);

	/* Settle whatever is already in the jack at boot. */
	queue_delayed_work(system_wq, &accdet->jack_work,
			   msecs_to_jiffies(MT6397_ACCDET_SETTLE_MS));
	return 0;
}

static void mt6397_accdet_remove(struct platform_device *pdev)
{
	struct mt6397_accdet *accdet = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&accdet->jack_work);
	mt6397_accdet_enable(accdet, false);
}

static const struct of_device_id mt6397_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6397-accdet" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_accdet_of_match);

static struct platform_driver mt6397_accdet_driver = {
	.probe = mt6397_accdet_probe,
	.remove = mt6397_accdet_remove,
	.driver = {
		.name = "mt6397-accdet",
		.of_match_table = mt6397_accdet_of_match,
	},
};
module_platform_driver(mt6397_accdet_driver);

MODULE_DESCRIPTION("MediaTek MT6397 PMIC headset detect");
MODULE_LICENSE("GPL");
