// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPD XD Plus built-in gamepad.
 *
 * One input device for the whole controller: sixteen buttons on SoC GPIOs,
 * each on its own both-edge EINT, scanned together once an edge has settled
 * for the debounce time; and two analog sticks
 * read from the stick microcontroller at i2c 0x46 as four bytes from register
 * 0x55. The MCU raises its interrupt only when a stick moves and answers only
 * after raising it: at rest it NAKs or returns 0xff, so the sticks are read
 * from the interrupt, never polled.
 *
 * Two profiles, switched through the "profile" sysfs attribute: "native", the
 * Linux gamepad layout under the device's own name, and "ds4", exactly what
 * the vendor kernel sent (a DualShock 4 identity with its button codes), so
 * that bindings made on that kernel keep working. A switch re-registers the
 * input device.
 */

#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/workqueue.h>

#define XDGP_REG_STICKS		0x55
#define XDGP_DEBOUNCE_MS	5
/* Full deflection spans only about 56-199 of the byte; report 128 +- 68. */
#define XDGP_AXIS_MIN		60
#define XDGP_AXIS_MAX		196
/* The right stick rests up to 15 off centre; the vendor's dead zone was 16. */
#define XDGP_AXIS_FLAT		16
#define XDGP_AXIS_FUZZ		2
#define XDGP_CENTRE		128
#define XDGP_DS4_MAX		255

enum xdgp_profile { XDGP_NATIVE, XDGP_DS4 };

static const char * const xdgp_profile_names[] = {
	[XDGP_NATIVE] = "native",
	[XDGP_DS4] = "ds4",
};

struct xdgp_button {
	struct gpio_desc *gpiod;
	unsigned int code;
	int irq;
};

struct xdgp {
	struct i2c_client *client;
	struct input_dev *input;
	struct xdgp_button *buttons;
	unsigned int nbuttons;
	enum xdgp_profile profile;
	struct mutex lock;	/* serialises profile switches */
	struct delayed_work scan;
};

/* MCU byte per stick axis; every byte runs opposite to its axis. */
static const unsigned int xdgp_axis_byte[] = { 1, 0, 3, 2 };

static const unsigned int xdgp_axis_code[][4] = {
	[XDGP_NATIVE] = { ABS_X, ABS_Y, ABS_RX, ABS_RY },
	[XDGP_DS4] = { ABS_X, ABS_Y, ABS_Z, ABS_RZ },
};

/* The vendor module's DualShock 4 code for each button. */
static unsigned int xdgp_ds4_code(unsigned int code)
{
	switch (code) {
	case BTN_SOUTH:		return 0x131;
	case BTN_EAST:		return 0x132;
	case BTN_NORTH:		return 0x130;
	case BTN_WEST:		return 0x133;
	case BTN_TL:		return 0x134;
	case BTN_TR:		return 0x135;
	case BTN_TL2:		return 0x136;
	case BTN_TR2:		return 0x137;
	case BTN_SELECT:	return 0x138;
	case BTN_START:		return 0x139;
	case BTN_THUMBL:	return 0x13a;
	case BTN_THUMBR:	return 0x13b;
	case BTN_DPAD_UP:	return 0x124;
	case BTN_DPAD_RIGHT:	return 0x125;
	case BTN_DPAD_DOWN:	return 0x126;
	case BTN_DPAD_LEFT:	return 0x127;
	default:		return code;
	}
}

static unsigned int xdgp_code(struct xdgp *gp, unsigned int code)
{
	return gp->profile == XDGP_DS4 ? xdgp_ds4_code(code) : code;
}

/* Native reports the D-pad as a hat, as standard Linux pads do. */
static bool xdgp_is_hat(struct xdgp *gp, unsigned int code)
{
	return gp->profile == XDGP_NATIVE &&
	       code >= BTN_DPAD_UP && code <= BTN_DPAD_RIGHT;
}

static irqreturn_t xdgp_stick_irq(int irq, void *data)
{
	struct xdgp *gp = data;
	u8 buf[4];
	int ret, i;

	ret = i2c_smbus_read_i2c_block_data(gp->client, XDGP_REG_STICKS,
					    sizeof(buf), buf);
	if (ret != sizeof(buf)) {
		dev_warn_ratelimited(&gp->client->dev, "stick read failed: %d\n",
				     ret);
		return IRQ_HANDLED;
	}

	for (i = 0; i < ARRAY_SIZE(xdgp_axis_byte); i++) {
		int v = clamp(255 - buf[xdgp_axis_byte[i]], XDGP_AXIS_MIN,
			      XDGP_AXIS_MAX);

		if (gp->profile == XDGP_DS4) {
			int d = v - XDGP_CENTRE;
			int span = XDGP_AXIS_MAX - XDGP_CENTRE - XDGP_AXIS_FLAT;

			/* The vendor module applied the dead zone itself. */
			d = d > XDGP_AXIS_FLAT ? d - XDGP_AXIS_FLAT :
			    d < -XDGP_AXIS_FLAT ? d + XDGP_AXIS_FLAT : 0;
			v = d * XDGP_DS4_MAX / span;
		}
		input_report_abs(gp->input, xdgp_axis_code[gp->profile][i], v);
	}
	input_sync(gp->input);
	return IRQ_HANDLED;
}

static void xdgp_scan(struct work_struct *work)
{
	struct xdgp *gp = container_of(to_delayed_work(work), struct xdgp, scan);
	struct input_dev *input = gp->input;
	int hat_x = 0, hat_y = 0;
	unsigned int i;

	for (i = 0; i < gp->nbuttons; i++) {
		unsigned int code = gp->buttons[i].code;
		int v = gpiod_get_value_cansleep(gp->buttons[i].gpiod);

		if (v < 0)
			continue;
		if (xdgp_is_hat(gp, code)) {
			hat_x += v * ((code == BTN_DPAD_RIGHT) - (code == BTN_DPAD_LEFT));
			hat_y += v * ((code == BTN_DPAD_DOWN) - (code == BTN_DPAD_UP));
			continue;
		}
		input_report_key(input, xdgp_code(gp, code), v);
		/* The vendor module also reported L2/R2 as full-scale axes. */
		if (gp->profile == XDGP_DS4 && code == BTN_TL2)
			input_report_abs(input, ABS_RX, v ? XDGP_DS4_MAX : 0);
		if (gp->profile == XDGP_DS4 && code == BTN_TR2)
			input_report_abs(input, ABS_RY, v ? XDGP_DS4_MAX : 0);
	}
	if (gp->profile == XDGP_NATIVE) {
		input_report_abs(input, ABS_HAT0X, hat_x);
		input_report_abs(input, ABS_HAT0Y, hat_y);
	}
	input_sync(input);
}

static irqreturn_t xdgp_button_irq(int irq, void *data)
{
	struct xdgp *gp = data;

	mod_delayed_work(system_wq, &gp->scan, msecs_to_jiffies(XDGP_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

/* Button edges off, and no scan left running against the input device. */
static void xdgp_buttons_quiesce(struct xdgp *gp)
{
	unsigned int i;

	for (i = 0; i < gp->nbuttons; i++)
		disable_irq(gp->buttons[i].irq);
	cancel_delayed_work_sync(&gp->scan);
}

static void xdgp_buttons_resume(struct xdgp *gp)
{
	unsigned int i;

	for (i = 0; i < gp->nbuttons; i++)
		enable_irq(gp->buttons[i].irq);
	/* Report whatever changed while the edges were off. */
	mod_delayed_work(system_wq, &gp->scan, 0);
}

static int xdgp_parse_buttons(struct xdgp *gp)
{
	struct device *dev = &gp->client->dev;
	struct fwnode_handle *child;
	unsigned int n = 0;

	gp->nbuttons = device_get_child_node_count(dev);
	if (!gp->nbuttons)
		return dev_err_probe(dev, -EINVAL, "no buttons\n");

	gp->buttons = devm_kcalloc(dev, gp->nbuttons, sizeof(*gp->buttons),
				   GFP_KERNEL);
	if (!gp->buttons)
		return -ENOMEM;

	device_for_each_child_node(dev, child) {
		struct xdgp_button *b = &gp->buttons[n];
		const char *label = NULL;

		fwnode_property_read_string(child, "label", &label);
		if (fwnode_property_read_u32(child, "linux,code", &b->code)) {
			fwnode_handle_put(child);
			return dev_err_probe(dev, -EINVAL,
					     "%s: no linux,code\n", label);
		}
		b->gpiod = devm_fwnode_gpiod_get(dev, child, NULL, GPIOD_IN,
						 label);
		if (IS_ERR(b->gpiod)) {
			fwnode_handle_put(child);
			return dev_err_probe(dev, PTR_ERR(b->gpiod),
					     "%s: no gpio\n", label);
		}
		b->irq = gpiod_to_irq(b->gpiod);
		if (b->irq < 0) {
			fwnode_handle_put(child);
			return dev_err_probe(dev, b->irq, "%s: no irq\n", label);
		}
		n++;
	}
	return 0;
}

static struct input_dev *xdgp_create_input(struct xdgp *gp)
{
	struct input_dev *input;
	unsigned int i;
	int ret;

	input = input_allocate_device();
	if (!input)
		return ERR_PTR(-ENOMEM);

	input->dev.parent = &gp->client->dev;
	input->phys = "xdplus-gamepad/input0";
	input_set_drvdata(input, gp);

	if (gp->profile == XDGP_DS4) {
		input->name = "DualShock 4";
		input->id.bustype = BUS_USB;
		input->id.vendor = 0x054c;
		input->id.product = 0x05c4;
		input->id.version = 0x0001;
		for (i = 0; i < ARRAY_SIZE(xdgp_axis_byte); i++)
			input_set_abs_params(input, xdgp_axis_code[XDGP_DS4][i],
					     -XDGP_DS4_MAX, XDGP_DS4_MAX, 0, 0);
		input_set_abs_params(input, ABS_RX, 0, XDGP_DS4_MAX, 0, 0);
		input_set_abs_params(input, ABS_RY, 0, XDGP_DS4_MAX, 0, 0);
	} else {
		input->name = "GPD XD Plus Gamepad";
		input->id.bustype = BUS_HOST;
		/* Centre until the first movement: the MCU is silent at rest. */
		for (i = 0; i < ARRAY_SIZE(xdgp_axis_byte); i++) {
			unsigned int code = xdgp_axis_code[XDGP_NATIVE][i];

			input_set_abs_params(input, code, XDGP_AXIS_MIN,
					     XDGP_AXIS_MAX, XDGP_AXIS_FUZZ,
					     XDGP_AXIS_FLAT);
			input_abs_set_val(input, code, XDGP_CENTRE);
		}
		input_set_abs_params(input, ABS_HAT0X, -1, 1, 0, 0);
		input_set_abs_params(input, ABS_HAT0Y, -1, 1, 0, 0);
	}

	for (i = 0; i < gp->nbuttons; i++) {
		unsigned int code = gp->buttons[i].code;

		if (!xdgp_is_hat(gp, code))
			input_set_capability(input, EV_KEY, xdgp_code(gp, code));
	}

	ret = input_register_device(input);
	if (ret)
		goto err;
	return input;

err:
	input_free_device(input);
	return ERR_PTR(ret);
}

static ssize_t profile_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct xdgp *gp = i2c_get_clientdata(to_i2c_client(dev));

	return sysfs_emit(buf, "%s\n", xdgp_profile_names[gp->profile]);
}

static ssize_t profile_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct xdgp *gp = i2c_get_clientdata(to_i2c_client(dev));
	enum xdgp_profile old;
	struct input_dev *input;
	int p;

	p = sysfs_match_string(xdgp_profile_names, buf);
	if (p < 0)
		return p;

	guard(mutex)(&gp->lock);
	if (p == gp->profile)
		return count;

	/* Neither the stick thread nor a scan may see a device being torn down. */
	disable_irq(gp->client->irq);
	xdgp_buttons_quiesce(gp);
	input_unregister_device(gp->input);
	old = gp->profile;
	gp->profile = p;
	input = xdgp_create_input(gp);
	if (IS_ERR(input)) {
		gp->profile = old;
		gp->input = xdgp_create_input(gp);
		if (IS_ERR(gp->input)) {
			gp->input = NULL;
			dev_err(dev, "gamepad lost: %ld\n", PTR_ERR(input));
			return PTR_ERR(input);
		}
		xdgp_buttons_resume(gp);
		enable_irq(gp->client->irq);
		return PTR_ERR(input);
	}
	gp->input = input;
	xdgp_buttons_resume(gp);
	enable_irq(gp->client->irq);
	return count;
}
static DEVICE_ATTR_RW(profile);

static struct attribute *xdgp_attrs[] = {
	&dev_attr_profile.attr,
	NULL
};
ATTRIBUTE_GROUPS(xdgp);

static void xdgp_unregister(void *data)
{
	struct xdgp *gp = data;

	cancel_delayed_work_sync(&gp->scan);
	if (gp->input)
		input_unregister_device(gp->input);
}

static int xdgp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct xdgp *gp;
	unsigned int i;
	int ret;

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no stick interrupt\n");
	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -ENODEV;

	gp = devm_kzalloc(dev, sizeof(*gp), GFP_KERNEL);
	if (!gp)
		return -ENOMEM;
	gp->client = client;
	gp->profile = XDGP_NATIVE;
	mutex_init(&gp->lock);
	INIT_DELAYED_WORK(&gp->scan, xdgp_scan);
	i2c_set_clientdata(client, gp);

	ret = xdgp_parse_buttons(gp);
	if (ret)
		return ret;

	gp->input = xdgp_create_input(gp);
	if (IS_ERR(gp->input))
		return PTR_ERR(gp->input);
	ret = devm_add_action_or_reset(dev, xdgp_unregister, gp);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					xdgp_stick_irq, IRQF_ONESHOT,
					"xdplus-gamepad", gp);
	if (ret)
		return ret;

	for (i = 0; i < gp->nbuttons; i++) {
		ret = devm_request_irq(dev, gp->buttons[i].irq, xdgp_button_irq,
				       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
				       "xdplus-gamepad-btn", gp);
		if (ret)
			return dev_err_probe(dev, ret, "button irq %d\n",
					     gp->buttons[i].irq);
	}
	mod_delayed_work(system_wq, &gp->scan, 0);
	return 0;
}

/* The lid presses the sticks and buttons when shut; they must not wake the SoC. */
static int xdgp_suspend(struct device *dev)
{
	struct xdgp *gp = i2c_get_clientdata(to_i2c_client(dev));

	disable_irq(gp->client->irq);
	xdgp_buttons_quiesce(gp);
	return 0;
}

static int xdgp_resume(struct device *dev)
{
	struct xdgp *gp = i2c_get_clientdata(to_i2c_client(dev));

	xdgp_buttons_resume(gp);
	enable_irq(gp->client->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(xdgp_pm, xdgp_suspend, xdgp_resume);

static const struct of_device_id xdgp_of_match[] = {
	{ .compatible = "gpd,xdplus-gamepad" },
	{ }
};
MODULE_DEVICE_TABLE(of, xdgp_of_match);

static struct i2c_driver xdgp_driver = {
	.driver = {
		.name = "xdplus-gamepad",
		.of_match_table = xdgp_of_match,
		.pm = pm_sleep_ptr(&xdgp_pm),
		.dev_groups = xdgp_groups,
	},
	.probe = xdgp_probe,
};
module_i2c_driver(xdgp_driver);

MODULE_DESCRIPTION("GPD XD Plus built-in gamepad");
MODULE_LICENSE("GPL");
