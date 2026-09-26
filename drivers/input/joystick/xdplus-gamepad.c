// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPD XD Plus built-in gamepad.
 *
 * One input device for the whole controller: sixteen buttons on SoC GPIOs,
 * sampled every poll (they have no usable interrupt), and two analog sticks
 * read from the stick microcontroller at i2c 0x46 as four bytes from register
 * 0x55. The vendor kernel split these across a prebuilt module and presented
 * the result as a Sony pad; this driver reports the Linux gamepad layout
 * under the device's own name so user space can key its mapping on that.
 */

#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>

#define XDGP_REG_STICKS		0x55
#define XDGP_POLL_MS		10
#define XDGP_AXIS_MAX		255
#define XDGP_AXIS_FLAT		16
#define XDGP_AXIS_FUZZ		2
/* Silence the log after this many consecutive stick read failures. */
#define XDGP_ERR_QUIET		8

struct xdgp_button {
	struct gpio_desc *gpiod;
	unsigned int code;
};

struct xdgp {
	struct i2c_client *client;
	struct input_dev *input;
	struct xdgp_button *buttons;
	unsigned int nbuttons;
	unsigned int read_errors;
};

/* Byte order from the MCU, and which bytes run opposite to the axis. */
static const struct {
	unsigned int code;
	unsigned int byte;
	bool invert;
} xdgp_axes[] = {
	{ ABS_X,  1, true },
	{ ABS_Y,  0, true },
	{ ABS_RX, 3, true },
	{ ABS_RY, 2, true },
};

static void xdgp_report_sticks(struct xdgp *gp)
{
	u8 buf[4];
	int ret, i;

	ret = i2c_smbus_read_i2c_block_data(gp->client, XDGP_REG_STICKS,
					    sizeof(buf), buf);
	if (ret != sizeof(buf)) {
		if (gp->read_errors++ < XDGP_ERR_QUIET)
			dev_warn_ratelimited(&gp->client->dev,
					     "stick read failed: %d\n", ret);
		return;
	}
	gp->read_errors = 0;

	for (i = 0; i < ARRAY_SIZE(xdgp_axes); i++) {
		int v = buf[xdgp_axes[i].byte];

		input_report_abs(gp->input, xdgp_axes[i].code,
				 xdgp_axes[i].invert ? XDGP_AXIS_MAX - v : v);
	}
}

static void xdgp_poll(struct input_dev *input)
{
	struct xdgp *gp = input_get_drvdata(input);
	unsigned int i;

	for (i = 0; i < gp->nbuttons; i++) {
		int v = gpiod_get_value_cansleep(gp->buttons[i].gpiod);

		if (v >= 0)
			input_report_key(input, gp->buttons[i].code, v);
	}
	xdgp_report_sticks(gp);
	input_sync(input);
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
		input_set_capability(gp->input, EV_KEY, b->code);
		n++;
	}
	return 0;
}

static int xdgp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct xdgp *gp;
	int ret, i;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		return -ENODEV;

	gp = devm_kzalloc(dev, sizeof(*gp), GFP_KERNEL);
	if (!gp)
		return -ENOMEM;
	gp->client = client;

	gp->input = devm_input_allocate_device(dev);
	if (!gp->input)
		return -ENOMEM;

	gp->input->name = "GPD XD Plus Gamepad";
	gp->input->phys = "xdplus-gamepad/input0";
	gp->input->id.bustype = BUS_HOST;
	input_set_drvdata(gp->input, gp);

	ret = xdgp_parse_buttons(gp);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(xdgp_axes); i++)
		input_set_abs_params(gp->input, xdgp_axes[i].code, 0,
				     XDGP_AXIS_MAX, XDGP_AXIS_FUZZ,
				     XDGP_AXIS_FLAT);

	ret = input_setup_polling(gp->input, xdgp_poll);
	if (ret)
		return ret;
	input_set_poll_interval(gp->input, XDGP_POLL_MS);

	return input_register_device(gp->input);
}

static const struct of_device_id xdgp_of_match[] = {
	{ .compatible = "gpd,xdplus-gamepad" },
	{ }
};
MODULE_DEVICE_TABLE(of, xdgp_of_match);

static struct i2c_driver xdgp_driver = {
	.driver = {
		.name = "xdplus-gamepad",
		.of_match_table = xdgp_of_match,
	},
	.probe = xdgp_probe,
};
module_i2c_driver(xdgp_driver);

MODULE_DESCRIPTION("GPD XD Plus built-in gamepad");
MODULE_LICENSE("GPL");
