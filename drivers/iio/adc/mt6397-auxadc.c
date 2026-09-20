// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6397 PMIC AUXADC IIO driver
 *
 * Unlike the MT635x block, which takes a bitmap of requested channels, this
 * one has a single channel-select field and a start bit, so conversions are
 * strictly serialised by the driver mutex.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/registers.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <linux/iio/iio.h>

#define MT6397_AUXADC_RDY		BIT(15)
#define MT6397_AUXADC_VAL		GENMASK(9, 0)

/* CON0 */
#define MT6397_AUXADC_SPL_NUM		GENMASK(11, 7)
#define MT6397_AUXADC_BUF_PWD_ON	BIT(3)
#define MT6397_AUXADC_BUF_PWD_B		BIT(1)

/* CON1 */
#define MT6397_AUXADC_CHSEL		GENMASK(10, 7)
#define MT6397_AUXADC_START		BIT(0)

/* CON12 */
#define MT6397_AUXADC_VBUF_EN		BIT(6)
#define MT6397_AUXADC_VBUF_BYP		BIT(4)
#define MT6397_AUXADC_VBUF_CALEN	BIT(0)

/* CON14 */
#define MT6397_AUXADC_CH0_NORM_SEL	BIT(2)
#define MT6397_AUXADC_CH0_LBAT_SEL	BIT(0)

/* TOP_CKPDN */
#define MT6397_AUXADC_CK_PDN		BIT(13)

/* CHR_CON7 */
#define MT6397_BATON_TDET_EN		BIT(2)

/*
 * CHR_CON16 holds the ADC input mux enables, but also RG_USBDL_SET/RST and
 * the UVLO threshold. The vendor writes the whole register, which quietly
 * reprograms UVLO on every current-sense read; touch only the mux bits.
 */
#define MT6397_ADCIN_MUX		GENMASK(12, 8)
#define MT6397_ADCIN_VSEN_EN		BIT(11)

#define MT6397_AUXADC_VOLT_FULL		1200
#define MT6397_AUXADC_START_DELAY_US	30
#define MT6397_AUXADC_POLL_DELAY_US	100
#define MT6397_AUXADC_TIMEOUT_US	32000
#define MT6397_AUXADC_BATON_SETTLE_MS	20
#define MT6397_AUXADC_ISENSE_SETTLE_MS	1

enum mt6397_auxadc_channel {
	MT6397_AUXADC_BATSNS = 0,
	MT6397_AUXADC_ISENSE,
	MT6397_AUXADC_VCDT,
	MT6397_AUXADC_BATON,
	MT6397_AUXADC_TEMP,
	MT6397_AUXADC_ACCDET,
	MT6397_AUXADC_CH6,
	MT6397_AUXADC_CH7,
	MT6397_AUXADC_OCV,
	MT6397_AUXADC_CHANS_MAX
};

/**
 * struct mt6397_auxadc_desc - per-channel front-end handling
 * @hw_chan:	value written to CHSEL; ISENSE is measured on channel 0
 * @num:	scale numerator, the external divider ratio
 * @den:	scale denominator
 * @latched:	result the hardware captured on its own; read it, never convert
 */
struct mt6397_auxadc_desc {
	u8 hw_chan;
	u16 num;
	u16 den;
	bool latched;
};

static const struct mt6397_auxadc_desc mt6397_auxadc_descs[] = {
	[MT6397_AUXADC_BATSNS]	= { .hw_chan = 0, .num = 4,   .den = 1 },
	[MT6397_AUXADC_ISENSE]	= { .hw_chan = 0, .num = 4,   .den = 1 },
	[MT6397_AUXADC_VCDT]	= { .hw_chan = 2, .num = 369, .den = 39 },
	[MT6397_AUXADC_BATON]	= { .hw_chan = 3, .num = 1,   .den = 1 },
	[MT6397_AUXADC_TEMP]	= { .hw_chan = 4, .num = 1,   .den = 1 },
	[MT6397_AUXADC_ACCDET]	= { .hw_chan = 5, .num = 1,   .den = 1 },
	[MT6397_AUXADC_CH6]	= { .hw_chan = 6, .num = 1,   .den = 1 },
	[MT6397_AUXADC_CH7]	= { .hw_chan = 7, .num = 1,   .den = 1 },
	/*
	 * The battery voltage the hardware sampled at power-on, before any
	 * load: an open-circuit reading a fuel gauge can be seeded from.
	 */
	[MT6397_AUXADC_OCV]	= { .hw_chan = 8, .num = 4, .den = 1,
				    .latched = true },
};

#define MT6397_AUXADC_CHAN(_idx, _name)					\
{									\
	.type = IIO_VOLTAGE,						\
	.channel = MT6397_AUXADC_##_idx,				\
	.address = MT6397_AUXADC_##_idx,				\
	.scan_index = MT6397_AUXADC_##_idx,				\
	.datasheet_name = _name,					\
	.indexed = 1,							\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_SCALE),			\
	.scan_type = {							\
		.sign = 'u',						\
		.realbits = 10,						\
		.storagebits = 16,					\
		.endianness = IIO_CPU,					\
	},								\
}

static const struct iio_chan_spec mt6397_auxadc_channels[] = {
	MT6397_AUXADC_CHAN(BATSNS, "batsns"),
	MT6397_AUXADC_CHAN(ISENSE, "isense"),
	MT6397_AUXADC_CHAN(VCDT, "vcdt"),
	MT6397_AUXADC_CHAN(BATON, "baton"),
	MT6397_AUXADC_CHAN(TEMP, "chip_temp"),
	MT6397_AUXADC_CHAN(ACCDET, "accdet"),
	MT6397_AUXADC_CHAN(CH6, "adc6"),
	MT6397_AUXADC_CHAN(CH7, "adc7"),
	MT6397_AUXADC_CHAN(OCV, "batsns_ocv"),
};

struct mt6397_auxadc {
	struct regmap *regmap;
	struct mutex lock;	/* serialises CHSEL/START against all channels */
	unsigned int chr_con16;	/* saved ADC mux bits, across an ISENSE read */
};

/*
 * The current-sense node has no channel of its own: it is switched into
 * channel 0's input mux, so ISENSE and BATSNS share one converter.
 */
static int mt6397_auxadc_setup(struct mt6397_auxadc *adc, int chan)
{
	int ret;

	switch (chan) {
	case MT6397_AUXADC_ISENSE:
		ret = regmap_read(adc->regmap, MT6397_CHR_CON16,
				  &adc->chr_con16);
		if (ret)
			return ret;
		adc->chr_con16 &= MT6397_ADCIN_MUX;
		ret = regmap_update_bits(adc->regmap, MT6397_CHR_CON16,
					 MT6397_ADCIN_MUX,
					 MT6397_ADCIN_VSEN_EN);
		if (ret)
			return ret;
		ret = regmap_update_bits(adc->regmap, MT6397_AUXADC_CON14,
					 MT6397_AUXADC_CH0_NORM_SEL |
					 MT6397_AUXADC_CH0_LBAT_SEL,
					 MT6397_AUXADC_CH0_NORM_SEL |
					 MT6397_AUXADC_CH0_LBAT_SEL);
		if (ret)
			return ret;
		msleep(MT6397_AUXADC_ISENSE_SETTLE_MS);
		return 0;
	case MT6397_AUXADC_BATON:
		ret = regmap_update_bits(adc->regmap, MT6397_AUXADC_CON0,
					 MT6397_AUXADC_BUF_PWD_ON |
					 MT6397_AUXADC_BUF_PWD_B,
					 MT6397_AUXADC_BUF_PWD_ON |
					 MT6397_AUXADC_BUF_PWD_B);
		if (ret)
			return ret;
		ret = regmap_update_bits(adc->regmap, MT6397_CHR_CON7,
					 MT6397_BATON_TDET_EN,
					 MT6397_BATON_TDET_EN);
		if (ret)
			return ret;
		msleep(MT6397_AUXADC_BATON_SETTLE_MS);
		return 0;
	case MT6397_AUXADC_TEMP:
		return regmap_update_bits(adc->regmap, MT6397_AUXADC_CON12,
					  MT6397_AUXADC_VBUF_EN |
					  MT6397_AUXADC_VBUF_BYP |
					  MT6397_AUXADC_VBUF_CALEN,
					  MT6397_AUXADC_VBUF_EN |
					  MT6397_AUXADC_VBUF_CALEN);
	default:
		return 0;
	}
}

static void mt6397_auxadc_teardown(struct mt6397_auxadc *adc, int chan)
{
	switch (chan) {
	case MT6397_AUXADC_ISENSE:
		regmap_update_bits(adc->regmap, MT6397_AUXADC_CON14,
				   MT6397_AUXADC_CH0_NORM_SEL |
				   MT6397_AUXADC_CH0_LBAT_SEL, 0);
		regmap_update_bits(adc->regmap, MT6397_CHR_CON16,
				   MT6397_ADCIN_MUX, adc->chr_con16);
		break;
	case MT6397_AUXADC_BATON:
		regmap_update_bits(adc->regmap, MT6397_CHR_CON7,
				   MT6397_BATON_TDET_EN, 0);
		regmap_update_bits(adc->regmap, MT6397_AUXADC_CON0,
				   MT6397_AUXADC_BUF_PWD_ON |
				   MT6397_AUXADC_BUF_PWD_B, 0);
		break;
	case MT6397_AUXADC_TEMP:
		regmap_update_bits(adc->regmap, MT6397_AUXADC_CON12,
				   MT6397_AUXADC_VBUF_CALEN, 0);
		break;
	}
}

static int mt6397_auxadc_read_adc(struct mt6397_auxadc *adc,
				  const struct iio_chan_spec *chan, int *out)
{
	const struct mt6397_auxadc_desc *desc =
		&mt6397_auxadc_descs[chan->address];
	unsigned int val;
	int ret;

	if (desc->latched) {
		ret = regmap_read(adc->regmap,
				  MT6397_AUXADC_ADC0 + (desc->hw_chan << 1),
				  &val);
		if (ret)
			return ret;
		if (!(val & MT6397_AUXADC_RDY))
			return -ENODATA;
		*out = val & MT6397_AUXADC_VAL;
		return 0;
	}

	ret = mt6397_auxadc_setup(adc, chan->address);
	if (ret)
		goto out;

	ret = regmap_update_bits(adc->regmap, MT6397_AUXADC_CON1,
				 MT6397_AUXADC_CHSEL,
				 FIELD_PREP(MT6397_AUXADC_CHSEL, desc->hw_chan));
	if (ret)
		goto out;

	/* A 0 -> 1 edge on START triggers the conversion. */
	ret = regmap_update_bits(adc->regmap, MT6397_AUXADC_CON1,
				 MT6397_AUXADC_START, 0);
	if (ret)
		goto out;
	ret = regmap_update_bits(adc->regmap, MT6397_AUXADC_CON1,
				 MT6397_AUXADC_START, MT6397_AUXADC_START);
	if (ret)
		goto out;

	/* The ready bit is not meaningful until the block has started. */
	udelay(MT6397_AUXADC_START_DELAY_US);

	ret = regmap_read_poll_timeout(adc->regmap,
				       MT6397_AUXADC_ADC0 + (desc->hw_chan << 1),
				       val, val & MT6397_AUXADC_RDY,
				       MT6397_AUXADC_POLL_DELAY_US,
				       MT6397_AUXADC_TIMEOUT_US);
	if (ret)
		goto out;

	*out = val & MT6397_AUXADC_VAL;
out:
	mt6397_auxadc_teardown(adc, chan->address);
	return ret;
}

static int mt6397_auxadc_read_raw(struct iio_dev *indio_dev,
				  const struct iio_chan_spec *chan,
				  int *val, int *val2, long mask)
{
	struct mt6397_auxadc *adc = iio_priv(indio_dev);
	const struct mt6397_auxadc_desc *desc;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&adc->lock);
		ret = mt6397_auxadc_read_adc(adc, chan, val);
		mutex_unlock(&adc->lock);
		if (ret)
			return ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		desc = &mt6397_auxadc_descs[chan->address];
		*val = desc->num * MT6397_AUXADC_VOLT_FULL;
		*val2 = desc->den << chan->scan_type.realbits;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info mt6397_auxadc_info = {
	.read_raw = mt6397_auxadc_read_raw,
};

static int mt6397_auxadc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_auxadc *adc;
	struct iio_dev *indio_dev;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);

	/* auxadc node -> mt6397 MFD -> pmic wrapper, which owns the regmap */
	adc->regmap = dev_get_regmap(dev->parent->parent, NULL);
	if (!adc->regmap)
		return -ENODEV;

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	/*
	 * The preloader leaves the AUXADC clock running, but nothing in the
	 * kernel guarantees that, so ungate it rather than inherit it.
	 */
	ret = regmap_update_bits(adc->regmap, MT6397_TOP_CKPDN,
				 MT6397_AUXADC_CK_PDN, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to ungate the AUXADC\n");

	indio_dev->name = "mt6397-auxadc";
	indio_dev->info = &mt6397_auxadc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mt6397_auxadc_channels;
	indio_dev->num_channels = ARRAY_SIZE(mt6397_auxadc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id mt6397_auxadc_of_match[] = {
	{ .compatible = "mediatek,mt6397-auxadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_auxadc_of_match);

static struct platform_driver mt6397_auxadc_driver = {
	.driver = {
		.name = "mt6397-auxadc",
		.of_match_table = mt6397_auxadc_of_match,
	},
	.probe = mt6397_auxadc_probe,
};
module_platform_driver(mt6397_auxadc_driver);

MODULE_DESCRIPTION("MediaTek MT6397 PMIC AUXADC driver");
MODULE_LICENSE("GPL");
