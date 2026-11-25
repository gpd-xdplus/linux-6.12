// SPDX-License-Identifier: GPL-2.0
/*
 * mt8173-mt6391.c  --  MT8173 with MT6391 PMIC codec ALSA SoC machine driver
 *
 * The MT6391 is the audio codec inside the MT6397 PMIC. It reaches the AFE
 * over the internal ADDA link rather than I2S, so this card has no I2S back
 * end; HDMI audio goes out through the display driver's hdmi-codec.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <sound/jack.h>
#include <sound/soc.h>

/* PCM device numbers follow this order: append new links at the end. */
enum {
	DAI_LINK_PLAYBACK,
	DAI_LINK_CAPTURE,
	DAI_LINK_CODEC_ADDA,
	DAI_LINK_HDMI,
	DAI_LINK_HDMI_BE,
	DAI_LINK_BT_CAPTURE,
	DAI_LINK_BT_BE,
};

/*
 * Android's framework learns of an HDMI audio sink from the vendor kernels'
 * "switch" class: /sys/class/switch/hdmi_audio/state plus a change uevent
 * carrying SWITCH_NAME and SWITCH_STATE. Mainline has no such class, so the
 * card provides that one device, driven by the hdmi-codec's plug report.
 */
static const struct class xd_switch_class = {
	.name = "switch",
};

static struct device *xd_hdmi_switch;
static int xd_hdmi_switch_state;
static struct snd_soc_jack xd_hdmi_jack;

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sysfs_emit(buf, "%d\n", xd_hdmi_switch_state);
}
static DEVICE_ATTR_RO(state);

static ssize_t name_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "%s\n", dev_name(dev));
}
static DEVICE_ATTR_RO(name);

static int xd_hdmi_jack_event(struct notifier_block *nb, unsigned long status,
			      void *data)
{
	char state[20];
	char *envp[] = { "SWITCH_NAME=hdmi_audio", state, NULL };
	int plugged = !!(status & SND_JACK_LINEOUT);

	if (!xd_hdmi_switch || plugged == xd_hdmi_switch_state)
		return NOTIFY_OK;
	xd_hdmi_switch_state = plugged;
	snprintf(state, sizeof(state), "SWITCH_STATE=%d", plugged);
	kobject_uevent_env(&xd_hdmi_switch->kobj, KOBJ_CHANGE, envp);
	return NOTIFY_OK;
}

static struct notifier_block xd_hdmi_jack_nb = {
	.notifier_call = xd_hdmi_jack_event,
};

static void xd_hdmi_switch_remove(void *data)
{
	device_unregister(xd_hdmi_switch);
	xd_hdmi_switch = NULL;
	class_unregister(&xd_switch_class);
}

static int xd_hdmi_switch_create(struct device *parent)
{
	int ret;

	ret = class_register(&xd_switch_class);
	if (ret)
		return ret;
	xd_hdmi_switch = device_create(&xd_switch_class, NULL, MKDEV(0, 0), NULL,
				       "hdmi_audio");
	if (IS_ERR(xd_hdmi_switch)) {
		ret = PTR_ERR(xd_hdmi_switch);
		xd_hdmi_switch = NULL;
		class_unregister(&xd_switch_class);
		return ret;
	}
	device_create_file(xd_hdmi_switch, &dev_attr_state);
	device_create_file(xd_hdmi_switch, &dev_attr_name);
	return devm_add_action_or_reset(parent, xd_hdmi_switch_remove, NULL);
}

static int mt8173_mt6391_hdmi_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	int ret;

	/* VIDEOOUT, not LINEOUT: Android would take that switch for a line jack. */
	ret = snd_soc_card_jack_new(rtd->card, "HDMI Jack", SND_JACK_VIDEOOUT,
				    &xd_hdmi_jack);
	if (ret)
		return ret;
	snd_soc_jack_notifier_register(&xd_hdmi_jack, &xd_hdmi_jack_nb);
	return snd_soc_component_set_jack(codec, &xd_hdmi_jack, NULL);
}

SND_SOC_DAILINK_DEFS(playback,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture,
	DAILINK_COMP_ARRAY(COMP_CPU("VUL")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(hdmi_pcm,
	DAILINK_COMP_ARRAY(COMP_CPU("HDMI")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(codec,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "mt6397-codec-tx-dai"),  /* Playback */
			   COMP_CODEC(NULL, "mt6397-codec-rx-dai")), /* Capture */
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(bt_capture,
	DAILINK_COMP_ARRAY(COMP_CPU("DAI")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* Bluetooth SCO: the connectivity chip's PCM on the merge interface; the
 * bt-sco codec gives DAPM the endpoints a dummy codec lacks.
 */
SND_SOC_DAILINK_DEFS(bt_be,
	DAILINK_COMP_ARRAY(COMP_CPU("MRG BT")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "bt-sco-pcm-wb")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(hdmi_be,
	DAILINK_COMP_ARRAY(COMP_CPU("HDMIO")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "i2s-hifi")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link mt8173_mt6391_dais[] = {
	/* Front End DAI links */
	[DAI_LINK_PLAYBACK] = {
		.name = "MT6391 Playback",
		.stream_name = "MT6391 Playback",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.dpcm_playback = 1,
		SND_SOC_DAILINK_REG(playback),
	},
	[DAI_LINK_CAPTURE] = {
		.name = "MT6391 Capture",
		.stream_name = "MT6391 Capture",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.dpcm_capture = 1,
		SND_SOC_DAILINK_REG(capture),
	},
	/* Back End DAI links */
	[DAI_LINK_CODEC_ADDA] = {
		.name = "Codec",
		.no_pcm = 1,
		.ignore_pmdown_time = 1,
		.dpcm_playback = 1,
		.dpcm_capture = 1,
		SND_SOC_DAILINK_REG(codec),
	},
	[DAI_LINK_HDMI] = {
		.name = "HDMI",
		.stream_name = "HDMI PCM",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.dpcm_playback = 1,
		SND_SOC_DAILINK_REG(hdmi_pcm),
	},
	[DAI_LINK_HDMI_BE] = {
		.name = "HDMI BE",
		.no_pcm = 1,
		.dpcm_playback = 1,
		.init = mt8173_mt6391_hdmi_init,
		SND_SOC_DAILINK_REG(hdmi_be),
	},
	[DAI_LINK_BT_CAPTURE] = {
		.name = "BT Capture",
		.stream_name = "BT Capture",
		.trigger = {SND_SOC_DPCM_TRIGGER_POST, SND_SOC_DPCM_TRIGGER_POST},
		.dynamic = 1,
		.dpcm_capture = 1,
		SND_SOC_DAILINK_REG(bt_capture),
	},
	[DAI_LINK_BT_BE] = {
		.name = "MRG BT",
		.no_pcm = 1,
		.dpcm_playback = 1,
		.dpcm_capture = 1,
		SND_SOC_DAILINK_REG(bt_be),
	},
};

static struct snd_soc_card mt8173_mt6391_card = {
	.name = "mtk-mt6391",
	.owner = THIS_MODULE,
	.dai_link = mt8173_mt6391_dais,
	.num_links = ARRAY_SIZE(mt8173_mt6391_dais),
};

static int mt8173_mt6391_dev_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt8173_mt6391_card;
	struct device_node *platform_node, *codec_node, *hdmi_node, *bt_node;
	struct snd_soc_dai_link *dai_link;
	int ret, i;

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "Property 'platform' missing or invalid\n");

	for_each_card_prelinks(card, i, dai_link) {
		if (dai_link->platforms->name)
			continue;
		dai_link->platforms->of_node = platform_node;
	}

	codec_node = of_parse_phandle(pdev->dev.of_node,
				      "mediatek,audio-codec", 0);
	if (!codec_node) {
		ret = dev_err_probe(&pdev->dev, -EINVAL,
				    "Property 'audio-codec' missing or invalid\n");
		goto put_platform_node;
	}
	mt8173_mt6391_dais[DAI_LINK_CODEC_ADDA].codecs[0].of_node = codec_node;
	mt8173_mt6391_dais[DAI_LINK_CODEC_ADDA].codecs[1].of_node = codec_node;

	/* HDMI audio is optional: without it the card stops at the ADDA link. */
	hdmi_node = of_parse_phandle(pdev->dev.of_node,
				     "mediatek,audio-codec", 1);
	if (hdmi_node) {
		mt8173_mt6391_dais[DAI_LINK_HDMI_BE].codecs->of_node = hdmi_node;
		ret = xd_hdmi_switch_create(&pdev->dev);
		if (ret)
			dev_warn(&pdev->dev, "no hdmi_audio switch: %d\n", ret);
	} else {
		mt8173_mt6391_dais[DAI_LINK_HDMI].ignore = 1;
		mt8173_mt6391_dais[DAI_LINK_HDMI_BE].ignore = 1;
	}

	/* Bluetooth SCO is optional too. */
	bt_node = of_parse_phandle(pdev->dev.of_node, "mediatek,bt-sco-codec", 0);
	if (bt_node) {
		mt8173_mt6391_dais[DAI_LINK_BT_BE].codecs->of_node = bt_node;
	} else {
		mt8173_mt6391_dais[DAI_LINK_BT_CAPTURE].ignore = 1;
		mt8173_mt6391_dais[DAI_LINK_BT_BE].ignore = 1;
	}

	card->dev = &pdev->dev;
	ret = devm_snd_soc_register_card(&pdev->dev, card);

	of_node_put(bt_node);
	of_node_put(hdmi_node);
	of_node_put(codec_node);
put_platform_node:
	of_node_put(platform_node);
	return ret;
}

static const struct of_device_id mt8173_mt6391_dt_match[] = {
	{ .compatible = "mediatek,mt8173-mt6391", },
	{ }
};
MODULE_DEVICE_TABLE(of, mt8173_mt6391_dt_match);

static struct platform_driver mt8173_mt6391_driver = {
	.driver = {
		   .name = "mt8173-mt6391",
		   .of_match_table = mt8173_mt6391_dt_match,
		   .pm = &snd_soc_pm_ops,
	},
	.probe = mt8173_mt6391_dev_probe,
};

module_platform_driver(mt8173_mt6391_driver);

MODULE_DESCRIPTION("MT8173 MT6391 ALSA SoC machine driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:mt8173-mt6391");
