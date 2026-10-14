// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Daniel Hsiao <daniel.hsiao@mediatek.com>
 *         PoChun Lin <pochun.lin@mediatek.com>
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/slab.h>

#include "../mtk_vcodec_enc_drv.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../mtk_vcodec_enc.h"
#include "../mtk_vcodec_enc_pm.h"
#include "../venc_drv_base.h"
#include "../venc_ipi_msg.h"
#include "../venc_vpu_if.h"

#define VENC_BITSTREAM_FRAME_SIZE 0x0098
#define VENC_BITSTREAM_HEADER_LEN 0x00e8

/* This ac_tag is vp8 frame tag. */
#define MAX_AC_TAG_SIZE 10

/*
 * enum venc_vp8_vpu_work_buf - vp8 encoder buffer index
 */
enum venc_vp8_vpu_work_buf {
	VENC_VP8_VPU_WORK_BUF_LUMA,
	VENC_VP8_VPU_WORK_BUF_LUMA2,
	VENC_VP8_VPU_WORK_BUF_LUMA3,
	VENC_VP8_VPU_WORK_BUF_CHROMA,
	VENC_VP8_VPU_WORK_BUF_CHROMA2,
	VENC_VP8_VPU_WORK_BUF_CHROMA3,
	VENC_VP8_VPU_WORK_BUF_MV_INFO,
	VENC_VP8_VPU_WORK_BUF_BS_HEADER,
	VENC_VP8_VPU_WORK_BUF_PROB_BUF,
	VENC_VP8_VPU_WORK_BUF_RC_INFO,
	VENC_VP8_VPU_WORK_BUF_RC_CODE,
	VENC_VP8_VPU_WORK_BUF_RC_CODE2,
	VENC_VP8_VPU_WORK_BUF_RC_CODE3,
	VENC_VP8_VPU_WORK_BUF_MAX,
};

/*
 * struct venc_vp8_vpu_config - Structure for vp8 encoder configuration
 *                              AP-W/R : AP is writer/reader on this item
 *                              VPU-W/R: VPU is write/reader on this item
 * @input_fourcc: input fourcc
 * @bitrate: target bitrate (in bps)
 * @pic_w: picture width. Picture size is visible stream resolution, in pixels,
 *         to be used for display purposes; must be smaller or equal to buffer
 *         size.
 * @pic_h: picture height
 * @buf_w: buffer width (with 16 alignment). Buffer size is stream resolution
 *         in pixels aligned to hardware requirements.
 * @buf_h: buffer height (with 16 alignment)
 * @gop_size: group of picture size (key frame)
 * @framerate: frame rate in fps
 * @ts_mode: temporal scalability mode (0: disable, 1: enable)
 *	     support three temporal layers - 0: 7.5fps 1: 7.5fps 2: 15fps.
 */
struct venc_vp8_vpu_config {
	u32 input_fourcc;
	u32 bitrate;
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 gop_size;
	u32 framerate;
	u32 ts_mode;
};

/*
 * struct venc_vp8_vpu_buf - Structure for buffer information
 *                           AP-W/R : AP is writer/reader on this item
 *                           VPU-W/R: VPU is write/reader on this item
 * @iova: IO virtual address
 * @vpua: VPU side memory addr which is used by RC_CODE
 * @size: buffer size (in bytes)
 */
struct venc_vp8_vpu_buf {
	u32 iova;
	u32 vpua;
	u32 size;
};

/*
 * struct venc_vp8_vsi - Structure for VPU driver control and info share
 *                       AP-W/R : AP is writer/reader on this item
 *                       VPU-W/R: VPU is write/reader on this item
 * This structure is allocated in VPU side and shared to AP side.
 * @config: vp8 encoder configuration
 * @work_bufs: working buffer information in VPU side
 * The work_bufs here is for storing the 'size' info shared to AP side.
 * The similar item in struct venc_vp8_inst is for memory allocation
 * in AP side. The AP driver will copy the 'size' from here to the one in
 * struct mtk_vcodec_mem, then invoke mtk_vcodec_mem_alloc to allocate
 * the buffer. After that, bypass the 'dma_addr' to the 'iova' field here for
 * register setting in VPU side.
 */
struct venc_vp8_vsi {
	struct venc_vp8_vpu_config config;
	struct venc_vp8_vpu_buf work_bufs[VENC_VP8_VPU_WORK_BUF_MAX];
};

/*
 * struct venc_vp8_inst - vp8 encoder AP driver instance
 * @hw_base: vp8 encoder hardware register base
 * @work_bufs: working buffer
 * @work_buf_allocated: working buffer allocated flag
 * @frm_cnt: encoded frame count, it's used for I-frame judgement and
 *	     reset when force intra cmd received.
 * @ts_mode: temporal scalability mode (0: disable, 1: enable)
 *	     support three temporal layers - 0: 7.5fps 1: 7.5fps 2: 15fps.
 * @vpu_inst: VPU instance to exchange information between AP and VPU
 * @vsi: driver structure allocated by VPU side and shared to AP side for
 *	 control and info share
 * @ctx: context for v4l2 layer integration
 */
struct venc_vp8_inst {
	void __iomem *hw_base;
	struct mtk_vcodec_mem work_bufs[VENC_VP8_VPU_WORK_BUF_MAX];
	bool work_buf_allocated;
	unsigned int frm_cnt;
	unsigned int ts_mode;
	struct venc_vpu_inst vpu_inst;
	struct venc_vp8_vsi *vsi;
	struct mtk_vcodec_enc_ctx *ctx;
	bool ap;
	u32 *st;
};

static inline u32 vp8_enc_read_reg(struct venc_vp8_inst *inst, u32 addr)
{
	return readl(inst->hw_base + addr);
}

/*
 * AP-driven VP8 encode: the work the VPU firmware does for IPI_VENC_VP8,
 * done here so the encoder runs without the VPU.
 *
 * The firmware keeps one 0x10c-byte instance per session. Its first 0xc0
 * bytes are struct venc_vp8_vsi (config, then the work buffer table); the
 * words after it are private. st[] is that instance, indexed as the firmware
 * indexes it, so each line below can be checked against the firmware's
 * set_param (PMEM 0xa894) and encode (PMEM 0xa298).
 *
 * The rate-control engine inside the encoder still runs the microcode the
 * firmware carries (RC_CODE, copied from VPU data memory as before).
 */
static bool vp8_enc_ap = true;
module_param(vp8_enc_ap, bool, 0644);
MODULE_PARM_DESC(vp8_enc_ap, "Encode VP8 from the AP; 0 uses the VPU (new sessions)");

static bool vp8_enc_regdump;
module_param(vp8_enc_regdump, bool, 0644);
MODULE_PARM_DESC(vp8_enc_regdump, "Log VENC_LT 0x000-0x0fc once a frame is programmed");

static void vp8_enc_dump_regs(struct venc_vp8_inst *inst)
{
	int i;

	for (i = 0; i < 0x100; i += 0x20)
		pr_info("vp8regs %s %03x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			inst->ap ? "ap " : "vpu", i,
			readl(inst->hw_base + i), readl(inst->hw_base + i + 4),
			readl(inst->hw_base + i + 8), readl(inst->hw_base + i + 12),
			readl(inst->hw_base + i + 16), readl(inst->hw_base + i + 20),
			readl(inst->hw_base + i + 24), readl(inst->hw_base + i + 28));
}

#define VP8_AP_ST_WORDS		67
/* config: VSI words 0..8 */
#define ST_FOURCC		0
#define ST_BITRATE		1
#define ST_PIC_W		2
#define ST_PIC_H		3
#define ST_BUF_W		4
#define ST_GOP			6
#define ST_FPS			7
#define ST_TS_MODE		8
/* work_bufs[n]: VSI words 9 + 3n (iova), +1 (vpua), +2 (size) */
#define ST_WB_IOVA(n)		(9 + 3 * (n))
#define ST_WB_VPUA(n)		(10 + 3 * (n))
#define ST_WB_SIZE(n)		(11 + 3 * (n))
/* private */
#define ST_W			0x36
#define ST_H			0x37
#define ST_FMT			0x38
#define ST_STRIDE		0x39
#define ST_GOP_RUN		0x3a
#define ST_KBPS			0x3b
#define ST_FPS_RUN		0x3c
#define ST_KEY_PERIOD		0x3d
#define ST_FRAME		0x3e
#define ST_REF_LAST		0x3f
#define ST_REF_GOLD		0x40
#define ST_TS_A			0x41
#define ST_TS_B			0x42

static inline void vp8_ap_write(struct venc_vp8_inst *inst, u32 reg, u32 val)
{
	writel(val, inst->hw_base + reg);
}

/* MD32 divide: a zero divisor leaves the dividend as the remainder. */
static inline u32 vp8_ap_mod(u32 a, u32 b)
{
	return b ? a % b : a;
}

static inline u32 vp8_ap_div(u32 a, u32 b)
{
	return b ? a / b : 0xffffffff;
}

static int vp8_ap_set_param(struct venc_vp8_inst *inst, u32 type, u32 data)
{
	u32 *s = inst->st;
	u32 mbs, fmt;
	int i;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
		s[ST_FRAME] = 0xffffffff;
		return 0;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		s[ST_KBPS] = clamp_t(u32, data / 1000, 0x40, 9000);
		return 0;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		s[ST_FPS_RUN] = data;
		return 0;
	case VENC_SET_PARAM_GOP_SIZE:
		s[ST_FRAME] = 0xffffffff;
		if (s[ST_TS_MODE] == 1)
			data = (data + 3) & ~3u;
		s[ST_GOP_RUN] = data;
		s[ST_KEY_PERIOD] = data;
		s[ST_GOP] = data;
		return 0;
	default:
		return -EINVAL;
	}

	switch (s[ST_FOURCC]) {
	case 3:
	case 5:
		fmt = 3;
		break;
	case 6:
		fmt = 0;
		break;
	case 7:
		fmt = 4;
		break;
	case 8:
		fmt = 1;
		break;
	case 9:
		fmt = 2;
		break;
	default:
		fmt = 0xffffffff;
		break;
	}
	s[ST_FMT] = fmt;
	s[ST_H] = s[ST_PIC_H];
	s[ST_STRIDE] = s[ST_BUF_W];
	s[ST_W] = s[ST_PIC_W];
	if (s[ST_TS_MODE] == 1)
		s[ST_GOP] = (s[ST_GOP] + 3) & ~3u;
	s[ST_KBPS] = s[ST_BITRATE] / 1000;
	s[ST_FPS_RUN] = s[ST_FPS];
	s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_RC_INFO)] = 0x400;
	s[ST_GOP_RUN] = s[ST_GOP];
	s[ST_KEY_PERIOD] = s[ST_GOP];
	s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_RC_CODE)] = 0x4040;
	s[ST_WB_VPUA(VENC_VP8_VPU_WORK_BUF_RC_CODE)] = s[ST_TS_MODE] == 1 ? 0x45000 : 0x40000;
	if (s[ST_TS_MODE] == 1) {
		s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_RC_CODE3)] = 0x4040;
		s[ST_WB_VPUA(VENC_VP8_VPU_WORK_BUF_RC_CODE2)] = 0x4a000;
		s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_RC_CODE2)] = 0x4040;
		s[ST_WB_VPUA(VENC_VP8_VPU_WORK_BUF_RC_CODE3)] = 0x4f000;
	}
	mbs = ((s[ST_W] + 0xf) >> 4) * ((s[ST_H] + 0x1f) >> 5) * 2;
	for (i = 0; i < 3; i++) {
		s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_LUMA + i)] = mbs * 0x100;
		s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_CHROMA + i)] = (mbs & 0xffffff) << 7;
	}
	s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_MV_INFO)] =
		((s[ST_W] + 0x7f) >> 7) * 8 * ((s[ST_H] + 0xf) >> 4) * 4;
	s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_BS_HEADER)] = 0x64000;
	s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_PROB_BUF)] = 0x64000;
	return 0;
}

/* data[0] of the set_param message the VPU path would send. */
static u32 vp8_ap_param_value(enum venc_set_param_type type, struct venc_enc_param *p)
{
	switch (type) {
	case VENC_SET_PARAM_ADJUST_BITRATE:
		return p->bitrate;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		return p->frm_rate;
	case VENC_SET_PARAM_GOP_SIZE:
		return p->gop_size;
	default:
		return 0;
	}
}

/* The firmware's encode: program one frame and start the engine. */
static void vp8_ap_encode(struct venc_vp8_inst *inst, struct venc_frm_buf *frm_buf,
			  struct mtk_vcodec_mem *bs_buf)
{
	u32 *s = inst->st;
	u32 in[3], bs_addr, bs_size;
	u32 frame, phase, wmb, hmb, fmt, smb, cmb, pad, r40, rc;
	bool key;
	u32 b16 = 0, b18 = 0, b20 = 0, b22 = 0, b23 = 0;
	int i;

	for (i = 0; i < 3; i++)
		in[i] = frm_buf->fb_addr[i].dma_addr;
	bs_addr = bs_buf->dma_addr;
	bs_size = bs_buf->size;

	s[ST_FRAME] = s[ST_FRAME] == 0xffffffff ? 0 : s[ST_FRAME] + 1;
	frame = s[ST_FRAME];

	vp8_ap_write(inst, 0x0a8, 0);
	vp8_ap_write(inst, 0x0a8, 0);
	vp8_ap_write(inst, 0x0a8, 1);
	vp8_ap_write(inst, 0x0ec, 1);
	vp8_ap_write(inst, 0x004, s[ST_KEY_PERIOD] + s[ST_GOP_RUN] * 0x4000 - 0x4000000);
	vp8_ap_write(inst, 0x008, 0x8bae9bae);
	vp8_ap_write(inst, 0x00c, 0x105c0000);

	wmb = (s[ST_W] + 0xf) >> 4;
	hmb = (s[ST_H] + 0xf) >> 4;
	vp8_ap_write(inst, 0x024, hmb * 0x100 + wmb * hmb * 0x10000 + wmb);

	/* Luma and chroma strides in macroblocks. */
	fmt = s[ST_FMT];
	cmb = wmb;
	smb = 0xe9002024;	/* what the firmware leaves for formats it does not set */
	if (fmt == 0 || fmt == 4 || fmt == 3) {
		smb = (s[ST_STRIDE] + 0xf) >> 4;
		cmb = smb;
		if (fmt == 3 && s[ST_FOURCC] == 5)
			cmb = (((s[ST_STRIDE] >> 1) + 0xf) & ~0xfu) >> 3;
		else if (fmt == 3 && s[ST_FOURCC] == 10)
			cmb = s[ST_STRIDE] >> 4;
	}
	pad = s[ST_STRIDE] - s[ST_W];
	if (pad == 0x10)
		pad = 0;
	else if (pad > 0x10)
		pad -= 0x10;
	vp8_ap_write(inst, 0x028, pad * 0x20 + cmb * 0x800 + smb * 0x200000 + fmt * 0x20000000 +
		     (((s[ST_H] + 0xf) & ~0xfu) - s[ST_H]));

	phase = vp8_ap_mod(frame, s[ST_GOP_RUN]);
	/* A key frame: the first one without a key period, or phase 0 of the GOP. */
	key = (!s[ST_KEY_PERIOD] && !frame) || (s[ST_GOP_RUN] && !phase);
	vp8_ap_write(inst, 0x010, (phase > 1 ? 0x100 : 0) + 0x8000 + (key ? 4 : 0) +
		     (!phase ? 2 : 0));
	vp8_ap_write(inst, 0x014, frame);
	vp8_ap_write(inst, 0x018, frame);
	vp8_ap_write(inst, 0x01c, s[ST_KEY_PERIOD] ?
		     s[ST_KEY_PERIOD] * (frame / s[ST_KEY_PERIOD]) : 0);
	vp8_ap_write(inst, 0x020, 1);

	r40 = key ? 0x8250007f : 0x8210007f;

	if (s[ST_TS_MODE] == 1) {
		if (vp8_ap_mod(frame, s[ST_GOP_RUN]) == 0) {
			s[ST_TS_A] = 1;
			s[ST_REF_GOLD] = 1;
			s[ST_TS_B] = 0xffffffff;
			s[ST_REF_LAST] = 0;
			b22 = 1;
		} else if ((frame & 3) == 0 || (frame & 1) == 0) {
			u32 next = 1 - s[ST_TS_A];

			s[ST_REF_LAST] = s[ST_TS_A];
			s[ST_REF_GOLD] = next;
			if ((frame & 3) == 0) {
				s[ST_TS_A] = next;
				s[ST_TS_B] = 0xffffffff;
				b22 = 1;
			} else {
				s[ST_TS_B] = next;
				b20 = 1;
				b16 = 1;
			}
			b23 = 1;
		} else {
			s[ST_REF_LAST] = (frame & 3) == 1 ? s[ST_TS_A] : s[ST_TS_B];
			s[ST_REF_GOLD] = 2;
			b16 = 1;
			if ((frame & 3) == 1) {
				b18 = 1;
				b23 = 1;
			}
		}
		r40 = b18 << 18 | b20 << 20 | b22 << 22 | b23 << 23 | (r40 & 0xfe0affff) | b16 << 16;
	} else if ((frame & 1) == 0) {
		s[ST_REF_GOLD] = 1;
		s[ST_REF_LAST] = 0;
	} else {
		s[ST_REF_LAST] = 1;
		s[ST_REF_GOLD] = 0;
	}
	vp8_ap_write(inst, 0x040, r40);
	vp8_ap_write(inst, 0x048, s[ST_KBPS]);
	vp8_ap_write(inst, 0x04c, s[ST_FPS_RUN] << 16);
	if (s[ST_TS_MODE] == 1) {
		u32 layer = (frame & 3) == 0 ? 0 : (frame & 3) == 2 ? 1 : 2;

		vp8_ap_write(inst, 0x050, 0x7f00);
		vp8_ap_write(inst, 0x054, layer << 16 | 0x2300724);
	}

	vp8_ap_write(inst, 0x068, bs_size >> 7);
	vp8_ap_write(inst, 0x0e4, s[ST_WB_SIZE(VENC_VP8_VPU_WORK_BUF_BS_HEADER)] >> 7);
	vp8_ap_write(inst, 0x064, bs_addr >> 4);
	vp8_ap_write(inst, 0x0e0, s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_BS_HEADER)] >> 4);
	vp8_ap_write(inst, 0x0f0, s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_PROB_BUF)] >> 4);
	vp8_ap_write(inst, 0x06c, in[0] >> 4);
	if (s[ST_FOURCC] == 3) {
		vp8_ap_write(inst, 0x070, in[1] >> 4);
		vp8_ap_write(inst, 0x094, in[2] >> 4);
	} else if (s[ST_FOURCC] == 5) {
		vp8_ap_write(inst, 0x094, in[1] >> 4);
		vp8_ap_write(inst, 0x070, in[2] >> 4);
	} else {
		vp8_ap_write(inst, 0x070, in[1] >> 4);
	}

	vp8_ap_write(inst, 0x074,
		     s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_LUMA + s[ST_REF_LAST])] >> 4);
	vp8_ap_write(inst, 0x078,
		     s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_CHROMA + s[ST_REF_LAST])] >> 4);
	vp8_ap_write(inst, 0x084, s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_MV_INFO)] >> 4);
	vp8_ap_write(inst, 0x07c,
		     s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_LUMA + s[ST_REF_GOLD])] >> 4);
	vp8_ap_write(inst, 0x080,
		     s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_CHROMA + s[ST_REF_GOLD])] >> 4);
	vp8_ap_write(inst, 0x088, s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_MV_INFO)] >> 4);

	if (s[ST_TS_MODE] == 1 && (frame & 3) == 2)
		rc = s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_RC_CODE2)];
	else if (s[ST_TS_MODE] == 1 && (frame & 3))
		rc = s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_RC_CODE3)];
	else
		rc = s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_RC_CODE)];
	vp8_ap_write(inst, 0x08c, rc >> 4);
	vp8_ap_write(inst, 0x090, s[ST_WB_IOVA(VENC_VP8_VPU_WORK_BUF_RC_INFO)] >> 4);
	vp8_ap_write(inst, 0x0a4, 0x1f);
	vp8_ap_write(inst, 0x000, (frame ? 0x800000 : 0) + 0xf609916);
	vp8_ap_write(inst, 0x058, 4);

	inst->vpu_inst.is_key_frm = !frame ||
		(s[ST_KEY_PERIOD] && frame % s[ST_KEY_PERIOD] == 0);
}

static void vp8_enc_free_work_buf(struct venc_vp8_inst *inst)
{
	int i;

	/* Buffers need to be freed by AP. */
	for (i = 0; i < VENC_VP8_VPU_WORK_BUF_MAX; i++) {
		if (inst->work_bufs[i].size == 0)
			continue;
		mtk_vcodec_mem_free(inst->ctx, &inst->work_bufs[i]);
	}
}

static int vp8_enc_alloc_work_buf(struct venc_vp8_inst *inst)
{
	int i;
	int ret = 0;
	struct venc_vp8_vpu_buf *wb = inst->vsi->work_bufs;

	for (i = 0; i < VENC_VP8_VPU_WORK_BUF_MAX; i++) {
		if (wb[i].size == 0)
			continue;
		/*
		 * This 'wb' structure is set by VPU side and shared to AP for
		 * buffer allocation and IO virtual addr mapping. For most of
		 * the buffers, AP will allocate the buffer according to 'size'
		 * field and store the IO virtual addr in 'iova' field. For the
		 * RC_CODEx buffers, they are pre-allocated in the VPU side
		 * because they are inside VPU SRAM, and save the VPU addr in
		 * the 'vpua' field. The AP will translate the VPU addr to the
		 * corresponding IO virtual addr and store in 'iova' field.
		 */
		inst->work_bufs[i].size = wb[i].size;
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->work_bufs[i]);
		if (ret) {
			mtk_venc_err(inst->ctx, "cannot alloc work_bufs[%d]", i);
			goto err_alloc;
		}
		/*
		 * This RC_CODEx is pre-allocated by VPU and saved in VPU addr.
		 * So we need use memcpy to copy RC_CODEx from VPU addr into IO
		 * virtual addr in 'iova' field for reg setting in VPU side.
		 */
		if (i == VENC_VP8_VPU_WORK_BUF_RC_CODE ||
		    i == VENC_VP8_VPU_WORK_BUF_RC_CODE2 ||
		    i == VENC_VP8_VPU_WORK_BUF_RC_CODE3) {
			struct mtk_vcodec_fw *handler;
			void *tmp_va;

			handler = inst->vpu_inst.ctx->dev->fw_handler;
			tmp_va = mtk_vcodec_fw_map_dm_addr(handler,
							   wb[i].vpua);
			memcpy(inst->work_bufs[i].va, tmp_va, wb[i].size);
		}
		wb[i].iova = inst->work_bufs[i].dma_addr;

		mtk_venc_debug(inst->ctx, "work_bufs[%d] va=0x%p,iova=%pad,size=%zu",
			       i, inst->work_bufs[i].va,
			       &inst->work_bufs[i].dma_addr,
			       inst->work_bufs[i].size);
	}

	return ret;

err_alloc:
	vp8_enc_free_work_buf(inst);

	return ret;
}

static unsigned int vp8_enc_wait_venc_done(struct venc_vp8_inst *inst)
{
	unsigned int irq_status = 0;
	struct mtk_vcodec_enc_ctx *ctx = (struct mtk_vcodec_enc_ctx *)inst->ctx;

	if (!mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					  WAIT_INTR_TIMEOUT_MS, 0)) {
		irq_status = ctx->irq_status;
		mtk_venc_debug(ctx, "isr return %x", irq_status);
	}
	return irq_status;
}

/*
 * Compose ac_tag, bitstream header and bitstream payload into
 * one bitstream buffer.
 */
static int vp8_enc_compose_one_frame(struct venc_vp8_inst *inst,
				     struct mtk_vcodec_mem *bs_buf,
				     unsigned int *bs_size)
{
	unsigned int not_key;
	u32 bs_frm_size;
	u32 bs_hdr_len;
	unsigned int ac_tag_size;
	u8 ac_tag[MAX_AC_TAG_SIZE];
	u32 tag;

	bs_frm_size = vp8_enc_read_reg(inst, VENC_BITSTREAM_FRAME_SIZE);
	bs_hdr_len = vp8_enc_read_reg(inst, VENC_BITSTREAM_HEADER_LEN);

	/* if a frame is key frame, not_key is 0 */
	not_key = !inst->vpu_inst.is_key_frm;
	tag = (bs_hdr_len << 5) | 0x10 | not_key;
	ac_tag[0] = tag & 0xff;
	ac_tag[1] = (tag >> 8) & 0xff;
	ac_tag[2] = (tag >> 16) & 0xff;

	/* key frame */
	if (not_key == 0) {
		ac_tag_size = MAX_AC_TAG_SIZE;
		ac_tag[3] = 0x9d;
		ac_tag[4] = 0x01;
		ac_tag[5] = 0x2a;
		ac_tag[6] = inst->vsi->config.pic_w;
		ac_tag[7] = inst->vsi->config.pic_w >> 8;
		ac_tag[8] = inst->vsi->config.pic_h;
		ac_tag[9] = inst->vsi->config.pic_h >> 8;
	} else {
		ac_tag_size = 3;
	}

	if (bs_buf->size < bs_hdr_len + bs_frm_size + ac_tag_size) {
		mtk_venc_err(inst->ctx, "bitstream buf size is too small(%zu)", bs_buf->size);
		return -EINVAL;
	}

	/*
	* (1) The vp8 bitstream header and body are generated by the HW vp8
	* encoder separately at the same time. We cannot know the bitstream
	* header length in advance.
	* (2) From the vp8 spec, there is no stuffing byte allowed between the
	* ac tag, bitstream header and bitstream body.
	*/
	memmove(bs_buf->va + bs_hdr_len + ac_tag_size,
		bs_buf->va, bs_frm_size);
	memcpy(bs_buf->va + ac_tag_size,
	       inst->work_bufs[VENC_VP8_VPU_WORK_BUF_BS_HEADER].va,
	       bs_hdr_len);
	memcpy(bs_buf->va, ac_tag, ac_tag_size);
	*bs_size = bs_frm_size + bs_hdr_len + ac_tag_size;

	return 0;
}

static int vp8_enc_encode_frame(struct venc_vp8_inst *inst,
				struct venc_frm_buf *frm_buf,
				struct mtk_vcodec_mem *bs_buf,
				unsigned int *bs_size)
{
	int ret = 0;
	unsigned int irq_status;

	mtk_venc_debug(inst->ctx, "->frm_cnt=%d", inst->frm_cnt);

	if (inst->ap) {
		vp8_ap_encode(inst, frm_buf, bs_buf);
	} else {
		ret = vpu_enc_encode(&inst->vpu_inst, 0, frm_buf, bs_buf, NULL);
		if (ret)
			return ret;
	}
	if (vp8_enc_regdump)
		vp8_enc_dump_regs(inst);

	irq_status = vp8_enc_wait_venc_done(inst);
	if (irq_status != MTK_VENC_IRQ_STATUS_FRM) {
		mtk_venc_err(inst->ctx, "irq_status=%d failed", irq_status);
		return -EIO;
	}

	if (vp8_enc_compose_one_frame(inst, bs_buf, bs_size)) {
		mtk_venc_err(inst->ctx, "vp8_enc_compose_one_frame failed");
		return -EINVAL;
	}

	inst->frm_cnt++;
	mtk_venc_debug(inst->ctx, "<-size=%d key_frm=%d", *bs_size, inst->vpu_inst.is_key_frm);

	return ret;
}

static int vp8_enc_init(struct mtk_vcodec_enc_ctx *ctx)
{
	int ret = 0;
	struct venc_vp8_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->vpu_inst.ctx = ctx;
	inst->vpu_inst.id = IPI_VENC_VP8;
	inst->hw_base = mtk_vcodec_get_reg_addr(inst->ctx->dev->reg_base, VENC_LT_SYS);
	inst->ap = vp8_enc_ap;

	if (inst->ap) {
		inst->st = kcalloc(VP8_AP_ST_WORDS, sizeof(u32), GFP_KERNEL);
		if (inst->st)
			inst->st[ST_FRAME] = 0xffffffff;
		ret = inst->st ? 0 : -ENOMEM;
		inst->vsi = (struct venc_vp8_vsi *)inst->st;
		mtk_venc_debug(ctx, "vp8 encode from the AP");
	} else {
		ret = vpu_enc_init(&inst->vpu_inst);
		inst->vsi = (struct venc_vp8_vsi *)inst->vpu_inst.vsi;
	}

	if (ret)
		kfree(inst);
	else
		ctx->drv_handle = inst;

	return ret;
}

static int vp8_enc_encode(void *handle,
			  enum venc_start_opt opt,
			  struct venc_frm_buf *frm_buf,
			  struct mtk_vcodec_mem *bs_buf,
			  struct venc_done_result *result)
{
	int ret = 0;
	struct venc_vp8_inst *inst = (struct venc_vp8_inst *)handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;

	enable_irq(ctx->dev->enc_irq);

	switch (opt) {
	case VENC_START_OPT_ENCODE_FRAME:
		ret = vp8_enc_encode_frame(inst, frm_buf, bs_buf,
					   &result->bs_size);
		if (ret)
			goto encode_err;
		result->is_key_frm = inst->vpu_inst.is_key_frm;
		break;

	default:
		mtk_venc_err(ctx, "opt not support:%d", opt);
		ret = -EINVAL;
		break;
	}

encode_err:

	disable_irq(ctx->dev->enc_irq);
	return ret;
}

static int vp8_enc_set_param(void *handle,
			     enum venc_set_param_type type,
			     struct venc_enc_param *enc_prm)
{
	int ret = 0;
	struct venc_vp8_inst *inst = (struct venc_vp8_inst *)handle;

	mtk_venc_debug(inst->ctx, "->type=%d", type);

	switch (type) {
	case VENC_SET_PARAM_ENC:
		inst->vsi->config.input_fourcc = enc_prm->input_yuv_fmt;
		inst->vsi->config.bitrate = enc_prm->bitrate;
		inst->vsi->config.pic_w = enc_prm->width;
		inst->vsi->config.pic_h = enc_prm->height;
		inst->vsi->config.buf_w = enc_prm->buf_width;
		inst->vsi->config.buf_h = enc_prm->buf_height;
		inst->vsi->config.gop_size = enc_prm->gop_size;
		inst->vsi->config.framerate = enc_prm->frm_rate;
		inst->vsi->config.ts_mode = inst->ts_mode;
		if (inst->ap)
			ret = vp8_ap_set_param(inst, type, 0);
		else
			ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		if (ret)
			break;
		if (inst->work_buf_allocated) {
			vp8_enc_free_work_buf(inst);
			inst->work_buf_allocated = false;
		}
		ret = vp8_enc_alloc_work_buf(inst);
		if (ret)
			break;
		inst->work_buf_allocated = true;
		break;

	/*
	 * VENC_SET_PARAM_TS_MODE must be called before VENC_SET_PARAM_ENC
	 */
	case VENC_SET_PARAM_TS_MODE:
		inst->ts_mode = 1;
		mtk_venc_debug(inst->ctx, "set ts_mode");
		break;

	default:
		if (inst->ap)
			ret = vp8_ap_set_param(inst, type, vp8_ap_param_value(type, enc_prm));
		else
			ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		break;
	}

	return ret;
}

static int vp8_enc_deinit(void *handle)
{
	int ret = 0;
	struct venc_vp8_inst *inst = (struct venc_vp8_inst *)handle;

	if (!inst->ap)
		ret = vpu_enc_deinit(&inst->vpu_inst);

	if (inst->work_buf_allocated)
		vp8_enc_free_work_buf(inst);

	kfree(inst->st);
	kfree(inst);
	return ret;
}

const struct venc_common_if venc_vp8_if = {
	.init = vp8_enc_init,
	.encode = vp8_enc_encode,
	.set_param = vp8_enc_set_param,
	.deinit = vp8_enc_deinit,
};
