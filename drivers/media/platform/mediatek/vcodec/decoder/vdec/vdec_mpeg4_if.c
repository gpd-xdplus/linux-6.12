// SPDX-License-Identifier: GPL-2.0
/*
 * MPEG-4 Part 2 and H.263 decoder for MT8173/MT8176.
 *
 * Unlike every other backend in this driver, this one does not talk to a VPU
 * firmware: no firmware exists for these codecs on this SoC. It programs the
 * codec registers from the AP, which is how the vendor stack drove them. The
 * VP8 backend is the precedent -- it writes VLD registers directly while also
 * messaging the firmware.
 *
 * H.263 is not a separate decoder. It is format 0x80 on the same driver
 * interface and shares this register program, differing only in constants.
 *
 * The output surface is MT21C, the compressed layout: the hardware writes a
 * per-16x16-block coded stream plus two compression tables. The plane sizes
 * below are the vendor's compressed-mode formulas, which reproduce every
 * measured size exactly. Mainline gets those numbers from the VPU firmware
 * (picinfo.fb_sz); with no firmware, this backend computes them.
 */

#include <linux/module.h>
#include <linux/slab.h>

#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../vdec_drv_base.h"

/*
 * Settled by the vendor traces: MPEG-4 writes six register windows and H.263
 * the same six. SYS is absent because it is a syscon here, not an ioremap'd
 * window -- it is written through mtk_vcodec_write_vdecsys().
 */
struct vdec_mpeg4_hw_reg_base {
	void __iomem *misc;	/* MISC / CRC */
	void __iomem *vld;	/* VLD, short map */
	void __iomem *top;	/* VLDTOP: VLD + 0x800 */
	void __iomem *mc;	/* picture info, motion compensation */
	void __iomem *av;	/* MV window */
	void __iomem *pp;	/* post-processing */
};

struct vdec_mpeg4_inst {
	struct vdec_mpeg4_hw_reg_base reg_base;
	struct vdec_pic_info pic_info;
	struct mtk_vcodec_dec_ctx *ctx;
};

/*
 * mtk_vcodec_get_reg_addr() only range-checks against the enum maximum, and the
 * device struct is zero-allocated, so a window the DT never populated comes
 * back as a silent NULL rather than an error. Fail here, named, instead of at
 * the first register access.
 */
static int vdec_mpeg4_get_hw_reg_base(struct vdec_mpeg4_inst *inst)
{
	void __iomem **reg_base = inst->ctx->dev->reg_base;

	inst->reg_base.misc = mtk_vcodec_get_reg_addr(reg_base, VDEC_MISC);
	inst->reg_base.vld = mtk_vcodec_get_reg_addr(reg_base, VDEC_LD);
	inst->reg_base.top = mtk_vcodec_get_reg_addr(reg_base, VDEC_TOP);
	inst->reg_base.mc = mtk_vcodec_get_reg_addr(reg_base, VDEC_CM);
	inst->reg_base.av = mtk_vcodec_get_reg_addr(reg_base, VDEC_AV);
	inst->reg_base.pp = mtk_vcodec_get_reg_addr(reg_base, VDEC_PP);

	if (!inst->reg_base.misc || !inst->reg_base.vld || !inst->reg_base.top ||
	    !inst->reg_base.mc || !inst->reg_base.av || !inst->reg_base.pp) {
		mtk_v4l2_vdec_err(inst->ctx, "vdec: missing register window for MPEG-4");
		return -ENODEV;
	}

	return 0;
}

/*
 * MT21C plane sizes. buf_h is already 64-aligned by the caller (vdec_pic_info
 * documents buf_w/buf_h as 64-aligned from pic_w/pic_h), which is exactly what
 * the vendor's allocation assumes -- the 720p case is 736 coded rows rounded to
 * 768, and without that rounding the sizes miss.
 */
static void vdec_mpeg4_plane_sizes(struct vdec_mpeg4_inst *inst,
				   unsigned int w, unsigned int h)
{
	struct vdec_pic_info *pi = &inst->pic_info;
	unsigned int wh, y_table, c_table, y, c;

	pi->pic_w = w;
	pi->pic_h = h;
	pi->buf_w = ALIGN(w, 64);
	pi->buf_h = ALIGN(h, 64);
	pi->cap_fourcc = V4L2_PIX_FMT_MT21C;

	wh = pi->buf_w * pi->buf_h;

	y_table = (((wh + 0xff) >> 8) + 0xbf) & ~0x3fU;
	c_table = (((y_table >> 1) | 0xf) + 0x80) & ~0x1fU;
	y = (wh + 0xfff) & ~0xfffU;
	c = ((wh >> 1) + 0x1ff) & ~0x1ffU;

	pi->fb_sz[0] = y + y_table;
	pi->fb_sz[1] = c + c_table;
}

static int vdec_mpeg4_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_mpeg4_inst *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	ret = vdec_mpeg4_get_hw_reg_base(inst);
	if (ret) {
		kfree(inst);
		return ret;
	}

	ctx->drv_handle = inst;

	return 0;
}

static int vdec_mpeg4_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			     struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_mpeg4_inst *inst = h_vdec;

	/*
	 * The AP-side register program is not transcribed yet. This is the next
	 * piece: ~105 descriptors for an I-frame and ~568 for a P-frame, of
	 * which 15 vary, plus the P-frame MC SRAM walk whose step count is
	 * stream-dependent. Refuse rather than return success with no picture.
	 */
	mtk_v4l2_vdec_err(inst->ctx, "vdec: MPEG-4 register program not implemented");
	return -EOPNOTSUPP;
}

static int vdec_mpeg4_get_param(void *h_vdec, enum vdec_get_param_type type,
				void *out)
{
	struct vdec_mpeg4_inst *inst = h_vdec;

	switch (type) {
	case GET_PARAM_PIC_INFO:
		/*
		 * The header parser is not written yet, so nothing sets pic_w yet
		 * and the zeroed pic_info is reported unchanged. The sizes are
		 * recomputed whenever it does.
		 */
		if (inst->pic_info.pic_w && inst->pic_info.pic_h)
			vdec_mpeg4_plane_sizes(inst, inst->pic_info.pic_w,
					       inst->pic_info.pic_h);
		*(struct vdec_pic_info *)out = inst->pic_info;
		break;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = 2;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void vdec_mpeg4_deinit(void *h_vdec)
{
	kfree(h_vdec);
}

const struct vdec_common_if vdec_mpeg4_if = {
	.init		= vdec_mpeg4_init,
	.decode		= vdec_mpeg4_decode,
	.get_param	= vdec_mpeg4_get_param,
	.deinit		= vdec_mpeg4_deinit,
};
