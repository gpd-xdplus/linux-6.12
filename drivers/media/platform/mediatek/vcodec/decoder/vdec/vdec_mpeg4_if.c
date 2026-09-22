// SPDX-License-Identifier: GPL-2.0
/*
 * MPEG-4 Part 2 and H.263 decoder for MT8173/MT8176.
 *
 * Unlike every other backend in this driver, this one does not talk to a VPU
 * firmware: no firmware exists for these codecs on this SoC. It programs the
 * codec registers from the AP, which is how the vendor stack drove them.
 *
 * H.263 is not a separate decoder. It is format 0x80 on the same driver
 * interface and shares this register program, differing only in constants.
 *
 * The picture header is parsed in software; the hardware is handed the
 * bitstream with its reader advanced to the first macroblock. It reconstructs
 * into three internal frame stores and writes each picture out, uncompressed,
 * to the capture buffer in the plain 16x32-block layout (MM21).
 *
 * The per-frame program is a flat ordered list of register writes, plus a
 * read-modify-write on a handful of handshake registers and, on P pictures, a
 * walk of the MC SRAM. It is reproduced here in the vendor's order.
 */

#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../vdec_drv_base.h"
#include "../../common/mtk_vcodec_intr.h"

/* VOP / picture coding types, as they appear in the picture header. */
#define MP4_PIC_I			0
#define MP4_PIC_P			1
#define MP4_PIC_B			2
#define MP4_PIC_S			3

/* SYS is a syscon here and is reached through mtk_vcodec_write_vdecsys(). */
#define MP4_SYS_CG			0x000
#define MP4_SYS_CG_ACTIVE		0x00000010
#define MP4_SYS_CKEN			0x018

#define MP4_MISC_SRST_SEL		0x004
#define MP4_MISC_SYS_SEL		0x084
#define MP4_MISC_SPEC_CON		0x0c8
#define MP4_MISC_FUNC_CON		0x0cc
#define MP4_MISC_DCM_CON		0x0ec
#define MP4_MISC_SRST			0x0f4
#define MP4_MISC_IRQ_CFG		0x0a4
#define MP4_MISC_IRQ_DONE		0x00001000
#define MP4_MISC_IRQ_DEC_OK		0x00010000
#define MP4_MISC_BREAK			0x100
#define MP4_MISC_BREAK_STAT		0x104
#define MP4_MISC_BREAK_DONE		0x00000011
#define MP4_MISC_IRQ_CON		0x178

#define MP4_VLD_SRST			0x108
#define MP4_PP_CON			0x03c
#define MP4_MC_SRAM_ADDR		0x93c
#define MP4_MC_SRAM_DATA		0x940

/* The MC-SRAM walk starts here; a session constant in both vendor captures. */
#define MP4_MC_SRAM_BASE		0x1800

/* set_hw_init_reg's three data words, fixed by the vendor session struct. */
#define MP4_MISC_SPEC_CON_VAL		0x000001fd
#define MP4_MISC_FUNC_CON_VAL		0x7e6a1108
#define MP4_MISC_IRQ_CON_VAL		0x0000005f

#define MP4_MAX_FB			3
#define MP4_DCAC_BUF_SZ			0x20000

/*
 * Settled by the vendor traces: MPEG-4 writes six register windows and H.263
 * the same six. SYS is a syscon here, written through mtk_vcodec_write_vdecsys().
 */
struct vdec_mpeg4_hw_reg_base {
	void __iomem *misc;	/* MISC / CRC */
	void __iomem *vld;	/* VLD, short map */
	void __iomem *top;	/* VLDTOP: VLD + 0x800 */
	void __iomem *mc;	/* picture info, motion compensation */
	void __iomem *av;	/* MV window */
	void __iomem *pp;	/* post-processing */
};

/*
 * The picture-header fields the register program consumes. Everything the
 * hardware is told about the stream passes through here.
 */
struct vdec_mpeg4_hdr {
	unsigned int pic_type;
	unsigned int prev_pic_type;
	unsigned int rounding;
	unsigned int intra_dc_vlc_thr;
	unsigned int quant;
	unsigned int time_res;		/* vop_time_increment_resolution */
	unsigned int src_fmt;		/* H.263 source_format, 0 for MPEG-4 */
	unsigned int width;
	unsigned int height;
	int last_time;
	int time_delta;			/* this picture's delta from its ref */
	int time_delta_b;		/* the B-picture delta */
	unsigned int fcode;		/* vop_fcode, 1 on the H.263 path */
	unsigned int fcode_b;		/* the B-picture backward fcode */
	bool coded;
};

struct vdec_mpeg4_inst {
	struct vdec_mpeg4_hw_reg_base reg_base;
	struct vdec_pic_info pic_info;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_mpeg4_hdr hdr;
	bool h263;
	bool bufs_valid;
	/* The frame this decoder just finished, handed back on the next ask. */
	struct vdec_fb *disp_fb;
	/*
	 * Capture buffers are never references here, so every one goes back
	 * through the free list once it is displayed or left unused.
	 */
	struct vdec_fb *free_q[32];
	unsigned int free_head;
	unsigned int free_tail;
	/*
	 * The hardware reads the bitstream from this decoder's own allocation,
	 * never the client's: the vendor copies in and keeps 0x300 of slack
	 * past the end, which the barrel shifter reads into.
	 */
	struct mtk_vcodec_mem bs_buf;
	unsigned int ref_slot;
	/* Bits the header parse consumed, counted from byte 0 of the picture. */
	unsigned int hdr_bits;
	unsigned int mb_w;
	unsigned int mb_h;
	unsigned int mb_cnt;
	unsigned int coded_w;		/* 16-aligned width */
	unsigned int coded_h;		/* 16-aligned height */
	unsigned int frm_h;		/* 32-aligned height, the frame pitch */
	struct mtk_vcodec_mem dcac_buf;
	struct mtk_vcodec_mem work_buf;
	struct mtk_vcodec_mem mv_buf;
	struct mtk_vcodec_mem frm_buf[MP4_MAX_FB];
};

/* A bit reader over the coded picture, MSB first. */
struct vdec_mpeg4_bits {
	const u8 *data;
	unsigned int size;
	unsigned int pos;
};

static u32 mp4_get_bits(struct vdec_mpeg4_bits *b, unsigned int n)
{
	u32 val = 0;

	while (n--) {
		unsigned int byte = b->pos >> 3;
		u32 bit = 0;

		if (byte < b->size)
			bit = (b->data[byte] >> (7 - (b->pos & 7))) & 1;
		b->pos++;
		val = (val << 1) | bit;
	}

	return val;
}

static bool mp4_bits_left(struct vdec_mpeg4_bits *b)
{
	return (b->pos >> 3) < b->size;
}

/* Bits needed to hold vop_time_increment, as MPEG-4 Part 2 defines it. */
static unsigned int mp4_time_bits(unsigned int res)
{
	unsigned int bits = 1;

	while ((1U << bits) < res && bits < 16)
		bits++;

	return bits;
}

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

static void mp4_sys_w(struct vdec_mpeg4_inst *inst, unsigned int reg, u32 val)
{
	mtk_vcodec_write_vdecsys(inst->ctx, reg, val);
}

static void mp4_w(struct vdec_mpeg4_inst *inst, void __iomem *base,
		 unsigned int reg, u32 val)
{
	writel(val, base + reg);
}

/* The vendor's op 6: reg = val | (pad & old). The read half is real. */
static void mp4_rmw(struct vdec_mpeg4_inst *inst, void __iomem *base,
		    unsigned int reg, u32 val, u32 pad)
{
	writel(val | (pad & readl(base + reg)), base + reg);
}

/*
 * Plain MM21, pitched like the internal frame stores: 16-pixel columns and
 * 32-row blocks. Each plane carries one spare block row for consumers that
 * fetch past the last block.
 */
static void vdec_mpeg4_plane_sizes(struct vdec_mpeg4_inst *inst,
				   unsigned int w, unsigned int h)
{
	struct vdec_pic_info *pi = &inst->pic_info;

	pi->pic_w = w;
	pi->pic_h = h;
	pi->buf_w = ALIGN(w, 16);
	pi->buf_h = ALIGN(h, 32);
	pi->cap_fourcc = V4L2_PIX_FMT_MM21;
	pi->fb_sz[0] = pi->buf_w * (pi->buf_h + 32);
	pi->fb_sz[1] = pi->buf_w * (pi->buf_h / 2 + 32);
}

static void vdec_mpeg4_free_bufs(struct vdec_mpeg4_inst *inst)
{
	int i;

	mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->dcac_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->work_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf);
	for (i = 0; i < MP4_MAX_FB; i++)
		mtk_vcodec_mem_free(inst->ctx, &inst->frm_buf[i]);

	inst->bufs_valid = false;
}

/*
 * The geometry the register program is written in terms of, plus the working
 * buffers whose addresses it hands to the hardware. work_buf holds two
 * regions back to back: the MC-SRAM staging region the P-frame walk reads
 * into, then the second work area that follows it in the vendor layout.
 */
static int vdec_mpeg4_alloc_bufs(struct vdec_mpeg4_inst *inst,
				 unsigned int w, unsigned int h)
{
	unsigned int sram_sz, work2_sz, frm_sz;
	int i, ret;

	/*
	 * A VOP whose VOL never arrived parses to nonsense, and allocating on
	 * it oopses the DMA layer rather than failing the frame.
	 */
	if (!w || !h || w > MTK_VDEC_MAX_W || h > MTK_VDEC_MAX_H) {
		mtk_vdec_err(inst->ctx, "MPEG-4 refusing %ux%u", w, h);
		return -EINVAL;
	}

	vdec_mpeg4_free_bufs(inst);

	inst->coded_w = ALIGN(w, 16);
	inst->coded_h = ALIGN(h, 16);
	inst->frm_h = ALIGN(h, 32);
	inst->mb_w = inst->coded_w >> 4;
	inst->mb_h = inst->coded_h >> 4;
	inst->mb_cnt = inst->mb_w * inst->mb_h;

	sram_sz = ((inst->mb_cnt + 0x7f) >> 1) & 0x7fffffc0;
	work2_sz = inst->mb_cnt * 0x20;
	frm_sz = inst->coded_w * inst->frm_h * 3 / 2;

	inst->dcac_buf.size = MP4_DCAC_BUF_SZ;
	ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->dcac_buf);
	if (ret)
		goto err;

	inst->work_buf.size = sram_sz + work2_sz;
	ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->work_buf);
	if (ret)
		goto err;

	inst->mv_buf.size = ALIGN(inst->mb_cnt * 0x20, 0x40);
	ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->mv_buf);
	if (ret)
		goto err;

	for (i = 0; i < MP4_MAX_FB; i++) {
		inst->frm_buf[i].size = frm_sz;
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->frm_buf[i]);
		if (ret)
			goto err;
	}

	inst->bufs_valid = true;
	vdec_mpeg4_plane_sizes(inst, w, h);

	return 0;

err:
	vdec_mpeg4_free_bufs(inst);
	return ret;
}

/*
 * MPEG-4 Part 2 VOL header. Only the fields the register program needs are
 * kept; the rest is skipped in syntax order because the sizes are positional.
 */
static int mp4_parse_vol(struct vdec_mpeg4_inst *inst,
			 struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	unsigned int shape, aspect;

	mp4_get_bits(b, 1);			/* random_accessible_vol */
	mp4_get_bits(b, 8);			/* video_object_type_indication */
	if (mp4_get_bits(b, 1))			/* is_object_layer_identifier */
		mp4_get_bits(b, 7);
	aspect = mp4_get_bits(b, 4);
	if (aspect == 0xf)
		mp4_get_bits(b, 16);
	if (mp4_get_bits(b, 1)) {		/* vol_control_parameters */
		mp4_get_bits(b, 3);
		if (mp4_get_bits(b, 1))		/* vbv_parameters */
			mp4_get_bits(b, 79);
	}
	shape = mp4_get_bits(b, 2);
	if (shape == 3)
		mp4_get_bits(b, 4);
	mp4_get_bits(b, 1);			/* marker */
	hdr->time_res = mp4_get_bits(b, 16);
	mp4_get_bits(b, 1);			/* marker */
	if (mp4_get_bits(b, 1))			/* fixed_vop_rate */
		mp4_get_bits(b, mp4_time_bits(hdr->time_res));

	if (shape != 0) {
		mtk_vdec_err(inst->ctx, "only rectangular VOLs are supported");
		return -EINVAL;
	}

	mp4_get_bits(b, 1);
	hdr->width = mp4_get_bits(b, 13);
	mp4_get_bits(b, 1);
	hdr->height = mp4_get_bits(b, 13);
	mp4_get_bits(b, 1);

	if (!hdr->width || !hdr->height)
		return -EINVAL;

	return 0;
}

static int mp4_parse_vop(struct vdec_mpeg4_inst *inst,
			 struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	unsigned int modulo = 0, inc;
	int time;

	hdr->prev_pic_type = hdr->pic_type;
	hdr->fcode = 0;
	hdr->fcode_b = 0;
	hdr->pic_type = mp4_get_bits(b, 2);
	while (mp4_get_bits(b, 1) && mp4_bits_left(b))
		modulo++;
	mp4_get_bits(b, 1);			/* marker */
	inc = mp4_get_bits(b, mp4_time_bits(hdr->time_res));
	mp4_get_bits(b, 1);			/* marker */

	hdr->coded = mp4_get_bits(b, 1);
	if (!hdr->coded)
		return 0;

	time = modulo * hdr->time_res + inc;
	if (hdr->pic_type == MP4_PIC_B) {
		hdr->time_delta_b = time - hdr->last_time;
	} else {
		hdr->time_delta = time - hdr->last_time;
		hdr->last_time = time;
	}

	hdr->rounding = 0;
	if (hdr->pic_type == MP4_PIC_P || hdr->pic_type == MP4_PIC_S)
		hdr->rounding = mp4_get_bits(b, 1);
	hdr->intra_dc_vlc_thr = mp4_get_bits(b, 3);
	hdr->quant = mp4_get_bits(b, 5);
	/* vop_fcode closes the VOP header; it reaches the hardware in +0x088. */
	if (hdr->pic_type != MP4_PIC_I) {
		hdr->fcode = mp4_get_bits(b, 3);
		if (hdr->pic_type == MP4_PIC_B)
			hdr->fcode_b = mp4_get_bits(b, 3);
	}

	return 0;
}

/*
 * H.263 short video header. The picture size is carried as source_format
 * alone, so it is the header that sizes the session.
 */
static int mp4_parse_short_header(struct vdec_mpeg4_inst *inst,
				  struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	unsigned int tr;

	mp4_get_bits(b, 22);			/* picture start code */
	tr = mp4_get_bits(b, 8);		/* temporal_reference */
	mp4_get_bits(b, 2);			/* marker, zero */
	mp4_get_bits(b, 3);			/* split screen, camera, freeze */
	hdr->src_fmt = mp4_get_bits(b, 3);

	switch (hdr->src_fmt) {
	case 1:
		hdr->width = 128;
		hdr->height = 96;
		break;
	case 2:
	case 3:
	case 4:
	case 5:
		hdr->width = 176U << (hdr->src_fmt - 2);
		hdr->height = 144U << (hdr->src_fmt - 2);
		break;
	default:
		mtk_vdec_err(inst->ctx, "unsupported H.263 source format %u",
			     hdr->src_fmt);
		return -EINVAL;
	}

	hdr->prev_pic_type = hdr->pic_type;
	hdr->pic_type = mp4_get_bits(b, 1) ? MP4_PIC_P : MP4_PIC_I;
	mp4_get_bits(b, 4);			/* unrestricted MV, AP, AC, PB */
	hdr->quant = mp4_get_bits(b, 5);
	mp4_get_bits(b, 1);			/* zero bit */
	while (mp4_get_bits(b, 1) && mp4_bits_left(b))
		mp4_get_bits(b, 8);		/* PEI / PSUPP */

	hdr->coded = true;
	hdr->rounding = 0;
	hdr->intra_dc_vlc_thr = 0;
	hdr->fcode = 1;
	hdr->fcode_b = 0;
	hdr->last_time = tr;
	return 0;
}

/*
 * The short header path never fills the time fields, so the time-delta
 * registers stay zero there -- that is the vendor behaviour, not a shortcut.
 */
static int mp4_parse_header(struct vdec_mpeg4_inst *inst,
			    struct mtk_vcodec_mem *bs)
{
	struct vdec_mpeg4_bits b = { .data = bs->va, .size = bs->size };
	const u8 *p = bs->va;
	unsigned int i;
	int ret;

	if (!p || bs->size < 4)
		return -EINVAL;

	if (inst->h263) {
		inst->hdr.time_delta = 0;
		inst->hdr.time_delta_b = 0;
		ret = mp4_parse_short_header(inst, &b);
		inst->hdr_bits = b.pos;
		return ret;
	}

	for (i = 0; i + 3 < bs->size; i++) {
		if (p[i] || p[i + 1] || p[i + 2] != 1)
			continue;

		b.pos = (i + 4) * 8;
		if (p[i + 3] >= 0x20 && p[i + 3] <= 0x2f) {
			ret = mp4_parse_vol(inst, &b);
			if (ret)
				return ret;
		} else if (p[i + 3] == 0xb6) {
			ret = mp4_parse_vop(inst, &b);
			inst->hdr_bits = b.pos;
			return ret;
		}
	}

	/* Sequence, VOL, GOV or user data alone: nothing to decode. */
	return -ENODATA;
}

/*
 * The hardware takes every plane address twice: the upper bits in 512-byte
 * units and the chroma start in 256-byte units.
 */
static void mp4_write_plane(struct vdec_mpeg4_inst *inst, unsigned int reg_y,
			    unsigned int reg_c, dma_addr_t y, dma_addr_t c)
{
	mp4_w(inst, inst->reg_base.mc, reg_y, (u32)(y >> 9));
	mp4_w(inst, inst->reg_base.mc, reg_c, (u32)(c >> 8));
}

static void mp4_write_mv_window(struct vdec_mpeg4_inst *inst)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	void __iomem *av = inst->reg_base.av;
	dma_addr_t mv = inst->mv_buf.dma_addr;
	u32 ratio = 0;

	if (hdr->time_delta)
		ratio = ((((hdr->time_delta - hdr->time_delta_b) * 0x4000) /
			  hdr->time_delta) & 0xffff) |
			(((hdr->time_delta_b << 14) / hdr->time_delta) << 16);

	mp4_w(inst, av, 0x2e0, (u32)(hdr->time_delta & 0xffff) |
			 ((u32)hdr->time_delta_b << 16));
	/*
	 * The four fields behind 0x2e4..0x2ec and 0x2f4 are zero in both vendor
	 * captures, which collapses their expressions to these constants.
	 */
	mp4_w(inst, av, 0x2e4, 0x00000000);
	mp4_w(inst, av, 0x2e8, 0x00010001);
	mp4_w(inst, av, 0x2ec, 0xffffffff);
	mp4_w(inst, av, 0x2f0, ratio);
	mp4_w(inst, av, 0x2f4, 0x00000000);
	/* MPEG-4 only: neither appears anywhere in an H.263 trace. */
	if (!inst->h263) {
		mp4_w(inst, av, 0x2f8, 0x40000000);
		mp4_w(inst, av, 0x2fc, 0x40000000);
	}
	mp4_w(inst, av, 0x2d8, 0x00000000);
	mp4_w(inst, av, 0x2dc, 0x00000000);
	mp4_w(inst, av, 0x20c, (u32)(mv >> 4));
	mp4_rmw(inst, av, 0x218,
		(hdr->pic_type == MP4_PIC_B && hdr->prev_pic_type == MP4_PIC_I) ?
			1 : 0, 0xfffffffe);
	mp4_rmw(inst, av, 0x220, 0x2000, 0xffffffff);
	mp4_w(inst, av, 0x30c, (u32)(mv >> 4));
	mp4_w(inst, av, 0x310, (u32)((mv + inst->mb_cnt * 0x10) >> 4) - 1);
	mp4_w(inst, av, 0x314, (u32)((mv + inst->mb_cnt * 0x10) >> 4) - 1);
	mp4_rmw(inst, av, 0x220, 0x2, 0xffffffff);
}

static const unsigned int mp4_frm_reg_y[MP4_MAX_FB] = { 0x000, 0x008, 0x09c };
static const unsigned int mp4_frm_reg_c[MP4_MAX_FB] = { 0x004, 0x00c, 0x0a0 };

static void mp4_write_mc_window(struct vdec_mpeg4_inst *inst,
				struct vdec_fb *fb)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	void __iomem *mc = inst->reg_base.mc;
	unsigned int frm_bytes = inst->coded_w * inst->frm_h;
	unsigned int i;

	mp4_w(inst, mc, 0x1fc, 0x00000001);
	mp4_w(inst, mc, 0x200, 0x00000000);
	mp4_w(inst, mc, 0x204, hdr->rounding);
	mp4_w(inst, mc, 0x208, hdr->width & 0x1fff);
	mp4_w(inst, mc, 0x20c, hdr->height & 0x1fff);
	mp4_w(inst, mc, 0x21c, 0x00000000);

	/* The three internal frame stores are contiguous, chroma at +W*H. */
	for (i = 0; i < MP4_MAX_FB; i++) {
		dma_addr_t base = inst->frm_buf[i].dma_addr;

		mp4_write_plane(inst, mp4_frm_reg_y[i], mp4_frm_reg_c[i], base,
				base + frm_bytes);
	}

	mp4_w(inst, mc, 0x024, hdr->pic_type == MP4_PIC_B ? 4 : inst->ref_slot);
	mp4_w(inst, mc, 0x018, inst->ref_slot ^ 1);
	mp4_rmw(inst, mc, 0x920, 0x01000000, 0xfeffffff);
	mp4_w(inst, mc, 0x980, inst->mb_w);

	mp4_w(inst, inst->reg_base.pp, MP4_PP_CON, 0x10000000);

	mp4_w(inst, mc, 0x220, 0x00000001);
	mp4_write_plane(inst, 0x224, 0x228, fb->base_y.dma_addr,
			fb->base_c.dma_addr);
	mp4_w(inst, mc, 0x22c, inst->mb_w);
	mp4_w(inst, mc, 0x700, 0x00000000);
	mp4_w(inst, mc, 0x238, 0x00000003);
	mp4_w(inst, mc, 0x250, 0x00000000);
	mp4_w(inst, mc, 0x658, 0x0310000a);
	mp4_w(inst, mc, 0x260, inst->mb_w - 1);
	mp4_w(inst, mc, 0x264, inst->mb_h - 1);
}

/* The bitstream reader. The window is shared with every other codec. */
#define MP4_VLD_FETCH		0x08c
#define MP4_VLD_FETCH_INIT	0x00100000
#define MP4_VLD_FETCH_SHIFT	0x00800000
#define MP4_VLD_FETCH_STAT	0x0e8
#define MP4_VLD_PEEK		0x0f0
#define MP4_VLD_PROC_STAT	0x0f4
#define MP4_FETCH_WAIT_US	1000

/* Quiet and bounded in microseconds, never in iterations. */
static bool mp4_wait_bit0(void __iomem *base, unsigned int reg,
			  unsigned int usec)
{
	unsigned int i;

	for (i = 0; i < usec; i++) {
		if (readl(base + reg) & 1)
			return true;
		udelay(1);
	}

	return false;
}

/*
 * eBufInitBS as the vendor issues it for MPEG-4. The H.264 idioms the other
 * codecs use here (bitstream gate, BS_CON, retry) corrupt the macroblock parse.
 */
static int mp4_init_bs(struct vdec_mpeg4_inst *inst, u32 base, u32 len)
{
	void __iomem *vld = inst->reg_base.vld;

	readl(vld + MP4_VLD_PROC_STAT);
	mp4_w(inst, vld, 0x0b4, base >> 6);
	mp4_w(inst, vld, 0x0b8, ((base + len) >> 6) + 9);
	mp4_w(inst, vld, 0x0b0, base);
	mp4_w(inst, vld, 0x110, base + len + 0x240);
	mp4_w(inst, vld, MP4_VLD_SRST, 0x00000100);
	mp4_w(inst, vld, MP4_VLD_SRST, 0x00000000);
	mp4_rmw(inst, vld, 0x1d0, 0x00000100, 0xfffffeff);
	mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_INIT);
	if (!mp4_wait_bit0(vld, MP4_VLD_FETCH_STAT, MP4_FETCH_WAIT_US)) {
		mtk_vdec_err(inst->ctx,
			     "MPEG-4 fetch never completed: stat=0x%08x proc=0x%08x",
			     readl(vld + MP4_VLD_FETCH_STAT),
			     readl(vld + MP4_VLD_PROC_STAT));
		return -EIO;
	}
	mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_SHIFT);
	readl(vld + MP4_VLD_PEEK);

	return 0;
}

/*
 * Consume the header bits through the GetBits port: a read of VLD+4*n takes
 * n bits. Each read waits for the bits processor and follows a peek.
 */
static int mp4_skip_bits(struct vdec_mpeg4_inst *inst, unsigned int bits)
{
	void __iomem *vld = inst->reg_base.vld;

	while (bits) {
		unsigned int n = min(bits, 24U);

		if (!mp4_wait_bit0(vld, MP4_VLD_PROC_STAT, 200)) {
			mtk_vdec_err(inst->ctx, "MPEG-4 reader busy, %u bits left", bits);
			return -EIO;
		}
		readl(vld + MP4_VLD_PEEK);
		readl(vld + (n << 2));
		bits -= n;
	}

	return 0;
}

static int mp4_write_vld_window(struct vdec_mpeg4_inst *inst,
				 struct mtk_vcodec_mem *bs)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	void __iomem *vld = inst->reg_base.vld;
	unsigned int sram_sz = ((inst->mb_cnt + 0x7f) >> 1) & 0x7fffffc0;
	dma_addr_t work = inst->work_buf.dma_addr;
	u32 base = (u32)inst->bs_buf.dma_addr;
	u32 len = bs->size;
	u32 val;
	int ret;

	/* Constant over every picture of the capture, I, P and B alike. */
	mp4_w(inst, vld, 0x1e8, 0x00000100);
	mp4_w(inst, vld, 0x1c8, 0x00010001);

	/* Packed picture type, fcode pair and mode flags; only fcode varies. */
	val = (hdr->pic_type << 21) | (hdr->fcode << 12) | (hdr->fcode_b << 4);
	if (inst->h263)
		val |= 0x1000;
	mp4_w(inst, vld, 0x088, val);

	val = inst->h263 ? (0x04000000 | 0x00080000) : 0;
	mp4_w(inst, vld, 0x1c4, val + hdr->time_res);
	mp4_w(inst, vld, 0x1d8, hdr->src_fmt);
	mp4_w(inst, vld, 0x1d4, hdr->quant | (hdr->intra_dc_vlc_thr << 8));
	mp4_w(inst, vld, 0x090, 0x000001ff);
	mp4_w(inst, vld, 0x094, 0x000001ff);
	mp4_w(inst, vld, 0x868, ((inst->mb_h - 1) << 16) | (inst->mb_w - 1));
	mp4_w(inst, vld, 0x870, ((hdr->height + 15) << 16) | (hdr->width + 15));
	mp4_w(inst, vld, 0x828, (u32)inst->dcac_buf.dma_addr);
	mp4_w(inst, vld, 0x2d4, (u32)work);
	mp4_w(inst, vld, 0x2d8, (u32)(work + sram_sz));
	mp4_w(inst, vld, 0x2dc, 0x06000000 | (sram_sz >> 4));
	mp4_w(inst, vld, 0x1fc, inst->h263 ? 0x21 : 0x31);
	mp4_rmw(inst, vld, 0x2f8, inst->h263 ? 0x840 : 0, 0xfffff7bf);
	if (inst->h263)
		mp4_rmw(inst, vld, 0x2f4, 0, 0xffefffff);
	mp4_rmw(inst, vld, 0x304, 0x03800000, 0xfc7fffff);
	mp4_w(inst, vld, 0x308, inst->mb_cnt << 16);
	mp4_w(inst, vld, 0x30c, inst->mb_cnt | (inst->mb_cnt << 16));
	mp4_w(inst, vld, 0x2e8, 0x00000000);
	mp4_w(inst, vld, 0x1d0, 0x00000100);

	/*
	 * Whole 64-byte units of header move the window base; the remainder
	 * is consumed through the reader, as the vendor does.
	 */
	base += (inst->hdr_bits >> 9) * 64;
	len -= (inst->hdr_bits >> 9) * 64;
	ret = mp4_init_bs(inst, base, len);
	if (!ret)
		ret = mp4_skip_bits(inst, inst->hdr_bits & 0x1ff);
	if (ret)
		return ret;

	mp4_w(inst, vld, 0x1cc, 0x00000001);
	mp4_w(inst, vld, 0x1cc, 0x00000000);
	mp4_w(inst, vld, 0x1d0, 0x00000001);
	mp4_w(inst, vld, 0x1d0, 0x00000000);
	mp4_w(inst, vld, 0x08c, 0x08000000);
	mp4_w(inst, vld, 0x1d0, 0x00000000);
	mp4_w(inst, vld, 0x844, 0xffffffff);
	mp4_w(inst, vld, 0x084, 0xfffff600);
	mp4_w(inst, vld, 0x0dc, 0x00010000);

	if (hdr->pic_type == MP4_PIC_I) {
		mp4_rmw(inst, vld, 0x2ec, 0, 0xfffffffc);
		mp4_rmw(inst, vld, 0x2f0, 0x000103ff, 0xfc00fc00);
	} else {
		mp4_rmw(inst, vld, 0x2ec, 0x45, 0xffffffb0);
	}

	if (inst->h263) {
		mp4_rmw(inst, vld, 0x2e8, 0x00080000, 0xfff7ffff);
		mp4_rmw(inst, vld, 0x2f0, 0x10000000, 0xefffffff);
	} else {
		mp4_rmw(inst, vld, 0x2e8, 0x00020000, 0xfffdffff);
		mp4_rmw(inst, vld, 0x2f0, 0x08000000, 0xf7ffffff);
	}
	mp4_rmw(inst, vld, 0x304, 0x00008000, 0xffff7fff);

	mp4_w(inst, vld, 0x1e4, 0x00000001);
	mp4_w(inst, vld, 0x1e4, 0x00000000);

	return 0;
}

/* set_hw_init_reg. Re-emitted every frame; it is not a session-init burst. */
static void mp4_write_init_regs(struct vdec_mpeg4_inst *inst)
{
	void __iomem *misc = inst->reg_base.misc;

	mp4_w(inst, misc, MP4_MISC_SPEC_CON, MP4_MISC_SPEC_CON_VAL);
	mp4_w(inst, misc, MP4_MISC_FUNC_CON, MP4_MISC_FUNC_CON_VAL);
	mp4_w(inst, misc, MP4_MISC_IRQ_CON, MP4_MISC_IRQ_CON_VAL);
	mp4_w(inst, misc, MP4_MISC_SRST, 0x00000000);
	mp4_w(inst, misc, MP4_MISC_SYS_SEL, 0x00000001);
	mp4_w(inst, inst->reg_base.vld, MP4_VLD_SRST, 0x00000000);
	mp4_sys_w(inst, MP4_SYS_CKEN, 0x00000001);
	mp4_w(inst, misc, MP4_MISC_DCM_CON, 0x00000001);
	/* Another codec's session can leave the hardware break asserted. */
	mp4_w(inst, misc, MP4_MISC_BREAK, 0x00000000);
}

/*
 * P pictures walk the MC SRAM one dword at a time: the address goes to
 * 0x93c and the data is read back from 0x940.
 */
static void mp4_mc_sram_walk(struct vdec_mpeg4_inst *inst)
{
	void __iomem *mc = inst->reg_base.mc;
	unsigned int sram_sz = ((inst->mb_cnt + 0x7f) >> 1) & 0x7fffffc0;
	u32 *dst = inst->work_buf.va;
	unsigned int i;

	if (!dst)
		return;

	for (i = 0; i < sram_sz / 4; i++) {
		mp4_w(inst, mc, MP4_MC_SRAM_ADDR, MP4_MC_SRAM_BASE + i);
		dst[i] = readl(mc + MP4_MC_SRAM_DATA);
	}
}

static int vdec_mpeg4_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_mpeg4_inst *inst;
	int ret;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	ctx->ap_driven = true;
	inst->h263 = ctx->q_data[MTK_Q_DATA_SRC].fmt &&
		     ctx->q_data[MTK_Q_DATA_SRC].fmt->fourcc == V4L2_PIX_FMT_H263;

	ret = vdec_mpeg4_get_hw_reg_base(inst);
	if (ret) {
		kfree(inst);
		return ret;
	}

	ctx->drv_handle = inst;

	return 0;
}

#define MP4_BS_SLACK	0x300

/*
 * Copy the bitstream where the hardware expects it. The slack past the end is
 * the vendor's: it sizes the buffer len + 0x300 and grows only when the room
 * runs out, so the shifter can read beyond the last byte without leaving the
 * allocation.
 */
static int mp4_stage_bitstream(struct vdec_mpeg4_inst *inst,
			       struct mtk_vcodec_mem *bs)
{
	size_t want = bs->size + MP4_BS_SLACK;
	int ret;

	if (inst->bs_buf.va && inst->bs_buf.size < want) {
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
		inst->bs_buf.va = NULL;
	}
	if (!inst->bs_buf.va) {
		inst->bs_buf.size = want;
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->bs_buf);
		if (ret)
			return ret;
	}

	memcpy(inst->bs_buf.va, bs->va, bs->size);
	memset(inst->bs_buf.va + bs->size, 0, MP4_BS_SLACK);
	return 0;
}

/*
 * Done is bit 16 of the interrupt status, which the shared handler takes and
 * acknowledges; bit 12 is set from the trigger on and means nothing.
 */
static bool mp4_wait_done(struct vdec_mpeg4_inst *inst)
{
	unsigned int i;

	for (i = 0; i < 100; i++) {
		if (READ_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE]) ||
		    readl(inst->reg_base.misc + MP4_MISC_IRQ_CFG) &
		    MP4_MISC_IRQ_DEC_OK)
			return true;
		usleep_range(1000, 1100);
	}

	return false;
}

/*
 * The vendor's hardware break after every picture. The break must also be
 * released, or the next picture's fetch never arms.
 */
static void mp4_break_hw(struct vdec_mpeg4_inst *inst)
{
	unsigned int i;

	mp4_w(inst, inst->reg_base.misc, MP4_MISC_BREAK, 0x00000001);
	for (i = 0; i < 20; i++) {
		if ((readl(inst->reg_base.misc + MP4_MISC_BREAK_STAT) &
		     MP4_MISC_BREAK_DONE) == MP4_MISC_BREAK_DONE)
			break;
		udelay(1000);
	}
	if (i == 20)
		mtk_vdec_err(inst->ctx, "MPEG-4 HW break did not complete");
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_BREAK, 0x00000000);
}

/* Handing one buffer back twice corrupts the layer's buffer list. */
static void mp4_push_free(struct vdec_mpeg4_inst *inst, struct vdec_fb *fb)
{
	unsigned int next = (inst->free_tail + 1) % ARRAY_SIZE(inst->free_q);
	unsigned int i;

	if (!fb || next == inst->free_head)
		return;
	for (i = inst->free_head; i != inst->free_tail;
	     i = (i + 1) % ARRAY_SIZE(inst->free_q))
		if (inst->free_q[i] == fb)
			return;

	fb->status |= FB_ST_FREE;
	inst->free_q[inst->free_tail] = fb;
	inst->free_tail = next;
}

static int vdec_mpeg4_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			     struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_mpeg4_inst *inst = h_vdec;
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	int ret;

	*res_chg = false;

	/* bs NULL means flush; nothing is queued behind this decoder. */
	if (!bs)
		return 0;

	ret = mp4_parse_header(inst, bs);
	if (ret == -ENODATA) {
		mp4_push_free(inst, fb);
		return 0;
	}
	if (ret) {
		mp4_push_free(inst, fb);
		mtk_vdec_err(inst->ctx, "MPEG-4 header parse failed (%d)", ret);
		return ret;
	}

	if (hdr->width != inst->pic_info.pic_w ||
	    hdr->height != inst->pic_info.pic_h || !inst->bufs_valid) {
		ret = vdec_mpeg4_alloc_bufs(inst, hdr->width, hdr->height);
		if (ret)
			return ret;
		*res_chg = true;
		if (!fb)
			return 0;
	}

	if (!fb || !hdr->coded) {
		mp4_push_free(inst, fb);
		return 0;
	}

	/* After the allocation, which frees bs_buf. */
	ret = mp4_stage_bitstream(inst, bs);
	if (ret)
		return ret;

	/* The reference slot rotates once per decoded picture. */
	inst->ref_slot ^= 1;

	inst->ctx->irq_status = 0;
	WRITE_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE], 0);
	mp4_w(inst, inst->reg_base.vld, MP4_VLD_SRST, 0x00000101);
	mp4_write_init_regs(inst);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_SRST_SEL, 0x00000001);
	mp4_write_mv_window(inst);
	mp4_write_mc_window(inst, fb);

	/* The last write of the VLD program is the decode trigger. */
	ret = mp4_write_vld_window(inst, bs);
	if (ret) {
		mp4_break_hw(inst);
		mp4_push_free(inst, fb);
		return ret;
	}

	/* A picture that never completes is still handed out, as concealment. */
	if (!mp4_wait_done(inst)) {
		mtk_vdec_err(inst->ctx, "MPEG-4 decode timeout");
		ret = -ETIMEDOUT;
	}

	/* Post-decode: re-arm the block, then read back the P-picture MV state. */
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_SPEC_CON, MP4_MISC_SPEC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_FUNC_CON, MP4_MISC_FUNC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_IRQ_CON, MP4_MISC_IRQ_CON_VAL);
	mp4_sys_w(inst, MP4_SYS_CG, 0x00000001);

	if (!ret && hdr->pic_type == MP4_PIC_P)
		mp4_mc_sram_walk(inst);

	mp4_break_hw(inst);
	fb->status |= FB_ST_DISPLAY;
	inst->disp_fb = fb;
	mp4_push_free(inst, fb);

	return 0;
}

static int vdec_mpeg4_get_param(void *h_vdec, enum vdec_get_param_type type,
				void *out)
{
	struct vdec_mpeg4_inst *inst = h_vdec;

	switch (type) {
	/*
	 * No VPU keeps the ring here, so the decoder hands back the frame it
	 * just finished. A NULL with a zero return means "none ready"; an
	 * error return stalls the queue instead.
	 */
	case GET_PARAM_DISP_FRAME_BUFFER:
		*(struct vdec_fb **)out = inst->disp_fb;
		inst->disp_fb = NULL;
		break;

	/* References live in this decoder's own buffers, never the client's. */
	case GET_PARAM_FREE_FRAME_BUFFER:
		*(struct vdec_fb **)out = NULL;
		if (inst->free_head != inst->free_tail) {
			*(struct vdec_fb **)out = inst->free_q[inst->free_head];
			inst->free_head = (inst->free_head + 1) %
					  ARRAY_SIZE(inst->free_q);
		}
		break;

	case GET_PARAM_PIC_INFO:
		*(struct vdec_pic_info *)out = inst->pic_info;
		break;
	case GET_PARAM_CROP_INFO: {
		struct v4l2_rect *cr = out;

		cr->left = 0;
		cr->top = 0;
		cr->width = inst->pic_info.pic_w;
		cr->height = inst->pic_info.pic_h;
		break;
	}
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
	struct vdec_mpeg4_inst *inst = h_vdec;

	if (!inst)
		return;

	vdec_mpeg4_free_bufs(inst);
	kfree(inst);
}

const struct vdec_common_if vdec_mpeg4_if = {
	.init		= vdec_mpeg4_init,
	.decode		= vdec_mpeg4_decode,
	.get_param	= vdec_mpeg4_get_param,
	.deinit		= vdec_mpeg4_deinit,
};
