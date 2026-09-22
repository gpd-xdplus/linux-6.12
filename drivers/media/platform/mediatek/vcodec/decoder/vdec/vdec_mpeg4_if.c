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
 *
 * The per-frame program is a flat ordered list of register writes with no
 * branches and no read-back, plus a read-modify-write on a handful of
 * handshake registers and, on P pictures, a walk of the MC SRAM. It is
 * reproduced here in the vendor's order; the split around the interrupt is
 * load-bearing and is preserved.
 */

#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/iommu.h>
#include <linux/regmap.h>
#include <linux/module.h>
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
	void __iomem *ad;	/* AVCVLD: the barrel shifter's own gate */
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
	 * The hardware reads the bitstream from this decoder's own allocation,
	 * never the client's: the vendor copies in and keeps 0x300 of slack
	 * past the end, which the barrel shifter reads into.
	 */
	struct mtk_vcodec_mem bs_buf;
	/* Where this picture sits in bs_buf; non-zero only under mp4_bsring. */
	unsigned int bs_off;
	u32 snap_vld[34];
	u32 snap_mc[26];
	unsigned int ref_slot;
	unsigned int frm_cnt;
	/* Bits the header parse consumed, counted from byte 0 of bs_buf. */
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
	inst->reg_base.ad = mtk_vcodec_get_reg_addr(reg_base, VDEC_AD);
	/* XDPLUS-DEBUG: names for the pointers the write trace prints. */
	pr_info("XDMP4 BASE MISC=%px VLD=%px VLDTOP=%px MC=%px MV=%px PP=%px\n",
		inst->reg_base.misc, inst->reg_base.vld, inst->reg_base.top,
		inst->reg_base.mc, inst->reg_base.av, inst->reg_base.pp);

	if (!inst->reg_base.misc || !inst->reg_base.vld || !inst->reg_base.top ||
	    !inst->reg_base.mc || !inst->reg_base.av || !inst->reg_base.pp) {
		mtk_v4l2_vdec_err(inst->ctx, "vdec: missing register window for MPEG-4");
		return -ENODEV;
	}

	return 0;
}

/* XDPLUS-DEBUG: log every register access with the physical base, not the
 * ioremap'd pointer, so the XDMP4 lines are byte-comparable to the vendor's
 * `MW base +off val` events. The six windows the driver uses map to fixed
 * physical addresses via the eHalCmdProc table at ghidra_util/eHalCmdProc.c.
 */
static u32 mp4_phys(struct vdec_mpeg4_inst *inst, void __iomem *base)
{
	if (base == inst->reg_base.misc) return 0x16020000;
	if (base == inst->reg_base.vld)  return 0x16021000;
	if (base == inst->reg_base.top)  return 0x16021800;
	if (base == inst->reg_base.mc)   return 0x16022000;
	if (base == inst->reg_base.av)   return 0x16024000;
	if (base == inst->reg_base.pp)   return 0x16025000;
	if (base == inst->reg_base.ad)   return 0x16023000;
	return 0;
}

/*
 * XDPLUS-DEBUG: only offsets the program itself writes. ⚠ Reading a reserved
 * offset in these windows hangs the block and resets the device.
 */
static const u16 mp4_snap_vld[] = {
	0x084, 0x088, 0x08c, 0x090, 0x094, 0x0b0, 0x0b4, 0x0b8, 0x0dc, 0x108,
	0x110, 0x1c4, 0x1c8, 0x1cc, 0x1d0, 0x1d4, 0x1d8, 0x1e4, 0x1e8, 0x1fc,
	0x2d4, 0x2d8, 0x2dc, 0x2e8, 0x2ec, 0x2f0, 0x2f8, 0x304, 0x308, 0x30c,
	0x828, 0x844, 0x868, 0x870,
};

/* XDPLUS-DEBUG: the syscon writes are invisible to the accessor log. */
static void mp4_sys_w(struct vdec_mpeg4_inst *inst, unsigned int reg, u32 val)
{
	mtk_vcodec_write_vdecsys(inst->ctx, reg, val);
	pr_info("XDMP4 W   0x00000000 +0x%05x 0x%08x\n", reg, val);
}

static const u16 mp4_snap_mc[] = {
	0x000, 0x004, 0x008, 0x00c, 0x018, 0x024, 0x09c, 0x0a0, 0x1fc, 0x200,
	0x204, 0x208, 0x20c, 0x21c, 0x220, 0x224, 0x228, 0x22c, 0x238, 0x250,
	0x260, 0x264, 0x658, 0x700, 0x920, 0x980,
};

static void mp4_w(struct vdec_mpeg4_inst *inst, void __iomem *base,
		 unsigned int reg, u32 val)
{
	writel(val, base + reg);
	pr_info("XDMP4 W   0x%08x +0x%05x 0x%08x\n",
		mp4_phys(inst, base), reg, val);
}

/* The vendor's op 6: reg = val | (pad & old). The read half is real. */
static void mp4_rmw(struct vdec_mpeg4_inst *inst, void __iomem *base,
		    unsigned int reg, u32 val, u32 pad)
{
	u32 v = val | (pad & readl(base + reg));

	writel(v, base + reg);
	pr_info("XDMP4 W   0x%08x +0x%05x 0x%08x\n",
		mp4_phys(inst, base), reg, v);
}

/*
 * Read accessor. Wraps readl() on the six known-live windows so the trace
 * diff against the vendor capture sees reads too. ⚠ Reading a reserved offset
 * in VLD/MC hangs the block; only known-safe offsets are wrapped at call
 * sites — the cmp tool never sees one.
 */
static u32 mp4_r(struct vdec_mpeg4_inst *inst, void __iomem *base,
		 unsigned int reg)
{
	u32 v = readl(base + reg);

	pr_info("XDMP4 R   0x%08x +0x%05x 0x%08x\n",
		mp4_phys(inst, base), reg, v);
	return v;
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

	/* XDPLUS-DEBUG: where did the allocator put them, and through what. */
	{
		struct device *d = &inst->ctx->dev->plat_dev->dev;
		int k;

		mtk_v4l2_vdec_err(inst->ctx,
				  "bufs: dma_mask=0x%llx iommu=%s coherent=%d",
				  d->dma_mask ? *d->dma_mask : 0,
				  iommu_get_domain_for_dev(d) ? "yes" : "no",
				  dev_is_dma_coherent(d));
		mtk_v4l2_vdec_err(inst->ctx, "  dcac dma=0x%llx sz=0x%zx",
				  (u64)inst->dcac_buf.dma_addr,
				  (size_t)inst->dcac_buf.size);
		mtk_v4l2_vdec_err(inst->ctx, "  work dma=0x%llx sz=0x%zx",
				  (u64)inst->work_buf.dma_addr,
				  (size_t)inst->work_buf.size);
		mtk_v4l2_vdec_err(inst->ctx, "  mv   dma=0x%llx sz=0x%zx",
				  (u64)inst->mv_buf.dma_addr,
				  (size_t)inst->mv_buf.size);
		for (k = 0; k < MP4_MAX_FB; k++)
			mtk_v4l2_vdec_err(inst->ctx, "  frm%d dma=0x%llx sz=0x%zx",
					  k, (u64)inst->frm_buf[k].dma_addr,
					  (size_t)inst->frm_buf[k].size);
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

	return -EINVAL;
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

/*
 * The bitstream fetch, modelled on H264_HAL_InitH264BarrelShifter: this VLD
 * window is shared, and VDEC_INI_FETCH_RDY is the only readable gate on it.
 */
#define MP4_VLD_FETCH		0x08c
#define MP4_VLD_FETCH_INIT	0x00100000
#define MP4_VLD_FETCH_SHIFT	0x00800000
#define MP4_VLD_FETCH_STAT	0x0e8
#define MP4_VLD_PROC_STAT	0x0f4
#define MP4_VLD_BS_CON		0x0ec
#define MP4_VLD_BS_CON_VAL	0x10000000
#define MP4_AD_BS_GATE		0x28c
/* The vendor's own re-arm count for this engine, and a time-bounded wait. */
#define MP4_FETCH_TRIES		5
#define MP4_FETCH_WAIT_US	1000

/*
 * XDPLUS-DEBUG: the whole VLD window either side of the fetch, for comparing
 * a codec whose fetch arms against one whose does not.
 * Reading below +0x84 consumes bitstream through the GetBits port; start above it.
 */
/* XDPLUS-DEBUG: candidates for the fetch that never moves a bit. */
static bool mp4_no1fc;
module_param_named(mp4_no1fc, mp4_no1fc, bool, 0644);
MODULE_PARM_DESC(mp4_no1fc, "leave VLD+0x1fc at its reset value");

static bool mp4_skipfetch;
module_param_named(mp4_skipfetch, mp4_skipfetch, bool, 0644);
MODULE_PARM_DESC(mp4_skipfetch, "skip FETCH_INIT when the reader already reads ready");

static bool mp4_bitresume;
module_param_named(mp4_bitresume, mp4_bitresume, bool, 0644);
MODULE_PARM_DESC(mp4_bitresume, "resume the barrel shifter at the parser's bit position");

static bool mp4_srst5;
module_param_named(mp4_srst5, mp4_srst5, bool, 0644);
MODULE_PARM_DESC(mp4_srst5, "hold the VLD reset for five writes, as VP9's reset does");

static bool mp4_irqack;
module_param_named(mp4_irqack, mp4_irqack, bool, 0644);
MODULE_PARM_DESC(mp4_irqack, "acknowledge MISC+0x0a4 after the decode, as the vendor kernel does");

static bool mp4_vlddump;
module_param_named(mp4_vlddump, mp4_vlddump, bool, 0644);
MODULE_PARM_DESC(mp4_vlddump, "dump the shared VLD window either side of the fetch");

/* XDPLUS-DEBUG: session-2 candidates, each independent and off by default. */
static bool mp4_t4;
module_param_named(mp4_t4, mp4_t4, bool, 0644);
MODULE_PARM_DESC(mp4_t4, "init the barrel shifter exactly as the vendor's MPEG-4 eBufInitBS does");

static bool mp4_peek;
module_param_named(mp4_peek, mp4_peek, bool, 0644);
MODULE_PARM_DESC(mp4_peek, "read VLD+0x0f0 once after FETCH_SHIFT, as the vendor does");

static bool mp4_bsring;
module_param_named(mp4_bsring, mp4_bsring, bool, 0644);
MODULE_PARM_DESC(mp4_bsring, "never fetch from the same bitstream base twice running");

static bool mp4_done16;
module_param_named(mp4_done16, mp4_done16, bool, 0644);
MODULE_PARM_DESC(mp4_done16, "also accept MISC+0x0a4 bit 16, or the shared ISR having taken it, as done");

static bool mp4_brk;
module_param_named(mp4_brk, mp4_brk, bool, 0644);
MODULE_PARM_DESC(mp4_brk, "issue the MISC+0x100 hardware break after every picture, not only when active");

static bool mp4_brkclr;
module_param_named(mp4_brkclr, mp4_brkclr, bool, 0644);
MODULE_PARM_DESC(mp4_brkclr, "write MISC+0x100 = 0 once the break has completed");

static bool mp4_brkopen;
module_param_named(mp4_brkopen, mp4_brkopen, bool, 0644);
MODULE_PARM_DESC(mp4_brkopen, "issue the hardware break before a session's first picture");

static void vld_dump(void __iomem *vld, const char *tag)
{
	unsigned int r;

	if (!mp4_vlddump)
		return;

	for (r = 0x84; r < 0x400; r += 32) {
		pr_info("XDVLD %s +%03x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			tag, r,
			readl(vld + r), readl(vld + r + 4),
			readl(vld + r + 8), readl(vld + r + 12),
			readl(vld + r + 16), readl(vld + r + 20),
			readl(vld + r + 24), readl(vld + r + 28));
	}
}

/*
 * Quiet and bounded in microseconds. The logging accessor would put one line
 * in the kernel log per poll, which floods the ring and hides the result.
 */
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
 * eBufInitBS as the vendor issues it for MPEG-4: no bitstream gate, no BS_CON,
 * one base write, no retry, then a non-destructive peek after the shift.
 */
static int mp4_init_bs_vendor(struct vdec_mpeg4_inst *inst, u32 base, u32 len)
{
	void __iomem *vld = inst->reg_base.vld;
	u32 peek;

	readl(vld + MP4_VLD_PROC_STAT);
	mp4_w(inst, vld, 0x0b4, base >> 6);
	mp4_w(inst, vld, 0x0b8, ((base + len) >> 6) + 9);
	mp4_w(inst, vld, 0x0b0, base);
	mp4_w(inst, vld, 0x110, base + len + 0x240);
	mp4_w(inst, vld, MP4_VLD_SRST, 0x00000100);
	mp4_w(inst, vld, MP4_VLD_SRST, 0x00000000);
	mp4_rmw(inst, vld, 0x1d0, 0x00000100, 0xfffffeff);
	vld_dump(vld, "MP4-pre ");
	mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_INIT);
	if (!mp4_wait_bit0(vld, MP4_VLD_FETCH_STAT, MP4_FETCH_WAIT_US)) {
		mtk_vdec_err(inst->ctx,
			     "MPEG-4 t4 fetch never completed: stat=0x%08x proc=0x%08x",
			     readl(vld + MP4_VLD_FETCH_STAT),
			     readl(vld + MP4_VLD_PROC_STAT));
		return -EIO;
	}
	pr_info("XDMP4 t4 fetch armed, stat=0x%08x proc=0x%08x\n",
		readl(vld + MP4_VLD_FETCH_STAT), readl(vld + MP4_VLD_PROC_STAT));
	mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_SHIFT);
	peek = readl(vld + 0x0f0);
	pr_info("XDMP4 t4 after shift, stat=0x%08x proc=0x%08x peek=0x%08x rptr=0x%08x\n",
		readl(vld + MP4_VLD_FETCH_STAT), readl(vld + MP4_VLD_PROC_STAT),
		peek, readl(vld + 0x0fc));
	return 0;
}

static int mp4_write_vld_window(struct vdec_mpeg4_inst *inst,
				 struct mtk_vcodec_mem *bs)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	void __iomem *vld = inst->reg_base.vld;
	unsigned int sram_sz = ((inst->mb_cnt + 0x7f) >> 1) & 0x7fffffc0;
	dma_addr_t work = inst->work_buf.dma_addr;
	u32 base = (u32)inst->bs_buf.dma_addr + inst->bs_off;
	u32 len = bs->size;
	unsigned int resume = 0;
	unsigned int try, i;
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
	if (!mp4_no1fc)
		mp4_w(inst, vld, 0x1fc, inst->h263 ? 0x21 : 0x31);
	mp4_rmw(inst, vld, 0x2f8, inst->h263 ? 0x840 : 0, 0xfffff7bf);
	if (inst->h263)
		mp4_rmw(inst, vld, 0x2f4, 0, 0xffefffff);
	mp4_rmw(inst, vld, 0x304, 0x03800000, 0xfc7fffff);
	mp4_w(inst, vld, 0x308, inst->mb_cnt << 16);
	mp4_w(inst, vld, 0x30c, inst->mb_cnt | (inst->mb_cnt << 16));
	mp4_w(inst, vld, 0x2e8, 0x00000000);
	/* The vendor's descriptor here is a plain store; ours kept the rest. */
	if (mp4_t4)
		mp4_w(inst, vld, 0x1d0, 0x00000100);
	else
		mp4_rmw(inst, vld, 0x1d0, 0x00000100, 0xffffffff);

	/*
	 * The header is parsed in software, so the window has to be
	 * fast-forwarded by hand: whole 64-byte units move the base, the
	 * remainder is drained below.
	 */
	if (mp4_bitresume) {
		unsigned int units = inst->hdr_bits >> 9;

		resume = inst->hdr_bits & 0x1ff;
		base += units * 64;
		len -= units * 64;
	}

	if (mp4_t4) {
		ret = mp4_init_bs_vendor(inst, base, len);
		if (ret)
			return ret;
		goto shifted;
	}

	/* The bitstream controller is configured before the window moves. */
	mp4_w(inst, vld, MP4_VLD_BS_CON, MP4_VLD_BS_CON_VAL);

	/*
	 * A fetch still in flight from the last picture has to drain before the
	 * window moves; bit 15 of PROC_STAT says one is. Quiet and time-bounded.
	 */
	if (readl(vld + MP4_VLD_PROC_STAT) & 0x8000)
		mp4_wait_bit0(vld, MP4_VLD_PROC_STAT, 200);

	/* Barrel-shifter window, in both unit scales; +0x240 is the margin. */
	mp4_w(inst, vld, 0x110, mp4_r(inst, vld, 0x110) | 1);
	mp4_w(inst, vld, 0x0b4, base >> 6);
	mp4_w(inst, vld, 0x0b8, ((base + len) >> 6) + 9);

	mp4_w(inst, inst->reg_base.ad, MP4_AD_BS_GATE, 0x00000001);

	if (mp4_skipfetch && (mp4_r(inst, vld, MP4_VLD_FETCH_STAT) & 1))
		goto armed;

	/*
	 * The vendor re-arms this engine up to five times before abandoning
	 * the picture, and its success test is both halves: the fetch ready
	 * bit and the bits processor back at NOP. Only the window base, the
	 * reset and the fetch are retried; the 64-byte-unit pair is not.
	 */
	for (try = 0; try < MP4_FETCH_TRIES; try++) {
		/* Written twice, as the vendor's own barrel-shifter init does. */
		mp4_w(inst, vld, 0x0b0, base);
		mp4_w(inst, vld, 0x0b0, base);
		mp4_w(inst, vld, 0x110, base + len + 0x240);
		for (i = 0; i < (mp4_srst5 ? 5 : 1); i++)
			mp4_w(inst, vld, MP4_VLD_SRST, 0x00000100);
		mp4_w(inst, vld, MP4_VLD_SRST, 0x00000000);
		mp4_w(inst, vld, 0x0cc, 0x00000000);
		mp4_w(inst, vld, 0x1d0, 0x00000100);
		vld_dump(vld, "MP4-pre ");
		mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_INIT);
		vld_dump(vld, "MP4-post");

		/*
		 * Bounded in time, not in iterations: this runs up to five
		 * times a picture, and a spin measured in iterations outlasts
		 * the hardware watchdog over a clip.
		 */
		/*
		 * The fetch ready bit is the vendor's success test and the
		 * only one that holds here. The bits processor is reported
		 * beside it but not waited on: issuing the shift inside this
		 * loop to chase NOP de-arms the engine again.
		 */
		if (mp4_wait_bit0(vld, MP4_VLD_FETCH_STAT, MP4_FETCH_WAIT_US))
			break;
	}

	if (try == MP4_FETCH_TRIES) {
		mtk_vdec_err(inst->ctx,
			     "MPEG-4 fetch never completed: stat=0x%08x proc=0x%08x",
			     readl(vld + MP4_VLD_FETCH_STAT),
			     readl(vld + MP4_VLD_PROC_STAT));
		mp4_w(inst, inst->reg_base.ad, MP4_AD_BS_GATE, 0x00000000);
		return -EIO;
	}
armed:
	pr_info("XDMP4 fetch armed after %u attempt(s), stat=0x%08x proc=0x%08x\n",
		try + 1, readl(vld + MP4_VLD_FETCH_STAT),
		readl(vld + MP4_VLD_PROC_STAT));
	mp4_w(inst, vld, MP4_VLD_FETCH, MP4_VLD_FETCH_SHIFT);
	pr_info("XDMP4 after shift, stat=0x%08x proc=0x%08x\n",
		readl(vld + MP4_VLD_FETCH_STAT),
		readl(vld + MP4_VLD_PROC_STAT));
	if (mp4_peek)
		pr_info("XDMP4 peek=0x%08x rptr=0x%08x\n", readl(vld + 0x0f0),
			readl(vld + 0x0fc));
shifted:
	/*
	 * VLD+0x04..0x80 is the destructive GetBits port: a read at +4*n
	 * consumes n bits. That side effect is the whole point here. Read it
	 * exactly this many times and never from a register dump.
	 */
	/*
	 * Each consume waits for the bits processor at NOP and is preceded by
	 * the vendor's non-destructive peek; an unguarded read hangs the SoC.
	 */
	while (resume) {
		unsigned int n = min(resume, 24U);

		if (!mp4_wait_bit0(vld, MP4_VLD_PROC_STAT, 200)) {
			mtk_vdec_err(inst->ctx, "MPEG-4 resume: not at NOP, %u bits left proc=0x%08x",
				     resume, readl(vld + MP4_VLD_PROC_STAT));
			break;
		}
		readl(vld + 0x0f0);
		readl(vld + (n << 2));
		resume -= n;
	}
	if (mp4_bitresume)
		pr_info("XDMP4 resumed to bit %u, rptr=0x%08x proc=0x%08x\n",
			inst->hdr_bits, readl(vld + 0x0fc),
			readl(vld + MP4_VLD_PROC_STAT));
	vld_dump(vld, "MP4-shft");
	if (!mp4_t4)
		mp4_w(inst, inst->reg_base.ad, MP4_AD_BS_GATE, 0x00000000);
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
		dst[i] = mp4_r(inst, mc, MP4_MC_SRAM_DATA);
	}
}

static int vdec_mpeg4_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_mpeg4_inst *inst;
	int ret;

	/*
	 * XDPLUS-DEBUG: low addresses were suspected and are ruled out -- the
	 * block refuses identically with every buffer under 256 MB. ⚠ This
	 * mask is on the shared platform device, so it would constrain HEVC
	 * too; it stays only while this path is under investigation.
	 */
	dma_set_mask_and_coherent(&ctx->dev->plat_dev->dev, DMA_BIT_MASK(28));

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
 * The fetch engine may prefetch a fixed burst before it asserts
 * VDEC_INI_FETCH_RDY, so a window only as long as the picture never lets it
 * finish. HEVC's, which does arm, is a megabyte.
 */
#define MP4_BS_MIN_SIZE	(1024 * 1024)

/*
 * The vendor feeds each picture from the next buffer of a ring, so no two
 * consecutive fetches share a base. Module-wide, so it spans sessions too.
 */
#define MP4_BS_RING	8
#define MP4_BS_STEP	0x1000
static unsigned int mp4_bs_seq;

static bool mp4_bigbs;
module_param_named(mp4_bigbs, mp4_bigbs, bool, 0644);
MODULE_PARM_DESC(mp4_bigbs, "size the bitstream buffer like HEVC's, at least 1 MiB");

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

	if (mp4_bigbs)
		want = max_t(size_t, want, MP4_BS_MIN_SIZE);
	if (mp4_bsring)
		want += MP4_BS_RING * MP4_BS_STEP;
	inst->bs_off = mp4_bsring ?
		(mp4_bs_seq++ % MP4_BS_RING) * MP4_BS_STEP : 0;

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

	memcpy(inst->bs_buf.va + inst->bs_off, bs->va, bs->size);
	memset(inst->bs_buf.va + inst->bs_off + bs->size, 0, MP4_BS_SLACK);
	return 0;
}

/* Trigger-time and done-time state, for bring-up only. */
static void mp4_log_state(struct vdec_mpeg4_inst *inst, const char *when)
{
	unsigned int cg = 0;

	regmap_read(inst->ctx->dev->vdecsys_regmap, MP4_SYS_CG, &cg);
	/* isr: the last status the shared handler saw, 0 if it never ran. */
	mtk_v4l2_vdec_err(inst->ctx,
			  "mp4 %s frm=%u cg=0x%08x irq=0x%08x brk=0x%08x isr=0x%08x cond=%d",
			  when, inst->frm_cnt, cg,
			  mp4_r(inst, inst->reg_base.misc, MP4_MISC_IRQ_CFG),
			  mp4_r(inst, inst->reg_base.misc, MP4_MISC_BREAK_STAT),
			  inst->ctx->irq_status, inst->ctx->int_cond[MTK_VDEC_CORE]);
}

/*
 * Completion, read rather than waited for: this block raises bit 12 of the
 * interrupt status and the shared handler tests bit 16, so no interrupt ever
 * arrives. 60 ms is well past a 1080p picture's decode time.
 */
static bool mp4_wait_done(struct vdec_mpeg4_inst *inst)
{
	/* Bit 16 is the vendor ISR's test, and the shared handler acks it. */
	u32 mask = MP4_MISC_IRQ_DONE | (mp4_done16 ? MP4_MISC_IRQ_DEC_OK : 0);
	unsigned int i;

	for (i = 0; i < 60; i++) {
		if (mp4_done16 && READ_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE]))
			return true;
		if (readl(inst->reg_base.misc + MP4_MISC_IRQ_CFG) & mask) {
			/*
			 * Nothing clears this latch otherwise, so the next
			 * picture's wait returns on this one's result.
			 */
			if (mp4_irqack) {
				void __iomem *m = inst->reg_base.misc;
				u32 v = readl(m + MP4_MISC_IRQ_CFG);

				writel(v | 0x11, m + MP4_MISC_IRQ_CFG);
				writel((v | 0x11) & ~0x10U, m + MP4_MISC_IRQ_CFG);
			}
			return true;
		}
		udelay(1000);
	}

	return false;
}

/*
 * The vendor's hardware break, issued only when the block is still marked
 * running after the wait. The 20 ms cap on the status poll is the vendor's.
 */
static void mp4_break_hw(struct vdec_mpeg4_inst *inst, bool force)
{
	unsigned int cg = 0, i;
	u32 st = 0;

	regmap_read(inst->ctx->dev->vdecsys_regmap, MP4_SYS_CG, &cg);
	if (!force && !(cg & MP4_SYS_CG_ACTIVE))
		return;

	mp4_w(inst, inst->reg_base.misc, MP4_MISC_BREAK, 0x00000001);
	for (i = 0; i < 20; i++) {
		st = readl(inst->reg_base.misc + MP4_MISC_BREAK_STAT);
		if ((st & MP4_MISC_BREAK_DONE) == MP4_MISC_BREAK_DONE)
			break;
		udelay(1000);
	}
	pr_info("XDMP4 break frm=%u cg=0x%08x force=%d stat=0x%08x after %u ms\n",
		inst->frm_cnt, cg, force, st, i);
	if (i == 20)
		mtk_vdec_err(inst->ctx, "MPEG-4 HW break did not complete");
	if (mp4_brkclr)
		mp4_w(inst, inst->reg_base.misc, MP4_MISC_BREAK, 0x00000000);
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

	mtk_v4l2_vdec_dbg(2, inst->ctx,
			  "bs dma=0x%llx sz=0x%zx  fb y=0x%llx c=0x%llx",
			  (u64)bs->dma_addr, (size_t)bs->size,
			  fb ? (u64)fb->base_y.dma_addr : 0,
			  fb ? (u64)fb->base_c.dma_addr : 0);

	ret = mp4_parse_header(inst, bs);
	if (ret) {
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

	if (!fb || !hdr->coded)
		return 0;

	/* After the allocation, which frees bs_buf: staging first lost it. */
	ret = mp4_stage_bitstream(inst, bs);
	if (ret)
		return ret;

	/* The reference slot rotates once per decoded picture. */
	inst->ref_slot ^= 1;

	pr_info("XDMP4 === frame %u start ===\n", inst->frm_cnt);
	/* XDPLUS-DEBUG: what the last picture or session left behind. Quiet. */
	if (inst->frm_cnt < 3) {
		unsigned int cg = 0;

		regmap_read(inst->ctx->dev->vdecsys_regmap, MP4_SYS_CG, &cg);
		pr_info("XDMP4 pre frm=%u cg=0x%08x a4=0x%08x brk=0x%08x/0x%08x fetch=0x%08x proc=0x%08x bs=0x%08x\n",
			inst->frm_cnt, cg,
			readl(inst->reg_base.misc + MP4_MISC_IRQ_CFG),
			readl(inst->reg_base.misc + MP4_MISC_BREAK),
			readl(inst->reg_base.misc + MP4_MISC_BREAK_STAT),
			readl(inst->reg_base.vld + MP4_VLD_FETCH_STAT),
			readl(inst->reg_base.vld + MP4_VLD_PROC_STAT),
			(u32)inst->bs_buf.dma_addr + inst->bs_off);
	}
	if (mp4_brkopen && inst->frm_cnt == 0)
		mp4_break_hw(inst, true);
	inst->ctx->irq_status = 0;
	WRITE_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE], 0);
	mp4_w(inst, inst->reg_base.vld, MP4_VLD_SRST, 0x00000101);
	mp4_write_init_regs(inst);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_SRST_SEL, 0x00000001);
	mp4_write_mv_window(inst);
	mp4_write_mc_window(inst, fb);

	/* The last write of the VLD program is the decode trigger. */
	ret = mp4_write_vld_window(inst, bs);
	if (ret)
		return ret;

	/* XDPLUS-DEBUG: what moves in the block across the trigger. */
	if (inst->frm_cnt < 2) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(mp4_snap_vld); i++)
			inst->snap_vld[i] = mp4_r(inst, inst->reg_base.vld,
						  mp4_snap_vld[i]);
		for (i = 0; i < ARRAY_SIZE(mp4_snap_mc); i++)
			inst->snap_mc[i] = mp4_r(inst, inst->reg_base.mc,
						 mp4_snap_mc[i]);
	}


	if (inst->frm_cnt == 0)
		mp4_log_state(inst, "trigger");

	/*
	 * This block signals done on bit 12 of the interrupt status, not the
	 * bit 16 the shared handler tests, so the interrupt never arrives and
	 * the status register is the only thing that knows.
	 */
	if (!mp4_wait_done(inst))
		mp4_log_state(inst, "timeout");
	else if (inst->frm_cnt == 0)
		mp4_log_state(inst, "done");
	vld_dump(inst->reg_base.vld, "MP4-done");

	/*
	 * Post-decode: re-arm the block, then read back the motion-vector
	 * state the hardware just produced. P pictures only.
	 */
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_SPEC_CON, MP4_MISC_SPEC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_FUNC_CON, MP4_MISC_FUNC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_IRQ_CON, MP4_MISC_IRQ_CON_VAL);
	mp4_sys_w(inst, MP4_SYS_CG, 0x00000001);

	if (hdr->pic_type == MP4_PIC_P)
		mp4_mc_sram_walk(inst);

	/* XDPLUS-DEBUG: which registers moved across the decode. */
	if (inst->frm_cnt < 2) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(mp4_snap_vld); i++) {
			u32 v = readl(inst->reg_base.vld + mp4_snap_vld[i]);

			if (v != inst->snap_vld[i])
				pr_info("XDMP4 moved VLD+0x%03x 0x%08x -> 0x%08x\n",
					mp4_snap_vld[i], inst->snap_vld[i], v);
		}
		for (i = 0; i < ARRAY_SIZE(mp4_snap_mc); i++) {
			u32 m = readl(inst->reg_base.mc + mp4_snap_mc[i]);

			if (m != inst->snap_mc[i])
				pr_info("XDMP4 moved MC +0x%03x 0x%08x -> 0x%08x\n",
					mp4_snap_mc[i], inst->snap_mc[i], m);
		}
	}

	/* XDPLUS-DEBUG: did the block write anything, and where? */
	if (inst->frm_cnt < 3) {
		unsigned int i, j, n;
		const u8 *p;

		for (i = 0; i < MP4_MAX_FB; i++) {
			p = inst->frm_buf[i].va;
			for (j = 0, n = 0; p && j < inst->frm_buf[i].size; j++)
				n += !!p[j];
			pr_info("XDMP4 frm%u nonzero=%u/%zu\n", i, n,
				inst->frm_buf[i].size);
		}
		/*
		 * The vendor ISR's macroblock readout is MC+0x28/0x2c.
		 * VLDTOP+0x28 is VLD+0x828, the DCAC base this driver writes.
		 */
		pr_info("XDMP4 mbxy MC+0x28=0x%08x +0x2c=0x%08x, want %ux%u\n",
			mp4_r(inst, inst->reg_base.mc, 0x28),
			mp4_r(inst, inst->reg_base.mc, 0x2c),
			inst->mb_w - 1, inst->mb_h - 1);

		p = fb->base_y.va;
		for (j = 0, n = 0; p && j < 987008; j++)
			n += !!p[j];
		pr_info("XDMP4 out nonzero=%u\n", n);
	}

	mp4_break_hw(inst, mp4_brk);

	pr_info("XDMP4 === frame %u end ===\n", inst->frm_cnt);
	inst->frm_cnt++;
	inst->disp_fb = fb;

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
