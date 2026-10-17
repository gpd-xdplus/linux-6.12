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
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/dma-mapping.h>
#include <media/videobuf2-v4l2.h>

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
#define MP4_MC_SRAM_WRITE		0x11800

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
	unsigned int prev_pic_type;	/* the last non-B picture's type */
	unsigned int rounding;
	unsigned int intra_dc_vlc_thr;
	unsigned int quant;
	unsigned int time_res;		/* vop_time_increment_resolution */
	unsigned int src_fmt;		/* H.263 source_format, 0 for MPEG-4 */
	unsigned int width;
	unsigned int height;
	/* VOL coding tools, each a bit of VLD+0x1c4 or its neighbours. */
	unsigned int verid;
	bool low_delay;
	bool interlaced;
	unsigned int sprite;		/* 0 none, 2 GMC; static sprites refused */
	unsigned int sprite_points;
	unsigned int sprite_acc;
	bool quant_type;
	bool load_mat[2];		/* intra, inter */
	u8 mat[2][64];			/* in bitstream (zigzag) order */
	bool qpel;
	bool resync_disable;
	bool data_part;
	bool rvlc;
	/* Per VOP. */
	bool tff;
	bool alt_scan;
	unsigned int gmc_pts;		/* warping points with a non-zero vector */
	int gmc_mv[4];			/* luma x/y, chroma x/y */
	/* Time, kept the vendor's way: seconds counted across pictures. */
	unsigned int sec_base;
	unsigned int anchor_base;
	int prev_time;
	int cur_time;
	int time_delta;			/* TRD: between the two anchors */
	int time_delta_b;		/* TRB: B picture from the forward anchor */
	int field_trd;
	int field_trb;
	int tframe;
	unsigned int fcode;		/* vop_fcode, 1 on the H.263 path */
	unsigned int fcode_b;		/* the B-picture backward fcode */
	bool coded;
};

struct vdec_mpeg4_inst {
	unsigned int trace_pic;
	bool ufo;
	u32 ufo_y_len;
	u32 ufo_c_len;
	struct vdec_mpeg4_hw_reg_base reg_base;
	struct vdec_pic_info pic_info;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_mpeg4_hdr hdr;
	bool h263;
	bool bufs_valid;
	unsigned int vo_verid;		/* visual_object_verid, the VOL default */
	/* Finished pictures in display order, handed back one per ask. */
	struct vdec_fb *disp_q[4];
	unsigned int disp_head;
	unsigned int disp_tail;
	/* With B pictures an anchor is shown only once the next one decodes. */
	struct vdec_fb *held_fb;
	unsigned int anchors;
	/* The second VOP of a packed (DivX-style) sample, decoded next call. */
	u8 *stash;
	size_t stash_len;
	size_t stash_cap;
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

static unsigned int mpeg4_trace;
module_param(mpeg4_trace, uint, 0644);
MODULE_PARM_DESC(mpeg4_trace, "Log this many register writes, in the vendor trace's form");

/* Name each window by the physical base the vendor trace uses. */
static void mp4_trace_w(struct vdec_mpeg4_inst *inst, void __iomem *base,
			unsigned int reg, u32 val)
{
	struct vdec_mpeg4_hw_reg_base *r = &inst->reg_base;
	u32 phys = 0;

	if (base == r->misc)
		phys = 0x16020000;
	else if (base == r->vld)
		phys = 0x16021000;
	else if (base == r->top)
		phys = 0x16021000, reg += 0x800;
	else if (base == r->mc)
		phys = 0x16022000;
	else if (base == r->av)
		phys = 0x16024000;
	else if (base == r->pp)
		phys = 0x16025000;
	mpeg4_trace--;
	pr_info("XDMP4 W 0x%08x +0x%05x 0x%08x\n", phys, reg, val);
}

static void mp4_sys_w(struct vdec_mpeg4_inst *inst, unsigned int reg, u32 val)
{
	if (mpeg4_trace) {
		mpeg4_trace--;
		pr_info("XDMP4 W 0x16000000 +0x%05x 0x%08x\n", reg, val);
	}
	mtk_vcodec_write_vdecsys(inst->ctx, reg, val);
}

static void mp4_w(struct vdec_mpeg4_inst *inst, void __iomem *base,
		 unsigned int reg, u32 val)
{
	if (mpeg4_trace)
		mp4_trace_w(inst, base, reg, val);
	writel(val, base + reg);
}

/* The vendor's op 6: reg = val | (pad & old). The read half is real. */
static void mp4_rmw(struct vdec_mpeg4_inst *inst, void __iomem *base,
		    unsigned int reg, u32 val, u32 pad)
{
	val |= pad & readl(base + reg);
	if (mpeg4_trace)
		mp4_trace_w(inst, base, reg, val);
	writel(val, base + reg);
}

static bool mpeg4_ufo = true;
module_param(mpeg4_ufo, bool, 0644);
MODULE_PARM_DESC(mpeg4_ufo, "MPEG-4 output as MT21C with raw-block tables (1) or plain MM21 (0)");

/*
 * The block layout MT21C uses, with every length-table entry marking its
 * block raw, so the MDP reads plain blocks as they are.
 */
static void vdec_mpeg4_plane_sizes(struct vdec_mpeg4_inst *inst,
				   unsigned int w, unsigned int h)
{
	struct vdec_pic_info *pi = &inst->pic_info;

	pi->pic_w = w;
	pi->pic_h = h;
	inst->ufo = mpeg4_ufo;
	if (inst->ufo) {
		u32 y, ytab, ctab;

		pi->buf_w = ALIGN(w, 64);
		pi->buf_h = ALIGN(h, 64);
		y = pi->buf_w * pi->buf_h;
		ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;
		ctab = (((ytab >> 1) | 0xf) + 0x80) & ~0x1fU;
		inst->ufo_y_len = y;
		inst->ufo_c_len = y / 2;
		pi->cap_fourcc = V4L2_PIX_FMT_MT21C;
		pi->fb_sz[0] = y + ytab;
		pi->fb_sz[1] = y / 2 + ctab;
		return;
	}

	/* Plain MM21 with one spare block row per plane for over-fetching consumers. */
	pi->buf_w = ALIGN(w, 16);
	pi->buf_h = ALIGN(h, 32);
	pi->cap_fourcc = V4L2_PIX_FMT_MM21;
	pi->fb_sz[0] = pi->buf_w * (pi->buf_h + 32);
	pi->fb_sz[1] = pi->buf_w * (pi->buf_h / 2 + 32);
}

static void vdec_mpeg4_free_bufs(struct vdec_mpeg4_inst *inst)
{
	struct mtk_vcodec_mem *m[] = { &inst->bs_buf, &inst->dcac_buf,
				       &inst->work_buf, &inst->mv_buf,
				       &inst->frm_buf[0], &inst->frm_buf[1],
				       &inst->frm_buf[2] };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(m); i++)
		if (m[i]->va)
			mtk_vcodec_mem_free(inst->ctx, m[i]);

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
	/* The vendor pads the second work area by 16 KiB. */
	work2_sz = inst->mb_cnt * 0x20 + 0x4000;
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

/* Up to 64 matrix entries in zigzag order; a zero ends it, the last repeats. */
static void mp4_read_matrix(struct vdec_mpeg4_bits *b, u8 *mat)
{
	unsigned int i, v, last = 0;

	for (i = 0; i < 64; i++) {
		v = mp4_get_bits(b, 8);
		if (!v)
			break;
		mat[i] = v;
		last = v;
	}
	for (; i < 64; i++)
		mat[i] = last;
}

/*
 * MPEG-4 Part 2 VOL header, in syntax order. The tools the vendor library
 * refuses are refused here too, so such a stream fails cleanly.
 */
static int mp4_parse_vol(struct vdec_mpeg4_inst *inst,
			 struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	unsigned int shape, aspect, vol_type, i;
	const char *why = NULL;

	mp4_get_bits(b, 1);			/* random_accessible_vol */
	vol_type = mp4_get_bits(b, 8);		/* video_object_type_indication */
	hdr->verid = inst->vo_verid ? inst->vo_verid : 1;
	if (mp4_get_bits(b, 1)) {		/* is_object_layer_identifier */
		hdr->verid = mp4_get_bits(b, 4);
		mp4_get_bits(b, 3);
	}
	aspect = mp4_get_bits(b, 4);
	if (aspect == 0xf)
		mp4_get_bits(b, 16);
	hdr->low_delay = vol_type == 1;
	if (mp4_get_bits(b, 1)) {		/* vol_control_parameters */
		mp4_get_bits(b, 2);
		hdr->low_delay = mp4_get_bits(b, 1);
		if (mp4_get_bits(b, 1))		/* vbv_parameters */
			mp4_get_bits(b, 79);
	}
	shape = mp4_get_bits(b, 2);
	if (shape == 3 && hdr->verid != 1)
		mp4_get_bits(b, 4);
	mp4_get_bits(b, 1);			/* marker */
	hdr->time_res = mp4_get_bits(b, 16);
	mp4_get_bits(b, 1);			/* marker */
	if (mp4_get_bits(b, 1))			/* fixed_vop_rate */
		mp4_get_bits(b, mp4_time_bits(hdr->time_res));

	if (shape != 0) {
		mtk_vdec_err(inst->ctx, "only rectangular VOLs are supported");
		return -EOPNOTSUPP;
	}

	mp4_get_bits(b, 1);
	hdr->width = mp4_get_bits(b, 13);
	mp4_get_bits(b, 1);
	hdr->height = mp4_get_bits(b, 13);
	mp4_get_bits(b, 1);

	hdr->interlaced = mp4_get_bits(b, 1);
	mp4_get_bits(b, 1);			/* obmc_disable */
	hdr->sprite = mp4_get_bits(b, hdr->verid == 1 ? 1 : 2);
	if (hdr->sprite == 1) {
		why = "static sprites";
	} else if (hdr->sprite == 2) {
		hdr->sprite_points = mp4_get_bits(b, 6);
		hdr->sprite_acc = mp4_get_bits(b, 2);
		if (mp4_get_bits(b, 1))
			why = "sprite brightness change";
	} else if (hdr->sprite) {
		why = "reserved sprite mode";
	}
	if (!why && mp4_get_bits(b, 1))
		why = "not_8_bit";

	hdr->quant_type = !why && mp4_get_bits(b, 1);
	hdr->load_mat[0] = false;
	hdr->load_mat[1] = false;
	if (hdr->quant_type) {
		for (i = 0; i < 2; i++) {
			hdr->load_mat[i] = mp4_get_bits(b, 1);
			if (hdr->load_mat[i])
				mp4_read_matrix(b, hdr->mat[i]);
		}
	}
	hdr->qpel = false;
	if (!why && hdr->verid != 1)
		hdr->qpel = mp4_get_bits(b, 1);
	if (!why && !mp4_get_bits(b, 1))
		why = "complexity estimation";
	if (!why) {
		hdr->resync_disable = mp4_get_bits(b, 1);
		hdr->data_part = mp4_get_bits(b, 1);
		hdr->rvlc = hdr->data_part && mp4_get_bits(b, 1);
		if (hdr->verid != 1 && mp4_get_bits(b, 1))
			why = "newpred";
		else if (hdr->verid != 1 && mp4_get_bits(b, 1))
			why = "reduced resolution VOPs";
		else if (mp4_get_bits(b, 1))
			why = "scalability";
	}
	if (why) {
		mtk_vdec_err(inst->ctx, "MPEG-4 %s not supported", why);
		return -EOPNOTSUPP;
	}

	if (!hdr->width || !hdr->height)
		return -EINVAL;

	hdr->tframe = -1;
	return 0;
}

/* sprite_trajectory's dmv_length prefix code; -1 on an invalid code. */
static int mp4_dmv_length(struct vdec_mpeg4_bits *b)
{
	unsigned int n;

	if (!mp4_get_bits(b, 1))
		return mp4_get_bits(b, 1) ? 1 + mp4_get_bits(b, 1) : 0;
	n = mp4_get_bits(b, 2);				/* 1xx */
	if (n < 3)
		return n + 3;
	for (n = 6; n <= 14; n++)			/* 111...0 */
		if (!mp4_get_bits(b, 1))
			return n;
	return -1;
}

static int mp4_dmv_code(struct vdec_mpeg4_bits *b, int len)
{
	int v;

	if (len <= 0)
		return 0;
	v = mp4_get_bits(b, len);
	if (!(v >> (len - 1)))
		v -= (1 << len) - 1;
	return v;
}

/*
 * GMC trajectory. The hardware takes one translational vector, from the first
 * point; like the vendor, further points are counted but not rendered.
 */
static int mp4_parse_gmc(struct vdec_mpeg4_inst *inst, struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	int du = 0, dv = 0, x, y, len, s = 2 << hdr->sprite_acc;
	unsigned int i, u, v;

	hdr->gmc_pts = 0;
	for (i = 0; i < hdr->sprite_points; i++) {
		len = mp4_dmv_length(b);
		if (len < 0)
			return -EINVAL;
		x = mp4_dmv_code(b, len);
		mp4_get_bits(b, 1);
		len = mp4_dmv_length(b);
		if (len < 0)
			return -EINVAL;
		y = mp4_dmv_code(b, len);
		mp4_get_bits(b, 1);
		if (!i) {
			du = x;
			dv = y;
		}
		if (x || y)
			hdr->gmc_pts++;
	}
	/* The vendor's arithmetic, unsigned shifts and all. */
	u = (u32)(s * du) >> 1;
	v = (u32)(s * dv) >> 1;
	hdr->gmc_mv[0] = (int)(u << 2) / s;
	hdr->gmc_mv[1] = (int)(v << 2) / s;
	hdr->gmc_mv[2] = (int)(((u & 1) | (u >> 1)) << 2) / s;
	hdr->gmc_mv[3] = (int)(((v & 1) | (v >> 1)) << 2) / s;
	return 0;
}

static int mp4_parse_vop(struct vdec_mpeg4_inst *inst,
			 struct vdec_mpeg4_bits *b)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	unsigned int secs, inc;
	int time;

	if (!hdr->width) {
		mtk_vdec_err(inst->ctx, "MPEG-4 VOP before any VOL");
		return -EINVAL;
	}

	if (hdr->pic_type != MP4_PIC_B)
		hdr->prev_pic_type = hdr->pic_type;
	hdr->fcode = 0;
	hdr->fcode_b = 0;
	hdr->pic_type = mp4_get_bits(b, 2);

	/* modulo_time_base: B counts from the forward anchor's second. */
	if (hdr->pic_type == MP4_PIC_B) {
		secs = hdr->anchor_base;
	} else {
		hdr->anchor_base = hdr->sec_base;
		secs = hdr->sec_base;
	}
	while (mp4_get_bits(b, 1) && mp4_bits_left(b)) {
		secs++;
		if (hdr->pic_type != MP4_PIC_B)
			hdr->sec_base++;
	}
	mp4_get_bits(b, 1);			/* marker */
	inc = mp4_get_bits(b, mp4_time_bits(hdr->time_res));
	mp4_get_bits(b, 1);			/* marker */

	time = secs * hdr->time_res + inc;
	if (hdr->pic_type == MP4_PIC_B) {
		hdr->time_delta_b = time - hdr->prev_time;
		if (hdr->interlaced) {
			unsigned int tf, half, base;

			if (hdr->tframe == -1)
				hdr->tframe = hdr->time_delta_b;
			tf = hdr->tframe ? hdr->tframe : 1;
			half = tf / 2;
			base = (u32)(hdr->prev_time + half) / tf;
			hdr->field_trd = ((u32)(hdr->cur_time + half) / tf - base) * 2;
			hdr->field_trb = ((u32)(time + half) / tf - base) * 2;
		}
	} else {
		hdr->prev_time = hdr->cur_time;
		hdr->cur_time = time;
		hdr->time_delta = time - hdr->prev_time;
	}

	hdr->coded = mp4_get_bits(b, 1);
	if (!hdr->coded)
		return 0;

	hdr->rounding = 0;
	if (hdr->pic_type == MP4_PIC_P ||
	    (hdr->pic_type == MP4_PIC_S && hdr->sprite == 2))
		hdr->rounding = mp4_get_bits(b, 1);
	hdr->intra_dc_vlc_thr = mp4_get_bits(b, 3);
	hdr->tff = false;
	hdr->alt_scan = false;
	if (hdr->interlaced) {
		hdr->tff = mp4_get_bits(b, 1);
		hdr->alt_scan = mp4_get_bits(b, 1);
	}
	hdr->gmc_pts = 0;
	if (hdr->pic_type == MP4_PIC_S) {
		int ret;

		if (hdr->sprite != 2) {
			mtk_vdec_err(inst->ctx, "MPEG-4 S-VOP without GMC");
			return -EOPNOTSUPP;
		}
		ret = mp4_parse_gmc(inst, b);
		if (ret)
			return ret;
	}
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
		/* 7 is H.263+ PLUSPTYPE, which this block cannot decode. */
		mtk_vdec_err(inst->ctx, "unsupported H.263 source format %u",
			     hdr->src_fmt);
		return -EOPNOTSUPP;
	}

	hdr->prev_pic_type = hdr->pic_type;
	hdr->pic_type = mp4_get_bits(b, 1) ? MP4_PIC_P : MP4_PIC_I;
	/* Annexes D, E, F and G: the vendor library refuses every one. */
	if (mp4_get_bits(b, 4)) {
		mtk_vdec_err(inst->ctx, "H.263 optional modes not supported");
		return -EOPNOTSUPP;
	}
	hdr->quant = mp4_get_bits(b, 5);
	mp4_get_bits(b, 1);			/* zero bit */
	while (mp4_get_bits(b, 1) && mp4_bits_left(b))
		mp4_get_bits(b, 8);		/* PEI / PSUPP */

	hdr->coded = true;
	hdr->rounding = 0;
	hdr->intra_dc_vlc_thr = 0;
	hdr->fcode = 1;
	hdr->fcode_b = 0;
	hdr->cur_time = tr;
	return 0;
}

/*
 * The short header path never fills the time fields, so the time-delta
 * registers stay zero there -- that is the vendor behaviour, not a shortcut.
 * On return *next is the offset of a second VOP in the same buffer, or 0.
 */
static int mp4_parse_header(struct vdec_mpeg4_inst *inst,
			    struct mtk_vcodec_mem *bs, size_t *next)
{
	struct vdec_mpeg4_bits b = { .data = bs->va, .size = bs->size };
	const u8 *p = bs->va;
	unsigned int i, j;
	int ret;

	*next = 0;
	if (!p)
		return -EINVAL;
	if (bs->size < 4)
		return -ENODATA;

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
		} else if (p[i + 3] == 0xb5) {
			inst->vo_verid = 0;
			if (mp4_get_bits(&b, 1))
				inst->vo_verid = mp4_get_bits(&b, 4);
		} else if (p[i + 3] == 0xb6) {
			ret = mp4_parse_vop(inst, &b);
			inst->hdr_bits = b.pos;
			for (j = i + 4; !ret && j + 3 < bs->size; j++)
				if (!p[j] && !p[j + 1] && p[j + 2] == 1 &&
				    p[j + 3] == 0xb6) {
					*next = j;
					break;
				}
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

/* The direct-mode scale pair: (d - b) / d and b / d, both in 1/16384. */
static u32 mp4_ratio(int d, int b, int bias)
{
	int n = d + bias;

	if (!n)
		return 0;
	return (((d - b) * 0x4000 / n) & 0xffff) |
	       ((u32)((b * 0x4000 + bias * 0x4000) / n) << 16);
}

static void mp4_write_mv_window(struct vdec_mpeg4_inst *inst)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	void __iomem *av = inst->reg_base.av;
	dma_addr_t mv = inst->mv_buf.dma_addr;
	int ftrd = hdr->field_trd, ftrb = hdr->field_trb;
	u32 x, y;

	mp4_w(inst, av, 0x2e0, (u32)(hdr->time_delta & 0xffff) |
			 ((u32)hdr->time_delta_b << 16));
	mp4_w(inst, av, 0x2e4, (u32)(ftrd & 0xffff) | ((u32)ftrb << 16));
	mp4_w(inst, av, 0x2e8, ((ftrd + 1) & 0xffff) | ((u32)(ftrb + 1) << 16));
	mp4_w(inst, av, 0x2ec, ((ftrd + 0xffff) & 0xffff) | ((u32)(ftrb - 1) << 16));
	mp4_w(inst, av, 0x2f0, mp4_ratio(hdr->time_delta, hdr->time_delta_b, 0));
	mp4_w(inst, av, 0x2f4, mp4_ratio(ftrd, ftrb, 0));
	/* MPEG-4 only: neither appears anywhere in an H.263 trace. */
	if (!inst->h263) {
		mp4_w(inst, av, 0x2f8, ftrd == -1 ? 0 : mp4_ratio(ftrd, ftrb, 1));
		mp4_w(inst, av, 0x2fc, ftrd == 1 ? 0 : mp4_ratio(ftrd, ftrb, -1));
	}
	mp4_w(inst, av, 0x2d8, hdr->qpel | (hdr->tff << 1));
	/* The GMC vector, halved unless quarter-pel. */
	x = hdr->gmc_mv[0];
	y = hdr->gmc_mv[1];
	if (!hdr->qpel) {
		x >>= 1;
		y >>= 1;
	}
	mp4_w(inst, av, 0x2dc, (y & 0xffff) | (x << 16));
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
	mp4_w(inst, mc, 0x200, hdr->qpel);
	mp4_w(inst, mc, 0x204, hdr->rounding);
	/* Whole macroblocks: references clamp at the coded edge, as the vendor's do. */
	mp4_w(inst, mc, 0x208, inst->coded_w & 0x1fff);
	mp4_w(inst, mc, 0x20c, inst->coded_h & 0x1fff);
	mp4_w(inst, mc, 0x21c, 0x00000000);
	if (hdr->gmc_pts) {
		mp4_w(inst, mc, 0x210, hdr->gmc_pts);
		mp4_w(inst, mc, 0x214, (hdr->gmc_mv[1] & 0xffff) |
				       ((u32)hdr->gmc_mv[0] << 16));
		mp4_w(inst, mc, 0x218, (hdr->gmc_mv[3] & 0xffff) |
				       ((u32)hdr->gmc_mv[2] << 16));
	}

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
	mp4_w(inst, mc, 0x22c, inst->pic_info.buf_w >> 4);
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
#define MP4_VLD_ERR		0x3cc
#define MP4_VLD_ERR_MB		0x00000100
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

/* The same region written back; bit 16 of the address selects a write. */
static void mp4_mc_sram_restore(struct vdec_mpeg4_inst *inst)
{
	void __iomem *mc = inst->reg_base.mc;
	unsigned int sram_sz = ((inst->mb_cnt + 0x7f) >> 1) & 0x7fffffc0;
	u32 *src = inst->work_buf.va;
	unsigned int i;

	if (!src)
		return;

	for (i = 0; i < sram_sz / 4; i++) {
		mp4_w(inst, mc, MP4_MC_SRAM_ADDR, MP4_MC_SRAM_WRITE + i);
		mp4_w(inst, mc, MP4_MC_SRAM_DATA, src[i]);
	}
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
	unsigned int i, m;
	u32 val;
	int ret;

	/* Custom quantiser matrices go in every picture, four entries a word. */
	for (m = 0; m < 2; m++) {
		if (!hdr->quant_type || !hdr->load_mat[m])
			continue;
		for (i = 0; i < 16; i++) {
			const u8 *q = &hdr->mat[m][i * 4];

			mp4_w(inst, vld, 0x260, m * 0x40 + i * 4);
			mp4_w(inst, vld, 0x264, q[0] << 24 | q[1] << 16 |
						q[2] << 8 | q[3]);
		}
		mp4_w(inst, vld, 0x104, 0x100 << m);
	}

	/* A B picture names its backward anchor's type here. */
	val = 0x100;
	if (hdr->pic_type == MP4_PIC_B) {
		val = hdr->prev_pic_type == MP4_PIC_P ? 0x100 : 0x101;
		if (hdr->prev_pic_type == MP4_PIC_I)
			val |= 2;
	}
	mp4_rmw(inst, vld, 0x1e8, val, 0xfffffefc);
	mp4_w(inst, vld, 0x1c8, 0x00010001);

	/* Packed picture type, fcode pair and the interlaced scan flags. */
	val = (hdr->pic_type << 21) | (hdr->tff << 26) | (hdr->alt_scan << 17) |
	      (hdr->fcode << 12) | (hdr->fcode_b << 4);
	if (inst->h263)
		val |= 0x1000;
	mp4_w(inst, vld, 0x088, val);

	/* The VOL coding tools. H.263 counts as resync-free. */
	val = (hdr->qpel << 25) | (hdr->quant_type << 24) |
	      (hdr->interlaced << 22) | (hdr->data_part << 21);
	if (hdr->pic_type != MP4_PIC_B)
		val |= hdr->rvlc << 20;
	if (inst->h263)
		val |= 0x04000000 | 0x00080000;
	else if (hdr->resync_disable)
		val |= 0x04000000;
	mp4_rmw(inst, vld, 0x1c4, val + hdr->time_res, 0xf8070000);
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

	/* A B picture reads the skip state the last P picture left. */
	if (hdr->pic_type == MP4_PIC_B)
		mp4_mc_sram_restore(inst);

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
	if (hdr->data_part)
		mp4_rmw(inst, vld, 0x2ec, 0x00020000, 0xfffdffff);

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

/* Displayed buffers go back through the free list as well. */
static void mp4_push_disp(struct vdec_mpeg4_inst *inst, struct vdec_fb *fb)
{
	unsigned int next = (inst->disp_tail + 1) % ARRAY_SIZE(inst->disp_q);

	if (!fb)
		return;
	if (next != inst->disp_head) {
		fb->status |= FB_ST_DISPLAY;
		inst->disp_q[inst->disp_tail] = fb;
		inst->disp_tail = next;
	}
	mp4_push_free(inst, fb);
}

/* Length tables after each plane's blocks: 0xff marks all four blocks raw. */
static void mp4_ufo_fill(struct vb2_buffer *vb, unsigned int plane,
			 struct mtk_vcodec_mem *m, u32 off)
{
	struct device *dev = vb->vb2_queue->alloc_devs[plane] ?: vb->vb2_queue->dev;

	if (!m->va || m->size <= off)
		return;
	memset(m->va + off, 0xff, m->size - off);
	dma_sync_single_for_device(dev, m->dma_addr + off, m->size - off,
				   DMA_TO_DEVICE);
}

static void mp4_ufo_tables(struct vdec_mpeg4_inst *inst, struct vdec_fb *fb)
{
	struct vb2_buffer *vb = &container_of(fb, struct mtk_video_dec_buf,
					      frame_buffer)->m2m_buf.vb.vb2_buf;

	if (!inst->ufo)
		return;
	mp4_ufo_fill(vb, 0, &fb->base_y, inst->ufo_y_len);
	mp4_ufo_fill(vb, 1, &fb->base_c, inst->ufo_c_len);
}

/* Display order: with B pictures an anchor waits for the next anchor. */
static void mp4_emit(struct vdec_mpeg4_inst *inst, struct vdec_fb *fb)
{
	if (inst->hdr.pic_type == MP4_PIC_B || inst->h263 || inst->hdr.low_delay) {
		mp4_push_disp(inst, fb);
		return;
	}
	mp4_push_disp(inst, inst->held_fb);
	inst->held_fb = fb;
}

static int mp4_decode_unit(struct vdec_mpeg4_inst *inst,
			   struct mtk_vcodec_mem *bs, struct vdec_fb *fb,
			   bool *res_chg, size_t *next)
{
	struct vdec_mpeg4_hdr *hdr = &inst->hdr;
	struct vdec_mpeg4_hdr saved = *hdr;
	bool anchor;
	int ret;

	ret = mp4_parse_header(inst, bs, next);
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
		if (hdr->width > 1920 || hdr->height > 1088) {
			mp4_push_free(inst, fb);
			mtk_vdec_err(inst->ctx, "MPEG-4 %ux%u above 1920x1088",
				     hdr->width, hdr->height);
			return -EOPNOTSUPP;
		}
		ret = vdec_mpeg4_alloc_bufs(inst, hdr->width, hdr->height);
		if (ret)
			return ret;
		*res_chg = true;
		inst->anchors = 0;
		/* The same buffer comes back once the new capture queue is up. */
		hdr->sec_base = saved.sec_base;
		hdr->anchor_base = saved.anchor_base;
		hdr->prev_time = saved.prev_time;
		hdr->cur_time = saved.cur_time;
		hdr->pic_type = saved.pic_type;
		hdr->prev_pic_type = saved.prev_pic_type;
		mp4_push_free(inst, fb);
		*next = 0;
		return 0;
	}

	anchor = hdr->pic_type != MP4_PIC_B;
	/* A B picture needs both anchors; before that it is dropped. */
	if (!fb || !hdr->coded || (!anchor && inst->anchors < 2)) {
		mp4_push_free(inst, fb);
		return 0;
	}

	/* After the allocation, which frees bs_buf. */
	ret = mp4_stage_bitstream(inst, bs);
	if (ret) {
		mp4_push_free(inst, fb);
		return ret;
	}

	/* Anchors alternate between two frame stores; B has its own. */
	if (anchor) {
		inst->ref_slot ^= 1;
		if (inst->anchors < 2)
			inst->anchors++;
	}

	inst->ctx->irq_status = 0;
	WRITE_ONCE(inst->ctx->int_cond[MTK_VDEC_CORE], 0);
	if (mpeg4_trace)
		pr_info("XDMP4 === frame %u start === type %u\n", inst->trace_pic, hdr->pic_type);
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
		mtk_vdec_err(inst->ctx, "MPEG-4 decode timeout: picture %u, type %u, %zu bytes, vld 0x%x",
			     inst->trace_pic, hdr->pic_type, bs->size,
			     readl(inst->reg_base.vld + MP4_VLD_ERR));
		ret = -ETIMEDOUT;
	}

	/*
	 * A B picture the reader flags as broken is dropped, not shown: what
	 * the block leaves behind is the forward anchor with damaged rows.
	 */
	if (!ret && hdr->pic_type == MP4_PIC_B &&
	    (readl(inst->reg_base.vld + MP4_VLD_ERR) & MP4_VLD_ERR_MB))
		ret = -EBADMSG;

	/* Post-decode: re-arm the block, then read back the P-picture MV state. */
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_SPEC_CON, MP4_MISC_SPEC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_FUNC_CON, MP4_MISC_FUNC_CON_VAL);
	mp4_w(inst, inst->reg_base.misc, MP4_MISC_IRQ_CON, MP4_MISC_IRQ_CON_VAL);
	mp4_sys_w(inst, MP4_SYS_CG, 0x00000001);

	if (!ret && hdr->pic_type == MP4_PIC_P)
		mp4_mc_sram_walk(inst);

	mp4_break_hw(inst);
	if (mpeg4_trace)
		pr_info("XDMP4 === frame %u end === err 0x%08x\n", inst->trace_pic,
			readl(inst->reg_base.vld + MP4_VLD_ERR));
	inst->trace_pic++;
	if (ret == -EBADMSG) {
		mtk_vdec_err(inst->ctx, "MPEG-4 B picture dropped: bitstream error");
		mp4_push_free(inst, fb);
		return 0;
	}
	mp4_ufo_tables(inst, fb);
	mp4_emit(inst, fb);

	return 0;
}

/*
 * Packed samples are in display order, but the anchor was decoded one sample
 * before the B picture it follows, so the held anchor takes the later stamp.
 */
static void mp4_swap_ts(struct vdec_fb *b_fb, struct vdec_fb *anchor)
{
	struct vb2_buffer *b = &container_of(b_fb, struct mtk_video_dec_buf,
					     frame_buffer)->m2m_buf.vb.vb2_buf;
	struct vb2_buffer *a = &container_of(anchor, struct mtk_video_dec_buf,
					     frame_buffer)->m2m_buf.vb.vb2_buf;

	if (b->timestamp > a->timestamp)
		swap(b->timestamp, a->timestamp);
}

static int mp4_stash(struct vdec_mpeg4_inst *inst, const u8 *data, size_t len)
{
	if (len > inst->stash_cap) {
		kvfree(inst->stash);
		inst->stash_cap = 0;
		inst->stash = kvmalloc(len, GFP_KERNEL);
		if (!inst->stash)
			return -ENOMEM;
		inst->stash_cap = len;
	}
	memcpy(inst->stash, data, len);
	inst->stash_len = len;
	return 0;
}

/*
 * A packed sample carries an anchor and the B picture shown before it; the
 * sample after it is a not-coded VOP standing in for that B picture. The B
 * picture is decoded in its place, which is what the vendor library does.
 */
static int mp4_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
		      struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_mpeg4_inst *inst = h_vdec;
	struct mtk_vcodec_mem sm = { 0 };
	bool placeholder;
	size_t next;
	int ret;

	*res_chg = false;

	/* bs NULL means flush: release the anchor held for display order. */
	if (!bs) {
		mp4_push_disp(inst, inst->held_fb);
		inst->held_fb = NULL;
		inst->stash_len = 0;
		return 0;
	}

	if (!inst->stash_len || !fb) {
		ret = mp4_decode_unit(inst, bs, fb, res_chg, &next);
		if (!ret && next && fb && !*res_chg)
			ret = mp4_stash(inst, bs->va + next, bs->size - next);
		return ret;
	}

	/* Peek at this sample without letting it move the stream state. */
	{
		struct vdec_mpeg4_hdr saved = inst->hdr;
		unsigned int bits = inst->hdr_bits;

		ret = mp4_parse_header(inst, bs, &next);
		placeholder = !ret && !inst->hdr.coded && !next;
		inst->hdr = saved;
		inst->hdr_bits = bits;
	}

	sm.va = inst->stash;
	sm.size = inst->stash_len;
	inst->stash_len = 0;
	ret = mp4_decode_unit(inst, &sm, fb, res_chg, &next);
	if (!ret && inst->hdr.pic_type == MP4_PIC_B && inst->held_fb)
		mp4_swap_ts(fb, inst->held_fb);
	if (!placeholder && !ret)
		ret = mp4_stash(inst, bs->va, bs->size);
	return ret;
}

/* A refused stream is unrecoverable: -EIO makes the core fail the session. */
static int vdec_mpeg4_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			     struct vdec_fb *fb, bool *res_chg)
{
	int ret = mp4_decode(h_vdec, bs, fb, res_chg);

	return ret == -EOPNOTSUPP ? -EIO : ret;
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
		*(struct vdec_fb **)out = NULL;
		if (inst->disp_head != inst->disp_tail) {
			*(struct vdec_fb **)out = inst->disp_q[inst->disp_head];
			inst->disp_head = (inst->disp_head + 1) %
					  ARRAY_SIZE(inst->disp_q);
		}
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
		*(unsigned int *)out = 3;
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
	kvfree(inst->stash);
	kfree(inst);
}

const struct vdec_common_if vdec_mpeg4_if = {
	.init		= vdec_mpeg4_init,
	.decode		= vdec_mpeg4_decode,
	.get_param	= vdec_mpeg4_get_param,
	.deinit		= vdec_mpeg4_deinit,
};
