// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Jungchang Tsao <jungchang.tsao@mediatek.com>
 *	   PC Chen <pc.chen@mediatek.com>
 */

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/iopoll.h>
#include <linux/unaligned.h>
#include "../vdec_drv_if.h"
#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_vpu_if.h"
#include "../vdec_drv_base.h"

/* Decoding picture buffer size (3 reference frames plus current frame) */
#define VP8_DPB_SIZE			4

/* HW working buffer size (bytes) */
#define VP8_WORKING_BUF_SZ		(45 * 4096)

/* HW control register address */
#define VP8_SEGID_DRAM_ADDR		0x3c
#define VP8_HW_VLD_ADDR			0x93C
#define VP8_HW_VLD_VALUE		0x940
#define VP8_BSASET			0x100
#define VP8_BSDSET			0x104
#define VP8_RW_CKEN_SET			0x0
#define VP8_RW_DCM_CON			0x18
#define VP8_WO_VLD_SRST			0x108
#define VP8_RW_MISC_SYS_SEL		0x84
#define VP8_RW_MISC_SPEC_CON		0xC8
#define VP8_WO_VLD_SRST			0x108
#define VP8_RW_VP8_CTRL			0xA4
#define VP8_RW_MISC_DCM_CON		0xEC
#define VP8_RW_MISC_SRST		0xF4
#define VP8_RW_MISC_FUNC_CON		0xCC

#define VP8_MAX_FRM_BUF_NUM		5
#define VP8_MAX_FRM_BUF_NODE_NUM	(VP8_MAX_FRM_BUF_NUM * 2)

/* required buffer size (bytes) to store decode information */
#define VP8_HW_SEGMENT_DATA_SZ		272
#define VP8_HW_SEGMENT_UINT		4

#define VP8_DEC_TABLE_PROC_LOOP		96
#define VP8_DEC_TABLE_UNIT		3
#define VP8_DEC_TABLE_SZ		300
#define VP8_DEC_TABLE_OFFSET		2
#define VP8_DEC_TABLE_RW_UNIT		4

/**
 * struct vdec_vp8_dec_info - decode misc information
 * @working_buf_dma   : working buffer dma address
 * @prev_y_dma        : previous decoded frame buffer Y plane address
 * @cur_y_fb_dma      : current plane Y frame buffer dma address
 * @cur_c_fb_dma      : current plane C frame buffer dma address
 * @bs_dma	      : bitstream dma address
 * @bs_sz	      : bitstream size
 * @resolution_changed: resolution change flag 1 - changed,  0 - not changed
 * @show_frame	      : display this frame or not
 * @wait_key_frame    : wait key frame coming
 */
struct vdec_vp8_dec_info {
	uint64_t working_buf_dma;
	uint64_t prev_y_dma;
	uint64_t cur_y_fb_dma;
	uint64_t cur_c_fb_dma;
	uint64_t bs_dma;
	uint32_t bs_sz;
	uint32_t resolution_changed;
	uint32_t show_frame;
	uint32_t wait_key_frame;
};

/**
 * struct vdec_vp8_vsi - VPU shared information
 * @dec			: decoding information
 * @pic			: picture information
 * @dec_table		: decoder coefficient table
 * @segment_buf		: segmentation buffer
 * @load_data		: flag to indicate reload decode data
 */
struct vdec_vp8_vsi {
	struct vdec_vp8_dec_info dec;
	struct vdec_pic_info pic;
	uint32_t dec_table[VP8_DEC_TABLE_SZ];
	uint32_t segment_buf[VP8_HW_SEGMENT_DATA_SZ][VP8_HW_SEGMENT_UINT];
	uint32_t load_data;
};

/**
 * struct vdec_vp8_hw_reg_base - HW register base
 * @misc	: base address for misc
 * @ld		: base address for ld
 * @top		: base address for top
 * @cm		: base address for cm
 * @hwd		: base address for hwd
 * @hwb		: base address for hwb
 */
struct vdec_vp8_hw_reg_base {
	void __iomem *misc;
	void __iomem *ld;
	void __iomem *top;
	void __iomem *cm;
	void __iomem *hwd;
	void __iomem *hwb;
	void __iomem *av;
	void __iomem *pp;
};

struct vdec_vp8_ap;

/**
 * struct vdec_vp8_vpu_inst - VPU instance for VP8 decode
 * @wq_hd	: Wait queue to wait VPU message ack
 * @signaled	: 1 - Host has received ack message from VPU, 0 - not received
 * @failure	: VPU execution result status 0 - success, others - fail
 * @inst_addr	: VPU decoder instance address
 */
struct vdec_vp8_vpu_inst {
	wait_queue_head_t wq_hd;
	int signaled;
	int failure;
	uint32_t inst_addr;
};

/* frame buffer (fb) list
 * [available_fb_node_list]  - decode fb are initialized to 0 and populated in
 * [fb_use_list]  - fb is set after decode and is moved to this list
 * [fb_free_list] - fb is not needed for reference will be moved from
 *		     [fb_use_list] to [fb_free_list] and
 *		     once user remove fb from [fb_free_list],
 *		     it is circulated back to [available_fb_node_list]
 * [fb_disp_list] - fb is set after decode and is moved to this list
 *                   once user remove fb from [fb_disp_list] it is
 *                   circulated back to [available_fb_node_list]
 */

/**
 * struct vdec_vp8_inst - VP8 decoder instance
 * @cur_fb		   : current frame buffer
 * @dec_fb		   : decode frame buffer node
 * @available_fb_node_list : list to store available frame buffer node
 * @fb_use_list		   : list to store frame buffer in use
 * @fb_free_list	   : list to store free frame buffer
 * @fb_disp_list	   : list to store display ready frame buffer
 * @working_buf		   : HW decoder working buffer
 * @reg_base		   : HW register base address
 * @frm_cnt		   : decode frame count
 * @ctx			   : V4L2 context
 * @vpu			   : VPU instance for decoder
 * @vsi			   : VPU share information
 */
struct vdec_vp8_inst {
	struct vdec_fb *cur_fb;
	struct vdec_fb_node dec_fb[VP8_MAX_FRM_BUF_NODE_NUM];
	struct list_head available_fb_node_list;
	struct list_head fb_use_list;
	struct list_head fb_free_list;
	struct list_head fb_disp_list;
	struct mtk_vcodec_mem working_buf;
	struct vdec_vp8_hw_reg_base reg_base;
	unsigned int frm_cnt;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_vpu_inst vpu;
	struct vdec_vp8_vsi *vsi;
	struct vdec_vp8_ap *ap;
};

static void get_hw_reg_base(struct vdec_vp8_inst *inst)
{
	void __iomem **reg_base = inst->ctx->dev->reg_base;

	inst->reg_base.top = mtk_vcodec_get_reg_addr(reg_base, VDEC_TOP);
	inst->reg_base.cm = mtk_vcodec_get_reg_addr(reg_base, VDEC_CM);
	inst->reg_base.hwd = mtk_vcodec_get_reg_addr(reg_base, VDEC_HWD);
	inst->reg_base.misc = mtk_vcodec_get_reg_addr(reg_base, VDEC_MISC);
	inst->reg_base.ld = mtk_vcodec_get_reg_addr(reg_base, VDEC_LD);
	inst->reg_base.hwb = mtk_vcodec_get_reg_addr(reg_base, VDEC_HWB);
	inst->reg_base.av = mtk_vcodec_get_reg_addr(reg_base, VDEC_AV);
	inst->reg_base.pp = mtk_vcodec_get_reg_addr(reg_base, VDEC_PP);
}

static void write_hw_segmentation_data(struct vdec_vp8_inst *inst)
{
	int i, j;
	u32 seg_id_addr;
	u32 val;
	void __iomem *cm = inst->reg_base.cm;
	struct vdec_vp8_vsi *vsi = inst->vsi;

	seg_id_addr = readl(inst->reg_base.top + VP8_SEGID_DRAM_ADDR) >> 4;

	for (i = 0; i < ARRAY_SIZE(vsi->segment_buf); i++) {
		for (j = ARRAY_SIZE(vsi->segment_buf[i]) - 1; j >= 0; j--) {
			val = (1 << 16) + ((seg_id_addr + i) << 2) + j;
			writel(val, cm + VP8_HW_VLD_ADDR);

			val = vsi->segment_buf[i][j];
			writel(val, cm + VP8_HW_VLD_VALUE);
		}
	}
}

static void read_hw_segmentation_data(struct vdec_vp8_inst *inst)
{
	int i, j;
	u32 seg_id_addr;
	u32 val;
	void __iomem *cm = inst->reg_base.cm;
	struct vdec_vp8_vsi *vsi = inst->vsi;

	seg_id_addr = readl(inst->reg_base.top + VP8_SEGID_DRAM_ADDR) >> 4;

	for (i = 0; i < ARRAY_SIZE(vsi->segment_buf); i++) {
		for (j = ARRAY_SIZE(vsi->segment_buf[i]) - 1; j >= 0; j--) {
			val = ((seg_id_addr + i) << 2) + j;
			writel(val, cm + VP8_HW_VLD_ADDR);

			val = readl(cm + VP8_HW_VLD_VALUE);
			vsi->segment_buf[i][j] = val;
		}
	}
}

/* reset HW and enable HW read/write data function */
static void enable_hw_rw_function(struct vdec_vp8_inst *inst)
{
	u32 val = 0;
	void __iomem *misc = inst->reg_base.misc;
	void __iomem *ld = inst->reg_base.ld;
	void __iomem *hwb = inst->reg_base.hwb;
	void __iomem *hwd = inst->reg_base.hwd;

	mtk_vcodec_write_vdecsys(inst->ctx, VP8_RW_CKEN_SET, 0x1);
	writel(0x101, ld + VP8_WO_VLD_SRST);
	writel(0x101, hwb + VP8_WO_VLD_SRST);

	mtk_vcodec_write_vdecsys(inst->ctx, 0, 0x1);
	val = readl(misc + VP8_RW_MISC_SRST);
	writel((val & 0xFFFFFFFE), misc + VP8_RW_MISC_SRST);

	writel(0x1, misc + VP8_RW_MISC_SYS_SEL);
	writel(0x17F, misc + VP8_RW_MISC_SPEC_CON);
	writel(0x71201100, misc + VP8_RW_MISC_FUNC_CON);
	writel(0x0, ld + VP8_WO_VLD_SRST);
	writel(0x0, hwb + VP8_WO_VLD_SRST);
	mtk_vcodec_write_vdecsys(inst->ctx, VP8_RW_DCM_CON, 0x1);
	writel(0x1, misc + VP8_RW_MISC_DCM_CON);
	writel(0x1, hwd + VP8_RW_VP8_CTRL);
}

static void store_dec_table(struct vdec_vp8_inst *inst)
{
	int i, j;
	u32 addr = 0, val = 0;
	void __iomem *hwd = inst->reg_base.hwd;
	u32 *p = &inst->vsi->dec_table[VP8_DEC_TABLE_OFFSET];

	for (i = 0; i < VP8_DEC_TABLE_PROC_LOOP; i++) {
		writel(addr, hwd + VP8_BSASET);
		for (j = 0; j < VP8_DEC_TABLE_UNIT ; j++) {
			val = *p++;
			writel(val, hwd + VP8_BSDSET);
		}
		addr += VP8_DEC_TABLE_RW_UNIT;
	}
}

static void load_dec_table(struct vdec_vp8_inst *inst)
{
	int i;
	u32 addr = 0;
	u32 *p = &inst->vsi->dec_table[VP8_DEC_TABLE_OFFSET];
	void __iomem *hwd = inst->reg_base.hwd;

	for (i = 0; i < VP8_DEC_TABLE_PROC_LOOP; i++) {
		writel(addr, hwd + VP8_BSASET);
		/* read total 11 bytes */
		*p++ = readl(hwd + VP8_BSDSET);
		*p++ = readl(hwd + VP8_BSDSET);
		*p++ = readl(hwd + VP8_BSDSET) & 0xFFFFFF;
		addr += VP8_DEC_TABLE_RW_UNIT;
	}
}

static void get_pic_info(struct vdec_vp8_inst *inst, struct vdec_pic_info *pic)
{
	*pic = inst->vsi->pic;

	mtk_vdec_debug(inst->ctx, "pic(%d, %d), buf(%d, %d)",
		       pic->pic_w, pic->pic_h, pic->buf_w, pic->buf_h);
	mtk_vdec_debug(inst->ctx, "fb size: Y(%d), C(%d)",
		       pic->fb_sz[0], pic->fb_sz[1]);
}

static void vp8_dec_finish(struct vdec_vp8_inst *inst)
{
	struct vdec_fb_node *node;
	uint64_t prev_y_dma = inst->vsi->dec.prev_y_dma;

	mtk_vdec_debug(inst->ctx, "prev fb base dma=%llx", prev_y_dma);

	/* put last decode ok frame to fb_free_list */
	if (prev_y_dma != 0) {
		list_for_each_entry(node, &inst->fb_use_list, list) {
			struct vdec_fb *fb = (struct vdec_fb *)node->fb;

			if (prev_y_dma == (uint64_t)fb->base_y.dma_addr) {
				list_move_tail(&node->list,
					       &inst->fb_free_list);
				break;
			}
		}
	}

	/* available_fb_node_list -> fb_use_list */
	node = list_first_entry(&inst->available_fb_node_list,
				struct vdec_fb_node, list);
	node->fb = inst->cur_fb;
	list_move_tail(&node->list, &inst->fb_use_list);

	/* available_fb_node_list -> fb_disp_list */
	if (inst->vsi->dec.show_frame) {
		node = list_first_entry(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
		node->fb = inst->cur_fb;
		list_move_tail(&node->list, &inst->fb_disp_list);
	}
}

static void move_fb_list_use_to_free(struct vdec_vp8_inst *inst)
{
	struct vdec_fb_node *node, *tmp;

	list_for_each_entry_safe(node, tmp, &inst->fb_use_list, list)
		list_move_tail(&node->list, &inst->fb_free_list);
}

static void init_list(struct vdec_vp8_inst *inst)
{
	int i;

	INIT_LIST_HEAD(&inst->available_fb_node_list);
	INIT_LIST_HEAD(&inst->fb_use_list);
	INIT_LIST_HEAD(&inst->fb_free_list);
	INIT_LIST_HEAD(&inst->fb_disp_list);

	for (i = 0; i < ARRAY_SIZE(inst->dec_fb); i++) {
		INIT_LIST_HEAD(&inst->dec_fb[i].list);
		inst->dec_fb[i].fb = NULL;
		list_add_tail(&inst->dec_fb[i].list,
			      &inst->available_fb_node_list);
	}
}

static void add_fb_to_free_list(struct vdec_vp8_inst *inst, void *fb)
{
	struct vdec_fb_node *node;

	if (fb) {
		node = list_first_entry(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
		node->fb = fb;
		list_move_tail(&node->list, &inst->fb_free_list);
	}
}

static int alloc_working_buf(struct vdec_vp8_inst *inst)
{
	int err;
	struct mtk_vcodec_mem *mem = &inst->working_buf;

	mem->size = VP8_WORKING_BUF_SZ;
	err = mtk_vcodec_mem_alloc(inst->ctx, mem);
	if (err) {
		mtk_vdec_err(inst->ctx, "Cannot allocate working buffer");
		return err;
	}

	inst->vsi->dec.working_buf_dma = (uint64_t)mem->dma_addr;
	return 0;
}

static void free_working_buf(struct vdec_vp8_inst *inst)
{
	struct mtk_vcodec_mem *mem = &inst->working_buf;

	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	inst->vsi->dec.working_buf_dma = 0;
}


/*
 * AP backend: the VPU firmware's job done here. The register program is the
 * vendor's own (its userspace VP8 driver for this block), with the firmware's
 * additions on top: separate chroma references and the compressed (UFO)
 * MT21C output every other decoder of this SoC writes. The hardware parses the
 * entropy-coded header itself; the AP reads it out field by field.
 */
static bool vp8_dec_ap = true;
module_param(vp8_dec_ap, bool, 0644);
MODULE_PARM_DESC(vp8_dec_ap, "VP8 decode: AP drives the hardware (1) or the VPU firmware (0)");

/* HWD: the VP8 parser. +4n consumes n bits, +0x80+4n reads an n-bit literal. */
#define VP8_HWD_PEEK		0x000
#define VP8_HWD_LITERAL		0x080
#define VP8_HWD_CTRL		0x0a4
#define VP8_HWD_PIC		0x0a8
#define VP8_HWD_PIC_CON		0x0ac
#define VP8_HWD_PROBS		0x0b0
#define VP8_HWD_START		0x0b8
#define VP8_HWD_PART_BASE	0x0c0
#define VP8_HWD_PART_SIZE	0x0e0
#define VP8_HWD_COEF_ADDR	0x100
#define VP8_HWD_COEF_DATA	0x104
#define VP8_HWD_CTX_ADDR	0x108
#define VP8_HWD_CTX_DATA	0x10c
#define VP8_HWD_BOOL1		0x110
#define VP8_HWD_BOOL2		0x114
#define VP8_HWD_MV_SIGN		0x120
#define VP8_HWD_PART_RST	0x144
#define VP8_HWD_COEF_UPD	0x148
#define VP8_HWD_MV_UPD		0x14c
#define VP8_HWD_VLD2		0x200

/* LD / HWB: the two barrel shifters, same layout. */
#define VP8_BS_FETCH		0x08c
#define VP8_BS_RPTR		0x0b0
#define VP8_BS_START		0x0b4
#define VP8_BS_END		0x0b8
#define VP8_BS_FETCH_STAT	0x0e8
#define VP8_BS_PROC_STAT	0x0f4
#define VP8_BS_SRST		0x108
#define VP8_BS_LIMIT		0x110
#define VP8_LD_DQ_ADDR		0x260
#define VP8_LD_DQ_DATA		0x264

#define VP8_CM_PIC_W		0x208
#define VP8_CM_PIC_H		0x20c
#define VP8_CM_OUT_EN		0x220
#define VP8_CM_OUT_Y		0x224
#define VP8_CM_OUT_C		0x228
#define VP8_CM_MB_W		0x22c
#define VP8_CM_LF_MODE		0x238
#define VP8_CM_OUT_EN2		0x250
#define VP8_CM_MB_W1		0x260
#define VP8_CM_MB_H1		0x264
#define VP8_CM_REF_Y		0x3e0
#define VP8_CM_ROW_MODE		0x57c
#define VP8_CM_RANGE_END	0x850
#define VP8_CM_RANGE_START	0x854
#define VP8_CM_RANGE_EN		0x858
#define VP8_CM_UFO_EN		0x920
#define VP8_CM_Y_SIZE		0x934
#define VP8_CM_VER		0x97c
#define VP8_CM_MB_W2		0x980
#define VP8_CM_WB0		0xa20
#define VP8_CM_WB1		0xa24
#define VP8_CM_UFO_MODE		0xa60
#define VP8_CM_UFO_Y_LEN	0xae8
#define VP8_CM_UFO_C_LEN	0xaec
#define VP8_CM_UFO_MB		0xaf0
#define VP8_CM_UFO_ON		0xb5c
#define VP8_CM_REF_C		0xb64
#define VP8_CM_UFO_Y_SZ		0xce4
#define VP8_CM_UFO_C_SZ		0xce8

#define VP8_AV_SIGN_BIAS	0x2d4
#define VP8_PP_LF		0x020
#define VP8_PP_LF_SEG		0x024
#define VP8_PP_LF_REF		0x028
#define VP8_PP_LF_MODE		0x02c

/* Probability set, the vendor's layout: ymode, uv mode, coefficients, mv. */
#define VP8_P_UV		4
#define VP8_P_COEF		7
#define VP8_P_MV		(VP8_P_COEF + 4 * 8 * 3 * 11)
#define VP8_P_SZ		(VP8_P_MV + 2 * 19)

/* Frame flags, the vendor's word; the low nibble is the version filter set. */
#define VP8F_COLOR		BIT(4)
#define VP8F_CLAMP		BIT(5)
#define VP8F_SEG		BIT(6)
#define VP8F_SEG_MAP		BIT(7)
#define VP8F_SEG_DATA		BIT(8)
#define VP8F_SEG_ABS		BIT(9)
#define VP8F_LF_UPD		BIT(10)
#define VP8F_LF_DELTA		BIT(11)
#define VP8F_GOLDEN		BIT(12)
#define VP8F_ALT		BIT(13)
#define VP8F_ENTROPY		BIT(15)
#define VP8F_LAST		BIT(16)
#define VP8F_SKIP		BIT(17)

enum { VP8_REF_LAST, VP8_REF_GOLDEN, VP8_REF_ALT };

struct vdec_vp8_ap {
	u8 prob[VP8_P_SZ];
	u8 saved[VP8_P_SZ];
	u32 flags;
	u32 prev_flags;
	u8 key;
	u8 show;
	u8 nparts;
	u8 nparts_log2;
	u8 q_index;
	s8 q_delta[5];
	s8 seg_q[4];
	s8 seg_lf[4];
	u8 seg_prob[3];
	s8 ref_lf[4];
	s8 mode_lf[4];
	u8 filter_type;
	u8 filter_level;
	u8 sharpness;
	u8 copy_gf;
	u8 copy_arf;
	u32 first_size;
	/* bitstream, as DMA addresses */
	u32 bs_start;
	u32 bs_end;
	u32 rd1;
	u32 rd2;
	u32 remain;
	bool have_key;
	struct vdec_fb *ref[3];
};

static const u8 vp8_dc_q[128] = {
	4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17, 17,
	18, 19, 20, 20, 21, 21, 22, 22, 23, 23, 24, 25, 25, 26, 27, 28,
	29, 30, 31, 32, 33, 34, 35, 36, 37, 37, 38, 39, 40, 41, 42, 43,
	44, 45, 46, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58,
	59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74,
	75, 76, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89,
	91, 93, 95, 96, 98, 100, 101, 102, 104, 106, 108, 110, 112, 114, 116, 118,
	122, 124, 126, 128, 130, 132, 134, 136, 138, 140, 143, 145, 148, 151, 154, 157,
};

static const u16 vp8_ac_q[128] = {
	4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
	20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35,
	36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51,
	52, 53, 54, 55, 56, 57, 58, 60, 62, 64, 66, 68, 70, 72, 74, 76,
	78, 80, 82, 84, 86, 88, 90, 92, 94, 96, 98, 100, 102, 104, 106, 108,
	110, 112, 114, 116, 119, 122, 125, 128, 131, 134, 137, 140, 143, 146, 149, 152,
	155, 158, 161, 164, 167, 170, 173, 177, 181, 185, 189, 193, 197, 201, 205, 209,
	213, 217, 221, 225, 229, 234, 239, 245, 249, 254, 259, 264, 269, 274, 279, 284,
};

static const u8 vp8_default_mv_prob[38] = {
	162, 128, 225, 146, 172, 147, 214, 39, 156, 128, 129, 132, 75, 145, 178, 206, 239, 254, 254,
	164, 128, 204, 170, 119, 235, 140, 230, 228, 128, 130, 130, 74, 148, 180, 203, 236, 254, 254,
};

static const u8 vp8_default_coef_prob[1056] = {
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	253, 136, 254, 255, 228, 219, 128, 128, 128, 128, 128,
	189, 129, 242, 255, 227, 213, 255, 219, 128, 128, 128,
	106, 126, 227, 252, 214, 209, 255, 255, 128, 128, 128,
	1, 98, 248, 255, 236, 226, 255, 255, 128, 128, 128,
	181, 133, 238, 254, 221, 234, 255, 154, 128, 128, 128,
	78, 134, 202, 247, 198, 180, 255, 219, 128, 128, 128,
	1, 185, 249, 255, 243, 255, 128, 128, 128, 128, 128,
	184, 150, 247, 255, 236, 224, 128, 128, 128, 128, 128,
	77, 110, 216, 255, 236, 230, 128, 128, 128, 128, 128,
	1, 101, 251, 255, 241, 255, 128, 128, 128, 128, 128,
	170, 139, 241, 252, 236, 209, 255, 255, 128, 128, 128,
	37, 116, 196, 243, 228, 255, 255, 255, 128, 128, 128,
	1, 204, 254, 255, 245, 255, 128, 128, 128, 128, 128,
	207, 160, 250, 255, 238, 128, 128, 128, 128, 128, 128,
	102, 103, 231, 255, 211, 171, 128, 128, 128, 128, 128,
	1, 152, 252, 255, 240, 255, 128, 128, 128, 128, 128,
	177, 135, 243, 255, 234, 225, 128, 128, 128, 128, 128,
	80, 129, 211, 255, 194, 224, 128, 128, 128, 128, 128,
	1, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	246, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	255, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	198, 35, 237, 223, 193, 187, 162, 160, 145, 155, 62,
	131, 45, 198, 221, 172, 176, 220, 157, 252, 221, 1,
	68, 47, 146, 208, 149, 167, 221, 162, 255, 223, 128,
	1, 149, 241, 255, 221, 224, 255, 255, 128, 128, 128,
	184, 141, 234, 253, 222, 220, 255, 199, 128, 128, 128,
	81, 99, 181, 242, 176, 190, 249, 202, 255, 255, 128,
	1, 129, 232, 253, 214, 197, 242, 196, 255, 255, 128,
	99, 121, 210, 250, 201, 198, 255, 202, 128, 128, 128,
	23, 91, 163, 242, 170, 187, 247, 210, 255, 255, 128,
	1, 200, 246, 255, 234, 255, 128, 128, 128, 128, 128,
	109, 178, 241, 255, 231, 245, 255, 255, 128, 128, 128,
	44, 130, 201, 253, 205, 192, 255, 255, 128, 128, 128,
	1, 132, 239, 251, 219, 209, 255, 165, 128, 128, 128,
	94, 136, 225, 251, 218, 190, 255, 255, 128, 128, 128,
	22, 100, 174, 245, 186, 161, 255, 199, 128, 128, 128,
	1, 182, 249, 255, 232, 235, 128, 128, 128, 128, 128,
	124, 143, 241, 255, 227, 234, 128, 128, 128, 128, 128,
	35, 77, 181, 251, 193, 211, 255, 205, 128, 128, 128,
	1, 157, 247, 255, 236, 231, 255, 255, 128, 128, 128,
	121, 141, 235, 255, 225, 227, 255, 255, 128, 128, 128,
	45, 99, 188, 251, 195, 217, 255, 224, 128, 128, 128,
	1, 1, 251, 255, 213, 255, 128, 128, 128, 128, 128,
	203, 1, 248, 255, 255, 128, 128, 128, 128, 128, 128,
	137, 1, 177, 255, 224, 255, 128, 128, 128, 128, 128,
	253, 9, 248, 251, 207, 208, 255, 192, 128, 128, 128,
	175, 13, 224, 243, 193, 185, 249, 198, 255, 255, 128,
	73, 17, 171, 221, 161, 179, 236, 167, 255, 234, 128,
	1, 95, 247, 253, 212, 183, 255, 255, 128, 128, 128,
	239, 90, 244, 250, 211, 209, 255, 255, 128, 128, 128,
	155, 77, 195, 248, 188, 195, 255, 255, 128, 128, 128,
	1, 24, 239, 251, 218, 219, 255, 205, 128, 128, 128,
	201, 51, 219, 255, 196, 186, 128, 128, 128, 128, 128,
	69, 46, 190, 239, 201, 218, 255, 228, 128, 128, 128,
	1, 191, 251, 255, 255, 128, 128, 128, 128, 128, 128,
	223, 165, 249, 255, 213, 255, 128, 128, 128, 128, 128,
	141, 124, 248, 255, 255, 128, 128, 128, 128, 128, 128,
	1, 16, 248, 255, 255, 128, 128, 128, 128, 128, 128,
	190, 36, 230, 255, 236, 255, 128, 128, 128, 128, 128,
	149, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	1, 226, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	247, 192, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	240, 128, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	1, 134, 252, 255, 255, 128, 128, 128, 128, 128, 128,
	213, 62, 250, 255, 255, 128, 128, 128, 128, 128, 128,
	55, 93, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128,
	202, 24, 213, 235, 186, 191, 220, 160, 240, 175, 255,
	126, 38, 182, 232, 169, 184, 228, 174, 255, 187, 128,
	61, 46, 138, 219, 151, 178, 240, 170, 255, 216, 128,
	1, 112, 230, 250, 199, 191, 247, 159, 255, 255, 128,
	166, 109, 228, 252, 211, 215, 255, 174, 128, 128, 128,
	39, 77, 162, 232, 172, 180, 245, 178, 255, 255, 128,
	1, 52, 220, 246, 198, 199, 249, 220, 255, 255, 128,
	124, 74, 191, 243, 183, 193, 250, 221, 255, 255, 128,
	24, 71, 130, 219, 154, 170, 243, 182, 255, 255, 128,
	1, 182, 225, 249, 219, 240, 255, 224, 128, 128, 128,
	149, 150, 226, 252, 216, 205, 255, 171, 128, 128, 128,
	28, 108, 170, 242, 183, 194, 254, 223, 255, 255, 128,
	1, 81, 230, 252, 204, 203, 255, 192, 128, 128, 128,
	123, 102, 209, 247, 188, 196, 255, 233, 128, 128, 128,
	20, 95, 153, 243, 164, 173, 255, 203, 128, 128, 128,
	1, 222, 248, 255, 216, 213, 128, 128, 128, 128, 128,
	168, 175, 246, 252, 235, 205, 255, 255, 128, 128, 128,
	47, 116, 215, 255, 211, 212, 255, 255, 128, 128, 128,
	1, 121, 236, 253, 212, 214, 255, 255, 128, 128, 128,
	141, 84, 213, 252, 201, 202, 255, 219, 128, 128, 128,
	42, 80, 160, 240, 162, 185, 255, 205, 128, 128, 128,
	1, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	244, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
	238, 1, 255, 128, 128, 128, 128, 128, 128, 128, 128,
};


static const u8 vp8_seg_q_bits[2] = { 7, 6 };


static u32 vp8_getbits(struct vdec_vp8_inst *inst, bool vld2, unsigned int n)
{
	void __iomem *b = inst->reg_base.hwd + (vld2 ? VP8_HWD_VLD2 : 0);
	u32 v = readl(b + VP8_HWD_PEEK);

	readl(b + ((n << 2) & 0x7c));
	return v >> (32 - n);
}

static u32 vp8_lit(struct vdec_vp8_inst *inst, unsigned int n)
{
	return readl(inst->reg_base.hwd + VP8_HWD_LITERAL + n * 4);
}

static s8 vp8_signed(struct vdec_vp8_inst *inst, unsigned int n)
{
	s8 v = vp8_lit(inst, n);

	return vp8_lit(inst, 1) ? -v : v;
}

static u32 vp8_swab(u32 v, unsigned int bytes)
{
	u32 r = 0;
	unsigned int i;

	for (i = 0; i < bytes; i++)
		r = r << 8 | ((v >> (8 * i)) & 0xff);
	return r;
}

static void vp8_ap_reset_vld(struct vdec_vp8_inst *inst, bool vld2)
{
	struct vdec_vp8_hw_reg_base *r = &inst->reg_base;
	void __iomem *bs = vld2 ? r->hwb : r->ld;

	mtk_vcodec_write_vdecsys(inst->ctx, VP8_RW_CKEN_SET, 0x1);
	writel(0x101, bs + VP8_BS_SRST);
	mtk_vcodec_write_vdecsys(inst->ctx, VP8_RW_CKEN_SET, 0x1);
	writel(readl(r->misc + VP8_RW_MISC_SRST) & ~1U, r->misc + VP8_RW_MISC_SRST);
	writel(0x1, r->misc + VP8_RW_MISC_SYS_SEL);
	writel(0x17f, r->misc + VP8_RW_MISC_SPEC_CON);
	/* The firmware's values: the vendor's leave the UFO unit powered down. */
	writel(0x31201100, r->misc + VP8_RW_MISC_FUNC_CON);
	writel(0x3b, r->misc + 0x178);
	writel(readl(r->cm + VP8_CM_UFO_EN) | 0x1000000, r->cm + VP8_CM_UFO_EN);
	writel(0, bs + VP8_BS_SRST);
	mtk_vcodec_write_vdecsys(inst->ctx, VP8_RW_DCM_CON, 0x1);
	writel(0x1, r->misc + VP8_RW_MISC_DCM_CON);
	writel(0x1, r->hwd + VP8_HWD_CTRL);
	writel(0x65ff10, r->misc + 0x160);
}

static bool vp8_ap_wait_fetch(struct vdec_vp8_inst *inst, bool vld2)
{
	void __iomem *bs = vld2 ? inst->reg_base.hwb : inst->reg_base.ld;
	void __iomem *ld = inst->reg_base.ld;
	unsigned int i;

	for (i = 0; !(readl(bs + VP8_BS_FETCH_STAT) & 1); i++)
		if (i >= 0x1000)
			return false;
	if (readl(ld + VP8_BS_PROC_STAT) & 0x8000)
		for (i = 0; i < 50000 && !(readl(ld + VP8_BS_PROC_STAT) & 1); i++)
			;
	return true;
}

static int vp8_ap_init_bs(struct vdec_vp8_inst *inst, bool vld2, u32 rd)
{
	struct vdec_vp8_ap *ap = inst->ap;
	void __iomem *bs = vld2 ? inst->reg_base.hwb : inst->reg_base.ld;
	void __iomem *ld = inst->reg_base.ld;
	unsigned int i;

	if (readl(ld + VP8_BS_PROC_STAT) & 0x8000)
		for (i = 0; i < 0x1000 && !(readl(ld + VP8_BS_PROC_STAT) & 1); i++)
			;
	writel(ap->bs_start >> 6, bs + VP8_BS_START);
	writel(ap->bs_end >> 6, bs + VP8_BS_END);
	for (i = 0; ; i++) {
		writel(rd, bs + VP8_BS_RPTR);
		writel(ap->bs_end, bs + VP8_BS_LIMIT);
		writel(0x100, bs + VP8_BS_SRST);
		writel(0, bs + VP8_BS_SRST);
		writel(0x100000, bs + VP8_BS_FETCH);
		if (vp8_ap_wait_fetch(inst, vld2))
			break;
		if (i == 4)
			return -ETIMEDOUT;
	}
	writel(0x800000, bs + VP8_BS_FETCH);
	/* The fetch is 16-byte aligned: drop the bytes ahead of the pointer. */
	for (i = rd & 0xf; i; i--)
		vp8_getbits(inst, vld2, 8);
	return 0;
}

static int vp8_ap_dec_reset(struct vdec_vp8_inst *inst)
{
	struct vdec_vp8_ap *ap = inst->ap;
	int ret;

	vp8_ap_reset_vld(inst, false);
	ret = vp8_ap_init_bs(inst, false, ap->rd1);
	if (ret)
		return ret;
	writel(1, inst->reg_base.hwd + VP8_HWD_PART_RST);
	writel(0, inst->reg_base.hwd + VP8_HWD_PART_RST);
	vp8_ap_reset_vld(inst, true);
	writel(ap->bs_start >> 6, inst->reg_base.hwb + VP8_BS_START);
	writel(ap->bs_end >> 6, inst->reg_base.hwb + VP8_BS_END);
	writel(1, inst->reg_base.misc + 0x004);
	return 0;
}

static void vp8_ap_flush_coef(struct vdec_vp8_inst *inst)
{
	void __iomem *hwd = inst->reg_base.hwd;
	const u8 *p = inst->ap->prob + VP8_P_COEF;
	unsigned int i;

	for (i = 0; i < 4 * 8 * 3; i++, p += 11) {
		writel(i * 4, hwd + VP8_HWD_COEF_ADDR);
		writel(get_unaligned_le32(p), hwd + VP8_HWD_COEF_DATA);
		writel(get_unaligned_le32(p + 4), hwd + VP8_HWD_COEF_DATA);
		writel(p[8] | p[9] << 8 | p[10] << 16, hwd + VP8_HWD_COEF_DATA);
	}
}

static void vp8_ap_load_coef(struct vdec_vp8_inst *inst)
{
	void __iomem *hwd = inst->reg_base.hwd;
	u8 *p = inst->ap->prob + VP8_P_COEF;
	unsigned int i;
	u32 v;

	for (i = 0; i < 4 * 8 * 3; i++, p += 11) {
		writel(i * 4, hwd + VP8_HWD_COEF_ADDR);
		put_unaligned_le32(readl(hwd + VP8_HWD_COEF_DATA), p);
		put_unaligned_le32(readl(hwd + VP8_HWD_COEF_DATA), p + 4);
		v = readl(hwd + VP8_HWD_COEF_DATA);
		p[8] = v;
		p[9] = v >> 8;
		p[10] = v >> 16;
	}
}

static u32 vp8_b3(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16;
}

static void vp8_ap_ctx_w(struct vdec_vp8_inst *inst, u32 addr, const u32 *v, int n)
{
	writel(addr, inst->reg_base.hwd + VP8_HWD_CTX_ADDR);
	while (n--)
		writel(*v++, inst->reg_base.hwd + VP8_HWD_CTX_DATA);
}

/* Index 0 is the segment tree; 4/8 the mode trees; 0xc-0x18 the two MV sets. */
static void vp8_ap_flush_ctx(struct vdec_vp8_inst *inst, bool cur)
{
	static const u32 d_mv0s[] = { 0x93ac92e1, 0x009c27d6 };
	static const u32 d_mv0l[] = { 0x4b848180, 0xefceb291, 0x0000fefe };
	static const u32 d_mv1s[] = { 0xeb77aacc, 0x00e4e68c };
	static const u32 d_mv1l[] = { 0x4a828280, 0xeccbb494, 0x0000fefe };
	void __iomem *hwd = inst->reg_base.hwd;
	const u8 *p = inst->ap->prob, *m = p + VP8_P_MV;
	u32 v[3];

	if (!cur) {
		writel(0x8080a2a4, hwd + VP8_HWD_MV_SIGN);
		vp8_ap_ctx_w(inst, 0xc, d_mv0s, 2);
		vp8_ap_ctx_w(inst, 0x10, d_mv0l, 3);
		vp8_ap_ctx_w(inst, 0x14, d_mv1s, 2);
		vp8_ap_ctx_w(inst, 0x18, d_mv1l, 3);
		return;
	}
	v[0] = get_unaligned_le32(p);
	vp8_ap_ctx_w(inst, 0x4, v, 1);
	v[0] = vp8_b3(p + VP8_P_UV);
	vp8_ap_ctx_w(inst, 0x8, v, 1);
	writel(m[19] | m[0] << 8 | m[20] << 16 | m[1] << 24, hwd + VP8_HWD_MV_SIGN);
	v[0] = get_unaligned_le32(m + 2);
	v[1] = vp8_b3(m + 6);
	vp8_ap_ctx_w(inst, 0xc, v, 2);
	v[0] = get_unaligned_le32(m + 9);
	v[1] = get_unaligned_le32(m + 13);
	v[2] = get_unaligned_le16(m + 17);
	vp8_ap_ctx_w(inst, 0x10, v, 3);
	v[0] = get_unaligned_le32(m + 21);
	v[1] = vp8_b3(m + 25);
	vp8_ap_ctx_w(inst, 0x14, v, 2);
	v[0] = get_unaligned_le32(m + 28);
	v[1] = get_unaligned_le32(m + 32);
	v[2] = get_unaligned_le16(m + 36);
	vp8_ap_ctx_w(inst, 0x18, v, 3);
}

static void vp8_ap_ctx_r(struct vdec_vp8_inst *inst, u32 addr, u8 *p, int n)
{
	u32 v;
	int i;

	writel(addr, inst->reg_base.hwd + VP8_HWD_CTX_ADDR);
	for (i = 0; i < n; i += 4) {
		v = readl(inst->reg_base.hwd + VP8_HWD_CTX_DATA);
		memcpy(p + i, &v, min(4, n - i));
	}
}

static void vp8_ap_load_ctx(struct vdec_vp8_inst *inst)
{
	u8 *p = inst->ap->prob, *m = p + VP8_P_MV;
	u32 v;

	vp8_ap_ctx_r(inst, 0x4, p, 4);
	vp8_ap_ctx_r(inst, 0x8, p + VP8_P_UV, 3);
	v = readl(inst->reg_base.hwd + VP8_HWD_MV_SIGN);
	m[19] = v;
	m[0] = v >> 8;
	m[20] = v >> 16;
	m[1] = v >> 24;
	vp8_ap_ctx_r(inst, 0xc, m + 2, 7);
	vp8_ap_ctx_r(inst, 0x10, m + 9, 10);
	vp8_ap_ctx_r(inst, 0x14, m + 21, 7);
	vp8_ap_ctx_r(inst, 0x18, m + 28, 10);
}

static void vp8_ap_hw_update(struct vdec_vp8_inst *inst, u32 reg)
{
	u32 v;

	writel(1, inst->reg_base.hwd + reg);
	if (readl_poll_timeout_atomic(inst->reg_base.hwd + reg, v, !v, 0, 20000))
		mtk_vdec_err(inst->ctx, "VP8 probability update %x stuck", reg);
}

static void vp8_ap_dequant(struct vdec_vp8_inst *inst)
{
	struct vdec_vp8_ap *ap = inst->ap;
	void __iomem *ld = inst->reg_base.ld;
	unsigned int s;

	for (s = 0; s < 4; s++) {
		int q = ap->q_index, y1dc, y2dc, y2ac, uvdc;

		if (ap->flags & VP8F_SEG)
			q = ap->flags & VP8F_SEG_ABS ? ap->seg_q[s] :
				clamp(q + ap->seg_q[s], 0, 127);
#define VP8Q(t, d) t[clamp(q + (d), 0, 127)]
		y1dc = VP8Q(vp8_dc_q, ap->q_delta[0]);
		y2dc = VP8Q(vp8_dc_q, ap->q_delta[1]) * 2;
		y2ac = VP8Q(vp8_ac_q, ap->q_delta[2]) * 155 / 100;
		if (y2ac < 8)
			y2ac = 8;
		uvdc = VP8Q(vp8_dc_q, ap->q_delta[3]);
		if (uvdc > 132)
			uvdc = 132;
		writel(s * 16, ld + VP8_LD_DQ_ADDR);
		writel(y2dc << 16 | y2ac, ld + VP8_LD_DQ_DATA);
		writel(s * 16 + 4, ld + VP8_LD_DQ_ADDR);
		writel(y1dc << 16 | vp8_ac_q[clamp(q, 0, 127)], ld + VP8_LD_DQ_DATA);
		writel(s * 16 + 8, ld + VP8_LD_DQ_ADDR);
		writel(uvdc << 16 | VP8Q(vp8_ac_q, ap->q_delta[4]), ld + VP8_LD_DQ_DATA);
#undef VP8Q
	}
}

static void vp8_ap_defaults(struct vdec_vp8_ap *ap)
{
	static const u8 ymode[4] = { 112, 86, 140, 37 };
	static const u8 uv[3] = { 162, 101, 204 };

	memcpy(ap->prob, ymode, 4);
	memcpy(ap->prob + VP8_P_UV, uv, 3);
	memcpy(ap->prob + VP8_P_COEF, vp8_default_coef_prob, sizeof(vp8_default_coef_prob));
	memcpy(ap->prob + VP8_P_MV, vp8_default_mv_prob, sizeof(vp8_default_mv_prob));
}

/* VP8_ParseFrameHeader: the uncompressed tag on the CPU, the rest in hardware. */
static int vp8_ap_parse(struct vdec_vp8_inst *inst, struct mtk_vcodec_mem *bs)
{
	struct vdec_vp8_ap *ap = inst->ap;
	struct vdec_vp8_hw_reg_base *r = &inst->reg_base;
	u32 tag, flags, hdr, w, h, i, j, v;
	static const u8 ver_cfg[4] = { 0x0, 0x6, 0x5, 0xf };

	tag = vp8_swab(vp8_getbits(inst, false, 24), 3);
	ap->key = !(tag & 1);
	ap->show = (tag >> 4) & 1;
	ap->first_size = tag >> 5;
	if (ap->remain < 3 || ap->remain - 3 < ap->first_size)
		return -EINVAL;
	ap->remain -= 3 + ap->first_size;
	flags = (ap->flags & ~0xfU) | ver_cfg[(tag >> 1) & 3];
	if (((tag >> 1) & 7) > 3)
		flags = (flags & ~0xfU);
	hdr = 3;
	if (ap->key) {
		if (vp8_getbits(inst, false, 24) != 0x9d012a)
			return -EINVAL;
		vp8_getbits(inst, false, 16);
		vp8_getbits(inst, false, 16);
		ap->remain -= 7;
		hdr = 10;
	}
	w = inst->vsi->pic.pic_w;
	h = inst->vsi->pic.pic_h;
	writel(((DIV_ROUND_UP(h, 16) - 1) & 0x3ff) << 16 |
	       ((DIV_ROUND_UP(w, 16) - 1) & 0x3ff), r->top + 0x68);
	writel(((tag >> 1) & 7) << 1 | ((ap->first_size + hdr) & 0x7ffff) << 8 |
	       (tag & 1), r->hwd + VP8_HWD_PIC);
	if (ap->key)
		vp8_ap_flush_ctx(inst, false);
	readl(r->hwd + VP8_HWD_BOOL1);
	ap->rd1 += hdr;
	ap->rd2 += hdr;

	if (ap->key) {
		if (vp8_lit(inst, 1))
			flags |= VP8F_COLOR;
		else
			flags &= ~VP8F_COLOR;
		if (vp8_lit(inst, 1))
			flags |= VP8F_CLAMP;
		else
			flags &= ~VP8F_CLAMP;
		vp8_ap_defaults(ap);
		ap->copy_gf = 0;
		ap->copy_arf = 0;
		memset(ap->seg_q, 0, sizeof(ap->seg_q));
		memset(ap->seg_lf, 0, sizeof(ap->seg_lf));
		memset(ap->ref_lf, 0, sizeof(ap->ref_lf));
		memset(ap->mode_lf, 0, sizeof(ap->mode_lf));
		if (flags & VP8F_COLOR)
			return -EINVAL;
		flags = (flags & ~(VP8F_SEG_ABS | VP8F_GOLDEN | VP8F_ALT)) |
			VP8F_GOLDEN | VP8F_ALT;
	}

	if (vp8_lit(inst, 1))
		flags |= VP8F_SEG;
	else
		flags &= ~VP8F_SEG;
	if (flags & VP8F_SEG) {
		flags = vp8_lit(inst, 1) ? flags | VP8F_SEG_MAP : flags & ~VP8F_SEG_MAP;
		flags = vp8_lit(inst, 1) ? flags | VP8F_SEG_DATA : flags & ~VP8F_SEG_DATA;
		if (flags & VP8F_SEG_DATA) {
			bool abs = vp8_lit(inst, 1);
			s8 *data[2] = { ap->seg_q, ap->seg_lf };

			for (i = 0; i < 2; i++)
				for (j = 0; j < 4; j++)
					data[i][j] = vp8_lit(inst, 1) ?
						vp8_signed(inst, vp8_seg_q_bits[i]) : 0;
			flags = abs ? flags | VP8F_SEG_ABS : flags & ~VP8F_SEG_ABS;
		} else {
			flags = (ap->prev_flags & VP8F_SEG_ABS) ? flags | VP8F_SEG_ABS :
				flags & ~VP8F_SEG_ABS;
		}
		if (flags & VP8F_SEG_MAP)
			for (i = 0; i < 3; i++)
				ap->seg_prob[i] = vp8_lit(inst, 1) ? vp8_lit(inst, 8) : 255;
		writel(0, r->hwd + VP8_HWD_CTX_ADDR);
		writel(ap->seg_prob[0] | ap->seg_prob[1] << 8 | ap->seg_prob[2] << 16,
		       r->hwd + VP8_HWD_CTX_DATA);
	}

	ap->filter_type = vp8_lit(inst, 1);
	ap->filter_level = vp8_lit(inst, 6);
	ap->sharpness = vp8_lit(inst, 3);
	flags &= ~(VP8F_LF_UPD | VP8F_LF_DELTA);
	if (vp8_lit(inst, 1))
		flags |= VP8F_LF_DELTA;
	if (flags & VP8F_LF_DELTA) {
		if (vp8_lit(inst, 1))
			flags |= VP8F_LF_UPD;
		if (flags & VP8F_LF_UPD) {
			for (i = 0; i < 4; i++)
				if (vp8_lit(inst, 1))
					ap->ref_lf[i] = vp8_signed(inst, 6);
			for (i = 0; i < 4; i++)
				if (vp8_lit(inst, 1))
					ap->mode_lf[i] = vp8_signed(inst, 6);
		}
	}

	/* The second barrel shifter takes the partition table after partition 1. */
	ap->rd1 += ap->first_size;
	ap->rd2 += ap->first_size;
	for (i = 0; vp8_ap_init_bs(inst, true, ap->rd2); i++) {
		if (i == 9)
			return -ETIMEDOUT;
		vp8_ap_reset_vld(inst, true);
	}
	ap->nparts_log2 = vp8_lit(inst, 2);
	ap->nparts = 1 << ap->nparts_log2;
	v = 3 * (ap->nparts - 1);
	if (ap->remain < v)
		return -EINVAL;
	ap->rd1 += v;
	ap->rd2 += v;
	ap->remain -= v;
	writel(ap->rd2, r->hwd + VP8_HWD_PART_BASE);
	for (i = 0; i < ap->nparts; i++) {
		if (i < ap->nparts - 1u) {
			v = vp8_swab(vp8_getbits(inst, true, 24), 3);
			writel(v, r->hwd + VP8_HWD_PART_SIZE + i * 4);
			writel(readl(r->hwd + VP8_HWD_PART_BASE + i * 4) + v,
			       r->hwd + VP8_HWD_PART_BASE + i * 4 + 4);
			if (ap->remain < v)
				return -EINVAL;
			ap->remain -= v;
		} else {
			writel(ap->remain, r->hwd + VP8_HWD_PART_SIZE + i * 4);
		}
	}
	writel(0x100, r->hwd + VP8_HWD_PART_RST);
	writel(0, r->hwd + VP8_HWD_PART_RST);
	readl(r->hwd + VP8_HWD_BOOL2);

	ap->q_index = vp8_lit(inst, 7);
	for (i = 0; i < 5; i++)
		ap->q_delta[i] = vp8_lit(inst, 1) ? vp8_signed(inst, 4) : 0;
	ap->flags = flags;
	vp8_ap_dequant(inst);

	if (!ap->key) {
		flags = vp8_lit(inst, 1) ? flags | VP8F_GOLDEN : flags & ~VP8F_GOLDEN;
		flags = vp8_lit(inst, 1) ? flags | VP8F_ALT : flags & ~VP8F_ALT;
		ap->copy_gf = 0;
		if (!(flags & VP8F_GOLDEN))
			ap->copy_gf = vp8_lit(inst, 2);
		ap->copy_arf = 0;
		if (!(flags & VP8F_ALT))
			ap->copy_arf = vp8_lit(inst, 2);
		v = vp8_lit(inst, 1);
		v |= vp8_lit(inst, 1) << 1;
		writel(v, r->av + VP8_AV_SIGN_BIAS);
	}
	flags = vp8_lit(inst, 1) ? flags | VP8F_ENTROPY : flags & ~VP8F_ENTROPY;
	if (!(flags & VP8F_ENTROPY))
		memcpy(ap->saved, ap->prob, sizeof(ap->saved));
	if (ap->key || vp8_lit(inst, 1))
		flags |= VP8F_LAST;
	else
		flags &= ~VP8F_LAST;
	vp8_ap_flush_coef(inst);
	vp8_ap_hw_update(inst, VP8_HWD_COEF_UPD);
	flags = vp8_lit(inst, 1) ? flags | VP8F_SKIP : flags & ~VP8F_SKIP;
	writel((flags >> 2 & 0x10) | (flags & VP8F_CLAMP) >> 5 |
	       (ap->nparts_log2 & 3) << 12 | (flags >> 1 & 0x10000) |
	       ((flags >> 6) & (flags >> 7) & 1) << 8, r->hwd + VP8_HWD_PIC_CON);
	if (ap->key) {
		if (flags & VP8F_SKIP)
			writel(vp8_lit(inst, 8), r->hwd + VP8_HWD_PROBS);
	} else {
		u32 skip = (flags & VP8F_SKIP) ? vp8_lit(inst, 8) : 0;

		v = vp8_lit(inst, 8);
		v |= vp8_lit(inst, 8) << 8;
		v |= vp8_lit(inst, 8) << 16;
		writel(skip | v << 8, r->hwd + VP8_HWD_PROBS);
		if (vp8_lit(inst, 1))
			for (i = 0; i < 4; i++)
				ap->prob[i] = vp8_lit(inst, 8);
		if (vp8_lit(inst, 1))
			for (i = 0; i < 3; i++)
				ap->prob[VP8_P_UV + i] = vp8_lit(inst, 8);
		vp8_ap_flush_ctx(inst, true);
		vp8_ap_hw_update(inst, VP8_HWD_MV_UPD);
	}
	ap->flags = flags;
	return 0;
}

static u32 vp8_ap_y(struct vdec_vp8_inst *inst, int i)
{
	struct vdec_fb *fb = inst->ap->ref[i] ?: inst->cur_fb;

	return fb->base_y.dma_addr;
}

static u32 vp8_ap_c(struct vdec_vp8_inst *inst, int i)
{
	struct vdec_fb *fb = inst->ap->ref[i] ?: inst->cur_fb;

	return fb->base_c.dma_addr;
}

/* VP8_DecStart, mode 0 without the VLD wrapper, plus the firmware's output. */
static void vp8_ap_start(struct vdec_vp8_inst *inst)
{
	struct vdec_vp8_ap *ap = inst->ap;
	struct vdec_vp8_hw_reg_base *r = &inst->reg_base;
	struct vdec_pic_info *pic = &inst->vsi->pic;
	u32 w = pic->pic_w, h = pic->pic_h, mbw = DIV_ROUND_UP(w, 16);
	u32 mbh = DIV_ROUND_UP(h, 16), flags = ap->flags, i, v;
	u32 y = inst->cur_fb->base_y.dma_addr, c = inst->cur_fb->base_c.dma_addr;
	u32 ylen = ALIGN(w, 64) * ALIGN(h, 64);

	writel(ALIGN(w, 16) & 0xfff0, r->cm + VP8_CM_PIC_W);
	writel(ALIGN(h, 16) & 0xfff0, r->cm + VP8_CM_PIC_H);
	readl(r->ld + 0x120);
	writel(mbw & 0x3ff, r->cm + VP8_CM_MB_W2);
	writel(((readl(r->cm + VP8_CM_VER) & 1) | (flags & 4) << 2 |
		(flags & 8) << 5) ^ 0x10, r->cm + VP8_CM_VER);
	writel(ylen, r->cm + VP8_CM_Y_SIZE);
	for (i = 0; i < 3; i++) {
		writel(vp8_ap_y(inst, i), r->cm + VP8_CM_REF_Y + i * 4);
		writel(vp8_ap_c(inst, i), r->cm + VP8_CM_REF_C + i * 4);
	}
	writel(1, r->cm + VP8_CM_OUT_EN);
	writel(1, r->cm + VP8_CM_OUT_EN2);
	writel(y >> 9, r->cm + VP8_CM_OUT_Y);
	writel(c >> 8, r->cm + VP8_CM_OUT_C);
	writel(mbw, r->cm + VP8_CM_MB_W);
	writel(mbw - 1, r->cm + VP8_CM_MB_W1);
	writel(mbh - 1, r->cm + VP8_CM_MB_H1);
	writel(0, r->cm + VP8_CM_ROW_MODE);
	writel(inst->working_buf.dma_addr, r->cm + VP8_CM_WB0);
	writel(inst->working_buf.dma_addr + 0xf000, r->cm + VP8_CM_WB1);
	writel(readl(r->misc + 0xf0) | 1, r->misc + 0xf0);
	if (ap->filter_level) {
		writel(ap->filter_type ? 2 : 3, r->cm + VP8_CM_LF_MODE);
		writel((ap->filter_type & 1) << 4 | (flags >> 3 & 0x100) |
		       !ap->key << 12 | (ap->sharpness & 7) << 16 | 1,
		       r->pp + VP8_PP_LF);
		for (i = 0, v = 0; i < 4; i++) {
			int l = ap->filter_level;

			if (flags & VP8F_SEG)
				l = flags & VP8F_SEG_ABS ? ap->seg_lf[i] :
					clamp(l + ap->seg_lf[i], 0, 63);
			v |= (l & 0xff) << (8 * i);
		}
		writel(v, r->pp + VP8_PP_LF_SEG);
		for (i = 0, v = 0; i < 4; i++)
			v |= (u8)ap->ref_lf[i] << (8 * i);
		writel(v, r->pp + VP8_PP_LF_REF);
		for (i = 0, v = 0; i < 4; i++)
			v |= (u8)ap->mode_lf[i] << (8 * i);
		writel(v, r->pp + VP8_PP_LF_MODE);
	}
	writel(max(y + pic->fb_sz[0], c + pic->fb_sz[1]) >> 4, r->cm + VP8_CM_RANGE_END);
	writel(min(y, c) >> 4, r->cm + VP8_CM_RANGE_START);
	writel(1, r->cm + VP8_CM_RANGE_EN);

	/* Compressed MT21C: each plane's block-length table follows it. */
	writel(0x11, r->cm + VP8_CM_UFO_MODE);
	writel(y + ylen, r->cm + VP8_CM_UFO_Y_LEN);
	writel(c + ylen / 2, r->cm + VP8_CM_UFO_C_LEN);
	writel((mbw - 1) << 16 | (mbh - 1), r->cm + VP8_CM_UFO_MB);
	writel(ylen, r->cm + VP8_CM_UFO_Y_SZ);
	writel(ylen / 2, r->cm + VP8_CM_UFO_C_SZ);
	writel(1, r->cm + VP8_CM_UFO_ON);

	writel((readl(r->top + 0x5c) & 0x9fffffff) | 0x20000000, r->top + 0x5c);
	writel((readl(r->cm + VP8_CM_OUT_EN) & 1) << 1 | 1, r->misc + 0x004);
	ap->prev_flags = flags;
	writel(1, r->hwd + VP8_HWD_START);
	writel(0, r->hwd + VP8_HWD_START);
}

static void vp8_ap_set_pic(struct vdec_vp8_inst *inst, u32 w, u32 h)
{
	struct vdec_pic_info *pic = &inst->vsi->pic;
	u32 y = ALIGN(w, 64) * ALIGN(h, 64);
	u32 ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;

	pic->pic_w = w;
	pic->pic_h = h;
	pic->buf_w = ALIGN(w, 16);
	pic->buf_h = ALIGN(h, 32);
	pic->fb_sz[0] = y + ytab;
	pic->fb_sz[1] = y / 2 + ((((ytab >> 1) | 0xf) + 0x80) & ~0x1fU);
	pic->cap_fourcc = V4L2_PIX_FMT_MT21C;
}

static bool vp8_ap_holds(struct vdec_vp8_ap *ap, struct vdec_fb *fb)
{
	return ap->ref[0] == fb || ap->ref[1] == fb || ap->ref[2] == fb;
}

static void vp8_ap_free_fb(struct vdec_vp8_inst *inst, struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	list_for_each_entry(node, &inst->fb_use_list, list) {
		if (node->fb == fb) {
			list_move_tail(&node->list, &inst->fb_free_list);
			return;
		}
	}
}

/* libvpx's swap_frame_buffers: ARF copy, then GF copy, then the refreshes. */
static void vp8_ap_finish(struct vdec_vp8_inst *inst)
{
	struct vdec_vp8_ap *ap = inst->ap;
	struct vdec_fb *old[3], *cur = inst->cur_fb;
	struct vdec_fb_node *node;
	int i;

	memcpy(old, ap->ref, sizeof(old));
	if (ap->key) {
		ap->ref[0] = ap->ref[1] = ap->ref[2] = cur;
	} else {
		if (ap->copy_arf == 1)
			ap->ref[VP8_REF_ALT] = ap->ref[VP8_REF_LAST];
		else if (ap->copy_arf == 2)
			ap->ref[VP8_REF_ALT] = ap->ref[VP8_REF_GOLDEN];
		if (ap->copy_gf == 1)
			ap->ref[VP8_REF_GOLDEN] = ap->ref[VP8_REF_LAST];
		else if (ap->copy_gf == 2)
			ap->ref[VP8_REF_GOLDEN] = ap->ref[VP8_REF_ALT];
		if (ap->flags & VP8F_GOLDEN)
			ap->ref[VP8_REF_GOLDEN] = cur;
		if (ap->flags & VP8F_ALT)
			ap->ref[VP8_REF_ALT] = cur;
		if (ap->flags & VP8F_LAST)
			ap->ref[VP8_REF_LAST] = cur;
	}

	if (vp8_ap_holds(ap, cur)) {
		node = list_first_entry(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
		node->fb = cur;
		list_move_tail(&node->list, &inst->fb_use_list);
	} else {
		add_fb_to_free_list(inst, cur);
	}
	for (i = 0; i < 3; i++) {
		if (!old[i] || vp8_ap_holds(ap, old[i]) ||
		    (i > 0 && old[0] == old[i]) || (i > 1 && old[1] == old[i]))
			continue;
		vp8_ap_free_fb(inst, old[i]);
	}
	if (ap->show) {
		node = list_first_entry(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
		node->fb = cur;
		list_move_tail(&node->list, &inst->fb_disp_list);
	}
}

static void vp8_ap_flush(struct vdec_vp8_inst *inst)
{
	struct vdec_vp8_ap *ap = inst->ap;

	move_fb_list_use_to_free(inst);
	memset(ap->ref, 0, sizeof(ap->ref));
	ap->have_key = false;
}

static int vp8_ap_decode(struct vdec_vp8_inst *inst, struct mtk_vcodec_mem *bs,
			 struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_vp8_ap *ap = inst->ap;
	const u8 *p = bs->va;
	u32 w, h;
	int err;

	*res_chg = false;
	if (bs->size < 3)
		return -EINVAL;
	if (!(p[0] & 1)) {
		if (bs->size < 10 || p[3] != 0x9d || p[4] != 0x01 || p[5] != 0x2a)
			return -EINVAL;
		w = (p[6] | p[7] << 8) & 0x3fff;
		h = (p[8] | p[9] << 8) & 0x3fff;
		if (!w || !h)
			return -EINVAL;
		if (w != inst->vsi->pic.pic_w || h != inst->vsi->pic.pic_h) {
			vp8_ap_set_pic(inst, w, h);
			*res_chg = true;
			add_fb_to_free_list(inst, fb);
			return 0;
		}
		ap->have_key = true;
	} else if (!ap->have_key) {
		add_fb_to_free_list(inst, fb);
		return 0;
	}
	if (!fb)
		return 0;

	inst->cur_fb = fb;
	ap->bs_start = bs->dma_addr;
	/* The fetcher reads ahead: the limit sits 1 KiB past the data. */
	ap->bs_end = bs->dma_addr + bs->size + 0x400;
	ap->rd1 = bs->dma_addr;
	ap->rd2 = bs->dma_addr;
	ap->remain = bs->size;

	err = vp8_ap_dec_reset(inst);
	if (!err) {
		write_hw_segmentation_data(inst);
		writel(0x10000, inst->reg_base.cm + VP8_HW_VLD_ADDR);
		err = vp8_ap_dec_reset(inst);
	}
	if (!err)
		err = vp8_ap_parse(inst, bs);
	if (err) {
		mtk_vdec_err(inst->ctx, "VP8 frame %u: header error %d", inst->frm_cnt, err);
		add_fb_to_free_list(inst, fb);
		return err;
	}
	vp8_ap_start(inst);
	if (mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, 0))
		mtk_vdec_err(inst->ctx, "VP8 frame %u: no done interrupt", inst->frm_cnt);

	if (vdec_regdump_due()) {
		pr_info("vdecdump vp8 frame %u bs %llx+%zx y %llx c %llx wb %llx flags %x show %u\n",
			inst->frm_cnt, (u64)bs->dma_addr, bs->size,
			(u64)fb->base_y.dma_addr, (u64)fb->base_c.dma_addr,
			(u64)inst->working_buf.dma_addr, ap->flags, ap->show);
		vdec_regdump_all(inst->ctx, "vp8");
	}

	if (ap->flags & VP8F_ENTROPY) {
		vp8_ap_load_coef(inst);
		if (!ap->key)
			vp8_ap_load_ctx(inst);
	} else {
		memcpy(ap->prob, ap->saved, sizeof(ap->prob));
	}
	read_hw_segmentation_data(inst);
	vp8_ap_finish(inst);
	inst->frm_cnt++;
	return 0;
}

static int vdec_vp8_ap_init(struct vdec_vp8_inst *inst)
{
	int err;

	inst->ap = kzalloc(sizeof(*inst->ap), GFP_KERNEL);
	inst->vsi = kzalloc(sizeof(*inst->vsi), GFP_KERNEL);
	if (!inst->ap || !inst->vsi) {
		err = -ENOMEM;
		goto err_free;
	}
	err = alloc_working_buf(inst);
	if (err)
		goto err_free;
	vp8_ap_defaults(inst->ap);
	inst->ctx->ap_driven = true;
	return 0;

err_free:
	kfree(inst->ap);
	kfree(inst->vsi);
	return err;
}

static int vdec_vp8_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_vp8_inst *inst;
	int err;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return  -ENOMEM;

	inst->ctx = ctx;

	if (vp8_dec_ap) {
		init_list(inst);
		get_hw_reg_base(inst);
		err = vdec_vp8_ap_init(inst);
		if (err)
			goto error_free_inst;
		ctx->drv_handle = inst;
		return 0;
	}

	inst->vpu.id = IPI_VDEC_VP8;
	inst->vpu.ctx = ctx;

	err = vpu_dec_init(&inst->vpu);
	if (err) {
		mtk_vdec_err(ctx, "vdec_vp8 init err=%d", err);
		goto error_free_inst;
	}

	inst->vsi = (struct vdec_vp8_vsi *)inst->vpu.vsi;
	init_list(inst);
	err = alloc_working_buf(inst);
	if (err)
		goto error_deinit;

	get_hw_reg_base(inst);
	mtk_vdec_debug(ctx, "VP8 Instance >> %p", inst);

	ctx->drv_handle = inst;
	return 0;

error_deinit:
	vpu_dec_deinit(&inst->vpu);
error_free_inst:
	kfree(inst);
	return err;
}

static int vdec_vp8_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			   struct vdec_fb *fb, bool *res_chg)
{
	struct vdec_vp8_inst *inst = (struct vdec_vp8_inst *)h_vdec;
	struct vdec_vp8_dec_info *dec = &inst->vsi->dec;
	struct vdec_vpu_inst *vpu = &inst->vpu;
	unsigned char *bs_va;
	unsigned int data;
	int err = 0;
	uint64_t y_fb_dma;
	uint64_t c_fb_dma;

	/* bs NULL means flush decoder */
	if (bs == NULL) {
		if (inst->ap) {
			vp8_ap_flush(inst);
			return 0;
		}
		move_fb_list_use_to_free(inst);
		return vpu_dec_reset(vpu);
	}
	if (inst->ap)
		return vp8_ap_decode(inst, bs, fb, res_chg);

	y_fb_dma = fb ? (u64)fb->base_y.dma_addr : 0;
	c_fb_dma = fb ? (u64)fb->base_c.dma_addr : 0;

	mtk_vdec_debug(inst->ctx, "+ [%d] FB y_dma=%llx c_dma=%llx fb=%p",
		       inst->frm_cnt, y_fb_dma, c_fb_dma, fb);

	inst->cur_fb = fb;
	dec->bs_dma = bs->dma_addr;
	dec->bs_sz = bs->size;
	dec->cur_y_fb_dma = y_fb_dma;
	dec->cur_c_fb_dma = c_fb_dma;

	mtk_vdec_debug(inst->ctx, "\n + FRAME[%d] +\n", inst->frm_cnt);

	write_hw_segmentation_data(inst);
	enable_hw_rw_function(inst);
	store_dec_table(inst);

	bs_va = (unsigned char *)bs->va;

	/* retrieve width/hight and scale info from header */
	data = (*(bs_va + 9) << 24) | (*(bs_va + 8) << 16) |
	       (*(bs_va + 7) << 8) | *(bs_va + 6);
	err = vpu_dec_start(vpu, &data, 1);
	if (err) {
		add_fb_to_free_list(inst, fb);
		if (dec->wait_key_frame) {
			mtk_vdec_debug(inst->ctx, "wait key frame !");
			return 0;
		}

		goto error;
	}

	if (dec->resolution_changed) {
		mtk_vdec_debug(inst->ctx, "- resolution_changed -");
		*res_chg = true;
		add_fb_to_free_list(inst, fb);
		return 0;
	}

	/* wait decoder done interrupt */
	mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
				     WAIT_INTR_TIMEOUT_MS, 0);

	if (vdec_regdump_due()) {
		pr_info("vdecdump vp8 frame %u bs %llx+%x y %llx c %llx wb %llx prev %llx show %u ld %u pic %ux%u buf %ux%u fb %x/%x\n",
			inst->frm_cnt, dec->bs_dma, dec->bs_sz, dec->cur_y_fb_dma,
			dec->cur_c_fb_dma, dec->working_buf_dma, dec->prev_y_dma,
			dec->show_frame, inst->vsi->load_data,
			inst->vsi->pic.pic_w, inst->vsi->pic.pic_h,
			inst->vsi->pic.buf_w, inst->vsi->pic.buf_h,
			inst->vsi->pic.fb_sz[0], inst->vsi->pic.fb_sz[1]);
		vdec_regdump_all(inst->ctx, "vp8");
	}

	if (inst->vsi->load_data)
		load_dec_table(inst);

	vp8_dec_finish(inst);
	read_hw_segmentation_data(inst);

	err = vpu_dec_end(vpu);
	if (err)
		goto error;

	mtk_vdec_debug(inst->ctx, "\n - FRAME[%d] - show=%d\n", inst->frm_cnt, dec->show_frame);
	inst->frm_cnt++;
	*res_chg = false;
	return 0;

error:
	mtk_vdec_err(inst->ctx, "\n - FRAME[%d] - err=%d\n", inst->frm_cnt, err);
	return err;
}

static void get_disp_fb(struct vdec_vp8_inst *inst, struct vdec_fb **out_fb)
{
	struct vdec_fb_node *node;
	struct vdec_fb *fb;

	node = list_first_entry_or_null(&inst->fb_disp_list,
					struct vdec_fb_node, list);
	if (node) {
		list_move_tail(&node->list, &inst->available_fb_node_list);
		fb = (struct vdec_fb *)node->fb;
		fb->status |= FB_ST_DISPLAY;
		mtk_vdec_debug(inst->ctx, "[FB] get disp fb %p st=%d", node->fb, fb->status);
	} else {
		fb = NULL;
		mtk_vdec_debug(inst->ctx, "[FB] there is no disp fb");
	}

	*out_fb = fb;
}

static void get_free_fb(struct vdec_vp8_inst *inst, struct vdec_fb **out_fb)
{
	struct vdec_fb_node *node;
	struct vdec_fb *fb;

	node = list_first_entry_or_null(&inst->fb_free_list,
					struct vdec_fb_node, list);
	if (node) {
		list_move_tail(&node->list, &inst->available_fb_node_list);
		fb = (struct vdec_fb *)node->fb;
		fb->status |= FB_ST_FREE;
		mtk_vdec_debug(inst->ctx, "[FB] get free fb %p st=%d", node->fb, fb->status);
	} else {
		fb = NULL;
		mtk_vdec_debug(inst->ctx, "[FB] there is no free fb");
	}

	*out_fb = fb;
}

static void get_crop_info(struct vdec_vp8_inst *inst, struct v4l2_rect *cr)
{
	cr->left = 0;
	cr->top = 0;
	cr->width = inst->vsi->pic.pic_w;
	cr->height = inst->vsi->pic.pic_h;
	mtk_vdec_debug(inst->ctx, "get crop info l=%d, t=%d, w=%d, h=%d",
		       cr->left, cr->top, cr->width, cr->height);
}

static int vdec_vp8_get_param(void *h_vdec, enum vdec_get_param_type type,
			      void *out)
{
	struct vdec_vp8_inst *inst = (struct vdec_vp8_inst *)h_vdec;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER:
		get_disp_fb(inst, out);
		break;

	case GET_PARAM_FREE_FRAME_BUFFER:
		get_free_fb(inst, out);
		break;

	case GET_PARAM_PIC_INFO:
		get_pic_info(inst, out);
		break;

	case GET_PARAM_CROP_INFO:
		get_crop_info(inst, out);
		break;

	case GET_PARAM_DPB_SIZE:
		*((unsigned int *)out) = VP8_DPB_SIZE;
		break;

	default:
		mtk_vdec_err(inst->ctx, "invalid get parameter type=%d", type);
		return -EINVAL;
	}

	return 0;
}

static void vdec_vp8_deinit(void *h_vdec)
{
	struct vdec_vp8_inst *inst = (struct vdec_vp8_inst *)h_vdec;

	if (inst->ap) {
		free_working_buf(inst);
		kfree(inst->ap);
		kfree(inst->vsi);
		kfree(inst);
		return;
	}
	vpu_dec_deinit(&inst->vpu);
	free_working_buf(inst);
	kfree(inst);
}

const struct vdec_common_if vdec_vp8_if = {
	.init		= vdec_vp8_init,
	.decode		= vdec_vp8_decode,
	.get_param	= vdec_vp8_get_param,
	.deinit		= vdec_vp8_deinit,
};
