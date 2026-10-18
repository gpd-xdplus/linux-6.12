// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Daniel Hsiao <daniel.hsiao@mediatek.com>
 *	Kai-Sean Yang <kai-sean.yang@mediatek.com>
 *	Tiffany Lin <tiffany.lin@mediatek.com>
 */

#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/syscalls.h>
#include <linux/delay.h>
#include <linux/time.h>

#include <linux/io.h>
#include <linux/moduleparam.h>
#include <linux/iopoll.h>
#include <linux/unaligned.h>
#include <media/v4l2-vp9.h>

#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_vpu_if.h"

#define VP9_MAX_SUPER_FRAMES_NUM 8
#define VP9_SUPER_FRAME_BS_SZ 64
#define MAX_VP9_DPB_SIZE	9

#define REFS_PER_FRAME 3
#define MAX_NUM_REF_FRAMES 8
#define VP9_MAX_FRM_BUF_NUM 9
#define VP9_MAX_FRM_BUF_NODE_NUM (VP9_MAX_FRM_BUF_NUM * 2)
#define VP9_SEG_ID_SZ 0x12000

/**
 * struct vp9_dram_buf - contains buffer info for vpu
 * @va : cpu address
 * @pa : iova address
 * @sz : buffer size
 * @padding : for 64 bytes alignment
 */
struct vp9_dram_buf {
	unsigned long va;
	unsigned long pa;
	unsigned int sz;
	unsigned int padding;
};

/**
 * struct vp9_fb_info - contains frame buffer info
 * @fb : frame buffer
 * @reserved : reserved field used by vpu
 */
struct vp9_fb_info {
	struct vdec_fb *fb;
	unsigned int reserved[32];
};

/**
 * struct vp9_ref_cnt_buf - contains reference buffer information
 * @buf : referenced frame buffer
 * @ref_cnt : referenced frame buffer's reference count.
 *	When reference count=0, remove it from reference list
 */
struct vp9_ref_cnt_buf {
	struct vp9_fb_info buf;
	unsigned int ref_cnt;
};

/**
 * struct vp9_ref_buf - contains current frame's reference buffer information
 * @buf : reference buffer
 * @idx : reference buffer index to frm_bufs
 * @reserved : reserved field used by vpu
 */
struct vp9_ref_buf {
	struct vp9_fb_info *buf;
	unsigned int idx;
	unsigned int reserved[6];
};

/**
 * struct vp9_sf_ref_fb - contains frame buffer info
 * @fb : super frame reference frame buffer
 * @used : this reference frame info entry is used
 * @padding : for 64 bytes size align
 */
struct vp9_sf_ref_fb {
	struct vdec_fb fb;
	int used;
	int padding;
};

/*
 * struct vdec_vp9_vsi - shared buffer between host and VPU firmware
 *	AP-W/R : AP is writer/reader on this item
 *	VPU-W/R: VPU is write/reader on this item
 * @sf_bs_buf : super frame backup buffer (AP-W, VPU-R)
 * @sf_ref_fb : record super frame reference buffer information
 *	(AP-R/W, VPU-R/W)
 * @sf_next_ref_fb_idx : next available super frame (AP-W, VPU-R)
 * @sf_frm_cnt : super frame count, filled by vpu (AP-R, VPU-W)
 * @sf_frm_offset : super frame offset, filled by vpu (AP-R, VPU-W)
 * @sf_frm_sz : super frame size, filled by vpu (AP-R, VPU-W)
 * @sf_frm_idx : current super frame (AP-R, VPU-W)
 * @sf_init : inform super frame info already parsed by vpu (AP-R, VPU-W)
 * @fb : capture buffer (AP-W, VPU-R)
 * @bs : bs buffer (AP-W, VPU-R)
 * @cur_fb : current show capture buffer (AP-R/W, VPU-R/W)
 * @pic_w : picture width (AP-R, VPU-W)
 * @pic_h : picture height (AP-R, VPU-W)
 * @buf_w : codec width (AP-R, VPU-W)
 * @buf_h : coded height (AP-R, VPU-W)
 * @buf_sz_y_bs : ufo compressed y plane size (AP-R, VPU-W)
 * @buf_sz_c_bs : ufo compressed cbcr plane size (AP-R, VPU-W)
 * @buf_len_sz_y : size used to store y plane ufo info (AP-R, VPU-W)
 * @buf_len_sz_c : size used to store cbcr plane ufo info (AP-R, VPU-W)

 * @profile : profile sparsed from vpu (AP-R, VPU-W)
 * @show_frame : [BIT(0)] display this frame or not (AP-R, VPU-W)
 *	[BIT(1)] reset segment data or not (AP-R, VPU-W)
 *	[BIT(2)] trig decoder hardware or not (AP-R, VPU-W)
 *	[BIT(3)] ask VPU to set bits(0~4) accordingly (AP-W, VPU-R)
 *	[BIT(4)] do not reset segment data before every frame (AP-R, VPU-W)
 * @show_existing_frame : inform this frame is show existing frame
 *	(AP-R, VPU-W)
 * @frm_to_show_idx : index to show frame (AP-R, VPU-W)

 * @refresh_frm_flags : indicate when frame need to refine reference count
 *	(AP-R, VPU-W)
 * @resolution_changed : resolution change in this frame (AP-R, VPU-W)

 * @frm_bufs : maintain reference buffer info (AP-R/W, VPU-R/W)
 * @ref_frm_map : maintain reference buffer map info (AP-R/W, VPU-R/W)
 * @new_fb_idx : index to frm_bufs array (AP-R, VPU-W)
 * @frm_num : decoded frame number, include sub-frame count (AP-R, VPU-W)
 * @mv_buf : motion vector working buffer (AP-W, VPU-R)
 * @frm_refs : maintain three reference buffer info (AP-R/W, VPU-R/W)
 * @seg_id_buf : segmentation map working buffer (AP-W, VPU-R)
 */
struct vdec_vp9_vsi {
	unsigned char sf_bs_buf[VP9_SUPER_FRAME_BS_SZ];
	struct vp9_sf_ref_fb sf_ref_fb[VP9_MAX_SUPER_FRAMES_NUM];
	int sf_next_ref_fb_idx;
	unsigned int sf_frm_cnt;
	unsigned int sf_frm_offset[VP9_MAX_SUPER_FRAMES_NUM];
	unsigned int sf_frm_sz[VP9_MAX_SUPER_FRAMES_NUM];
	unsigned int sf_frm_idx;
	unsigned int sf_init;
	struct vdec_fb fb;
	struct mtk_vcodec_mem bs;
	struct vdec_fb cur_fb;
	unsigned int pic_w;
	unsigned int pic_h;
	unsigned int buf_w;
	unsigned int buf_h;
	unsigned int buf_sz_y_bs;
	unsigned int buf_sz_c_bs;
	unsigned int buf_len_sz_y;
	unsigned int buf_len_sz_c;
	unsigned int profile;
	unsigned int show_frame;
	unsigned int show_existing_frame;
	unsigned int frm_to_show_idx;
	unsigned int refresh_frm_flags;
	unsigned int resolution_changed;

	struct vp9_ref_cnt_buf frm_bufs[VP9_MAX_FRM_BUF_NUM];
	int ref_frm_map[MAX_NUM_REF_FRAMES];
	unsigned int new_fb_idx;
	unsigned int frm_num;
	struct vp9_dram_buf mv_buf;

	struct vp9_ref_buf frm_refs[REFS_PER_FRAME];
	struct vp9_dram_buf seg_id_buf;

};

/*
 * struct vdec_vp9_inst - vp9 decode instance
 * @mv_buf : working buffer for mv
 * @seg_id_buf : working buffer for segmentation map
 * @dec_fb : vdec_fb node to link fb to different fb_xxx_list
 * @available_fb_node_list : current available vdec_fb node
 * @fb_use_list : current used or referenced vdec_fb
 * @fb_free_list : current available to free vdec_fb
 * @fb_disp_list : current available to display vdec_fb
 * @cur_fb : current frame buffer
 * @ctx : current decode context
 * @vpu : vpu instance information
 * @vsi : shared buffer between host and VPU firmware
 * @total_frm_cnt : total frame count, it do not include sub-frames in super
 *	    frame
 * @mem : instance memory information
 */
struct vp9_ap;

struct vdec_vp9_inst {
	struct mtk_vcodec_mem mv_buf;
	struct mtk_vcodec_mem seg_id_buf;

	struct vdec_fb_node dec_fb[VP9_MAX_FRM_BUF_NODE_NUM];
	struct list_head available_fb_node_list;
	struct list_head fb_use_list;
	struct list_head fb_free_list;
	struct list_head fb_disp_list;
	struct vdec_fb *cur_fb;
	struct mtk_vcodec_dec_ctx *ctx;
	struct vdec_vpu_inst vpu;
	struct vdec_vp9_vsi *vsi;
	unsigned int total_frm_cnt;
	struct mtk_vcodec_mem mem;
	struct vp9_adapt *adapt;
	struct vp9_ap *ap;
};

static bool vp9_is_sf_ref_fb(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	int i;
	struct vdec_vp9_vsi *vsi = inst->vsi;

	for (i = 0; i < ARRAY_SIZE(vsi->sf_ref_fb); i++) {
		if (fb == &vsi->sf_ref_fb[i].fb)
			return true;
	}
	return false;
}

static struct vdec_fb *vp9_rm_from_fb_use_list(struct vdec_vp9_inst
					*inst, void *addr)
{
	struct vdec_fb *fb = NULL;
	struct vdec_fb_node *node;

	list_for_each_entry(node, &inst->fb_use_list, list) {
		fb = (struct vdec_fb *)node->fb;
		if (fb->base_y.va == addr) {
			list_move_tail(&node->list,
				       &inst->available_fb_node_list);
			return fb;
		}
	}

	return NULL;
}

static void vp9_add_to_fb_free_list(struct vdec_vp9_inst *inst,
			     struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	if (fb) {
		node = list_first_entry_or_null(&inst->available_fb_node_list,
					struct vdec_fb_node, list);

		if (node) {
			node->fb = fb;
			list_move_tail(&node->list, &inst->fb_free_list);
		}
	} else {
		mtk_vdec_debug(inst->ctx, "No free fb node");
	}
}

static void vp9_free_sf_ref_fb(struct vdec_fb *fb)
{
	struct vp9_sf_ref_fb *sf_ref_fb =
		container_of(fb, struct vp9_sf_ref_fb, fb);

	sf_ref_fb->used = 0;
}

static void vp9_ref_cnt_fb(struct vdec_vp9_inst *inst, int *idx,
			   int new_idx)
{
	struct vdec_vp9_vsi *vsi = inst->vsi;
	int ref_idx = *idx;

	if (ref_idx >= 0 && vsi->frm_bufs[ref_idx].ref_cnt > 0) {
		vsi->frm_bufs[ref_idx].ref_cnt--;

		if (vsi->frm_bufs[ref_idx].ref_cnt == 0) {
			if (!vp9_is_sf_ref_fb(inst,
					      vsi->frm_bufs[ref_idx].buf.fb)) {
				struct vdec_fb *fb;

				fb = vp9_rm_from_fb_use_list(inst,
				     vsi->frm_bufs[ref_idx].buf.fb->base_y.va);
				vp9_add_to_fb_free_list(inst, fb);
			} else
				vp9_free_sf_ref_fb(
					vsi->frm_bufs[ref_idx].buf.fb);
		}
	}

	*idx = new_idx;
	vsi->frm_bufs[new_idx].ref_cnt++;
}

static void vp9_free_all_sf_ref_fb(struct vdec_vp9_inst *inst)
{
	int i;
	struct vdec_vp9_vsi *vsi = inst->vsi;

	for (i = 0; i < ARRAY_SIZE(vsi->sf_ref_fb); i++) {
		if (vsi->sf_ref_fb[i].fb.base_y.va) {
			mtk_vcodec_mem_free(inst->ctx,
				&vsi->sf_ref_fb[i].fb.base_y);
			mtk_vcodec_mem_free(inst->ctx,
				&vsi->sf_ref_fb[i].fb.base_c);
			vsi->sf_ref_fb[i].used = 0;
		}
	}
}

/* For each sub-frame except the last one, the driver will dynamically
 * allocate reference buffer by calling vp9_get_sf_ref_fb()
 * The last sub-frame will use the original fb provided by the
 * vp9_dec_decode() interface
 */
static int vp9_get_sf_ref_fb(struct vdec_vp9_inst *inst)
{
	int idx;
	struct mtk_vcodec_mem *mem_basy_y;
	struct mtk_vcodec_mem *mem_basy_c;
	struct vdec_vp9_vsi *vsi = inst->vsi;

	for (idx = 0;
		idx < ARRAY_SIZE(vsi->sf_ref_fb);
		idx++) {
		if (vsi->sf_ref_fb[idx].fb.base_y.va &&
		    vsi->sf_ref_fb[idx].used == 0) {
			return idx;
		}
	}

	for (idx = 0;
		idx < ARRAY_SIZE(vsi->sf_ref_fb);
		idx++) {
		if (vsi->sf_ref_fb[idx].fb.base_y.va == NULL)
			break;
	}

	if (idx == ARRAY_SIZE(vsi->sf_ref_fb)) {
		mtk_vdec_err(inst->ctx, "List Full");
		return -1;
	}

	mem_basy_y = &vsi->sf_ref_fb[idx].fb.base_y;
	mem_basy_y->size = vsi->buf_sz_y_bs +
		vsi->buf_len_sz_y;

	if (mtk_vcodec_mem_alloc(inst->ctx, mem_basy_y)) {
		mtk_vdec_err(inst->ctx, "Cannot allocate sf_ref_buf y_buf");
		return -1;
	}

	mem_basy_c = &vsi->sf_ref_fb[idx].fb.base_c;
	mem_basy_c->size = vsi->buf_sz_c_bs +
		vsi->buf_len_sz_c;

	if (mtk_vcodec_mem_alloc(inst->ctx, mem_basy_c)) {
		mtk_vdec_err(inst->ctx, "Cannot allocate sf_ref_fb c_buf");
		return -1;
	}
	vsi->sf_ref_fb[idx].used = 0;

	return idx;
}

static bool vp9_alloc_work_buf(struct vdec_vp9_inst *inst)
{
	struct vdec_vp9_vsi *vsi = inst->vsi;
	int result;
	struct mtk_vcodec_mem *mem;

	unsigned int max_pic_w;
	unsigned int max_pic_h;


	if (!(inst->ctx->dev->dec_capability &
		VCODEC_CAPABILITY_4K_DISABLED)) {
		max_pic_w = VCODEC_DEC_4K_CODED_WIDTH;
		max_pic_h = VCODEC_DEC_4K_CODED_HEIGHT;
	} else {
		max_pic_w = MTK_VDEC_MAX_W;
		max_pic_h = MTK_VDEC_MAX_H;
	}

	if ((vsi->pic_w > max_pic_w) ||
		(vsi->pic_h > max_pic_h)) {
		mtk_vdec_err(inst->ctx, "Invalid w/h %d/%d", vsi->pic_w, vsi->pic_h);
		return false;
	}

	mtk_vdec_debug(inst->ctx, "BUF CHG(%d): w/h/sb_w/sb_h=%d/%d/%d/%d",
		       vsi->resolution_changed, vsi->pic_w,
		       vsi->pic_h, vsi->buf_w, vsi->buf_h);

	mem = &inst->mv_buf;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	mem->size = ((vsi->buf_w / 64) *
		    (vsi->buf_h / 64) + 2) * 36 * 16;
	result = mtk_vcodec_mem_alloc(inst->ctx, mem);
	if (result) {
		mem->size = 0;
		mtk_vdec_err(inst->ctx, "Cannot allocate mv_buf");
		return false;
	}
	/* Set the va again */
	vsi->mv_buf.va = (unsigned long)mem->va;
	vsi->mv_buf.pa = (unsigned long)mem->dma_addr;
	vsi->mv_buf.sz = (unsigned int)mem->size;


	mem = &inst->seg_id_buf;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	mem->size = VP9_SEG_ID_SZ;
	result = mtk_vcodec_mem_alloc(inst->ctx, mem);
	if (result) {
		mem->size = 0;
		mtk_vdec_err(inst->ctx, "Cannot allocate seg_id_buf");
		return false;
	}
	/* Set the va again */
	vsi->seg_id_buf.va = (unsigned long)mem->va;
	vsi->seg_id_buf.pa = (unsigned long)mem->dma_addr;
	vsi->seg_id_buf.sz = (unsigned int)mem->size;


	vp9_free_all_sf_ref_fb(inst);
	vsi->sf_next_ref_fb_idx = vp9_get_sf_ref_fb(inst);

	return true;
}

static bool vp9_add_to_fb_disp_list(struct vdec_vp9_inst *inst,
			     struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	if (!fb) {
		mtk_vdec_err(inst->ctx, "fb == NULL");
		return false;
	}

	node = list_first_entry_or_null(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
	if (node) {
		node->fb = fb;
		list_move_tail(&node->list, &inst->fb_disp_list);
	} else {
		mtk_vdec_err(inst->ctx, "No available fb node");
		return false;
	}

	return true;
}

/* If any buffer updating is signaled it should be done here. */
static void vp9_swap_frm_bufs(struct vdec_vp9_inst *inst)
{
	struct vdec_vp9_vsi *vsi = inst->vsi;
	struct vp9_fb_info *frm_to_show;
	int ref_index = 0, mask;

	for (mask = vsi->refresh_frm_flags; mask; mask >>= 1) {
		if (mask & 1)
			vp9_ref_cnt_fb(inst, &vsi->ref_frm_map[ref_index],
				       vsi->new_fb_idx);
		++ref_index;
	}

	frm_to_show = &vsi->frm_bufs[vsi->new_fb_idx].buf;
	vsi->frm_bufs[vsi->new_fb_idx].ref_cnt--;

	if (frm_to_show->fb != inst->cur_fb) {
		/* This frame is show exist frame and no decode output
		 * copy frame data from frm_to_show to current CAPTURE
		 * buffer
		 */
		if ((frm_to_show->fb != NULL) &&
			(inst->cur_fb->base_y.size >=
			frm_to_show->fb->base_y.size) &&
			(inst->cur_fb->base_c.size >=
			frm_to_show->fb->base_c.size)) {
			memcpy((void *)inst->cur_fb->base_y.va,
				(void *)frm_to_show->fb->base_y.va,
				frm_to_show->fb->base_y.size);
			memcpy((void *)inst->cur_fb->base_c.va,
				(void *)frm_to_show->fb->base_c.va,
				frm_to_show->fb->base_c.size);
		} else {
			/* After resolution change case, current CAPTURE buffer
			 * may have less buffer size than frm_to_show buffer
			 * size
			 */
			if (frm_to_show->fb != NULL)
				mtk_vdec_err(inst->ctx,
					     "base_y.size=%zu, frm_to_show: base_y.size=%zu",
					     inst->cur_fb->base_y.size,
					     frm_to_show->fb->base_y.size);
		}
		if (!vp9_is_sf_ref_fb(inst, inst->cur_fb)) {
			if (vsi->show_frame & BIT(0))
				vp9_add_to_fb_disp_list(inst, inst->cur_fb);
		}
	} else {
		if (!vp9_is_sf_ref_fb(inst, inst->cur_fb)) {
			if (vsi->show_frame & BIT(0))
				vp9_add_to_fb_disp_list(inst, frm_to_show->fb);
		}
	}

	/* when ref_cnt ==0, move this fb to fb_free_list. v4l2 driver will
	 * clean fb_free_list
	 */
	if (vsi->frm_bufs[vsi->new_fb_idx].ref_cnt == 0) {
		if (!vp9_is_sf_ref_fb(
			inst, vsi->frm_bufs[vsi->new_fb_idx].buf.fb)) {
			struct vdec_fb *fb;

			fb = vp9_rm_from_fb_use_list(inst,
			vsi->frm_bufs[vsi->new_fb_idx].buf.fb->base_y.va);

			vp9_add_to_fb_free_list(inst, fb);
		} else {
			vp9_free_sf_ref_fb(
				vsi->frm_bufs[vsi->new_fb_idx].buf.fb);
		}
	}

	/* if this super frame and it is not last sub-frame, get next fb for
	 * sub-frame decode
	 */
	if (vsi->sf_frm_cnt > 0 && vsi->sf_frm_idx != vsi->sf_frm_cnt)
		vsi->sf_next_ref_fb_idx = vp9_get_sf_ref_fb(inst);
}

/*
 * Backward probability adaptation on the AP.
 *
 * Without error resilience or frame-parallel mode every frame ends with the
 * libvpx adaptation pass. The firmware does it on the VPU, reading 3168
 * symbol counters one MMIO word at a time: about 11 ms per frame, more than
 * a 60 fps stream allows. Here the AP reads the counters and adapts with the
 * v4l2-vp9 helpers; the firmware is told the frame was frame-parallel, so it
 * skips its pass and stores the unadapted context, which the AP then
 * overwrites with the adapted fields. The VPU's TCM is out of reach (its
 * clock only runs inside an IPI), so everything goes through the context
 * copy in DRAM.
 *
 * The firmware instance keeps libvpx's VP9_COMMON fields past the shared vsi,
 * and FRAME_CONTEXT / FRAME_COUNTS in libvpx layout.
 */
#define VP9_FW_FRAME_TYPE	0x9c4
#define VP9_FW_ERROR_RES	0x9f0
#define VP9_FW_INTRA_ONLY	0x9f8
#define VP9_FW_FRAME_PARALLEL	0xa00
#define VP9_FW_REFRESH_CTX	0xa04
#define VP9_FW_CTX_IDX		0xa08
#define VP9_FW_ALLOW_HP		0xa0c
#define VP9_FW_INTERP_FILTER	0xa10
#define VP9_FW_FRAME_CTXS	0xad8
#define VP9_FW_COUNTS		0x2ab4
#define VP9_FW_TX_MODE		0x5e4c
#define VP9_FW_LAST_FRAME_TYPE	0x5e50

/* Symbol counters: four index/data pairs in the VDEC_HWG window. */
#define VP9_CNT_BANK(n)		(0x1b0 + 8 * (n))
#define VP9_RAW_SZ		0x3880

struct vp9_fw_fc {
	u8 y_mode[4][9];
	u8 uv_mode[10][9];
	u8 partition[16][3];
	u8 coef[4][2][2][6][6][3];
	u8 interp_filter[4][2];
	u8 inter_mode[7][3];
	u8 intra_inter[4];
	u8 comp_inter[5];
	u8 single_ref[5][2];
	u8 comp_ref[5];
	/* older libvpx order: largest transform first */
	u8 tx32[2][3];
	u8 tx16[2][2];
	u8 tx8[2][1];
	u8 skip[3];
	u8 mv_joint[3];
	struct {
		u8 sign;
		u8 classes[10];
		u8 class0;
		u8 bits[10];
		u8 class0_fp[2][3];
		u8 fp[3];
		u8 class0_hp;
		u8 hp;
	} mv[2];
} __packed;
static_assert(offsetof(struct vp9_fw_fc, inter_mode) == 0x776);
static_assert(offsetof(struct vp9_fw_fc, tx8) == 0x7ad);
static_assert(offsetof(struct vp9_fw_fc, mv[1].class0_fp) == 0x7ec);
static_assert(sizeof(struct vp9_fw_fc) == 0x7f7);

struct vp9_fw_counts {
	u32 y_mode[4][10];
	u32 uv_mode[10][10];
	u32 partition[16][4];
	u32 coef[4][2][2][6][6][4];
	u32 eob_branch[4][2][2][6][6];
	u32 interp_filter[4][3];
	u32 inter_mode[7][4];
	u32 intra_inter[4][2];
	u32 comp_inter[5][2];
	u32 single_ref[5][2][2];
	u32 comp_ref[5][2];
	u32 tx32[2][4];
	u32 tx16[2][3];
	u32 tx8[2][2];
	u32 skip[3][2];
	u32 mv_joint[4];
	struct {
		u32 sign[2];
		u32 classes[11];
		u32 class0[2];
		u32 bits[10][2];
		u32 class0_fp[2][4];
		u32 fp[4];
		u32 class0_hp[2];
		u32 hp[2];
	} mv[2];
};
static_assert(offsetof(struct vp9_fw_counts, eob_branch) == 0x2730);
static_assert(offsetof(struct vp9_fw_counts, intra_inter) == 0x30d0);
static_assert(offsetof(struct vp9_fw_counts, skip) == 0x31d8);
static_assert(offsetof(struct vp9_fw_counts, mv[1]) == 0x32cc);

struct vp9_adapt {
	u32 raw[VP9_RAW_SZ / 4];
	struct vp9_fw_counts cnt;
	struct vp9_fw_fc pre, out;
	struct v4l2_vp9_frame_context v;
	struct v4l2_vp9_frame_symbol_counts sc;
	u32 tx16[2][4], eob[4][2][2][6][6][2];
	u32 sign[2][2], classes[2][11], class0[2][2], bits[2][10][2];
	u32 class0_fp[2][2][4], fp[2][4], class0_hp[2][2], hp[2][2];
	/* compare mode: the firmware's results */
	struct vp9_fw_counts fw_cnt;
	struct vp9_fw_fc fw_out;
	bool intra, tx_select, switchable, allow_hp;
};

/* 0: the firmware adapts; 1: the AP adapts; 2: both, the AP's result checked */
static int vp9_ap_adapt = 1;
module_param(vp9_ap_adapt, int, 0644);
MODULE_PARM_DESC(vp9_ap_adapt, "VP9 probability adaptation: 0 firmware, 1 AP, 2 compare");

static u32 vp9_fw_rd(struct vdec_vp9_inst *inst, unsigned int off)
{
	return readl((void __iomem *)inst->vsi + off);
}

static void vp9_fw_wr(struct vdec_vp9_inst *inst, unsigned int off, u32 v)
{
	writel(v, (void __iomem *)inst->vsi + off);
}

static void __iomem *vp9_fw_frame_ctx(struct vdec_vp9_inst *inst)
{
	return (void __iomem *)inst->vsi + VP9_FW_FRAME_CTXS +
	       vp9_fw_rd(inst, VP9_FW_CTX_IDX) * sizeof(struct vp9_fw_fc);
}

static void vp9_read_counters(struct vdec_vp9_inst *inst, u32 *raw)
{
	static const struct { u16 off, n; } bank[4] = {
		{ 0x0000, 0x240 }, { 0x1000, 0x400 }, { 0x2000, 0x400 }, { 0x3000, 0x220 },
	};
	void __iomem *hwg = inst->ctx->dev->reg_base[VDEC_HWG];
	unsigned int b, i;

	for (b = 0; b < 4; b++) {
		void __iomem *idx = hwg + VP9_CNT_BANK(b);
		u32 *dst = raw + bank[b].off / 4;

		for (i = 0; i < bank[b].n; i++) {
			writel_relaxed(i, idx);
			dst[i] = readl_relaxed(idx + 4);
		}
	}
}

/* The firmware's unpacking of the counter banks into FRAME_COUNTS. */
static void vp9_unpack_counts(const u32 *raw, struct vp9_fw_counts *c)
{
	const u8 *rb = (const u8 *)raw;
	const u8 *mv = rb + 0x3640;
	unsigned int t, p, r, b, x, n, i = 0;

	for (t = 0; t < 4; t++)
		for (p = 0; p < 2; p++)
			for (r = 0; r < 2; r++)
				for (b = 0; b < 6; b++)
					for (x = 0; x < (b ? 6 : 3); x++) {
						c->eob_branch[t][p][r][b][x] = raw[i];
						if (!b && x == 2)
							i += 2;
						else if (b == 5 && x == 5)
							i += 3;
						else
							i++;
					}

	i = 0x1000 / 4;
	for (t = 0; t < 4; t++)
		for (p = 0; p < 2; p++)
			for (r = 0; r < 2; r++)
				for (b = 0; b < 6; b++)
					for (x = 0; x < (b ? 6 : 3); x++)
						for (n = 0; n < 4; n++)
							c->coef[t][p][r][b][x][n] = raw[i++];

	memcpy(c->intra_inter, rb + 0x3100, sizeof(c->intra_inter));
	memcpy(c->comp_inter, rb + 0x3120, sizeof(c->comp_inter));
	memcpy(c->comp_ref, rb + 0x3150, sizeof(c->comp_ref));
	memcpy(c->single_ref, rb + 0x3180, sizeof(c->single_ref));
	memcpy(c->inter_mode, rb + 0x31d0, sizeof(c->inter_mode));
	for (i = 0; i < 4; i++)
		memcpy(c->y_mode[i], rb + 0x3240 + i * 0x30, sizeof(c->y_mode[i]));
	memcpy(c->uv_mode, rb + 0x3300, sizeof(c->uv_mode));
	memcpy(c->partition, rb + 0x3490, sizeof(c->partition));
	for (i = 0; i < 4; i++)
		memcpy(c->interp_filter[i], rb + 0x3590 + i * 0x10, sizeof(c->interp_filter[i]));
	memcpy(c->tx8, rb + 0x35d0, sizeof(c->tx8));
	for (i = 0; i < 2; i++)
		memcpy(c->tx16[i], rb + 0x35e0 + i * 0x10, sizeof(c->tx16[i]));
	memcpy(c->tx32, rb + 0x3600, sizeof(c->tx32));
	for (i = 0; i < 3; i++)
		memcpy(c->skip[i], rb + 0x3620 + i * 0x10, sizeof(c->skip[i]));
	memcpy(c->mv_joint, mv + 0x10, sizeof(c->mv_joint));
	for (i = 0; i < 2; i++, mv += 0xe0) {
		memcpy(c->mv[i].sign, mv + 0x20, sizeof(c->mv[i].sign));
		memcpy(c->mv[i].class0, mv + 0x28, sizeof(c->mv[i].class0));
		memcpy(c->mv[i].classes, mv + 0x30, sizeof(c->mv[i].classes));
		memcpy(c->mv[i].bits, mv + 0x60, sizeof(c->mv[i].bits));
		memcpy(c->mv[i].class0_fp, mv + 0xc0, sizeof(c->mv[i].class0_fp));
		memcpy(c->mv[i].fp, mv + 0xe0, sizeof(c->mv[i].fp));
		memcpy(c->mv[i].class0_hp, mv + 0xf0, sizeof(c->mv[i].class0_hp));
		memcpy(c->mv[i].hp, mv + 0xf8, sizeof(c->mv[i].hp));
	}
}

static void vp9_fc_to_v4l2(const struct vp9_fw_fc *f, struct v4l2_vp9_frame_context *v)
{
	unsigned int i;

	memcpy(v->tx8, f->tx8, sizeof(v->tx8));
	memcpy(v->tx16, f->tx16, sizeof(v->tx16));
	memcpy(v->tx32, f->tx32, sizeof(v->tx32));
	memcpy(v->coef, f->coef, sizeof(v->coef));
	memcpy(v->skip, f->skip, sizeof(v->skip));
	memcpy(v->inter_mode, f->inter_mode, sizeof(v->inter_mode));
	memcpy(v->interp_filter, f->interp_filter, sizeof(v->interp_filter));
	memcpy(v->is_inter, f->intra_inter, sizeof(v->is_inter));
	memcpy(v->comp_mode, f->comp_inter, sizeof(v->comp_mode));
	memcpy(v->single_ref, f->single_ref, sizeof(v->single_ref));
	memcpy(v->comp_ref, f->comp_ref, sizeof(v->comp_ref));
	memcpy(v->y_mode, f->y_mode, sizeof(v->y_mode));
	memcpy(v->uv_mode, f->uv_mode, sizeof(v->uv_mode));
	memcpy(v->partition, f->partition, sizeof(v->partition));
	memcpy(v->mv.joint, f->mv_joint, sizeof(v->mv.joint));
	for (i = 0; i < 2; i++) {
		v->mv.sign[i] = f->mv[i].sign;
		memcpy(v->mv.classes[i], f->mv[i].classes, sizeof(v->mv.classes[i]));
		v->mv.class0_bit[i] = f->mv[i].class0;
		memcpy(v->mv.bits[i], f->mv[i].bits, sizeof(v->mv.bits[i]));
		memcpy(v->mv.class0_fr[i], f->mv[i].class0_fp, sizeof(v->mv.class0_fr[i]));
		memcpy(v->mv.fr[i], f->mv[i].fp, sizeof(v->mv.fr[i]));
		v->mv.class0_hp[i] = f->mv[i].class0_hp;
		v->mv.hp[i] = f->mv[i].hp;
	}
}

/* Copies back only what libvpx adapts; the rest keeps this frame's probs. */
static void vp9_v4l2_to_fc(const struct v4l2_vp9_frame_context *v, struct vp9_fw_fc *f,
			   bool intra, bool tx_select, bool switchable, bool allow_hp)
{
	unsigned int i;

	memcpy(f->coef, v->coef, sizeof(f->coef));
	if (intra)
		return;
	if (tx_select) {
		memcpy(f->tx8, v->tx8, sizeof(f->tx8));
		memcpy(f->tx16, v->tx16, sizeof(f->tx16));
		memcpy(f->tx32, v->tx32, sizeof(f->tx32));
	}
	if (switchable)
		memcpy(f->interp_filter, v->interp_filter, sizeof(f->interp_filter));
	memcpy(f->skip, v->skip, sizeof(f->skip));
	memcpy(f->inter_mode, v->inter_mode, sizeof(f->inter_mode));
	memcpy(f->intra_inter, v->is_inter, sizeof(f->intra_inter));
	memcpy(f->comp_inter, v->comp_mode, sizeof(f->comp_inter));
	memcpy(f->single_ref, v->single_ref, sizeof(f->single_ref));
	memcpy(f->comp_ref, v->comp_ref, sizeof(f->comp_ref));
	memcpy(f->y_mode, v->y_mode, sizeof(f->y_mode));
	memcpy(f->uv_mode, v->uv_mode, sizeof(f->uv_mode));
	memcpy(f->partition, v->partition, sizeof(f->partition));
	memcpy(f->mv_joint, v->mv.joint, sizeof(f->mv_joint));
	for (i = 0; i < 2; i++) {
		f->mv[i].sign = v->mv.sign[i];
		memcpy(f->mv[i].classes, v->mv.classes[i], sizeof(f->mv[i].classes));
		f->mv[i].class0 = v->mv.class0_bit[i];
		memcpy(f->mv[i].bits, v->mv.bits[i], sizeof(f->mv[i].bits));
		memcpy(f->mv[i].class0_fp, v->mv.class0_fr[i], sizeof(f->mv[i].class0_fp));
		memcpy(f->mv[i].fp, v->mv.fr[i], sizeof(f->mv[i].fp));
		if (allow_hp) {
			f->mv[i].class0_hp = v->mv.class0_hp[i];
			f->mv[i].hp = v->mv.hp[i];
		}
	}
}

static void vp9_adapt_probs(struct vp9_adapt *a, bool after_key)
{
	bool intra = a->intra, tx_select = a->tx_select;
	bool switchable = a->switchable, allow_hp = a->allow_hp;
	struct vp9_fw_counts *c = &a->cnt;
	struct v4l2_vp9_frame_symbol_counts *sc = &a->sc;
	unsigned int t, p, r, b, x;

	for (t = 0; t < 2; t++) {
		memcpy(a->tx16[t], c->tx16[t], sizeof(c->tx16[t]));
		a->tx16[t][3] = 0;
		memcpy(a->sign[t], c->mv[t].sign, sizeof(a->sign[t]));
		memcpy(a->classes[t], c->mv[t].classes, sizeof(a->classes[t]));
		memcpy(a->class0[t], c->mv[t].class0, sizeof(a->class0[t]));
		memcpy(a->bits[t], c->mv[t].bits, sizeof(a->bits[t]));
		memcpy(a->class0_fp[t], c->mv[t].class0_fp, sizeof(a->class0_fp[t]));
		memcpy(a->fp[t], c->mv[t].fp, sizeof(a->fp[t]));
		memcpy(a->class0_hp[t], c->mv[t].class0_hp, sizeof(a->class0_hp[t]));
		memcpy(a->hp[t], c->mv[t].hp, sizeof(a->hp[t]));
	}
	sc->partition = &c->partition;
	sc->skip = &c->skip;
	sc->intra_inter = &c->intra_inter;
	sc->tx32p = &c->tx32;
	sc->tx16p = &a->tx16;
	sc->tx8p = &c->tx8;
	sc->y_mode = &c->y_mode;
	sc->uv_mode = &c->uv_mode;
	sc->comp = &c->comp_inter;
	sc->comp_ref = &c->comp_ref;
	sc->single_ref = &c->single_ref;
	sc->mv_mode = &c->inter_mode;
	sc->filter = &c->interp_filter;
	sc->mv_joint = &c->mv_joint;
	sc->sign = &a->sign;
	sc->classes = &a->classes;
	sc->class0 = &a->class0;
	sc->bits = &a->bits;
	sc->class0_fp = &a->class0_fp;
	sc->fp = &a->fp;
	sc->class0_hp = &a->class0_hp;
	sc->hp = &a->hp;
	for (t = 0; t < 4; t++)
		for (p = 0; p < 2; p++)
			for (r = 0; r < 2; r++)
				for (b = 0; b < 6; b++)
					for (x = 0; x < 6; x++) {
						u32 *e = a->eob[t][p][r][b][x];

						e[0] = c->eob_branch[t][p][r][b][x];
						e[1] = c->coef[t][p][r][b][x][3];
						sc->coeff[t][p][r][b][x] = (u32 (*)[3])c->coef[t][p][r][b][x];
						sc->eob[t][p][r][b][x][0] = &e[0];
						sc->eob[t][p][r][b][x][1] = &e[1];
					}

	vp9_fc_to_v4l2(&a->pre, &a->v);
	v4l2_vp9_adapt_coef_probs(&a->v, sc, after_key, intra);
	if (!intra)
		v4l2_vp9_adapt_noncoef_probs(&a->v, sc, V4L2_VP9_REFERENCE_MODE_SELECT,
					     switchable ? V4L2_VP9_INTERP_FILTER_SWITCHABLE : 0,
					     tx_select ? V4L2_VP9_TX_MODE_SELECT : 0,
					     allow_hp ? V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV : 0);
}

/*
 * Before DEC_END: decide whether this frame adapts, and if so do it here.
 * Returns true when the firmware's own pass was turned off for this frame.
 */
static bool vp9_ap_adapt_begin(struct vdec_vp9_inst *inst, bool *adapted)
{
	struct vp9_adapt *a = inst->adapt;
	bool intra, refresh;

	*adapted = false;
	if (!vp9_ap_adapt || !a || vp9_fw_rd(inst, VP9_FW_ERROR_RES) ||
	    vp9_fw_rd(inst, VP9_FW_FRAME_PARALLEL))
		return false;
	refresh = vp9_fw_rd(inst, VP9_FW_REFRESH_CTX);
	/* An adapted context that is not stored is never used. */
	if (!refresh && vp9_ap_adapt == 1) {
		vp9_fw_wr(inst, VP9_FW_FRAME_PARALLEL, 1);
		return true;
	}

	intra = !vp9_fw_rd(inst, VP9_FW_FRAME_TYPE) || vp9_fw_rd(inst, VP9_FW_INTRA_ONLY);
	a->intra = intra;
	a->tx_select = vp9_fw_rd(inst, VP9_FW_TX_MODE) == V4L2_VP9_TX_MODE_SELECT;
	a->switchable = vp9_fw_rd(inst, VP9_FW_INTERP_FILTER) == V4L2_VP9_INTERP_FILTER_SWITCHABLE;
	a->allow_hp = vp9_fw_rd(inst, VP9_FW_ALLOW_HP);
	vp9_read_counters(inst, a->raw);
	vp9_unpack_counts(a->raw, &a->cnt);
	memcpy_fromio(&a->pre, vp9_fw_frame_ctx(inst), sizeof(a->pre));
	vp9_adapt_probs(a, !intra && !vp9_fw_rd(inst, VP9_FW_LAST_FRAME_TYPE));
	*adapted = refresh;
	if (vp9_ap_adapt != 1)
		return false;
	vp9_fw_wr(inst, VP9_FW_FRAME_PARALLEL, 1);
	return true;
}

/* After DEC_END: store the AP's result, or compare it with the firmware's. */
static void vp9_ap_adapt_end(struct vdec_vp9_inst *inst, bool fw_off, bool adapted)
{
	struct vp9_adapt *a = inst->adapt;

	if (fw_off)
		vp9_fw_wr(inst, VP9_FW_FRAME_PARALLEL, 0);
	if (!adapted)
		return;
	/* The stored context: unadapted if fw_off, else the firmware's result. */
	memcpy_fromio(&a->out, vp9_fw_frame_ctx(inst), sizeof(a->out));
	if (fw_off) {
		vp9_v4l2_to_fc(&a->v, &a->out, a->intra, a->tx_select, a->switchable,
			       a->allow_hp);
		memcpy_toio(vp9_fw_frame_ctx(inst), &a->out, sizeof(a->out));
		return;
	}

	a->fw_out = a->out;
	vp9_v4l2_to_fc(&a->v, &a->out, a->intra, a->tx_select, a->switchable, a->allow_hp);
	memcpy_fromio(&a->fw_cnt, (void __iomem *)inst->vsi + VP9_FW_COUNTS, sizeof(a->fw_cnt));
	if (memcmp(&a->fw_cnt, &a->cnt, sizeof(a->cnt)))
		pr_warn_ratelimited("vp9: AP symbol counts differ from the firmware's\n");
	if (memcmp(&a->fw_out, &a->out, sizeof(a->out)))
		pr_warn_ratelimited("vp9: AP-adapted context differs from the firmware's\n");
}

static bool vp9_wait_dec_end(struct vdec_vp9_inst *inst)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;

	mtk_vcodec_wait_for_done_ctx(inst->ctx,
			MTK_INST_IRQ_RECEIVED,
			WAIT_INTR_TIMEOUT_MS, 0);

	if (vdec_regdump_due()) {
		struct vdec_vp9_vsi *vsi = inst->vsi;

		pr_info("vdecdump vp9 frame %u bs %llx+%zx y %llx c %llx pic %ux%u buf %ux%u ysz %x/%x clen %x/%x mv %lx seg %lx show %x new %u refs %u %u %u sf %u/%u\n",
			vsi->frm_num, (u64)vsi->bs.dma_addr, vsi->bs.size,
			(u64)inst->cur_fb->base_y.dma_addr, (u64)inst->cur_fb->base_c.dma_addr,
			vsi->pic_w, vsi->pic_h, vsi->buf_w, vsi->buf_h,
			vsi->buf_sz_y_bs, vsi->buf_sz_c_bs, vsi->buf_len_sz_y,
			vsi->buf_len_sz_c, vsi->mv_buf.pa, vsi->seg_id_buf.pa,
			vsi->show_frame, vsi->new_fb_idx, vsi->frm_refs[0].idx,
			vsi->frm_refs[1].idx, vsi->frm_refs[2].idx, vsi->sf_frm_idx,
			vsi->sf_frm_cnt);
		/* MISC LD TOP CM AV PP HWB: the parser windows hang the bus */
		vdec_regdump_some(inst->ctx, "vp9", BIT(0) | BIT(1) | BIT(2) | BIT(3) |
				  BIT(5) | BIT(6) | BIT(9));
	}

	if (ctx->irq_status & MTK_VDEC_IRQ_STATUS_DEC_SUCCESS)
		return true;
	else
		return false;
}

static struct vdec_vp9_inst *vp9_alloc_inst(struct mtk_vcodec_dec_ctx *ctx)
{
	int result;
	struct mtk_vcodec_mem mem;
	struct vdec_vp9_inst *inst;

	memset(&mem, 0, sizeof(mem));
	mem.size = sizeof(struct vdec_vp9_inst);
	result = mtk_vcodec_mem_alloc(ctx, &mem);
	if (result)
		return NULL;

	inst = mem.va;
	inst->mem = mem;

	return inst;
}

static void vp9_free_inst(struct vdec_vp9_inst *inst)
{
	struct mtk_vcodec_mem mem;

	mem = inst->mem;
	if (mem.va)
		mtk_vcodec_mem_free(inst->ctx, &mem);
}

static bool vp9_decode_end_proc(struct vdec_vp9_inst *inst)
{
	struct vdec_vp9_vsi *vsi = inst->vsi;
	bool ret = false, fw_off, adapted;

	if (!vsi->show_existing_frame) {
		ret = vp9_wait_dec_end(inst);
		if (!ret) {
			mtk_vdec_err(inst->ctx, "Decode failed, Decode Timeout @[%d]",
				     vsi->frm_num);
			return false;
		}

		fw_off = vp9_ap_adapt_begin(inst, &adapted);
		if (vpu_dec_end(&inst->vpu)) {
			if (fw_off)
				vp9_fw_wr(inst, VP9_FW_FRAME_PARALLEL, 0);
			mtk_vdec_err(inst->ctx, "vp9_dec_vpu_end failed");
			return false;
		}
		vp9_ap_adapt_end(inst, fw_off, adapted);
		mtk_vdec_debug(inst->ctx, "Decode Ok @%d (%d/%d)", vsi->frm_num,
			       vsi->pic_w, vsi->pic_h);
	} else {
		mtk_vdec_debug(inst->ctx, "Decode Ok @%d (show_existing_frame)", vsi->frm_num);
	}

	vp9_swap_frm_bufs(inst);
	vsi->frm_num++;
	return true;
}

static bool vp9_is_last_sub_frm(struct vdec_vp9_inst *inst)
{
	struct vdec_vp9_vsi *vsi = inst->vsi;

	if (vsi->sf_frm_cnt <= 0 || vsi->sf_frm_idx == vsi->sf_frm_cnt)
		return true;

	return false;
}

static struct vdec_fb *vp9_rm_from_fb_disp_list(struct vdec_vp9_inst *inst)
{
	struct vdec_fb_node *node;
	struct vdec_fb *fb = NULL;

	node = list_first_entry_or_null(&inst->fb_disp_list,
					struct vdec_fb_node, list);
	if (node) {
		fb = (struct vdec_fb *)node->fb;
		fb->status |= FB_ST_DISPLAY;
		list_move_tail(&node->list, &inst->available_fb_node_list);
		mtk_vdec_debug(inst->ctx, "[FB] get disp fb %p st=%d", node->fb, fb->status);
	} else
		mtk_vdec_debug(inst->ctx, "[FB] there is no disp fb");

	return fb;
}

static bool vp9_add_to_fb_use_list(struct vdec_vp9_inst *inst,
			    struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	if (!fb) {
		mtk_vdec_debug(inst->ctx, "fb == NULL");
		return false;
	}

	node = list_first_entry_or_null(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
	if (node) {
		node->fb = fb;
		list_move_tail(&node->list, &inst->fb_use_list);
	} else {
		mtk_vdec_err(inst->ctx, "No free fb node");
		return false;
	}
	return true;
}

static void vp9_reset(struct vdec_vp9_inst *inst)
{
	struct vdec_fb_node *node, *tmp;

	list_for_each_entry_safe(node, tmp, &inst->fb_use_list, list)
		list_move_tail(&node->list, &inst->fb_free_list);

	vp9_free_all_sf_ref_fb(inst);
	inst->vsi->sf_next_ref_fb_idx = vp9_get_sf_ref_fb(inst);

	if (vpu_dec_reset(&inst->vpu))
		mtk_vdec_err(inst->ctx, "vp9_dec_vpu_reset failed");

	/* Set the va again, since vpu_dec_reset will clear mv_buf in vpu */
	inst->vsi->mv_buf.va = (unsigned long)inst->mv_buf.va;
	inst->vsi->mv_buf.pa = (unsigned long)inst->mv_buf.dma_addr;
	inst->vsi->mv_buf.sz = (unsigned long)inst->mv_buf.size;

	/* Set the va again, since vpu_dec_reset will clear seg_id_buf in vpu */
	inst->vsi->seg_id_buf.va = (unsigned long)inst->seg_id_buf.va;
	inst->vsi->seg_id_buf.pa = (unsigned long)inst->seg_id_buf.dma_addr;
	inst->vsi->seg_id_buf.sz = (unsigned long)inst->seg_id_buf.size;

}

static void init_all_fb_lists(struct vdec_vp9_inst *inst)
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

static void get_pic_info(struct vdec_vp9_inst *inst, struct vdec_pic_info *pic)
{
	pic->fb_sz[0] = inst->vsi->buf_sz_y_bs + inst->vsi->buf_len_sz_y;
	pic->fb_sz[1] = inst->vsi->buf_sz_c_bs + inst->vsi->buf_len_sz_c;

	pic->pic_w = inst->vsi->pic_w;
	pic->pic_h = inst->vsi->pic_h;
	pic->buf_w = inst->vsi->buf_w;
	pic->buf_h = inst->vsi->buf_h;

	mtk_vdec_debug(inst->ctx, "pic(%d, %d), buf(%d, %d)",
		       pic->pic_w, pic->pic_h, pic->buf_w, pic->buf_h);
	mtk_vdec_debug(inst->ctx, "fb size: Y(%d), C(%d)", pic->fb_sz[0], pic->fb_sz[1]);
}

static void get_disp_fb(struct vdec_vp9_inst *inst, struct vdec_fb **out_fb)
{

	*out_fb = vp9_rm_from_fb_disp_list(inst);
	if (*out_fb)
		(*out_fb)->status |= FB_ST_DISPLAY;
}

static void get_free_fb(struct vdec_vp9_inst *inst, struct vdec_fb **out_fb)
{
	struct vdec_fb_node *node;
	struct vdec_fb *fb = NULL;

	node = list_first_entry_or_null(&inst->fb_free_list,
					struct vdec_fb_node, list);
	if (node) {
		list_move_tail(&node->list, &inst->available_fb_node_list);
		fb = (struct vdec_fb *)node->fb;
		fb->status |= FB_ST_FREE;
		mtk_vdec_debug(inst->ctx, "[FB] get free fb %p st=%d", node->fb, fb->status);
	} else {
		mtk_vdec_debug(inst->ctx, "[FB] there is no free fb");
	}

	*out_fb = fb;
}

static int validate_vsi_array_indexes(struct vdec_vp9_inst *inst,
		struct vdec_vp9_vsi *vsi) {
	if (vsi->sf_frm_idx > VP9_MAX_SUPER_FRAMES_NUM) {
		mtk_vdec_err(inst->ctx, "Invalid vsi->sf_frm_idx=%u.", vsi->sf_frm_idx);
		return -EIO;
	}
	if (vsi->frm_to_show_idx >= VP9_MAX_FRM_BUF_NUM) {
		mtk_vdec_err(inst->ctx, "Invalid vsi->frm_to_show_idx=%u.", vsi->frm_to_show_idx);
		return -EIO;
	}
	if (vsi->new_fb_idx >= VP9_MAX_FRM_BUF_NUM) {
		mtk_vdec_err(inst->ctx, "Invalid vsi->new_fb_idx=%u.", vsi->new_fb_idx);
		return -EIO;
	}
	return 0;
}


/*
 * AP backend: VP9 without the VPU firmware.
 *
 * The register program is the vendor's userspace VP9 driver for this block
 * (libvcodecdrv, which is libvpx's decoder with the hardware hooks), the same
 * code the firmware runs: the uncompressed header is read through the VP9
 * parser's bit window, the compressed header is parsed by the hardware itself
 * from the probability set the AP uploads, and the AP reads the updated set
 * and the symbol counts back after the frame for libvpx's adaptation. Output
 * is the compressed (UFO) MT21C every decoder of this SoC writes.
 */
/* Uncompressed frames: references of any size, so frame sizes may change. */
static bool vp9_ap_raw = true;
module_param(vp9_ap_raw, bool, 0644);
MODULE_PARM_DESC(vp9_ap_raw, "VP9 AP decode writes and reads frames uncompressed (new sessions)");

static bool vp9_dec_ap = true;
module_param(vp9_dec_ap, bool, 0644);
MODULE_PARM_DESC(vp9_dec_ap, "VP9 decode: AP drives the hardware (1) or the VPU firmware (0)");

#define VP9_AP_BUFS		12
#define VP9_AP_TILE_LIST_SZ	SZ_4K
#define VP9_AP_MAX_DIM		4096

/* SYS (vdecsys), MISC, LD: shared with the other decoders. */
#define VP9_SYS_CKEN		0x000
#define VP9_SYS_DCM		0x018
#define VP9_MISC_CRC_CON	0x004
#define VP9_MISC_SYS_SEL	0x084
#define VP9_MISC_SPEC_CON	0x0c8
#define VP9_MISC_FUNC_CON	0x0cc
#define VP9_MISC_DCM_CON	0x0ec
#define VP9_MISC_SRST		0x0f4
#define VP9_MISC_IRQ_CON	0x178
#define VP9_BS_FETCH		0x08c
#define VP9_BS_RPTR		0x0b0
#define VP9_BS_START		0x0b4
#define VP9_BS_END		0x0b8
#define VP9_BS_FETCH_STAT	0x0e8
#define VP9_BS_CON		0x0ec
#define VP9_BS_PROC_STAT	0x0f4
#define VP9_BS_SRST		0x108
#define VP9_BS_LIMIT		0x110
#define VP9_BS_TILE_CON		0x140
#define VP9_LD_DQ_ADDR		0x260
#define VP9_LD_DQ_DATA		0x264

/* HWG: the VP9 parser. +4n consumes n raw bits, +0x80+4n reads a bool literal. */
#define VP9_HWG_PEEK		0x000
#define VP9_HWG_LITERAL		0x080
#define VP9_HWG_CTRL		0x0a4
#define VP9_HWG_PIC		0x0a8
#define VP9_HWG_SEG_LF		0x0ac
#define VP9_HWG_REF_MODE	0x0b0
#define VP9_HWG_TX_MODE		0x0b4
#define VP9_HWG_START		0x0b8
#define VP9_HWG_TILE_CON	0x0bc
#define VP9_HWG_TILES		0x0c4
#define VP9_HWG_UPDATE		0x0c8
#define VP9_HWG_UPDATE_DONE	0x0cc
#define VP9_HWG_TILE_RST	0x100
#define VP9_HWG_TILE_FIFO	0x104
#define VP9_HWG_BOOL_INIT	0x110
#define VP9_HWG_BITS		0x138
#define VP9_HWG_BITS_RST	0x144
#define VP9_HWG_CNT_CLR		0x1a8
#define VP9_HWG_SEG_TREE0	0x1f0
#define VP9_HWG_SEG_TREE1	0x1f4
#define VP9_HWG_SEG_PRED	0x1f8

/* The compressed header, one hardware step per syntax group (HWG 0xc8 bits). */
#define VP9_UPD_TX		BIT(0)
#define VP9_UPD_COEF		BIT(1)
#define VP9_UPD_SKIP		BIT(2)
#define VP9_UPD_INTER_MODE	BIT(3)
#define VP9_UPD_INTERP		BIT(4)
#define VP9_UPD_INTRA_INTER	BIT(5)
#define VP9_UPD_COMP_INTER	BIT(6)
#define VP9_UPD_SINGLE_REF	BIT(7)
#define VP9_UPD_COMP_REF	BIT(8)
#define VP9_UPD_Y_MODE		BIT(9)
#define VP9_UPD_PARTITION	BIT(10)
#define VP9_UPD_MV_INT		BIT(11)
#define VP9_UPD_MV_FP		BIT(12)
#define VP9_UPD_MV_HP		BIT(13)

#define VP9_TOP_PIC_SB		0x068
#define VP9_TOP_PIC_SIZE	0x070
#define VP9_TOP_TILE_LIST	0x0b8
#define VP9_TOP_DEPTH		0x100
#define VP9_TOP_SEG_RD		0x118
#define VP9_TOP_SEG_WR		0x11c
#define VP9_TOP_TRIG		0x120
#define VP9_TOP_SEG_PREFETCH	0x124

#define VP9_CM_PIC_W		0x208
#define VP9_CM_PIC_H		0x20c
#define VP9_CM_OUT_EN		0x220
#define VP9_CM_OUT_Y		0x224
#define VP9_CM_OUT_C		0x228
#define VP9_CM_PITCH		0x22c
#define VP9_CM_LF_MODE		0x238
#define VP9_CM_OUT_EN2		0x250
#define VP9_CM_MB_W1		0x260
#define VP9_CM_MB_H1		0x264
#define VP9_CM_UFO_MODE		0xa60
#define VP9_CM_UFO_Y_LEN	0xae8
#define VP9_CM_UFO_C_LEN	0xaec
#define VP9_CM_UFO_MB		0xaf0
#define VP9_CM_UFO_ON		0xb5c
#define VP9_CM_UFO_Y_SZ		0xce4
#define VP9_CM_UFO_C_SZ		0xce8
#define VP9_CM_HIGH_DEPTH	0xcec
#define VP9_CM_REF_Y		0xd28
#define VP9_CM_REF_C		0xd34
#define VP9_CM_REF_STEP		0xd40
#define VP9_CM_REF_UMV		0xd4c
#define VP9_CM_REF_SCALE	0xd58
#define VP9_CM_REF_PITCH	0xd70
#define VP9_CM_REF_BLK		0xd7c
#define VP9_CM_REF_SCALED	0xd80
#define VP9_CM_MI		0xd88

#define VP9_AV_MV_BUF		0x20c
#define VP9_AV_MV_BUF2		0x3c0
#define VP9_AV_PREV_MV		0x3c4

#define VP9_PP_SQT		0x504
#define VP9_PP_DEPTH0		0xb8c
#define VP9_PP_DEPTH1		0xb90
#define VP9_PP_LF		0x0d8
#define VP9_PP_LF_REF		0x0dc
#define VP9_PP_LF_MODE		0x0e0
#define VP9_PP_SEG_LF		0x0e4
#define VP9_PP_SEG_LF0		0x0e8
#define VP9_PP_SEG_LF1		0x0ec
#define VP9_PP_PIC		0x0f0
#define VP9_PP_LOSSLESS		0x9c0

enum { VP9_KEY_FRAME, VP9_INTER_FRAME };
enum { VP9_SINGLE_REF, VP9_COMPOUND_REF, VP9_REF_SELECT };
#define VP9_TX_SELECT		4
#define VP9_SWITCHABLE		4

struct vp9_ap_seg {
	u8 enabled;
	u8 update_map;
	u8 update_data;
	u8 abs_delta;
	u8 temporal_update;
	u8 tree_probs[7];
	u8 pred_probs[3];
	s16 data[8][4];
	u32 mask[8];
	/* the vendor's packed alternate loop-filter words */
	u32 lf_mask;
	u32 lf_val[2];
};

struct vp9_ap_hdr {
	u32 profile;
	u32 frame_type;
	u32 show_existing;
	u32 existing_idx;
	u32 show_frame;
	u32 error_res;
	u32 intra_only;
	u32 reset_ctx;
	u32 refresh_flags;
	u32 ref_idx[3];
	u32 sign_bias[4];
	u32 allow_hp;
	u32 interp_filter;
	u32 refresh_ctx;
	u32 frame_parallel;
	u32 ctx_idx;
	u32 bit_depth;
	u32 ss_x;
	u32 ss_y;
	u32 width;
	u32 height;
	u8 lf_level;
	u8 sharpness;
	u8 lf_delta_enabled;
	u8 lf_delta_update;
	s8 ref_deltas[4];
	s8 mode_deltas[2];
	u32 base_q;
	s32 y_dc_delta;
	s32 uv_dc_delta;
	s32 uv_ac_delta;
	bool lossless;
	u32 log2_tile_cols;
	u32 log2_tile_rows;
	u32 header_size;
	u32 uncomp_size;
	u32 tx_mode;
	u32 reference_mode;
	u32 comp_fixed_ref;
	u32 comp_var_ref[2];
	u32 mi_cols;
	u32 mi_rows;
};

struct vp9_ap_buf {
	struct vdec_fb *fb;
	struct vdec_fb own;
	bool internal;
	int ref;
	u32 w;
	u32 h;
};

struct vp9_ap_scale {
	u32 x_scale;
	u32 y_scale;
	u32 x_step;
	u32 y_step;
	bool scaled;
};

struct vp9_ap {
	struct vp9_ap_hdr h;
	struct vp9_ap_seg seg;
	struct vp9_ap_buf buf[VP9_AP_BUFS];
	int ref_map[8];
	struct vp9_ap_scale sf[3];
	int cur;
	struct vp9_fw_fc fc;
	struct vp9_fw_fc ctxs[4];
	u32 last_frame_type;
	u32 last_intra_only;
	u32 last_w;
	u32 last_h;
	u32 last_show;
	bool have_key;
	bool keep_refs;		/* a size change: the references outlive its drain */
	u32 dq[8][4];
	/* bitstream of the frame being decoded, as DMA addresses */
	u32 bs_base;
	u32 bs_end;
	u32 rd;
	u32 frame_end;
	const u8 *va;
	u32 size;
	struct mtk_vcodec_mem mv_buf;
	struct mtk_vcodec_mem seg_buf;
	struct mtk_vcodec_mem tile_list;
	struct mtk_vcodec_mem prob_buf;
	u32 pic_w;
	u32 pic_h;
};

static const u16 vp9_dc_q[256] = {
	4, 8, 8, 9, 10, 11, 12, 12, 13, 14, 15, 16, 17, 18, 19, 19,
	20, 21, 22, 23, 24, 25, 26, 26, 27, 28, 29, 30, 31, 32, 32, 33,
	34, 35, 36, 37, 38, 38, 39, 40, 41, 42, 43, 43, 44, 45, 46, 47,
	48, 48, 49, 50, 51, 52, 53, 53, 54, 55, 56, 57, 57, 58, 59, 60,
	61, 62, 62, 63, 64, 65, 66, 66, 67, 68, 69, 70, 70, 71, 72, 73,
	74, 74, 75, 76, 77, 78, 78, 79, 80, 81, 81, 82, 83, 84, 85, 85,
	87, 88, 90, 92, 93, 95, 96, 98, 99, 101, 102, 104, 105, 107, 108, 110,
	111, 113, 114, 116, 117, 118, 120, 121, 123, 125, 127, 129, 131, 134, 136, 138,
	140, 142, 144, 146, 148, 150, 152, 154, 156, 158, 161, 164, 166, 169, 172, 174,
	177, 180, 182, 185, 187, 190, 192, 195, 199, 202, 205, 208, 211, 214, 217, 220,
	223, 226, 230, 233, 237, 240, 243, 247, 250, 253, 257, 261, 265, 269, 272, 276,
	280, 284, 288, 292, 296, 300, 304, 309, 313, 317, 322, 326, 330, 335, 340, 344,
	349, 354, 359, 364, 369, 374, 379, 384, 389, 395, 400, 406, 411, 417, 423, 429,
	435, 441, 447, 454, 461, 467, 475, 482, 489, 497, 505, 513, 522, 530, 539, 549,
	559, 569, 579, 590, 602, 614, 626, 640, 654, 668, 684, 700, 717, 736, 755, 775,
	796, 819, 843, 869, 896, 925, 955, 988, 1022, 1058, 1098, 1139, 1184, 1232, 1282, 1336,
};

static const u16 vp9_ac_q[256] = {
	4, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
	23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38,
	39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54,
	55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70,
	71, 72, 73, 74, 75, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86,
	87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100, 101, 102,
	104, 106, 108, 110, 112, 114, 116, 118, 120, 122, 124, 126, 128, 130, 132, 134,
	136, 138, 140, 142, 144, 146, 148, 150, 152, 155, 158, 161, 164, 167, 170, 173,
	176, 179, 182, 185, 188, 191, 194, 197, 200, 203, 207, 211, 215, 219, 223, 227,
	231, 235, 239, 243, 247, 251, 255, 260, 265, 270, 275, 280, 285, 290, 295, 300,
	305, 311, 317, 323, 329, 335, 341, 347, 353, 359, 366, 373, 380, 387, 394, 401,
	408, 416, 424, 432, 440, 448, 456, 465, 474, 483, 492, 501, 510, 520, 530, 540,
	550, 560, 571, 582, 593, 604, 615, 627, 639, 651, 663, 676, 689, 702, 715, 729,
	743, 757, 771, 786, 801, 816, 832, 848, 864, 881, 898, 915, 933, 951, 969, 988,
	1007, 1026, 1046, 1066, 1087, 1108, 1129, 1151, 1173, 1196, 1219, 1243, 1267, 1292, 1317, 1343,
	1369, 1396, 1423, 1451, 1479, 1508, 1537, 1567, 1597, 1628, 1660, 1692, 1725, 1759, 1793, 1828,
};


static void vp9_ap_pic(struct vdec_vp9_inst *inst, struct vdec_pic_info *pic);
static void vdec_vp9_ap_deinit(struct vdec_vp9_inst *inst);

static void __iomem *vp9_rb(struct vdec_vp9_inst *inst, int idx)
{
	return inst->ctx->dev->reg_base[idx];
}

#define VP9W(idx, off, v)	writel(v, vp9_rb(inst, idx) + (off))
#define VP9R(idx, off)		readl(vp9_rb(inst, idx) + (off))

/* Raw bits through the parser window: peek at +0, consume n at +4n. */
static u32 vp9_raw(struct vdec_vp9_inst *inst, unsigned int n)
{
	void __iomem *g = vp9_rb(inst, VDEC_HWG);
	u32 v = readl(g + VP9_HWG_PEEK);

	readl(g + n * 4);
	return v >> (32 - n);
}

static u32 vp9_lit(struct vdec_vp9_inst *inst, unsigned int n)
{
	return VP9R(VDEC_HWG, VP9_HWG_LITERAL + n * 4);
}

static int vp9_raw_signed(struct vdec_vp9_inst *inst, unsigned int n)
{
	int v = vp9_raw(inst, n);

	return vp9_raw(inst, 1) ? -v : v;
}

static void vp9_ap_sw_reset(struct vdec_vp9_inst *inst)
{
	u32 v;

	mtk_vcodec_write_vdecsys(inst->ctx, VP9_SYS_CKEN, 1);
	VP9W(VDEC_MISC, VP9_MISC_SRST, 0);
	VP9W(VDEC_MISC, VP9_MISC_DCM_CON, 1);
	mtk_vcodec_write_vdecsys(inst->ctx, VP9_SYS_DCM, 1);
	VP9W(VDEC_LD, VP9_BS_SRST, 0x101);
	VP9W(VDEC_MISC, VP9_MISC_SPEC_CON, 0xfdff);
	/* UFO output: its unit stays powered (bit 30 / bit 6 clear). */
	VP9W(VDEC_MISC, VP9_MISC_FUNC_CON, 0x31e31182);
	VP9W(VDEC_MISC, VP9_MISC_IRQ_CON, 0xfffff081);
	VP9W(VDEC_MISC, VP9_MISC_SYS_SEL, 2);
	VP9W(VDEC_LD, VP9_BS_SRST, 0);
	VP9W(VDEC_MISC, VP9_MISC_CRC_CON, 3);
	VP9W(VDEC_HWG, VP9_HWG_CTRL, 1);
	VP9W(VDEC_HWG, VP9_HWG_CNT_CLR, 1);
	readl_poll_timeout_atomic(vp9_rb(inst, VDEC_HWG) + VP9_HWG_CNT_CLR, v, !(v & 1), 0, 10000);
}

static int vp9_ap_init_bs(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	void __iomem *ld = vp9_rb(inst, VDEC_LD), *hwb = vp9_rb(inst, VDEC_HWB);
	u32 start = ap->bs_base >> 6, end = (ap->bs_end + 0x200) >> 6, v;
	unsigned int i;

	writel(start, ld + VP9_BS_START);
	writel(end, ld + VP9_BS_END);
	writel(start, hwb + VP9_BS_START);
	writel(end, hwb + VP9_BS_END);
	writel(readl(ld + VP9_BS_CON) | 0x10000000, ld + VP9_BS_CON);
	writel(readl(hwb + VP9_BS_CON) | 0x10000000, hwb + VP9_BS_CON);
	if (readl(ld + VP9_BS_PROC_STAT) & 0x8000)
		readl_poll_timeout_atomic(ld + VP9_BS_PROC_STAT, v, v & 1, 0, 10000);
	writel(ap->rd, ld + VP9_BS_RPTR);
	writel((ap->frame_end + 0x200) & ~0x3fU, ld + VP9_BS_LIMIT);
	for (i = 0; i < 5; i++)
		writel(0x100, ld + VP9_BS_SRST);
	writel(0, ld + VP9_BS_SRST);
	writel(0x100000, ld + VP9_BS_FETCH);
	if (readl_poll_timeout_atomic(ld + VP9_BS_FETCH_STAT, v, v & 1, 0, 10000))
		return -ETIMEDOUT;
	writel(0x800000, ld + VP9_BS_FETCH);
	/* The fetch is 16-byte aligned: drop the bytes ahead of the frame. */
	for (i = ap->rd & 0xf; i; i--)
		vp9_raw(inst, 8);
	VP9W(VDEC_HWG, VP9_HWG_BITS_RST, 1);
	VP9W(VDEC_HWG, VP9_HWG_BITS_RST, 0);
	return VP9R(VDEC_HWG, VP9_HWG_BITS) ? -EIO : 0;
}

/* The frame header fields that pick the buffer, read on the CPU. */
struct vp9_peek {
	bool show_existing;
	bool key;
	bool intra_only;
	bool show;
	u8 refresh;
	u8 ref_idx[3];
	s8 size_ref;		/* the reference whose size the frame takes, or -1 */
	u32 w;
	u32 h;
};

struct vp9_cpu_bits {
	const u8 *p;
	u32 n;
	u32 pos;
};

static u32 vp9_cpu_rd(struct vp9_cpu_bits *b, unsigned int n)
{
	u32 v = 0;

	while (n--) {
		u32 bit = b->pos < b->n * 8 ? (b->p[b->pos >> 3] >> (7 - (b->pos & 7))) & 1 : 0;

		v = v << 1 | bit;
		b->pos++;
	}
	return v;
}

static int vp9_cpu_peek(const u8 *p, u32 n, struct vp9_peek *pk)
{
	struct vp9_cpu_bits b = { p, n, 0 };
	u32 profile, cs, show, err_res;

	memset(pk, 0, sizeof(*pk));
	if (vp9_cpu_rd(&b, 2) != 2)
		return -EINVAL;
	profile = vp9_cpu_rd(&b, 1);
	profile |= vp9_cpu_rd(&b, 1) << 1;
	if (profile > 2)
		profile += vp9_cpu_rd(&b, 1);
	if (profile)
		return -EOPNOTSUPP;
	if (vp9_cpu_rd(&b, 1)) {
		pk->show_existing = true;
		return 0;
	}
	pk->key = !vp9_cpu_rd(&b, 1);
	show = vp9_cpu_rd(&b, 1);
	pk->show = show;
	pk->size_ref = -1;
	err_res = vp9_cpu_rd(&b, 1);
	if (pk->key) {
		pk->refresh = 0xff;
		if (vp9_cpu_rd(&b, 24) != 0x498342)
			return -EINVAL;
		cs = vp9_cpu_rd(&b, 3);
		if (cs == 7)
			return -EOPNOTSUPP;
		vp9_cpu_rd(&b, 1);
		pk->w = vp9_cpu_rd(&b, 16) + 1;
		pk->h = vp9_cpu_rd(&b, 16) + 1;
		return 0;
	}
	if (!show)
		pk->intra_only = vp9_cpu_rd(&b, 1);
	if (!err_res)
		vp9_cpu_rd(&b, 2);
	if (!pk->intra_only) {
		u32 i;

		/* frame_size_with_refs() */
		pk->refresh = vp9_cpu_rd(&b, 8);
		for (i = 0; i < 3; i++) {
			pk->ref_idx[i] = vp9_cpu_rd(&b, 3);
			vp9_cpu_rd(&b, 1);
		}
		for (i = 0; i < 3; i++)
			if (vp9_cpu_rd(&b, 1)) {
				pk->size_ref = i;
				return 0;
			}
		pk->w = vp9_cpu_rd(&b, 16) + 1;
		pk->h = vp9_cpu_rd(&b, 16) + 1;
		return 0;
	}
	/* profile 0: sync code, refresh flags, then the frame size */
	if (vp9_cpu_rd(&b, 24) != 0x498342)
		return -EINVAL;
	pk->refresh = vp9_cpu_rd(&b, 8);
	pk->w = vp9_cpu_rd(&b, 16) + 1;
	pk->h = vp9_cpu_rd(&b, 16) + 1;
	return 0;
}

static int vp9_ap_ref_slot(struct vp9_ap *ap, unsigned int i)
{
	int idx = ap->ref_map[i];

	return idx >= 0 && ap->buf[idx].fb ? idx : -1;
}

static void vp9_ap_scale(struct vp9_ap_scale *s, u32 rw, u32 rh, u32 w, u32 h)
{
	/* libvpx's valid range: refs between 1/2x and 16x the frame. */
	if (2 * w < rw || 2 * h < rh || w > 16 * rw || h > 16 * rh) {
		s->x_scale = s->y_scale = ~0U;
		s->scaled = true;
		return;
	}
	s->x_scale = (rw << 14) / w;
	s->y_scale = (rh << 14) / h;
	s->x_step = (s->x_scale & 0xfffffff) >> 10;
	s->y_step = (s->y_scale & 0xfffffff) >> 10;
	s->scaled = s->x_scale != 0x4000 || s->y_scale != 0x4000;
}

static void vp9_ap_defaults(struct vp9_ap *ap)
{
	vp9_v4l2_to_fc(&v4l2_vp9_default_probs, &ap->fc, false, true, true, true);
}

static void vp9_ap_lf(struct vdec_vp9_inst *inst)
{
	struct vp9_ap_hdr *h = &inst->ap->h;
	unsigned int i;

	h->lf_level = vp9_raw(inst, 6);
	h->sharpness = vp9_raw(inst, 3);
	h->lf_delta_update = 0;
	h->lf_delta_enabled = vp9_raw(inst, 1);
	if (!h->lf_delta_enabled)
		return;
	h->lf_delta_update = vp9_raw(inst, 1);
	if (!h->lf_delta_update)
		return;
	for (i = 0; i < 4; i++)
		if (vp9_raw(inst, 1))
			h->ref_deltas[i] = vp9_raw_signed(inst, 6);
	for (i = 0; i < 2; i++)
		if (vp9_raw(inst, 1))
			h->mode_deltas[i] = vp9_raw_signed(inst, 6);
}

static int vp9_delta_q(struct vdec_vp9_inst *inst)
{
	return vp9_raw(inst, 1) ? vp9_raw_signed(inst, 4) : 0;
}

static void vp9_ap_seg_parse(struct vdec_vp9_inst *inst)
{
	static const u8 bits[4] = { 8, 6, 2, 0 };
	static const u8 max[4] = { 255, 63, 3, 0 };
	struct vp9_ap_seg *s = &inst->ap->seg;
	unsigned int i, j;
	bool any_lf = false;

	s->update_map = 0;
	s->update_data = 0;
	s->enabled = vp9_raw(inst, 1);
	if (!s->enabled)
		return;
	s->update_map = vp9_raw(inst, 1);
	if (s->update_map) {
		for (i = 0; i < 7; i++)
			s->tree_probs[i] = vp9_raw(inst, 1) ? vp9_raw(inst, 8) : 255;
		s->temporal_update = vp9_raw(inst, 1);
		for (i = 0; i < 3; i++)
			s->pred_probs[i] = s->temporal_update && vp9_raw(inst, 1) ?
					   vp9_raw(inst, 8) : 255;
	}
	for (i = 0; i < 8; i++)
		any_lf |= s->mask[i] & BIT(1);
	if (!any_lf)
		s->lf_mask = 0;
	s->update_data = vp9_raw(inst, 1);
	if (!s->update_data)
		return;
	s->abs_delta = vp9_raw(inst, 1);
	s->lf_mask = s->abs_delta << 8;
	s->lf_val[0] = s->lf_val[1] = 0;
	memset(s->data, 0, sizeof(s->data));
	memset(s->mask, 0, sizeof(s->mask));
	for (i = 0; i < 8; i++)
		for (j = 0; j < 4; j++) {
			int v = 0;
			bool en = vp9_raw(inst, 1);

			if (en) {
				s->mask[i] |= BIT(j);
				v = bits[j] ? vp9_raw(inst, bits[j]) : 0;
				v = min_t(int, v, max[j]);
				if (j < 2 && vp9_raw(inst, 1))
					v = -v;
			}
			s->data[i][j] = v;
			if (j == 1) {
				s->lf_mask |= en << i;
				s->lf_val[i / 4] |= (u32)(v & 0xff) << (i % 4 * 8);
			}
		}
}

static void vp9_ap_tiles(struct vdec_vp9_inst *inst)
{
	struct vp9_ap_hdr *h = &inst->ap->h;
	u32 sb_cols = (h->mi_cols + 7) >> 3, min_log2 = 0, max_log2 = 1, ones;

	while ((64U << min_log2) < sb_cols)
		min_log2++;
	while ((sb_cols >> max_log2) >= 4)
		max_log2++;
	max_log2--;
	if (max_log2 < min_log2)
		max_log2 = min_log2;
	h->log2_tile_cols = min_log2;
	for (ones = max_log2 - min_log2; ones && vp9_raw(inst, 1); ones--)
		h->log2_tile_cols++;
	h->log2_tile_rows = vp9_raw(inst, 1);
	if (h->log2_tile_rows)
		h->log2_tile_rows += vp9_raw(inst, 1);
}

static void vp9_ap_past_independence(struct vp9_ap *ap)
{
	struct vp9_ap_hdr *h = &ap->h;
	unsigned int i;

	memset(ap->seg.data, 0, sizeof(ap->seg.data));
	memset(ap->seg.mask, 0, sizeof(ap->seg.mask));
	ap->seg.abs_delta = 0;
	ap->seg.lf_mask = 0;
	ap->seg.lf_val[0] = ap->seg.lf_val[1] = 0;
	memset(ap->seg_buf.va, 0, ap->seg_buf.size);
	h->lf_delta_enabled = 1;
	h->lf_delta_update = 1;
	h->ref_deltas[0] = 1;
	h->ref_deltas[1] = 0;
	h->ref_deltas[2] = -1;
	h->ref_deltas[3] = -1;
	h->mode_deltas[0] = h->mode_deltas[1] = 0;
	vp9_ap_defaults(ap);
	if (h->frame_type == VP9_KEY_FRAME || h->error_res || h->reset_ctx == 3) {
		for (i = 0; i < 4; i++)
			ap->ctxs[i] = ap->fc;
	} else if (h->reset_ctx == 2) {
		ap->ctxs[h->ctx_idx] = ap->fc;
	}
	h->ctx_idx = 0;
	memset(h->sign_bias, 0, sizeof(h->sign_bias));
}

static void vp9_ap_dequant(struct vp9_ap *ap)
{
	struct vp9_ap_hdr *h = &ap->h;
	unsigned int s;

	for (s = 0; s < 8; s++) {
		int q = h->base_q;

		if (ap->seg.enabled && (ap->seg.mask[s] & BIT(0))) {
			q = ap->seg.data[s][0] + (ap->seg.abs_delta ? 0 : q);
			q = clamp(q, 0, 255);
		}
		ap->dq[s][0] = vp9_dc_q[clamp(q + h->y_dc_delta, 0, 255)];
		ap->dq[s][1] = vp9_ac_q[q];
		ap->dq[s][2] = vp9_dc_q[clamp(q + h->uv_dc_delta, 0, 255)];
		ap->dq[s][3] = vp9_ac_q[clamp(q + h->uv_ac_delta, 0, 255)];
		if (!ap->seg.enabled)
			break;
	}
}

/*
 * read_uncompressed_header(), through the hardware's bit window so that it
 * ends positioned on the compressed header. Returns 1 for a shown existing
 * frame, which has no decode.
 */
static int vp9_ap_parse(struct vdec_vp9_inst *inst)
{
	static const u8 literal_to_filter[4] = { 1, 0, 2, 3 };
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	unsigned int i;
	u32 bits;

	ap->last_frame_type = h->frame_type;
	ap->last_intra_only = h->intra_only;
	if (vp9_raw(inst, 2) != 2)
		return -EINVAL;
	h->profile = vp9_raw(inst, 1);
	h->profile |= vp9_raw(inst, 1) << 1;
	if (h->profile > 2)
		h->profile += vp9_raw(inst, 1);
	if (h->profile)
		return -EOPNOTSUPP;
	h->show_existing = vp9_raw(inst, 1);
	if (h->show_existing) {
		h->existing_idx = vp9_raw(inst, 3);
		return 1;
	}
	h->frame_type = vp9_raw(inst, 1);
	h->show_frame = vp9_raw(inst, 1);
	h->error_res = vp9_raw(inst, 1);
	h->intra_only = 0;
	h->reset_ctx = 0;
	if (h->frame_type == VP9_KEY_FRAME) {
		if (vp9_raw(inst, 8) != 0x49 || vp9_raw(inst, 8) != 0x83 ||
		    vp9_raw(inst, 8) != 0x42)
			return -EINVAL;
		if (vp9_raw(inst, 3) == 7)
			return -EOPNOTSUPP;
		vp9_raw(inst, 1);
		h->bit_depth = 8;
		h->ss_x = h->ss_y = 1;
		h->refresh_flags = 0xff;
		h->width = vp9_raw(inst, 16) + 1;
		h->height = vp9_raw(inst, 16) + 1;
		if (vp9_raw(inst, 1)) {
			vp9_raw(inst, 16);
			vp9_raw(inst, 16);
		}
	} else {
		h->intra_only = h->show_frame ? 0 : vp9_raw(inst, 1);
		h->reset_ctx = h->error_res ? 0 : vp9_raw(inst, 2);
		if (h->intra_only) {
			if (vp9_raw(inst, 8) != 0x49 || vp9_raw(inst, 8) != 0x83 ||
			    vp9_raw(inst, 8) != 0x42)
				return -EINVAL;
			h->bit_depth = 8;
			h->ss_x = h->ss_y = 1;
			h->refresh_flags = vp9_raw(inst, 8);
			h->width = vp9_raw(inst, 16) + 1;
			h->height = vp9_raw(inst, 16) + 1;
			if (vp9_raw(inst, 1)) {
				vp9_raw(inst, 16);
				vp9_raw(inst, 16);
			}
		} else {
			bool found = false;

			h->refresh_flags = vp9_raw(inst, 8);
			for (i = 0; i < 3; i++) {
				h->ref_idx[i] = vp9_raw(inst, 3);
				if (vp9_ap_ref_slot(ap, h->ref_idx[i]) < 0)
					return -EINVAL;
				h->sign_bias[1 + i] = vp9_raw(inst, 1);
			}
			for (i = 0; i < 3 && !found; i++) {
				if (vp9_raw(inst, 1)) {
					struct vp9_ap_buf *r = &ap->buf[ap->ref_map[h->ref_idx[i]]];

					h->width = r->w;
					h->height = r->h;
					found = true;
				}
			}
			if (!found) {
				h->width = vp9_raw(inst, 16) + 1;
				h->height = vp9_raw(inst, 16) + 1;
			}
			if (vp9_raw(inst, 1)) {
				vp9_raw(inst, 16);
				vp9_raw(inst, 16);
			}
			h->allow_hp = vp9_raw(inst, 1);
			h->interp_filter = vp9_raw(inst, 1) ? VP9_SWITCHABLE :
					   literal_to_filter[vp9_raw(inst, 2)];
			for (i = 0; i < 3; i++) {
				struct vp9_ap_buf *r = &ap->buf[ap->ref_map[h->ref_idx[i]]];

				vp9_ap_scale(&ap->sf[i], r->w, r->h, h->width, h->height);
			}
		}
	}
	/* Past 4096 columns the core's row buffers overflow and it writes garbage. */
	if (h->width > VP9_AP_MAX_DIM || h->height > VP9_AP_MAX_DIM) {
		mtk_vdec_err(inst->ctx, "VP9 %ux%u is beyond the hardware", h->width, h->height);
		return -EINVAL;
	}
	h->mi_cols = (h->width + 7) >> 3;
	h->mi_rows = (h->height + 7) >> 3;

	if (!h->error_res) {
		h->refresh_ctx = vp9_raw(inst, 1);
		h->frame_parallel = vp9_raw(inst, 1);
	} else {
		h->refresh_ctx = 0;
		h->frame_parallel = 1;
	}
	h->ctx_idx = vp9_raw(inst, 2);
	if (h->frame_type == VP9_KEY_FRAME || h->intra_only || h->error_res)
		vp9_ap_past_independence(ap);

	vp9_ap_lf(inst);
	h->base_q = vp9_raw(inst, 8);
	h->y_dc_delta = vp9_delta_q(inst);
	h->uv_dc_delta = vp9_delta_q(inst);
	h->uv_ac_delta = vp9_delta_q(inst);
	h->lossless = !h->base_q && !h->y_dc_delta && !h->uv_dc_delta && !h->uv_ac_delta;
	vp9_ap_seg_parse(inst);
	vp9_ap_tiles(inst);
	vp9_ap_dequant(ap);
	h->header_size = vp9_raw(inst, 16);
	if (!h->header_size)
		return -EINVAL;

	bits = VP9R(VDEC_HWG, VP9_HWG_BITS);
	if (bits & 7)
		vp9_raw(inst, 8 - (bits & 7));
	h->uncomp_size = DIV_ROUND_UP(bits, 8);
	if (h->uncomp_size + h->header_size > ap->size)
		return -EINVAL;
	return 0;
}


/*
 * The probability SRAM: bank A (0x200 words) at +0x198/+0x19c, bank B
 * (0x80 words) at +0x1a0/+0x1a4. Writes set bit 16 in the address and stream
 * (auto-increment); reads set the plain index before every word. The table
 * image is 640 words: 96 coef groups of A[4k..4k+3] + B[k], then A 0x180..,
 * then B 0x60... Band 0 contexts 3..5 of coef are not carried.
 */
#define VP9_PROB_A_ADDR		0x198
#define VP9_PROB_A_DATA		0x19c
#define VP9_PROB_B_ADDR		0x1a0
#define VP9_PROB_B_DATA		0x1a4
#define VP9_PROB_WR		0x10000
#define VP9_TBL_WORDS		640
#define VP9_TBL_A(a)		(480 + (a) - 0x180)
#define VP9_TBL_B(b)		(608 + (b) - 0x60)

static u32 vp9_pk(const u8 *p, int n)
{
	u32 v = 0;
	int i;

	for (i = 0; i < n; i++)
		v |= (u32)p[i] << (8 * i);
	return v;
}

static void vp9_upk(u32 v, u8 *p, int n)
{
	int i;

	for (i = 0; i < n; i++)
		p[i] = v >> (8 * i);
}

/* Each band is 20 bytes in the table: 6 contexts of 3, then 2 spare. */
#define VP9_COEF_POS(i, j, band, ctx, k) (((i) * 2 + (j)) * 120 + (band) * 20 + (ctx) * 3 + (k))

static void vp9_fc_to_tbl(const struct vp9_fw_fc *f, u32 *tbl)
{
	u32 *a = &tbl[VP9_TBL_A(0x180)];
	u8 b[480];
	int t, i, j, band, ctx, k;

	memset(tbl, 0, VP9_TBL_WORDS * sizeof(u32));
	for (t = 0; t < 4; t++) {
		memset(b, 0, sizeof(b));
		for (i = 0; i < 2; i++)
			for (j = 0; j < 2; j++)
				for (band = 0; band < 6; band++)
					for (ctx = 0; ctx < (band ? 6 : 3); ctx++)
						for (k = 0; k < 3; k++)
							b[VP9_COEF_POS(i, j, band, ctx, k)] =
								f->coef[t][i][j][band][ctx][k];
		for (i = 0; i < 120; i++)
			tbl[t * 120 + i] = vp9_pk(&b[i * 4], 4);
	}
	for (i = 0; i < 4; i++) {
		a[i * 4] = vp9_pk(f->y_mode[i], 4);
		a[i * 4 + 1] = vp9_pk(f->y_mode[i] + 4, 4);
		a[i * 4 + 2] = f->y_mode[i][8];
		a[0x10 + i * 4] = vp9_pk(f->interp_filter[i], 2);
	}
	a[0x28] = vp9_pk(f->comp_inter, 4);
	a[0x29] = f->comp_inter[4];
	a[0x2c] = vp9_pk(f->comp_ref, 4);
	a[0x2d] = f->comp_ref[4];
	a[0x30] = vp9_pk(&f->single_ref[0][0], 4);
	a[0x31] = vp9_pk(&f->single_ref[2][0], 4);
	a[0x32] = vp9_pk(&f->single_ref[4][0], 2);
	a[0x34] = vp9_pk(f->mv_joint, 3);
	for (i = 0; i < 6; i++) {
		const u8 *s = (const u8 *)&f->mv[i & 1] + (i >> 1) * 11;

		a[0x38 + i * 4] = vp9_pk(s, 4);
		a[0x38 + i * 4 + 1] = vp9_pk(s + 4, 4);
		a[0x38 + i * 4 + 2] = vp9_pk(s + 8, 3);
	}
	for (i = 0; i < 10; i++) {
		a[0x50 + i * 4] = vp9_pk(f->uv_mode[i], 4);
		a[0x50 + i * 4 + 1] = vp9_pk(f->uv_mode[i] + 4, 4);
		a[0x50 + i * 4 + 2] = f->uv_mode[i][8];
	}
	for (i = 0; i < 16; i++)
		tbl[VP9_TBL_B(0x60 + i)] = vp9_pk(f->partition[i], 3);
	for (i = 0; i < 7; i++)
		tbl[VP9_TBL_B(0x70 + i)] = vp9_pk(f->inter_mode[i], 3);
	tbl[VP9_TBL_B(0x77)] = vp9_pk(f->skip, 3);
	tbl[VP9_TBL_B(0x78)] = f->tx8[0][0];
	tbl[VP9_TBL_B(0x79)] = f->tx8[1][0];
	tbl[VP9_TBL_B(0x7a)] = vp9_pk(f->tx16[0], 2);
	tbl[VP9_TBL_B(0x7b)] = vp9_pk(f->tx16[1], 2);
	tbl[VP9_TBL_B(0x7c)] = vp9_pk(f->tx32[0], 3);
	tbl[VP9_TBL_B(0x7d)] = vp9_pk(f->tx32[1], 3);
	tbl[VP9_TBL_B(0x7e)] = vp9_pk(f->intra_inter, 4);
}

static void vp9_tbl_to_fc(const u32 *tbl, struct vp9_fw_fc *f)
{
	const u32 *a = &tbl[VP9_TBL_A(0x180)];
	u8 b[480];
	int t, i, j, band, ctx, k;

	for (t = 0; t < 4; t++) {
		for (i = 0; i < 120; i++)
			vp9_upk(tbl[t * 120 + i], &b[i * 4], 4);
		for (i = 0; i < 2; i++)
			for (j = 0; j < 2; j++)
				for (band = 0; band < 6; band++)
					for (ctx = 0; ctx < (band ? 6 : 3); ctx++)
						for (k = 0; k < 3; k++)
							f->coef[t][i][j][band][ctx][k] =
								b[VP9_COEF_POS(i, j, band, ctx, k)];
	}
	for (i = 0; i < 4; i++) {
		vp9_upk(a[i * 4], f->y_mode[i], 4);
		vp9_upk(a[i * 4 + 1], f->y_mode[i] + 4, 4);
		vp9_upk(a[i * 4 + 2], f->y_mode[i] + 8, 1);
		vp9_upk(a[0x10 + i * 4], f->interp_filter[i], 2);
	}
	vp9_upk(a[0x28], f->comp_inter, 4);
	vp9_upk(a[0x29], f->comp_inter + 4, 1);
	vp9_upk(a[0x2c], f->comp_ref, 4);
	vp9_upk(a[0x2d], f->comp_ref + 4, 1);
	vp9_upk(a[0x30], &f->single_ref[0][0], 4);
	vp9_upk(a[0x31], &f->single_ref[2][0], 4);
	vp9_upk(a[0x32], &f->single_ref[4][0], 2);
	vp9_upk(a[0x34], f->mv_joint, 3);
	for (i = 0; i < 6; i++) {
		u8 *d = (u8 *)&f->mv[i & 1] + (i >> 1) * 11;

		vp9_upk(a[0x38 + i * 4], d, 4);
		vp9_upk(a[0x38 + i * 4 + 1], d + 4, 4);
		vp9_upk(a[0x38 + i * 4 + 2], d + 8, 3);
	}
	for (i = 0; i < 10; i++) {
		vp9_upk(a[0x50 + i * 4], f->uv_mode[i], 4);
		vp9_upk(a[0x50 + i * 4 + 1], f->uv_mode[i] + 4, 4);
		vp9_upk(a[0x50 + i * 4 + 2], f->uv_mode[i] + 8, 1);
	}
	for (i = 0; i < 16; i++)
		vp9_upk(tbl[VP9_TBL_B(0x60 + i)], f->partition[i], 3);
	for (i = 0; i < 7; i++)
		vp9_upk(tbl[VP9_TBL_B(0x70 + i)], f->inter_mode[i], 3);
	vp9_upk(tbl[VP9_TBL_B(0x77)], f->skip, 3);
	vp9_upk(tbl[VP9_TBL_B(0x78)], f->tx8[0], 1);
	vp9_upk(tbl[VP9_TBL_B(0x79)], f->tx8[1], 1);
	vp9_upk(tbl[VP9_TBL_B(0x7a)], f->tx16[0], 2);
	vp9_upk(tbl[VP9_TBL_B(0x7b)], f->tx16[1], 2);
	vp9_upk(tbl[VP9_TBL_B(0x7c)], f->tx32[0], 3);
	vp9_upk(tbl[VP9_TBL_B(0x7d)], f->tx32[1], 3);
	vp9_upk(tbl[VP9_TBL_B(0x7e)], f->intra_inter, 4);
}

static void vp9_prob_run(void __iomem *g, bool bank_b, u32 addr, const u32 *w, int n)
{
	writel(VP9_PROB_WR | addr, g + (bank_b ? VP9_PROB_B_ADDR : VP9_PROB_A_ADDR));
	while (n--)
		writel(*w++, g + (bank_b ? VP9_PROB_B_DATA : VP9_PROB_A_DATA));
}

/* VP9_Set_Probs_Table and VP9_Set_Probs_Table2, in the vendor's order. */
static void vp9_ap_upload_probs(struct vdec_vp9_inst *inst, const u32 *tbl)
{
	void __iomem *g = vp9_rb(inst, VDEC_HWG);
	const u32 *a = &tbl[VP9_TBL_A(0x180)];
	int n;

	writel(VP9_PROB_WR, g + VP9_PROB_A_ADDR);
	writel(VP9_PROB_WR, g + VP9_PROB_B_ADDR);
	for (n = 0; n < 480; n++)
		writel(tbl[n], g + (n % 5 == 4 ? VP9_PROB_B_DATA : VP9_PROB_A_DATA));
	vp9_prob_run(g, false, 0x1d0, a + 0x50, 40);
	vp9_prob_run(g, false, 0x180, a, 16);
	vp9_prob_run(g, false, 0x190, a + 0x10, 16);
	vp9_prob_run(g, true, 0x060, &tbl[VP9_TBL_B(0x60)], 16);
	vp9_prob_run(g, true, 0x07e, &tbl[VP9_TBL_B(0x7e)], 1);
	vp9_prob_run(g, false, 0x1a8, a + 0x28, 2);
	vp9_prob_run(g, false, 0x1ac, a + 0x2c, 2);
	vp9_prob_run(g, false, 0x1b0, a + 0x30, 3);
	vp9_prob_run(g, true, 0x078, &tbl[VP9_TBL_B(0x78)], 6);
	vp9_prob_run(g, true, 0x077, &tbl[VP9_TBL_B(0x77)], 1);
	vp9_prob_run(g, true, 0x070, &tbl[VP9_TBL_B(0x70)], 7);
	vp9_prob_run(g, false, 0x1b4, a + 0x34, 1);
	vp9_prob_run(g, false, 0x1b8, a + 0x38, 24);
}

static void vp9_ap_read_probs(struct vdec_vp9_inst *inst, u32 *tbl)
{
	void __iomem *g = vp9_rb(inst, VDEC_HWG);
	int k, j;

	for (k = 0; k < 0x60; k++) {
		for (j = 0; j < 4; j++) {
			writel(4 * k + j, g + VP9_PROB_A_ADDR);
			tbl[5 * k + j] = readl(g + VP9_PROB_A_DATA);
		}
		writel(k, g + VP9_PROB_B_ADDR);
		tbl[5 * k + 4] = readl(g + VP9_PROB_B_DATA);
	}
	for (k = 0x180; k < 0x200; k++) {
		writel(k, g + VP9_PROB_A_ADDR);
		tbl[VP9_TBL_A(k)] = readl(g + VP9_PROB_A_DATA);
	}
	for (k = 0x60; k < 0x80; k++) {
		writel(k, g + VP9_PROB_B_ADDR);
		tbl[VP9_TBL_B(k)] = readl(g + VP9_PROB_B_DATA);
	}
}

static void vp9_ap_update(struct vdec_vp9_inst *inst, u32 step)
{
	u32 v;

	VP9W(VDEC_HWG, VP9_HWG_UPDATE, step);
	VP9W(VDEC_HWG, VP9_HWG_UPDATE, 0);
	if (readl_poll_timeout_atomic(vp9_rb(inst, VDEC_HWG) + VP9_HWG_UPDATE_DONE, v,
				      v & step, 0, 20000))
		mtk_vdec_err(inst->ctx, "VP9 probability update %x stuck", step);
}

/* read_compressed_header(): the hardware applies each group's updates. */
static void vp9_ap_compressed(struct vdec_vp9_inst *inst)
{
	struct vp9_ap_hdr *h = &inst->ap->h;
	u32 v;

	VP9W(VDEC_HWG, VP9_HWG_BOOL_INIT, 1);
	readl_poll_timeout_atomic(vp9_rb(inst, VDEC_HWG) + VP9_HWG_BOOL_INIT, v,
				  v & 0x10000, 0, 10000);
	if (h->lossless) {
		h->tx_mode = 0;
	} else {
		h->tx_mode = vp9_lit(inst, 2);
		if (h->tx_mode == 3)
			h->tx_mode += vp9_lit(inst, 1);
	}
	VP9W(VDEC_HWG, VP9_HWG_TX_MODE, h->tx_mode);
	if (h->tx_mode == VP9_TX_SELECT)
		vp9_ap_update(inst, VP9_UPD_TX);
	vp9_ap_update(inst, VP9_UPD_COEF);
	vp9_ap_update(inst, VP9_UPD_SKIP);
	if (h->intra_only || h->frame_type == VP9_KEY_FRAME)
		return;
	vp9_ap_update(inst, VP9_UPD_INTER_MODE);
	if (h->interp_filter == VP9_SWITCHABLE)
		vp9_ap_update(inst, VP9_UPD_INTERP);
	vp9_ap_update(inst, VP9_UPD_INTRA_INTER);

	h->reference_mode = VP9_SINGLE_REF;
	if ((h->sign_bias[2] != h->sign_bias[1] || h->sign_bias[3] != h->sign_bias[1]) &&
	    vp9_lit(inst, 1))
		h->reference_mode = vp9_lit(inst, 1) ? VP9_REF_SELECT : VP9_COMPOUND_REF;
	if (h->reference_mode != VP9_SINGLE_REF) {
		if (h->sign_bias[1] == h->sign_bias[2]) {
			h->comp_fixed_ref = 3;
			h->comp_var_ref[0] = 1;
			h->comp_var_ref[1] = 2;
		} else if (h->sign_bias[1] == h->sign_bias[3]) {
			h->comp_fixed_ref = 2;
			h->comp_var_ref[0] = 1;
			h->comp_var_ref[1] = 3;
		} else {
			h->comp_fixed_ref = 1;
			h->comp_var_ref[0] = 2;
			h->comp_var_ref[1] = 3;
		}
	}
	if (h->reference_mode == VP9_REF_SELECT)
		vp9_ap_update(inst, VP9_UPD_COMP_INTER);
	if (h->reference_mode != VP9_COMPOUND_REF)
		vp9_ap_update(inst, VP9_UPD_SINGLE_REF);
	if (h->reference_mode != VP9_SINGLE_REF)
		vp9_ap_update(inst, VP9_UPD_COMP_REF);
	vp9_ap_update(inst, VP9_UPD_Y_MODE);
	vp9_ap_update(inst, VP9_UPD_PARTITION);
	vp9_ap_update(inst, VP9_UPD_MV_INT);
	vp9_ap_update(inst, VP9_UPD_MV_FP);
	if (h->allow_hp)
		vp9_ap_update(inst, VP9_UPD_MV_HP);
}

/* VP9_Set_UnCompressed and VP9_Set_Segmentation. */
static void vp9_ap_set_header(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	struct vp9_ap_seg *s = &ap->seg;
	u32 v, refs = 0, skip = 0;
	unsigned int i;

	VP9W(VDEC_TOP, VP9_TOP_PIC_SIZE, h->width | h->height << 16);
	VP9W(VDEC_TOP, VP9_TOP_PIC_SB, (DIV_ROUND_UP(h->height, 64) - 1) << 16 |
	     (DIV_ROUND_UP(h->width, 64) - 1));
	VP9W(VDEC_HWG, VP9_HWG_CTRL, 1);
	v = h->interp_filter << 24 | h->allow_hp << 31 | s->temporal_update << 10 |
	    s->update_map << 9 | s->enabled << 8 | h->error_res << 4 |
	    h->frame_parallel << 3 | h->lossless << 2 | h->intra_only << 1 | h->frame_type;
	/* 8-bit intra-only frames are flagged as intra, not inter. */
	if (h->intra_only && h->frame_type)
		v &= ~1U;
	VP9W(VDEC_HWG, VP9_HWG_PIC, v);
	for (i = 0; i < 4; i++)
		refs |= (s->data[i][2] & 3) << (2 * i);
	for (i = 0; i < 8; i++) {
		refs |= !!(s->mask[i] & BIT(2)) << (16 + i);
		skip |= !!(s->mask[i] & BIT(3)) << i;
	}
	VP9W(VDEC_HWG, VP9_HWG_SEG_LF, skip | refs << 8);
	VP9W(VDEC_PP, VP9_PP_LF, (h->lf_delta_enabled & 0xf) | h->sharpness << 8 |
	     h->lf_level << 16);
	if (h->lf_delta_enabled) {
		VP9W(VDEC_PP, VP9_PP_LF_REF, vp9_pk((const u8 *)h->ref_deltas, 4));
		VP9W(VDEC_PP, VP9_PP_LF_MODE, vp9_pk((const u8 *)h->mode_deltas, 2));
	}
	if (s->enabled) {
		VP9W(VDEC_PP, VP9_PP_SEG_LF, s->lf_mask);
		VP9W(VDEC_PP, VP9_PP_SEG_LF0, s->lf_val[0]);
		VP9W(VDEC_PP, VP9_PP_SEG_LF1, s->lf_val[1]);
	}
	if (h->lossless)
		VP9W(VDEC_PP, VP9_PP_LOSSLESS, 0xe00);

	if (!s->enabled)
		return;
	VP9W(VDEC_HWG, VP9_HWG_SEG_TREE0, vp9_pk(s->tree_probs, 4));
	VP9W(VDEC_HWG, VP9_HWG_SEG_TREE1, vp9_pk(s->tree_probs + 4, 3));
	VP9W(VDEC_HWG, VP9_HWG_SEG_PRED, vp9_pk(s->pred_probs, 3));
	VP9W(VDEC_TOP, VP9_TOP_SEG_RD, ap->seg_buf.dma_addr);
	VP9W(VDEC_TOP, VP9_TOP_SEG_WR, ap->seg_buf.dma_addr);
}

static struct vdec_fb *vp9_ap_ref_fb(struct vp9_ap *ap, unsigned int i)
{
	struct vp9_ap_hdr *h = &ap->h;

	if (h->frame_type == VP9_KEY_FRAME || h->intra_only)
		return ap->buf[ap->cur].fb;
	return ap->buf[ap->ref_map[h->ref_idx[i]]].fb;
}

static u32 vp9_ap_ysize(struct vp9_ap *ap)
{
	return ALIGN(ap->pic_w, 64) * ALIGN(ap->pic_h, 64);
}

/* VP9_Set_Pic_Info. */
static void vp9_ap_set_pic(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	struct vdec_fb *cur = ap->buf[ap->cur].fb;
	u32 y = cur->base_y.dma_addr, c = cur->base_c.dma_addr, ysz = vp9_ap_ysize(ap);
	u32 v, bias = 0, blk = 0, scaled = 0, pitch = (h->width + 63) >> 4 & ~3U;
	bool prev_mv;
	unsigned int i, s;

	for (i = 0; i < 4; i++)
		bias |= h->sign_bias[i] << i;
	VP9W(VDEC_HWG, VP9_HWG_REF_MODE, (h->comp_var_ref[0] | h->comp_var_ref[1] << 2) << 24 |
	     bias << 16 | h->comp_fixed_ref << 8 | h->reference_mode);

	/* libvpx's use_prev_frame_mvs */
	prev_mv = !h->error_res && h->width == ap->last_w && h->height == ap->last_h &&
		  !ap->last_intra_only && ap->last_show &&
		  ap->last_frame_type != VP9_KEY_FRAME;
	v = VP9R(VDEC_AV, VP9_AV_PREV_MV);
	VP9W(VDEC_AV, VP9_AV_PREV_MV, prev_mv ? v | 1 : v & ~1U);
	VP9W(VDEC_AV, VP9_AV_MV_BUF2, ap->mv_buf.dma_addr >> 4);
	VP9W(VDEC_AV, VP9_AV_MV_BUF, ap->mv_buf.dma_addr >> 4);

	for (i = 0; i < 3; i++) {
		struct vdec_fb *r = vp9_ap_ref_fb(ap, i);

		VP9W(VDEC_CM, VP9_CM_REF_Y + i * 4, r->base_y.dma_addr);
		VP9W(VDEC_CM, VP9_CM_REF_C + i * 4, r->base_c.dma_addr);
	}
	if (h->frame_type != VP9_KEY_FRAME) {
		u32 xb[3], yb[3];

		for (i = 0; i < 3; i++) {
			struct vp9_ap_scale *sf = &ap->sf[i];
			u32 rw = h->width, rh = h->height;

			if (!h->intra_only) {
				rw = ap->buf[ap->ref_map[h->ref_idx[i]]].w;
				rh = ap->buf[ap->ref_map[h->ref_idx[i]]].h;
			}
			VP9W(VDEC_CM, VP9_CM_REF_UMV + i * 4, rh | rw << 16);
			if (!h->intra_only && sf->scaled) {
				VP9W(VDEC_CM, VP9_CM_REF_STEP + i * 4, sf->y_step | sf->x_step << 16);
				VP9W(VDEC_CM, VP9_CM_REF_SCALE + i * 8, sf->x_scale);
				VP9W(VDEC_CM, VP9_CM_REF_SCALE + i * 8 + 4, sf->y_scale);
				xb[i] = sf->x_scale * 1000 < 0xfa4000 ? 4 : 3;
				yb[i] = sf->y_scale * 1000 < 0xfa4000 ? 4 : 3;
				scaled |= 1 << (8 - 4 * i);
			} else {
				xb[i] = yb[i] = 7;
			}
			VP9W(VDEC_CM, VP9_CM_REF_PITCH + i * 4, (((rw + 15) >> 4) + 3) & 0x1ffffffc);
		}
		VP9W(VDEC_CM, VP9_CM_REF_SCALED, scaled);
		for (i = 0; i < 3; i++)
			blk |= xb[i] << (24 - 4 * i) | yb[i] << (8 - 4 * i);
		VP9W(VDEC_CM, VP9_CM_REF_BLK, blk);
	}
	VP9W(VDEC_CM, VP9_CM_MI, h->mi_rows | h->mi_cols << 16);
	VP9W(VDEC_CM, VP9_CM_OUT_EN, 1);
	VP9W(VDEC_CM, VP9_CM_OUT_Y, y >> 9);
	VP9W(VDEC_CM, VP9_CM_OUT_C, c >> 8);
	VP9W(VDEC_CM, VP9_CM_PITCH, pitch);
	VP9W(VDEC_CM, VP9_CM_LF_MODE, 3);
	VP9W(VDEC_CM, VP9_CM_OUT_EN2, 1);
	VP9W(VDEC_CM, VP9_CM_MB_W1, pitch - 1);
	VP9W(VDEC_CM, VP9_CM_MB_H1, ((h->height + 63) >> 4 & ~3U) - 1);
	VP9W(VDEC_PP, VP9_PP_PIC, h->width | h->height << 16);

	VP9W(VDEC_PP, VP9_PP_SQT, 1);
	for (s = 0; s < 8; s++) {
		const u32 *q = ap->dq[ap->seg.enabled ? s : 0];

		VP9W(VDEC_LD, VP9_LD_DQ_ADDR, 2 * s);
		VP9W(VDEC_LD, VP9_LD_DQ_DATA, q[0] | q[1] << 16);
		VP9W(VDEC_LD, VP9_LD_DQ_ADDR, 2 * s + 1);
		VP9W(VDEC_LD, VP9_LD_DQ_DATA, q[2] | q[3] << 16);
	}
	VP9W(VDEC_PP, VP9_PP_SQT, 0);

	if (vp9_ap_raw) {
		VP9W(VDEC_CM, VP9_CM_UFO_MODE, 0);
		VP9W(VDEC_CM, VP9_CM_UFO_ON, 0);
		goto ufo_done;
	}
	/* Compressed MT21C: each plane's block-length table follows it. */
	VP9W(VDEC_CM, VP9_CM_UFO_MB, ((ALIGN(h->width, 64) >> 4) - 1) << 16 |
	     ((ALIGN(h->height, 64) >> 4) - 1));
	VP9W(VDEC_CM, VP9_CM_UFO_MODE, 0x11);
	VP9W(VDEC_CM, VP9_CM_UFO_Y_LEN, y + ysz);
	VP9W(VDEC_CM, VP9_CM_UFO_C_LEN, c + ysz / 2);
	VP9W(VDEC_CM, VP9_CM_UFO_Y_SZ, ysz);
	VP9W(VDEC_CM, VP9_CM_UFO_C_SZ, ysz / 2);
	VP9W(VDEC_CM, VP9_CM_UFO_ON, 1);
ufo_done:
	VP9W(VDEC_MISC, VP9_MISC_FUNC_CON, VP9R(VDEC_MISC, VP9_MISC_FUNC_CON) & ~BIT(30));
	VP9W(VDEC_MISC, VP9_MISC_IRQ_CON, VP9R(VDEC_MISC, VP9_MISC_IRQ_CON) & ~BIT(6));

	VP9W(VDEC_CM, VP9_CM_PIC_W, h->width);
	VP9W(VDEC_CM, VP9_CM_PIC_H, h->height);
}

/* The tile edges in 8-pixel units, as libvpx's get_tile_offset(). */
static u32 vp9_tile_off(u32 idx, u32 mis, u32 log2)
{
	u32 sbs = (mis + 7) >> 3, off = ((idx * sbs) >> log2) << 3;

	return min(off, mis);
}

/* VP9_Set_Tile_Info: one descriptor per tile, in the FIFO or a list. */
static int vp9_ap_set_tiles(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	u32 cols = 1 << h->log2_tile_cols, rows = 1 << h->log2_tile_rows;
	u32 off = h->uncomp_size + h->header_size, eff_rows = rows, r, c, n = 0;
	u32 *list = ap->tile_list.va;
	bool fifo;

	for (r = 0; r < rows; r++)
		if (vp9_tile_off(r + 1, h->mi_rows, h->log2_tile_rows) -
		    vp9_tile_off(r, h->mi_rows, h->log2_tile_rows) + 7 < 8)
			eff_rows--;
	VP9W(VDEC_HWG, VP9_HWG_TILES, (cols - 1) | (eff_rows - 1) << 16);
	VP9W(VDEC_HWG, VP9_HWG_TILE_RST, 0);
	fifo = (eff_rows << h->log2_tile_cols) <= 8;

	for (r = 0; r < rows; r++) {
		u32 r0 = vp9_tile_off(r, h->mi_rows, h->log2_tile_rows);
		u32 r1 = vp9_tile_off(r + 1, h->mi_rows, h->log2_tile_rows);

		for (c = 0; c < cols; c++) {
			u32 c0 = vp9_tile_off(c, h->mi_cols, h->log2_tile_cols);
			u32 c1 = vp9_tile_off(c + 1, h->mi_cols, h->log2_tile_cols);
			bool last = r == rows - 1 && c == cols - 1;
			u32 size, pa, d[4];

			if (last) {
				size = ap->size - off;
			} else {
				if (ap->size - off < 4)
					return -EINVAL;
				size = get_unaligned_be32(ap->va + off);
				off += 4;
				if (size > ap->size - off)
					return -EINVAL;
			}
			pa = ap->rd + off;
			off += size;
			if (!((r1 - r0 + 7) >> 3))
				continue;
			d[0] = ((pa - ap->bs_base) & 0xf) * 8 + size * 8;
			d[1] = pa & ~0xfU;
			d[2] = (pa & 0xf) << 3;
			d[3] = ((((r1 - r0 + 7) >> 3) - 1) & 0x1ff) << 6 |
			       ((((c1 - c0 + 7) >> 3) - 1) & 0x3f);
			if (fifo) {
				VP9W(VDEC_HWG, VP9_HWG_TILE_FIFO, d[0]);
				VP9W(VDEC_HWG, VP9_HWG_TILE_FIFO, d[1]);
				VP9W(VDEC_HWG, VP9_HWG_TILE_FIFO, d[2]);
				VP9W(VDEC_HWG, VP9_HWG_TILE_FIFO, d[3]);
			} else {
				if ((n + 1) * 16 > ap->tile_list.size)
					return -E2BIG;
				memcpy(list + n * 4, d, sizeof(d));
				n++;
			}
		}
	}
	VP9W(VDEC_LD, VP9_BS_TILE_CON, 0x100014);
	VP9W(VDEC_HWB, VP9_BS_TILE_CON, 0x100014);
	if (!fifo)
		VP9W(VDEC_TOP, VP9_TOP_TILE_LIST, ap->tile_list.dma_addr);
	VP9W(VDEC_HWG, VP9_HWG_TILE_CON, fifo ? 0x10111 : 0x111);
	return 0;
}


static void vp9_ap_release(struct vdec_vp9_inst *inst, int idx)
{
	struct vp9_ap_buf *b = &inst->ap->buf[idx];
	struct vdec_fb_node *node;

	if (--b->ref > 0 || !b->fb)
		return;
	if (!b->internal) {
		list_for_each_entry(node, &inst->fb_use_list, list) {
			if (node->fb == b->fb) {
				list_move_tail(&node->list, &inst->fb_free_list);
				break;
			}
		}
	}
	b->fb = NULL;
}

static void vp9_ap_free_internal(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	unsigned int i;

	for (i = 0; i < VP9_AP_BUFS; i++) {
		if (ap->buf[i].own.base_y.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->buf[i].own.base_y);
		if (ap->buf[i].own.base_c.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->buf[i].own.base_c);
	}
}

/* A pool entry for the frame about to be decoded; hidden frames get their own memory. */
static int vp9_ap_new_buf(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	struct vp9_ap *ap = inst->ap;
	struct vdec_pic_info pic;
	struct vdec_fb_node *node;
	int i;

	for (i = 0; i < VP9_AP_BUFS; i++)
		if (!ap->buf[i].fb && !ap->buf[i].ref)
			break;
	if (i == VP9_AP_BUFS)
		return -ENOSPC;
	ap->buf[i].ref = 1;
	ap->buf[i].internal = !fb;
	if (fb) {
		ap->buf[i].fb = fb;
		node = list_first_entry_or_null(&inst->available_fb_node_list,
						struct vdec_fb_node, list);
		if (!node)
			return -ENOSPC;
		node->fb = fb;
		list_move_tail(&node->list, &inst->fb_use_list);
		return i;
	}

	vp9_ap_pic(inst, &pic);
	if (ap->h.width > pic.pic_w || ap->h.height > pic.pic_h) {
		u32 y = ALIGN(max(ap->h.width, pic.pic_w), 64) *
			ALIGN(max(ap->h.height, pic.pic_h), 64);
		u32 ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;

		pic.fb_sz[0] = y + ytab;
		pic.fb_sz[1] = y / 2 + ((((ytab >> 1) | 0xf) + 0x80) & ~0x1fU);
	}
	if (ap->buf[i].own.base_y.size < pic.fb_sz[0] ||
	    ap->buf[i].own.base_c.size < pic.fb_sz[1]) {
		if (ap->buf[i].own.base_y.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->buf[i].own.base_y);
		if (ap->buf[i].own.base_c.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->buf[i].own.base_c);
		ap->buf[i].own.base_y.size = pic.fb_sz[0];
		ap->buf[i].own.base_c.size = pic.fb_sz[1];
		if (mtk_vcodec_mem_alloc(inst->ctx, &ap->buf[i].own.base_y) ||
		    mtk_vcodec_mem_alloc(inst->ctx, &ap->buf[i].own.base_c)) {
			ap->buf[i].ref = 0;
			return -ENOMEM;
		}
	}
	ap->buf[i].fb = &ap->buf[i].own;
	return i;
}

/* A shown frame changes size: V4L2 reallocates CAPTURE, so the references
 * move into driver memory first and their buffers go back. */
static int vp9_ap_keep_refs(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	struct vdec_fb_node *node;
	unsigned int i;

	for (i = 0; i < 8; i++) {
		int idx = ap->ref_map[i];
		struct vp9_ap_buf *b;
		struct vdec_fb *src;

		if (idx < 0)
			continue;
		b = &ap->buf[idx];
		src = b->fb;
		if (!src || b->internal)
			continue;
		if (b->own.base_y.size < src->base_y.size ||
		    b->own.base_c.size < src->base_c.size) {
			if (b->own.base_y.va)
				mtk_vcodec_mem_free(inst->ctx, &b->own.base_y);
			if (b->own.base_c.va)
				mtk_vcodec_mem_free(inst->ctx, &b->own.base_c);
			b->own.base_y.size = src->base_y.size;
			b->own.base_c.size = src->base_c.size;
			if (mtk_vcodec_mem_alloc(inst->ctx, &b->own.base_y) ||
			    mtk_vcodec_mem_alloc(inst->ctx, &b->own.base_c))
				return -ENOMEM;
		}
		memcpy(b->own.base_y.va, src->base_y.va, src->base_y.size);
		memcpy(b->own.base_c.va, src->base_c.va, src->base_c.size);
		list_for_each_entry(node, &inst->fb_use_list, list) {
			if (node->fb == src) {
				list_move_tail(&node->list, &inst->fb_free_list);
				break;
			}
		}
		b->fb = &b->own;
		b->internal = true;
	}
	ap->keep_refs = true;
	return 0;
}

static void vp9_ap_display(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	node = list_first_entry_or_null(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
	if (!node)
		return;
	node->fb = fb;
	list_move_tail(&node->list, &inst->fb_disp_list);
}

static void vp9_ap_drop(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	struct vdec_fb_node *node;

	if (!fb)
		return;
	node = list_first_entry_or_null(&inst->available_fb_node_list,
					struct vdec_fb_node, list);
	if (!node)
		return;
	node->fb = fb;
	list_move_tail(&node->list, &inst->fb_free_list);
}

/* Uncompressed frames: the length tables after each plane mark every block raw. */
static void vp9_ap_raw_tables(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	struct mtk_vcodec_mem *m[2] = { &fb->base_y, &fb->base_c };
	u32 ysz = vp9_ap_ysize(inst->ap), off[2] = { ysz, ysz / 2 }, p;

	for (p = 0; p < 2; p++)
		if (m[p]->va && m[p]->size > off[p])
			memset(m[p]->va + off[p], 0xff, m[p]->size - off[p]);
	wmb();
}

/* Probability readback, libvpx's adaptation, then swap_frame_buffers(). */
static void vp9_ap_end(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	struct vp9_adapt *a = inst->adapt;
	bool intra = h->frame_type == VP9_KEY_FRAME || h->intra_only;
	unsigned int i;

	vp9_ap_read_probs(inst, ap->prob_buf.va);
	vp9_tbl_to_fc(ap->prob_buf.va, &ap->fc);
	if (!h->error_res && !h->frame_parallel) {
		a->intra = intra;
		a->tx_select = h->tx_mode == VP9_TX_SELECT;
		a->switchable = h->interp_filter == VP9_SWITCHABLE;
		a->allow_hp = h->allow_hp;
		vp9_read_counters(inst, a->raw);
		vp9_unpack_counts(a->raw, &a->cnt);
		a->pre = ap->ctxs[h->ctx_idx];
		vp9_adapt_probs(a, !intra && ap->last_frame_type == VP9_KEY_FRAME);
		vp9_v4l2_to_fc(&a->v, &ap->fc, intra, a->tx_select, a->switchable, a->allow_hp);
	}
	if (h->refresh_ctx)
		ap->ctxs[h->ctx_idx] = ap->fc;

	for (i = 0; i < 8; i++) {
		if (!(h->refresh_flags & BIT(i)))
			continue;
		if (ap->ref_map[i] >= 0)
			vp9_ap_release(inst, ap->ref_map[i]);
		ap->ref_map[i] = ap->cur;
		ap->buf[ap->cur].ref++;
	}
	if (vp9_ap_raw && !ap->buf[ap->cur].internal)
		vp9_ap_raw_tables(inst, ap->buf[ap->cur].fb);
	if (h->show_frame && !ap->buf[ap->cur].internal)
		vp9_ap_display(inst, ap->buf[ap->cur].fb);
	vp9_ap_release(inst, ap->cur);
	ap->last_w = h->width;
	ap->last_h = h->height;
	ap->last_show = h->show_frame;
}

static int vp9_ap_show_existing(struct vdec_vp9_inst *inst, struct vdec_fb *fb)
{
	struct vp9_ap *ap = inst->ap;
	int idx = vp9_ap_ref_slot(ap, ap->h.existing_idx);
	struct vdec_fb *src;

	if (idx < 0 || !fb)
		return -EINVAL;
	src = ap->buf[idx].fb;
	if (fb->base_y.size < src->base_y.size || fb->base_c.size < src->base_c.size)
		return -EINVAL;
	memcpy(fb->base_y.va, src->base_y.va, src->base_y.size);
	memcpy(fb->base_c.va, src->base_c.va, src->base_c.size);
	if (vp9_ap_raw)
		vp9_ap_raw_tables(inst, fb);
	vp9_ap_display(inst, fb);
	vp9_ap_drop(inst, fb);
	return 0;
}

static int vp9_ap_frame(struct vdec_vp9_inst *inst, struct mtk_vcodec_mem *bs,
			u32 off, u32 size, struct vdec_fb *fb)
{
	struct vp9_ap *ap = inst->ap;
	struct vp9_ap_hdr *h = &ap->h;
	int ret, cur;

	ap->bs_base = bs->dma_addr;
	ap->bs_end = bs->dma_addr + bs->size;
	ap->rd = bs->dma_addr + off;
	ap->frame_end = ap->rd + size;
	ap->va = bs->va + off;
	ap->size = size;

	vp9_ap_sw_reset(inst);
	ret = vp9_ap_init_bs(inst);
	if (ret)
		return ret;
	ret = vp9_ap_parse(inst);
	if (ret == 1)
		return vp9_ap_show_existing(inst, fb);
	if (ret)
		return ret;
	if (fb && (ALIGN(h->width, 64) > ALIGN(ap->pic_w, 64) ||
		   ALIGN(h->height, 64) > ALIGN(ap->pic_h, 64)))
		return -EINVAL;

	cur = vp9_ap_new_buf(inst, fb);
	if (cur < 0)
		return cur;
	ap->cur = cur;
	ap->buf[cur].w = h->width;
	ap->buf[cur].h = h->height;
	if (h->frame_type == VP9_KEY_FRAME || h->intra_only)
		memset(ap->sf, 0, sizeof(ap->sf));

	vp9_ap_set_header(inst);
	ap->fc = ap->ctxs[h->ctx_idx];
	vp9_fc_to_tbl(&ap->fc, ap->prob_buf.va);
	vp9_ap_upload_probs(inst, ap->prob_buf.va);
	VP9W(VDEC_HWG, VP9_HWG_BITS_RST, 1);
	VP9W(VDEC_HWG, VP9_HWG_BITS_RST, 0);
	vp9_ap_compressed(inst);
	vp9_ap_set_pic(inst);
	ret = vp9_ap_set_tiles(inst);
	if (ret) {
		vp9_ap_release(inst, cur);
		return ret;
	}
	VP9W(VDEC_HWG, VP9_HWG_CNT_CLR, 1);
	readl_poll_timeout_atomic(vp9_rb(inst, VDEC_HWG) + VP9_HWG_CNT_CLR, ret, !(ret & 1),
				  0, 10000);
	VP9W(VDEC_TOP, VP9_TOP_SEG_PREFETCH,
	     (VP9R(VDEC_TOP, VP9_TOP_SEG_PREFETCH) & 0xffff0000) | 0x10);

	VP9W(VDEC_TOP, VP9_TOP_TRIG, VP9R(VDEC_TOP, VP9_TOP_TRIG) & ~BIT(1));
	VP9W(VDEC_HWG, VP9_HWG_START, 1);
	if (mtk_vcodec_wait_for_done_ctx(inst->ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, 0))
		mtk_vdec_err(inst->ctx, "VP9 frame: no done interrupt");

	if (vdec_regdump_due()) {
		pr_info("vdecdump vp9 frame %u bs %llx+%x y %llx c %llx type %u show %u refresh %x\n",
			inst->total_frm_cnt, (u64)ap->rd, size,
			(u64)ap->buf[cur].fb->base_y.dma_addr,
			(u64)ap->buf[cur].fb->base_c.dma_addr, h->frame_type,
			h->show_frame, h->refresh_flags);
		/* MISC LD TOP CM AV PP HWB: the parser windows hang the bus */
		vdec_regdump_some(inst->ctx, "vp9", BIT(0) | BIT(1) | BIT(2) | BIT(3) |
				  BIT(5) | BIT(6) | BIT(9));
	}
	vp9_ap_end(inst);
	return 0;
}

static void vp9_ap_set_pic_size(struct vdec_vp9_inst *inst, u32 w, u32 h)
{
	struct vp9_ap *ap = inst->ap;
	struct mtk_vcodec_mem *mem = &ap->mv_buf;

	ap->pic_w = w;
	ap->pic_h = h;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
	mem->size = ((ALIGN(w, 64) / 64) * (ALIGN(h, 64) / 64) + 2) * 36 * 16;
	if (mtk_vcodec_mem_alloc(inst->ctx, mem))
		mem->size = 0;
}

static void vp9_ap_pic(struct vdec_vp9_inst *inst, struct vdec_pic_info *pic)
{
	struct vp9_ap *ap = inst->ap;
	u32 y = vp9_ap_ysize(ap), ytab = (((y + 0xff) >> 8) + 0xbf) & ~0x3fU;

	memset(pic, 0, sizeof(*pic));
	pic->pic_w = ap->pic_w;
	pic->pic_h = ap->pic_h;
	pic->buf_w = ALIGN(ap->pic_w, 64);
	pic->buf_h = ALIGN(ap->pic_h, 64);
	pic->fb_sz[0] = y + ytab;
	pic->fb_sz[1] = y / 2 + ((((ytab >> 1) | 0xf) + 0x80) & ~0x1fU);
	pic->cap_fourcc = V4L2_PIX_FMT_MT21C;
}

static void vp9_ap_flush(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;
	unsigned int i;

	if (ap->keep_refs)
		return;

	for (i = 0; i < 8; i++) {
		if (ap->ref_map[i] >= 0)
			vp9_ap_release(inst, ap->ref_map[i]);
		ap->ref_map[i] = -1;
	}
	ap->have_key = false;
}

/* The superframe index: up to 8 frames, only the last one shown. */
static unsigned int vp9_ap_superframe(const u8 *p, u32 n, u32 *off, u32 *size)
{
	u8 m = n ? p[n - 1] : 0;
	u32 cnt = (m & 7) + 1, bytes = ((m >> 3) & 3) + 1, idx = bytes * cnt + 2;
	u32 i, j, pos = 0;

	if ((m & 0xe0) != 0xc0 || n < idx || p[n - idx] != m)
		goto single;
	for (i = 0; i < cnt; i++) {
		u32 sz = 0;

		for (j = 0; j < bytes; j++)
			sz |= p[n - idx + 1 + i * bytes + j] << (8 * j);
		if (pos + sz > n - idx)
			goto single;
		off[i] = pos;
		size[i] = sz;
		pos += sz;
	}
	return cnt;
single:
	off[0] = 0;
	size[0] = n;
	return 1;
}

/* The size the superframe shows, tracking the reference sizes its frames
 * refresh; start: it begins the stream (key or intra-only). */
static int vp9_ap_sizes(struct vdec_vp9_inst *inst, struct mtk_vcodec_mem *bs, unsigned int n,
			const u32 *off, const u32 *size, u32 *sw, u32 *sh, bool *start)
{
	struct vp9_ap *ap = inst->ap;
	u32 rw[8], rh[8], w, h;
	struct vp9_peek pk;
	unsigned int i, k;

	*sw = *sh = 0;
	*start = false;
	for (k = 0; k < 8; k++) {
		int idx = ap->ref_map[k];

		rw[k] = idx >= 0 ? ap->buf[idx].w : 0;
		rh[k] = idx >= 0 ? ap->buf[idx].h : 0;
	}
	for (i = 0; i < n; i++) {
		if (vp9_cpu_peek(bs->va + off[i], size[i], &pk) || pk.show_existing)
			continue;
		/* A stream may also start on an intra-only frame. */
		if (pk.key || (pk.intra_only && !ap->have_key))
			*start = true;
		else if (!ap->have_key && !*start)
			continue;
		w = pk.w;
		h = pk.h;
		if (pk.size_ref >= 0) {
			w = rw[pk.ref_idx[pk.size_ref]];
			h = rh[pk.ref_idx[pk.size_ref]];
		}
		if (!w || !h)
			return -EINVAL;
		for (k = 0; k < 8; k++)
			if (pk.refresh & BIT(k)) {
				rw[k] = w;
				rh[k] = h;
			}
		if (pk.show) {
			*sw = w;
			*sh = h;
		}
	}
	return 0;
}

static int vp9_ap_decode(struct vdec_vp9_inst *inst, struct mtk_vcodec_mem *bs,
			 struct vdec_fb *fb, bool *res_chg)
{
	struct vp9_ap *ap = inst->ap;
	u32 off[8], size[8], w, h;
	unsigned int n, i;
	struct vp9_peek pk;
	bool start;
	int ret;

	*res_chg = false;
	if (!bs) {
		vp9_ap_flush(inst);
		return 0;
	}
	ap->keep_refs = false;
	n = vp9_ap_superframe(bs->va, bs->size, off, size);
	ret = vp9_ap_sizes(inst, bs, n, off, size, &w, &h, &start);
	if (!ret && (start || (ap->have_key && vp9_ap_raw)) && w &&
	    (w != ap->pic_w || h != ap->pic_h)) {
		/* the CAPTURE buffers follow the shown frame's size */
		if (!start && vp9_ap_keep_refs(inst))
			goto skip_resize;
		vp9_ap_set_pic_size(inst, w, h);
		*res_chg = true;
		vp9_ap_drop(inst, fb);
		return 0;
	}
skip_resize:
	if (!fb)
		return 0;

	for (i = 0; i < n; i++) {
		bool last = i == n - 1;

		if (vp9_cpu_peek(bs->va + off[i], size[i], &pk)) {
			ret = -EINVAL;
			break;
		}
		if (pk.key || pk.intra_only)
			ap->have_key = true;
		if (!ap->have_key)
			continue;
		ret = vp9_ap_frame(inst, bs, off[i], size[i], last ? fb : NULL);
		if (ret) {
			mtk_vdec_err(inst->ctx, "VP9 frame %u.%u: error %d", inst->total_frm_cnt,
				     i, ret);
			break;
		}
		if (last)
			fb = NULL;
	}
	inst->total_frm_cnt++;
	/* A capture buffer nothing was decoded into goes straight back. */
	vp9_ap_drop(inst, fb);
	return 0;
}

static int vdec_vp9_ap_init(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap;
	unsigned int i;

	ap = kvzalloc(sizeof(*ap), GFP_KERNEL);
	inst->adapt = kvzalloc(sizeof(*inst->adapt), GFP_KERNEL);
	if (!ap || !inst->adapt)
		goto err;
	inst->ap = ap;
	ap->seg_buf.size = VP9_SEG_ID_SZ;
	ap->tile_list.size = VP9_AP_TILE_LIST_SZ;
	ap->prob_buf.size = VP9_TBL_WORDS * sizeof(u32);
	if (mtk_vcodec_mem_alloc(inst->ctx, &ap->seg_buf) ||
	    mtk_vcodec_mem_alloc(inst->ctx, &ap->tile_list) ||
	    mtk_vcodec_mem_alloc(inst->ctx, &ap->prob_buf))
		goto err;
	for (i = 0; i < 8; i++)
		ap->ref_map[i] = -1;
	ap->h.frame_type = VP9_KEY_FRAME;
	vp9_ap_defaults(ap);
	for (i = 0; i < 4; i++)
		ap->ctxs[i] = ap->fc;
	init_all_fb_lists(inst);
	inst->ctx->ap_driven = true;
	return 0;
err:
	vdec_vp9_ap_deinit(inst);
	return -ENOMEM;
}

static void vdec_vp9_ap_deinit(struct vdec_vp9_inst *inst)
{
	struct vp9_ap *ap = inst->ap;

	if (ap) {
		vp9_ap_free_internal(inst);
		if (ap->mv_buf.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->mv_buf);
		if (ap->seg_buf.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->seg_buf);
		if (ap->tile_list.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->tile_list);
		if (ap->prob_buf.va)
			mtk_vcodec_mem_free(inst->ctx, &ap->prob_buf);
		kvfree(ap);
		inst->ap = NULL;
	}
	kvfree(inst->adapt);
	inst->adapt = NULL;
}

static void vdec_vp9_deinit(void *h_vdec)
{
	struct vdec_vp9_inst *inst = (struct vdec_vp9_inst *)h_vdec;
	struct mtk_vcodec_mem *mem;
	int ret = 0;

	if (inst->ap) {
		vdec_vp9_ap_deinit(inst);
		vp9_free_inst(inst);
		return;
	}

	ret = vpu_dec_deinit(&inst->vpu);
	if (ret)
		mtk_vdec_err(inst->ctx, "vpu_dec_deinit failed");

	mem = &inst->mv_buf;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	mem = &inst->seg_id_buf;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);

	vp9_free_all_sf_ref_fb(inst);
	kvfree(inst->adapt);
	vp9_free_inst(inst);
}

static int vdec_vp9_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_vp9_inst *inst;

	inst = vp9_alloc_inst(ctx);
	if (!inst)
		return -ENOMEM;

	inst->total_frm_cnt = 0;
	inst->ctx = ctx;

	if (vp9_dec_ap) {
		if (vdec_vp9_ap_init(inst)) {
			vp9_free_inst(inst);
			return -ENOMEM;
		}
		ctx->drv_handle = inst;
		return 0;
	}

	inst->vpu.id = IPI_VDEC_VP9;
	inst->vpu.ctx = ctx;

	if (vpu_dec_init(&inst->vpu)) {
		mtk_vdec_err(inst->ctx, "vp9_dec_vpu_init failed");
		goto err_deinit_inst;
	}

	inst->vsi = (struct vdec_vp9_vsi *)inst->vpu.vsi;

	inst->vsi->show_frame |= BIT(3);
	/* Without it the firmware keeps adapting: slower, still correct. */
	inst->adapt = kvzalloc(sizeof(*inst->adapt), GFP_KERNEL);

	init_all_fb_lists(inst);

	ctx->drv_handle = inst;
	return 0;

err_deinit_inst:
	vp9_free_inst(inst);

	return -EINVAL;
}

static int vdec_vp9_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			   struct vdec_fb *fb, bool *res_chg)
{
	int ret = 0;
	struct vdec_vp9_inst *inst = (struct vdec_vp9_inst *)h_vdec;
	struct vdec_vp9_vsi *vsi = inst->vsi;
	u32 data[3];
	int i;

	*res_chg = false;

	if (inst->ap)
		return vp9_ap_decode(inst, bs, fb, res_chg);

	if ((bs == NULL) && (fb == NULL)) {
		mtk_vdec_debug(inst->ctx, "[EOS]");
		vp9_reset(inst);
		return ret;
	}

	if (bs == NULL) {
		mtk_vdec_err(inst->ctx, "bs == NULL");
		return -EINVAL;
	}

	mtk_vdec_debug(inst->ctx, "Input BS Size = %zu", bs->size);

	while (1) {
		struct vdec_fb *cur_fb = NULL;

		data[0] = *((unsigned int *)bs->va);
		data[1] = *((unsigned int *)(bs->va + 4));
		data[2] = *((unsigned int *)(bs->va + 8));

		vsi->bs = *bs;

		if (fb)
			vsi->fb = *fb;

		if (!vsi->sf_init) {
			unsigned int sf_bs_sz;
			unsigned int sf_bs_off;
			unsigned char *sf_bs_src;
			unsigned char *sf_bs_dst;

			sf_bs_sz = bs->size > VP9_SUPER_FRAME_BS_SZ ?
					VP9_SUPER_FRAME_BS_SZ : bs->size;
			sf_bs_off = VP9_SUPER_FRAME_BS_SZ - sf_bs_sz;
			sf_bs_src = bs->va + bs->size - sf_bs_sz;
			sf_bs_dst = vsi->sf_bs_buf + sf_bs_off;
			memcpy(sf_bs_dst, sf_bs_src, sf_bs_sz);
		} else {
			if ((vsi->sf_frm_cnt > 0) &&
				(vsi->sf_frm_idx < vsi->sf_frm_cnt)) {
				unsigned int idx = vsi->sf_frm_idx;

				memcpy((void *)bs->va,
					(void *)(bs->va +
					vsi->sf_frm_offset[idx]),
					vsi->sf_frm_sz[idx]);
			}
		}

		if (!(vsi->show_frame & BIT(4)))
			memset(inst->seg_id_buf.va, 0, inst->seg_id_buf.size);

		ret = vpu_dec_start(&inst->vpu, data, 3);
		if (ret) {
			mtk_vdec_err(inst->ctx, "vpu_dec_start failed");
			goto DECODE_ERROR;
		}

		if (vsi->show_frame & BIT(1)) {
			memset(inst->seg_id_buf.va, 0, inst->seg_id_buf.size);

			if (vsi->show_frame & BIT(2)) {
				ret = vpu_dec_start(&inst->vpu, NULL, 0);
				if (ret) {
					mtk_vdec_err(inst->ctx, "vpu trig decoder failed");
					goto DECODE_ERROR;
				}
			}
		}

		ret = validate_vsi_array_indexes(inst, vsi);
		if (ret) {
			mtk_vdec_err(inst->ctx, "Invalid values from VPU.");
			goto DECODE_ERROR;
		}

		if (vsi->resolution_changed) {
			if (!vp9_alloc_work_buf(inst)) {
				ret = -EIO;
				goto DECODE_ERROR;
			}
		}

		if (vsi->sf_frm_cnt > 0) {
			cur_fb = &vsi->sf_ref_fb[vsi->sf_next_ref_fb_idx].fb;

			if (vsi->sf_frm_idx < vsi->sf_frm_cnt)
				inst->cur_fb = cur_fb;
			else
				inst->cur_fb = fb;
		} else {
			inst->cur_fb = fb;
		}

		vsi->frm_bufs[vsi->new_fb_idx].buf.fb = inst->cur_fb;
		if (!vp9_is_sf_ref_fb(inst, inst->cur_fb))
			vp9_add_to_fb_use_list(inst, inst->cur_fb);

		mtk_vdec_debug(inst->ctx, "[#pic %d]", vsi->frm_num);

		if (vsi->show_existing_frame)
			mtk_vdec_debug(inst->ctx,
				       "drv->new_fb_idx=%d, drv->frm_to_show_idx=%d",
				       vsi->new_fb_idx, vsi->frm_to_show_idx);

		if (vsi->show_existing_frame && (vsi->frm_to_show_idx <
					VP9_MAX_FRM_BUF_NUM)) {
			mtk_vdec_debug(inst->ctx,
				       "Skip Decode drv->new_fb_idx=%d, drv->frm_to_show_idx=%d",
				       vsi->new_fb_idx, vsi->frm_to_show_idx);

			vp9_ref_cnt_fb(inst, &vsi->new_fb_idx,
					vsi->frm_to_show_idx);
		}

		/* VPU assign the buffer pointer in its address space,
		 * reassign here
		 */
		for (i = 0; i < ARRAY_SIZE(vsi->frm_refs); i++) {
			unsigned int idx = vsi->frm_refs[i].idx;

			vsi->frm_refs[i].buf = &vsi->frm_bufs[idx].buf;
		}

		if (vsi->resolution_changed) {
			*res_chg = true;
			mtk_vdec_debug(inst->ctx, "VDEC_ST_RESOLUTION_CHANGED");

			ret = 0;
			goto DECODE_ERROR;
		}

		if (!vp9_decode_end_proc(inst)) {
			mtk_vdec_err(inst->ctx, "vp9_decode_end_proc");
			ret = -EINVAL;
			goto DECODE_ERROR;
		}

		if (vp9_is_last_sub_frm(inst))
			break;

	}
	inst->total_frm_cnt++;

DECODE_ERROR:
	if (ret < 0)
		vp9_add_to_fb_free_list(inst, fb);

	return ret;
}

static void get_crop_info(struct vdec_vp9_inst *inst, struct v4l2_rect *cr)
{
	cr->left = 0;
	cr->top = 0;
	cr->width = inst->vsi->pic_w;
	cr->height = inst->vsi->pic_h;
	mtk_vdec_debug(inst->ctx, "get crop info l=%d, t=%d, w=%d, h=%d\n",
		       cr->left, cr->top, cr->width, cr->height);
}

static int vdec_vp9_get_param(void *h_vdec, enum vdec_get_param_type type,
			      void *out)
{
	struct vdec_vp9_inst *inst = (struct vdec_vp9_inst *)h_vdec;
	int ret = 0;

	switch (type) {
	case GET_PARAM_DISP_FRAME_BUFFER:
		get_disp_fb(inst, out);
		break;
	case GET_PARAM_FREE_FRAME_BUFFER:
		get_free_fb(inst, out);
		break;
	case GET_PARAM_PIC_INFO:
		if (inst->ap)
			vp9_ap_pic(inst, out);
		else
			get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		*((unsigned int *)out) = MAX_VP9_DPB_SIZE;
		break;
	case GET_PARAM_CROP_INFO:
		if (inst->ap) {
			struct v4l2_rect *cr = out;

			cr->left = cr->top = 0;
			cr->width = inst->ap->pic_w;
			cr->height = inst->ap->pic_h;
		} else {
			get_crop_info(inst, out);
		}
		break;
	default:
		mtk_vdec_err(inst->ctx, "not supported param type %d", type);
		ret = -EINVAL;
		break;
	}

	return ret;
}

const struct vdec_common_if vdec_vp9_if = {
	.init		= vdec_vp9_init,
	.decode		= vdec_vp9_decode,
	.get_param	= vdec_vp9_get_param,
	.deinit		= vdec_vp9_deinit,
};
