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

static void vdec_vp9_deinit(void *h_vdec)
{
	struct vdec_vp9_inst *inst = (struct vdec_vp9_inst *)h_vdec;
	struct mtk_vcodec_mem *mem;
	int ret = 0;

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
		get_pic_info(inst, out);
		break;
	case GET_PARAM_DPB_SIZE:
		*((unsigned int *)out) = MAX_VP9_DPB_SIZE;
		break;
	case GET_PARAM_CROP_INFO:
		get_crop_info(inst, out);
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
