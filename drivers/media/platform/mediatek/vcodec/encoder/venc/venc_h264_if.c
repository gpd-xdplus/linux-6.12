// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Jungchang Tsao <jungchang.tsao@mediatek.com>
 *         Daniel Hsiao <daniel.hsiao@mediatek.com>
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

static const char h264_filler_marker[] = {0x0, 0x0, 0x0, 0x1, 0xc};

#define H264_FILLER_MARKER_SIZE ARRAY_SIZE(h264_filler_marker)
#define VENC_PIC_BITSTREAM_BYTE_CNT 0x0098

/*
 * enum venc_h264_frame_type - h264 encoder output bitstream frame type
 */
enum venc_h264_frame_type {
	VENC_H264_IDR_FRM,
	VENC_H264_I_FRM,
	VENC_H264_P_FRM,
	VENC_H264_B_FRM,
};

/*
 * enum venc_h264_vpu_work_buf - h264 encoder buffer index
 */
enum venc_h264_vpu_work_buf {
	VENC_H264_VPU_WORK_BUF_RC_INFO,
	VENC_H264_VPU_WORK_BUF_RC_CODE,
	VENC_H264_VPU_WORK_BUF_REC_LUMA,
	VENC_H264_VPU_WORK_BUF_REC_CHROMA,
	VENC_H264_VPU_WORK_BUF_REF_LUMA,
	VENC_H264_VPU_WORK_BUF_REF_CHROMA,
	VENC_H264_VPU_WORK_BUF_MV_INFO_1,
	VENC_H264_VPU_WORK_BUF_MV_INFO_2,
	VENC_H264_VPU_WORK_BUF_SKIP_FRAME,
	VENC_H264_VPU_WORK_BUF_MAX,
};

/*
 * enum venc_h264_bs_mode - for bs_mode argument in h264_enc_vpu_encode
 */
enum venc_h264_bs_mode {
	H264_BS_MODE_SPS,
	H264_BS_MODE_PPS,
	H264_BS_MODE_FRAME,
};

/*
 * struct venc_h264_vpu_config - Structure for h264 encoder configuration
 *                               AP-W/R : AP is writer/reader on this item
 *                               VPU-W/R: VPU is write/reader on this item
 * @input_fourcc: input fourcc
 * @bitrate: target bitrate (in bps)
 * @pic_w: picture width. Picture size is visible stream resolution, in pixels,
 *         to be used for display purposes; must be smaller or equal to buffer
 *         size.
 * @pic_h: picture height
 * @buf_w: buffer width. Buffer size is stream resolution in pixels aligned to
 *         hardware requirements.
 * @buf_h: buffer height
 * @gop_size: group of picture size (idr frame)
 * @intra_period: intra frame period
 * @framerate: frame rate in fps
 * @profile: as specified in standard
 * @level: as specified in standard
 * @wfd: WFD mode 1:on, 0:off
 */
struct venc_h264_vpu_config {
	u32 input_fourcc;
	u32 bitrate;
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 gop_size;
	u32 intra_period;
	u32 framerate;
	u32 profile;
	u32 level;
	u32 wfd;
};

/*
 * struct venc_h264_vpu_buf - Structure for buffer information
 *                            AP-W/R : AP is writer/reader on this item
 *                            VPU-W/R: VPU is write/reader on this item
 * @iova: IO virtual address
 * @vpua: VPU side memory addr which is used by RC_CODE
 * @size: buffer size (in bytes)
 */
struct venc_h264_vpu_buf {
	u32 iova;
	u32 vpua;
	u32 size;
};

/*
 * struct venc_h264_vsi - Structure for VPU driver control and info share
 *                        AP-W/R : AP is writer/reader on this item
 *                        VPU-W/R: VPU is write/reader on this item
 * This structure is allocated in VPU side and shared to AP side.
 * @config: h264 encoder configuration
 * @work_bufs: working buffer information in VPU side
 * The work_bufs here is for storing the 'size' info shared to AP side.
 * The similar item in struct venc_h264_inst is for memory allocation
 * in AP side. The AP driver will copy the 'size' from here to the one in
 * struct mtk_vcodec_mem, then invoke mtk_vcodec_mem_alloc to allocate
 * the buffer. After that, bypass the 'dma_addr' to the 'iova' field here for
 * register setting in VPU side.
 */
struct venc_h264_vsi {
	struct venc_h264_vpu_config config;
	struct venc_h264_vpu_buf work_bufs[VENC_H264_VPU_WORK_BUF_MAX];
};

/**
 * struct venc_h264_vpu_config_ext - Structure for h264 encoder configuration
 *                                   AP-W/R : AP is writer/reader on this item
 *                                   VPU-W/R: VPU is write/reader on this item
 * @input_fourcc: input fourcc
 * @bitrate: target bitrate (in bps)
 * @pic_w: picture width. Picture size is visible stream resolution, in pixels,
 *         to be used for display purposes; must be smaller or equal to buffer
 *         size.
 * @pic_h: picture height
 * @buf_w: buffer width. Buffer size is stream resolution in pixels aligned to
 *         hardware requirements.
 * @buf_h: buffer height
 * @gop_size: group of picture size (idr frame)
 * @intra_period: intra frame period
 * @framerate: frame rate in fps
 * @profile: as specified in standard
 * @level: as specified in standard
 * @wfd: WFD mode 1:on, 0:off
 * @max_qp: max quant parameter
 * @min_qp: min quant parameter
 * @reserved: reserved configs
 */
struct venc_h264_vpu_config_ext {
	u32 input_fourcc;
	u32 bitrate;
	u32 pic_w;
	u32 pic_h;
	u32 buf_w;
	u32 buf_h;
	u32 gop_size;
	u32 intra_period;
	u32 framerate;
	u32 profile;
	u32 level;
	u32 wfd;
	u32 max_qp;
	u32 min_qp;
	u32 reserved[8];
};

/**
 * struct venc_h264_vpu_buf_34 - Structure for 34-bit buffer information
 *                               AP-W/R : AP is writer/reader on this item
 *                               VPU-W/R: VPU is write/reader on this item
 * @iova: 34-bit IO virtual address
 * @vpua: VPU side memory addr which is used by RC_CODE
 * @size: buffer size (in bytes)
 */
struct venc_h264_vpu_buf_34 {
	u64 iova;
	u32 vpua;
	u32 size;
};

/**
 * struct venc_h264_vsi_34 - Structure for VPU driver control and info share
 *                           Used for 34-bit iova sharing
 * @config: h264 encoder configuration
 * @work_bufs: working buffer information in VPU side
 */
struct venc_h264_vsi_34 {
	struct venc_h264_vpu_config_ext config;
	struct venc_h264_vpu_buf_34 work_bufs[VENC_H264_VPU_WORK_BUF_MAX];
};

/*
 * struct venc_h264_inst - h264 encoder AP driver instance
 * @hw_base: h264 encoder hardware register base
 * @work_bufs: working buffer
 * @pps_buf: buffer to store the pps bitstream
 * @work_buf_allocated: working buffer allocated flag
 * @frm_cnt: encoded frame count
 * @prepend_hdr: when the v4l2 layer send VENC_SET_PARAM_PREPEND_HEADER cmd
 *  through h264_enc_set_param interface, it will set this flag and prepend the
 *  sps/pps in h264_enc_encode function.
 * @vpu_inst: VPU instance to exchange information between AP and VPU
 * @vsi: driver structure allocated by VPU side and shared to AP side for
 *	 control and info share
 * @vsi_34: driver structure allocated by VPU side and shared to AP side for
 *	 control and info share, used for 34-bit iova sharing.
 * @ctx: context for v4l2 layer integration
 */
struct venc_h264_inst {
	void __iomem *hw_base;
	struct mtk_vcodec_mem work_bufs[VENC_H264_VPU_WORK_BUF_MAX];
	struct mtk_vcodec_mem pps_buf;
	bool work_buf_allocated;
	unsigned int frm_cnt;
	unsigned int skip_frm_cnt;
	unsigned int prepend_hdr;
	struct venc_vpu_inst vpu_inst;
	struct venc_h264_vsi *vsi;
	struct venc_h264_vsi_34 *vsi_34;
	struct mtk_vcodec_enc_ctx *ctx;
	bool ap;
	bool first_sps;
	u32 *st;
	/* AP rate control: the RC engine and its microcode stay off */
	bool rc_sw;
	bool key;
	u32 qp;
	u64 cplx_i;
	u64 cplx_p;
	s64 rc_debt;
};

static bool h264_enc_dump;
module_param(h264_enc_dump, bool, 0644);
MODULE_PARM_DESC(h264_enc_dump, "Log VENC 0x000-0x1fc and the VPU instance after each VPU encode call");

/* The VPU-side instance: the VSI, then the firmware's private words. */
#define H264_DUMP_INST_WORDS	0x60

static void h264_enc_dump_state(struct venc_h264_inst *inst, int mode)
{
	u32 *v = (u32 *)inst->vsi;
	int i;

	for (i = 0; i < 0x200; i += 0x20)
		pr_info("h264regs m%d %03x: %08x %08x %08x %08x %08x %08x %08x %08x\n", mode, i,
			readl(inst->hw_base + i), readl(inst->hw_base + i + 4),
			readl(inst->hw_base + i + 8), readl(inst->hw_base + i + 12),
			readl(inst->hw_base + i + 16), readl(inst->hw_base + i + 20),
			readl(inst->hw_base + i + 24), readl(inst->hw_base + i + 28));
	for (i = 0; i < H264_DUMP_INST_WORDS; i += 8)
		pr_info("h264inst m%d %02x: %08x %08x %08x %08x %08x %08x %08x %08x\n", mode, i,
			v[i], v[i + 1], v[i + 2], v[i + 3], v[i + 4], v[i + 5], v[i + 6], v[i + 7]);
}

/*
 * AP-driven H.264 encode: the work the VPU firmware does for IPI_VENC_H264,
 * done here so the encoder runs without the VPU.
 *
 * st[] is the firmware's 0x114-byte instance, indexed as the firmware indexes
 * it: struct venc_h264_vsi (config, then the work buffer table) followed by
 * private words. The functions below follow the firmware's set_param (PMEM
 * 0x9df0), sequence setup (0x94f4), job start (0x96ec) and encode (0x978c).
 *
 * The rate-control engine still runs the microcode the firmware carries
 * (RC_CODE, copied from VPU data memory as before).
 */
static bool h264_enc_ap = true;
module_param(h264_enc_ap, bool, 0644);
MODULE_PARM_DESC(h264_enc_ap, "Encode H.264 from the AP; 0 uses the VPU (new sessions)");

static bool h264_enc_aprc = true;
module_param(h264_enc_aprc, bool, 0644);
MODULE_PARM_DESC(h264_enc_aprc, "AP-driven H.264: the AP picks each frame's QP (1) or the RC microcode does (0)");

static bool h264_enc_rctrace;
module_param(h264_enc_rctrace, bool, 0644);

#define H264_RC_MIN_QP		10
#define H264_RC_MAX_QP		51
#define H264_RC_FIXED_QP	28

#define H264_AP_ST_WORDS	69
/* config: VSI words 0..11 */
#define H_FOURCC		0
#define H_BITRATE		1
#define H_PIC_W			2
#define H_PIC_H			3
#define H_BUF_W			4
#define H_BUF_H			5
#define H_GOP			6
#define H_IPERIOD		7
#define H_FPS			8
#define H_PROFILE		9
#define H_LEVEL			10
/* work_bufs[n]: VSI words 12 + 3n (iova), +1 (vpua), +2 (size) */
#define H_WB_IOVA(n)		(12 + 3 * (n))
#define H_WB_VPUA(n)		(13 + 3 * (n))
#define H_WB_SIZE(n)		(14 + 3 * (n))
/* private */
#define H_W			0x2a
#define H_H			0x2b
#define H_FMT			0x2c
#define H_STRIDE		0x2d
#define H_STRIDE_H		0x2e
#define H_IPERIOD_RUN		0x2f
#define H_R30			0x30
#define H_R31			0x31
#define H_R32			0x32
#define H_KBPS			0x33
#define H_FPS_RUN		0x34
#define H_R35			0x35
#define H_PROFILE_RUN		0x36
#define H_LEVEL_RUN		0x37
#define H_GOP_RUN		0x38
#define H_R39			0x39
#define H_HD30			0x3a
#define H_FRAME			0x3b
#define H_FRAME_BASE		0x3c
#define H_PARITY		0x3d
#define H_TOGGLE		0x3e
#define H_SKIP			0x40
#define H_SKIP_BUF		0x41

static inline void h264_ap_write(struct venc_h264_inst *inst, u32 reg, u32 val)
{
	writel(val, inst->hw_base + reg);
}

/* MD32 divide: a zero divisor leaves the dividend as the remainder. */
static inline u32 h264_ap_mod(u32 a, u32 b)
{
	return b ? a % b : a;
}

/* Phase in an intra period or GOP; 0 means "every 32768 frames". */
static inline u32 h264_ap_phase(u32 cnt, u32 period)
{
	return period ? cnt % period : cnt & 0x7fff;
}

static u32 h264_ap_param_value(enum venc_set_param_type type, struct venc_enc_param *p)
{
	switch (type) {
	case VENC_SET_PARAM_ADJUST_BITRATE:
		return p->bitrate;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		return p->frm_rate;
	case VENC_SET_PARAM_GOP_SIZE:
		return p->gop_size;
	case VENC_SET_PARAM_INTRA_PERIOD:
		return p->intra_period;
	default:
		return 0;
	}
}

static int h264_ap_set_param(struct venc_h264_inst *inst, u32 type, u32 data)
{
	u32 *s = inst->st;
	u32 fmt, mbw, mbs2, mv;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
		s[H_FRAME] = 0xffffffff;
		s[H_FRAME_BASE] = 0;
		return 0;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		s[H_KBPS] = clamp_t(u32, data / 1000, 0x40, 60000);
		return 0;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		s[H_FPS_RUN] = data;
		return 0;
	case VENC_SET_PARAM_GOP_SIZE:
		s[H_FRAME] = 0xffffffff;
		s[H_GOP] = data;
		s[H_GOP_RUN] = data;
		s[H_FRAME_BASE] = 0;
		return 0;
	case VENC_SET_PARAM_INTRA_PERIOD:
		s[H_FRAME] = 0xffffffff;
		s[H_IPERIOD] = data;
		s[H_IPERIOD_RUN] = data;
		s[H_FRAME_BASE] = 0;
		return 0;
	default:
		/* Skip frames: the firmware composes them from its own tables. */
		return -EINVAL;
	}

	s[H_W] = s[H_PIC_W];
	s[H_H] = s[H_PIC_H];
	switch (s[H_FOURCC]) {
	case 3:
	case 5:
	case 10:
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
	s[H_FMT] = fmt;
	s[H_KBPS] = s[H_BITRATE] / 1000;
	s[H_STRIDE_H] = s[H_BUF_H];
	s[H_STRIDE] = s[H_BUF_W];
	s[H_IPERIOD_RUN] = s[H_IPERIOD];
	s[H_R32] = 1;
	s[H_R35] = 1;
	s[H_R39] = 1;
	s[H_R30] = 3;
	s[H_R31] = 4;
	s[H_GOP_RUN] = s[H_GOP];
	s[H_LEVEL_RUN] = s[H_LEVEL];
	s[H_PROFILE_RUN] = s[H_PROFILE];
	s[H_FPS_RUN] = s[H_FPS];
	/* Profile adjustments (PMEM 0xa060). */
	if (s[H_PROFILE_RUN] == 66) {
		s[H_R35] = 0;
		s[H_R32] = 0;
	}
	if (s[H_PROFILE_RUN] != 100 || !s[H_R32]) {
		s[H_R30] = 0;
		s[H_R31] = 0;
		s[H_R39] = 0;
	}
	s[H_HD30] = s[H_FPS_RUN] == 30 && s[H_W] == 1920 && s[H_H] <= 1088;

	mbw = (s[H_W] + 0xf) >> 4;
	mbs2 = mbw * ((s[H_H] + 0x1f) >> 5) * 2;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_RC_CODE)] = 0x3b000;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_RC_INFO)] = 0x400;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REC_LUMA)] = mbs2 * 0x100;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_RC_CODE)] = 0x4040;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_RC_INFO)] = 0;
	if (s[H_HD30])
		s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REC_LUMA)] =
			((((((mbw * 0x309 + 0x3ff) >> 10) + ((mbw * 0x91b + 0x3ff) >> 10)) * 0x80 *
			   ((s[H_H] + 0xf) >> 4)) >> 4) + 0x20) * 0x10;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_REC_LUMA)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REC_CHROMA)] = mbs2 * 0x80;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_REC_CHROMA)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REF_LUMA)] =
		s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REC_LUMA)];
	mv = ((((s[H_W] + 0x7f) >> 7) * 8 * ((s[H_H] + 0xf) >> 4) * 4 + 0x3f) & ~0x3fu) << 1;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_REF_LUMA)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_REF_CHROMA)] = mbs2 * 0x80;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_REF_CHROMA)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_MV_INFO_1)] = mv;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_MV_INFO_1)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_MV_INFO_2)] = mv;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_MV_INFO_2)] = 0;
	s[H_WB_SIZE(VENC_H264_VPU_WORK_BUF_SKIP_FRAME)] = 0x10;
	s[H_WB_VPUA(VENC_H264_VPU_WORK_BUF_SKIP_FRAME)] = 0;
	return 0;
}

/* Sequence block (PMEM 0x94f4); -EINVAL where the firmware returns -1. */
static int h264_ap_seq(struct venc_h264_inst *inst)
{
	u32 *s = inst->st;
	u32 fmt = s[H_FMT], ls, cs, pad, prof, kbps, fps, mbw;

	if (inst->rc_sw) {
		/* I QP in 0x004[31:26], P QP in 0x008[15:10] */
		h264_ap_write(inst, 0x004, s[H_GOP_RUN] + s[H_IPERIOD_RUN] * 0x4000 + (inst->qp << 26));
		h264_ap_write(inst, 0x008, (0x626e5fae & ~(0x3fu << 10)) | inst->qp << 10);
	} else {
		h264_ap_write(inst, 0x004, s[H_GOP_RUN] + s[H_IPERIOD_RUN] * 0x4000 + 0x58000000);
		h264_ap_write(inst, 0x008, 0x626e5fae);
	}
	h264_ap_write(inst, 0x00c, s[H_R31] * 0x800000 + s[H_R30] * 0x20000000 + 0xc0e0000);
	h264_ap_write(inst, 0x024, ((s[H_W] + 0xf) >> 4) + ((s[H_H] + 0xf) >> 4) * 0x10000);

	if (fmt != 0 && fmt != 3 && fmt != 4)
		return -EINVAL;
	ls = (s[H_STRIDE] + 0xf) >> 4;
	cs = ls;
	if (fmt == 3 && s[H_FOURCC] != 3) {
		if (s[H_FOURCC] == 5)
			cs = (((s[H_STRIDE] >> 1) + 0xf) & ~0xfu) >> 3;
		else if (s[H_FOURCC] == 10)
			cs = s[H_STRIDE] >> 4;
		else
			cs = 0;
	}
	pad = s[H_STRIDE] - s[H_W];
	if (pad == 0x10)
		pad = 0;
	else if (pad > 0x10)
		pad -= 0x10;
	h264_ap_write(inst, 0x028, pad * 0x20 + ls * 0x800 + cs * 0x100000 + fmt * 0x20000000 +
		      (((s[H_H] + 0xf) & ~0xfu) - s[H_H]));
	h264_ap_write(inst, 0x02c, ((s[H_W] + 0xf) >> 4) * ((s[H_H] + 0xf) >> 4));

	switch (s[H_PROFILE_RUN]) {
	case 66:
		prof = 0;
		break;
	case 77:
		prof = 1;
		break;
	case 100:
		prof = 2;
		break;
	default:
		return -EINVAL;
	}
	h264_ap_write(inst, 0x030, s[H_R39] * 0x200000 + s[H_LEVEL_RUN] * 0x400000 +
		      prof * 0x20000000 + s[H_R32] * 0x80000000);
	kbps = s[H_KBPS];
	fps = s[H_FPS_RUN];
	if (fps == 120) {
		kbps >>= 2;
		fps = 30;
	}
	h264_ap_write(inst, 0x048, inst->rc_sw ? 0 : kbps + 0x40000);
	h264_ap_write(inst, 0x04c, fps * 0x10000 + (inst->rc_sw ? 0 : 0x503));
	h264_ap_write(inst, 0x050, 0x3300);
	h264_ap_write(inst, 0x0f4, 0);
	h264_ap_write(inst, 0x0fc, 0);
	if (s[H_HD30]) {
		mbw = (s[H_W] + 0xf) >> 4;
		h264_ap_write(inst, 0x1c0, 0x11);
		h264_ap_write(inst, 0x1c4, ((mbw * 0x309 + 0x3ff) >> 10) * 0x10000 +
			      ((mbw * 0x91b + 0x3ff) >> 10) * 0x10001);
	}
	return 0;
}

/* Job start (PMEM 0x96ec): the command word for SPS, PPS or a frame. */
static void h264_ap_start(struct venc_h264_inst *inst, int mode)
{
	u32 v = 0x2000000;

	if (mode == H264_BS_MODE_SPS) {
		v += inst->first_sps ? 0x80000 : 0;
		inst->first_sps = false;
	} else if (mode == H264_BS_MODE_FRAME && !inst->rc_sw) {
		v += 0xd200000 + (inst->st[H_FRAME] ? 0x800000 : 0x400000);
	}
	/* bit 4 runs the RC engine */
	h264_ap_write(inst, 0x000, v + (inst->rc_sw ? 0 : 0x10));
}

/* 2^(k/6) x1000: QP steps of 6 halve the bits. */
static const u16 h264_pow6[6] = { 1000, 1122, 1260, 1414, 1587, 1782 };

static u64 h264_qscale(u32 qp)
{
	return (u64)h264_pow6[qp % 6] << (qp / 6);
}

static u32 h264_rc_fps(struct venc_h264_inst *inst)
{
	return inst->st[H_FPS_RUN] ? inst->st[H_FPS_RUN] : 30;
}

/*
 * AP rate control, as HEVC's: the lowest QP whose predicted GOP fits the
 * budget, the debt repaid over two seconds; bits = complexity / 2^(QP/6).
 */
static void h264_rc_pick(struct venc_h264_inst *inst)
{
	u32 fps = h264_rc_fps(inst), n = inst->st[H_GOP_RUN] ? inst->st[H_GOP_RUN] : 2 * fps;
	u64 frame_bits = (u64)inst->st[H_KBPS] * 1000 / fps;
	u32 left = n - inst->st[H_FRAME] % n;
	u64 cplx, budget;
	s64 b;
	int qp, lo, hi;

	if (!inst->st[H_KBPS] || !inst->cplx_i)
		return;
	if (!inst->cplx_p)
		inst->cplx_p = inst->cplx_i / 4;
	/* the rest of this GOP, then a whole one at the same QP */
	cplx = (inst->key ? inst->cplx_i : inst->cplx_p) +
	       (u64)(left - 1 + n - 1) * inst->cplx_p + inst->cplx_i;
	b = (s64)frame_bits * (left + n);
	b -= div_s64(inst->rc_debt * (left + n), 2 * fps);
	budget = max_t(s64, b, frame_bits * (left + n) / 4);

	lo = max_t(int, (int)inst->qp - 4, H264_RC_MIN_QP);
	hi = min_t(int, (int)inst->qp + 4, H264_RC_MAX_QP);
	for (qp = lo; qp < hi; qp++)
		if (div64_u64(cplx * 1000, h264_qscale(qp)) <= budget)
			break;
	inst->qp = qp;
}

/* First frame: QP 30 codes about 0.072 bits per pixel, 2^(1/6) per step. */
static u32 h264_rc_start_qp(struct venc_h264_inst *inst)
{
	u64 px = (u64)h264_rc_fps(inst) * inst->st[H_PIC_W] * inst->st[H_PIC_H];
	u64 mbpp;
	u32 qp;

	if (!inst->st[H_KBPS] || !px)
		return H264_RC_FIXED_QP;
	mbpp = div64_u64((u64)inst->st[H_KBPS] * 1000000, px);
	for (qp = H264_RC_MIN_QP; qp < H264_RC_MAX_QP; qp++)
		if (h264_qscale(qp) * mbpp >= h264_qscale(30) * 72)
			break;
	return qp;
}

static void h264_rc_update(struct venc_h264_inst *inst, u32 bytes)
{
	u64 bits = (u64)bytes * 8, c = div64_u64(bits * h264_qscale(inst->qp), 1000);

	if (!inst->st[H_KBPS])
		return;
	inst->rc_debt += bits - (u64)inst->st[H_KBPS] * 1000 / h264_rc_fps(inst);
	if (h264_enc_rctrace)
		pr_info("XDH264E rc frame %u %c qp %u bits %llu debt %lld\n", inst->st[H_FRAME],
			inst->key ? 'I' : 'P', inst->qp, bits, inst->rc_debt);
	if (inst->key)
		inst->cplx_i = inst->cplx_i ? (inst->cplx_i + c) / 2 : c;
	else
		inst->cplx_p = inst->cplx_p ? (inst->cplx_p * 3 + c) / 4 : c;
}

/* Encode one SPS, PPS or frame (PMEM 0x978c). */
static int h264_ap_encode(struct venc_h264_inst *inst, int mode, struct venc_frm_buf *frm_buf,
			  struct mtk_vcodec_mem *bs_buf)
{
	u32 *s = inst->st;
	u32 cnt, ip, gop, mid, keyb, tog, last, r01c, in1, in2;
	bool idr, key;
	int ret, i;

	inst->vpu_inst.state = VEN_IPI_MSG_ENC_STATE_FRAME;
	inst->vpu_inst.is_key_frm = 0;
	inst->vpu_inst.bs_size = 0;

	if (mode == H264_BS_MODE_SPS || mode == H264_BS_MODE_PPS) {
		h264_ap_write(inst, 0x0a8, 0);
		h264_ap_write(inst, 0x0a8, 0);
		h264_ap_write(inst, 0x0a8, 1);
		ret = h264_ap_seq(inst);
		if (ret)
			return ret;
		if (mode == H264_BS_MODE_SPS) {
			h264_ap_write(inst, 0x180, 0x80000001);
			for (i = 0x184; i <= 0x1a0; i += 4)
				h264_ap_write(inst, i, 0);
			h264_ap_write(inst, 0x1a4, 0x40084022);
		}
		h264_ap_write(inst, 0x068, bs_buf->size >> 7);
		h264_ap_write(inst, 0x064, (u32)bs_buf->dma_addr >> 4);
		h264_ap_start(inst, mode);
		h264_ap_write(inst, 0x0a4, 0x1f);
		h264_ap_write(inst, 0x0ec, 1);
		h264_ap_write(inst, 0x058, mode == H264_BS_MODE_SPS ? 1 : 2);
		return 0;
	}

	s[H_FRAME] = s[H_FRAME] == 0xffffffff ? 0 : s[H_FRAME] + 1;
	if (s[H_SKIP])
		return -EINVAL;
	if (inst->rc_sw) {
		inst->key = h264_ap_phase(s[H_FRAME], s[H_GOP_RUN]) == 0 ||
			    h264_ap_phase(s[H_FRAME], s[H_IPERIOD_RUN]) == 0;
		h264_rc_pick(inst);
	}
	h264_ap_write(inst, 0x0a8, 0);
	h264_ap_write(inst, 0x0a8, 0);
	h264_ap_write(inst, 0x0a8, 1);
	ret = h264_ap_seq(inst);
	if (ret)
		return ret;

	cnt = s[H_FRAME];
	ip = s[H_IPERIOD_RUN];
	gop = s[H_GOP_RUN];
	/* An IDR starts each intra period; a key frame each GOP. */
	idr = h264_ap_phase(cnt, ip) == 0;
	if (ip)
		mid = h264_ap_phase(cnt, ip) > 1;
	else
		mid = !idr && cnt != 1;
	key = h264_ap_phase(cnt, gop) == 0;
	keyb = 0;
	tog = 0;
	if (key) {
		tog = s[H_TOGGLE];
		keyb = 1;
		s[H_TOGGLE] ^= 1;
	}
	h264_ap_write(inst, 0x010, (idr ? 6 : 0) * 0x800 + 0x8400 + mid * 0x100 + tog * 8 +
		      keyb * 4 + (idr ? 2 : 0));
	h264_ap_write(inst, 0x014, cnt);
	h264_ap_write(inst, 0x018, cnt);
	r01c = gop ? gop * (cnt / gop) : (cnt & 0xffff8000);
	h264_ap_write(inst, 0x01c, r01c);
	h264_ap_write(inst, 0x124, 0);
	h264_ap_write(inst, 0x128, s[H_R35] << 16);
	h264_ap_write(inst, 0x068, bs_buf->size >> 7);
	h264_ap_write(inst, 0x064, (u32)bs_buf->dma_addr >> 4);
	h264_ap_write(inst, 0x06c, (u32)frm_buf->fb_addr[0].dma_addr >> 4);
	in1 = frm_buf->fb_addr[1].dma_addr;
	in2 = frm_buf->fb_addr[2].dma_addr;
	if (s[H_FOURCC] == 3) {
		h264_ap_write(inst, 0x070, in1 >> 4);
		h264_ap_write(inst, 0x094, in2 >> 4);
	} else if (s[H_FOURCC] == 5 || s[H_FOURCC] == 10) {
		h264_ap_write(inst, 0x070, in2 >> 4);
		h264_ap_write(inst, 0x094, in1 >> 4);
	} else {
		h264_ap_write(inst, 0x070, in1 >> 4);
	}
	if (cnt < s[H_FRAME_BASE])
		return -EINVAL;

	/* Reconstruction and reference swap every frame. */
	last = (cnt - s[H_FRAME_BASE]) & 1;
	s[H_PARITY] = last;
	if (!last) {
		h264_ap_write(inst, 0x074, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REF_LUMA)] >> 4);
		h264_ap_write(inst, 0x078, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REF_CHROMA)] >> 4);
		h264_ap_write(inst, 0x07c, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REC_LUMA)] >> 4);
		h264_ap_write(inst, 0x080, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REC_CHROMA)] >> 4);
		h264_ap_write(inst, 0x084, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_MV_INFO_1)] >> 4);
		h264_ap_write(inst, 0x088, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_MV_INFO_2)] >> 4);
	} else {
		h264_ap_write(inst, 0x074, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REC_LUMA)] >> 4);
		h264_ap_write(inst, 0x078, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REC_CHROMA)] >> 4);
		h264_ap_write(inst, 0x07c, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REF_LUMA)] >> 4);
		h264_ap_write(inst, 0x080, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_REF_CHROMA)] >> 4);
		h264_ap_write(inst, 0x084, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_MV_INFO_2)] >> 4);
		h264_ap_write(inst, 0x088, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_MV_INFO_1)] >> 4);
	}
	if (!inst->rc_sw) {
		h264_ap_write(inst, 0x08c, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_RC_CODE)] >> 4);
		h264_ap_write(inst, 0x090, s[H_WB_IOVA(VENC_H264_VPU_WORK_BUF_RC_INFO)] >> 4);
	}
	h264_ap_write(inst, 0x0a4, 0x3f);
	h264_ap_start(inst, mode);
	h264_ap_write(inst, 0x0ec, 1);
	h264_ap_write(inst, 0x058, 4);

	inst->vpu_inst.is_key_frm = !cnt || h264_ap_phase(cnt, gop) == 0;
	return 0;
}

static inline u32 h264_read_reg(struct venc_h264_inst *inst, u32 addr)
{
	return readl(inst->hw_base + addr);
}

static unsigned int h264_get_profile(struct venc_h264_inst *inst,
				     unsigned int profile)
{
	switch (profile) {
	case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
		return 66;
	case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
		return 77;
	case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		return 100;
	case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
		mtk_venc_err(inst->ctx, "unsupported CONSTRAINED_BASELINE");
		return 0;
	case V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED:
		mtk_venc_err(inst->ctx, "unsupported EXTENDED");
		return 0;
	default:
		mtk_venc_debug(inst->ctx, "unsupported profile %d", profile);
		return 100;
	}
}

static unsigned int h264_get_level(struct venc_h264_inst *inst,
				   unsigned int level)
{
	switch (level) {
	case V4L2_MPEG_VIDEO_H264_LEVEL_1B:
		mtk_venc_err(inst->ctx, "unsupported 1B");
		return 0;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_0:
		return 10;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_1:
		return 11;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_2:
		return 12;
	case V4L2_MPEG_VIDEO_H264_LEVEL_1_3:
		return 13;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_0:
		return 20;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_1:
		return 21;
	case V4L2_MPEG_VIDEO_H264_LEVEL_2_2:
		return 22;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_0:
		return 30;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_1:
		return 31;
	case V4L2_MPEG_VIDEO_H264_LEVEL_3_2:
		return 32;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_0:
		return 40;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_1:
		return 41;
	case V4L2_MPEG_VIDEO_H264_LEVEL_4_2:
		return 42;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_0:
		return 50;
	case V4L2_MPEG_VIDEO_H264_LEVEL_5_1:
		return 51;
	default:
		mtk_venc_debug(inst->ctx, "unsupported level %d", level);
		return 31;
	}
}

static void h264_enc_free_work_buf(struct venc_h264_inst *inst)
{
	int i;

	/* Except the SKIP_FRAME buffers,
	 * other buffers need to be freed by AP.
	 */
	for (i = 0; i < VENC_H264_VPU_WORK_BUF_MAX; i++) {
		if (i != VENC_H264_VPU_WORK_BUF_SKIP_FRAME && inst->work_bufs[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->work_bufs[i]);
	}

	if (inst->pps_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->pps_buf);
}

static int h264_enc_alloc_work_buf(struct venc_h264_inst *inst, bool is_34bit)
{
	struct venc_h264_vpu_buf *wb = NULL;
	struct venc_h264_vpu_buf_34 *wb_34 = NULL;
	int i;
	u32 vpua, wb_size;
	int ret = 0;

	if (is_34bit)
		wb_34 = inst->vsi_34->work_bufs;
	else
		wb = inst->vsi->work_bufs;

	for (i = 0; i < VENC_H264_VPU_WORK_BUF_MAX; i++) {
		/*
		 * This 'wb' structure is set by VPU side and shared to AP for
		 * buffer allocation and IO virtual addr mapping. For most of
		 * the buffers, AP will allocate the buffer according to 'size'
		 * field and store the IO virtual addr in 'iova' field. There
		 * are two exceptions:
		 * (1) RC_CODE buffer, it's pre-allocated in the VPU side, and
		 * save the VPU addr in the 'vpua' field. The AP will translate
		 * the VPU addr to the corresponding IO virtual addr and store
		 * in 'iova' field for reg setting in VPU side.
		 * (2) SKIP_FRAME buffer, it's pre-allocated in the VPU side,
		 * and save the VPU addr in the 'vpua' field. The AP will
		 * translate the VPU addr to the corresponding AP side virtual
		 * address and do some memcpy access to move to bitstream buffer
		 * assigned by v4l2 layer.
		 */
		if (is_34bit) {
			inst->work_bufs[i].size = wb_34[i].size;
			vpua = wb_34[i].vpua;
			wb_size = wb_34[i].size;
		} else {
			inst->work_bufs[i].size = wb[i].size;
			vpua = wb[i].vpua;
			wb_size = wb[i].size;
		}

		if (inst->rc_sw && (i == VENC_H264_VPU_WORK_BUF_RC_CODE ||
				    i == VENC_H264_VPU_WORK_BUF_RC_INFO)) {
			inst->work_bufs[i].va = NULL;
			inst->work_bufs[i].dma_addr = 0;
			continue;
		}
		if (i == VENC_H264_VPU_WORK_BUF_SKIP_FRAME) {
			struct mtk_vcodec_fw *handler;

			handler = inst->vpu_inst.ctx->dev->fw_handler;
			if (inst->ap)
				inst->work_bufs[i].va = &inst->st[H_SKIP_BUF];
			else
				inst->work_bufs[i].va =
					mtk_vcodec_fw_map_dm_addr(handler, vpua);
			inst->work_bufs[i].dma_addr = 0;
		} else {
			ret = mtk_vcodec_mem_alloc(inst->ctx,
						   &inst->work_bufs[i]);
			if (ret) {
				mtk_venc_err(inst->ctx, "cannot allocate buf %d", i);
				goto err_alloc;
			}
			/*
			 * This RC_CODE is pre-allocated by VPU and saved in VPU
			 * addr. So we need use memcpy to copy RC_CODE from VPU
			 * addr into IO virtual addr in 'iova' field for reg
			 * setting in VPU side.
			 */
			if (i == VENC_H264_VPU_WORK_BUF_RC_CODE) {
				struct mtk_vcodec_fw *handler;
				void *tmp_va;

				ret = mtk_venc_need_fw(inst->ctx);
				if (ret)
					goto err_alloc;
				handler = inst->vpu_inst.ctx->dev->fw_handler;
				tmp_va = mtk_vcodec_fw_map_dm_addr(handler,
								   vpua);
				memcpy(inst->work_bufs[i].va, tmp_va, wb_size);
			}
		}
		if (is_34bit)
			wb_34[i].iova = inst->work_bufs[i].dma_addr;
		else
			wb[i].iova = inst->work_bufs[i].dma_addr;

		mtk_venc_debug(inst->ctx, "work_buf[%d] va=0x%p iova=%pad size=%zu",
			       i, inst->work_bufs[i].va,
			       &inst->work_bufs[i].dma_addr,
			       inst->work_bufs[i].size);
	}

	/* the pps_buf is used by AP side only */
	inst->pps_buf.size = 128;
	ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->pps_buf);
	if (ret) {
		mtk_venc_err(inst->ctx, "cannot allocate pps_buf");
		goto err_alloc;
	}

	return ret;

err_alloc:
	h264_enc_free_work_buf(inst);

	return ret;
}

static unsigned int h264_enc_wait_venc_done(struct venc_h264_inst *inst)
{
	unsigned int irq_status = 0;
	struct mtk_vcodec_enc_ctx *ctx = (struct mtk_vcodec_enc_ctx *)inst->ctx;

	if (!mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					  WAIT_INTR_TIMEOUT_MS, 0)) {
		irq_status = ctx->irq_status;
		mtk_venc_debug(ctx, "irq_status %x <-", irq_status);
	}
	return irq_status;
}

static int h264_frame_type(unsigned int frm_cnt, unsigned int gop_size,
			   unsigned int intra_period)
{
	if ((gop_size != 0 && (frm_cnt % gop_size) == 0) ||
	    (frm_cnt == 0 && gop_size == 0)) {
		/* IDR frame */
		return VENC_H264_IDR_FRM;
	} else if ((intra_period != 0 && (frm_cnt % intra_period) == 0) ||
		   (frm_cnt == 0 && intra_period == 0)) {
		/* I frame */
		return VENC_H264_I_FRM;
	} else {
		return VENC_H264_P_FRM;  /* Note: B frames are not supported */
	}
}

static int h264_encode_sps(struct venc_h264_inst *inst,
			   struct mtk_vcodec_mem *bs_buf,
			   unsigned int *bs_size)
{
	int ret = 0;
	unsigned int irq_status;

	if (inst->ap)
		ret = h264_ap_encode(inst, H264_BS_MODE_SPS, NULL, bs_buf);
	else
		ret = vpu_enc_encode(&inst->vpu_inst, H264_BS_MODE_SPS, NULL, bs_buf, NULL);
	if (ret)
		return ret;
	if (h264_enc_dump)
		h264_enc_dump_state(inst, H264_BS_MODE_SPS);

	irq_status = h264_enc_wait_venc_done(inst);
	if (irq_status != MTK_VENC_IRQ_STATUS_SPS) {
		mtk_venc_err(inst->ctx, "expect irq status %d", MTK_VENC_IRQ_STATUS_SPS);
		return -EINVAL;
	}

	*bs_size = h264_read_reg(inst, VENC_PIC_BITSTREAM_BYTE_CNT);
	mtk_venc_debug(inst->ctx, "bs size %d <-", *bs_size);

	return ret;
}

static int h264_encode_pps(struct venc_h264_inst *inst,
			   struct mtk_vcodec_mem *bs_buf,
			   unsigned int *bs_size)
{
	int ret = 0;
	unsigned int irq_status;

	if (inst->ap)
		ret = h264_ap_encode(inst, H264_BS_MODE_PPS, NULL, bs_buf);
	else
		ret = vpu_enc_encode(&inst->vpu_inst, H264_BS_MODE_PPS, NULL, bs_buf, NULL);
	if (ret)
		return ret;
	if (h264_enc_dump)
		h264_enc_dump_state(inst, H264_BS_MODE_PPS);

	irq_status = h264_enc_wait_venc_done(inst);
	if (irq_status != MTK_VENC_IRQ_STATUS_PPS) {
		mtk_venc_err(inst->ctx, "expect irq status %d", MTK_VENC_IRQ_STATUS_PPS);
		return -EINVAL;
	}

	*bs_size = h264_read_reg(inst, VENC_PIC_BITSTREAM_BYTE_CNT);
	mtk_venc_debug(inst->ctx, "bs size %d <-", *bs_size);

	return ret;
}

static int h264_encode_header(struct venc_h264_inst *inst,
			      struct mtk_vcodec_mem *bs_buf,
			      unsigned int *bs_size)
{
	int ret = 0;
	unsigned int bs_size_sps;
	unsigned int bs_size_pps;

	ret = h264_encode_sps(inst, bs_buf, &bs_size_sps);
	if (ret)
		return ret;

	ret = h264_encode_pps(inst, &inst->pps_buf, &bs_size_pps);
	if (ret)
		return ret;

	memcpy(bs_buf->va + bs_size_sps, inst->pps_buf.va, bs_size_pps);
	*bs_size = bs_size_sps + bs_size_pps;

	return ret;
}

static int h264_encode_frame(struct venc_h264_inst *inst,
			     struct venc_frm_buf *frm_buf,
			     struct mtk_vcodec_mem *bs_buf,
			     unsigned int *bs_size)
{
	int ret = 0;
	unsigned int gop_size;
	unsigned int intra_period;
	unsigned int irq_status;
	struct venc_frame_info frame_info;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;

	mtk_venc_debug(ctx, "frm_cnt = %d\n ", inst->frm_cnt);

	if (MTK_ENC_IOVA_IS_34BIT(ctx)) {
		gop_size = inst->vsi_34->config.gop_size;
		intra_period = inst->vsi_34->config.intra_period;
	} else {
		gop_size = inst->vsi->config.gop_size;
		intra_period = inst->vsi->config.intra_period;
	}
	frame_info.frm_count = inst->frm_cnt;
	frame_info.skip_frm_count = inst->skip_frm_cnt;
	frame_info.frm_type = h264_frame_type(inst->frm_cnt, gop_size,
					      intra_period);
	mtk_venc_debug(ctx, "frm_count = %d,skip_frm_count =%d,frm_type=%d.\n",
		       frame_info.frm_count, frame_info.skip_frm_count,
		       frame_info.frm_type);

	if (inst->ap)
		ret = h264_ap_encode(inst, H264_BS_MODE_FRAME, frm_buf, bs_buf);
	else
		ret = vpu_enc_encode(&inst->vpu_inst, H264_BS_MODE_FRAME,
				     frm_buf, bs_buf, &frame_info);
	if (ret)
		return ret;
	if (h264_enc_dump)
		h264_enc_dump_state(inst, H264_BS_MODE_FRAME);

	/*
	 * skip frame case: The skip frame buffer is composed by vpu side only,
	 * it does not trigger the hw, so skip the wait interrupt operation.
	 */
	if (inst->vpu_inst.state == VEN_IPI_MSG_ENC_STATE_SKIP) {
		*bs_size = inst->vpu_inst.bs_size;
		memcpy(bs_buf->va,
		       inst->work_bufs[VENC_H264_VPU_WORK_BUF_SKIP_FRAME].va,
		       *bs_size);
		++inst->frm_cnt;
		++inst->skip_frm_cnt;
		return 0;
	}

	irq_status = h264_enc_wait_venc_done(inst);
	if (irq_status != MTK_VENC_IRQ_STATUS_FRM) {
		mtk_venc_err(ctx, "irq_status=%d failed", irq_status);
		return -EIO;
	}

	*bs_size = h264_read_reg(inst, VENC_PIC_BITSTREAM_BYTE_CNT);
	if (inst->rc_sw)
		h264_rc_update(inst, *bs_size);

	++inst->frm_cnt;
	mtk_venc_debug(ctx, "frm %d bs_size %d key_frm %d <-",
		       inst->frm_cnt, *bs_size, inst->vpu_inst.is_key_frm);

	return 0;
}

static void h264_encode_filler(struct venc_h264_inst *inst, void *buf,
			       int size)
{
	unsigned char *p = buf;

	if (size < H264_FILLER_MARKER_SIZE) {
		mtk_venc_err(inst->ctx, "filler size too small %d", size);
		return;
	}

	memcpy(p, h264_filler_marker, ARRAY_SIZE(h264_filler_marker));
	size -= H264_FILLER_MARKER_SIZE;
	p += H264_FILLER_MARKER_SIZE;
	memset(p, 0xff, size);
}

static int h264_enc_init(struct mtk_vcodec_enc_ctx *ctx)
{
	const bool is_ext = MTK_ENC_CTX_IS_EXT(ctx);
	int ret = 0;
	struct venc_h264_inst *inst;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->vpu_inst.ctx = ctx;
	if (is_ext)
		inst->vpu_inst.id = SCP_IPI_VENC_H264;
	else
		inst->vpu_inst.id = IPI_VENC_H264;

	inst->hw_base = mtk_vcodec_get_reg_addr(inst->ctx->dev->reg_base, VENC_SYS);
	inst->ap = h264_enc_ap && !is_ext && !MTK_ENC_IOVA_IS_34BIT(ctx);

	if (inst->ap) {
		inst->st = kcalloc(H264_AP_ST_WORDS, sizeof(u32), GFP_KERNEL);
		ret = inst->st ? 0 : -ENOMEM;
		if (inst->st)
			inst->st[H_FRAME] = 0xffffffff;
		inst->first_sps = true;
		inst->vsi = (struct venc_h264_vsi *)inst->st;
		if (ret)
			kfree(inst);
		else
			ctx->drv_handle = inst;
		return ret;
	}

	ret = vpu_enc_init(&inst->vpu_inst);

	if (MTK_ENC_IOVA_IS_34BIT(ctx))
		inst->vsi_34 = (struct venc_h264_vsi_34 *)inst->vpu_inst.vsi;
	else
		inst->vsi = (struct venc_h264_vsi *)inst->vpu_inst.vsi;

	if (ret)
		kfree(inst);
	else
		ctx->drv_handle = inst;

	return ret;
}

static int h264_enc_encode(void *handle,
			   enum venc_start_opt opt,
			   struct venc_frm_buf *frm_buf,
			   struct mtk_vcodec_mem *bs_buf,
			   struct venc_done_result *result)
{
	int ret = 0;
	struct venc_h264_inst *inst = (struct venc_h264_inst *)handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;

	mtk_venc_debug(ctx, "opt %d ->", opt);

	enable_irq(ctx->dev->enc_irq);

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER: {
		unsigned int bs_size_hdr;

		ret = h264_encode_header(inst, bs_buf, &bs_size_hdr);
		if (ret)
			goto encode_err;

		result->bs_size = bs_size_hdr;
		result->is_key_frm = false;
		break;
	}

	case VENC_START_OPT_ENCODE_FRAME: {
		int hdr_sz;
		int hdr_sz_ext;
		int filler_sz = 0;
		const int bs_alignment = 128;
		struct mtk_vcodec_mem tmp_bs_buf;
		unsigned int bs_size_hdr;
		unsigned int bs_size_frm;

		if (!inst->prepend_hdr) {
			ret = h264_encode_frame(inst, frm_buf, bs_buf,
						&result->bs_size);
			if (ret)
				goto encode_err;
			result->is_key_frm = inst->vpu_inst.is_key_frm;
			break;
		}

		mtk_venc_debug(ctx, "h264_encode_frame prepend SPS/PPS");

		ret = h264_encode_header(inst, bs_buf, &bs_size_hdr);
		if (ret)
			goto encode_err;

		hdr_sz = bs_size_hdr;
		hdr_sz_ext = (hdr_sz & (bs_alignment - 1));
		if (hdr_sz_ext) {
			filler_sz = bs_alignment - hdr_sz_ext;
			if (hdr_sz_ext + H264_FILLER_MARKER_SIZE > bs_alignment)
				filler_sz += bs_alignment;
			h264_encode_filler(inst, bs_buf->va + hdr_sz,
					   filler_sz);
		}

		tmp_bs_buf.va = bs_buf->va + hdr_sz + filler_sz;
		tmp_bs_buf.dma_addr = bs_buf->dma_addr + hdr_sz + filler_sz;
		tmp_bs_buf.size = bs_buf->size - (hdr_sz + filler_sz);

		ret = h264_encode_frame(inst, frm_buf, &tmp_bs_buf,
					&bs_size_frm);
		if (ret)
			goto encode_err;

		result->bs_size = hdr_sz + filler_sz + bs_size_frm;

		mtk_venc_debug(ctx, "hdr %d filler %d frame %d bs %d",
			       hdr_sz, filler_sz, bs_size_frm, result->bs_size);

		inst->prepend_hdr = 0;
		result->is_key_frm = inst->vpu_inst.is_key_frm;
		break;
	}

	default:
		mtk_venc_err(ctx, "venc_start_opt %d not supported", opt);
		ret = -EINVAL;
		break;
	}

encode_err:

	disable_irq(ctx->dev->enc_irq);
	mtk_venc_debug(ctx, "opt %d <-", opt);

	return ret;
}

static void h264_enc_set_vsi_configs(struct venc_h264_inst *inst,
				     struct venc_enc_param *enc_prm)
{
	inst->vsi->config.input_fourcc = enc_prm->input_yuv_fmt;
	inst->vsi->config.bitrate = enc_prm->bitrate;
	inst->vsi->config.pic_w = enc_prm->width;
	inst->vsi->config.pic_h = enc_prm->height;
	inst->vsi->config.buf_w = enc_prm->buf_width;
	inst->vsi->config.buf_h = enc_prm->buf_height;
	inst->vsi->config.gop_size = enc_prm->gop_size;
	inst->vsi->config.framerate = enc_prm->frm_rate;
	inst->vsi->config.intra_period = enc_prm->intra_period;
	inst->vsi->config.profile =
		h264_get_profile(inst, enc_prm->h264_profile);
	inst->vsi->config.level =
		h264_get_level(inst, enc_prm->h264_level);
	inst->vsi->config.wfd = 0;
}

static void h264_enc_set_vsi_34_configs(struct venc_h264_inst *inst,
					struct venc_enc_param *enc_prm)
{
	inst->vsi_34->config.input_fourcc = enc_prm->input_yuv_fmt;
	inst->vsi_34->config.bitrate = enc_prm->bitrate;
	inst->vsi_34->config.pic_w = enc_prm->width;
	inst->vsi_34->config.pic_h = enc_prm->height;
	inst->vsi_34->config.buf_w = enc_prm->buf_width;
	inst->vsi_34->config.buf_h = enc_prm->buf_height;
	inst->vsi_34->config.gop_size = enc_prm->gop_size;
	inst->vsi_34->config.framerate = enc_prm->frm_rate;
	inst->vsi_34->config.intra_period = enc_prm->intra_period;
	inst->vsi_34->config.profile =
		h264_get_profile(inst, enc_prm->h264_profile);
	inst->vsi_34->config.level =
		h264_get_level(inst, enc_prm->h264_level);
	inst->vsi_34->config.wfd = 0;
}

static int h264_enc_set_param(void *handle,
			      enum venc_set_param_type type,
			      struct venc_enc_param *enc_prm)
{
	int ret = 0;
	struct venc_h264_inst *inst = (struct venc_h264_inst *)handle;
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	const bool is_34bit = MTK_ENC_IOVA_IS_34BIT(ctx);

	mtk_venc_debug(ctx, "->type=%d", type);

	switch (type) {
	case VENC_SET_PARAM_ENC:
		if (is_34bit)
			h264_enc_set_vsi_34_configs(inst, enc_prm);
		else
			h264_enc_set_vsi_configs(inst, enc_prm);
		if (inst->ap)
			ret = h264_ap_set_param(inst, type, 0);
		else
			ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		if (ret)
			break;
		inst->rc_sw = inst->ap && h264_enc_aprc;
		if (inst->rc_sw) {
			inst->qp = h264_rc_start_qp(inst);
			inst->cplx_i = 0;
			inst->cplx_p = 0;
			inst->rc_debt = 0;
		}
		if (inst->work_buf_allocated) {
			h264_enc_free_work_buf(inst);
			inst->work_buf_allocated = false;
		}
		ret = h264_enc_alloc_work_buf(inst, is_34bit);
		if (ret)
			break;
		inst->work_buf_allocated = true;
		break;

	case VENC_SET_PARAM_PREPEND_HEADER:
		inst->prepend_hdr = 1;
		mtk_venc_debug(ctx, "set prepend header mode");
		break;
	case VENC_SET_PARAM_FORCE_INTRA:
	case VENC_SET_PARAM_GOP_SIZE:
	case VENC_SET_PARAM_INTRA_PERIOD:
		inst->frm_cnt = 0;
		inst->skip_frm_cnt = 0;
		fallthrough;
	default:
		if (inst->ap)
			ret = h264_ap_set_param(inst, type, h264_ap_param_value(type, enc_prm));
		else
			ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		break;
	}

	return ret;
}

static int h264_enc_deinit(void *handle)
{
	int ret = 0;
	struct venc_h264_inst *inst = (struct venc_h264_inst *)handle;

	if (!inst->ap)
		ret = vpu_enc_deinit(&inst->vpu_inst);

	if (inst->work_buf_allocated)
		h264_enc_free_work_buf(inst);

	kfree(inst->st);
	kfree(inst);

	return ret;
}

const struct venc_common_if venc_h264_if = {
	.init = h264_enc_init,
	.encode = h264_enc_encode,
	.set_param = h264_enc_set_param,
	.deinit = h264_enc_deinit,
};
