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
	bool rcprog;
	u32 *st;
	/* AP rate control for our engine program: bits = complexity / step(q) */
	bool key;
	u32 q;
	u64 cplx_i;
	u64 cplx_p;
	s64 rc_debt;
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

/*
 * Our own program for the encoder's rate-control engine, in place of the
 * vendor microcode: each frame it hands the q index the AP leaves in VENC
 * 0x050[6:0] to the core (port 27) and acknowledges the four events.
 */
static int vp8_enc_rcprog = 2;
module_param(vp8_enc_rcprog, int, 0644);
MODULE_PARM_DESC(vp8_enc_rcprog, "VP8 rate-control engine program: 2 ours with RD ports, 1 ours q only, 0 the vendor microcode");

static int vp8_enc_q = -1;
module_param(vp8_enc_q, int, 0644);
MODULE_PARM_DESC(vp8_enc_q, "VP8 q index (0-127) with our engine program; -1: AP rate control");

static bool vp8_enc_rctrace;
module_param(vp8_enc_rctrace, bool, 0644);

/* libvpx's ac_qlookup: the quantizer step of each q index. */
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

/* As measured, the mask's immediate is read one bit down: 0xfe gives 0x7f. */
static int vp8_enc_lf = -1;
module_param(vp8_enc_lf, int, 0644);

static const u32 vp8_rc_prog[] = {
	0x08000242,	/* E1: li r42, 2 */
	0x0b042211,	/* out p11, r42 (ack) */
	0x0a800000,	/* halt */
	0x0ac02843,	/* E2: in r43, VENC 0x050 */
	0x0800fe97,	/* li r97, 0x7f */
	0x02a1970b,	/* and r0b, r43, r97 */
	0x0b00b227,	/* out p27, r0b: the q index */
	0x05618844,	/* shr r44, r43, 8 */
	0x0b04474f,	/* out7 p4f, r44: the loop-filter level */
	0x08000442,	/* li r42, 4 */
	0x0b042211,	/* out p11, r42 */
	0x0a800000,	/* halt */
	0x08000842,	/* E3: li r42, 8 */
	0x0b042211,	/* out p11, r42 */
	0x0a800000,	/* halt */
	0x08001042,	/* E4: li r42, 0x10 */
	0x0b042211,	/* out p11, r42 */
	0x0a800000,	/* halt */
};

/* Per q index: loop-filter level, dc_qlookup and the step program 2 reads. */
static const u8 vp8_rc_lf[128] = {
	0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 2,
	2, 3, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6,
	6, 7, 7, 7, 7, 8, 8, 8, 9, 9, 9, 9, 10, 10, 10, 11,
	11, 11, 12, 12, 12, 13, 13, 13, 14, 14, 15, 15, 15, 16, 16, 16,
	17, 17, 18, 18, 18, 19, 19, 20, 20, 21, 21, 21, 22, 22, 23, 23,
	24, 24, 25, 25, 26, 26, 26, 27, 27, 28, 28, 29, 29, 30, 30, 31,
	31, 32, 32, 33, 34, 34, 35, 35, 36, 36, 37, 37, 38, 38, 39, 40,
	40, 41, 41, 42, 42, 43, 44, 44, 45, 45, 46, 47, 47, 48, 49, 49,
};

static const u8 vp8_rc_dc[128] = {
	4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17, 17,
	18, 19, 20, 20, 21, 21, 22, 22, 23, 23, 24, 25, 25, 26, 27, 28,
	29, 30, 31, 32, 33, 34, 35, 36, 37, 37, 38, 39, 40, 41, 42, 43,
	44, 45, 46, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 57, 58,
	59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 73, 74,
	75, 76, 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 86, 87, 88, 89,
	91, 93, 95, 96, 98, 100, 101, 102, 104, 106, 108, 110, 112, 114, 116, 118,
	122, 124, 126, 128, 130, 132, 134, 136, 138, 140, 143, 145, 148, 151, 154, 157,
};

static const u8 vp8_rc_h[128] = {
	0, 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2,
	2, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3,
	4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5,
	5, 6, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7,
	7, 8, 8, 8, 8, 8, 8, 8, 8, 9, 9, 9, 9, 9, 9, 9,
	9, 10, 10, 10, 10, 10, 10, 10, 10, 11, 11, 11, 11, 11, 11, 11,
	12, 12, 12, 12, 12, 13, 13, 13, 13, 14, 14, 14, 14, 15, 15, 15,
	16, 16, 16, 16, 17, 17, 17, 17, 18, 18, 18, 19, 19, 19, 20, 20,
};


/*
 * Program 2: also derives every q-dependent rate-distortion port the vendor
 * microcode sets, from q, the loop-filter level, dc_q and a step in 0x050,
 * and sends the skip probability from the last frame's statistics.
 * Built by tools/vpu_re/rc_engine/vp8rc_asm.py.
 */
static const u32 vp8_rc_prog2[] = {	/* header + 580 words */
	0x00000000, 0x00000100, 0x00000000, 0x00000000, 0x00000000, 0x00000005, 0x00000223, 0x00000226,
	0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x08000244, 0x0b04424e, 0x08000242, 0x0b042211, 0x0a800000, 0x0ac02843, 0x0801feae, 0x0800fe97,
	0x02a1970b, 0x00c5809b, 0x05618844, 0x08007e97, 0x02a21734, 0x05619044, 0x0801fe97, 0x02a21710,
	0x05619811, 0x0800a092, 0x08001096, 0x0d459606, 0x08000c96, 0x0d459603, 0x08000896, 0x0d459602,
	0x08009092, 0x0800ea96, 0x0d459615, 0x0800ce96, 0x0d45960f, 0x0800a896, 0x0d459608, 0x08006e96,
	0x0d459603, 0x00c58413, 0x08c00034, 0x04458113, 0x0149b213, 0x08c00034, 0x04458113, 0x00899b13,
	0x0149ff13, 0x01498613, 0x08c00034, 0x04458213, 0x0149ff13, 0x0149ec13, 0x08c00034, 0x04458213,
	0x00899b13, 0x0149ff13, 0x0149ff13, 0x0149e113, 0x04480114, 0x08319a96, 0x01899615, 0x054a8c15,
	0x08001096, 0x0d4a9602, 0x08001015, 0x00c80016, 0x08010896, 0x0dcb1602, 0x08010816, 0x0b01123f,
	0x0b01123e, 0x04488144, 0x0b04423d, 0x08000045, 0x0b045224, 0x0b045225, 0x0b045226, 0x0b80ffff,
	0x0bc00044, 0x0b04421d, 0x0b04421e, 0x0b04421f, 0x0b044220, 0x0b04521c, 0x0b04521b, 0x0b045238,
	0x0b045239, 0x0b04523a, 0x0b04523b, 0x0b04523c, 0x01881220, 0x00d04020, 0x05500720, 0x0dd02e02,
	0x0801fe20, 0x01899222, 0x00d14022, 0x05510722, 0x00d10093, 0x00d10023, 0x0dd1ae02, 0x0801fe23,
	0x04518896, 0x00901620, 0x08001096, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521096, 0x00901620, 0x08001496, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521896, 0x00901620, 0x0b020228, 0x08001896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x00d20020, 0x08001c96, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04520896, 0x00901620, 0x08002096, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521096, 0x00901620, 0x08002896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521896, 0x00901620, 0x0b020229, 0x08003096, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x00d20020, 0x08003896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04520896, 0x00901620, 0x08004096, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521096, 0x00901620, 0x08004896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521896, 0x00901620, 0x0b02022a, 0x08005096, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x00d20020, 0x08005896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04520896, 0x00901620, 0x08005896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521096, 0x00901620, 0x08005896, 0x01899624, 0x05520724, 0x00921324, 0x0dd22e02, 0x0801fe24,
	0x04521896, 0x00901620, 0x0b02022b, 0x08005096, 0x01881625, 0x05528725, 0x0b025240, 0x04480326,
	0x05530726, 0x00d30096, 0x00929625, 0x0b025246, 0x08005096, 0x01899625, 0x05528725, 0x0b025241,
	0x04498326, 0x05530726, 0x00d30096, 0x00929625, 0x0b025247, 0x018a1220, 0x00d04020, 0x05500720,
	0x0dd02e02, 0x0801fe20, 0x018a9222, 0x00d14022, 0x05510722, 0x00d10093, 0x00d10023, 0x0dd1ae02,
	0x0801fe23, 0x04518896, 0x00901620, 0x08001096, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521096, 0x00901620, 0x08001496, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521896, 0x00901620, 0x0b02022c, 0x08001896, 0x018a9624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08001c96, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04520896, 0x00901620, 0x08002096, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521096, 0x00901620, 0x08002896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521896, 0x00901620, 0x0b02022d, 0x08003096, 0x018a9624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08003896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04520896, 0x00901620, 0x08004096, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521096, 0x00901620, 0x08004896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521896, 0x00901620, 0x0b02022e, 0x08005096, 0x018a9624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08005896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04520896, 0x00901620, 0x08005896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521096, 0x00901620, 0x08005896, 0x018a9624, 0x05520724, 0x00921324, 0x0dd22e02,
	0x0801fe24, 0x04521896, 0x00901620, 0x0b02022f, 0x08005096, 0x018a1625, 0x05528725, 0x0b025242,
	0x044a0326, 0x05530726, 0x00d30096, 0x00929625, 0x0b025248, 0x08005096, 0x018a9625, 0x05528725,
	0x0b025243, 0x044a8326, 0x05530726, 0x00d30096, 0x00929625, 0x0b025249, 0x018b1220, 0x00d04020,
	0x05500720, 0x0dd02e02, 0x0801fe20, 0x01899222, 0x00d14022, 0x05510722, 0x00d10093, 0x00d10023,
	0x0dd1ae02, 0x0801fe23, 0x04518896, 0x00901620, 0x08001096, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521096, 0x00901620, 0x08001496, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521896, 0x00901620, 0x0b020230, 0x08001896, 0x01899624, 0x05520724,
	0x00921324, 0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08001c96, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04520896, 0x00901620, 0x08002096, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521096, 0x00901620, 0x08002896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521896, 0x00901620, 0x0b020231, 0x08003096, 0x01899624, 0x05520724,
	0x00921324, 0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08003896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04520896, 0x00901620, 0x08004096, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521096, 0x00901620, 0x08004896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521896, 0x00901620, 0x0b020232, 0x08005096, 0x01899624, 0x05520724,
	0x00921324, 0x0dd22e02, 0x0801fe24, 0x00d20020, 0x08005896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04520896, 0x00901620, 0x08005896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521096, 0x00901620, 0x08005896, 0x01899624, 0x05520724, 0x00921324,
	0x0dd22e02, 0x0801fe24, 0x04521896, 0x00901620, 0x0b020233, 0x08003096, 0x018b1625, 0x05528725,
	0x0b025244, 0x044b0326, 0x05530726, 0x00d30096, 0x00929625, 0x0b02524a, 0x08003096, 0x01899625,
	0x05528725, 0x0b025245, 0x04498326, 0x05530726, 0x00d30096, 0x00929625, 0x0b02524b, 0x0802bc44,
	0x0b04421a, 0x0b03474f, 0x0b884212, 0x0bc00044, 0x0b044751, 0x0b8a4bd4, 0x0bc00044, 0x0b044752,
	0x0ac00843, 0x05618144, 0x08000297, 0x02a21744, 0x0b044750, 0x0800009a, 0x0ce61a03, 0x0b8501dc,
	0x0bc0204c, 0x0800004d, 0x0b04d733, 0x0b04c734, 0x0800024e, 0x0b04e731, 0x0b04d731, 0x0b00b227,
	0x08000442, 0x0b042211, 0x0a800000, 0x08000842, 0x0b042211, 0x0a800000, 0x0800024e, 0x0800004d,
	0x0b04e736, 0x0b04d736, 0x0b04e738, 0x0b04d738, 0x0ace8846, 0x0ace8a47, 0x00e38098, 0x00a31848,
	0x0801b84a, 0x0800009a, 0x0ca41a0b, 0x0802009c, 0x01a31c49, 0x00e40099, 0x0224994a, 0x0800029a,
	0x0d651a02, 0x0800024a, 0x0801fe9a, 0x0de51a02, 0x0801fe4a, 0x0b850100, 0x0bc0204b, 0x00e5009d,
	0x00a59d4c, 0x08001042, 0x0b042211, 0x0a800000,
};


/* The container: a 0x40-byte header (event 2-4 entry words at 0x14-0x1c), then code. */
static void vp8_rc_prog_fill(u32 *w)
{
	memset(w, 0, 0x4040);
	if (vp8_enc_rcprog == 2) {
		memcpy(w, vp8_rc_prog2, sizeof(vp8_rc_prog2));
		return;
	}
	w[1] = 0x100;
	w[5] = 3;
	w[6] = 12;
	w[7] = 15;
	memcpy(w + 16, vp8_rc_prog, sizeof(vp8_rc_prog));
}

static bool vp8_enc_regdump;
module_param(vp8_enc_regdump, bool, 0644);
MODULE_PARM_DESC(vp8_enc_regdump, "Log VENC_LT 0x000-0x0fc once a frame is programmed");

static int vp8_enc_probdump = -1;
module_param(vp8_enc_probdump, int, 0644);
MODULE_PARM_DESC(vp8_enc_probdump, "Log the non-zero rows of the probability buffer after frame N");

static void vp8_enc_dump_prob(struct venc_vp8_inst *inst)
{
	const u8 *b = inst->work_bufs[VENC_VP8_VPU_WORK_BUF_PROB_BUF].va;
	size_t sz = inst->work_bufs[VENC_VP8_VPU_WORK_BUF_PROB_BUF].size, o;
	int n = 0;

	const u32 *ri = inst->work_bufs[VENC_VP8_VPU_WORK_BUF_RC_INFO].va;

	if (ri)
		pr_info("XDVP8P f%u rcinfo 40: %*ph\n", inst->frm_cnt, 64, ri + 0x40);
	if (!b)
		return;
	for (o = 0; o + 32 <= sz && n < 400; o += 32) {
		if (!memchr_inv(b + o, 0, 32))
			continue;
		pr_info("XDVP8P f%u %05zx: %32phN\n", inst->frm_cnt, o, b + o);
		n++;
	}
}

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

static u32 vp8_rc_fps(struct venc_vp8_inst *inst)
{
	return inst->st[ST_FPS_RUN] ? inst->st[ST_FPS_RUN] : 30;
}

/*
 * The lowest q whose predicted rest-of-GOP plus one more GOP fits the
 * budget, the debt repaid over two seconds, at most 8 steps per frame.
 */
static void vp8_rc_pick(struct venc_vp8_inst *inst)
{
	u32 *s = inst->st, fps = vp8_rc_fps(inst), n = s[ST_GOP_RUN] ? s[ST_GOP_RUN] : 2 * fps;
	u64 frame_bits = (u64)s[ST_KBPS] * 1000 / fps, cplx, budget;
	u32 left = n - s[ST_FRAME] % n;
	int q, lo, hi;
	s64 b;

	if (!s[ST_KBPS] || !inst->cplx_i)
		return;
	if (!inst->cplx_p)
		inst->cplx_p = inst->cplx_i / 4;
	cplx = (inst->key ? inst->cplx_i : inst->cplx_p) +
	       (u64)(left - 1 + n - 1) * inst->cplx_p + inst->cplx_i;
	b = (s64)frame_bits * (left + n);
	b -= div_s64(inst->rc_debt * (left + n), 2 * fps);
	budget = max_t(s64, b, frame_bits * (left + n) / 4);
	lo = max_t(int, (int)inst->q - 8, 4);
	hi = min_t(int, (int)inst->q + 8, 127);
	for (q = lo; q < hi; q++)
		if (div64_u64(cplx, vp8_ac_q[q]) <= budget)
			break;
	inst->q = q;
}

/* First frame: about 0.1 bit per pixel at q 40, the step doubling per halving. */
static u32 vp8_rc_start_q(struct venc_vp8_inst *inst)
{
	u64 px = (u64)vp8_rc_fps(inst) * inst->st[ST_W] * inst->st[ST_H];
	u64 mbpp = px ? div64_u64((u64)inst->st[ST_KBPS] * 1000000, px) : 100;
	u32 q, want = mbpp ? div64_u64(100ULL * vp8_ac_q[40], mbpp) : 284;

	for (q = 4; q < 127 && vp8_ac_q[q] < want; q++)
		;
	return q;
}

static void vp8_rc_update(struct venc_vp8_inst *inst, u32 bytes)
{
	u64 bits = (u64)bytes * 8, c = bits * vp8_ac_q[inst->q];

	if (!inst->st[ST_KBPS] || vp8_enc_q >= 0)
		return;
	inst->rc_debt += bits - (u64)inst->st[ST_KBPS] * 1000 / vp8_rc_fps(inst);
	if (vp8_enc_rctrace)
		pr_info("XDVP8E rc frame %u %c q %u bits %llu debt %lld\n", inst->st[ST_FRAME],
			inst->key ? 'K' : 'P', inst->q, bits, inst->rc_debt);
	if (inst->key)
		inst->cplx_i = inst->cplx_i ? (inst->cplx_i + c) / 2 : c;
	else
		inst->cplx_p = inst->cplx_p ? (inst->cplx_p * 3 + c) / 4 : c;
}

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
	if (inst->rcprog) {
		u32 q;

		inst->key = key;
		vp8_rc_pick(inst);
		q = vp8_enc_q >= 0 ? min(vp8_enc_q, 127) : inst->q;
		vp8_ap_write(inst, 0x050, vp8_rc_h[q] << 24 | vp8_rc_dc[q] << 16 |
			     (vp8_enc_lf >= 0 ? vp8_enc_lf : vp8_rc_lf[q]) << 8 | q);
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
		if (inst->rcprog && i == VENC_VP8_VPU_WORK_BUF_RC_CODE) {
			vp8_rc_prog_fill(inst->work_bufs[i].va);
		} else if (inst->rcprog && i == VENC_VP8_VPU_WORK_BUF_RC_INFO) {
			memset(inst->work_bufs[i].va, 0, wb[i].size);
		} else if (i == VENC_VP8_VPU_WORK_BUF_RC_CODE ||
		    i == VENC_VP8_VPU_WORK_BUF_RC_CODE2 ||
		    i == VENC_VP8_VPU_WORK_BUF_RC_CODE3) {
			struct mtk_vcodec_fw *handler;
			void *tmp_va;

			/* the rate-control microcode lives in the VPU's data image */
			ret = mtk_venc_need_fw(inst->ctx);
			if (ret)
				goto err_alloc;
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

	if (vp8_enc_probdump == inst->frm_cnt)
		vp8_enc_dump_prob(inst);
	if (vp8_enc_compose_one_frame(inst, bs_buf, bs_size)) {
		mtk_venc_err(inst->ctx, "vp8_enc_compose_one_frame failed");
		return -EINVAL;
	}
	if (inst->rcprog)
		vp8_rc_update(inst, *bs_size);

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
		/* our engine program has no temporal layers */
		inst->rcprog = inst->ap && vp8_enc_rcprog && !inst->ts_mode;
		if (inst->ap)
			ret = vp8_ap_set_param(inst, type, 0);
		else
			ret = vpu_enc_set_param(&inst->vpu_inst, type, enc_prm);
		if (ret)
			break;
		if (inst->rcprog) {
			inst->q = vp8_rc_start_q(inst);
			inst->cplx_i = 0;
			inst->cplx_p = 0;
			inst->rc_debt = 0;
		}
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
