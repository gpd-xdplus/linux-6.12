/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT8173 MDP driven from the CPU for RGB formats, which the VPU firmware
 * refuses. Path: RDMA1 -> RSZ2 -> WROT1, the engines the firmware also uses.
 */

#ifndef __MTK_MDP_DIRECT_H__
#define __MTK_MDP_DIRECT_H__

struct mtk_mdp_dev;
struct mtk_mdp_ctx;
struct mtk_mdp_fmt;
struct platform_driver;

int mtk_mdp_direct_init(struct mtk_mdp_dev *mdp);
void mtk_mdp_direct_snapshot(struct mtk_mdp_dev *mdp);
bool mtk_mdp_direct_fmt(const struct mtk_mdp_fmt *fmt);
bool mtk_mdp_direct_job(struct mtk_mdp_ctx *ctx);
int mtk_mdp_direct_process(struct mtk_mdp_ctx *ctx);
bool mtk_mdp_direct_packing(void);
const struct mtk_mdp_frame *mtk_mdp_origin_find(struct mtk_mdp_ctx *ctx, bool usable);

extern struct platform_driver mtk_mdp_pipe0_driver;

#endif /* __MTK_MDP_DIRECT_H__ */
