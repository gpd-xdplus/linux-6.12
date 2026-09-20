/* SPDX-License-Identifier: GPL-2.0 */
#ifndef XD612_DISPDUMP_H
#define XD612_DISPDUMP_H

#define XDD_MMSYS	BIT(0)
#define XDD_MUTEX	BIT(1)
#define XDD_OVL0	BIT(2)
#define XDD_RDMA0	BIT(3)
#define XDD_COLOR0	BIT(4)
#define XDD_AAL		BIT(5)
#define XDD_OD		BIT(6)
#define XDD_UFOE	BIT(7)
#define XDD_DSI0	BIT(8)
#define XDD_MIPITX	BIT(9)
#define XDD_LARB0	BIT(10)
#define XDD_SMICOM	BIT(11)
#define XDD_M4U		BIT(12)
#define XDD_INFRA	BIT(13)
#define XDD_PM		BIT(16)
#define XDD_MEM		(XDD_LARB0 | XDD_SMICOM | XDD_M4U | XDD_INFRA | XDD_PM)
#define XDD_ENGINES	(XDD_MMSYS | XDD_MUTEX | XDD_OVL0 | XDD_RDMA0 | XDD_COLOR0 | \
			 XDD_AAL | XDD_OD | XDD_UFOE)
#define XDD_ALL		(XDD_ENGINES | XDD_DSI0 | XDD_MIPITX | XDD_MEM)

void xd612_dispdump(const char *tag, unsigned int mask);
void xd612_regmap_snap(void);

#endif
