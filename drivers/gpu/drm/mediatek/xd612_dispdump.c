// SPDX-License-Identifier: GPL-2.0
/*
 * XDTRACE instrument: dump every display-path register block so a boot can
 * be diffed against the vendor kernel's dispsys dump without looking at the
 * panel. Reads only; blocks are ioremapped on first use.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/memremap.h>
#include <linux/mm.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include "xd612_dispdump.h"

struct xd_range { u32 lo, hi; };
struct xd_block {
	const char *name;
	phys_addr_t pa;
	const struct xd_range *ranges;
	int nranges;
	void __iomem *va;
};

static const struct xd_range r_mmsys[] = { { 0x000, 0x11c }, { 0xf00, 0xf3c } };
static const struct xd_range r_mutex[] = { { 0x000, 0x03c } };
static const struct xd_range r_ovl[]   = { { 0x000, 0x0fc }, { 0x1d4, 0x200 }, { 0x240, 0x258 }, { 0xf40, 0xfa0 } };
static const struct xd_range r_rdma[]  = { { 0x000, 0x09c }, { 0xf00, 0xf00 } };
static const struct xd_range r_color[] = { { 0x400, 0x40c }, { 0xc00, 0xc00 }, { 0xc50, 0xc54 } };
static const struct xd_range r_aal[]   = { { 0x000, 0x03c }, { 0x20c, 0x214 }, { 0x2a0, 0x2a4 }, { 0x354, 0x354 }, { 0x3b0, 0x3b0 } };
static const struct xd_range r_od[]    = { { 0x000, 0x04c }, { 0x0c0, 0x0c0 } };
static const struct xd_range r_ufoe[]  = { { 0x000, 0x01c } };
static const struct xd_range r_dsi[]   = { { 0x000, 0x1bc } };
static const struct xd_range r_mipi[]  = { { 0x000, 0x08c } };
/* Memory side of the OVL fetch: larb0 port config, SMI common, M4U, infra 4GB bit. */
static const struct xd_range r_larb0[] = { { 0x000, 0x03c }, { 0x380, 0x3bc }, { 0xf00, 0xf0c } };
static const struct xd_range r_smicom[] = { { 0x100, 0x11c }, { 0x200, 0x23c }, { 0x300, 0x300 }, { 0x444, 0x444 } };
static const struct xd_range r_m4u[]   = { { 0x000, 0x05c }, { 0x110, 0x15c } };
static const struct xd_range r_infra[] = { { 0xf00, 0xf00 } };

#define B(n, a, r) { n, a, r, ARRAY_SIZE(r), NULL }
static struct xd_block blocks[] = {
	B("mmsys", 0x14000000, r_mmsys),
	B("mutex", 0x14020000, r_mutex),
	B("ovl0",  0x1400c000, r_ovl),
	B("rdma0", 0x1400e000, r_rdma),
	B("color0",0x14013000, r_color),
	B("aal",   0x14015000, r_aal),
	B("od",    0x14023000, r_od),
	B("ufoe",  0x1401a000, r_ufoe),
	B("dsi0",  0x1401b000, r_dsi),
	B("mipitx",0x10215000, r_mipi),
	B("larb0", 0x14021000, r_larb0),
	B("smicom",0x14022000, r_smicom),
	B("m4u",   0x10205000, r_m4u),
	B("infra", 0x10001000, r_infra),
};

static void dump_block(const char *tag, struct xd_block *b)
{
	int i;
	u32 o;

	if (!b->va) {
		b->va = ioremap(b->pa, SZ_4K);
		if (!b->va) {
			pr_info("XDDUMP %s %s: ioremap failed\n", tag, b->name);
			return;
		}
	}
	for (i = 0; i < b->nranges; i++) {
		for (o = b->ranges[i].lo; o <= b->ranges[i].hi; o += 16) {
			u32 w[4] = { 0, 0, 0, 0 };
			int n = 0, k;

			for (k = 0; k < 4 && o + 4 * k <= b->ranges[i].hi; k++, n++)
				w[k] = readl(b->va + o + 4 * k);
			if (n == 4)
				pr_info("XDDUMP %s %s+%03x: %08x %08x %08x %08x\n",
					tag, b->name, o, w[0], w[1], w[2], w[3]);
			else if (n == 3)
				pr_info("XDDUMP %s %s+%03x: %08x %08x %08x\n",
					tag, b->name, o, w[0], w[1], w[2]);
			else if (n == 2)
				pr_info("XDDUMP %s %s+%03x: %08x %08x\n",
					tag, b->name, o, w[0], w[1]);
			else
				pr_info("XDDUMP %s %s+%03x: %08x\n", tag, b->name, o, w[0]);
		}
	}
}

/* Runtime-PM state of the fetch chain: the OVL device, its larb, the SMI common. */
static void dump_pm(const char *tag, const char *name)
{
	struct device *dev = bus_find_device_by_name(&platform_bus_type, NULL, name);

	if (!dev) {
		pr_info("XDDUMP %s pm %s: no device\n", tag, name);
		return;
	}
	pr_info("XDDUMP %s pm %s: status=%d usage=%d disable_depth=%d links=%d\n", tag, name,
		dev->power.runtime_status, atomic_read(&dev->power.usage_count),
		dev->power.disable_depth, !list_empty(&dev->links.suppliers));
	put_device(dev);
}

void xd612_dispdump(const char *tag, unsigned int mask)
{
	int i;

	if (mask & XDD_PM) {
		dump_pm(tag, "1400c000.ovl");
		dump_pm(tag, "14021000.larb");
		dump_pm(tag, "14022000.smi");
		dump_pm(tag, "10205000.iommu");
	}

	if (mask & XDD_DSI0) {
		struct xd_block *b = &blocks[8];

		if (!b->va)
			b->va = ioremap(b->pa, SZ_4K);
		if (b->va)
			pr_info("XDDUMP %s dsilag start %x %x con %x %x mode %x %x ps %x %x\n", tag,
				readl(b->va + 0x00), readl(b->va + 0x00),
				readl(b->va + 0x10), readl(b->va + 0x10),
				readl(b->va + 0x14), readl(b->va + 0x14),
				readl(b->va + 0x1c), readl(b->va + 0x1c));
	}

	for (i = 0; i < ARRAY_SIZE(blocks); i++)
		if (mask & BIT(i))
			dump_block(tag, &blocks[i]);
}

/*
 * Register map snapshot for the DA peek: whole display blocks, raw, at
 * XD_MAP_PA, plus each OVL layer's IOVA resolved and its pixels sampled.
 */
#define XD_MAP_PA	0x44542000UL
#define XD_MAP_SZ	0x20000
#define XD_MAP_PIX	0x8000
#define XD_MAP_SCAN	0x10000
#define XD_MAP_VITALS	0xa000

struct xd_win { const char *name; phys_addr_t pa; u32 len; void __iomem *va; };
static struct xd_win wins[] = {
	{ "mmsys",  0x14000000, 0x1000 }, { "ovl0",  0x1400c000, 0x1000 },
	{ "rdma0",  0x1400e000, 0x1000 }, { "color0", 0x14013000, 0x1000 },
	{ "aal",    0x14015000, 0x400 },  { "ufoe",  0x1401a000, 0x400 },
	{ "dsi0",   0x1401b000, 0x400 },  { "pwm0",  0x1401e000, 0x100 },
	{ "mutex",  0x14020000, 0x400 },  { "od",    0x14023000, 0x1000 },
	{ "mipitx", 0x10215000, 0x100 },
};

static void *xd_map;
static u32 xd_seq;

/*
 * Vitals history at XD_MAP_VITALS: one 64-byte record per snapshot for the
 * whole boot, so a transient (an inverted or white panel early on) survives
 * later snapshots. The DSI state is sampled 64 times, since one read can land
 * in blanking where the lanes are legitimately idle.
 */
struct xd_vital {
	u32 seq, ms, dbg3_idle, dbg3_hs, dsi_start, dsi_mode, dsi_intsta, rdma_sta;
	u32 l0_addr, l0_con, l0_pa, pix_or, pix_and, pix_sum, cmdq0, cmdq1;
};

static void xd612_vitals(void)
{
	struct xd_vital *v;
	void __iomem *dsi = wins[6].va, *ov = wins[1].va, *rd = wins[2].va;
	u32 n = xd_seq - 1, k;

	if (!xd_map || !dsi || !ov || n >= (XD_MAP_SCAN - XD_MAP_VITALS) / sizeof(*v))
		return;
	v = (struct xd_vital *)(xd_map + XD_MAP_VITALS) + n;
	v->seq = xd_seq;
	v->ms = jiffies_to_msecs(jiffies - INITIAL_JIFFIES);
	v->dbg3_idle = v->dbg3_hs = 0;
	for (k = 0; k < 64; k++) {
		u32 d;

		readl(dsi + 0x154);
		d = readl(dsi + 0x154);
		if (d == 0x01010101)
			v->dbg3_idle++;
		else if ((d & 0x1f00) == 0x0800)
			v->dbg3_hs++;
		udelay(3);
	}
	v->dsi_start = readl(dsi + 0x00);
	v->dsi_mode = readl(dsi + 0x14);
	v->dsi_intsta = readl(dsi + 0x0c);
	v->rdma_sta = rd ? readl(rd + 0x04) : 0;
	v->l0_addr = readl(ov + 0xf40);
	v->l0_con = readl(ov + 0x30);
	v->cmdq0 = readl(dsi + 0x200);
	v->cmdq1 = readl(dsi + 0x204);
	{
		u32 *p = xd_map + XD_MAP_PIX;
		u32 or = 0, and = ~0u;
		u64 sum = 0;

		v->l0_pa = p[5];
		for (k = 0; k < 256 && p[7]; k++) {
			or |= p[8 + k];
			and &= p[8 + k];
			sum += (p[8 + k] & 0xff) + ((p[8 + k] >> 8) & 0xff) + ((p[8 + k] >> 16) & 0xff);
		}
		v->pix_or = or;
		v->pix_and = and;
		v->pix_sum = (u32)div_u64(sum, 768);
	}
}

void xd612_regmap_snap(void)
{
	struct device *ovl;
	struct iommu_domain *dom = NULL;
	void __iomem *ov;
	u32 off = 16, *hdr;
	int i, l;

	if (!xd_map)
		xd_map = memremap(XD_MAP_PA, XD_MAP_SZ, MEMREMAP_WC);
	if (!xd_map)
		return;
	hdr = xd_map;
	hdr[0] = 0x504d4458;	/* "XDMP" */
	hdr[1] = ++xd_seq;
	hdr[2] = (u32)jiffies;
	hdr[3] = ARRAY_SIZE(wins);
	for (i = 0; i < ARRAY_SIZE(wins); i++) {
		struct xd_win *w = &wins[i];
		u32 o, *d;

		if (!w->va)
			w->va = ioremap(w->pa, SZ_4K);
		d = xd_map + off;
		d[0] = w->pa;
		d[1] = w->va ? w->len : 0;
		off += 8;
		/* Read twice: the DSI block can hand back the previous read. */
		for (o = 0; w->va && o < w->len; o += 4) {
			readl(w->va + o);
			d[2 + o / 4] = readl(w->va + o);
		}
		off += w->len;
	}

	ov = wins[1].va;
	ovl = bus_find_device_by_name(&platform_bus_type, NULL, "1400c000.ovl");
	if (ovl) {
		dom = iommu_get_domain_for_dev(ovl);
		put_device(ovl);
	}
	for (l = 0; ov && l < 4; l++) {
		u32 *p = xd_map + XD_MAP_PIX + l * 0x800;
		u32 con = readl(ov + 0x30 + 0x20 * l);
		u32 size = readl(ov + 0x38 + 0x20 * l);
		u32 pitch = readl(ov + 0x44 + 0x20 * l) & 0xffff;
		u32 addr = readl(ov + 0xf40 + 0x20 * l);
		u32 wd = size & 0xfff, ht = (size >> 16) & 0xfff;
		int x, y;

		p[0] = readl(ov + 0x2c);
		p[1] = con; p[2] = size; p[3] = pitch; p[4] = addr;
		p[5] = dom ? (u32)iommu_iova_to_phys(dom, addr) : 0xdead;
		p[6] = dom ? (u32)(iommu_iova_to_phys(dom, addr) >> 32) : 0;
		p[7] = 0;
		if (!dom || !wd || !ht || !pitch)
			continue;
		/* 16x16 grid; 0xbad0bad0 = unmapped, 0xbad1bad1 = not in the linear map. */
		for (y = 0; y < 16; y++) {
			for (x = 0; x < 16; x++) {
				u64 iova = addr + (u64)(ht * y / 16) * pitch + (wd * x / 16) * 4;
				phys_addr_t pa = iommu_iova_to_phys(dom, iova) & 0xffffffffULL;
				u32 v;

				if (!pa)
					v = 0xbad0bad0;
				else if (!pfn_valid(PHYS_PFN(pa)))
					v = 0xbad1bad1;
				else
					v = *(u32 *)phys_to_virt(pa);
				p[8 + y * 16 + x] = v;
			}
		}
		p[7] = 256;
	}

	/* Map of the whole IOVA space: one record per mapped megabyte, with a
	 * content signature, so a buffer holding pixels can be found without
	 * knowing who allocated it.
	 */
	if (dom) {
		u32 *m = xd_map + XD_MAP_SCAN;
		u64 iova;
		int n = 0;

		for (iova = 0; iova < 0x100000000ULL && n < 4095; iova += SZ_1M) {
			phys_addr_t pa = iommu_iova_to_phys(dom, iova);
			u32 nz = 0, distinct = 0, first = 0, prev = 0;
			int k;

			if (!pa || !pfn_valid(PHYS_PFN(pa)))
				continue;
			for (k = 0; k < 64; k++) {
				phys_addr_t p2 = iommu_iova_to_phys(dom, iova + k * (SZ_1M / 64));
				u32 v;

				if (!p2 || !pfn_valid(PHYS_PFN(p2)))
					continue;
				v = *(u32 *)phys_to_virt(p2);
				if (v) {
					nz++;
					if (!first)
						first = v;
				}
				if (k && v != prev)
					distinct++;
				prev = v;
			}
			m[n * 4 + 0] = (u32)iova;
			m[n * 4 + 1] = (u32)pa;
			m[n * 4 + 2] = nz | (distinct << 8) | ((u32)(pa >> 32) << 24);
			m[n * 4 + 3] = first;
			n++;
		}
		/* Count last, clear of the block table, plus a zero sentinel. */
		m[n * 4 + 0] = 0;
		m[n * 4 + 1] = 0;
		((u32 *)(xd_map + XD_MAP_SCAN - 16))[0] = n;
	}
	xd612_vitals();
}
