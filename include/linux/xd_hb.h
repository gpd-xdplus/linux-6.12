/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Tick-independent liveness marks for the bring-up heartbeat page. The tick
 * itself stops on an idle CPU under NOHZ, so a hung core cannot be told from
 * an idle one by jiffies alone; these marks carry the arch timer count.
 */
#ifndef _LINUX_XD_HB_H
#define _LINUX_XD_HB_H

#define XD_HB_SWITCH	1
#define XD_HB_IDLE_IN	2
#define XD_HB_IDLE_OUT	3
#define XD_HB_CLK_PLL	4
#define XD_HB_REGULATOR	5
#define XD_HB_CPUFREQ	6
#define XD_HB_SYSIRQ_IN	7
#define XD_HB_SYSIRQ_OUT	8
#define XD_HB_DSI_IRQ	9

/* Set by "xd612_witness=1" on the command line; every witness is inert without it. */
#ifdef CONFIG_XD612_WITNESS
extern bool xd612_witness;

void xd_hb_mark(unsigned int site, unsigned long arg);
void xd_hb_ipi(void);
void xd_hb_pd(const char *name, u32 ev);
void xd_hb_probe(const char *name, u32 ev, int ret);
void xd_hb_sysirq(u32 idx, u32 want, u32 got);
#else
#define xd612_witness false
static inline void xd_hb_mark(unsigned int site, unsigned long arg) { }
static inline void xd_hb_ipi(void) { }
static inline void xd_hb_pd(const char *name, u32 ev) { }
static inline void xd_hb_probe(const char *name, u32 ev, int ret) { }
static inline void xd_hb_sysirq(u32 idx, u32 want, u32 got) { }
#endif

#endif
