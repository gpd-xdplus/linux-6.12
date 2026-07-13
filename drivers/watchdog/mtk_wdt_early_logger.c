// SPDX-License-Identifier: GPL-2.0+
/*
 * Vendor-format RAM console logger for GPD XD+ (MT8173) mainline port.
 *
 * Writes the kernel console log to 0x44400000 in the MediaTek vendor
 * mtk_ram_console format (sig 0x43474244 = "DBRR") so that the running
 * 3.18 vendor kernel can read it back via /proc/last_kmsg after a warm
 * (watchdog) reset — the one witness channel that works with no UART,
 * no /dev/mem, and no pstore in the recovery kernel.
 *
 * The vendor ram_console_buffer header is 64 bytes:
 *   sig, off_pl, off_lpl, sz_pl, off_lk, off_llk, sz_lk, padding[3],
 *   sz_buffer, off_linux, off_console, log_start, log_size, sz_console
 *
 * We set sz_pl=sz_lk=0 (no preloader/LK reboot reason), off_linux and
 * off_console to point past the header, and write the console log as a
 * circular buffer in the console area. The 3.18 kernel's
 * ram_console_lastk_show() either parses the console area or, if the
 * offsets don't perfectly match, dumps the raw buffer — either way the
 * log text is visible in /proc/last_kmsg.
 *
 * This runs as an early_param at parse_early_param() time in setup_arch(),
 * before smp_init_cpus() — i.e. before the PSCI/SMP hang — so the early
 * boot log is captured. The MTK watchdog (enabled via mtk_wdt_early
 * early_param) barks on hang → warm reset → DRAM preserved → 3.18 kernel
 * reads our log.
 *
 * Cmdline: mtk_ramlog                 (enable, 64KB @ 0x44400000)
 *          mtk_ramlog=0x44400000      (specify address)
 *          mtk_ramlog=0               (disable)
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/console.h>
#include <linux/slab.h>
#include <asm/barrier.h>
#include <asm/fixmap.h>

#define VENDOR_RAM_CONSOLE_SIG		0x43474244	/* "DBRR" */
#define VENDOR_RAM_CONSOLE_SIZE		0x10000		/* 64 KB, matches CONFIG_MTK_RAM_CONSOLE_DRAM_SIZE */
#define VENDOR_RAM_CONSOLE_DEFAULT_ADDR	0x44400000UL

/* Vendor mtk_ram_console.c struct ram_console_buffer (64 bytes). */
struct vendor_ram_console_buffer {
	u32 sig;		/* 0x00: REBOOT_REASON_SIG */
	u32 off_pl;		/* 0x04: preloader reason offset */
	u32 off_lpl;		/* 0x08: last preloader reason offset */
	u32 sz_pl;		/* 0x0c: preloader reason size */
	u32 off_lk;		/* 0x10: LK reason offset */
	u32 off_llk;		/* 0x14: last LK reason offset */
	u32 sz_lk;		/* 0x18: LK reason size */
	u32 padding[3];		/* 0x1c: reserved */
	u32 sz_buffer;		/* 0x28: total buffer size */
	u32 off_linux;		/* 0x2c: linux reboot reason offset */
	u32 off_console;	/* 0x30: console log offset */
	u32 log_start;		/* 0x34: circular buffer read pos */
	u32 log_size;		/* 0x38: bytes of valid log data */
	u32 sz_console;		/* 0x3c: console area size */
};

static struct vendor_ram_console_buffer __iomem *vrc_buf;
static void __iomem *vrc_console;
static u32 vrc_console_size;
static u32 vrc_write_pos;

static void vrc_write_byte(char c)
{
	if (vrc_write_pos >= vrc_console_size)
		vrc_write_pos = 0;
	iowrite8(c, vrc_console + vrc_write_pos);
	vrc_write_pos++;
}

static void vrc_console_write(struct console *con, const char *s, unsigned count)
{
	unsigned i;

	if (!vrc_console)
		return;

	for (i = 0; i < count; i++) {
		char c = s[i];
		if (c == '\n') {
			vrc_write_byte('\r');
			vrc_write_byte('\n');
		} else {
			vrc_write_byte(c);
		}
	}

	/* Update the log_size in the header (up to console_size). */
	u32 written = vrc_write_pos;
	if (written > vrc_console_size)
		written = vrc_console_size;
	iowrite32(written, &vrc_buf->log_size);
	iowrite32(vrc_write_pos <= vrc_console_size ? 0 : vrc_write_pos - vrc_console_size,
		  &vrc_buf->log_start);
	/* Flush the write buffer. */
	wmb();
}

static struct console vrc_console_drv = {
	.name	= "vrcram",
	.write	= vrc_console_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED | CON_ANYTIME,
	.index	= -1,
};

static int __init early_mtk_ramlog_setup(char *buf)
{
	phys_addr_t addr = VENDOR_RAM_CONSOLE_DEFAULT_ADDR;
	void __iomem *mem;
	struct vendor_ram_console_buffer hdr;

	if (buf && *buf) {
		unsigned long long val = simple_strtoull(buf, NULL, 0);
		if (val == 0)
			return 0;
		addr = (phys_addr_t)val;
	}

	/* Use early_ioremap temporarily to set up the buffer. */
	mem = early_ioremap(addr, VENDOR_RAM_CONSOLE_SIZE);
	if (!mem) {
		pr_warn("vrcram: early_ioremap failed @%pa, skipping\n", &addr);
		return 0;
	}

	/* Build a minimal valid vendor header.  No preloader/LK reason data. */
	hdr.sig = VENDOR_RAM_CONSOLE_SIG;
	hdr.off_pl = 0;
	hdr.off_lpl = 0;
	hdr.sz_pl = 0;
	hdr.off_lk = 0;
	hdr.off_llk = 0;
	hdr.sz_lk = 0;
	hdr.padding[0] = 0;
	hdr.padding[1] = 0;
	hdr.padding[2] = 0;
	hdr.sz_buffer = VENDOR_RAM_CONSOLE_SIZE;
	hdr.off_linux = sizeof(struct vendor_ram_console_buffer); /* 64 */
	/* off_linux must be 512 to match the 3.18 kernel's default (line 495 of
	 * mtk_ram_console.c: "buffer->off_linux = 512; OTA:leave enough space").
	 * The 3.18 kernel will overwrite off_linux during its init anyway, but
	 * setting it here helps the header check pass on the read-back path. */
	hdr.off_linux = 512;
	hdr.off_console = 512;	/* Console starts right after the linux reason area. */
	hdr.log_start = 0;
	hdr.log_size = 0;
	hdr.sz_console = VENDOR_RAM_CONSOLE_SIZE - hdr.off_console;

	/* Write the header to DRAM. */
	memcpy_toio(mem, &hdr, sizeof(hdr));
	/* Zero the console area. */
	memset_io(mem + hdr.off_console, 0, hdr.sz_console);

	early_iounmap(mem, VENDOR_RAM_CONSOLE_SIZE);

	/* Set up a persistent fixmap for the lifetime of the kernel. */
	set_fixmap_io(FIX_VRC_RAM, addr & PAGE_MASK);
	mem = (void __iomem *)__fix_to_virt(FIX_VRC_RAM);
	mem += addr & ~PAGE_MASK;

	vrc_buf = mem;
	vrc_console = mem + hdr.off_console;
	vrc_console_size = hdr.sz_console;
	vrc_write_pos = 0;

	register_console(&vrc_console_drv);

	pr_warn("vrcram: vendor-format RAM logger @%pa, size=0x%x, console=0x%x\n",
		&addr, VENDOR_RAM_CONSOLE_SIZE, hdr.sz_console);
	return 0;
}
early_param("mtk_ramlog", early_mtk_ramlog_setup);