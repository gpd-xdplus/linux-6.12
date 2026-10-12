// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT8173/MT8176 "mt-boot" CPU enable-method.
 *
 * The BL31 shipped on the GPD XD+ answers PSCI CPU_ON by writing the warm
 * entry point only; it does not power the target core's MTCMOS domain.
 * The vendor 3.18 kernel therefore wraps the PSCI cpu_operations and drives
 * the SPM power-control registers itself after CPU_ON returns. This is that
 * wrapper, translated from the vendor mtcmos.c / mt_psci.c.
 *
 * Every wait is bounded so a silent power sequence failure logs and fails
 * cpu_boot instead of spinning forever with no witness.
 */

#define pr_fmt(fmt) "mt-boot: " fmt

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/smp.h>
#include <linux/soc/mediatek/infracfg.h>
#include <linux/spinlock.h>
#include <asm/cpu_ops.h>
#include <asm/cputype.h>
#include <asm/smp_plat.h>

/* SPM (scpsys) registers */
#define SPM_POWERON_CONFIG_SET		0x0000
#define SPM_PROJECT_CODE		0x0b16
#define SPM_CA7_CPU0_PWR_CON		0x0200
#define SPM_CA7_CPU1_PWR_CON		0x0218
#define SPM_CA7_CPU2_PWR_CON		0x021c
#define SPM_CA7_CPU3_PWR_CON		0x0220
#define SPM_CA7_CPU0_L1_PDN		0x025c
#define SPM_CA7_CPU1_L1_PDN		0x0264
#define SPM_CA7_CPU2_L1_PDN		0x026c
#define SPM_CA7_CPU3_L1_PDN		0x0274
#define SPM_CA15_CPU0_PWR_CON		0x02a0
#define SPM_CA15_CPU1_PWR_CON		0x02a4
#define SPM_CA15_CPU2_PWR_CON		0x02a8
#define SPM_CA15_CPU3_PWR_CON		0x02ac
#define SPM_CA15_CPUTOP_PWR_CON		0x02b0
#define SPM_CA15_L1_PWR_CON		0x02b4
#define SPM_CA15_L2_PWR_CON		0x02b8
#define SPM_SLEEP_DUAL_VCORE_PWR_CON	0x0404
#define SPM_PWR_STATUS			0x060c
#define SPM_PWR_STATUS_2ND		0x0610
#define SPM_SLEEP_TIMER_STA		0x0720

/* *_PWR_CON bits */
#define SRAM_ISOINT_B			BIT(6)
#define SRAM_CKISO			BIT(5)
#define PWR_CLK_DIS			BIT(4)
#define PWR_ON_2ND			BIT(3)
#define PWR_ON				BIT(2)
#define PWR_ISO				BIT(1)
#define PWR_RST_B			BIT(0)

/* SPM_CA7_CPUn_L1_PDN */
#define L1_PDN_ACK			BIT(8)
#define L1_PDN				BIT(0)

/* SPM_CA15_L1_PWR_CON: per-core PDN bit n, ACK bit 8+n */
#define CA15_L1_PDN(n)			BIT(n)
#define CA15_L1_PDN_ACK(n)		BIT(8 + (n))

/* SPM_CA15_L2_PWR_CON */
#define CA15_L2_PDN_ACK			BIT(8)
#define CA15_L2_PDN			BIT(0)

/* SPM_PWR_STATUS / _2ND */
#define CA15_CPU(n)			BIT(16 + (n))
#define CA15_CPUTOP			BIT(15)
#define CA7_CPU(n)			BIT(9 + (n))

/* SPM_SLEEP_TIMER_STA */
#define CA15_CPUTOP_STANDBYWFI		BIT(25)
#define CA15_CPU_STANDBYWFI(n)		BIT(20 + (n))
#define CA7_CPU_STANDBYWFI(n)		BIT(16 + (n))

/* SPM_SLEEP_DUAL_VCORE_PWR_CON */
#define VCA15_PWR_ISO			BIT(13)

/* infracfg TOP_AXI_PROT_EN bit for the big cluster ADB; absent from 6.12 */
#define MT8173_TOP_AXI_PROT_EN_CA15_ADB	BIT(30)

/* MCUCFG */
#define CA15L_MISCDBG			0x020c
#define CA15L_ACINACTM			BIT(0)

#define MTBOOT_POLL_US			1
#define MTBOOT_TIMEOUT_US		(500 * 1000)

extern const struct cpu_operations cpu_psci_ops;

static struct regmap *spm;
static struct regmap *infracfg;
static struct regmap *mcucfg;
static DEFINE_SPINLOCK(mtboot_lock);
/* firmware that sequences core power itself (SMCCC >= 1.0, i.e. upstream TF-A) */
static bool fw_powers_cores;

static inline u32 spm_read(u32 reg)
{
	u32 v = 0;

	regmap_read(spm, reg, &v);
	return v;
}

static inline void spm_write(u32 reg, u32 val)
{
	regmap_write(spm, reg, val);
}

static inline void spm_set(u32 reg, u32 bits)
{
	spm_write(reg, spm_read(reg) | bits);
}

static inline void spm_clr(u32 reg, u32 bits)
{
	spm_write(reg, spm_read(reg) & ~bits);
}

/* Bounded wait for (reg & mask) == want. */
static int spm_wait(u32 reg, u32 mask, u32 want, const char *what)
{
	u32 v;
	int ret;

	ret = regmap_read_poll_timeout_atomic(spm, reg, v, (v & mask) == want,
					      MTBOOT_POLL_US, MTBOOT_TIMEOUT_US);
	if (ret)
		pr_err("%s timed out: reg %#x = %#x, want %#x/%#x\n",
		       what, reg, v, want, mask);
	return ret;
}

static int spm_wait_status(u32 bit, bool on, const char *what)
{
	int ret;

	ret = spm_wait(SPM_PWR_STATUS, bit, on ? bit : 0, what);
	if (ret)
		return ret;
	return spm_wait(SPM_PWR_STATUS_2ND, bit, on ? bit : 0, what);
}

static void spm_enable_register_control(void)
{
	spm_write(SPM_POWERON_CONFIG_SET, (SPM_PROJECT_CODE << 16) | BIT(0));
}

/* Little cluster (CA7 in register naming, A53 on silicon), core n. */
static int little_core_power(unsigned int n, bool on, bool wait_wfi)
{
	static const u32 pwr_con[] = {
		SPM_CA7_CPU0_PWR_CON, SPM_CA7_CPU1_PWR_CON,
		SPM_CA7_CPU2_PWR_CON, SPM_CA7_CPU3_PWR_CON,
	};
	static const u32 l1_pdn[] = {
		SPM_CA7_CPU0_L1_PDN, SPM_CA7_CPU1_L1_PDN,
		SPM_CA7_CPU2_L1_PDN, SPM_CA7_CPU3_L1_PDN,
	};
	unsigned long flags;
	int ret;

	if (n >= ARRAY_SIZE(pwr_con))
		return -EINVAL;

	spm_enable_register_control();

	if (!on) {
		if (wait_wfi) {
			ret = spm_wait(SPM_SLEEP_TIMER_STA, CA7_CPU_STANDBYWFI(n),
				       CA7_CPU_STANDBYWFI(n), "little wfi");
			if (ret)
				return ret;
		}

		spin_lock_irqsave(&mtboot_lock, flags);
		spm_set(pwr_con[n], PWR_ISO);
		spm_set(pwr_con[n], SRAM_CKISO);
		spm_clr(pwr_con[n], SRAM_ISOINT_B);
		spm_set(l1_pdn[n], L1_PDN);
		ret = spm_wait(l1_pdn[n], L1_PDN_ACK, L1_PDN_ACK, "little l1 pdn");
		spm_clr(pwr_con[n], PWR_RST_B);
		spm_set(pwr_con[n], PWR_CLK_DIS);
		spm_clr(pwr_con[n], PWR_ON);
		spm_clr(pwr_con[n], PWR_ON_2ND);
		ret = ret ?: spm_wait_status(CA7_CPU(n), false, "little off");
		spin_unlock_irqrestore(&mtboot_lock, flags);
		return ret;
	}

	spin_lock_irqsave(&mtboot_lock, flags);
	spm_set(pwr_con[n], PWR_ON);
	udelay(1);
	spm_set(pwr_con[n], PWR_ON_2ND);
	ret = spm_wait_status(CA7_CPU(n), true, "little on");
	spm_clr(pwr_con[n], PWR_ISO);
	spm_clr(l1_pdn[n], L1_PDN);
	ret = ret ?: spm_wait(l1_pdn[n], L1_PDN_ACK, 0, "little l1 up");
	udelay(1);
	spm_set(pwr_con[n], SRAM_ISOINT_B);
	spm_clr(pwr_con[n], SRAM_CKISO);
	spm_clr(pwr_con[n], PWR_CLK_DIS);
	spm_set(pwr_con[n], PWR_RST_B);
	spin_unlock_irqrestore(&mtboot_lock, flags);
	return ret;
}

/* Big cluster top (CA15 in register naming, A72 on silicon): L2, bus, rails. */
static int big_cluster_power(bool on, bool wait_wfi)
{
	unsigned long flags;
	int ret;

	spm_enable_register_control();

	if (!on) {
		regmap_update_bits(mcucfg, CA15L_MISCDBG, CA15L_ACINACTM,
				   CA15L_ACINACTM);
		if (wait_wfi) {
			ret = spm_wait(SPM_SLEEP_TIMER_STA, CA15_CPUTOP_STANDBYWFI,
				       CA15_CPUTOP_STANDBYWFI, "big top wfi");
			if (ret)
				return ret;
		}
		ret = mtk_infracfg_set_bus_protection(infracfg,
				MT8173_TOP_AXI_PROT_EN_CA15_ADB, true);
		if (ret)
			pr_err("bus protection set failed: %d\n", ret);

		spin_lock_irqsave(&mtboot_lock, flags);
		spm_set(SPM_CA15_CPUTOP_PWR_CON, SRAM_CKISO);
		spm_clr(SPM_CA15_CPUTOP_PWR_CON, SRAM_ISOINT_B);
		spm_set(SPM_CA15_L2_PWR_CON, CA15_L2_PDN);
		ret = spm_wait(SPM_CA15_L2_PWR_CON, CA15_L2_PDN_ACK,
			       CA15_L2_PDN_ACK, "big l2 pdn");
		spm_clr(SPM_CA15_CPUTOP_PWR_CON, PWR_RST_B);
		spm_set(SPM_CA15_CPUTOP_PWR_CON, PWR_CLK_DIS);
		spm_set(SPM_CA15_CPUTOP_PWR_CON, PWR_ISO);
		spm_clr(SPM_CA15_CPUTOP_PWR_CON, PWR_ON);
		spm_clr(SPM_CA15_CPUTOP_PWR_CON, PWR_ON_2ND);
		ret = ret ?: spm_wait_status(CA15_CPUTOP, false, "big top off");
		spin_unlock_irqrestore(&mtboot_lock, flags);

		if (!(spm_read(SPM_SLEEP_DUAL_VCORE_PWR_CON) & VCA15_PWR_ISO))
			spm_set(SPM_SLEEP_DUAL_VCORE_PWR_CON, VCA15_PWR_ISO);
		return ret;
	}

	if (spm_read(SPM_SLEEP_DUAL_VCORE_PWR_CON) & VCA15_PWR_ISO)
		spm_clr(SPM_SLEEP_DUAL_VCORE_PWR_CON, VCA15_PWR_ISO);

	spin_lock_irqsave(&mtboot_lock, flags);
	spm_set(SPM_CA15_CPUTOP_PWR_CON, PWR_ON);
	ret = spm_wait(SPM_PWR_STATUS, CA15_CPUTOP, CA15_CPUTOP, "big top on");
	spm_set(SPM_CA15_CPUTOP_PWR_CON, PWR_ON_2ND);
	ret = ret ?: spm_wait(SPM_PWR_STATUS_2ND, CA15_CPUTOP, CA15_CPUTOP,
			      "big top on 2nd");
	spm_clr(SPM_CA15_CPUTOP_PWR_CON, PWR_CLK_DIS);
	spm_clr(SPM_CA15_L2_PWR_CON, CA15_L2_PDN);
	ret = ret ?: spm_wait(SPM_CA15_L2_PWR_CON, CA15_L2_PDN_ACK, 0,
			      "big l2 up");
	spm_set(SPM_CA15_CPUTOP_PWR_CON, SRAM_ISOINT_B);
	spm_clr(SPM_CA15_CPUTOP_PWR_CON, SRAM_CKISO);
	spm_clr(SPM_CA15_CPUTOP_PWR_CON, PWR_ISO);
	spm_set(SPM_CA15_CPUTOP_PWR_CON, PWR_RST_B);
	spin_unlock_irqrestore(&mtboot_lock, flags);

	if (mtk_infracfg_clear_bus_protection(infracfg,
			MT8173_TOP_AXI_PROT_EN_CA15_ADB, true))
		pr_err("bus protection clear failed\n");
	regmap_update_bits(mcucfg, CA15L_MISCDBG, CA15L_ACINACTM, 0);
	return ret;
}

/* Big cluster core n. Brings the cluster top up/down around it. */
static int big_core_power(unsigned int n, bool on, bool wait_wfi)
{
	static const u32 pwr_con[] = {
		SPM_CA15_CPU0_PWR_CON, SPM_CA15_CPU1_PWR_CON,
		SPM_CA15_CPU2_PWR_CON, SPM_CA15_CPU3_PWR_CON,
	};
	u32 others = 0;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (n >= ARRAY_SIZE(pwr_con))
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(pwr_con); i++)
		if (i != n)
			others |= CA15_CPU(i);

	spm_enable_register_control();

	if (!on) {
		if (wait_wfi) {
			ret = spm_wait(SPM_SLEEP_TIMER_STA, CA15_CPU_STANDBYWFI(n),
				       CA15_CPU_STANDBYWFI(n), "big wfi");
			if (ret)
				return ret;
		}

		spin_lock_irqsave(&mtboot_lock, flags);
		spm_set(pwr_con[n], SRAM_CKISO);
		spm_set(SPM_CA15_L1_PWR_CON, CA15_L1_PDN(n));
		ret = spm_wait(SPM_CA15_L1_PWR_CON, CA15_L1_PDN_ACK(n),
			       CA15_L1_PDN_ACK(n), "big l1 pdn");
		spm_set(pwr_con[n], PWR_ISO);
		spm_clr(pwr_con[n], PWR_ON);
		spm_clr(pwr_con[n], PWR_ON_2ND);
		ret = ret ?: spm_wait_status(CA15_CPU(n), false, "big off");
		spm_clr(pwr_con[n], PWR_RST_B);
		spin_unlock_irqrestore(&mtboot_lock, flags);

		if (!(spm_read(SPM_PWR_STATUS) & others) &&
		    !(spm_read(SPM_PWR_STATUS_2ND) & others))
			ret = ret ?: big_cluster_power(false, wait_wfi);
		return ret;
	}

	if (!(spm_read(SPM_PWR_STATUS) & CA15_CPUTOP) &&
	    !(spm_read(SPM_PWR_STATUS_2ND) & CA15_CPUTOP)) {
		ret = big_cluster_power(true, wait_wfi);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(&mtboot_lock, flags);
	spm_set(pwr_con[n], PWR_ON);
	ret = spm_wait(SPM_PWR_STATUS, CA15_CPU(n), CA15_CPU(n), "big on");
	spm_set(pwr_con[n], PWR_ON_2ND);
	ret = ret ?: spm_wait(SPM_PWR_STATUS_2ND, CA15_CPU(n), CA15_CPU(n),
			      "big on 2nd");
	spm_clr(SPM_CA15_L1_PWR_CON, CA15_L1_PDN(n));
	ret = ret ?: spm_wait(SPM_CA15_L1_PWR_CON, CA15_L1_PDN_ACK(n), 0,
			      "big l1 up");
	spm_clr(pwr_con[n], SRAM_CKISO);
	spm_clr(pwr_con[n], PWR_ISO);
	spm_set(pwr_con[n], PWR_RST_B);
	spin_unlock_irqrestore(&mtboot_lock, flags);
	return ret;
}

static int core_power(unsigned int cpu, bool on, bool wait_wfi)
{
	u64 mpidr = cpu_logical_map(cpu);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);
	int ret;

	switch (cluster) {
	case 0:
		ret = little_core_power(core, on, wait_wfi);
		break;
	case 1:
		ret = big_core_power(core, on, wait_wfi);
		break;
	default:
		return -EINVAL;
	}

	pr_info("cpu%u (mpidr %#llx) power %s: %d, status %#x/%#x\n",
		cpu, mpidr, on ? "on" : "off", ret,
		spm_read(SPM_PWR_STATUS), spm_read(SPM_PWR_STATUS_2ND));
	return ret;
}

static int mtboot_init_regmaps(void)
{
	if (spm)
		return 0;

	spm = syscon_regmap_lookup_by_compatible("mediatek,mt8173-scpsys");
	if (IS_ERR(spm)) {
		pr_err("no scpsys syscon: %ld\n", PTR_ERR(spm));
		return PTR_ERR(spm);
	}
	infracfg = syscon_regmap_lookup_by_compatible("mediatek,mt8173-infracfg");
	if (IS_ERR(infracfg)) {
		pr_err("no infracfg syscon: %ld\n", PTR_ERR(infracfg));
		return PTR_ERR(infracfg);
	}
	mcucfg = syscon_regmap_lookup_by_compatible("mediatek,mt8173-mcucfg");
	if (IS_ERR(mcucfg)) {
		pr_err("no mcucfg syscon: %ld\n", PTR_ERR(mcucfg));
		return PTR_ERR(mcucfg);
	}

	{
		struct arm_smccc_res res;

		arm_smccc_smc(ARM_SMCCC_VERSION_FUNC_ID, 0, 0, 0, 0, 0, 0, 0, &res);
		fw_powers_cores = (s32)res.a0 >= 0x10000;
		pr_info("firmware SMCCC version %#lx: %s\n", res.a0,
			fw_powers_cores ? "PSCI only" : "kernel-side MTCMOS");
	}

	pr_info("ready, power status %#x/%#x\n",
		spm_read(SPM_PWR_STATUS), spm_read(SPM_PWR_STATUS_2ND));
	return 0;
}

static int __init mtboot_cpu_init(unsigned int cpu)
{
	return cpu_psci_ops.cpu_init(cpu);
}

static int __init mtboot_cpu_prepare(unsigned int cpu)
{
	int ret;

	ret = mtboot_init_regmaps();
	if (ret)
		return ret;
	return cpu_psci_ops.cpu_prepare(cpu);
}

static int mtboot_cpu_boot(unsigned int cpu)
{
	int ret;

	ret = cpu_psci_ops.cpu_boot(cpu);
	if (ret || fw_powers_cores)
		return ret;
	return core_power(cpu, true, true);
}

#ifdef CONFIG_HOTPLUG_CPU
static bool mtboot_cpu_can_disable(unsigned int cpu)
{
	return cpu_psci_ops.cpu_can_disable(cpu);
}

static int mtboot_cpu_disable(unsigned int cpu)
{
	return cpu_psci_ops.cpu_disable(cpu);
}

static void mtboot_cpu_die(unsigned int cpu)
{
	cpu_psci_ops.cpu_die(cpu);
}

static int mtboot_cpu_kill(unsigned int cpu)
{
	int ret;

	ret = cpu_psci_ops.cpu_kill(cpu);
	if (ret || fw_powers_cores)
		return ret;
	return core_power(cpu, false, true);
}
#endif

const struct cpu_operations mt_cpu_psci_ops = {
	.name		= "mt-boot",
	.cpu_init	= mtboot_cpu_init,
	.cpu_prepare	= mtboot_cpu_prepare,
	.cpu_boot	= mtboot_cpu_boot,
#ifdef CONFIG_HOTPLUG_CPU
	.cpu_can_disable = mtboot_cpu_can_disable,
	.cpu_disable	= mtboot_cpu_disable,
	.cpu_die	= mtboot_cpu_die,
	.cpu_kill	= mtboot_cpu_kill,
#endif
};
