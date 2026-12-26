// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The up of the BCM6764's 802.11be cores
 *
 * The second PSM of the AX cores is a Cortex-M7 here (CM7), with a program and
 * a shared memory (SHMX) of its own in the window of the bus; it is controlled
 * by the same registers, 0x1B4 to 0x1C4. A second one (CM4) has the program of
 * multi-link operation: as the stock driver without multi-link, this driver
 * leaves it and the MLC core in reset.
 *
 * [T] is a record of the stock driver's first up in the capture of 1220-2355,
 * with multi-link, [T2] of that of 1223-1803, without; [I] is an inference.
 * [pmap]: the stock driver run on a model of the registers with one reply
 * changed, and what it did then.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/sizes.h>

#include "b67.h"
#include "be.h"
#include "beacon.h"
#include "main.h"
#include "phy_common.h"
#include "rx.h"
#include "tables_phy_ax.h"
#include "xmit.h"

static unsigned int modparam_ax_rx_delay_us = 100;
module_param_named(ax_rx_delay_us, modparam_ax_rx_delay_us, uint, 0644);
MODULE_PARM_DESC(ax_rx_delay_us,
		 "802.11be: received data raise an interrupt after this many us, or 64 frames, from the next up on (default 100, as the stock driver)");

/* What is in the window of the bus; the CPUs' memories are 32 bits wide */
#define B67_BE_DSP_PROG			0x06000000	/* Of the PHY's DSP */
#define  B67_BE_DSP_PROG_LEN		SZ_256K
#define B67_BE_CM7_PROG			0x06040000
#define  B67_BE_CM7_PROG_LEN		SZ_512K
#define B67_BE_CM7_DATA			0x060C0000
#define  B67_BE_CM7_DATA_LEN		SZ_256K
#define B67_BE_CPU_CTL			0x06400000
#define  B67_BE_DSP_CTL			0x48
#define  B67_BE_CM7_CTL			0x4C
#define   B67_BE_CPU_RUN		0x00000001
#define   B67_BE_CPU_RESET		0x00000002	/* Of one that runs [I] */
#define   B67_BE_CPU_CLK		0x00000004	/* [I] */
#define B67_BE_SHMX			0x06500000
#define  B67_BE_SHMX_LEN		SZ_64K
#define B67_BE_CPUDBG			0x06A00000
#define  B67_BE_CPUDBG_EN		0x00
#define  B67_BE_CPUDBG_UNK_04		0x04
/* The registers 0x400 to 0x7FF of the D11 core, as the CM7 has them */
#define B67_BE_CM7_D11			0x07A00000
#define B67_BE_CM7_D11_REG(reg)		((reg) - 0x400)

/* Shared memory of the CM7 */
#define B67_SHMX_UNK_000		0x0000	/* The MAC clock in Hz, 32 bits */
#define B67_SHMX_CM7STAT		0x000C	/* As B67_SHM_SH_UCODESTAT */
#define B67_SHMX_COREREV		0x0010
#define B67_SHMX_HOSTF1			0x0016
#define B67_SHMX_HOSTF2			0x0018
#define B67_SHMX_HOSTF3			0x001A
#define B67_SHMX_DBG_LEVEL		0x001C	/* Of the debug output [I] */
#define B67_SHMX_HOSTF4			0x0020
#define B67_SHMX_ICC_UNK_8800		0x8800	/* Four words */
#define B67_SHMX_ICC_LINK		0x8810	/* ~0: no link of a multi-link */
#define B67_SHMX_ICC_UNK_8814		0x8814	/* Four words */
#define B67_SHMX_ICC_UNK_8820		0x8820
#define B67_SHMX_ICC_FLAGS		0x8824	/* 0x20 besides with multi-link */
#define B67_SHMX_ICC_UNK_8828		0x8828

/* D11 registers */
#define B67_MMIO_BE_FIFO_CTL2		0x05C	/* [I] */
#define B67_MMIO_CM4_MACCTL		0x1F8
#define B67_MMIO_BE_QMAP_INDEX		0x364	/* An entry's number */
#define B67_MMIO_BE_QMAP		0x368	/* Its word, B67_BE_QMAP_* */

/* The data FIFO's interrupt: after so many frames, or so many us [I] */
#define  B67_INTRCVLAZY_FRAMES		GENMASK(31, 24)
#define  B67_INTRCVLAZY_DELAY		GENMASK(23, 0)
#define B67_BE_RX_FRAMES		64
#define B67_BE_RX_DELAY_US_MAX		10000U		/* (policy) */
#define B67_BE_FIFO_IRQ_RX		0x00010000
/*
 * In the CM7's status: cleared with the timer's at an up [T wl1 #212532], and
 * never set in a capture. By a name in the stock driver AirIQ's [I]; no handler
 * here
 */
#define B67_BE_CM7_IRQ_AIRIQ		0x00010000

#define B67_M2M_IRQ_MASK0		0x008
#define B67_M2M_IRQ_STATUS0		0x020
#define B67_M2M_IRQ_STATUS1		0x030
#define B67_M2M_IRQ_MASK1		0x034
#define B67_M2M_IRQ_STATUS2		0x038
#define B67_M2M_IRQ_MASK2		0x03C

/* PMU */
#define B67_BE_PMU_UNK_7C0		0x07C0
#define B67_BE_PMU_MACREQ		0x0688	/* The MAC's resource request */
#define B67_BE_PMU_MACREQ_MASK		0x068C
#define B67_BE_XTAL_KHZ			40000
#define B67_BE_CHIPCTL3_UNK_20		0x00100000
/* The 5 GHz radio's front end: with it low, nothing goes in or out on the air */
#define B67_BE_GPIO_BAND_5G		BIT(5)

/* The bits of the I/O control that hold the warm reset engine's CPU [I] */
#define B67_BE_IOCTL_WARENG_RUN		0x00100000
#define B67_BE_IOCTL_WARENG_LOAD	0x00200000

/* PHY */
#define B67_BE_PHY_VERSION		0x002
#define B67_BE_PHY_TAB_WARENG		0xEC
#define B67_BE_PHY_TAB_SMC		0xED
#define B67_BE_PHY_UNK_432		0x432
#define B67_BE_PHY_UNK_140B		0x140B
#define B67_BE_PHY_UNK_1410		0x1410
#define B67_BE_WEPCTL_SMC		0x0040	/* Around the SMC's table */

struct b67_be_core {
	u8 rev;
	u8 phy_rev;
	u16 radio;
	/*
	 * The MAC's clock, by the chip: what stock writes into SHMX 0 at
	 * every up of all captures
	 */
	u32 mac_hz;
};

static const struct b67_be_core b67_be_cores[] = {
	{ 139, 138, 0x50eb, 388571400 },	/* Radio 20715 */
	{ 140, 136, 0x50e9, 340000000 },	/* Radio 20713 */
};

static const struct b67_be_core *b67_be_core(const struct b67_wl *wl)
{
	return &b67_be_cores[wl->chip->core_rev == b67_be_cores[1].rev];
}

static void b67_be_shmx_write32(struct b67_wl *wl, u16 offset, u32 value)
{
	writel(value, wl->shmx + offset);
}

int b67_be_attach(struct b67_wl *wl)
{
	wl->shmx = bcmn_window_map(wl->core->bus, B67_BE_SHMX,
				   B67_BE_SHMX_LEN);
	return wl->shmx ? 0 : -ENOMEM;
}

void b67_be_detach(struct b67_wl *wl)
{
	if (wl->shmx)
		iounmap(wl->shmx);
}

/*
 * The programs and data fit their memories, and the CM7's initvals are pairs
 * of an address and a word, as b67_be_initvalsx() takes them
 */
int b67_be_fw_check(struct b67_wl *wl)
{
	const size_t hdr_len = sizeof(struct b67_fw_header);
	const struct firmware *ivs = wl->fw[B67_FW_INITVALSX];
	const struct b67_fw_header *hdr = (const void *)ivs->data;

	if (wl->fw[B67_FW_CM7_PROG]->size - hdr_len <= B67_BE_CM7_PROG_LEN &&
	    wl->fw[B67_FW_CM7_DATA]->size - hdr_len <= B67_BE_CM7_DATA_LEN &&
	    wl->fw[B67_FW_PHYDSP]->size - hdr_len <= B67_BE_DSP_PROG_LEN &&
	    ivs->size - hdr_len ==
			be32_to_cpu(hdr->size) * sizeof(struct b67_iv))
		return 0;
	dev_err(&wl->core->dev, "firmware of a size not expected\n");
	return -EINVAL;
}

/*
 * As stock's attach [T #10189-10225, #19934-19939]. Its PLL is left as the boot
 * loader has it, and so are the pulls of the chip's own GPIOs, 0 at the reset.
 */
void b67_be_pmu_init(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	bcmn_cc_write32(cc, BCMN_CC_GPIOPULLUP, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOPULLDOWN, 0);
	bcmn_pmu_set32(cc, BCMN_CC_PMU_CTL, BCMN_CC_PMU_CTL_NOILPONW);
	bcmn_pmu_set32(cc, B67_PMU_INTCTRL0, B67_PMU_INTCTRL0_REQ);
	bcmn_pmu_set32(cc, B67_PMU_INTMASK0, B67_PMU_INTMASK0_TIMER0);
	bcmn_pmu_set32(cc, B67_BE_PMU_UNK_7C0, 1);
	bcmn_pmu_write32(cc, B67_PMU_SLOWCLK_PERIOD,
			 B67_PMU_SLOWCLK_ONEMHZ |
			 B67_PMU_SLOWCLK_ALP(B67_BE_XTAL_KHZ));
	bcmn_chipco_chipctl_maskset(cc, 3, ~0, B67_BE_CHIPCTL3_UNK_20);
}

/*
 * The GPIOs 0 to 2 low, and driven [T wl1 #209986-209997]. At 5 GHz also GPIO
 * 5, high from the first set-up of a chanspec on [T2 wl0 #141610-141618]. The
 * radio of 2.4 GHz has it neither driven nor high in all of T2.
 */
void b67_be_gpio_up(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;
	u32 band = b67_band_2g(wl) ? 0 : B67_BE_GPIO_BAND_5G;

	bcmn_cc_write32(cc, BCMN_CC_GPIOCTL, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOTOUTM, GENMASK(2, 0));
	bcmn_cc_maskset32(cc, BCMN_CC_GPIOOUT, ~(GENMASK(2, 0) | band), band);
	bcmn_cc_maskset32(cc, BCMN_CC_GPIOOUTEN, ~0, GENMASK(2, 0) | band);
}

/* The front end of the 5 GHz radio, its LNA with it, off or on again */
void b67_be_front_end(struct b67_wl *wl, bool on)
{
	if (b67_band_2g(wl))
		return;
	bcmn_cc_maskset32(&wl->core->bus->drv_cc, BCMN_CC_GPIOOUT,
			  ~B67_BE_GPIO_BAND_5G, on ? B67_BE_GPIO_BAND_5G : 0);
	usleep_range(100, 200);
}

/*
 * The two M2M DMA cores: out of reset, no interrupt on and none latched, those
 * of a driver before this one either [T wl1 #210002-210053]
 */
static int b67_be_m2m_reset(struct b67_wl *wl)
{
	struct bcmn_device *m2m;
	unsigned int i;
	int err;

	for (i = 0; i < 2; i++) {
		m2m = bcmn_find_core_unit(wl->core->bus, BCMN_CORE_M2MDMA, i);
		if (!m2m) {
			dev_err(&wl->core->dev, "no M2M DMA core %u\n", i);
			return -ENODEV;
		}
		err = bcmn_core_reset(m2m, 0, 0);
		if (err)
			return err;
		bcmn_write32(m2m, B67_M2M_IRQ_MASK0, 0);
		bcmn_write32(m2m, B67_M2M_IRQ_MASK1, 0);
		bcmn_write32(m2m, B67_M2M_IRQ_MASK2, 0);
		bcmn_write32(m2m, B67_M2M_IRQ_STATUS0, ~0);
		bcmn_write32(m2m, B67_M2M_IRQ_STATUS1, ~0);
		bcmn_write32(m2m, B67_M2M_IRQ_STATUS2, ~0);
	}
	return 0;
}

/*
 * At the end of a down, with the status engines stopped: both M2M DMA cores in
 * reset, so that nothing writes memory that is freed
 */
void b67_be_m2m_off(struct b67_wl *wl)
{
	struct bcmn_device *m2m;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		m2m = bcmn_find_core_unit(wl->core->bus, BCMN_CORE_M2MDMA, i);
		if (m2m)
			bcmn_core_disable(m2m, 0);
	}
}

/*
 * The PHY's reset [T2 wl1 #183164-183175]. Stock's pauses are 2, 1 and 101 us
 * [pmap]. The clock on meanwhile is that of 20 MHz at 2.4 GHz and that of 80
 * at 5, whatever the channel's width (capture of 1223-1829, wl0 #574348). Only
 * stock's first up after the load has 20 at 5 GHz, too.
 */
static void b67_be_phy_reset(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	u32 bw = B67_BCMA_IOCTL_PHY_BW_20MHZ;

	if (!b67_band_2g(wl))
		bw = B67_BCMA_IOCTL_PHY_BW_80MHZ;
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_BE_PHY_BW,
			  bw | B67_BCMA_IOCTL_PHY_RESET | BCMN_IOCTL_FGC);
	udelay(2);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_BE_PHY_BW, bw);
	b67_ioctl_maskset(core, ~(B67_BCMA_IOCTL_PHY_RESET |
				  B67_BCMA_IOCTL_PHY_CLKEN |
				  BCMN_IOCTL_FGC), 0);
	udelay(2);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);
	fsleep(100);
}

/*
 * Out of reset to the PHY's registers [T wl1 #211080-211190]. Stock does the
 * core's reset a second time after a read of the TSF; the state is the same.
 */
int b67_be_core_up(struct b67_wl *wl)
{
	/* What the CM7 shares with the other links: none */
	static const u16 icc[] = {
		B67_SHMX_ICC_UNK_8820,
		B67_SHMX_ICC_UNK_8800, B67_SHMX_ICC_UNK_8800 + 4,
		B67_SHMX_ICC_UNK_8800 + 8, B67_SHMX_ICC_UNK_8800 + 12,
		B67_SHMX_ICC_UNK_8828,
	};
	struct bcmn_device *core = wl->core;
	unsigned int i;
	u32 tmp;
	int err;

	err = b67_be_m2m_reset(wl);
	if (err)
		return err;
	err = bcmn_core_reset(core, B67_BCMA_IOCTL_PHY_CLKEN |
				    B67_BCMA_IOCTL_PLLREFSEL |
				    (b67_band_2g(wl) ? B67_BCMA_IOCTL_GMODE :
						       0), 0);
	if (err)
		return err;
	tmp = bcmn_aread32(core, BCMN_IOCTL);
	if ((tmp & (BCMN_IOCTL_CLK | BCMN_IOCTL_FGC)) != BCMN_IOCTL_CLK ||
	    bcmn_aread32(core, BCMN_RESET_CTL)) {
		dev_err(&core->dev, "not clocked after the reset\n");
		return -EIO;
	}
	b67_ioctl_maskset(core, ~0, B67_IOCTL_DAC_LOW);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_CLKEN, 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);

	b67_write32(wl, B67_MMIO_MACCTL,
		    B67_MACCTL_AWAKE | B67_MACCTL_IHR_ENABLED);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL, B67_MACCTL_IHR_ENABLED);
	b67_write32(wl, B67_MMIO_CM4_MACCTL, B67_MACCTL_IHR_ENABLED);

	for (i = 0; i < ARRAY_SIZE(icc); i++)
		b67_be_shmx_write32(wl, icc[i], 0);
	b67_be_shmx_write32(wl, B67_SHMX_ICC_FLAGS, 1);

	bcmn_core_set_clockmode(core, BCMN_CLKMODE_FAST);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if (!(tmp & BCMN_CLKCTLST_HAVEHT)) {
		dev_err(&core->dev, "no HT clock: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}

	b67_be_phy_reset(wl);
	b67_write16(wl, B67_MMIO_PHY0, 0);

	bcmn_core_pll_ctl(core, B67_CLKCTLST_PLL_REQ,
			  BCMN_CLKCTLST_EXTRESST, true);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if ((tmp & BCMN_CLKCTLST_EXTRESST) != BCMN_CLKCTLST_EXTRESST) {
		dev_err(&core->dev, "no PLL: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}

	b67_tsf_write_locked(wl, 0);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON,
		    b67_read32(wl, B67_MMIO_GEN_IRQ_REASON));
	for (i = 0; i < B67_FIFOS; i++)
		b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK + i * 8, 0);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON,
		    B67_IRQ_TIMER0 | B67_BE_CM7_IRQ_AIRIQ);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_MASK, B67_IRQ_TIMER0);
	bcmn_core_pll_ctl(core, B67_CLKCTLST_PLL_REQ, 0, false);

	dev_info(&core->dev, "clocked: ioctl 0x%08x, clk_ctl_st 0x%08x, maccontrol 0x%08x\n",
		 bcmn_aread32(core, BCMN_IOCTL),
		 bcmn_read32(core, BCMN_CLKCTLST),
		 b67_read32(wl, B67_MMIO_MACCTL));
	return 0;
}

int b67_be_identify(struct b67_wl *wl)
{
	const struct b67_be_core *be = b67_be_core(wl);
	u16 ver, minor, cap, rev, id;

	ver = b67_read16(wl, B67_MMIO_PHY_VER);
	minor = b67_phy_read(wl, B67_BE_PHY_VERSION);
	cap = b67_phy_read(wl, B67_PHY_AX_CORECAP);
	rev = b67_radio_read(wl, B67_RADIO_AX_REV);
	id = b67_radio_read(wl, B67_RADIO_AX_ID);
	dev_info(&wl->core->dev, "PHY version 0x%04x (0x%04x): type 0x%x, rev %u, %u RF cores (0x%04x); radio 0x%04x (%u) rev %u\n",
		 ver, minor, FIELD_GET(B67_PHYVER_TYPE, ver),
		 ver & B67_PHYVER_VERSION, cap & B67_PHY_AX_CORECAP_CORES, cap,
		 id, id, rev);
	if (FIELD_GET(B67_PHYVER_TYPE, ver) != B67_PHYTYPE_AX ||
	    (ver & B67_PHYVER_VERSION) != be->phy_rev ||
	    (cap & B67_PHY_AX_CORECAP_CORES) != 2 || id != be->radio) {
		dev_err(&wl->core->dev, "not the PHY and radio expected\n");
		return -ENODEV;
	}
	wl->ax.phy_rev = be->phy_rev;
	wl->ax.radio_id = id;
	wl->ax.radio_rev = rev;
	return 0;
}

/* A program or data of 32-bit words to the window's @offset */
static int b67_be_upload(struct b67_wl *wl, u32 offset, enum b67_fw_file file)
{
	const size_t hdr_len = sizeof(struct b67_fw_header);
	const struct firmware *fw = wl->fw[file];
	const __be32 *data = (const void *)(fw->data + hdr_len);
	size_t i, len = fw->size - hdr_len;
	void __iomem *io;

	io = bcmn_window_map(wl->core->bus, offset, len);
	if (!io)
		return -ENOMEM;
	for (i = 0; i < len / sizeof(*data); i++)
		writel(be32_to_cpu(data[i]), io + i * sizeof(*data));
	iounmap(io);
	return 0;
}

/*
 * A program to a table of the PHY, of 32-bit cells. Not with
 * b67_phy_ax_tbl_lock(): the bit that opens the gate is on from the reset here,
 * and stock leaves it [T wl1 #237124-237130].
 */
static int b67_be_upload_table(struct b67_wl *wl, u16 table,
			       enum b67_fw_file file)
{
	const size_t hdr_len = sizeof(struct b67_fw_header);
	const struct firmware *fw = wl->fw[file];
	const __be32 *data = (const void *)(fw->data + hdr_len);
	size_t i, cells = (fw->size - hdr_len) / sizeof(*data);
	u32 *words;

	words = kmalloc_array(cells, sizeof(*words), GFP_KERNEL);
	if (!words)
		return -ENOMEM;
	for (i = 0; i < cells; i++)
		words[i] = be32_to_cpu(data[i]);
	b67_axtab_write_bulk_locked(wl, table, 0, 32, cells, words);
	kfree(words);
	return 0;
}

/* The two programs in the PHY's tables [T wl1 #237100-244700] */
static int b67_be_load_phy(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	u16 wepctl;
	int err;

	b67_phy_write(wl, B67_BE_PHY_UNK_140B, 0);
	wepctl = b67_read16(wl, B67_MMIO_WEPCTL);
	b67_write16(wl, B67_MMIO_WEPCTL,
		    wepctl | B67_WEPCTL_PHY_ACCESS | B67_BE_WEPCTL_SMC);
	b67_write16(wl, B67_MMIO_WEPCTL, wepctl & ~B67_WEPCTL_PHY_ACCESS);
	err = b67_be_upload_table(wl, B67_BE_PHY_TAB_SMC, B67_FW_SMC);
	if (err)
		return err;
	b67_maskset16(wl, B67_MMIO_WEPCTL, (u16)~B67_BE_WEPCTL_SMC, 0);
	b67_phy_set(wl, B67_BE_PHY_UNK_140B, 0x0002);
	b67_phy_clear(wl, B67_BE_PHY_UNK_140B, 0x0001);
	b67_phy_set(wl, B67_BE_PHY_UNK_140B, 0x0001);
	b67_phy_set(wl, B67_BE_PHY_UNK_1410, 0x0002);

	b67_phy_write(wl, B67_BE_PHY_UNK_432, 0);
	b67_ioctl_maskset(core, ~B67_BE_IOCTL_WARENG_RUN, 0);
	udelay(10);
	b67_ioctl_maskset(core, ~0, B67_BE_IOCTL_WARENG_LOAD);
	err = b67_be_upload_table(wl, B67_BE_PHY_TAB_WARENG, B67_FW_WARENG);
	if (err)
		return err;
	b67_ioctl_maskset(core, ~0, B67_BE_IOCTL_WARENG_RUN);
	return 0;
}

/*
 * The MAC's clock for the timers of both programs: in Hz, and 2^26 / MHz as the
 * TSF's fraction: 0x30303 at 340 MHz [T2 wl1 #249065-249070] and 0x2a2a2 at
 * 388.5714 MHz [T2 wl0 #77750-77755]. A third clock with another quotient would
 * disprove it. With the CM7's program loaded, which starts by its own copy.
 */
static int b67_be_mac_clock(struct b67_wl *wl)
{
	u32 hz = b67_be_core(wl)->mac_hz;
	u32 frac = div_u64((u64)USEC_PER_SEC << 26, hz);
	void __iomem *io;

	io = bcmn_window_map(wl->core->bus, B67_BE_CM7_D11, SZ_4K);
	if (!io)
		return -ENOMEM;
	b67_shmx_write16(wl, B67_SHMX_UNK_000, hz & 0xffff);
	b67_shmx_write16(wl, B67_SHMX_UNK_000 + 2, hz >> 16);
	b67_write16(wl, B67_MMIO_UNK_72E, frac & 0xffff);
	b67_write16(wl, B67_MMIO_UNK_730, frac >> 16);
	writew(frac & 0xffff, io + B67_BE_CM7_D11_REG(B67_MMIO_UNK_72E));
	writew(frac >> 16, io + B67_BE_CM7_D11_REG(B67_MMIO_UNK_730));
	iounmap(io);
	return 0;
}

/*
 * The programs of the CM7 and of the PHY's DSP. A CM7 that runs, of the up
 * before this one or of another driver, is put into reset first: stock writes 6
 * if bit 0 of its control reads 1, else 4 [pmap: 9 values]. In the captures it
 * read 0 [T wl1 #1040383]. The CM7 is started with the PSM (b67_psm_start()).
 */
static int b67_be_load_cpus(struct b67_wl *wl)
{
	void __iomem *ctl, *dbg;
	int err = -ENOMEM;

	ctl = bcmn_window_map(wl->core->bus, B67_BE_CPU_CTL, SZ_4K);
	dbg = bcmn_window_map(wl->core->bus, B67_BE_CPUDBG, SZ_4K);
	if (!ctl || !dbg)
		goto out;

	/* Stock's debug output of the CPUs, without its transfer to the host */
	writel(0, dbg + B67_BE_CPUDBG_UNK_04);
	writel(3, dbg + B67_BE_CPUDBG_EN);

	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, ~0);
	writel(readl(ctl + B67_BE_CM7_CTL) & B67_BE_CPU_RUN ?
			B67_BE_CPU_CLK | B67_BE_CPU_RESET : B67_BE_CPU_CLK,
	       ctl + B67_BE_CM7_CTL);
	readl(ctl + B67_BE_CM7_CTL);
	err = b67_be_upload(wl, B67_BE_CM7_PROG, B67_FW_CM7_PROG);
	if (!err)
		err = b67_be_upload(wl, B67_BE_CM7_DATA, B67_FW_CM7_DATA);
	if (err)
		goto out;

	writel(B67_BE_CPU_CLK, ctl + B67_BE_DSP_CTL);
	err = b67_be_upload(wl, B67_BE_DSP_PROG, B67_FW_PHYDSP);
	if (err)
		goto out;
	writel(B67_BE_CPU_CLK | B67_BE_CPU_RUN, ctl + B67_BE_DSP_CTL);

	/* Nothing takes the debug output: at its least */
	b67_shmx_write16(wl, B67_SHMX_DBG_LEVEL, 0);
	err = b67_be_mac_clock(wl);
	if (err)
		goto out;
	writel(B67_BE_CPU_CLK | B67_BE_CPU_RUN, ctl + B67_BE_CM7_CTL);
	readl(ctl + B67_BE_CM7_CTL);
out:
	if (dbg)
		iounmap(dbg);
	if (ctl)
		iounmap(ctl);
	return err;
}

/*
 * The CM7's initvals: of the object selector 9, by which the AX cores reach
 * the memory of their second PSM, to the CM7's; those of the selector 10 stock
 * leaves out [T2 wl1 #257162-257380, each word of them]. The address goes on
 * by itself.
 */
static void b67_be_initvalsx(struct b67_wl *wl)
{
	const struct firmware *fw = wl->fw[B67_FW_INITVALSX];
	const struct b67_fw_header *hdr = (const void *)fw->data;
	const struct b67_iv *iv = (const void *)(fw->data + sizeof(*hdr));
	u32 count = be32_to_cpu(hdr->size), control = 0, value;
	u16 offset;

	for (; count; count--, iv++) {
		offset = be16_to_cpu(iv->offset_size) & B67_IV_OFFSET_MASK;
		value = get_unaligned_be32(&iv->data.d32);
		if (offset == B67_MMIO_SHM_CONTROL)
			control = value;
		else if (((control >> 16) & 0xff) == B67_SHM_SHARED_X)
			b67_be_shmx_write32(wl, 4 * (control++ & 0xffff),
					    value);
	}
}

/*
 * The station and the TID whose frames a TX queue has, for the CM7's scheduler;
 * 0 for none [I]
 */
void b67_be_queue_map(struct b67_wl *wl, unsigned int queue, u32 entry)
{
	b67_write32(wl, B67_MMIO_BE_QMAP_INDEX, queue);
	b67_write32(wl, B67_MMIO_BE_QMAP, entry);
}

/* Stock's coreinit between the initvals [T2 wl1 #257383-266132] */
static int b67_be_coreinit(struct b67_wl *wl)
{
	const struct b67_regs *regs = wl->chip->regs;
	u16 rev = wl->chip->core_rev;
	struct bcmn_device *phy;
	unsigned int i;
	u16 ihr;
	int err;

	b67_write32(wl, B67_MMIO_MACCTL, b67_read32(wl, B67_MMIO_MACCTL));
	err = b67_queue_tables(wl);
	if (err)
		return err;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXBFRAMES, 8);
	b67_write32(wl, B67_MMIO_INTRCVLAZY,
		    FIELD_PREP(B67_INTRCVLAZY_FRAMES, B67_BE_RX_FRAMES) |
		    FIELD_PREP(B67_INTRCVLAZY_DELAY,
			       clamp(READ_ONCE(modparam_ax_rx_delay_us), 1U,
				     B67_BE_RX_DELAY_US_MAX)));
	b67_write32(wl, B67_MMIO_INTRCVLAZY + 8, B67_INTRCVLAZY_FC1);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP,
		      B67_MACCTL_INFRA | B67_MACCTL_DISCPMQ);
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, B67_TSF_CFP_REP);
	b67_write32(wl, B67_MMIO_TSF_CFP_START, B67_TSF_CFP_START);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_TIMER1);
	for (i = 0; i < B67_FIFOS; i++) {
		b67_write32(wl, B67_MMIO_FIFO_UNK_060 + i * 4, 0);
		b67_write32(wl, B67_MMIO_INDQSEL, i << 8);
		b67_write32(wl, B67_MMIO_INDQ_UNK_0BC, 0);
	}
	b67_maskset32(wl, B67_MMIO_BE_FIFO_CTL2, ~0, BIT(16));
	b67_maskset32(wl, B67_MMIO_BE_FIFO_CTL2, ~0, BIT(0));
	b67_maskset32(wl, B67_MMIO_BE_FIFO_CTL2, ~0, BIT(31));
	/* The RX FIFOs 0 and 2, for B67_IRQ_DMA; for good, as stock */
	b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK, B67_BE_FIFO_IRQ_RX);
	b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK + 2 * 8, B67_BE_FIFO_IRQ_RX);
	b67_ioctl_maskset(wl->core, ~0, B67_BCMA_IOCTL_MACPHYCLKEN);
	/* By stock from the PMU's timers, of the same value in all ups */
	b67_write16(wl, regs->pwrup_dly, 6);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_WLCOREREV, rev);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODESTAT,
			B67_SHM_SH_UCODESTAT_SUSP);
	b67_shmx_write16(wl, B67_SHMX_COREREV, rev);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0C0, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0C2, 0x8000);
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_SRLIMIT, 7);
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_LRLIMIT, 6);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SFFBLIM, 3);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_LFFBLIM, 2);
	b67_write16(wl, regs->ifsctl, b67_read16(wl, regs->ifsctl));
	b67_write16(wl, regs->unk_69c, 1);

	b67_tx_init(wl->tx);
	err = b67_rx_init(wl->rx);
	if (err)
		return err;
	b67_rx_keep_bad(wl->rx, wl->filter & B67_MACCTL_KEEP_BAD);
	/* [T2 wl1 #259836-259841]; with multi-link [T wl1 #301904-301909] */
	ihr = b67_shm_read16(wl, B67_SHM_HW, 0x0950);
	b67_shm_write16(wl, B67_SHM_HW, 0x0950, ihr | 0x000c);
	err = b67_be_mac_clock(wl);
	if (err)
		return err;
	b67_write_addr(wl, B67_SHM_SH_MACADDR, wl->addr);

	/* The PHY core, whose own wrapper stock takes out of reset here */
	phy = bcmn_find_core(wl->core->bus, BCMN_CORE_PHY_AC);
	if (!phy) {
		dev_err(&wl->core->dev, "no PHY core\n");
		return -ENODEV;
	}
	bcmn_awrite32(phy, BCMN_RESET_CTL, BCMN_RESET_CTL_RESET);
	bcmn_aread32(phy, BCMN_RESET_CTL);
	fsleep(100);
	bcmn_awrite32(phy, BCMN_RESET_CTL, 0);
	bcmn_aread32(phy, BCMN_RESET_CTL);

	b67_write32(wl, B67_MMIO_PSMX_IRQ_MASK, B67_IRQ_TIMER0);
	b67_be_queue_map(wl, 0x00, 0xb83f);
	b67_be_queue_map(wl, 0x03, 0x803f);
	b67_be_queue_map(wl, 0x80, 0xb83f);

	/*
	 * The host flags of the ups' ends, without the bits of what this driver
	 * leaves off: UL OFDMA (HOSTF5 0x0100), and in the CM7's TXBF, MU and
	 * UL [T2 wl1 #266134-266157, #330358-354102, wl0 #157757]
	 */
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1, 0x0100);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2, 0x1021);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF3, 0x0800);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF4, 0x0060);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5,
			b67_band_2g(wl) ? 0x0880 : 0x0888);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_186, 0);
	b67_shmx_write16(wl, B67_SHMX_HOSTF1, 0x0144);
	b67_shmx_write16(wl, B67_SHMX_HOSTF2, 0);
	b67_shmx_write16(wl, B67_SHMX_HOSTF3, 0x0201);
	b67_shmx_write16(wl, B67_SHMX_HOSTF4, 0);
	return 0;
}

/*
 * From the test of the shared memory to the bsinitvals [T2 wl1
 * #183932-266212], in stock's order: the PSM's microcode, the programs in the
 * PHY's tables, those of the CM7 and the DSP, then the start of the PSM.
 */
int b67_be_firmware(struct b67_wl *wl)
{
	unsigned int i;
	int err;

	err = b67_shm_test(wl);
	if (err)
		return err;
	b67_write32(wl, B67_MMIO_PSMX_MACCMD, 0x8000);
	b67_shmx_write16(wl, B67_SHMX_HOSTF3, 0x0200);
	b67_shmx_write16(wl, B67_SHMX_HOSTF3, 0x0201);
	for (i = 0; i < B67_BE_QMAP_ENTRIES; i++)
		b67_be_queue_map(wl, i, 0);

	err = b67_upload_ucode(wl, B67_SHM_UCODE, wl->fw[B67_FW_UCODE]);
	if (!err)
		err = b67_be_load_phy(wl);
	if (!err)
		err = b67_be_load_cpus(wl);
	if (!err)
		err = b67_psm_start(wl);
	if (err)
		return err;
	dev_info(&wl->core->dev, "microcode %u.%u and the CM7 running\n",
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH));

	b67_clear_tables(wl);
	b67_write_iv_file(wl, wl->fw[B67_FW_INITVALS]);
	b67_be_initvalsx(wl);
	err = b67_be_coreinit(wl);
	if (err)
		return err;
	b67_write_iv_file(wl, wl->fw[B67_FW_BSINITVALS]);
	/* The PHY's init is of this one: a switch writes both again */
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, wl->chanspec);
	b67_shmx_write16(wl, B67_SHMX_CHANSPEC, wl->chanspec);
	dev_info(&wl->core->dev, "initvals written: maccontrol 0x%08x, the CM7's 0x%08x, microcode %u.%u\n",
		 b67_read32(wl, B67_MMIO_MACCTL),
		 b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH));
	return 0;
}

/*
 * What stock writes between the PHY's init and the MAC's enable, and right
 * after it, of the MAC [T2 wl1 #330062-353505, #353927-354109]; the AX cores'
 * are in phy_ax.c. Not those of TXBF and the MU and UL schedulers of the CM7
 * (SHM 0x45c to 0x462, 0x376c; SHMX 0x18, 0x1a, 0x68 to 0x86, 0xf58, 0x12da to
 * 0x12e6, 0x5342, 0x9400 on), which are 0 without them.
 */
void b67_be_mac_words(struct b67_wl *wl)
{
	u8 cores = wl->ax.txchain;
	u16 nsts = hweight8(cores) > 1 ? cores << 8 | cores : cores;
	const struct {
		u16 offset;
		u16 value;
	} words[] = {
		{ B67_SHM_SH_ACKCTSPHYCTL, 0x2cbe },
		{ B67_SHM_SH_RTSTHRESH, 2347 },
		{ 0x0082, 0x1770 },
		/* The TX cores: as on AX (b67_phy_ax_shm_0398(), _0394()) */
		{ 0x03b8, cores }, { 0x03ba, cores }, { 0x03c0, cores },
		{ 0x03bc, nsts },
		{ 0x03be, cores == B67_PHY_AX_CORE_MASK ? nsts : 0 },
		{ 0x0464, 0x0000 }, { 0x0466, 0xc419 }, { 0x0468, 0xc219 },
		{ 0x046a, 0xd031 },
		{ 0x0026, 0xffff }, { 0x004e, 0xffff },
		{ 0x33dc, 0x004c }, { 0x33de, 0x01a2 },
		{ 0x0074, 0x0000 },
		{ B67_SHM_SH_WATCHDOG_8TU, 6 },
		{ 0x3b1e, 0xffff },
	};
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;
	unsigned int i;

	b67_shm_write16(wl, B67_SHM_SCRATCH, 0x0003, 0x000f);
	b67_shm_write16(wl, B67_SHM_SCRATCH, 0x0004, 0x03ff);
	b67_set_slot_time(wl, b67_band_2g(wl) ? 20 : 9);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PHYTYPE, 0x000b);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PHYVER,
			wl->ax.phy_rev);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SPUWKUP, 0x0400);
	bcmn_pmu_write32(cc, B67_BE_PMU_MACREQ, 0x1d000000);
	bcmn_pmu_write32(cc, B67_BE_PMU_MACREQ_MASK, 0x00003fef);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BCN_LI, 0);
	b67_rx_limit(wl->rx);
	b67_rx_status_init(wl->rx);
	b67_key_table_clear(wl);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0058, 0x0000ffff);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0063, 0x00000005);
	for (i = 0; i < ARRAY_SIZE(words); i++)
		b67_shm_write16(wl, B67_SHM_SHARED, words[i].offset,
				words[i].value);
}

/* Right before the MAC's enable, after the IFS control [T2 wl1 #353507-353515] */
void b67_be_enable_words(struct b67_wl *wl)
{
	unsigned int i;

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0028, 4);
	b67_be_shmx_write32(wl, B67_SHMX_ICC_LINK, ~0);
	for (i = 0; i < 4; i++)
		b67_be_shmx_write32(wl, B67_SHMX_ICC_UNK_8814 + 4 * i, 0);
}

void b67_be_cm7_resume(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_PSMX_MACCTL, ~0, B67_MACCTL_ENABLED);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
}

int b67_be_cm7_suspend(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_PSMX_MACCTL, ~B67_MACCTL_ENABLED, 0);
	return b67_wait_suspended(wl, B67_MMIO_PSMX_IRQ_REASON, "CM7");
}

/*
 * [T2 wl1 #353537-353542]; until its status is not "suspended": stock looks at
 * it for 10 ms, 10 us apart, while it reads 3, and goes on at once with 0, 1, 2
 * and 4 [pmap]
 */
int b67_be_cm7_enable(struct b67_wl *wl)
{
	u16 stat;
	int err;

	b67_be_cm7_resume(wl);
	err = read_poll_timeout(b67_shmx_read16, stat,
				stat != B67_SHM_SH_UCODESTAT_SUSP, 10, 10000,
				false, wl, B67_SHMX_CM7STAT);
	if (err)
		dev_err(&wl->core->dev, "CM7 still suspended: status %u, maccontrol 0x%08x, 0x%08x\n",
			stat, b67_read32(wl, B67_MMIO_PSMX_MACCTL),
			b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON));
	return err;
}
