// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * Debug reads and writes of the BF gap (the spec's mac/bf-gap.md)
 *
 * With ax_txbf=1 the first HE sounding wedges the MAC after a power loss,
 * and not after a stock session and a warm reboot. bf-gap.md lists what
 * stock writes that b67 never writes, and in its section 5 the reads that
 * compare the two states. ax_dbg_gapdump takes them, D1 to D6, each at its
 * point; ax_dbg_gapw writes stock's values of a group at the up. "The probe"
 * of the spec is the first up of the load (b67_probe() leaves the core in
 * reset), counted from the first try of b67_up().
 *
 * - D1, at the start of the first up, before b67_pmu_check() and
 *   b67_pmu_init(): ten PMU registers, then PLL control 2 and 3 through the
 *   0x660 selector, which is put back as it was found. 0x664 is never
 *   written (mac-bringup.md 4).
 * - D2, right before and right after the M2M core's reset of the first up
 *   (b67_rx_m2m_up()): the wrapper's ioctrl and resetctrl, then, only with
 *   the core out of reset and clocked, its registers. 0x020, 0x030 and
 *   0x038 clear on a write of 1: they are only read.
 * - D4 and D6 at the start of b67_firmware() of the first up: PHY and
 *   radio registers that nothing has written in this load, with the PHY
 *   powered (D11 0x3e6 = 0, b67_core_up()) and the MAC off, where
 *   b67_identify() reads the radio; D11 0x0d4-0x0e0.
 * - D3 and D5 at each up, after the PHY init and before the MAC enable:
 *   P 0x0710-0x0713 and 0x0910-0x0913, then radio 0x0d4 and 0x0d5 as D4
 *   reads them, the MAC off (stock's 0x0d5 is a read after its own up: D4's
 *   is from before b67's PHY init); and 496 PHY table cells through the
 *   0x19e gate, a burst for each run of cells. The first up's and the
 *   latest are kept.
 * - D6 again at the load's first TX stall: pure D11 reads, the MAC running.
 *   Not D3: the PHY is read only with the MAC suspended (phy/access.md 10).
 * - D7, in each AFE step (phy_ax.c's A11, at an up and at a switch that is
 *   not a scan's, and the two of each calibration, which count as a
 *   switch's): the results that it reads (calibration.md 5.5), each as read,
 *   with its run and, in run 3, its attempt. No read of its own. The load's
 *   first step is kept, and the latest after it.
 * - D4 again at each down (the latest kept), in b67_core_down() once both
 *   PSMs are stopped or seen suspended, right before the analog off (D11
 *   0x3e6 = 0x00f4): the last point of the load with the PHY powered and
 *   clocked, so what the next load's D4 finds, as this load left it. The
 *   line has it, as debugfs goes with the module.
 *
 * No access is key-related: no object routing 0xc, no SHM, no AMT or
 * template RAM. debugfs gapdump has a line of a key and a value for each
 * read, under a "point" line with its up.
 *
 * ax_dbg_gapw's bits, each logged once:
 * - 0: at each up on a 5 GHz 80 MHz chanspec (all five captures' band and
 *   width), the 473 cells of D5 that read the same in the five captures,
 *   with that value, then all 496 read back;
 * - 1: at each up on 149/80, G1: the fields of P 0x0910-0x0913 cleared in
 *   stock's order, to the 0x0000 that its three captures there end the up
 *   with. Elsewhere the captures do not give the value (the rule of v is not
 *   known, bf-gap.md 4) and nothing is written;
 * - 2: at the first up, after the bsinitvals (stock: once, in the bsinitvals
 *   of cold1's first up after insmod), G2: M2M 0x28c, 0x2a4 and 0x2ac = 0.
 *   b67_firmware() gets there only with the M2M core up (b67_coreinit()).
 * Other bits are warned of and ignored. Neither parameter changes anything
 * without the other: each caller tests wl->bfgap first.
 */

#include <linux/device.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "b67.h"
#include "bfgap.h"
#include "dma.h"
#include "m2m.h"
#include "rx.h"
#include "tables_phy_ax.h"

static bool modparam_ax_dbg_gapdump;
module_param_named(ax_dbg_gapdump, modparam_ax_dbg_gapdump, bool, 0444);
MODULE_PARM_DESC(ax_dbg_gapdump,
		 "Debug: the BF gap's reads D1-D7 at their points and D4 at the down, in debugfs gapdump (default off)");

static uint modparam_ax_dbg_gapw;
module_param_named(ax_dbg_gapw, modparam_ax_dbg_gapw, uint, 0444);
MODULE_PARM_DESC(ax_dbg_gapw,
		 "Debug: stock's values of BF gap groups at the up: bit 0 D5's 473 cells at 5 GHz 80 MHz, 1 P 0x0910-0x0913 at 149/80, 2 M2M 0x28c/0x2a4/0x2ac (default 0)");

#define B67_BFGAP_W_CELLS		BIT(0)
#define B67_BFGAP_W_G1			BIT(1)
#define B67_BFGAP_W_G2			BIT(2)
#define B67_BFGAP_W_BITS		3

/* The chanspec of G1's captured value, 149/80 */
#define B67_BFGAP_G1_CHANSPEC		0xe09b

#define B67_BFGAP_RUNS			50
#define B67_BFGAP_CELLS			496
#define B67_BFGAP_SAME			473
#define B67_BFGAP_VARIES		(B67_BFGAP_CELLS - B67_BFGAP_SAME)
#define B67_BFGAP_RUN_MAX		48	/* The longest run */

/* A run of cells: one burst of a table */
struct b67_bfgap_run {
	u16 table;
	u16 offset;
	u8 width;
	u8 len;
};

/*
 * Generated from the spec's mac/bf-gap-tblrd.tsv: 50 runs, 496 cells, 473 of
 * them the same in all five captures
 */
static const struct b67_bfgap_run b67_bfgap_runs[B67_BFGAP_RUNS] = {
	{ 0x15, 0x000, 16, 7 },
	{ 0x15, 0x016, 16, 1 },
	{ 0x15, 0x018, 16, 7 },
	{ 0x15, 0x02e, 16, 1 },
	{ 0x32, 0x080, 16, 2 },
	{ 0x32, 0x083, 16, 1 },
	{ 0x32, 0x087, 16, 2 },
	{ 0x32, 0x08a, 16, 1 },
	{ 0x44, 0x002, 16, 6 },
	{ 0x44, 0x00e, 16, 2 },
	{ 0x44, 0x014, 16, 12 },
	{ 0x44, 0x030, 16, 48 },
	{ 0x44, 0x066, 16, 10 },
	{ 0x44, 0x073, 16, 5 },
	{ 0x45, 0x002, 16, 6 },
	{ 0x45, 0x00f, 16, 1 },
	{ 0x45, 0x014, 16, 12 },
	{ 0x45, 0x030, 16, 48 },
	{ 0x45, 0x066, 16, 10 },
	{ 0x45, 0x073, 16, 5 },
	{ 0x46, 0x00b, 32, 11 },
	{ 0x5e, 0x002, 16, 6 },
	{ 0x5e, 0x00e, 16, 2 },
	{ 0x5e, 0x014, 16, 12 },
	{ 0x5e, 0x030, 16, 24 },
	{ 0x5e, 0x04e, 16, 2 },
	{ 0x5e, 0x054, 16, 12 },
	{ 0x64, 0x002, 16, 6 },
	{ 0x64, 0x00e, 16, 2 },
	{ 0x64, 0x014, 16, 12 },
	{ 0x64, 0x030, 16, 48 },
	{ 0x64, 0x066, 16, 10 },
	{ 0x64, 0x073, 16, 5 },
	{ 0x65, 0x002, 16, 6 },
	{ 0x65, 0x00f, 16, 1 },
	{ 0x65, 0x014, 16, 12 },
	{ 0x65, 0x030, 16, 48 },
	{ 0x65, 0x066, 16, 10 },
	{ 0x65, 0x073, 16, 5 },
	{ 0x66, 0x00b, 32, 11 },
	{ 0x7e, 0x002, 16, 6 },
	{ 0x7e, 0x00e, 16, 2 },
	{ 0x7e, 0x014, 16, 12 },
	{ 0x7e, 0x030, 16, 24 },
	{ 0x7e, 0x04e, 16, 2 },
	{ 0x7e, 0x054, 16, 12 },
	{ 0x7f, 0x000, 32, 1 },
	{ 0x7f, 0x007, 32, 2 },
	{ 0x9f, 0x000, 32, 1 },
	{ 0x9f, 0x007, 32, 2 },
};

/*
 * Stock's value of each cell, in the runs' order; 0 where the captures
 * differ (b67_bfgap_varies_cells)
 */
static const u32 b67_bfgap_stock[B67_BFGAP_CELLS] = {
	0x004a, 0x004b, 0x004c, 0x004d, 0x0035, 0x0005, 0x0000, 0x0003,
	0x004a, 0x004b, 0x004c, 0x004d, 0x0035, 0x0005, 0x0000, 0x0003,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x000c, 0x000c,
	0x000c, 0x000c, 0x000c, 0x000c, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0015, 0x0015, 0x0015, 0x0018, 0x001b, 0x001e,
	0x0021, 0x0024, 0x0027, 0x002a, 0x0020, 0x0020, 0x0020, 0x0020,
	0x0020, 0x0020, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0004, 0x0005, 0x0006, 0x0000, 0x0003, 0x0003, 0x0003, 0x0003,
	0x0004, 0x0005, 0x0006, 0x0000, 0x0002, 0x0002, 0x0002, 0x0003,
	0x0004, 0x0005, 0x0006, 0x000f, 0x000f, 0x000f, 0x000f, 0x000f,
	0x000f, 0x000f, 0x000f, 0x000f, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0006, 0x0007, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0003, 0x0004,
	0x0005, 0x0006, 0x0007,
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x001a29f0, 0x00000000,
	0x00143cba, 0x00000000, 0x00000000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x007f, 0x007f, 0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x007f, 0x007f, 0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x007f, 0x007f, 0x007f, 0x007f, 0x007f,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x007f, 0x007f,
	0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x007f, 0x007f,
	0x007f, 0x0000, 0x000c, 0x000c, 0x000c, 0x000c, 0x000c, 0x000c,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0015, 0x0015,
	0x0015, 0x0018, 0x001b, 0x001e, 0x0021, 0x0024, 0x0027, 0x002a,
	0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0020, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0004, 0x0005, 0x0006, 0x0000,
	0x0003, 0x0003, 0x0003, 0x0003, 0x0004, 0x0005, 0x0006, 0x0000,
	0x0002, 0x0002, 0x0002, 0x0003, 0x0004, 0x0005, 0x0006, 0x000f,
	0x000f, 0x000f, 0x000f, 0x000f, 0x000f, 0x000f, 0x000f, 0x000f,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0006, 0x0007, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0003, 0x0004, 0x0005, 0x0006, 0x0007,
	0x00000000, 0x00000000, 0x00932e03, 0x00000000,
	0x00000000, 0x002858ce, 0x00fbba02, 0x00000000,
	0x00000000, 0x00000000, 0x00000000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x007f, 0x007f, 0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x007f, 0x007f, 0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x007f, 0x007f, 0x007f, 0x007f, 0x007f,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x007f, 0x007f,
	0x007f, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x007f, 0x007f,
	0x007f, 0x0000,
	0x0a984321, 0x0aaaaaaa, 0x0aaaaaaa, 0x0a984321,
	0x0aaaaaaa, 0x0aaaaaaa,
};

/* The cells whose value differs between the captures, by index */
static const u16 b67_bfgap_varies_cells[B67_BFGAP_VARIES] = {
	16, 17, 18, 19, 20, 21, 187, 188,
	189, 190, 191, 192, 194, 196, 197, 421,
	422, 424, 425, 428, 429, 430, 431,
};

/*
 * D1's PMU registers: pmucontrol, res_state, min_res_mask, max_res_mask,
 * mac_res_req_timer, mac_res_req_mask, pmucontrol_ext, slowclkperiod,
 * pmuintmask0 and pmuintctrl0 (mac-bringup.md 4)
 */
static const u16 b67_bfgap_pmu_regs[] = {
	BCMN_CC_PMU_CTL, BCMN_CC_PMU_RES_STAT, BCMN_CC_PMU_MINRES_MSK,
	BCMN_CC_PMU_MAXRES_MSK, 0x0688, 0x068c, 0x06d8, 0x06dc, 0x0700, 0x0780,
};

/* D2's M2M core registers before those of channels 0-3 */
static const u16 b67_bfgap_m2m_regs[] = {
	B67_M2M_CAPS, B67_M2M_INTMASK, B67_M2M_INTSTATUS, 0x030, 0x034, 0x038,
	0x03c, B67_M2M_CH2_INTMASK, 0x100, 0x104,
};

/* Of each channel, at 0x200 + 0x40 * channel: TX 0x00-0x14, RX 0x20-0x34 */
#define B67_BFGAP_M2M_CH_REGS		12
#define B67_BFGAP_M2M_REGS		(ARRAY_SIZE(b67_bfgap_m2m_regs) + \
					 4 * B67_BFGAP_M2M_CH_REGS)

static const u16 b67_bfgap_d3[] = {
	0x0710, 0x0711, 0x0712, 0x0713, 0x0910, 0x0911, 0x0912, 0x0913,
};

static const u16 b67_bfgap_d4_phy[] = {
	0x0173, 0x0721, 0x0722, 0x0723, 0x0724, 0x0725, 0x0726, 0x0727,
	0x073e, 0x0747, 0x0759, 0x075a, 0x1762,
};

static const u16 b67_bfgap_d4_radio[] = { 0x088a, 0x0d4, 0x0d5 };

/* At D3's point: the radio's two of D4 after the PHY init */
static const u16 b67_bfgap_d3_radio[] = { 0x0d4, 0x0d5 };

static const u16 b67_bfgap_d6[] = { 0x0d4, 0x0d8, 0x0dc, 0x0e0 };

/*
 * G1 in stock's order (bf-gap.md 4): the high field of 0x0910 and 0x0912,
 * their low field, then the low and the high field of 0x0911 and 0x0913
 */
static const struct {
	u16 reg;
	u16 field;
} b67_bfgap_g1[] = {
	{ 0x0910, 0x0700 }, { 0x0912, 0x0700 },
	{ 0x0910, 0x0007 }, { 0x0912, 0x0007 },
	{ 0x0911, 0x0007 }, { 0x0913, 0x0007 },
	{ 0x0911, 0x0700 }, { 0x0913, 0x0700 },
};

/* G2: channel 2's TX ring high half, RX index and RX ring high half */
static const u16 b67_bfgap_g2[] = {
	B67_M2M_CH2 + B67_DMA64_TXRINGHI,
	B67_M2M_CH2 + B67_DMA64_RXINDEX,
	B67_M2M_CH2 + B67_DMA64_RXRINGHI,
};

/* D2 of one point */
struct b67_bfgap_m2m {
	unsigned int up;		/* 0: not taken */
	u32 ioctl;
	u32 resetctrl;
	bool core;			/* Out of reset and clocked: read */
	u32 regs[B67_BFGAP_M2M_REGS];
};

/* D4 at the probe, or at a down */
struct b67_bfgap_d4 {
	unsigned int up;		/* 0: not taken */
	u16 phy[ARRAY_SIZE(b67_bfgap_d4_phy)];
	u16 radio[ARRAY_SIZE(b67_bfgap_d4_radio)];
};

/*
 * D7 of one calibration, in the order read: run 1 P 0x0759, 0x075a, 0x0959,
 * 0x095a; run 2 0x1760-0x1762, 0x1960-0x1962; of each attempt of run 3, 7 at
 * most, 0x0759 and 0x0959, each with the register after it if it is 0xffff
 */
#define B67_BFGAP_AFE_READS		32U
#define B67_BFGAP_AFE_LINE		240	/* Its line, b67_bfgap_afe_line() */

struct b67_bfgap_afe {
	unsigned int up;		/* 0: not taken */
	unsigned int cal;		/* Of the load, from 1 */
	u16 chanspec;
	bool sw;			/* At a channel switch, not an up */
	unsigned int reads;		/* Also those past the room */
	struct {
		u8 run;
		u8 attempt;		/* Of run 3, from 1; 0 in runs 1 and 2 */
		u16 reg;
		u16 val;
	} r[B67_BFGAP_AFE_READS];
};

/* D3 and D5 of one up */
struct b67_bfgap_snap {
	unsigned int up;		/* 0: not taken */
	u16 chanspec;
	u16 d3[ARRAY_SIZE(b67_bfgap_d3)];
	u16 d3_radio[ARRAY_SIZE(b67_bfgap_d3_radio)];
	u32 d5[B67_BFGAP_CELLS];
	unsigned int unlike;		/* Same cells unlike stock's */
};

/* An ax_dbg_gapw bit: its last up, and whether it wrote there */
struct b67_bfgap_w {
	unsigned int up;		/* 0: not yet */
	u16 chanspec;
	bool done;
	bool logged;
	unsigned int applied;
	unsigned int skipped;
};

struct b67_bfgap {
	bool dump;			/* ax_dbg_gapdump */
	u32 gapw;			/* ax_dbg_gapw's known bits */
	unsigned int ups;		/* Of this load, each try counted */

	unsigned int d1_up;		/* 0: not taken */
	u32 pmu[ARRAY_SIZE(b67_bfgap_pmu_regs)];
	u32 pll_addr;			/* 0x660 as found, and put back */
	u32 pll[2];			/* PLL control 2 and 3 */

	struct b67_bfgap_m2m d2[2];	/* Before and after the reset */

	struct b67_bfgap_d4 d4[2];	/* At the probe and the latest down */

	unsigned int d6_up[2];		/* At the probe and the stall */
	u32 d6[2][ARRAY_SIZE(b67_bfgap_d6)];

	struct b67_bfgap_snap first;
	struct b67_bfgap_snap last;	/* Of the latest up after the first */

	unsigned int cals;		/* AFE steps of the load */
	struct b67_bfgap_afe d7[2];	/* The first, and the latest after it */

	struct b67_bfgap_w w[B67_BFGAP_W_BITS];
	unsigned int w0_written;
	u32 w0_back[B67_BFGAP_CELLS];	/* Read back after the writes */
	unsigned int w0_unlike;
	u16 g1_back[4];			/* P 0x0910-0x0913 after the writes */
};

static u16 b67_bfgap_m2m_reg(unsigned int i)
{
	unsigned int k;

	if (i < ARRAY_SIZE(b67_bfgap_m2m_regs))
		return b67_bfgap_m2m_regs[i];
	i -= ARRAY_SIZE(b67_bfgap_m2m_regs);
	k = i % B67_BFGAP_M2M_CH_REGS;
	return 0x200 + 0x40 * (i / B67_BFGAP_M2M_CH_REGS) +
	       (k < 6 ? B67_DMA64_TXCTL + 4 * k :
			B67_DMA64_RXCTL + 4 * (k - 6));
}

static bool b67_bfgap_varies(unsigned int cell)
{
	unsigned int i;

	for (i = 0; i < B67_BFGAP_VARIES; i++)
		if (b67_bfgap_varies_cells[i] == cell)
			return true;
	return false;
}

/* The same cells whose value is not stock's */
static unsigned int b67_bfgap_unlike(const u32 *cells)
{
	unsigned int i, n = 0;

	for (i = 0; i < B67_BFGAP_CELLS; i++)
		n += !b67_bfgap_varies(i) && cells[i] != b67_bfgap_stock[i];
	return n;
}

void b67_bfgap_alloc(struct b67_wl *wl)
{
	u32 gapw = modparam_ax_dbg_gapw;
	u32 known = BIT(B67_BFGAP_W_BITS) - 1;
	struct b67_bfgap *g;

	if (gapw & ~known)
		dev_warn(&wl->core->dev, "debug: ax_dbg_gapw bits 0x%x unknown, ignored\n",
			 gapw & ~known);
	gapw &= known;
	if (!modparam_ax_dbg_gapdump && !gapw)
		return;
	g = devm_kzalloc(&wl->core->dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return;
	g->dump = modparam_ax_dbg_gapdump;
	g->gapw = gapw;
	wl->bfgap = g;
	dev_info(&wl->core->dev, "debug: ax_dbg_gapdump %d, ax_dbg_gapw 0x%x (debugfs gapdump)\n",
		 g->dump, g->gapw);
}

/* D1: the PMU before b67_pmu_check() of the first up */
void b67_bfgap_up_start(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;
	struct b67_bfgap *g = wl->bfgap;
	unsigned int i;

	g->ups++;
	if (!g->dump || g->ups != 1 || !cc->pmu.core)
		return;
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_pmu_regs); i++)
		g->pmu[i] = bcmn_pmu_read32(cc, b67_bfgap_pmu_regs[i]);
	g->pll_addr = bcmn_pmu_read32(cc, BCMN_CC_PMU_PLLCTL_ADDR);
	for (i = 0; i < ARRAY_SIZE(g->pll); i++) {
		bcmn_pmu_write32(cc, BCMN_CC_PMU_PLLCTL_ADDR,
				 BCMN_CC_PMU_PLL_CTL2 + i);
		g->pll[i] = bcmn_pmu_read32(cc, BCMN_CC_PMU_PLLCTL_DATA);
	}
	bcmn_pmu_write32(cc, BCMN_CC_PMU_PLLCTL_ADDR, g->pll_addr);
	g->d1_up = g->ups;
	dev_info(&wl->core->dev, "debug: ax_dbg_gapdump D1: PMU control 0x%08x, max resources 0x%08x, 0x688 0x%08x, 0x68c 0x%08x, PLL control 0x%08x 0x%08x\n",
		 g->pmu[0], g->pmu[3], g->pmu[4], g->pmu[5], g->pll[0],
		 g->pll[1]);
}

/* D2: the M2M core right before (@reset false) and after its reset */
void b67_bfgap_m2m(struct b67_wl *wl, struct bcmn_device *m2m, bool reset)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_m2m *d = &g->d2[reset];
	unsigned int i;

	if (!g->dump || g->ups != 1)
		return;
	d->up = g->ups;
	d->ioctl = bcmn_aread32(m2m, BCMN_IOCTL);
	d->resetctrl = bcmn_aread32(m2m, BCMN_RESET_CTL);
	d->core = !d->resetctrl && (d->ioctl & BCMN_IOCTL_CLK);
	if (!d->core)
		return;
	for (i = 0; i < B67_BFGAP_M2M_REGS; i++)
		d->regs[i] = bcmn_read32(m2m, b67_bfgap_m2m_reg(i));
}

static void b67_bfgap_d4(struct b67_wl *wl, struct b67_bfgap_d4 *d)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d4_phy); i++)
		d->phy[i] = b67_phy_read(wl, b67_bfgap_d4_phy[i]);
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d4_radio); i++)
		d->radio[i] = b67_radio_read(wl, b67_bfgap_d4_radio[i]);
	d->up = wl->bfgap->ups;
}

/* D4 and D6 at the start of b67_firmware() of the first up */
void b67_bfgap_probe(struct b67_wl *wl)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_d4 *d = &g->d4[0];
	unsigned int i;

	if (!g->dump || g->ups != 1)
		return;
	b67_bfgap_d4(wl, d);
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d6); i++)
		g->d6[0][i] = b67_read32(wl, b67_bfgap_d6[i]);
	g->d6_up[0] = g->ups;
	dev_info(&wl->core->dev, "debug: ax_dbg_gapdump D4: P 0x0173 0x%04x, radio 0x0d4 0x%04x 0x0d5 0x%04x; D6: 0x%08x 0x%08x 0x%08x 0x%08x\n",
		 d->phy[0], d->radio[1], d->radio[2], g->d6[0][0],
		 g->d6[0][1], g->d6[0][2], g->d6[0][3]);
}

/* D7: the record of the latest calibration, once there is one */
static struct b67_bfgap_afe *b67_bfgap_afe_now(struct b67_bfgap *g)
{
	return &g->d7[g->cals > 1];
}

/*
 * D7 in short: "AFE cal N, chanspec 0x....: run 1 V..., run 2 V..., run 3
 * V...", the values in the order read
 */
static void b67_bfgap_afe_line(const struct b67_bfgap_afe *a, char *buf,
			       size_t size)
{
	unsigned int i, n = min(a->reads, B67_BFGAP_AFE_READS);
	int len;

	len = scnprintf(buf, size, "AFE cal %u, chanspec 0x%04x", a->cal,
			a->chanspec);
	for (i = 0; i < n; i++) {
		if (!i || a->r[i].run != a->r[i - 1].run)
			len += scnprintf(buf + len, size - len, "%s run %u",
					 i ? "," : ":", a->r[i].run);
		len += scnprintf(buf + len, size - len, " %04x", a->r[i].val);
	}
	if (a->reads > n)
		scnprintf(buf + len, size - len, ", %u more not kept",
			  a->reads - n);
}

/* D7: a calibration's AFE step begins (phy_ax.c) */
void b67_bfgap_afe_start(struct b67_wl *wl, u16 chanspec, bool sw)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_afe *a;

	if (!g->dump)
		return;
	g->cals++;
	a = b67_bfgap_afe_now(g);
	memset(a, 0, sizeof(*a));
	a->up = g->ups;
	a->cal = g->cals;
	a->chanspec = chanspec;
	a->sw = sw;
}

/* D7: a result of the AFE step, as phy_ax.c read it */
void b67_bfgap_afe(struct b67_wl *wl, unsigned int run, unsigned int attempt,
		   u16 reg, u16 val)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_afe *a;

	if (!g->dump || !g->cals)
		return;
	a = b67_bfgap_afe_now(g);
	if (a->reads < B67_BFGAP_AFE_READS) {
		a->r[a->reads].run = run;
		a->r[a->reads].attempt = attempt;
		a->r[a->reads].reg = reg;
		a->r[a->reads].val = val;
	}
	a->reads++;
}

/* A bit's application or skip at this up, logged the first time */
static void b67_bfgap_w_note(struct b67_wl *wl, unsigned int bit, bool done,
			     const char *what)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_w *w = &g->w[bit];

	w->up = g->ups;
	w->chanspec = wl->chanspec;
	w->done = done;
	if (done)
		w->applied++;
	else
		w->skipped++;
	if (w->logged)
		return;
	w->logged = true;
	dev_info(&wl->core->dev, "debug: ax_dbg_gapw bit %u at up %u, chanspec 0x%04x: %s\n",
		 bit, g->ups, wl->chanspec, what);
}

/* G2 after the bsinitvals of the first up */
void b67_bfgap_bsinit(struct b67_wl *wl)
{
	struct bcmn_device *m2m = b67_rx_m2m(wl->rx);
	struct b67_bfgap *g = wl->bfgap;
	unsigned int i;

	if (!(g->gapw & B67_BFGAP_W_G2) || g->ups != 1)
		return;
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_g2); i++)
		bcmn_write32(m2m, b67_bfgap_g2[i], 0);
	b67_bfgap_w_note(wl, 2, true, "M2M 0x28c, 0x2a4 and 0x2ac = 0");
}

/* All 496 cells, a burst for each run in the gate */
static void b67_bfgap_cells(struct b67_wl *wl, u32 *cells)
{
	const struct b67_bfgap_run *r;
	u16 half[B67_BFGAP_RUN_MAX];
	unsigned int i;

	for (r = b67_bfgap_runs; r < b67_bfgap_runs + B67_BFGAP_RUNS; r++) {
		b67_phy_ax_tbl_lock(wl);
		if (r->width == 16) {
			b67_axtab_read_bulk_locked(wl, r->table, r->offset, 16,
						   r->len, half);
			for (i = 0; i < r->len; i++)
				cells[i] = half[i];
		} else {
			b67_axtab_read_bulk_locked(wl, r->table, r->offset, 32,
						   r->len, cells);
		}
		b67_phy_ax_tbl_unlock(wl);
		cells += r->len;
	}
}

/* Bit 0: the same cells, a burst for each stretch of them in a run */
static void b67_bfgap_w_cells(struct b67_wl *wl, struct b67_bfgap *g)
{
	const struct b67_bfgap_run *r;
	unsigned int n = 0, i, j;
	u16 half[B67_BFGAP_RUN_MAX];
	char what[64];

	if (b67_chanspec_2g(wl->chanspec) ||
	    FIELD_GET(B67_CHANSPEC_BW, wl->chanspec) != B67_CHANSPEC_BW_80) {
		b67_bfgap_w_note(wl, 0, false,
				 "not 5 GHz 80 MHz, as the captures: nothing written");
		return;
	}
	g->w0_written = 0;
	for (r = b67_bfgap_runs; r < b67_bfgap_runs + B67_BFGAP_RUNS; r++) {
		b67_phy_ax_tbl_lock(wl);
		for (i = 0; i < r->len; i = j) {
			if (b67_bfgap_varies(n + i)) {
				j = i + 1;
				continue;
			}
			for (j = i; j < r->len && !b67_bfgap_varies(n + j); j++)
				if (r->width == 16)
					half[j - i] = b67_bfgap_stock[n + j];
			if (r->width == 16)
				b67_axtab_write_bulk_locked(wl, r->table,
							    r->offset + i, 16,
							    j - i, half);
			else
				b67_axtab_write_bulk_locked(wl, r->table,
							    r->offset + i, 32,
							    j - i,
							    &b67_bfgap_stock[n + i]);
			g->w0_written += j - i;
		}
		b67_phy_ax_tbl_unlock(wl);
		n += r->len;
	}
	b67_bfgap_cells(wl, g->w0_back);
	g->w0_unlike = b67_bfgap_unlike(g->w0_back);
	snprintf(what, sizeof(what), "%u cells written, %u unlike stock's read back",
		 g->w0_written, g->w0_unlike);
	b67_bfgap_w_note(wl, 0, true, what);
}

/* Bit 1: G1 at 149/80 */
static void b67_bfgap_w_g1(struct b67_wl *wl, struct b67_bfgap *g)
{
	unsigned int i;

	if (wl->chanspec != B67_BFGAP_G1_CHANSPEC) {
		b67_bfgap_w_note(wl, 1, false,
				 "no captured value here (bf-gap.md 4: the rule of v): nothing written");
		return;
	}
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_g1); i++)
		b67_phy_clear(wl, b67_bfgap_g1[i].reg, b67_bfgap_g1[i].field);
	for (i = 0; i < ARRAY_SIZE(g->g1_back); i++)
		g->g1_back[i] = b67_phy_read(wl, 0x0910 + i);
	b67_bfgap_w_note(wl, 1, true,
			 "P 0x0910-0x0913 fields cleared as stock's at 149/80");
}

/*
 * D3 and D5, then bits 0 and 1, after the PHY init of each up; the line has
 * D7 of the up's calibration
 */
void b67_bfgap_up(struct b67_wl *wl)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_snap *s = g->first.up ? &g->last : &g->first;
	const char *afe = "no AFE cal at this up";
	char line[B67_BFGAP_AFE_LINE];
	unsigned int i;

	if (g->dump) {
		if (g->cals && b67_bfgap_afe_now(g)->up == g->ups) {
			b67_bfgap_afe_line(b67_bfgap_afe_now(g), line,
					   sizeof(line));
			afe = line;
		}
		s->up = g->ups;
		s->chanspec = wl->chanspec;
		for (i = 0; i < ARRAY_SIZE(b67_bfgap_d3); i++)
			s->d3[i] = b67_phy_read(wl, b67_bfgap_d3[i]);
		for (i = 0; i < ARRAY_SIZE(b67_bfgap_d3_radio); i++)
			s->d3_radio[i] = b67_radio_read(wl,
							b67_bfgap_d3_radio[i]);
		b67_bfgap_cells(wl, s->d5);
		s->unlike = b67_bfgap_unlike(s->d5);
		dev_info(&wl->core->dev, "debug: ax_dbg_gapdump up %u, chanspec 0x%04x: P 0x0710-0x0713 %04x %04x %04x %04x, 0x0910-0x0913 %04x %04x %04x %04x, radio 0x0d4 %04x 0x0d5 %04x; %u of the %u same cells unlike stock's; %s\n",
			 s->up, s->chanspec, s->d3[0], s->d3[1], s->d3[2],
			 s->d3[3], s->d3[4], s->d3[5], s->d3[6], s->d3[7],
			 s->d3_radio[0], s->d3_radio[1], s->unlike,
			 B67_BFGAP_SAME, afe);
	}
	if (g->gapw & B67_BFGAP_W_CELLS)
		b67_bfgap_w_cells(wl, g);
	if (g->gapw & B67_BFGAP_W_G1)
		b67_bfgap_w_g1(wl, g);
}

/* D6 at the load's first TX stall */
void b67_bfgap_stall(struct b67_wl *wl)
{
	struct b67_bfgap *g = wl->bfgap;
	unsigned int i;

	if (!g->dump || g->d6_up[1])
		return;
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d6); i++)
		g->d6[1][i] = b67_read32(wl, b67_bfgap_d6[i]);
	g->d6_up[1] = g->ups;
	dev_info(&wl->core->dev, "debug: ax_dbg_gapdump D6 at the TX stall: 0x%08x 0x%08x 0x%08x 0x%08x\n",
		 g->d6[1][0], g->d6[1][1], g->d6[1][2], g->d6[1][3]);
}

/*
 * D4 at a down, before the analog off of b67_core_down(); only if each PSM
 * was stopped or seen suspended (@suspended: no wait failed, none skipped as
 * at a fatal error), as the PHY and the radio are read only with the MAC
 * suspended. The line has all of it, and D7 of the latest calibration.
 */
void b67_bfgap_down(struct b67_wl *wl, bool suspended)
{
	struct b67_bfgap *g = wl->bfgap;
	struct b67_bfgap_d4 *d = &g->d4[1];
	const char *afe = "no AFE cal";
	char line[B67_BFGAP_AFE_LINE];

	if (!g->dump)
		return;
	if (!suspended) {
		dev_info(&wl->core->dev, "debug: ax_dbg_gapdump D4.down of up %u: not taken, the PSMs not seen suspended (a wait failed or skipped)\n",
			 g->ups);
		return;
	}
	b67_bfgap_d4(wl, d);
	if (g->cals) {
		b67_bfgap_afe_line(b67_bfgap_afe_now(g), line, sizeof(line));
		afe = line;
	}
	dev_info(&wl->core->dev, "debug: ax_dbg_gapdump D4.down of up %u: P 0x0173 %04x, 0x0721-0x0727 %04x %04x %04x %04x %04x %04x %04x, 0x073e %04x, 0x0747 %04x, 0x0759 %04x 0x075a %04x 0x1762 %04x, radio 0x088a %04x 0x0d4 %04x 0x0d5 %04x; latest %s\n",
		 d->up, d->phy[0], d->phy[1], d->phy[2], d->phy[3], d->phy[4],
		 d->phy[5], d->phy[6], d->phy[7], d->phy[8], d->phy[9],
		 d->phy[10], d->phy[11], d->phy[12], d->radio[0], d->radio[1],
		 d->radio[2], afe);
}

static void b67_bfgap_point(struct seq_file *s, const char *name,
			    unsigned int up)
{
	if (up)
		seq_printf(s, "point %s up %u\n", name, up);
	else
		seq_printf(s, "point %s not-taken\n", name);
}

static void b67_bfgap_dump_m2m(struct seq_file *s,
			       const struct b67_bfgap_m2m *d, const char *name)
{
	unsigned int i;

	b67_bfgap_point(s, name, d->up);
	if (!d->up)
		return;
	seq_printf(s, "m2m.ioctrl 0x%08x\nm2m.resetctrl 0x%08x\nm2m.core %s\n",
		   d->ioctl, d->resetctrl, d->core ? "read" : "skipped");
	for (i = 0; d->core && i < B67_BFGAP_M2M_REGS; i++)
		seq_printf(s, "m2m.%03x 0x%08x\n", b67_bfgap_m2m_reg(i),
			   d->regs[i]);
}

static void b67_bfgap_dump_cells(struct seq_file *s, const char *key,
				 const u32 *cells)
{
	const struct b67_bfgap_run *r;
	unsigned int i;

	for (r = b67_bfgap_runs; r < b67_bfgap_runs + B67_BFGAP_RUNS; r++) {
		for (i = 0; i < r->len; i++)
			seq_printf(s, r->width == 16 ? "%s.%02x.%03x 0x%04x\n" :
				   "%s.%02x.%03x 0x%08x\n", key, r->table,
				   r->offset + i, cells[i]);
		cells += r->len;
	}
}

static void b67_bfgap_dump_snap(struct seq_file *s,
				const struct b67_bfgap_snap *p,
				const char *which)
{
	unsigned int i;

	if (!p->up) {
		seq_printf(s, "point D3.%s not-taken\npoint D5.%s not-taken\n",
			   which, which);
		return;
	}
	seq_printf(s, "point D3.%s up %u\nchanspec 0x%04x\n", which, p->up,
		   p->chanspec);
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d3); i++)
		seq_printf(s, "phy.%04x 0x%04x\n", b67_bfgap_d3[i], p->d3[i]);
	for (i = 0; i < ARRAY_SIZE(b67_bfgap_d3_radio); i++)
		seq_printf(s, "radio.%04x 0x%04x\n", b67_bfgap_d3_radio[i],
			   p->d3_radio[i]);
	seq_printf(s, "point D5.%s up %u\nchanspec 0x%04x\n", which, p->up,
		   p->chanspec);
	b67_bfgap_dump_cells(s, "tbl", p->d5);
	seq_printf(s, "unlike_stock %u\n", p->unlike);
}

static void b67_bfgap_dump_d4(struct seq_file *s,
			      const struct b67_bfgap_d4 *d, const char *name)
{
	unsigned int i;

	b67_bfgap_point(s, name, d->up);
	for (i = 0; d->up && i < ARRAY_SIZE(b67_bfgap_d4_phy); i++)
		seq_printf(s, "phy.%04x 0x%04x\n", b67_bfgap_d4_phy[i],
			   d->phy[i]);
	for (i = 0; d->up && i < ARRAY_SIZE(b67_bfgap_d4_radio); i++)
		seq_printf(s, "radio.%04x 0x%04x\n", b67_bfgap_d4_radio[i],
			   d->radio[i]);
}

/* D7: afe.RUN.REG, and afe.3.ATTEMPT.REG of run 3 */
static void b67_bfgap_dump_afe(struct seq_file *s,
			       const struct b67_bfgap_afe *a, const char *name)
{
	unsigned int i;

	b67_bfgap_point(s, name, a->up);
	if (!a->up)
		return;
	seq_printf(s, "chanspec 0x%04x\ncal %u\nswitch %d\nreads %u\n",
		   a->chanspec, a->cal, a->sw, a->reads);
	for (i = 0; i < min(a->reads, B67_BFGAP_AFE_READS); i++) {
		if (a->r[i].attempt)
			seq_printf(s, "afe.%u.%u.%04x 0x%04x\n", a->r[i].run,
				   a->r[i].attempt, a->r[i].reg, a->r[i].val);
		else
			seq_printf(s, "afe.%u.%04x 0x%04x\n", a->r[i].run,
				   a->r[i].reg, a->r[i].val);
	}
}

void b67_bfgap_dump(struct b67_wl *wl, struct seq_file *s)
{
	static const char * const bits[] = { "gapw.0", "gapw.1", "gapw.2" };
	struct b67_bfgap *g = wl->bfgap;
	unsigned int i, b;

	seq_printf(s, "gapdump %d\ngapw 0x%x\nups %u\n", g->dump, g->gapw,
		   g->ups);
	if (g->dump) {
		b67_bfgap_point(s, "D1", g->d1_up);
		for (i = 0; g->d1_up && i < ARRAY_SIZE(b67_bfgap_pmu_regs); i++)
			seq_printf(s, "pmu.%04x 0x%08x\n", b67_bfgap_pmu_regs[i],
				   g->pmu[i]);
		if (g->d1_up)
			seq_printf(s, "pmu.0660 0x%08x\npll.2 0x%08x\npll.3 0x%08x\n",
				   g->pll_addr, g->pll[0], g->pll[1]);
		b67_bfgap_dump_m2m(s, &g->d2[0], "D2.before");
		b67_bfgap_dump_m2m(s, &g->d2[1], "D2.after");
		b67_bfgap_dump_d4(s, &g->d4[0], "D4");
		for (b = 0; b < 2; b++) {
			b67_bfgap_point(s, b ? "D6.stall" : "D6.probe",
					g->d6_up[b]);
			for (i = 0; g->d6_up[b] && i < ARRAY_SIZE(b67_bfgap_d6); i++)
				seq_printf(s, "d11.%04x 0x%08x\n",
					   b67_bfgap_d6[i], g->d6[b][i]);
		}
		b67_bfgap_dump_snap(s, &g->first, "first");
		b67_bfgap_dump_snap(s, &g->last, "latest");
		b67_bfgap_dump_afe(s, &g->d7[0], "D7.first");
		b67_bfgap_dump_afe(s, &g->d7[1], "D7.latest");
		b67_bfgap_dump_d4(s, &g->d4[1], "D4.down");
	}
	for (b = 0; b < B67_BFGAP_W_BITS; b++) {
		const struct b67_bfgap_w *w = &g->w[b];

		if (!(g->gapw & BIT(b)))
			continue;
		b67_bfgap_point(s, bits[b], w->up);
		if (!w->up)
			continue;
		seq_printf(s, "chanspec 0x%04x\nwrote %d\napplied %u\nskipped %u\n",
			   w->chanspec, w->done, w->applied, w->skipped);
		if (b == 0 && w->done) {
			seq_printf(s, "cells %u\nunlike_stock %u\n",
				   g->w0_written, g->w0_unlike);
			b67_bfgap_dump_cells(s, "back", g->w0_back);
		}
		for (i = 0; b == 1 && w->done && i < ARRAY_SIZE(g->g1_back); i++)
			seq_printf(s, "phy.%04x 0x%04x\n", 0x0910 + i,
				   g->g1_back[i]);
	}
}
