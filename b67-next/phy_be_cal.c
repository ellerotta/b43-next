// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's PHY: the calibration of its transmitter
 *
 * What the transmitter adds of its own: the carrier (LO), the image of the
 * signal (I/Q), and the image's change over the width (a delay between I and
 * Q). An engine of the PHY plays a tone into the radio's loopback and searches
 * the coefficients that cancel them, one command at a time; the driver sets
 * the loopback up, starts the commands and loads what they find. The init's
 * tables (tables_phy_be.c) have what the stock driver found on one board.
 *
 * The sequence is of the captures, the same at both bands [T wl1
 * 845363-869264], [T wl0 573164-600432], where stock runs it twice: the
 * second run, with other settings of the radio, is for the receiver's
 * calibration and is not here. In one thing it differs from stock: there the
 * second core's commands but the first run with that core's multiplier 0 and
 * the first core's on, as its tone was still on when stock saved both. Here
 * the core under measurement always has its own.
 *
 * The receiver's calibration is in phy_be_rxcal.c, with the tone from here.
 */

#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/slab.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_be.h"
#include "tables_phy_ax.h"

unsigned int b67_modparam_be_cal = B67_BE_CAL_RUN | B67_BE_CAL_USE;
module_param_named(be_cal, b67_modparam_be_cal, uint, 0444);
MODULE_PARM_DESC(be_cal,
		 "BCM6764 PHY's own calibration: 3 measures and uses it (default), 1 only reports it beside the captured one, 0 uses that");

/* The engine */
#define B67_BE_TXCAL_CMD		0x0380
#define  B67_BE_TXCAL_CMD_BUSY		0x8000
#define  B67_BE_TXCAL_CMD_CORE		0x1000
#define  B67_BE_TXCAL_CMD_FINE		0x0056
#define B67_BE_TXCAL_LEN		0x0381
#define  B67_BE_TXCAL_LEN_LONG		0x0200	/* More of a field */
#define  B67_BE_TXCAL_LEN_LONG_160	0x0300	/* and more at 160 MHz */
#define B67_BE_TXCAL_CTL		0x0382
#define  B67_BE_TXCAL_CTL_TONE		0x8000
#define B67_BE_TXCAL_GAIN		0x0383
#define B67_BE_TXCAL_AMPLITUDE		250	/* Of the tone */

/* The tone's generator */
#define B67_BE_TONE_LOOPS		0x0461
#define B67_BE_TONE_WAIT		0x0462
#define B67_BE_TONE_LAST		0x0463
#define B67_BE_TONE_STATUS		0x0464
#define B67_BE_TAB_TONE			0x0e

/* Table 0x32: where the engine starts, what it finds, what is sent with */
#define B67_BE_TAB_TXCAL		0x32
#define  B67_BE_TXCAL_START(core)	(0x40 + 0x8 * (core))
#define  B67_BE_TXCAL_FOUND(core)	(0x80 + 0x7 * (core))
#define  B67_BE_TXCAL_COEF(core)	(0x60 + 0x4 * (core))
#define  B67_BE_TXCAL_LO		2	/* From a START's or a COEF's */
#define  B67_BE_TXCAL_START_LO		3	/* From a START, a FOUND */
#define  B67_BE_TXCAL_BBMULT		3	/* From a COEF */
#define  B67_BE_TXCAL_COPY		0x10	/* A COEF's second copy */

/* The gain, in tables 0x07 and 0x70: the cell of the measurement */
#define B67_BE_TAB_TXGAIN		0x70
#define B67_BE_TXCAL_INDEX		10
#define B67_BE_TXCAL_BBMULT_VAL		0x40

/* The correction of the delay: a filter of 11 taps from here, by core */
#define B67_BE_FD_HALF			5
#define B67_BE_FD_TAPS			(2 * B67_BE_FD_HALF + 1)
#define B67_BE_FD_ONE			0x0fff

/*
 * Beyond these a result is no transmitter's: the captures have 75 and 125, and
 * the tones of a core differ by 7 at most
 */
#define B67_BE_TXCAL_MAX_IQ		256
#define B67_BE_TXCAL_MAX_DELAY		512
#define B67_BE_TXCAL_MAX_SPREAD		16
#define B67_BE_TXCAL_MAX_RX		64

/* What the engine may take; the longest one took 11.5 ms */
#define B67_BE_TXCAL_US			50
#define B67_BE_TXCAL_TRIES		1000

/* The PHY's registers that the measurement changes, all put back */
static const u16 b67_be_txcal_phy[] = {
	0x01a5, 0x01aa, 0x0072, 0x040f, 0x016b, 0x0382, 0x0066,
	0x1632, 0x1653, 0x1832, 0x1853, 0x0175, 0x0678, 0x0878,
	0x102e, B67_PHY_AX_TBL_GATE,
};

/* The same of each core, with those that only stock saves left out */
static const u16 b67_be_txcal_core[] = {
	0x073e, 0x0721, 0x0729, 0x0720, 0x0728, 0x0723, 0x0735, 0x0727, 0x073c,
};

static const u16 b67_be_txcal_radio[] = {
	0x00fc, 0x0118, 0x0063, 0x005a, 0x0060, 0x0061, 0x0062, 0x005f, 0x005e,
	0x004c, 0x004d, 0x0043, 0x005d, 0x0029, 0x01df, 0x0017, 0x0050, 0x004e,
	0x0052, 0x0051, 0x0018, 0x01c5, 0x001b, 0x0072, 0x0073, 0x0076,
	0x006a, 0x009f, 0x002c, 0x0005, 0x0042, 0x0044, 0x00c2, 0x00a0, 0x0068,
	0x002d,
};

static const struct b67_be_cal_regs b67_be_txcal_regs = {
	.phy = b67_be_txcal_phy, .phys = ARRAY_SIZE(b67_be_txcal_phy),
	.core = b67_be_txcal_core, .cores = ARRAY_SIZE(b67_be_txcal_core),
	.radio = b67_be_txcal_radio, .radios = ARRAY_SIZE(b67_be_txcal_radio),
};

/*
 * What stock has set by then after its init and we only later, with the
 * captured calibration: found by comparing both states [I]
 */
static const u16 b67_be_txcal_state[] = {
	B67_BE_PM(3),
		0x102e, 0x0800, 0x0000, 0x1632, 0x0004, 0x0004,
		0x1832, 0x0004, 0x0004,
	B67_BE_END
};

/* The radio's loopback from the TX mixer, of a core; the first step as above */
static const u16 b67_be_txcal_loopback[] = {
	B67_BE_RM(5),
		0x0043, 0x2964, 0x2904, 0x0072, 0x4000, 0x4000,
		0x006a, 0x0002, 0x0002, 0x009f, 0x0008, 0x0000,
		0x0118, 0x0200, 0x0200,
	B67_BE_RM(54),
		0x0018, 0x0010, 0x0010, 0x01c5, 0x0f00, 0x0300,
		0x001b, 0x0004, 0x0004, 0x01df, 0x1000, 0x1000,
		0x001b, 0x0003, 0x0000, 0x0072, 0x0008, 0x0000,
		0x0072, 0x0006, 0x0006, 0x0063, 0x0002, 0x0002,
		0x0061, 0x0004, 0x0004, 0x005a, 0x0002, 0x0002,
		0x005d, 0x0030, 0x0010, 0x005a, 0x0400, 0x0000,
		0x005a, 0x0300, 0x0000, 0x005a, 0x0004, 0x0000,
		0x004c, 0x0400, 0x0400, 0x004d, 0x0001, 0x0001,
		0x004d, 0x0004, 0x0004, 0x0043, 0x0080, 0x0000,
		0x0043, 0x0008, 0x0000, 0x0043, 0x0002, 0x0002,
		0x01df, 0x0040, 0x0040, 0x0029, 0x0800, 0x0800,
		0x0017, 0x0002, 0x0000, 0x0029, 0x0010, 0x0010,
		0x0017, 0x0020, 0x0000, 0x0017, 0x0018, 0x0018,
		0x0017, 0x0001, 0x0000, 0x0029, 0x0400, 0x0400,
		0x0017, 0x00c0, 0x0000, 0x0061, 0x0008, 0x0008,
		0x0060, 0x0002, 0x0002, 0x0060, 0x0001, 0x0000,
		0x0052, 0x0001, 0x0001, 0x0051, 0x0001, 0x0000,
		0x0052, 0x0002, 0x0002, 0x0051, 0x0070, 0x0070,
		0x0050, 0x0002, 0x0002, 0x004e, 0x0001, 0x0000,
		0x005a, 0x00f0, 0x0000, 0x0063, 0x0001, 0x0001,
		0x005a, 0x0001, 0x0000, 0x005a, 0x0002, 0x0002,
		0x005a, 0x0400, 0x0000, 0x0076, 0x0020, 0x0000,
		0x0073, 0x0008, 0x0000, 0x0062, 0x003f, 0x0020,
		0x0062, 0x0fc0, 0x0800, 0x0061, 0x0001, 0x0001,
		0x0050, 0x0008, 0x0008, 0x004e, 0x000e, 0x0002,
		0x005f, 0x1fff, 0x1000, 0x005e, 0x1fff, 0x0198,
		0x0051, 0x0070, 0x0000, 0x0052, 0x0002, 0x0002,
	B67_BE_END
};

/* The same into the receiver, on top of that */
static const u16 b67_be_txcal_loopback_rx_5g[] = {
	B67_BE_RM(16),
		0x0043, 0x0074, 0x0004, 0x004d, 0x002a, 0x002a,
		0x0005, 0x0080, 0x0080, 0x004c, 0x3801, 0x3801,
		0x009f, 0x0008, 0x0000, 0x00c2, 0x0080, 0x0080,
		0x00a0, 0x0002, 0x0002, 0x00a0, 0x8000, 0x8000,
		0x0068, 0x8000, 0x8000, 0x002d, 0x7e00, 0x0a00,
		0x0018, 0x0020, 0x0020, 0x01df, 0x0080, 0x0080,
		0x0042, 0x0100, 0x0000, 0x0044, 0x0200, 0x0000,
		0x004d, 0x0008, 0x0008, 0x004d, 0x0020, 0x0020,
	B67_BE_END
};

static const u16 b67_be_txcal_loopback_rx_2g[] = {
	B67_BE_RM(6),
		0x0043, 0x0074, 0x0014, 0x004c, 0x3800, 0x3800,
		0x002c, 0x00f0, 0x0030, 0x004d, 0x003a, 0x003a,
		0x0042, 0x0100, 0x0000, 0x0044, 0x0200, 0x0000,
	B67_BE_END
};

static const u16 b67_be_txcal_common[] = {
	B67_BE_PM(5),
		B67_PHY_AX_TBL_GATE, 0x05c0, 0x05c0,
		0x01a5, 0x0001, 0x0001, 0x01aa, 0x6000, 0x4000,
		0x0072, 0x0004, 0x0004, 0x040f, 0x0200, 0x0000,
	B67_BE_END
};

/* The RF sequencer's signals of a core held by overrides */
static const u16 b67_be_txcal_overrides[] = {
	B67_BE_PW(1),
		0x073e, 0x0000,
	B67_BE_PM(9),
		0x073e, 0x1400, 0x1400, 0x0728, 0x0002, 0x0002,
		0x0720, 0x0002, 0x0002, 0x0721, 0x7de0, 0x7de0,
		0x0729, 0xfde0, 0x0100, 0x0728, 0x3800, 0x0000,
		0x0727, 0x0004, 0x0004, 0x073c, 0x0010, 0x0010,
		0x0723, 0x0023, 0x0023,
	B67_BE_PM(1),
		0x0735, 0x401f, 0x0008,
	B67_BE_END
};

/* The engine's settings, and where it starts from: 0 */
static const u16 b67_be_txcal_engine[] = {
	B67_BE_PW(6),
		0x0060, 0x0051, 0x0061, 0x0051, 0x0062, 0x0051, 0x0063, 0x0051,
		0x0064, 0x0051, B67_BE_TXCAL_CTL, 0x8706,
	B67_BE_PM(1),
		0x016b, 0x01e0, 0x01e0,
	B67_BE_TABZ(2), B67_BE_TAB_TXCAL, 0x0040,
	B67_BE_TABZ(3), B67_BE_TAB_TXCAL, 0x0043,
	B67_BE_TABZ(2), B67_BE_TAB_TXCAL, 0x0048,
	B67_BE_TABZ(3), B67_BE_TAB_TXCAL, 0x004b,
	/* The filter off: the delay is measured without it */
	B67_BE_PM(1),
		0x0066, 0x0001, 0x0000,
	/* The steps of the tone's gain, for the LO and for I/Q */
	B67_BE_TAB(12), B67_BE_TAB_TXCAL, 0x0000,
		0x0100, 0x0200, 0x0300, 0x0500, 0x0800, 0x0b00,
		0x1000, 0x1600, 0x2000, 0x2d00, 0x4000, 0x5a00,
	B67_BE_TAB(12), B67_BE_TAB_TXCAL, 0x0020,
		0x0100, 0x0200, 0x0500, 0x0700, 0x0b00, 0x1000,
		0x1700, 0x2000, 0x2c00, 0x4000, 0x5a00, 0x8000,
	B67_BE_END
};

static void b67_be_txcal_read(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			      unsigned int n, void *words)
{
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, id, offset, width, n, words);
	b67_phy_ax_tbl_unlock(wl);
}

/* The multiplier of what a core sends, in both copies */
void b67_be_cal_bbmult(struct b67_wl *wl, unsigned int core, u16 val)
{
	u16 offset = B67_BE_TXCAL_COEF(core) + B67_BE_TXCAL_BBMULT;

	b67_phy_be_table(wl, B67_BE_TAB_TXCAL, offset, 1, &val);
	b67_phy_be_table(wl, B67_BE_TAB_TXCAL, offset + B67_BE_TXCAL_COPY, 1,
			 &val);
}

void b67_be_cal_gain(struct b67_wl *wl, unsigned int core, const u16 *gain,
		     u16 bbmult)
{
	unsigned int i;

	for (i = 0; i < B67_BE_GAINS; i++)
		b67_phy_be_table(wl, 0x07, 0x100 + 3 * i + core, 1, &gain[i]);
	b67_be_cal_bbmult(wl, core, bbmult);
}

/* The gain of a cell of its table, as it goes to table 0x07, and multiplier */
u16 b67_be_cal_gain_cell(struct b67_wl *wl, unsigned int index, u16 *gain)
{
	u16 cell[4];

	b67_be_txcal_read(wl, B67_BE_TAB_TXGAIN, index, 64, 1, cell);
	gain[0] = (cell[1] & 0xff) << 8 | cell[0] >> 8;
	gain[1] = (cell[2] & 0xff) << 8 | cell[1] >> 8;
	gain[2] = (cell[3] & 0xff) << 8 | cell[2] >> 8;
	return cell[0] & 0xff;
}

/* The converters' clocks with the sequencer or, off, by the overrides [I] */
void b67_be_cal_clocks(struct b67_wl *wl)
{
	static const u16 regs[] = { 0x1632, 0x1653, 0x1832, 0x1853 };
	unsigned int i;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_clear(wl, regs[i], 0x0001);
	b67_phy_clear(wl, 0x0175, 0x1000);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < B67_PHY_AX_CORES; i++) {
		b67_radio_set(wl, 0x00fc + b67_be_co(i), 0x0800);
		b67_radio_clear(wl, 0x0118 + b67_be_co(i), 0x0100);
	}
}

/* What a calibration changes, for b67_be_cal_restore(); NULL without memory */
u16 *b67_be_cal_save(struct b67_wl *wl, const struct b67_be_cal_regs *regs)
{
	unsigned int core, i;
	u16 *old, *p;

	old = kmalloc_array(regs->phys + B67_PHY_AX_CORES *
			    (regs->cores + regs->radios + B67_BE_GAINS + 1),
			    sizeof(*old), GFP_KERNEL);
	if (!old)
		return NULL;
	p = old;
	for (i = 0; i < regs->phys; i++)
		*p++ = b67_phy_read(wl, regs->phy[i]);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		for (i = 0; i < B67_BE_GAINS; i++)
			b67_be_txcal_read(wl, 0x07, 0x100 + 3 * i + core, 16, 1,
					  p++);
		b67_be_txcal_read(wl, B67_BE_TAB_TXCAL,
				  B67_BE_TXCAL_COEF(core) + B67_BE_TXCAL_BBMULT,
				  16, 1, p++);
		for (i = 0; i < regs->cores; i++)
			*p++ = b67_phy_read(wl, regs->core[i] +
					    b67_be_co(core));
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < regs->radios; i++)
			*p++ = b67_radio_read(wl, regs->radio[i] +
					      b67_be_co(core));
	return old;
}

void b67_be_cal_restore(struct b67_wl *wl, const struct b67_be_cal_regs *regs,
			u16 *old)
{
	unsigned int core, i;
	const u16 *p = old;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < regs->phys; i++)
		b67_phy_write(wl, regs->phy[i], *p++);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_be_cal_gain(wl, core, p, p[B67_BE_GAINS]);
		p += B67_BE_GAINS + 1;
		for (i = 0; i < regs->cores; i++)
			b67_phy_write(wl, regs->core[i] + b67_be_co(core),
				      *p++);
	}
	b67_be_reset_cca(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < regs->radios; i++)
			b67_radio_write(wl, regs->radio[i] + b67_be_co(core),
					*p++);
	kfree(old);
}

static u16 *b67_be_txcal_begin(struct b67_wl *wl)
{
	u16 *old = b67_be_cal_save(wl, &b67_be_txcal_regs);
	unsigned int core;

	if (!old)
		return NULL;
	b67_phy_rmw(wl, 0x0678, 0x0005, 0x0004);
	b67_phy_rmw(wl, 0x0878, 0x0005, 0x0004);
	b67_be_run(wl, b67_be_txcal_state, 0);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_txcal_loopback, b67_be_co(core));
	b67_be_run(wl, b67_be_txcal_common, 0);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_txcal_overrides, b67_be_co(core));
	b67_be_cal_clocks(wl);
	b67_be_run(wl, b67_be_txcal_engine, 0);
	return old;
}

/* The tone's table repeats, so what is in use of it are whole turns */
static unsigned int b67_be_cal_cells(const struct b67_wl *wl)
{
	return 40 << b67_chanspec_bw(wl->phy_be->chanspec);
}

/* The tone's cells, @step times 4.5 degrees apart, I in bits 19:10, Q in 9:0 */
void b67_be_cal_tone(struct b67_wl *wl, int step, unsigned int amplitude)
{
	/* 250 sin(4.5 i) degrees */
	static const u8 quarter[] = {
		0, 20, 39, 58, 77, 96, 113, 131, 147, 163, 177, 190, 202, 213,
		223, 231, 238, 243, 247, 249, 250,
	};
	const unsigned int room = ARRAY_SIZE(wl->phy_be->est) / 2;
	unsigned int n = b67_be_cal_cells(wl), i, k, at = 0, done = 0;
	u16 *w = wl->phy_be->est;
	s16 iq[2];
	u32 cell;

	for (i = 0; i < n; i++) {
		for (k = 0; k < 2; k++) {
			unsigned int a = (at + (k ? 0 : 20)) % 80;

			iq[k] = DIV_ROUND_CLOSEST(amplitude * quarter[a % 40 > 20 ?
						  40 - a % 40 : a % 40], 250U);
			if (a > 40)
				iq[k] = -iq[k];
		}
		cell = (iq[0] & 0x3ff) << 10 | (iq[1] & 0x3ff);
		*w++ = cell;
		*w++ = cell >> 16;
		at = (at + 80 + step) % 80;
		if (i + 1 - done < room && i + 1 < n)
			continue;
		b67_phy_be_table(wl, 0x1000 | B67_BE_TAB_TONE, done,
				 i + 1 - done, wl->phy_be->est);
		w = wl->phy_be->est;
		done = i + 1;
	}
}

/* For the engine of the transmitter's calibration or, without @engine, alone */
int b67_be_cal_tone_start(struct b67_wl *wl, bool engine)
{
	u16 mode;
	int err;

	b67_phy_set(wl, B67_BE_TONE_CTL, 0x0200);
	b67_phy_clear(wl, 0x0471, 0x0001);
	b67_phy_write(wl, B67_BE_TONE_LAST, b67_be_cal_cells(wl) - 1);
	b67_phy_write(wl, B67_BE_TONE_LOOPS, 0xffff);
	b67_phy_write(wl, B67_BE_TONE_WAIT, 0x00c8);
	err = b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX);
	if (err)
		return err;
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	if (engine) {
		b67_phy_clear(wl, B67_BE_TXCAL_CTL, 0xc000);
		udelay(20);
	}
	/* Without the tables' clock the sequence never ends at 20 MHz */
	b67_phy_ax_tbl_lock(wl);
	if (engine)
		b67_phy_set(wl, B67_BE_TXCAL_CTL, B67_BE_TXCAL_CTL_TONE);
	else
		b67_phy_set(wl, B67_BE_TONE_CTL, B67_BE_TONE_CTL_START);
	err = b67_be_poll(wl, B67_PHY_AX_RFSEQ_STATUS, 0xffff, 0, 10, 1000);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	b67_phy_set(wl, 0x0604, 0x0001);
	b67_phy_set(wl, 0x0804, 0x0001);
	udelay(5);
	return err;
}

int b67_be_cal_tone_stop(struct b67_wl *wl, bool engine)
{
	int err;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, 0x016b, 0x0001);
	if (engine)
		b67_phy_clear(wl, B67_BE_TXCAL_CTL, B67_BE_TXCAL_CTL_TONE);
	else
		b67_phy_set(wl, B67_BE_TONE_CTL, B67_BE_TONE_CTL_STOP);
	b67_phy_clear(wl, 0x016b, 0x0001);
	err = b67_be_poll(wl, B67_BE_TONE_STATUS, 0xffff, 0, 10, 1000);
	wl->phy_be->tone_stuck = err;
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_clear(wl, B67_BE_TONE_CTL, 0x0200);
	return err;
}

/* A command with the tone of @step on; what it finds is its next start, too */
static int b67_be_txcal_cmd(struct b67_wl *wl, unsigned int core, u16 cmd,
			    int step, bool refine, s16 *found)
{
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec);
	unsigned int at = 0, len = 2;
	u16 size = 0x7ba7 + 0x10 * min(bw, 2U);
	int err, stop;

	if (cmd == B67_BE_TXCAL_CMD_FINE && !refine)
		size += bw == 3 ? B67_BE_TXCAL_LEN_LONG_160 :
			B67_BE_TXCAL_LEN_LONG;
	b67_phy_write(wl, B67_BE_TXCAL_LEN, size);
	b67_be_cal_tone(wl, step, B67_BE_TXCAL_AMPLITUDE);
	err = b67_be_cal_tone_start(wl, true);
	if (!err) {
		b67_phy_write(wl, B67_BE_TXCAL_GAIN, 0x00ff);
		b67_phy_write(wl, B67_BE_TXCAL_CMD, B67_BE_TXCAL_CMD_BUSY |
			      core * B67_BE_TXCAL_CMD_CORE | cmd);
		err = b67_be_poll(wl, B67_BE_TXCAL_CMD, B67_BE_TXCAL_CMD_BUSY,
				  0, B67_BE_TXCAL_US, B67_BE_TXCAL_TRIES);
		if (err)
			b67_phy_write(wl, B67_BE_TXCAL_CMD, 0);
	}
	stop = b67_be_cal_tone_stop(wl, true);
	if (err || stop)
		return err ?: stop;
	if (cmd & 0x0200) {	/* The LO's */
		at = B67_BE_TXCAL_START_LO;
		len = 1;
	}
	b67_be_txcal_read(wl, B67_BE_TAB_TXCAL, B67_BE_TXCAL_FOUND(core) + at,
			  16, len, found);
	b67_phy_be_table(wl, B67_BE_TAB_TXCAL, B67_BE_TXCAL_START(core) + at,
			 len, (const u16 *)found);
	return 0;
}

/*
 * The image over the width: its phase, a, at each tone. Its slope is the
 * delay between I and Q; the filter's tap next to the middle, in 1/4096, is
 * that in samples of the filter's clock, which the radio divides from the
 * channel's frequency, by eighths [I]. The factor is of the captured results:
 * with the divider that stock read before [T wl1 868366], [T wl0 599382] it is
 * within 8 of the tap that stock wrote for all 36 of them, at 10 chanspecs and
 * the dividers 8, 12, 24 and, at 160 MHz, 0x43, which has to be 6 for that.
 * One further off would disprove it. @unit is the tones' step that is 1 in
 * @sum and @squares.
 */
static int b67_be_txcal_delay(struct b67_wl *wl, int sum, int squares,
			      unsigned int unit, s16 *delay)
{
	u16 chanspec = wl->phy_be->chanspec;
	unsigned int div = b67_radio_read(wl, 0x00d0);
	int freq = (b67_chanspec_2g(chanspec) ? 2407 : 5000) +
		   5 * (chanspec & 0x00ff);
	s64 v;

	div = (div & 0x003f) << !!(div & 0x0040);
	if (!div)
		return -EIO;
	v = div_s64((s64)3 * 203 * freq * sum,
		    8 * (20 << b67_chanspec_bw(chanspec)) * div * squares *
		    unit);
	if (abs(v) > B67_BE_TXCAL_MAX_DELAY)
		return -EIO;
	*delay = v;
	return 0;
}

/* Those of a tone, beside those of the one before */
static bool b67_be_txcal_plausible(const s16 *iq, const s16 *was)
{
	return abs(iq[0]) <= B67_BE_TXCAL_MAX_IQ &&
	       abs(iq[1]) <= B67_BE_TXCAL_MAX_IQ &&
	       abs(iq[0] - was[0]) <= B67_BE_TXCAL_MAX_SPREAD &&
	       abs(iq[1] - was[1]) <= B67_BE_TXCAL_MAX_SPREAD;
}

/* With the tone of @step: the LO's, then I/Q, each from coarse to fine */
static int b67_be_txcal_search(struct b67_wl *wl, unsigned int core, int step,
			       s16 *iq, s16 *lo)
{
	static const u16 cmds[] = {
		0x0265, 0x0234,			/* The LO's */
		0x0084, 0x0074, B67_BE_TXCAL_CMD_FINE,
	};
	unsigned int i;
	int err;

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		err = b67_be_txcal_cmd(wl, core, cmds[i], step, false,
				       cmds[i] & 0x0200 ? lo : iq);
		if (err)
			return err;
	}
	return 0;
}

static int b67_be_txcal_measure(struct b67_wl *wl, unsigned int core,
				int *step, struct b67_be_txcal *res)
{
	/* The tones, in units of three steps, at 160 MHz of two */
	static const s8 tones[] = { -4, -2, -1, 1, 2, 4 };
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec), i;
	int sum[2] = {}, slope = 0, squares = 0, n = 0, err;
	int unit = bw == 3 ? 2 : 3;
	s16 iq[2], was[2], lo;

	err = b67_be_txcal_search(wl, core, *step, iq, &lo);
	if (err)
		return err;
	for (i = 0; i < ARRAY_SIZE(tones); i++) {
		if (abs(tones[i]) == 1 && bw < 2)
			continue;
		*step = tones[i] * unit;
		memcpy(was, iq, sizeof(was));
		err = b67_be_txcal_cmd(wl, core, B67_BE_TXCAL_CMD_FINE, *step,
				       true, iq);
		if (err)
			return err;
		if (!b67_be_txcal_plausible(iq, was)) {
			err = -EIO;
			break;
		}
		sum[0] += iq[0];
		sum[1] += iq[1];
		slope += tones[i] * iq[0];
		squares += tones[i] * tones[i];
		n++;
	}
	if (!err)
		err = b67_be_txcal_delay(wl, slope, squares, unit,
					 &res->delay[core]);
	if (err) {
		dev_warn(&wl->core->dev, "PHY: TX calibration of RF core %u is implausible: I/Q %d %d, slope %d\n",
			 core, iq[0], iq[1], slope);
		return err;
	}
	res->iq[core][0] = DIV_ROUND_CLOSEST(sum[0], n);
	res->iq[core][1] = DIV_ROUND_CLOSEST(sum[1], n);
	res->lo[core] = lo;
	/* At 160 MHz the last tone's go for the way into the receiver, too */
	memcpy(res->rx_iq[core], iq, sizeof(iq));
	res->rx_lo[core] = lo;
	return 0;
}

/* The filter's taps, on both sides of the middle one */
static void b67_be_txcal_taps(struct b67_wl *wl, unsigned int core, int delay)
{
	/* By the distance to the middle: in 1/1024, and of the square / 2^20 */
	static const s16 odd[] = { 0, 1024, -158, -65, 66, -21 };
	static const s16 even[] = { -14, 4, 47, -31, 11, -4 };
	unsigned int i, k;
	int side, v;

	for (i = 0; i < B67_BE_FD_TAPS; i++) {
		side = (int)i - B67_BE_FD_HALF;
		k = abs(side);
		v = (side < 0 ? -odd[k] : odd[k]) * delay * 1024 +
		    even[k] * delay * delay;
		v >>= 20;
		if (!k)
			v += B67_BE_FD_ONE;
		b67_phy_rmw(wl, (i < 7 ? 0x1625 : 0x20b3) + i +
			    b67_be_co(core), 0x0fff, v & 0x0fff);
	}
}

static void b67_be_txcal_set(struct b67_wl *wl, unsigned int core,
			     const struct b67_be_txcal *res)
{
	u16 offset = B67_BE_TXCAL_COEF(core);
	unsigned int i;

	for (i = 0; i < 2; i++, offset += B67_BE_TXCAL_COPY) {
		b67_phy_be_table(wl, B67_BE_TAB_TXCAL, offset, 2,
				 (const u16 *)res->iq[core]);
		b67_phy_be_table(wl, B67_BE_TAB_TXCAL,
				 offset + B67_BE_TXCAL_LO, 1,
				 (const u16 *)&res->lo[core]);
	}
	b67_be_txcal_taps(wl, core, res->delay[core]);
}

static void b67_be_txcal_use(struct b67_wl *wl, const struct b67_be_txcal *res)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_txcal_set(wl, core, res);
	b67_phy_rmw(wl, 0x0065, 0x0007, 0x0002);
	b67_phy_clear(wl, 0x0066, 0x0002);
	b67_phy_rmw(wl, 0x0067, 0x000f, 0x000c);
	b67_phy_set(wl, 0x0066, 0x0001);
}

/* The tone's gain in @core, and nothing from the other one */
static void b67_be_txcal_select(struct b67_wl *wl, unsigned int core,
				const u16 *gain)
{
	static const u16 none[B67_BE_GAINS];
	unsigned int c;

	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_be_cal_gain(wl, c, c == core ? gain : none,
				c == core ? B67_BE_TXCAL_BBMULT_VAL : 0);
}

/*
 * What the transmitter adds up to where the receiver's calibration takes the
 * tone, which is not what it adds up to its output: at 36/80 stock found 72 -8
 * here and 54 -12 there [T wl0 46.3047-46.3211], [T wl1 47.1628-47.2077]
 */
static int b67_be_txcal_measure_rx(struct b67_wl *wl, const u16 *gain,
				   struct b67_be_txcal *res)
{
	const u16 *loopback = b67_band_2g(wl) ? b67_be_txcal_loopback_rx_2g :
						b67_be_txcal_loopback_rx_5g;
	unsigned int core, i;
	int err = 0;

	if (b67_chanspec_bw(wl->phy_be->chanspec) == 3)
		return 0;
	b67_phy_write(wl, B67_BE_TXCAL_CTL, 0);
	b67_be_txcal_use(wl, res);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, loopback, b67_be_co(core));
	b67_be_run(wl, b67_be_txcal_engine, 0);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++) {
		b67_be_txcal_select(wl, core, gain);
		err = b67_be_txcal_search(wl, core, 8, res->rx_iq[core],
					  &res->rx_lo[core]);
		/* 24 of 1024 apart at most on my router [hw] */
		for (i = 0; !err && i < 2; i++)
			if (abs(res->rx_iq[core][i] - res->iq[core][i]) >
			    B67_BE_TXCAL_MAX_RX)
				err = -EIO;
	}
	return err;
}

/*
 * The measurement, before the captured one is loaded: the state that stock has
 * it in after an init. With the MAC suspended, no carrier search and the TX
 * power's loop off. Whatever it does, the PHY is as before it afterwards; the
 * captured values stay in use after a failure. At 160 MHz only the tones are
 * others [T160 59.215593-59.250323].
 *
 * It takes 45 ms at 80 MHz and 117 ms at 20 MHz, so a scan's visits go without,
 * and the way back from them has the results from before.
 */
void b67_phy_be_txcal(struct b67_wl *wl, enum b67_phy_ax_switch how)
{
	struct b67_phy_be *be = wl->phy_be;
	struct b67_be_txcal *res = &be->txcal;
	ktime_t start = ktime_get();
	unsigned int core;
	u16 gain[B67_BE_GAINS], *old;
	int step, err = 0;

	if (!(b67_modparam_be_cal & B67_BE_CAL_RUN) ||
	    how == B67_PHY_AX_SWITCH_VISIT ||
	    (how == B67_PHY_AX_SWITCH_BACK && res->chanspec == be->chanspec))
		return;
	/* The next tick has the temperature that this one is of */
	be->temp_cal = INT_MIN;
	be->ticks = 0;
	memset(res, 0, sizeof(*res));
	step = b67_chanspec_bw(be->chanspec) == 3 ? 4 : 8;
	b67_be_reset_cca(wl);
	old = b67_be_txcal_begin(wl);
	if (!old)
		return;
	b67_be_cal_gain_cell(wl, B67_BE_TXCAL_INDEX, gain);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++) {
		b67_be_txcal_select(wl, core, gain);
		err = b67_be_txcal_measure(wl, core, &step, res);
	}
	res->rx_err = err ?: b67_be_txcal_measure_rx(wl, gain, res);
	b67_phy_write(wl, B67_BE_TXCAL_CTL, 0);
	b67_be_reset_cca(wl);
	b67_be_cal_restore(wl, &b67_be_txcal_regs, old);
	res->us = ktime_us_delta(ktime_get(), start);
	res->err = err;
	res->chanspec = be->chanspec;
	if (err)
		dev_warn(&wl->core->dev, "PHY: no TX calibration of its own (%d): the captured one stays\n",
			 err);
}

/* A core's coefficients in use */
static void b67_be_txcal_get(struct b67_wl *wl, unsigned int core, s16 *iq,
			     s16 *lo, s16 *delay)
{
	b67_be_txcal_read(wl, B67_BE_TAB_TXCAL, B67_BE_TXCAL_COEF(core), 16, 2,
			  iq);
	b67_be_txcal_read(wl, B67_BE_TAB_TXCAL,
			  B67_BE_TXCAL_COEF(core) + B67_BE_TXCAL_LO, 16, 1, lo);
	*delay = sign_extend32(b67_phy_read(wl, 0x162b + b67_be_co(core)), 11);
}

/* After the captured calibration is loaded: that beside b67's own, or b67's */
void b67_phy_be_txcal_load(struct b67_wl *wl)
{
	struct b67_be_txcal *res = &wl->phy_be->txcal;
	unsigned int core;

	if (!res->chanspec || res->chanspec != wl->phy_be->chanspec)
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_txcal_get(wl, core, res->was_iq[core],
				 &res->was_lo[core], &res->was_delay[core]);
	if (res->err)
		return;
	res->used = b67_modparam_be_cal & B67_BE_CAL_USE;
	if (res->used)
		b67_be_txcal_use(wl, res);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		dev_dbg(&wl->core->dev, "PHY: TX calibration of RF core %u: I/Q %d %d (captured %d %d), LO %04x (%04x), delay %d (%d), %s\n",
			 core, res->iq[core][0], res->iq[core][1],
			 res->was_iq[core][0], res->was_iq[core][1],
			 (u16)res->lo[core], (u16)res->was_lo[core],
			 res->delay[core], res->was_delay[core],
			 res->used ? "used" : "not used");
}

/*
 * For the receiver's calibration (@on): the transmitter corrected for the way
 * into the receiver, and with @cells from before again
 */
int b67_phy_be_txcal_to_rx(struct b67_wl *wl, u16 (*cells)[3], bool on)
{
	const struct b67_be_txcal *res = &wl->phy_be->txcal;
	unsigned int core;
	u16 rx[3];

	if (res->rx_err || res->chanspec != wl->phy_be->chanspec)
		return -ENODATA;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (on) {
			b67_be_txcal_read(wl, B67_BE_TAB_TXCAL,
					  B67_BE_TXCAL_COEF(core), 16, 3,
					  cells[core]);
			rx[0] = res->rx_iq[core][0];
			rx[1] = res->rx_iq[core][1];
			rx[2] = res->rx_lo[core];
		}
		b67_phy_be_table(wl, B67_BE_TAB_TXCAL, B67_BE_TXCAL_COEF(core),
				 3, on ? rx : cells[core]);
	}
	return 0;
}

void b67_phy_be_txcal_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_be_txcal *res = &wl->phy_be->txcal;
	unsigned int core;

	if (!res->chanspec) {
		seq_puts(s, "TX calibration: the captured one\n");
		return;
	}
	seq_printf(s, "TX calibration of 0x%04x: %s, end %d, %u us\n",
		   res->chanspec, res->used ? "b67's own" : "the captured one",
		   res->err, res->us);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		seq_printf(s, "  RF core %u: I/Q %d %d (captured %d %d), LO %04x (%04x), delay %d (%d); into the receiver %d %d, %04x\n",
			   core, res->iq[core][0], res->iq[core][1],
			   res->was_iq[core][0], res->was_iq[core][1],
			   (u16)res->lo[core], (u16)res->was_lo[core],
			   res->delay[core], res->was_delay[core],
			   res->rx_iq[core][0], res->rx_iq[core][1],
			   (u16)res->rx_lo[core]);
}
