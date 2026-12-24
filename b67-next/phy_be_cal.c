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
 */

#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/slab.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_be.h"
#include "tables_phy_ax.h"

/* What the parameter turns on */
#define B67_BE_CAL_RUN			0x1	/* Measure, and report it */
#define B67_BE_CAL_USE			0x2	/* and transmit with it */

static unsigned int b67_modparam_be_cal;
module_param_named(be_cal, b67_modparam_be_cal, uint, 0444);
MODULE_PARM_DESC(be_cal,
		 "BCM6764 PHY's own TX calibration: 1 measures and reports it, 3 also uses it in place of the captured one (default 0)");

/* The engine */
#define B67_BE_TXCAL_CMD		0x0380
#define  B67_BE_TXCAL_CMD_BUSY		0x8000
#define  B67_BE_TXCAL_CMD_CORE		0x1000
#define  B67_BE_TXCAL_CMD_FINE		0x0056
#define B67_BE_TXCAL_LEN		0x0381
#define  B67_BE_TXCAL_LEN_LONG		0x0200	/* More of a field */
#define B67_BE_TXCAL_CTL		0x0382
#define  B67_BE_TXCAL_CTL_TONE		0x8000
#define B67_BE_TXCAL_GAIN		0x0383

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
#define B67_BE_GAINS			3

/* The correction of the delay: a filter of 11 taps from here, by core */
#define B67_BE_FD_HALF			5
#define B67_BE_FD_TAPS			(2 * B67_BE_FD_HALF + 1)
#define B67_BE_FD_ONE			0x0fff

/* Beyond these a result is no transmitter's: the captures have 73 and 125 */
#define B67_BE_TXCAL_MAX_IQ		256
#define B67_BE_TXCAL_MAX_DELAY		512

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
	0x006a, 0x009f,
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

struct b67_be_txcal_saved {
	u16 phy[ARRAY_SIZE(b67_be_txcal_phy)];
	u16 core[B67_PHY_AX_CORES][ARRAY_SIZE(b67_be_txcal_core)];
	u16 radio[B67_PHY_AX_CORES][ARRAY_SIZE(b67_be_txcal_radio)];
	u16 gain[B67_PHY_AX_CORES][B67_BE_GAINS];
	u16 bbmult[B67_PHY_AX_CORES];
};

static void b67_be_txcal_read(struct b67_wl *wl, u16 id, u16 offset, u8 width,
			      unsigned int n, void *words)
{
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, id, offset, width, n, words);
	b67_phy_ax_tbl_unlock(wl);
}

/* The multiplier of what a core sends, in both copies */
static void b67_be_txcal_bbmult(struct b67_wl *wl, unsigned int core, u16 val)
{
	u16 offset = B67_BE_TXCAL_COEF(core) + B67_BE_TXCAL_BBMULT;

	b67_phy_be_table(wl, B67_BE_TAB_TXCAL, offset, 1, &val);
	b67_phy_be_table(wl, B67_BE_TAB_TXCAL, offset + B67_BE_TXCAL_COPY, 1,
			 &val);
}

static void b67_be_txcal_gain(struct b67_wl *wl, unsigned int core,
			      const u16 *gain, u16 bbmult)
{
	unsigned int i;

	for (i = 0; i < B67_BE_GAINS; i++)
		b67_phy_be_table(wl, 0x07, 0x100 + 3 * i + core, 1, &gain[i]);
	b67_be_txcal_bbmult(wl, core, bbmult);
}

/* The converters' clocks with the sequencer or, off, by the overrides [I] */
static void b67_be_txcal_gate(struct b67_wl *wl)
{
	static const u16 regs[] = { 0x1632, 0x1653, 0x1832, 0x1853 };
	unsigned int i;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_clear(wl, regs[i], 0x0001);
	b67_phy_clear(wl, 0x0175, 0x1000);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
}

static void b67_be_txcal_begin(struct b67_wl *wl,
			       struct b67_be_txcal_saved *old, u16 *gain)
{
	unsigned int core, i;
	u16 cell[4];

	for (i = 0; i < ARRAY_SIZE(b67_be_txcal_phy); i++)
		old->phy[i] = b67_phy_read(wl, b67_be_txcal_phy[i]);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		for (i = 0; i < ARRAY_SIZE(b67_be_txcal_core); i++)
			old->core[core][i] =
				b67_phy_read(wl, b67_be_txcal_core[i] + co);
		for (i = 0; i < ARRAY_SIZE(b67_be_txcal_radio); i++)
			old->radio[core][i] =
				b67_radio_read(wl, b67_be_txcal_radio[i] + co);
		for (i = 0; i < B67_BE_GAINS; i++)
			b67_be_txcal_read(wl, 0x07, 0x100 + 3 * i + core, 16, 1,
					  &old->gain[core][i]);
		b67_be_txcal_read(wl, B67_BE_TAB_TXCAL,
				  B67_BE_TXCAL_COEF(core) + B67_BE_TXCAL_BBMULT,
				  16, 1, &old->bbmult[core]);
	}
	b67_phy_rmw(wl, 0x0678, 0x0005, 0x0004);
	b67_phy_rmw(wl, 0x0878, 0x0005, 0x0004);

	/* The gain's bytes, as they go to table 0x07 */
	b67_be_txcal_read(wl, B67_BE_TAB_TXGAIN, B67_BE_TXCAL_INDEX, 64, 1,
			  cell);
	gain[0] = (cell[1] & 0xff) << 8 | cell[0] >> 8;
	gain[1] = (cell[2] & 0xff) << 8 | cell[1] >> 8;
	gain[2] = (cell[3] & 0xff) << 8 | cell[2] >> 8;

	b67_be_run(wl, b67_be_txcal_state, 0);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_txcal_loopback, b67_be_co(core));
	b67_be_run(wl, b67_be_txcal_common, 0);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_txcal_overrides, b67_be_co(core));
	b67_be_txcal_gate(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_radio_set(wl, 0x00fc + b67_be_co(core), 0x0800);
		b67_radio_clear(wl, 0x0118 + b67_be_co(core), 0x0100);
	}
	b67_be_run(wl, b67_be_txcal_engine, 0);
}

static void b67_be_txcal_end(struct b67_wl *wl,
			     const struct b67_be_txcal_saved *old)
{
	unsigned int core, i;

	b67_phy_write(wl, B67_BE_TXCAL_CTL, 0);
	b67_be_reset_cca(wl);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < ARRAY_SIZE(b67_be_txcal_phy); i++)
		b67_phy_write(wl, b67_be_txcal_phy[i], old->phy[i]);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_be_txcal_gain(wl, core, old->gain[core],
				  old->bbmult[core]);
		for (i = 0; i < ARRAY_SIZE(b67_be_txcal_core); i++)
			b67_phy_write(wl, b67_be_txcal_core[i] + co,
				      old->core[core][i]);
	}
	b67_be_reset_cca(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(b67_be_txcal_radio); i++)
			b67_radio_write(wl, b67_be_txcal_radio[i] +
					b67_be_co(core), old->radio[core][i]);
}

/*
 * The tone's cells, @step times 4.5 degrees apart, I in bits 19:10 and Q in
 * 9:0: the table repeats, so @n of them are whole turns
 */
static void b67_be_txcal_tone(struct b67_wl *wl, int step, unsigned int n)
{
	/* 250 sin(4.5 i) degrees */
	static const u8 quarter[] = {
		0, 20, 39, 58, 77, 96, 113, 131, 147, 163, 177, 190, 202, 213,
		223, 231, 238, 243, 247, 249, 250,
	};
	u16 *w = wl->phy_be->est;
	unsigned int i, k, at = 0;
	s16 iq[2];
	u32 cell;

	for (i = 0; i < n; i++) {
		for (k = 0; k < 2; k++) {
			unsigned int a = (at + (k ? 0 : 20)) % 80;

			iq[k] = quarter[a % 40 > 20 ? 40 - a % 40 : a % 40];
			if (a > 40)
				iq[k] = -iq[k];
		}
		cell = (iq[0] & 0x3ff) << 10 | (iq[1] & 0x3ff);
		*w++ = cell;
		*w++ = cell >> 16;
		at = (at + 80 + step) % 80;
	}
	b67_phy_be_table(wl, 0x1000 | B67_BE_TAB_TONE, 0, n, wl->phy_be->est);
}

static int b67_be_txcal_tone_start(struct b67_wl *wl, unsigned int n)
{
	u16 mode;
	int err;

	b67_phy_set(wl, B67_BE_TONE_CTL, 0x0200);
	b67_phy_clear(wl, 0x0471, 0x0001);
	b67_phy_write(wl, B67_BE_TONE_LAST, n - 1);
	b67_phy_write(wl, B67_BE_TONE_LOOPS, 0xffff);
	b67_phy_write(wl, B67_BE_TONE_WAIT, 0x00c8);
	err = b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX);
	if (err)
		return err;
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	b67_phy_clear(wl, B67_BE_TXCAL_CTL, 0xc000);
	udelay(20);
	b67_phy_set(wl, B67_BE_TXCAL_CTL, B67_BE_TXCAL_CTL_TONE);
	err = b67_be_poll(wl, B67_PHY_AX_RFSEQ_STATUS, 0xffff, 0, 10, 1000);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	b67_phy_set(wl, 0x0604, 0x0001);
	b67_phy_set(wl, 0x0804, 0x0001);
	udelay(5);
	return err;
}

static int b67_be_txcal_tone_stop(struct b67_wl *wl)
{
	int err;

	b67_phy_set(wl, 0x016b, 0x0001);
	b67_phy_clear(wl, B67_BE_TXCAL_CTL, B67_BE_TXCAL_CTL_TONE);
	b67_phy_clear(wl, 0x016b, 0x0001);
	err = b67_be_poll(wl, B67_BE_TONE_STATUS, 0xffff, 0, 10, 1000);
	b67_phy_clear(wl, B67_BE_TONE_CTL, 0x0200);
	return err;
}

/* A command with the tone of @step on; what it finds is its next start, too */
static int b67_be_txcal_cmd(struct b67_wl *wl, unsigned int core, u16 cmd,
			    int step, bool refine, s16 *found)
{
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec);
	unsigned int n = 40 << bw, at = 0, len = 2;
	bool fine = cmd == B67_BE_TXCAL_CMD_FINE;
	int err, stop;

	b67_phy_write(wl, B67_BE_TXCAL_LEN, 0x7ba7 + 0x10 * bw +
		      (fine && !refine ? B67_BE_TXCAL_LEN_LONG : 0));
	b67_be_txcal_tone(wl, step, n);
	err = b67_be_txcal_tone_start(wl, n);
	if (!err) {
		b67_phy_write(wl, B67_BE_TXCAL_GAIN, 0x00ff);
		b67_phy_write(wl, B67_BE_TXCAL_CMD, B67_BE_TXCAL_CMD_BUSY |
			      core * B67_BE_TXCAL_CMD_CORE | cmd);
		err = b67_be_poll(wl, B67_BE_TXCAL_CMD, B67_BE_TXCAL_CMD_BUSY,
				  0, B67_BE_TXCAL_US, B67_BE_TXCAL_TRIES);
		if (err)
			b67_phy_write(wl, B67_BE_TXCAL_CMD, 0);
	}
	stop = b67_be_txcal_tone_stop(wl);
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
 * within 8 of the tap that stock wrote for all 32 of them, at 8 chanspecs and
 * the dividers 8, 12 and 24. One further off would disprove it.
 */
static int b67_be_txcal_delay(struct b67_wl *wl, int sum, int squares,
			      s16 *delay)
{
	u16 chanspec = wl->phy_be->chanspec;
	unsigned int div = b67_radio_read(wl, 0x00d0) & 0x003f;
	int freq = (b67_chanspec_2g(chanspec) ? 2407 : 5000) +
		   5 * (chanspec & 0x00ff);
	s64 v;

	if (!div)
		return -EIO;
	v = div_s64((s64)203 * freq * sum,
		    8 * (20 << b67_chanspec_bw(chanspec)) * div * squares);
	if (abs(v) > B67_BE_TXCAL_MAX_DELAY)
		return -EIO;
	*delay = v;
	return 0;
}

static bool b67_be_txcal_plausible(const s16 *iq)
{
	return abs(iq[0]) <= B67_BE_TXCAL_MAX_IQ &&
	       abs(iq[1]) <= B67_BE_TXCAL_MAX_IQ;
}

static int b67_be_txcal_measure(struct b67_wl *wl, unsigned int core,
				int *step, struct b67_be_txcal *res)
{
	static const u16 cmds[] = {
		0x0265, 0x0234,			/* The LO's */
		0x0084, 0x0074, B67_BE_TXCAL_CMD_FINE,
	};
	/* In 4.5 degrees; the inner ones only at 80 MHz */
	static const s8 steps[] = { -12, -6, -3, 3, 6, 12 };
	bool wide = b67_chanspec_bw(wl->phy_be->chanspec) == 2;
	int sum[2] = {}, slope = 0, squares = 0, n = 0, err;
	unsigned int i;
	s16 iq[2], lo;

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		err = b67_be_txcal_cmd(wl, core, cmds[i], *step, false,
				       cmds[i] & 0x0200 ? &lo : iq);
		if (err)
			return err;
	}
	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		if (abs(steps[i]) == 3 && !wide)
			continue;
		*step = steps[i];
		err = b67_be_txcal_cmd(wl, core, B67_BE_TXCAL_CMD_FINE, *step,
				       true, iq);
		if (err)
			return err;
		if (!b67_be_txcal_plausible(iq)) {
			err = -EIO;
			break;
		}
		sum[0] += iq[0];
		sum[1] += iq[1];
		slope += steps[i] / 3 * iq[0];
		squares += steps[i] / 3 * (steps[i] / 3);
		n++;
	}
	if (!err)
		err = b67_be_txcal_delay(wl, slope, squares,
					 &res->delay[core]);
	if (err) {
		dev_warn(&wl->core->dev, "PHY: TX calibration of RF core %u is implausible: I/Q %d %d, slope %d\n",
			 core, iq[0], iq[1], slope);
		return err;
	}
	res->iq[core][0] = DIV_ROUND_CLOSEST(sum[0], n);
	res->iq[core][1] = DIV_ROUND_CLOSEST(sum[1], n);
	res->lo[core] = lo;
	return 0;
}

/*
 * The measurement, before the captured one is loaded: the state that stock has
 * it in after an init. With the MAC suspended, no carrier search and the TX
 * power's loop off. Whatever it does, the PHY is as before it afterwards; the
 * captured values stay in use after a failure. Not at 160 MHz, where the
 * phases of stock's tones are not known.
 */
void b67_phy_be_txcal(struct b67_wl *wl)
{
	static const u16 none[B67_BE_GAINS];
	struct b67_phy_be *be = wl->phy_be;
	struct b67_be_txcal *res = &be->txcal;
	struct b67_be_txcal_saved *old;
	unsigned int core, other;
	ktime_t start = ktime_get();
	u16 gain[B67_BE_GAINS];
	int step = 8, err = 0;

	memset(res, 0, sizeof(*res));
	if (!(b67_modparam_be_cal & B67_BE_CAL_RUN) ||
	    b67_chanspec_bw(be->chanspec) == 3)
		return;
	old = kmalloc(sizeof(*old), GFP_KERNEL);
	if (!old)
		return;
	b67_be_reset_cca(wl);
	b67_be_txcal_begin(wl, old, gain);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++) {
		other = !core;
		if (core) {
			b67_be_txcal_gain(wl, other, none, 0);
			b67_be_txcal_gain(wl, core, gain,
					  B67_BE_TXCAL_BBMULT_VAL);
		} else {
			b67_be_txcal_gain(wl, core, gain,
					  B67_BE_TXCAL_BBMULT_VAL);
			b67_be_txcal_gain(wl, other, none, 0);
		}
		err = b67_be_txcal_measure(wl, core, &step, res);
	}
	b67_be_txcal_end(wl, old);
	kfree(old);
	res->us = ktime_us_delta(ktime_get(), start);
	res->err = err;
	res->ran = true;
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

/* After the captured calibration is loaded: that beside b67's own, or b67's */
void b67_phy_be_txcal_load(struct b67_wl *wl)
{
	struct b67_be_txcal *res = &wl->phy_be->txcal;
	unsigned int core;

	if (!res->ran)
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_txcal_get(wl, core, res->was_iq[core],
				 &res->was_lo[core], &res->was_delay[core]);
	if (res->err)
		return;
	res->used = b67_modparam_be_cal & B67_BE_CAL_USE;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (res->used)
			b67_be_txcal_set(wl, core, res);
		dev_info(&wl->core->dev, "PHY: TX calibration of RF core %u: I/Q %d %d (captured %d %d), LO %04x (%04x), delay %d (%d), %s\n",
			 core, res->iq[core][0], res->iq[core][1],
			 res->was_iq[core][0], res->was_iq[core][1],
			 (u16)res->lo[core], (u16)res->was_lo[core],
			 res->delay[core], res->was_delay[core],
			 res->used ? "used" : "not used");
	}
	if (res->used) {
		b67_phy_rmw(wl, 0x0065, 0x0007, 0x0002);
		b67_phy_clear(wl, 0x0066, 0x0002);
		b67_phy_rmw(wl, 0x0067, 0x000f, 0x000c);
		b67_phy_set(wl, 0x0066, 0x0001);
	}
}

void b67_phy_be_txcal_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_be_txcal *res = &wl->phy_be->txcal;
	unsigned int core;

	if (!res->ran) {
		seq_puts(s, "TX calibration: the captured one\n");
		return;
	}
	seq_printf(s, "TX calibration: %s, end %d, %u us\n",
		   res->used ? "b67's own" : "the captured one", res->err,
		   res->us);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		seq_printf(s, "  RF core %u: I/Q %d %d (captured %d %d), LO %04x (%04x), delay %d (%d)\n",
			   core, res->iq[core][0], res->iq[core][1],
			   res->was_iq[core][0], res->was_iq[core][1],
			   (u16)res->lo[core], (u16)res->was_lo[core],
			   res->delay[core], res->was_delay[core]);
}
