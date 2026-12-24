// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * AX-PHY: the calibration of a chanspec
 *
 * The results are kept, one set a chanspec, until the next init. They are
 * all that a switch back to the chanspec has to write again. A chanspec
 * without results keeps those of the chanspec before.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cordic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "b67.h"
#include "main.h"
#include "phy_ax.h"
#include "qmath.h"
#include "tables_phy_ax.h"
#include "tables_phy_ax_cal.h"

#define B67_PHY_AX_TPC_CORE		0x678	/* Of an RF core */
#define  B67_PHY_AX_TPC_CORE_OFF	0x0004
/*
 * Of B67_PHY_AX_TPC_START_INDEX of an RF core: the start index that the
 * calibration leaves, that of a channel set (B67_PHY_AX_TPC_START_CHANNEL)
 */
#define  B67_PHY_AX_TPC_INDEX_REST	0x0032
/* Of B67_PHY_AX_RFSEQ_TRIGGER */
#define  B67_PHY_AX_RFSEQ_RX2TX		0x0001
#define  B67_PHY_AX_RFSEQ_TX2RX		0x0002
#define  B67_PHY_AX_RFSEQ_UNK_0020	0x0020
/* An estimator of the received signal, runs over a count of samples */
#define B67_PHY_AX_IQEST_CMD		0x270
#define  B67_PHY_AX_IQEST_CMD_START	0x0001	/* Until it has ended */
#define B67_PHY_AX_IQEST_WAIT		0x271
#define  B67_PHY_AX_IQEST_WAIT_VAL	0x0020
#define B67_PHY_AX_IQEST_SAMPS		0x272
/* Of core 0, the high halfword first: I and Q powers, their product */
#define B67_PHY_AX_IQEST_II		0x6c2
#define B67_PHY_AX_IQEST_QQ		0x6c4
#define B67_PHY_AX_IQEST_IQ		0x6c0
#define B67_PHY_AX_IQ_COMP		0x6a0	/* a, then b */
#define B67_PHY_AX_IQ_COMP_MASK		0x03ff

#define B67_PHY_AX_TXCAL_CMD		0x380
#define  B67_PHY_AX_TXCAL_CMD_BUSY	0x8000	/* Set to start it */
#define  B67_PHY_AX_TXCAL_CMD_CORE	0x1000
#define B67_PHY_AX_TXCAL_CTL		0x382
#define  B67_PHY_AX_TXCAL_CTL_TONE	0x8000
/* The sample player: it plays table 0x0e */
#define B67_PHY_AX_SAMP_CTL		0x460
#define  B67_PHY_AX_SAMP_CTL_START	0x0001
#define  B67_PHY_AX_SAMP_CTL_STOP	0x0002
#define  B67_PHY_AX_SAMP_CTL_0200	0x0200
#define B67_PHY_AX_SAMP_LOOPS		0x461
#define B67_PHY_AX_SAMP_WAIT		0x462
#define B67_PHY_AX_SAMP_LAST		0x463	/* Cells, less one */
#define B67_PHY_AX_SAMP_STATUS		0x464
#define  B67_PHY_AX_SAMP_PLAYING	0x0001
#define  B67_PHY_AX_SAMP_TXCAL		0x0002	/* The TX calibration's tone */

#define B67_PHY_AX_TAB_RFSEQ		0x07
#define  B67_PHY_AX_RFSEQ_TXGAIN	0x100	/* and 3 and 6 on, of core 0 */
#define  B67_PHY_AX_RFSEQ_TXGAIN_HI	0x17e	/* 0x10 further of core 1 */
#define  B67_PHY_AX_RFSEQ_TXGAIN_HI_CORE	0x10
#define B67_PHY_AX_TAB_SAMP		0x0e
#define B67_PHY_AX_TAB_TXCAL		0x32
#define  B67_PHY_AX_TXCAL_LADDER_LO	0x000
#define  B67_PHY_AX_TXCAL_LADDER_IQ	0x020
/* Where the commands begin, and where they leave their results */
#define  B67_PHY_AX_TXCAL_START_IQ	0x040
#define  B67_PHY_AX_TXCAL_START_LO	0x043
#define  B67_PHY_AX_TXCAL_START_CORE	0x008
#define  B67_PHY_AX_TXCAL_RES_IQ	0x080
#define  B67_PHY_AX_TXCAL_RES_LO	0x083
#define  B67_PHY_AX_TXCAL_RES_CORE	0x007
/* Each of them twice, and for each RF core */
#define  B67_PHY_AX_TXCAL_IQ		0x060
#define  B67_PHY_AX_TXCAL_LO		0x062
#define  B67_PHY_AX_TXCAL_COPY		0x010
#define  B67_PHY_AX_TXCAL_CORE		0x004
#define  B67_PHY_AX_TXCAL_BBMULT	0x063
#define B67_PHY_AX_TAB_TXGAIN		0x70

#define B67_PHY_AX_TXIQ_GAIN		0x1e	/* of table 0x70 */
#define B67_PHY_AX_TXIQ_BBMULT		0x40
#define B67_PHY_AX_TXIQ_CELLS		20
#define B67_PHY_AX_TXIQ_AMP		250
#define B67_PHY_AX_TXIQ_ROT		(18 << 16)

/* The entries of table 0x70 that the RX IQ loopback takes, and its tone */
#define B67_PHY_AX_RXIQ_GAIN_TOP	0x3c
#define B67_PHY_AX_RXIQ_GAIN_STEP	6
#define B67_PHY_AX_RXIQ_GAIN_LOW	6
/* Deduced: the captured searches go on up to 17699 and stop from 17831 on */
#define B67_PHY_AX_RXIQ_POWER		17783	/* of ii / 2^10 */
#define B67_PHY_AX_RXIQ_AMP		181
#define B67_PHY_AX_RXIQ_ROT_STEP	(18 * (1 << 16) / 4)
#define B67_PHY_AX_RXIQ_SEARCH_SAMPS	0x0400
/*
 * What a row of the receive filter stands for, in 1/100: the slope of the
 * sine of the I/Q angle, in 2^10, per 18 degrees of the tone. Deduced: 1.188
 * to 1.193 give the row of each of the 768 captured measurements
 * (phy/calibration.md 5.6).
 */
#define B67_PHY_AX_RXIQ_FIR_SLOPE	119
/* Entries of table 0x70 once the calibration is over */
#define B67_PHY_AX_TXGAIN_NOMINAL	0x30
#define B67_PHY_AX_TXGAIN_NOMINAL_HIGH	0x40	/* b67_phy_ax_5g_hi() */

#define B67_PHY_AX_IDLE_TSSI_MASK	0x03ff
#define B67_PHY_AX_IDLE_TSSI_SAMPLES	8
#define B67_PHY_AX_FIR_TAPS_LO		11	/* from PHY 0x6a4 */
#define B67_PHY_AX_FIR_TAPS		15	/* the others from PHY 0x7ec */
#define B67_PHY_AX_FIR_MIN		(-1)	/* the first of b67_phy_ax_fir */

/* Polls: the time between the reads, and how long at most */
#define B67_PHY_AX_CAL_RFSEQ_US		10
#define B67_PHY_AX_CAL_RFSEQ_MAX_US	10000
#define B67_PHY_AX_CAL_SAMP_US		10
#define B67_PHY_AX_CAL_SAMP_MAX_US	10000
#define B67_PHY_AX_CAL_TXIQ_US		20
#define B67_PHY_AX_CAL_TXIQ_MAX_US	60000
#define B67_PHY_AX_CAL_IQEST_US		20
#define B67_PHY_AX_CAL_IQEST_MAX_US	40000

/* The last value of its gain pulses */
#define B67_PHY_AX_CAL_GAIN_725		0x0204

#define B67_PHY_AX_MMIO_UNK_ADE		0xade

static int modparam_ax_cal = B67_PHY_AX_CAL_RXIQ_FIR;
module_param_named(ax_cal, modparam_ax_cal, int, 0644);
MODULE_PARM_DESC(ax_cal,
		 "PHY calibration, read at each up: 0 none, 1 write the registers it leaves changed, no results (test), 2 calibrate idle TSSI, 3 TX IQ/LO too, 4 RX IQ too (default)");

static bool modparam_ax_cal_log;
module_param_named(ax_cal_log, modparam_ax_cal_log, bool, 0644);
MODULE_PARM_DESC(ax_cal_log,
		 "Log the results of each PHY calibration that has no error; 0: no (default)");

struct b67_phy_ax_cal_core {
	u16 txiq[2];		/* a and b */
	u16 txlo;
	u16 idle_tssi;
	u16 rxiq[2];		/* a and b */
	s8 fir;			/* row of b67_phy_ax_fir, from its -1 on */
};

struct b67_phy_ax_cal {
	u8 valid;
#define B67_PHY_AX_CAL_TXIQ		BIT(0)	/* with the LO */
#define B67_PHY_AX_CAL_TSSI		BIT(1)	/* idle TSSI */
#define B67_PHY_AX_CAL_RXIQ		BIT(2)	/* with the filter */
	bool by_move;		/* A move's: a move restores them */
	struct b67_phy_ax_cal_core core[B67_PHY_AX_CORES];
};

#define B67_PHY_AX_CAL_SAVES		256
#define B67_PHY_AX_CAL_RADIO		0x8000	/* In the reg of a save */

/* The tone of which measurement, they start and stop it differently */
enum b67_phy_ax_cal_tone {
	B67_PHY_AX_TONE_IDLE_TSSI,	/* With the baseband gain at 0 */
	B67_PHY_AX_TONE_TXIQLO,		/* Played by the TX calibration */
	B67_PHY_AX_TONE_RXIQ,
};

#define B67_PHY_AX_TXGAIN_RF		3
#define B67_PHY_AX_TXGAIN_WORDS		3

/* A TX gain: an entry of table 0x70 as table 0x07 takes it */
struct b67_phy_ax_cal_gain {
	u16 rf[B67_PHY_AX_TXGAIN_RF];
	u16 rf_hi;
	u16 bbmult;
};

/* An estimate of one RF core: the sums of I^2, of Q^2 and of I times Q */
struct b67_phy_ax_cal_iq {
	u32 ii;
	u32 qq;
	s32 iq;
};

/* A calibration, with the MAC suspended */
struct b67_phy_ax_cal_run {
	struct b67_wl *wl;
	u16 chanspec;
	u8 bw;			/* 0: 20 MHz, 1: 40, 2: 80 */
	u8 group;		/* B67_CAL_*, for the op lists */
	bool is_2g;
	int err;		/* The first; what is measured then is void */
	struct b67_phy_ax_cal res;
	u16 rxcal_txiq[B67_PHY_AX_CORES][2];	/* For the RX IQ tones */
	/* The slope that the filter's row is from, in 1/1000, and the row */
	s32 fir_slope[B67_PHY_AX_CORES];
	s32 fir_row[B67_PHY_AX_CORES];
	u16 classctl;
	/* Of the tone that plays */
	enum b67_phy_ax_cal_tone tone;
	bool tone_failed;
	u16 samp_ctl;
	u16 bbmult[B67_PHY_AX_CORES];
	/* The op lists' values */
	unsigned int n_saved;
	struct {
		u16 reg;
		u16 val;
	} saved[B67_PHY_AX_CAL_SAVES];
};

/*
 * The receive filter of 40 and 80 MHz: rows -1, 0 (none), 1, 2 and 3. All are
 * captured (phy/calibration.md 5.6), and no row beyond.
 */
static const u16 b67_phy_ax_fir[][B67_PHY_AX_FIR_TAPS] = {
	{
		0x0000, 0xfff8, 0x0008, 0x0000, 0xfff4, 0x000c, 0x001c, 0x4000,
		0xffe4, 0xfff4, 0x000c,
		0x0000, 0xfff8, 0x0008, 0x0000,
	}, {
		0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x4000,
		0x0000, 0x0000, 0x0000,
		0x0000, 0x0000, 0x0000, 0x0000,
	}, {
		0x0000, 0x0008, 0xfff8, 0x0000, 0x000c, 0xfff4, 0xffe4, 0x4000,
		0x001c, 0x000c, 0xfff4,
		0x0000, 0x0008, 0xfff8, 0x0000,
	}, {
		0xfffc, 0x000c, 0xfff0, 0x0004, 0x0018, 0xffe8, 0xffc4, 0x4000,
		0x003c, 0x0018, 0xffe8,
		0xfffc, 0x0010, 0xfff4, 0x0004,
	}, {
		0xfffc, 0x0014, 0xffe8, 0x0004, 0x0020, 0xffdc, 0xffa8, 0x4000,
		0x0058, 0x0024, 0xffe0,
		0xfffc, 0x0018, 0xffec, 0x0004,
	},
};

/* What else a calibration changes for good, the use of it is not known */
static const struct {
	u16 reg;
	u16 mask;
	u16 val;
} b67_phy_ax_cal_regs[] = {
	{ 0x132c, 0xffff, 0x013a },
	{ 0x132e, 0xffff, 0x0000 },
	{ 0x132f, 0xffff, 0x0000 },
	{ 0x1320, 0x0020, 0x0020 },
	{ 0x025a, 0xffff, 0x0000 },
};

static bool b67_phy_ax_cal_wide(u16 chanspec)
{
	return FIELD_GET(B67_CHANSPEC_BW, chanspec) !=
	       B67_CHANSPEC_BW_20;
}

/* The results of a chanspec, those over 20 MHz after the others */
static struct b67_phy_ax_cal *
b67_phy_ax_cal_of(const struct b67_phy_ax *ax,
		  const struct b67_phy_ax_chanspec *cs)
{
	if (b67_phy_ax_cal_wide(cs->chanspec))
		return &ax->cal[b67_phy_ax_n_chanspecs +
				(cs - b67_phy_ax_wide_chanspecs)];

	return &ax->cal[cs - b67_phy_ax_chanspecs];
}

/* The receive IQ compensation, with its filter or without */
static void b67_phy_ax_rxiq_path(struct b67_wl *wl, bool fir)
{
	b67_phy_rmw(wl, 0x21f, 0x0010, 0x0010);
	b67_phy_ax_rewrite(wl, 0x21f);
	b67_phy_rmw(wl, 0x21e, 0xffff, 0x4000);
	b67_phy_rmw(wl, 0x212, 0xffff, 0x000e);
	b67_phy_rmw(wl, 0x211, 0x0008, fir ? 0x0008 : 0);
	b67_phy_rmw(wl, 0x211, 0x0001, fir ? 0x0001 : 0);
}

static void b67_phy_ax_rxiq_fir(struct b67_wl *wl,
				const struct b67_phy_ax_cal *cal)
{
	const u16 *taps;
	unsigned int c, i;
	u16 reg;

	b67_phy_ax_rxiq_path(wl, true);
	b67_phy_ax_rewrite(wl, 0x212);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_rmw(wl, 0x210, 0xffff, 0);
		b67_phy_rmw(wl, 0x211, 0, 0x0008);
		b67_phy_rmw(wl, 0x211, 0, 0x0001);
		taps = b67_phy_ax_fir[cal->core[c].fir - B67_PHY_AX_FIR_MIN];
		for (i = 0; i < B67_PHY_AX_FIR_TAPS; i++) {
			reg = i < B67_PHY_AX_FIR_TAPS_LO ? 0x6a4 + i :
			      0x7ec + i - B67_PHY_AX_FIR_TAPS_LO;
			b67_phy_write(wl, reg + c * B67_PHY_AX_CORE_STRIDE,
				      taps[i]);
		}
	}
}

/* The RX IQ compensation of each core of @cal, and its FIR filter if @wide */
static void b67_phy_ax_rxiq_comp(struct b67_wl *wl,
				 const struct b67_phy_ax_cal *cal, bool wide)
{
	unsigned int c, i;

	for (c = 0; c < B67_PHY_AX_CORES; c++)
		for (i = 0; i < 2; i++)
			b67_phy_write(wl, B67_PHY_AX_IQ_COMP + i +
				      c * B67_PHY_AX_CORE_STRIDE,
				      cal->core[c].rxiq[i]);
	if (wide)
		b67_phy_ax_rxiq_fir(wl, cal);
}

static void b67_phy_ax_cal_txiq(struct b67_wl *wl, unsigned int c,
				const struct b67_phy_ax_cal_core *core)
{
	u16 offset = c * B67_PHY_AX_TXCAL_CORE;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
				     B67_PHY_AX_TXCAL_IQ + offset, 16, 2,
				     core->txiq);
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
				     B67_PHY_AX_TXCAL_LO + offset, 16, 1,
				     &core->txlo);
		offset += B67_PHY_AX_TXCAL_COPY;
	}
}

static void b67_phy_ax_cal_idle_tssi(struct b67_wl *wl, unsigned int c,
				     const struct b67_phy_ax_cal_core *core)
{
	static const u16 regs[] = { 0x645, 0x64c, 0x6b6 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_rmw(wl, regs[i] + c * B67_PHY_AX_CORE_STRIDE,
			    B67_PHY_AX_IDLE_TSSI_MASK,
			    core->idle_tssi & B67_PHY_AX_IDLE_TSSI_MASK);
}

static void b67_phy_ax_cal_tpc_index(struct b67_wl *wl, unsigned int c)
{
	b67_phy_rmw(wl, B67_PHY_AX_TPC_START + c * B67_PHY_AX_CORE_STRIDE,
		    B67_PHY_AX_TPC_START_INDEX,
		    B67_PHY_AX_TPC_INDEX_REST);
}

/* The results a chanspec has, with the MAC suspended */
static void b67_phy_ax_cal_write(struct b67_wl *wl, u16 chanspec,
				 const struct b67_phy_ax_cal *cal)
{
	unsigned int c;

	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		u16 stride = c * B67_PHY_AX_CORE_STRIDE;

		b67_phy_read(wl, 0x1630 + stride);
		if (cal->valid & B67_PHY_AX_CAL_TXIQ)
			b67_phy_ax_cal_txiq(wl, c, &cal->core[c]);
		b67_phy_ax_cal_tpc_index(wl, c);
		if (cal->valid & B67_PHY_AX_CAL_TSSI)
			b67_phy_ax_cal_idle_tssi(wl, c, &cal->core[c]);
	}
	if (!(cal->valid & B67_PHY_AX_CAL_RXIQ))
		return;
	b67_phy_ax_rxiq_comp(wl, cal, b67_phy_ax_cal_wide(chanspec));
}

static void b67_phy_ax_cal_save(struct b67_phy_ax_cal_run *r, u16 reg, u16 val)
{
	unsigned int i;

	for (i = 0; i < r->n_saved; i++)
		if (r->saved[i].reg == reg)
			break;
	if (WARN_ON(i == ARRAY_SIZE(r->saved)))
		return;
	if (i == r->n_saved)
		r->n_saved++;
	r->saved[i].reg = reg;
	r->saved[i].val = val;
}

static bool b67_phy_ax_cal_saved(const struct b67_phy_ax_cal_run *r, u16 reg,
				 u16 *val)
{
	unsigned int i;

	for (i = 0; i < r->n_saved; i++)
		if (r->saved[i].reg == reg) {
			*val = r->saved[i].val;
			return true;
		}
	return !WARN_ON(true);
}

/* An op list, on RF core c */
static void b67_phy_ax_cal_ops(struct b67_phy_ax_cal_run *r,
			       enum b67_phy_ax_cal_list list, unsigned int c)
{
	const struct b67_phy_ax_cal_ops *l = &b67_phy_ax_cal_lists[list];
	const struct b67_phy_ax_cal_op *op;
	struct b67_wl *wl = r->wl;
	u16 reg, val;

	for (op = l->ops; op < l->ops + l->n; op++) {
		if (!(op->groups & r->group))
			continue;
		reg = op->reg + c * (op->type < B67_CAL_RADIO_SAVE ?
				     B67_PHY_AX_CORE_STRIDE :
				     B67_RADIO_AX_CORE_STRIDE);
		switch (op->type) {
		case B67_CAL_PHY_RD:
		case B67_CAL_PHY_SAVE:
			val = b67_phy_read(wl, reg);
			if (op->type == B67_CAL_PHY_SAVE)
				b67_phy_ax_cal_save(r, reg, val);
			break;
		case B67_CAL_PHY_OLD:
			if (b67_phy_ax_cal_saved(r, reg, &val))
				b67_phy_write(wl, reg, val);
			break;
		case B67_CAL_PHY_WR:
			b67_phy_write(wl, reg, op->val);
			break;
		case B67_CAL_PHY_MOD:
			b67_phy_rmw(wl, reg, op->mask, op->val);
			break;
		case B67_CAL_RADIO_SAVE:
			b67_phy_ax_cal_save(r, reg | B67_PHY_AX_CAL_RADIO,
					    b67_radio_read(wl, reg));
			break;
		case B67_CAL_RADIO_OLD:
			if (b67_phy_ax_cal_saved(r, reg | B67_PHY_AX_CAL_RADIO,
						 &val))
				b67_radio_write(wl, reg, val);
			break;
		case B67_CAL_RADIO_WR:
			b67_radio_write(wl, reg, op->val);
			break;
		case B67_CAL_RADIO_MOD:
			b67_radio_rmw(wl, reg, op->mask, op->val);
			break;
		}
	}
}

/* An op list, on each RF core in turn */
static void b67_phy_ax_cal_ops_cores(struct b67_phy_ax_cal_run *r,
				     enum b67_phy_ax_cal_list list)
{
	unsigned int c;

	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_ops(r, list, c);
}

/* Until no bit of mask is set. The caller goes on to its cleanup. */
static int b67_phy_ax_cal_poll(struct b67_phy_ax_cal_run *r, const char *name,
			       u16 reg, u16 mask, unsigned int sleep_us,
			       unsigned int max_us)
{
	u16 val;
	int err;

	err = read_poll_timeout(b67_phy_read, val, !(val & mask), sleep_us,
				max_us, false, r->wl, reg);
	if (err) {
		dev_err(&r->wl->core->dev, "PHY calibration of chanspec 0x%04x: %s PHY 0x%04x still 0x%04x after %u us\n",
			r->chanspec, name, reg, val, max_us);
		r->err = r->err ?: err;
	}
	return err;
}

/* The 802.11 core's forced clock */
static void b67_phy_ax_cal_fgc(struct b67_wl *wl, bool on)
{
	b67_ioctl_maskset(wl->core, ~BCMN_IOCTL_FGC,
			  on ? BCMN_IOCTL_FGC : 0);
}

static void b67_phy_ax_cal_reset_cca(struct b67_wl *wl)
{
	u16 wep = b67_read16(wl, B67_MMIO_WEPCTL);
	u16 off = wep & ~B67_WEPCTL_UNK_8000;

	b67_phy_ax_cal_fgc(wl, true);
	b67_write16(wl, B67_MMIO_WEPCTL, off | B67_WEPCTL_UNK_0004);
	b67_phy_set(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	b67_phy_clear(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	fsleep(10);
	b67_write16(wl, B67_MMIO_WEPCTL, off);
	b67_phy_ax_cal_fgc(wl, false);
	b67_write16(wl, B67_MMIO_WEPCTL, wep);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_RFSEQ_MODE);
}

/* TX power control */
static void b67_phy_ax_cal_tpc_off(struct b67_wl *wl)
{
	unsigned int c;

	b67_phy_read(wl, B67_PHY_AX_TPC);
	b67_phy_clear(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	b67_phy_read(wl, B67_PHY_AX_TPC);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_set(wl, B67_PHY_AX_TPC_CORE +
			    c * B67_PHY_AX_CORE_STRIDE,
			    B67_PHY_AX_TPC_CORE_OFF);
}

static void b67_phy_ax_cal_tpc_on(struct b67_wl *wl)
{
	unsigned int c;

	b67_phy_set(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_tpc_index(wl, c);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_clear(wl, B67_PHY_AX_TPC_CORE +
			      c * B67_PHY_AX_CORE_STRIDE,
			      B67_PHY_AX_TPC_CORE_OFF);
	b67_phy_read(wl, B67_PHY_AX_TPC);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_rewrite(wl, B67_PHY_AX_TPC_CORE +
				   c * B67_PHY_AX_CORE_STRIDE);
}

/* Carrier search, off from B2 to B8 */
static void b67_phy_ax_cal_carrier(struct b67_phy_ax_cal_run *r, bool on)
{
	u16 val = b67_phy_read(r->wl, B67_PHY_AX_CLASSCTL);
	struct b67_wl *wl = r->wl;

	if (on) {
		val = r->classctl;
	} else {
		r->classctl = val;
		val &= ~B67_PHY_AX_CLASSCTL_OFF;
	}
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, val);
	b67_phy_ax_carrier_regs(wl, on, 0);
}

/* Runs an RF sequence, the table gate held around the command or not */
static void b67_phy_ax_cal_rfseq(struct b67_phy_ax_cal_run *r, u16 cmd,
				 bool gate)
{
	struct b67_wl *wl = r->wl;
	u16 mode, wep;

	b67_phy_read(wl, 0x480);
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	wep = b67_read16(wl, B67_MMIO_WEPCTL);
	b67_phy_ax_cal_fgc(wl, true);
	b67_write16(wl, B67_MMIO_WEPCTL,
		    (wep & ~B67_WEPCTL_UNK_8000) | B67_WEPCTL_UNK_0004);
	if (gate) {
		b67_phy_ax_tbl_lock(wl);
		b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	}
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE,
		    B67_PHY_AX_RFSEQ_MODE_CORES | B67_PHY_AX_RFSEQ_MODE_TROVER);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_TRIGGER, cmd);
	b67_phy_ax_cal_poll(r, "RF sequencer", B67_PHY_AX_RFSEQ_STATUS, 0xffff,
			    B67_PHY_AX_CAL_RFSEQ_US,
			    B67_PHY_AX_CAL_RFSEQ_MAX_US);
	if (gate) {
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE,
			      B67_PHY_AX_TBL_GATE_BIT0);
		b67_phy_ax_tbl_unlock(wl);
	}
	b67_write16(wl, B67_MMIO_WEPCTL, wep);
	b67_phy_ax_cal_fgc(wl, false);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
}

/* RF sequences to transmit and back */
static void b67_phy_ax_cal_rxtx(struct b67_phy_ax_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	u16 old_6d8[B67_PHY_AX_CORES];
	u16 classctl, mode;
	unsigned int c;

	b67_phy_read(wl, 0x160);
	b67_phy_read(wl, B67_PHY_AX_CLASSCTL);
	classctl = b67_phy_read(wl, B67_PHY_AX_CLASSCTL);
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classctl);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	b67_phy_read(wl, B67_PHY_AX_RFSEQ_CORES);
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_ax_cal_reset_cca(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		u16 reg = 0x6d8 + c * B67_PHY_AX_CORE_STRIDE;

		old_6d8[c] = b67_phy_read(wl, reg);
		b67_phy_write(wl, reg, 0xffff);
	}
	fsleep(10);
	b67_phy_ax_rewrite(wl, 0x160);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_RFSEQ_CORES);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_CORES, 0xc000);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0x0003);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_ON);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_write(wl, 0x73e + c * B67_PHY_AX_CORE_STRIDE, 0x1c00);
	b67_phy_set(wl, 0x406, 0x0008);
	b67_phy_ax_rewrite(wl, 0x406);
	b67_phy_ax_cal_rfseq(r, B67_PHY_AX_RFSEQ_RX2TX, false);
	b67_phy_ax_cal_rfseq(r, B67_PHY_AX_RFSEQ_TX2RX, false);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_OLD);
	b67_phy_clear(wl, 0x406, 0x0008);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_OFF);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_CORES, 0x0003);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0xc000);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classctl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_write(wl, 0x6d8 + c * B67_PHY_AX_CORE_STRIDE,
			      old_6d8[c]);
}

static void b67_phy_ax_cal_rf_reset(struct b67_phy_ax_cal_run *r)
{
	b67_phy_ax_cal_ops(r, B67_CAL_RF_RESET, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_RF_RESET_RADIO);
}

/* B2: before the measurements */
static void b67_phy_ax_cal_begin(struct b67_phy_ax_cal_run *r)
{
	struct b67_wl *wl = r->wl;

	b67_phy_ax_cal_tpc_off(wl);
	b67_phy_read(wl, B67_PHY_AX_TXCAL_CTL);
	b67_phy_ax_cal_carrier(r, false);
	b67_phy_read(wl, B67_PHY_AX_RFSEQ_CORES);
	b67_phy_ax_cal_rxtx(r);
	b67_phy_ax_cal_carrier(r, true);
	b67_phy_ax_cal_carrier(r, false);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_cal_tpc_off(wl);
	b67_phy_ax_cal_ops(r, B67_CAL_B2, 0);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_ON);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_B2_RADIO);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_OFF);
	b67_phy_clear(wl, 0x16b, 0x0020);
	b67_phy_ax_cal_carrier(r, true);
	b67_phy_ax_cal_carrier(r, false);
}

/* B8 and the first ops of B9: after them, whether they failed or not */
static void b67_phy_ax_cal_end(struct b67_phy_ax_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	unsigned int c;

	b67_phy_ax_cal_tpc_off(wl);
	b67_phy_ax_cal_rxtx(r);
	b67_phy_ax_cal_ops(r, B67_CAL_B8, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_B8_073E_ON);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		u16 stride = c * B67_RADIO_AX_CORE_STRIDE;

		b67_radio_set(wl, 0x1f5 + stride, 0x0800);
		b67_radio_set(wl, 0x088 + stride, 0x0100);
		b67_phy_ax_cal_rfseq(r, B67_PHY_AX_RFSEQ_RX2TX, true);
		fsleep(10);
		b67_phy_ax_cal_rfseq(r, B67_PHY_AX_RFSEQ_TX2RX, true);
		b67_radio_ax_rewrite(wl, 0x1f5 + stride);
		b67_radio_set(wl, 0x088 + stride, 0x0400);
		b67_radio_set(wl, 0x1f5 + stride, 0x2000);
		b67_radio_set(wl, 0x088 + stride, 0x0002);
	}
	b67_phy_ax_cal_ops_cores(r, B67_CAL_B8_073E_OFF);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_073E_OLD);
	b67_phy_ax_cal_ops(r, B67_CAL_B8_END, 0);
	b67_phy_ax_afe_recal(wl, r->chanspec);
	b67_phy_ax_cal_carrier(r, true);
	b67_phy_ax_cal_rf_reset(r);
	b67_phy_ax_cal_tpc_on(wl);
}

static u16 b67_phy_ax_cal_tbl_read(struct b67_wl *wl, u16 id, u16 offset)
{
	u16 val;

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, id, offset, 16, 1, &val);
	b67_phy_ax_tbl_unlock(wl);
	return val;
}

static u16 b67_phy_ax_cal_bbmult_get(struct b67_wl *wl, unsigned int c)
{
	return b67_phy_ax_cal_tbl_read(wl, B67_PHY_AX_TAB_TXCAL,
				       B67_PHY_AX_TXCAL_BBMULT +
				       c * B67_PHY_AX_TXCAL_CORE);
}

static void b67_phy_ax_cal_bbmult_set(struct b67_wl *wl, unsigned int c,
				      u16 val)
{
	u16 offset = B67_PHY_AX_TXCAL_BBMULT + c * B67_PHY_AX_TXCAL_CORE;

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL, offset, 16, 1, &val);
	b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
			     offset + B67_PHY_AX_TXCAL_COPY, 16, 1, &val);
	b67_phy_ax_tbl_unlock(wl);
}

/* What it gates is not known */
static void b67_phy_ax_cal_rfseq_gate(struct b67_wl *wl, bool on)
{
	static const u16 regs[] = { 0x1632, 0x1653, 0x1832, 0x1853 };
	unsigned int i;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_rmw(wl, regs[i], 0x0001, on ? 0x0001 : 0);
	b67_phy_rmw(wl, 0x175, 0x1000, on ? 0x1000 : 0);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
}

/* Of both cores: the three registers to the pulse's values, then back */
void b67_phy_ax_gain_pulse(struct b67_wl *wl, u16 last)
{
	static const u16 regs[] = { 0x739, 0x73a, 0x725 };
	const u16 vals[ARRAY_SIZE(regs)] = { 0x0081, 0x0088, last };
	u16 old[B67_PHY_AX_CORES][ARRAY_SIZE(regs)];
	unsigned int c, i;

	for (c = 0; c < B67_PHY_AX_CORES; c++)
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			u16 reg = regs[i] + c * B67_PHY_AX_CORE_STRIDE;

			old[c][i] = b67_phy_read(wl, reg);
			b67_phy_write(wl, reg, vals[i]);
		}
	while (c--)
		for (i = ARRAY_SIZE(regs); i--; )
			b67_phy_write(wl, regs[i] + c * B67_PHY_AX_CORE_STRIDE,
				      old[c][i]);
}

/* A sample as the PHY's sample buffers hold it: I and Q, 10 bits each */
static u32 b67_tone_pack10(struct cordic_iq s)
{
	return ((s.i & 0x3ff) << 10) | (s.q & 0x3ff);
}

/* n cells of table 0x0e, theta degrees Q16 apart */
static void b67_phy_ax_cal_tone_cells(struct b67_wl *wl, unsigned int n,
				      int amp, s32 theta)
{
	u32 cells[B67_PHY_AX_TXIQ_CELLS];
	s32 angle = 0, rot, cos_q16, sin_q16;
	struct cordic_iq s;
	unsigned int i;

	for (i = 0; i < n; i++) {
		int a = amp;

		if (angle > 180 << 16)
			angle -= 360 << 16;
		else if (angle < -180 * (1 << 16))
			angle += 360 << 16;
		/* Beyond 90 degrees the opposite angle, of the amplitude negated */
		rot = angle;
		if (angle > 90 << 16) {
			rot = angle - (180 << 16);
			a = -amp;
		} else if (angle < -90 * (1 << 16)) {
			rot = angle + (180 << 16);
			a = -amp;
		}
		b67_cordic_rotate(rot, &cos_q16, &sin_q16);
		s.i = (a * cos_q16 + (1 << 15)) >> 16;
		s.q = (a * sin_q16 + (1 << 15)) >> 16;
		cells[i] = b67_tone_pack10(s);
		angle += theta;
	}
	b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_SAMP, 0, 32, n, cells);
}

/*
 * Play n cells of table 0x0e until b67_phy_ax_cal_tone_stop(), which must
 * follow even if this fails
 */
static int b67_phy_ax_cal_tone_start(struct b67_phy_ax_cal_run *r,
				     enum b67_phy_ax_cal_tone tone,
				     unsigned int n)
{
	struct b67_wl *wl = r->wl;
	unsigned int c;
	u16 mode, ctl;
	int err;

	r->tone = tone;
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		r->bbmult[c] = b67_phy_ax_cal_bbmult_get(wl, c);
	if (tone == B67_PHY_AX_TONE_IDLE_TSSI)
		for (c = 0; c < B67_PHY_AX_CORES; c++)
			b67_phy_ax_cal_bbmult_set(wl, c, 0);
	b67_phy_ax_tbl_lock(wl);
	r->samp_ctl = b67_phy_read(wl, B67_PHY_AX_SAMP_CTL);
	b67_phy_set(wl, B67_PHY_AX_SAMP_CTL, B67_PHY_AX_SAMP_CTL_0200);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_rewrite(wl, 0x471);
	b67_phy_write(wl, B67_PHY_AX_SAMP_LAST, n - 1);
	b67_phy_write(wl, B67_PHY_AX_SAMP_LOOPS, 0xffff);
	b67_phy_write(wl, B67_PHY_AX_SAMP_WAIT, 0x003c);
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	ctl = b67_phy_read(wl, B67_PHY_AX_TXCAL_CTL);
	if (tone == B67_PHY_AX_TONE_TXIQLO && ctl & B67_PHY_AX_TXCAL_CTL_TONE)
		b67_phy_clear(wl, B67_PHY_AX_TXCAL_CTL,
			      B67_PHY_AX_TXCAL_CTL_TONE);
	b67_phy_ax_tbl_lock(wl);
	if (tone == B67_PHY_AX_TONE_TXIQLO)
		b67_phy_set(wl, B67_PHY_AX_TXCAL_CTL,
			    B67_PHY_AX_TXCAL_CTL_TONE);
	else
		b67_phy_set(wl, B67_PHY_AX_SAMP_CTL,
			    B67_PHY_AX_SAMP_CTL_START);
	err = b67_phy_ax_cal_poll(r, "tone start", B67_PHY_AX_RFSEQ_STATUS,
				  0xffff, B67_PHY_AX_CAL_RFSEQ_US,
				  B67_PHY_AX_CAL_RFSEQ_MAX_US);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	r->tone_failed = err;
	return err;
}

static void b67_phy_ax_cal_tone_stop(struct b67_phy_ax_cal_run *r)
{
	struct b67_wl *wl = r->wl;
	unsigned int c;
	u16 status;

	b67_read16(wl, B67_PHY_AX_MMIO_UNK_ADE);
	status = b67_phy_read(wl, B67_PHY_AX_SAMP_STATUS);
	if (r->tone_failed)
		status |= B67_PHY_AX_SAMP_PLAYING;
	if (status & B67_PHY_AX_SAMP_PLAYING) {
		b67_phy_ax_tbl_lock(wl);
		b67_phy_set(wl, B67_PHY_AX_SAMP_CTL, B67_PHY_AX_SAMP_CTL_STOP);
		b67_phy_ax_tbl_unlock(wl);
	}
	if (r->tone_failed || (status & (B67_PHY_AX_SAMP_PLAYING |
					 B67_PHY_AX_SAMP_TXCAL)) ==
			      B67_PHY_AX_SAMP_TXCAL)
		b67_phy_clear(wl, B67_PHY_AX_TXCAL_CTL,
			      B67_PHY_AX_TXCAL_CTL_TONE);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_bbmult_set(wl, c, r->bbmult[c]);
	b67_phy_ax_cal_poll(r, "tone stop", B67_PHY_AX_SAMP_STATUS, 0xffff,
			    B67_PHY_AX_CAL_SAMP_US, B67_PHY_AX_CAL_SAMP_MAX_US);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_rmw(wl, B67_PHY_AX_SAMP_CTL, B67_PHY_AX_SAMP_CTL_0200,
		    r->samp_ctl & B67_PHY_AX_SAMP_CTL_0200);
	b67_phy_ax_tbl_unlock(wl);
	if (r->tone != B67_PHY_AX_TONE_TXIQLO)
		b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_cal_tpc_off(wl);
}

/* The TX gain of an entry of table 0x70 */
static void b67_phy_ax_cal_txgain(struct b67_wl *wl, u16 index,
				  struct b67_phy_ax_cal_gain *gain)
{
	u16 w[B67_PHY_AX_TXGAIN_WORDS];

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, B67_PHY_AX_TAB_TXGAIN, index, 48, 1, w);
	b67_phy_ax_tbl_unlock(wl);
	gain->rf_hi = w[0] >> 8;
	gain->bbmult = w[0] & 0xff;
	gain->rf[0] = (w[1] & 0xff) << 8;
	gain->rf[1] = (w[2] & 0xff) << 8 | w[1] >> 8;
	gain->rf[2] = w[2] >> 8;
}

/* What RF core c transmits with, in table 0x07 */
static void b67_phy_ax_cal_rfgain_get(struct b67_wl *wl, unsigned int c,
				      struct b67_phy_ax_cal_gain *gain)
{
	unsigned int i;

	for (i = 0; i < B67_PHY_AX_TXGAIN_RF; i++)
		gain->rf[i] = b67_phy_ax_cal_tbl_read(wl, B67_PHY_AX_TAB_RFSEQ,
						      B67_PHY_AX_RFSEQ_TXGAIN +
						      3 * i + c);
}

static void b67_phy_ax_cal_rfgain_set(struct b67_wl *wl, unsigned int c,
				      const struct b67_phy_ax_cal_gain *gain)
{
	unsigned int i;

	for (i = 0; i < B67_PHY_AX_TXGAIN_RF; i++)
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_RFSEQ,
				     B67_PHY_AX_RFSEQ_TXGAIN + 3 * i + c, 16,
				     1, &gain->rf[i]);
}

static void b67_phy_ax_cal_gain_set(struct b67_wl *wl, unsigned int c,
				    const struct b67_phy_ax_cal_gain *gain)
{
	b67_phy_ax_cal_rfgain_set(wl, c, gain);
	b67_phy_ax_cal_bbmult_set(wl, c, gain->bbmult);
}

/* The gain of RF core @c into @old, each part before it becomes that of @new */
static void b67_phy_ax_cal_gain_swap(struct b67_wl *wl, unsigned int c,
				     struct b67_phy_ax_cal_gain *old,
				     const struct b67_phy_ax_cal_gain *new)
{
	b67_phy_ax_cal_rfgain_get(wl, c, old);
	b67_phy_ax_cal_rfgain_set(wl, c, new);
	old->bbmult = b67_phy_ax_cal_bbmult_get(wl, c);
	b67_phy_ax_cal_bbmult_set(wl, c, new->bbmult);
}

/* The gain for a TX IQ/LO measurement of one RF core, 0 for the other */
static void b67_phy_ax_cal_txiq_gain(struct b67_wl *wl, unsigned int core,
				     const struct b67_phy_ax_cal_gain *gain)
{
	static const struct b67_phy_ax_cal_gain none;
	struct b67_phy_ax_cal_gain old;
	unsigned int c;

	b67_phy_ax_tbl_lock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_gain_swap(wl, c, &old, c == core ? gain : &none);
	b67_phy_ax_tbl_unlock(wl);
}

static void b67_phy_ax_cal_txiq_ladder(struct b67_wl *wl)
{
	static const u16 ladder[] = {
		0x0100, 0x0200, 0x0300, 0x0500, 0x0800, 0x0b00,
		0x1000, 0x1600, 0x2000, 0x2d00, 0x4000, 0x5a00,
	};
	struct b67_phy_ax_cal_gain gain;
	unsigned int i;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_txgain(wl, 0, &gain);
	for (i = 0; i < ARRAY_SIZE(ladder); i++) {
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
				     B67_PHY_AX_TXCAL_LADDER_LO + i, 16, 1,
				     &ladder[i]);
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
				     B67_PHY_AX_TXCAL_LADDER_IQ + i, 16, 1,
				     &ladder[i]);
	}
	b67_phy_ax_tbl_unlock(wl);
}

static int b67_phy_ax_cal_txiq_cmd(struct b67_phy_ax_cal_run *r, u16 cmd)
{
	struct b67_wl *wl = r->wl;

	b67_phy_write(wl, 0x381, 0x7ba7 + 0x10 * r->bw);
	b67_phy_ax_cal_tpc_off(wl);
	b67_phy_ax_cal_tone_cells(wl, B67_PHY_AX_TXIQ_CELLS,
				  B67_PHY_AX_TXIQ_AMP, B67_PHY_AX_TXIQ_ROT);
	if (!b67_phy_ax_cal_tone_start(r, B67_PHY_AX_TONE_TXIQLO,
				       B67_PHY_AX_TXIQ_CELLS)) {
		b67_phy_write(wl, 0x383, 0x002d);
		b67_phy_write(wl, B67_PHY_AX_TXCAL_CMD,
			      B67_PHY_AX_TXCAL_CMD_BUSY | cmd);
		b67_phy_ax_cal_poll(r, "TX IQ/LO", B67_PHY_AX_TXCAL_CMD,
				    B67_PHY_AX_TXCAL_CMD_BUSY,
				    B67_PHY_AX_CAL_TXIQ_US,
				    B67_PHY_AX_CAL_TXIQ_MAX_US);
	}
	b67_phy_ax_cal_tone_stop(r);
	return r->err;
}

/* The two LO commands, and the three for a and b, of an RF core */
static void b67_phy_ax_cal_txiq_core(struct b67_phy_ax_cal_run *r,
				     unsigned int c, u16 *iq, u16 *lo)
{
	static const struct {
		u16 cmd;
		bool lo;
	} cmds[] = {
		{ 0x265, true }, { 0x234, true },
		{ 0x084, false }, { 0x074, false }, { 0x056, false },
	};
	struct b67_wl *wl = r->wl;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cmds); i++) {
		u16 start = c * B67_PHY_AX_TXCAL_START_CORE;
		u16 res = c * B67_PHY_AX_TXCAL_RES_CORE;
		unsigned int len = cmds[i].lo ? 1 : 2;
		u16 *val = cmds[i].lo ? lo : iq;

		if (b67_phy_ax_cal_txiq_cmd(r, cmds[i].cmd |
					    c * B67_PHY_AX_TXCAL_CMD_CORE))
			return;
		start += cmds[i].lo ? B67_PHY_AX_TXCAL_START_LO :
				      B67_PHY_AX_TXCAL_START_IQ;
		res += cmds[i].lo ? B67_PHY_AX_TXCAL_RES_LO :
				    B67_PHY_AX_TXCAL_RES_IQ;
		b67_phy_ax_tbl_lock(wl);
		b67_axtab_read_bulk_locked(wl, B67_PHY_AX_TAB_TXCAL, res, 16,
					   len, val);
		b67_phy_ax_tbl_unlock(wl);
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL, start, 16, len,
				     val);
	}
}

/* The results of pass 0, and read them back */
static void b67_phy_ax_cal_txiq_load(struct b67_wl *wl,
				     const struct b67_phy_ax_cal *res)
{
	unsigned int c, i, offset;
	u16 val[2];

	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		offset = c * B67_PHY_AX_TXCAL_CORE;
		for (i = 0; i < 2; i++)
			b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
					     B67_PHY_AX_TXCAL_IQ + offset +
					     i * B67_PHY_AX_TXCAL_COPY, 16, 2,
					     res->core[c].txiq);
		for (i = 0; i < 2; i++)
			b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
					     B67_PHY_AX_TXCAL_LO + offset +
					     i * B67_PHY_AX_TXCAL_COPY, 16, 1,
					     &res->core[c].txlo);
	}
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		for (i = 0; i < 2; i++) {
			offset = c * B67_PHY_AX_TXCAL_CORE +
				 i * B67_PHY_AX_TXCAL_COPY;
			b67_phy_ax_tbl_lock(wl);
			b67_axtab_read_bulk_locked(wl, B67_PHY_AX_TAB_TXCAL,
						   B67_PHY_AX_TXCAL_IQ + offset,
						   16, 2, val);
			b67_phy_ax_tbl_unlock(wl);
			b67_phy_ax_cal_tbl_read(wl, B67_PHY_AX_TAB_TXCAL,
						B67_PHY_AX_TXCAL_LO + offset);
		}
		for (i = 2; i < 6; i++)
			b67_radio_read(wl, i + c * B67_RADIO_AX_CORE_STRIDE);
	}
}

/*
 * B3 (pass 0) and B4 (pass 1): TX IQ/LO, with other radio settings in pass 1.
 * The results of pass 0 stay. Those of pass 1 are for the RX IQ measurement,
 * its LO is not used.
 */
static void b67_phy_ax_cal_txiqlo(struct b67_phy_ax_cal_run *r,
				  unsigned int pass)
{
	static const struct {
		u16 offset;
		u16 len;
	} zero[] = {
		{ 0x40, 2 }, { 0x43, 1 }, { 0x44, 1 }, { 0x45, 1 },
		{ 0x48, 2 }, { 0x4b, 1 }, { 0x4c, 1 }, { 0x4d, 1 },
	};
	static const u16 zeros[2];
	struct b67_phy_ax_cal_gain old[B67_PHY_AX_CORES], gain;
	struct b67_wl *wl = r->wl;
	unsigned int c, i;

	b67_phy_ax_tbl_lock(wl);
	for (i = 0; i < 2; i++)
		b67_phy_ax_cal_txgain(wl, B67_PHY_AX_TXIQ_GAIN, &gain);
	b67_phy_ax_tbl_unlock(wl);
	gain.bbmult = B67_PHY_AX_TXIQ_BBMULT;
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_SAVE, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TXIQ_RADIO_SAVE);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_RADIO_1, c);
		if (pass)
			b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_RADIO_2, c);
		b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_RADIO_3, c);
		b67_radio_write(wl, 0x05e + c * B67_RADIO_AX_CORE_STRIDE,
				pass ? 0x0400 : 0x0200);
	}
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_SETUP, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TXIQ_CORE);
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_GATE, 0);
	b67_phy_ax_tbl_lock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_gain_swap(wl, c, &old[c], &gain);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_cal_rfseq_gate(wl, false);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TX_OFF_RADIO);
	b67_phy_ax_cal_fgc(wl, true);
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_SET, 0);
	for (i = 0; i < ARRAY_SIZE(zero); i++)
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL, zero[i].offset,
				     16, zero[i].len, zeros);

	for (c = 0; c < B67_PHY_AX_CORES && !r->err; c++) {
		struct b67_phy_ax_cal_core *res = &r->res.core[c];
		u16 lo;

		b67_phy_ax_cal_txiq_gain(wl, c, &gain);
		b67_phy_ax_cal_txiq_ladder(wl);
		if (pass)
			b67_phy_ax_cal_txiq_core(r, c, r->rxcal_txiq[c], &lo);
		else
			b67_phy_ax_cal_txiq_core(r, c, res->txiq, &res->txlo);
	}
	if (!pass && !r->err)
		b67_phy_ax_cal_txiq_load(wl, &r->res);

	b67_phy_write(wl, B67_PHY_AX_TXCAL_CTL, 0);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_cal_fgc(wl, false);
	b67_phy_ax_cal_rfseq_gate(wl, true);
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_STOP, 0);
	b67_phy_ax_tbl_lock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_gain_set(wl, c, &old[c]);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_clear(wl, 0x1a5, 0x0001);
	b67_phy_clear(wl, 0x1aa, 0x4000);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TXIQ_CORE_OLD);
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_OLD, 0);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TXIQ_RADIO_OLD);
	b67_phy_ax_cal_ops(r, B67_CAL_TXIQ_END, 0);
}

static void b67_phy_ax_cal_txiqlo_run(struct b67_phy_ax_cal_run *r)
{
	b67_phy_ax_cal_reset_cca(r->wl);
	b67_phy_ax_cal_tpc_off(r->wl);
	b67_phy_ax_cal_txiqlo(r, 0);
	if (!r->err)
		b67_phy_ax_cal_txiqlo(r, 1);
	r->res.valid |= B67_PHY_AX_CAL_TXIQ;
}

/* The TSSI of core c with nothing transmitted, the mean of some samples */
static u16 b67_phy_ax_cal_tssi_read(struct b67_wl *wl, unsigned int c)
{
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	unsigned int i, sum = 0;

	for (i = 0; i < B67_PHY_AX_IDLE_TSSI_SAMPLES; i++) {
		b67_phy_read(wl, 0x395);
		b67_phy_set(wl, 0x395, 0x0004);
		b67_phy_read(wl, 0x393);
		b67_phy_write(wl, 0x394, 0x0110 + c);
		b67_phy_write(wl, 0x393, 0x8000);
		b67_phy_set(wl, 0x6b4 + stride, 0x0001);
		fsleep(50);
		b67_phy_clear(wl, 0x6b4 + stride, 0x0001);
		sum += b67_phy_read(wl, 0x648 + stride) &
		       B67_PHY_AX_IDLE_TSSI_MASK;
		b67_phy_clear(wl, 0x395, 0x0004);
	}
	return sum / B67_PHY_AX_IDLE_TSSI_SAMPLES;
}

static void b67_phy_ax_cal_tssi_core(struct b67_phy_ax_cal_run *r,
				     unsigned int core)
{
	struct b67_phy_ax_cal_core *res = &r->res.core[core];
	struct b67_wl *wl = r->wl;
	u16 bbmult[B67_PHY_AX_CORES];
	unsigned int c;

	b67_phy_ax_cal_ops(r, B67_CAL_B5_CORE, 0);
	b67_phy_ax_tbl_lock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		bbmult[c] = b67_phy_ax_cal_bbmult_get(wl, c);
		b67_phy_ax_cal_ops(r, B67_CAL_B5_SAVE, c);
	}
	b67_phy_ax_cal_rfseq_gate(wl, false);
	b67_phy_ax_cal_ops(r, B67_CAL_B5_RADIO_SAVE, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TX_OFF_RADIO);
	b67_phy_ax_cal_reset_cca(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_cal_ops(r, B67_CAL_B5_SET, c);
		b67_phy_ax_cal_bbmult_set(wl, c, 0);
	}
	b67_phy_ax_tbl_unlock(wl);

	b67_phy_ax_cal_tpc_off(wl);
	if (!b67_phy_ax_cal_tone_start(r, B67_PHY_AX_TONE_IDLE_TSSI, 1)) {
		fsleep(100);
		b67_phy_ax_gain_pulse(wl, B67_PHY_AX_CAL_GAIN_725);
		fsleep(100);
		res->idle_tssi = b67_phy_ax_cal_tssi_read(wl, core);
	}
	b67_phy_ax_cal_tone_stop(r);

	b67_phy_ax_cal_rfseq_gate(wl, true);
	b67_phy_ax_cal_ops(r, B67_CAL_B5_RADIO_OLD, 0);
	b67_phy_ax_cal_reset_cca(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_cal_ops(r, B67_CAL_B5_OLD, c);
		b67_phy_ax_cal_bbmult_set(wl, c, bbmult[c]);
	}
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_ops(r, B67_CAL_B5_CORE_END, 0);
	b67_phy_ax_tbl_unlock(wl);
	if (!r->err)
		b67_phy_ax_cal_idle_tssi(wl, core, res);
}

/* B5 */
static void b67_phy_ax_cal_tssi(struct b67_phy_ax_cal_run *r)
{
	unsigned int c;

	b67_phy_ax_cal_ops(r, B67_CAL_B5_START, 0);
	b67_phy_ax_cal_rf_reset(r);
	b67_phy_ax_cal_ops(r, B67_CAL_B5_SETUP, 0);
	for (c = 0; c < B67_PHY_AX_CORES && !r->err; c++)
		b67_phy_ax_cal_tssi_core(r, c);
	b67_phy_ax_cal_ops(r, B67_CAL_B5_END, 0);
	r->res.valid |= B67_PHY_AX_CAL_TSSI;
}

/* A tone of the RX IQ measurement: theta is step times 4.5 degrees */
struct b67_phy_ax_cal_rx_tone {
	s8 step;
	u8 cells;
};

#define B67_PHY_AX_RXIQ_TONES		6

static const struct {
	struct b67_phy_ax_cal_rx_tone tones[B67_PHY_AX_RXIQ_TONES];
	unsigned int n;
	u16 samps;
} b67_phy_ax_cal_rxiq_bw[] = {
	{ { { 4, 20 }, { -4, 20 } }, 2, 0x4000 },
	{ { { 4, 20 }, { -4, 20 }, { 15, 16 }, { -15, 16 } }, 4, 0x3000 },
	{ { { 4, 20 }, { -4, 20 }, { 12, 20 }, { -12, 20 },
	    { 16, 5 }, { -16, 5 } }, 6, 0x3000 },
};

/* The gain of an entry of table 0x70, all of it unlike the TX IQ/LO's */
static void b67_phy_ax_cal_txgain_load(struct b67_wl *wl, unsigned int c,
				       u16 index)
{
	struct b67_phy_ax_cal_gain gain;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_txgain(wl, index, &gain);
	b67_phy_ax_cal_rfgain_set(wl, c, &gain);
	b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_RFSEQ,
			     B67_PHY_AX_RFSEQ_TXGAIN_HI +
			     c * B67_PHY_AX_RFSEQ_TXGAIN_HI_CORE, 16, 1,
			     &gain.rf_hi);
	b67_phy_ax_cal_bbmult_set(wl, c, gain.bbmult);
	b67_phy_ax_tbl_unlock(wl);
}

/*
 * What the receiver of a loopback takes: before the first step of a search,
 * and between two. more_gain is stock's only at 2.4 GHz, for RF core 1.
 */
static void b67_phy_ax_cal_rx_setup(struct b67_phy_ax_cal_run *r,
				    unsigned int c, bool more_gain)
{
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	struct b67_wl *wl = r->wl;
	u16 gain;

	if (more_gain)
		gain = 0x011f;
	else
		gain = r->is_2g ? 0x00df : 0x00de;
	b67_phy_ax_rewrite(wl, 0x1aa);
	b67_phy_set(wl, 0x722 + stride, 0x0002);
	b67_phy_set(wl, 0x722 + stride, 0x0004);
	b67_phy_set(wl, 0x722 + stride, 0x0008);
	b67_phy_write(wl, 0x730 + stride, gain);
	b67_phy_write(wl, 0x734 + stride, r->is_2g ? 0x0001 : 0x0000);
	b67_phy_write(wl, 0x731 + stride, r->is_2g ? 0x0007 : 0x0000);
}

static int b67_phy_ax_cal_iqest_run(struct b67_phy_ax_cal_run *r)
{
	struct b67_wl *wl = r->wl;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AX_IQEST_CMD, B67_PHY_AX_IQEST_CMD_START);
	b67_phy_ax_tbl_unlock(wl);
	return b67_phy_ax_cal_poll(r, "IQ estimator", B67_PHY_AX_IQEST_CMD,
				   B67_PHY_AX_IQEST_CMD_START,
				   B67_PHY_AX_CAL_IQEST_US,
				   B67_PHY_AX_CAL_IQEST_MAX_US);
}

static void b67_phy_ax_cal_iqest_read(struct b67_wl *wl, unsigned int c,
				      struct b67_phy_ax_cal_iq *est)
{
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	u32 hi;

	hi = b67_phy_read(wl, B67_PHY_AX_IQEST_II + 1 + stride);
	est->ii = hi << 16 | b67_phy_read(wl, B67_PHY_AX_IQEST_II + stride);
	hi = b67_phy_read(wl, B67_PHY_AX_IQEST_QQ + 1 + stride);
	est->qq = hi << 16 | b67_phy_read(wl, B67_PHY_AX_IQEST_QQ + stride);
	hi = b67_phy_read(wl, B67_PHY_AX_IQEST_IQ + 1 + stride);
	est->iq = (s32)(hi << 16 |
			b67_phy_read(wl, B67_PHY_AX_IQEST_IQ + stride));
}

static const u16 b67_phy_ax_rx_hold_regs[B67_PHY_AX_RX_HOLD_REGS] = {
	0x720, 0x728, 0x721, 0x729,
};

/*
 * Keep RF core c out of a run of the estimator for the other; 0x729 is written
 * also with no bit to clear
 */
void b67_phy_ax_rx_hold(struct b67_wl *wl, unsigned int c, u16 clear_729,
			u16 *saved)
{
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_rx_hold_regs); i++)
		saved[i] = b67_phy_read(wl, b67_phy_ax_rx_hold_regs[i] +
					stride);
	b67_phy_set(wl, 0x720 + stride, 0x0001);
	b67_phy_ax_rewrite(wl, 0x728 + stride);
	b67_phy_set(wl, 0x721 + stride, 0x0004);
	b67_phy_clear(wl, 0x729 + stride, clear_729);
}

void b67_phy_ax_rx_release(struct b67_wl *wl, unsigned int c,
			   const u16 *saved)
{
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	unsigned int i;

	for (i = ARRAY_SIZE(b67_phy_ax_rx_hold_regs); i--; )
		b67_phy_write(wl, b67_phy_ax_rx_hold_regs[i] + stride,
			      saved[i]);
}

/*
 * Play a tone and estimate both RF cores, over samps samples. With hold one
 * run for each core, the other kept out of it.
 */
static void b67_phy_ax_cal_rx_tone(struct b67_phy_ax_cal_run *r,
				   const struct b67_phy_ax_cal_rx_tone *t,
				   u16 samps, bool hold,
				   struct b67_phy_ax_cal_iq *est)
{
	u16 saved[B67_PHY_AX_RX_HOLD_REGS];
	struct b67_wl *wl = r->wl;
	unsigned int c;
	int err;

	b67_phy_ax_cal_tpc_off(wl);
	b67_phy_ax_cal_tone_cells(wl, t->cells, B67_PHY_AX_RXIQ_AMP,
				  t->step * B67_PHY_AX_RXIQ_ROT_STEP);
	if (b67_phy_ax_cal_tone_start(r, B67_PHY_AX_TONE_RXIQ, t->cells))
		goto out;
	b67_phy_ax_gain_pulse(wl, B67_PHY_AX_CAL_GAIN_725);
	b67_phy_write(wl, B67_PHY_AX_IQEST_SAMPS, samps);
	b67_phy_rmw(wl, B67_PHY_AX_IQEST_WAIT, 0x00ff,
		    B67_PHY_AX_IQEST_WAIT_VAL);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_IQEST_CMD);
	if (!hold) {
		if (b67_phy_ax_cal_iqest_run(r))
			goto out;
		for (c = 0; c < B67_PHY_AX_CORES; c++)
			b67_phy_ax_cal_iqest_read(wl, c, &est[c]);
		goto out;
	}
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_rx_hold(wl, c ^ 1, 0x0002, saved);
		err = b67_phy_ax_cal_iqest_run(r);
		b67_phy_ax_rx_release(wl, c ^ 1, saved);
		if (err)
			goto out;
		b67_phy_read(wl, B67_PHY_AX_IQEST_CMD);
		b67_phy_ax_cal_iqest_read(wl, c, &est[c]);
	}
out:
	b67_phy_ax_cal_tone_stop(r);
}

/*
 * The entry of table 0x70 that RF core c's loopback transmits with: from 0x3c
 * down by 6 to the first that has the receiver's power above the level, and
 * 6 if none has. At 6 and 2.4 GHz the receiver's gain goes up for one more
 * try; no capture shows what 5 GHz does there.
 */
static void b67_phy_ax_cal_rx_search(struct b67_phy_ax_cal_run *r,
				     unsigned int c)
{
	static const struct b67_phy_ax_cal_rx_tone tone = { 4, 20 };
	unsigned int index = B67_PHY_AX_RXIQ_GAIN_TOP;
	struct b67_phy_ax_cal_iq est[B67_PHY_AX_CORES];
	u16 stride = c * B67_PHY_AX_CORE_STRIDE;
	struct b67_wl *wl = r->wl;
	bool more_gain = false;

	b67_phy_read(wl, 0x6dc + stride);
	b67_phy_read(wl, 0x6dc + stride);
	b67_phy_ax_cal_rx_setup(r, c, false);
	for (;;) {
		b67_phy_ax_cal_txgain_load(wl, c, index);
		b67_phy_ax_cal_rx_tone(r, &tone, B67_PHY_AX_RXIQ_SEARCH_SAMPS,
				       false, est);
		if (r->err)
			return;
		if (est[c].ii >> 10 > B67_PHY_AX_RXIQ_POWER || more_gain)
			break;
		if (index > B67_PHY_AX_RXIQ_GAIN_LOW)
			index -= B67_PHY_AX_RXIQ_GAIN_STEP;
		else if (r->is_2g)
			more_gain = true;
		else
			break;
		b67_phy_ax_cal_rx_setup(r, c, more_gain);
	}
	b67_phy_ax_cal_txgain_load(wl, c, B67_PHY_AX_RXIQ_GAIN_TOP);
	b67_phy_ax_cal_txgain_load(wl, c, index);
}

/* @v times 2^@n */
static s64 b67_shift(s64 v, int n)
{
	return n < 0 ? v >> -n : v << n;
}

/*
 * One tone's IQ mismatch in the stock driver's form: the angle in degrees
 * Q16 and the gain ratio 2^10 * sqrt(qq / ii), both from the three
 * estimator accumulators and in its fixed point.
 *
 * sin(angle) = -iq / sqrt(ii * qq) in Q16, the root as the product of the
 * two roots taken on the accumulators brought to 30 bits; cos from
 * 1 - sin^2 in Q30; the angle is the inverse CORDIC of (sin, cos). The
 * gain ratio is sqrt(2^20 + 2^20 * (qq - ii) / ii), the quotient taken on
 * qq - ii brought to 30 bits over ii cut by the same even shift: that cut
 * of the denominator is what the per-tone ratio carries into the rounding
 * of the magnitude, a few hundredths at most, which decided the last
 * handful of coefficients.
 *
 * Sums over 30 bits, of a strong loopback, are brought down to it. A sine
 * over 1 is of no signal, but a bad read can give one: it is taken as 1.
 */
static void b67_iq_mismatch(s32 iq, u32 ii, u32 qq, s32 *angle_out, u32 *mag_out)
{
	int nb_iq = fls(abs((s64)iq)), nb_max = fls(ii | qq), nb;
	s64 num, den, prod, d = (s64)qq - ii;
	s32 sin_q16, half, cos_q16;

	if (nb_max < 31)
		prod = (s64)b67_sqrt_near((u64)qq << (30 - nb_max)) *
		       b67_sqrt_near((u64)ii << (30 - nb_max));
	else
		prod = (s64)b67_sqrt_near(qq >> (nb_max - 30)) *
		       b67_sqrt_near(ii >> (nb_max - 30));
	num = b67_shift(-(s64)iq, 30 - nb_iq);
	if (nb_iq + 16 < nb_max)
		den = prod << (nb_max - nb_iq - 16);
	else
		den = prod >> (nb_iq + 16 - nb_max);
	sin_q16 = den ? b67_div_near(num, den) : 0;
	sin_q16 = clamp(sin_q16, -(1 << 16), 1 << 16);
	half = sin_q16 >> 1;
	cos_q16 = b67_sqrt_near((1 << 30) - (s64)half * half) << 1;
	*angle_out = b67_cordic_vector(sin_q16, cos_q16);

	nb = fls(abs(d));
	nb += nb & 1;
	num = b67_shift(d, 30 - nb);
	den = nb >= 11 ? ii >> (nb - 10) : (u64)ii << (10 - nb);
	*mag_out = den ? b67_sqrt_near(b67_div_near(num, den) +
					      (1 << 20))
		       : 1 << 10;
}

/*
 * The RX I/Q compensation of a mismatch in b67_iq_mismatch()'s form: a is
 * the magnitude times the sine of the angle, b + 2^10 the magnitude times
 * its cosine, each rounded to nearest, and as far as the 10 bits of its
 * register go: over those, its sign would turn.
 */
static void b67_rx_iq_comp_mismatch(s32 angle, u32 mag, s16 *a_out, s16 *b_out)
{
	const s64 max = B67_PHY_AX_IQ_COMP_MASK >> 1;
	s32 cos_q16, sin_q16;

	b67_cordic_rotate(angle, &cos_q16, &sin_q16);
	*a_out = clamp(((s64)mag * sin_q16 + (1 << 15)) >> 16, -max - 1, max);
	*b_out = clamp((((s64)mag * cos_q16 + (1 << 15)) >> 16) - (1 << 10),
		       -max - 1, max);
}

/*
 * The correction of RF core c from the means over the n tones of angle and
 * magnitude, and the filter row (40 and 80 MHz only) from the slope of the
 * sine across the tones: xy is the sum of the step times the sine in 2^20, xx
 * that of the square of the step. A negative slope is a positive row.
 *
 * What stock does at a slope past rows -1 and 3 is not known: none of more
 * than +0.893 and -3.004 was captured. The nearest row is b67's choice.
 */
static void b67_phy_ax_cal_rxiq_solve(struct b67_phy_ax_cal_run *r,
				      unsigned int c, unsigned int n,
				      s32 angle_sum, s64 mag_sum, s64 xy,
				      s32 xx)
{
	struct b67_phy_ax_cal_core *core = &r->res.core[c];
	s16 a, b;

	b67_rx_iq_comp_mismatch(b67_div_near(angle_sum, n),
				b67_div_near(mag_sum, n), &a, &b);
	core->rxiq[0] = a & B67_PHY_AX_IQ_COMP_MASK;
	core->rxiq[1] = b & B67_PHY_AX_IQ_COMP_MASK;
	/* The sine in 2^10, over the four steps of 18 degrees */
	r->fir_slope[c] = b67_div_near(xy * 4 * 1000, (s64)1024 * xx);
	r->fir_row[c] = b67_div_near(-xy * 4 * 100,
				     (s64)1024 * B67_PHY_AX_RXIQ_FIR_SLOPE * xx);
	core->fir = clamp_t(s32, r->fir_row[c], B67_PHY_AX_FIR_MIN,
			    B67_PHY_AX_FIR_MIN +
			    (int)ARRAY_SIZE(b67_phy_ax_fir) - 1);
}

/* The tones, and the correction of the received I and Q from them */
static void b67_phy_ax_cal_rxiq_measure(struct b67_phy_ax_cal_run *r)
{
	struct b67_phy_ax_cal_iq est[B67_PHY_AX_CORES];
	unsigned int n = b67_phy_ax_cal_rxiq_bw[r->bw].n;
	s64 xy[B67_PHY_AX_CORES] = {}, mag[B67_PHY_AX_CORES] = {};
	s32 angle[B67_PHY_AX_CORES] = {};
	unsigned int i, c;
	s32 xx = 0;

	for (i = 0; i < n; i++) {
		const struct b67_phy_ax_cal_rx_tone *t =
			&b67_phy_ax_cal_rxiq_bw[r->bw].tones[i];

		b67_phy_ax_cal_rx_tone(r, t, b67_phy_ax_cal_rxiq_bw[r->bw].samps,
				       !r->is_2g, est);
		if (r->err)
			return;
		xx += t->step * t->step;
		for (c = 0; c < B67_PHY_AX_CORES; c++) {
			s32 tone_angle;
			u32 tone_mag, power;

			b67_iq_mismatch(est[c].iq, est[c].ii, est[c].qq,
					&tone_angle, &tone_mag);
			angle[c] += tone_angle;
			mag[c] += tone_mag;
			power = b67_sqrt_near((u64)est[c].ii * est[c].qq);
			if (power)
				xy[c] += t->step *
					 b67_div_near(-(s64)est[c].iq * (1 << 20),
						      power);
		}
	}
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_phy_ax_cal_rxiq_solve(r, c, n, angle[c], mag[c], xy[c],
					  xx);
}

/*
 * B6 and B7: the AFE step, then RX IQ, from a loopback of the transmitter. The
 * gain of each RF core's loopback first, then the tones.
 */
static void b67_phy_ax_cal_rxiq(struct b67_phy_ax_cal_run *r)
{
	u16 txiq[B67_PHY_AX_CORES][2], bbmult[B67_PHY_AX_CORES], nominal;
	struct b67_phy_ax_cal_gain unused;
	struct b67_wl *wl = r->wl;
	unsigned int c, i;

	b67_phy_ax_afe_recal(wl, r->chanspec);
	b67_phy_ax_cal_reset_cca(wl);
	b67_phy_ax_cal_rfseq_gate(wl, false);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_TX_OFF_RADIO);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		u16 offset = B67_PHY_AX_TXCAL_IQ + c * B67_PHY_AX_TXCAL_CORE;

		b67_phy_ax_tbl_lock(wl);
		b67_axtab_read_bulk_locked(wl, B67_PHY_AX_TAB_TXCAL, offset,
					   16, 2, txiq[c]);
		b67_phy_ax_tbl_unlock(wl);
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL, offset, 16, 2,
				     r->rxcal_txiq[c]);
	}
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_SAVE, 0);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_CORE_SAVE_1, c);
		bbmult[c] = b67_phy_ax_cal_bbmult_get(wl, c);
		b67_phy_ax_cal_rfgain_get(wl, c, &unused);
		b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_CORE_SAVE_2, c);
	}
	b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_SETUP, 0);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_RXIQ_CORE);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_RXIQ_RADIO_SAVE);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_RXIQ_RADIO);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		for (i = 0; i < 2; i++)
			b67_phy_write(wl, B67_PHY_AX_IQ_COMP + i +
				      c * B67_PHY_AX_CORE_STRIDE, 0);
	b67_phy_ax_rxiq_path(wl, false);

	for (c = 0; c < B67_PHY_AX_CORES && !r->err; c++)
		b67_phy_ax_cal_rx_search(r, c);
	if (!r->err)
		b67_phy_ax_cal_rxiq_measure(r);
	if (!r->err) {
		b67_phy_ax_rxiq_comp(wl, &r->res, r->bw);
	}
	b67_phy_ax_cal_rfseq_gate(wl, true);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_radio_clear(wl, 0x088 + c * B67_RADIO_AX_CORE_STRIDE,
				0x0078);
	b67_phy_ax_cal_ops_cores(r, B67_CAL_RXIQ_RADIO_OLD);

	nominal = B67_PHY_AX_TXGAIN_NOMINAL;
	if (b67_phy_ax_5g_hi(r->chanspec))
		nominal = B67_PHY_AX_TXGAIN_NOMINAL_HIGH;
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_OLD, 0);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_ax_cal_rfgain_get(wl, c, &unused);
		b67_phy_ax_cal_txgain_load(wl, c, nominal);
		b67_phy_ax_cal_bbmult_set(wl, c, bbmult[c]);
		b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_CORE_OLD, c);
	}
	b67_phy_ax_cal_ops(r, B67_CAL_RXIQ_END, 0);
	b67_phy_ax_cal_rfseq(r, B67_PHY_AX_RFSEQ_UNK_0020, true);
	b67_phy_ax_tbl_unlock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_TXCAL,
				     B67_PHY_AX_TXCAL_IQ +
				     c * B67_PHY_AX_TXCAL_CORE, 16, 2, txiq[c]);
	b67_phy_ax_cal_reset_cca(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		for (i = 0; i < 2; i++)
			b67_phy_read(wl, B67_PHY_AX_IQ_COMP + i +
				     c * B67_PHY_AX_CORE_STRIDE);
	fsleep(10);
	for (i = 0; i < B67_NOISE_HALVES; i++)
		b67_shm_write16(wl, B67_SHM_SHARED, wl->chip->regs->shm_noise + 2 * i,
				0);
	r->res.valid |= B67_PHY_AX_CAL_RXIQ;
}

/*
 * ax_cal_log: the results and the time taken, in a line. The filter's is its
 * row and the slope in 1/1000, with the row that the slope asks for behind it
 * in brackets if that is another: there is none of it. It is "-" at 20 MHz,
 * which does not use the filter.
 */
static void b67_phy_ax_cal_log(const struct b67_phy_ax_cal_run *r, s64 us)
{
	char buf[192];
	unsigned int c;
	int n = 0;

	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		const struct b67_phy_ax_cal_core *core = &r->res.core[c];

		if (r->res.valid & B67_PHY_AX_CAL_TXIQ)
			n += scnprintf(buf + n, sizeof(buf) - n,
				       " lo%u=%04x iq%u=%04x,%04x",
				       c, core->txlo, c, core->txiq[0],
				       core->txiq[1]);
		n += scnprintf(buf + n, sizeof(buf) - n, " tssi%u=%04x", c,
			       core->idle_tssi);
		if (!(r->res.valid & B67_PHY_AX_CAL_RXIQ))
			continue;
		n += scnprintf(buf + n, sizeof(buf) - n,
			       " rxiq%u=%04x,%04x fir%u=", c, core->rxiq[0],
			       core->rxiq[1], c);
		if (!r->bw) {
			n += scnprintf(buf + n, sizeof(buf) - n, "-");
			continue;
		}
		n += scnprintf(buf + n, sizeof(buf) - n, "%d,%d", core->fir,
			       r->fir_slope[c]);
		if (r->fir_row[c] != core->fir)
			n += scnprintf(buf + n, sizeof(buf) - n, "(%d)",
				       r->fir_row[c]);
	}
	dev_info(&r->wl->core->dev, "PHY calibration results: chanspec=%04x level=%d us=%lld%s\n",
		 r->chanspec, r->wl->ax.cal_level, us, buf);
}

/* The results of the chanspec, or an error and none: whether they are new */
static bool b67_phy_ax_calibrate(struct b67_wl *wl,
				 const struct b67_phy_ax_chanspec *cs)
{
	struct b67_phy_ax *ax = &wl->ax;
	struct b67_phy_ax_cal_run *r;
	ktime_t start = ktime_get();
	bool done;
	s64 us;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return false;
	ax->cal_runs++;
	r->wl = wl;
	r->chanspec = cs->chanspec;
	r->bw = b67_chanspec_bw(cs->chanspec);
	r->is_2g = b67_chanspec_2g(cs->chanspec);
	if (r->is_2g)
		r->group = B67_CAL_2G20 << r->bw;
	else
		r->group = B67_CAL_5G20 << r->bw;

	b67_phy_ax_cal_begin(r);
	if (ax->cal_level >= B67_PHY_AX_CAL_TXIQLO && !r->err)
		b67_phy_ax_cal_txiqlo_run(r);
	if (!r->err)
		b67_phy_ax_cal_tssi(r);
	if (ax->cal_level >= B67_PHY_AX_CAL_RXIQ_FIR && !r->err)
		b67_phy_ax_cal_rxiq(r);
	b67_phy_ax_cal_end(r);
	if (!r->err)
		*b67_phy_ax_cal_of(ax, cs) = r->res;
	us = ktime_us_delta(ktime_get(), start);
	dev_dbg(&wl->core->dev, "PHY calibration of chanspec 0x%04x, level %d: %d, %lld us\n",
		cs->chanspec, ax->cal_level, r->err, us);
	if (!r->err && READ_ONCE(modparam_ax_cal_log))
		b67_phy_ax_cal_log(r, us);
	done = !r->err;
	kfree(r);
	return done;
}

/* Before an init: the level it runs with, and no results */
int b67_phy_ax_cal_start(struct b67_wl *wl)
{
	const unsigned int n = b67_phy_ax_n_chanspecs +
			       b67_phy_ax_n_wide_chanspecs;
	struct device *log_dev = &wl->core->dev;
	struct b67_phy_ax *ax = &wl->ax;
	int level = READ_ONCE(modparam_ax_cal);

	if (level < B67_PHY_AX_CAL_OFF || level > B67_PHY_AX_CAL_MAX) {
		dev_err(log_dev, "ax_cal=%d: from %d to %d\n", level,
			B67_PHY_AX_CAL_OFF, B67_PHY_AX_CAL_MAX);
		return -EINVAL;
	}
	ax->cal_level = level;
	if (!level)
		return 0;
	if (!ax->cal)
		ax->cal = devm_kcalloc(log_dev, n, sizeof(*ax->cal),
				       GFP_KERNEL);
	if (!ax->cal)
		return -ENOMEM;
	memset(ax->cal, 0, n * sizeof(*ax->cal));
	return 0;
}

/*
 * Whether all of the chanspec's results are there, of the level that has all
 * and from this init on. The level is the one the init ran with: a change of
 * ax_cal counts from the next one.
 */
bool b67_phy_ax_cal_done(struct b67_wl *wl, u16 chanspec)
{
	const struct b67_phy_ax_chanspec *cs = b67_phy_ax_find(chanspec);
	const struct b67_phy_ax *ax = &wl->ax;

	if (ax->cal_level < B67_PHY_AX_CAL_MAX || !ax->cal || !cs)
		return false;
	return b67_phy_ax_cal_of(ax, cs)->valid == (B67_PHY_AX_CAL_TXIQ |
						     B67_PHY_AX_CAL_TSSI |
						     B67_PHY_AX_CAL_RXIQ);
}

/* Calibrate, then write what the calibration leaves: whether it has results */
static bool b67_phy_ax_cal_chanspec(struct b67_wl *wl,
				    const struct b67_phy_ax_chanspec *cs)
{
	const struct b67_phy_ax *ax = &wl->ax;
	const struct b67_phy_ax_cal *cal = b67_phy_ax_cal_of(ax, cs);
	bool done = false;
	unsigned int i;

	b67_phy_set(wl, 0x042, 0x8000);
	if (ax->cal_level >= B67_PHY_AX_CAL_IDLE_TSSI)
		done = b67_phy_ax_calibrate(wl, cs);
	b67_phy_ax_rxiq_path(wl, false);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_cal_regs); i++) {
		b67_phy_rmw(wl, b67_phy_ax_cal_regs[i].reg,
			    b67_phy_ax_cal_regs[i].mask,
			    b67_phy_ax_cal_regs[i].val);
		/*
		 * The own colour after 0x1320 and before 0x025a, as stock's
		 * B9t block (calibration.md 5.7, sta-mode.md 6.2 H1.1 [M]):
		 * the reset's at an up, the one in force at a later one; then
		 * the station interface's AP's, if it has one in force, which
		 * takes bit 4 of 0x1320 for this one's bit 5 again
		 */
		if (b67_phy_ax_cal_regs[i].reg == 0x1320)
			b67_phy_ax_bss_color_write(wl);
	}
	b67_phy_ax_cal_write(wl, cs->chanspec, cal);
	return done;
}

/* After the op lists of an init */
void b67_phy_ax_cal_init(struct b67_wl *wl,
			 const struct b67_phy_ax_chanspec *cs)
{
	if (wl->ax.cal_level < B67_PHY_AX_CAL_STORE)
		return;
	b67_phy_ax_cal_chanspec(wl, cs);
	dev_info(&wl->core->dev, "PHY calibration level %d\n",
		 wl->ax.cal_level);
}

/*
 * After the op list of a switch to a chanspec to stay on: one into service,
 * or the way back from the visits of a scan, which have none of this
 * (calibration.md 8). A switch to another bandwidth has the receive IQ
 * compensation off.
 */
void b67_phy_ax_cal_switch(struct b67_wl *wl,
			   const struct b67_phy_ax_chanspec *cs, bool bw_set)
{
	const struct b67_phy_ax *ax = &wl->ax;
	const struct b67_phy_ax_cal *cal;

	if (ax->cal_level < B67_PHY_AX_CAL_STORE)
		return;
	cal = b67_phy_ax_cal_of(ax, cs);
	if (!cal->valid && ax->cal_level >= B67_PHY_AX_CAL_IDLE_TSSI) {
		b67_phy_ax_cal_chanspec(wl, cs);
		return;
	}
	if (bw_set)
		b67_phy_ax_rxiq_path(wl, false);
	if (cal->valid)
		b67_phy_ax_cal_write(wl, cs->chanspec, cal);
}

/*
 * After the op list of the switch that moves a running BSS, as stock's channel
 * switch announcement: the stored results if the calibration of an earlier
 * move since the up took them, written as at the way back from a scan
 * (calibration.md 8), else a calibration. The up's own results do not count.
 * channels.md E3a [M]: of 18 moves, the first visits of two chanspecs and the
 * first move back to the up's calibrated, the 15 others restored; the rule is
 * [I]. Every first move back to the up's chanspec captured calibrated (E3,
 * E3a, and E2's 40 -> 40 session). Four moves back to a move's results
 * calibrated instead (E2, E3), as a change of the temperature may explain
 * (E3 [I]); these restore here. A failed calibration leaves the results there
 * were, and the next move calibrates. Below the levels that calibrate, as any
 * switch.
 */
void b67_phy_ax_cal_move(struct b67_wl *wl,
			 const struct b67_phy_ax_chanspec *cs, bool bw_set)
{
	const struct b67_phy_ax *ax = &wl->ax;

	if (ax->cal_level < B67_PHY_AX_CAL_IDLE_TSSI ||
	    b67_phy_ax_cal_of(ax, cs)->by_move) {
		b67_phy_ax_cal_switch(wl, cs, bw_set);
		return;
	}
	if (b67_phy_ax_cal_chanspec(wl, cs))
		b67_phy_ax_cal_of(ax, cs)->by_move = true;
}
