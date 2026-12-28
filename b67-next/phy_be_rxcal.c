// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's PHY: the calibration of its receiver
 *
 * What the receiver adds of its own: the image of the signal (I/Q), and the
 * image's change over the width (a delay between I and Q). The radio loops the
 * transmitter back into the receiver, the generator of phy_be_cal.c plays a
 * tone, and the PHY sums I * I, Q * Q and I * Q over many samples of it. The
 * two squares are the same and the product is 0 with no image.
 *
 * The sequence is of the captures [T wl0 783552-816000], [T160
 * 59.257253-59.284], and the results are the same as stock's, within 1, when
 * they are computed from the sums that stock read there. What the transmitter
 * adds must not be in the sums: it is measured for this way before
 * (b67_be_txcal_measure_rx()).
 */

#include <linux/ktime.h>
#include <linux/math64.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_be.h"

/* The sums, of a core */
#define B67_BE_RXCAL_CTL		0x0270
#define  B67_BE_RXCAL_CTL_BUSY		0x0001
#define B67_BE_RXCAL_WAIT		0x0271
#define B67_BE_RXCAL_SAMPLES		0x0272
#define B67_BE_RXCAL_IQ			0x068b	/* 36 bits */
#define B67_BE_RXCAL_II			0x06c0	/* 48 bits, both */
#define B67_BE_RXCAL_QQ			0x06c3

/* The correction: the image, and a filter of 19 taps for the delay */
#define B67_BE_RXCAL_A			0x06a0	/* Of the product */
#define B67_BE_RXCAL_B			0x06a1	/* Of the squares */
#define  B67_BE_RXCAL_MASK		0x03ff
#define B67_BE_RXCAL_HALF		9

/* The tone, and the cells of the TX gain's table to try, 0.5 dB apart */
#define B67_BE_RXCAL_AMPLITUDE		181
#define B67_BE_RXCAL_INDEX		92
#define B67_BE_RXCAL_INDEX_STEP		6
/* The least of I * I that will do, over the samples to look for it */
#define B67_BE_RXCAL_LOOK		0x0400
#define B67_BE_RXCAL_ENOUGH		BIT(24)
#define B67_BE_RXCAL_MEASURE		0x3000

/* Beyond these a result is no receiver's: the captures have 40 and 2 */
#define B67_BE_RXCAL_MAX_IQ		256
#define B67_BE_RXCAL_MAX_DELAY		16
#define B67_BE_RXCAL_MAX_SPREAD		32

struct b67_be_rxcal_sums {
	u64 ii, qq;
	s64 iq;
};

/* The PHY's registers that the measurement changes, all put back */
static const u16 b67_be_rxcal_phy[] = {
	0x0228, B67_BE_RXCAL_CTL, B67_BE_RXCAL_WAIT, B67_BE_RXCAL_SAMPLES,
	0x1632, 0x1653, 0x1832, 0x1853, 0x0175, 0x0066, 0x040f, 0x025a, 0x0401,
	0x0117, 0x01a5, 0x01aa, 0x016b, 0x0471, 0x0210, 0x0211, 0x0212, 0x021e,
	0x021f,
};

static const u16 b67_be_rxcal_core[] = {
	0x073e, 0x0720, 0x0721, 0x0722, 0x0723, 0x0728, 0x0729, 0x0730, 0x0731,
	0x0734, 0x0735, 0x0738, 0x0754, 0x0678, 0x0690, B67_BE_RXCAL_A,
	B67_BE_RXCAL_B,
};

/*
 * The last ones are of 2.4 GHz alone: a read of 0x00bc of the 5 GHz radio, which
 * has none, never ends [hw], and the CPU with it
 */
#define B67_BE_RXCAL_RADIOS_2G		2

static const u16 b67_be_rxcal_radio[] = {
	0x00fc, 0x0118, 0x002c, 0x004d, 0x0042, 0x0044, 0x0043, 0x004c, 0x0005,
	0x009f, 0x00c2, 0x00a0, 0x0068, 0x002d, 0x0018, 0x01df, 0x007e, 0x0086,
	0x0072, 0x0076, 0x0073, 0x006f, 0x001b, 0x0087, 0x0074, 0x006a, 0x006e,
	0x006c, 0x01c5, 0x00bc,
};

/* By the band, 2.4 GHz first */
static const struct b67_be_cal_regs b67_be_rxcal_regs[] = {
	{
		.phy = b67_be_rxcal_phy, .phys = ARRAY_SIZE(b67_be_rxcal_phy),
		.core = b67_be_rxcal_core,
		.cores = ARRAY_SIZE(b67_be_rxcal_core),
		.radio = b67_be_rxcal_radio,
		.radios = ARRAY_SIZE(b67_be_rxcal_radio),
	}, {
		.phy = b67_be_rxcal_phy, .phys = ARRAY_SIZE(b67_be_rxcal_phy),
		.core = b67_be_rxcal_core,
		.cores = ARRAY_SIZE(b67_be_rxcal_core),
		.radio = b67_be_rxcal_radio,
		.radios = ARRAY_SIZE(b67_be_rxcal_radio) -
			  B67_BE_RXCAL_RADIOS_2G,
	},
};

static const u16 b67_be_rxcal_common[] = {
	/* The noise's measurement off */
	B67_BE_PM(2),
		0x0228, 0x0001, 0x0000, B67_BE_RXCAL_CTL, 0x0102, 0x0000,
	/* The transmitter's filter off, and the receiver's all in the middle */
	B67_BE_PM(5),
		0x0066, 0x0001, 0x0000, 0x021f, 0x001f, 0x0009,
		0x021e, 0xffff, 0x4000, 0x0212, 0x000f, 0x000e,
		0x0211, 0x0009, 0x0000,
	/* The tone is from its table, not from the template RAM */
	B67_BE_PM(8),
		0x040f, 0x0200, 0x0000, 0x025a, 0x0001, 0x0000,
		0x0401, 0xf00f, 0x000f, 0x0117, 0x0003, 0x0000,
		0x01a5, 0x0001, 0x0000, 0x01aa, 0x6000, 0x0000,
		0x0471, 0x000e, 0x0002, B67_BE_RXCAL_WAIT, 0x3fff, 0x0020,
	B67_BE_END
};

/* The RF sequencer's signals of a core held by overrides, and its gain */
static const u16 b67_be_rxcal_overrides[] = {
	B67_BE_PM(9),
		0x0728, 0x3802, 0x0002, 0x0720, 0x0002, 0x0002,
		0x0738, 0x0c00, 0x0000, 0x0723, 0x0039, 0x0039,
		0x0678, 0x0005, 0x0004, 0x0690, 0x0600, 0x0600,
		0x0722, 0x000e, 0x000e, 0x073e, 0x1835, 0x1800,
		0x0754, 0x0008, 0x0008,
	B67_BE_PW(4),
		0x0730, 0x00df, 0x0734, 0x0000,
		B67_BE_RXCAL_A, 0x0000, B67_BE_RXCAL_B, 0x0000,
	B67_BE_END
};

static const u16 b67_be_rxcal_overrides_5g[] = {
	B67_BE_PM(3),
		0x0729, 0xf773, 0x0332, 0x0721, 0x7775, 0x7775,
		0x0731, 0xffff, 0x0003,
	B67_BE_END
};

static const u16 b67_be_rxcal_overrides_2g[] = {
	B67_BE_PM(3),
		0x0729, 0xfb6b, 0x032a, 0x0721, 0x7b6d, 0x7b6d,
		0x0731, 0xffff, 0x0000,
	B67_BE_END
};

/* The radio's loopback into the receiver, of a core */
static const u16 b67_be_rxcal_loopback[] = {
	B67_BE_RM(15),
		0x002c, 0x00f0, 0x0030, 0x004d, 0x003f, 0x003f,
		0x0042, 0x0103, 0x0003, 0x0044, 0x0200, 0x0000,
		0x007e, 0x0003, 0x0003, 0x0086, 0x0003, 0x0003,
		0x0072, 0x700f, 0x600e, 0x0076, 0xf1f7, 0xf1f7,
		0x0073, 0x1008, 0x0008, 0x006f, 0x0101, 0x0100,
		0x001b, 0x0007, 0x0004, 0x0087, 0xffff, 0x0000,
		0x006a, 0x00a0, 0x0000, 0x006e, 0x0bbf, 0x000e,
		0x006c, 0x0001, 0x0001,
	B67_BE_END
};

static const u16 b67_be_rxcal_loopback_5g[] = {
	B67_BE_RM(11),
		0x0043, 0x00fe, 0x0084, 0x004c, 0x3c07, 0x3c07,
		0x0005, 0x0080, 0x0080, 0x009f, 0x0008, 0x0000,
		0x00c2, 0x0080, 0x0080, 0x00a0, 0x8002, 0x8002,
		0x0068, 0x8000, 0x8000, 0x002d, 0x7e00, 0x0a00,
		0x0018, 0x0020, 0x0020, 0x01df, 0x1080, 0x1080,
		0x0074, 0x4500, 0x0000,
	B67_BE_END
};

static const u16 b67_be_rxcal_loopback_2g[] = {
	/* The last two are of the second core, which stock leaves so otherwise */
	B67_BE_RM(9),
		0x0043, 0x00fe, 0x0094, 0x004c, 0x3c06, 0x3c06,
		0x0074, 0xc500, 0x0000, 0x00bc, 0x0400, 0x0000,
		0x01c5, 0x0f00, 0x0300, 0x0018, 0x0010, 0x0010,
		0x01df, 0x1000, 0x1000, 0x009f, 0x0008, 0x0000,
		0x002d, 0x7e00, 0x0000,
	B67_BE_END
};

static void b67_be_rxcal_begin(struct b67_wl *wl)
{
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec), core;
	bool is_2g = b67_band_2g(wl);

	b67_be_run(wl, b67_be_rxcal_common, 0);
	if (is_2g)
		b67_phy_set(wl, B67_BE_RXCAL_WAIT, 0x4000);
	b67_be_reset_cca(wl);
	b67_be_cal_clocks(wl);
	/* As it is after a reset: at 2.4 GHz only the end of stock's PAPD clears it */
	b67_phy_rmw(wl, 0x0175, 0x0060, 0x0020);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_be_run(wl, b67_be_rxcal_overrides, co);
		b67_be_run(wl, is_2g ? b67_be_rxcal_overrides_2g :
				       b67_be_rxcal_overrides_5g, co);
		b67_phy_rmw(wl, 0x0735 + co, 0x7f01, 5 * bw << 8 | 0x0001);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_be_run(wl, b67_be_rxcal_loopback, co);
		b67_be_run(wl, is_2g ? b67_be_rxcal_loopback_2g :
				       b67_be_rxcal_loopback_5g, co);
	}
}

static u64 b67_be_rxcal_read(struct b67_wl *wl, u16 reg)
{
	return (u64)b67_phy_read(wl, reg + 2) << 32 |
	       (u32)b67_phy_read(wl, reg + 1) << 16 | b67_phy_read(wl, reg);
}

/* The sums of a core; at 5 GHz with the other core's transmitter off [T] */
static int b67_be_rxcal_sum(struct b67_wl *wl, unsigned int core,
			    const u16 *bbmult, u16 samples,
			    struct b67_be_rxcal_sums *sums)
{
	static const struct {
		u16 reg, mask, val;
	} mute[] = {
		{ 0x0720, 0x0001, 0x0001 }, { 0x0728, 0x0001, 0x0000 },
		{ 0x0721, 0x0004, 0x0004 }, { 0x0729, 0x0002, 0x0000 },
	};
	u16 was[ARRAY_SIZE(mute)], other = b67_be_co(!core);
	unsigned int i, n = b67_band_2g(wl) ? 0 : ARRAY_SIZE(mute);
	u16 co = b67_be_co(core);
	int err;

	b67_phy_be_adc_pulse(wl);
	b67_phy_write(wl, B67_BE_RXCAL_SAMPLES, samples);
	for (i = 0; i < n; i++) {
		was[i] = b67_phy_read(wl, mute[i].reg + other);
		b67_phy_write(wl, mute[i].reg + other,
			      (was[i] & ~mute[i].mask) | mute[i].val);
	}
	if (n) {
		b67_be_cal_bbmult(wl, !core, 0);
		udelay(1);
	}
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, B67_BE_RXCAL_CTL, B67_BE_RXCAL_CTL_BUSY);
	b67_phy_ax_tbl_unlock(wl);
	err = b67_be_poll(wl, B67_BE_RXCAL_CTL, B67_BE_RXCAL_CTL_BUSY, 0, 10,
			  1000);
	for (i = n; i--; )
		b67_phy_write(wl, mute[i].reg + other, was[i]);
	if (n)
		b67_be_cal_bbmult(wl, !core, bbmult[!core]);
	if (err)
		return err;
	sums->ii = b67_be_rxcal_read(wl, B67_BE_RXCAL_II + co);
	sums->qq = b67_be_rxcal_read(wl, B67_BE_RXCAL_QQ + co);
	sums->iq = sign_extend64(b67_be_rxcal_read(wl, B67_BE_RXCAL_IQ + co),
				 35);
	return 0;
}

static int b67_be_rxcal_play(struct b67_wl *wl, unsigned int cores,
			     const u16 *bbmult, u16 samples,
			     struct b67_be_rxcal_sums *sums)
{
	unsigned int core;
	int err, stop;

	err = b67_be_cal_tone_start(wl, false);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++)
		if (cores & BIT(core))
			err = b67_be_rxcal_sum(wl, core, bbmult, samples,
					       &sums[core]);
	stop = b67_be_cal_tone_stop(wl, false);
	b67_be_reset_cca(wl);
	return err ?: stop;
}

/* The least of the transmitter's gains that the receiver has enough of */
static int b67_be_rxcal_gain(struct b67_wl *wl, unsigned int core, u16 *bbmult,
			     u8 *index)
{
	struct b67_be_rxcal_sums sums[B67_PHY_AX_CORES];
	u16 gain[B67_BE_GAINS];
	int i, err;

	for (i = B67_BE_RXCAL_INDEX; i >= 0; i -= B67_BE_RXCAL_INDEX_STEP) {
		bbmult[core] = b67_be_cal_gain_cell(wl, i, gain);
		b67_be_cal_gain(wl, core, gain, bbmult[core]);
		err = b67_be_rxcal_play(wl, BIT(core), bbmult,
					B67_BE_RXCAL_LOOK, sums);
		if (err)
			return err;
		*index = i;
		if (sums[core].ii >= B67_BE_RXCAL_ENOUGH)
			return 0;
	}
	dev_warn(&wl->core->dev, "PHY: the receiver of RF core %u does not hear the calibration's tone: %llu\n",
		 core, sums[core].ii);
	return -EIO;
}

/* The image of a tone, in 1/1024: its phase and its amplitude */
static void b67_be_rxcal_image(const struct b67_be_rxcal_sums *sums, int *iq)
{
	u64 a = div64_u64(abs(sums->iq) * 1024 + sums->ii / 2, sums->ii);

	iq[0] = sums->iq < 0 ? a : -a;
	a = div64_u64(sums->qq << 20, sums->ii) - a * a;
	iq[1] = (int)int_sqrt64(a) - 1024;
}

static int b67_be_rxcal_measure(struct b67_wl *wl, const u16 *bbmult,
				struct b67_be_rxcal *res)
{
	/* The tones by width, 4.5 degrees a sample; the same below the middle */
	static const u8 tones[4][5] = {
		{ 4, 14 }, { 4, 15 }, { 4, 12, 16 }, { 4, 6, 8, 12, 16 },
	};
	const u8 *tone = tones[b67_chanspec_bw(wl->phy_be->chanspec)];
	int sum[B67_PHY_AX_CORES][2] = {}, slope[B67_PHY_AX_CORES] = {};
	int low[B67_PHY_AX_CORES][2], high[B67_PHY_AX_CORES][2];
	struct b67_be_rxcal_sums sums[B67_PHY_AX_CORES];
	int squares = 0, n = 0, i, k, step, iq[2], err;
	unsigned int core;

	for (i = 0; i < 2 * ARRAY_SIZE(tones[0]); i++) {
		step = tone[i / 2];
		if (!step)
			break;
		if (i & 1)
			step = -step;
		b67_be_cal_tone(wl, step, B67_BE_RXCAL_AMPLITUDE);
		err = b67_be_rxcal_play(wl, BIT(B67_PHY_AX_CORES) - 1, bbmult,
					B67_BE_RXCAL_MEASURE, sums);
		if (err)
			return err;
		for (core = 0; core < B67_PHY_AX_CORES; core++) {
			if (!sums[core].ii)
				return -EIO;
			b67_be_rxcal_image(&sums[core], iq);
			for (k = 0; k < 2; k++) {
				if (!n || iq[k] < low[core][k])
					low[core][k] = iq[k];
				if (!n || iq[k] > high[core][k])
					high[core][k] = iq[k];
				sum[core][k] += iq[k];
			}
			slope[core] += step * iq[0];
		}
		squares += step * step;
		n++;
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		for (k = 0; k < 2; k++)
			res->iq[core][k] = DIV_ROUND_CLOSEST(sum[core][k], n);
		/* 1024 times the angle of 1/256 of a sample is pi / 10 a step */
		step = DIV_ROUND_CLOSEST(-226 * slope[core], 71 * squares);
		if (low[core][0] < -B67_BE_RXCAL_MAX_IQ ||
		    high[core][0] > B67_BE_RXCAL_MAX_IQ ||
		    low[core][1] < -B67_BE_RXCAL_MAX_IQ ||
		    high[core][1] > B67_BE_RXCAL_MAX_IQ ||
		    high[core][0] - low[core][0] > B67_BE_RXCAL_MAX_SPREAD ||
		    high[core][1] - low[core][1] > B67_BE_RXCAL_MAX_SPREAD ||
		    abs(step) > B67_BE_RXCAL_MAX_DELAY) {
			dev_warn(&wl->core->dev, "PHY: RX calibration of RF core %u is implausible: I/Q %d to %d, %d to %d, delay %d\n",
				 core, low[core][0], high[core][0],
				 low[core][1], high[core][1], step);
			return -EIO;
		}
		res->delay[core] = step;
	}
	return 0;
}

static void b67_be_rxcal_run(struct b67_wl *wl, struct b67_be_rxcal *res)
{
	const struct b67_be_cal_regs *regs =
		&b67_be_rxcal_regs[!b67_band_2g(wl)];
	ktime_t start = ktime_get();
	u16 bbmult[B67_PHY_AX_CORES] = {}, *old;
	u16 cells[B67_PHY_AX_CORES][3];
	unsigned int core;
	int err;

	memset(res, 0, sizeof(*res));
	old = b67_be_cal_save(wl, regs);
	if (!old)
		return;
	err = b67_phy_be_txcal_to_rx(wl, cells, true);
	b67_be_rxcal_begin(wl);
	b67_be_cal_tone(wl, 4, B67_BE_RXCAL_AMPLITUDE);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++)
		err = b67_be_rxcal_gain(wl, core, bbmult, &res->index[core]);
	if (!err)
		err = b67_be_rxcal_measure(wl, bbmult, res);
	b67_be_cal_restore(wl, regs, old);
	b67_phy_be_txcal_to_rx(wl, cells, false);
	if (b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX) && !err)
		err = -EIO;
	b67_be_reset_cca(wl);
	res->us = ktime_us_delta(ktime_get(), start);
	res->err = err;
	res->chanspec = wl->phy_be->chanspec;
	if (err)
		dev_warn(&wl->core->dev, "PHY: no RX calibration of its own (%d): the captured one stays\n",
			 err);
}

/* The register of a tap of the filter, 0 to 18 */
static u16 b67_be_rxcal_tap(unsigned int core, unsigned int i)
{
	return b67_be_co(core) + i +
	       (i < 11 ? 0x06a4 : i < 15 ? 0x07ec - 11 : 0x072a - 15);
}

/* By the distance to the middle, for 1/256 of a sample, in 1/10 of 2^-14 */
static const s16 b67_be_rxcal_taps[B67_BE_RXCAL_HALF] = {
	295, 120, -120, -19, 80, -65, 19, 0, 0,
};

static void b67_be_rxcal_set(struct b67_wl *wl, unsigned int core,
			     const struct b67_be_rxcal *res)
{
	unsigned int i;
	int v;

	b67_phy_rmw(wl, B67_BE_RXCAL_A + b67_be_co(core), B67_BE_RXCAL_MASK,
		    res->iq[core][0] & B67_BE_RXCAL_MASK);
	b67_phy_rmw(wl, B67_BE_RXCAL_B + b67_be_co(core), B67_BE_RXCAL_MASK,
		    res->iq[core][1] & B67_BE_RXCAL_MASK);
	b67_phy_write(wl, b67_be_rxcal_tap(core, B67_BE_RXCAL_HALF), 0x4000);
	for (i = 0; i < B67_BE_RXCAL_HALF; i++) {
		/* As stock has them, in steps of 4 */
		v = 4 * DIV_ROUND_CLOSEST(res->delay[core] *
					  b67_be_rxcal_taps[i], 40);
		b67_phy_write(wl, b67_be_rxcal_tap(core, B67_BE_RXCAL_HALF +
						   1 + i), v);
		b67_phy_write(wl, b67_be_rxcal_tap(core, B67_BE_RXCAL_HALF -
						   1 - i), -v);
	}
}

/*
 * After the captured calibration and the transmitter's own are loaded, which
 * is what stock has by then. As that of the transmitter otherwise.
 */
void b67_phy_be_rxcal(struct b67_wl *wl, enum b67_phy_ax_switch how)
{
	struct b67_be_rxcal *res = &wl->phy_be->rxcal;
	unsigned int core;
	int tap;

	if (!(b67_modparam_be_cal & B67_BE_CAL_RUN) ||
	    how == B67_PHY_AX_SWITCH_VISIT)
		return;
	if (how != B67_PHY_AX_SWITCH_BACK ||
	    res->chanspec != wl->phy_be->chanspec)
		b67_be_rxcal_run(wl, res);
	if (!res->chanspec)
		return;
	res->used = !res->err && b67_modparam_be_cal & B67_BE_CAL_USE;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		res->was_iq[core][0] =
			sign_extend32(b67_phy_read(wl, B67_BE_RXCAL_A + co), 9);
		res->was_iq[core][1] =
			sign_extend32(b67_phy_read(wl, B67_BE_RXCAL_B + co), 9);
		tap = (s16)b67_phy_read(wl, b67_be_rxcal_tap(core,
						B67_BE_RXCAL_HALF + 1));
		res->was_delay[core] =
			DIV_ROUND_CLOSEST(tap * 10, b67_be_rxcal_taps[0]);
	}
	b67_phy_be_rxcal_load(wl);
}

void b67_phy_be_rxcal_load(struct b67_wl *wl)
{
	const struct b67_be_rxcal *res = &wl->phy_be->rxcal;
	unsigned int core;

	if (!res->used || res->chanspec != wl->phy_be->chanspec)
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_rxcal_set(wl, core, res);
}

void b67_phy_be_rxcal_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_be_rxcal *res = &wl->phy_be->rxcal;
	unsigned int core;

	if (!res->chanspec) {
		seq_puts(s, "RX calibration: the captured one\n");
		return;
	}
	seq_printf(s, "RX calibration of 0x%04x: %s, end %d, %u us\n",
		   res->chanspec, res->used ? "b67's own" : "the captured one",
		   res->err, res->us);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		seq_printf(s, "  RF core %u: I/Q %d %d (captured %d %d), delay %d (%d), TX gain %u\n",
			   core, res->iq[core][0], res->iq[core][1],
			   res->was_iq[core][0], res->was_iq[core][1],
			   res->delay[core], res->was_delay[core],
			   res->index[core]);
}
