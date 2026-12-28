// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's PHY while it runs: the noise and the CCA's thresholds that
 * follow it, and the radio's temperature
 *
 * A bit of be_watch for each job. References as in phy_be.c.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/seq_file.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_ax.h"

#define B67_BE_JOB_NOISE		0x1	/* Measure the noise */
#define B67_BE_JOB_CRS			0x2	/* and set the thresholds */
#define B67_BE_JOB_TEMP			0x4	/* Calibrate by the temperature */
#define B67_BE_JOB_DESENSE		0x8	/* Less gain under interference */

static unsigned int b67_modparam_be_watch = B67_BE_JOB_NOISE | B67_BE_JOB_CRS |
					    B67_BE_JOB_TEMP;
module_param_named(be_watch, b67_modparam_be_watch, uint, 0444);
MODULE_PARM_DESC(be_watch,
		 "BCM6764 PHY's periodic jobs: 1 measures the noise, 2 also has the CCA's thresholds follow it, 4 reads the temperature and calibrates anew when it has changed by 25 degrees, 8 lowers the sensitivity under interference (default 7)");

/*
 * Stock's tick [T 1130651-1151995]. At each 10th it reads the temperature, in
 * all captures; for its calibration it looks at that each 120 s, by the state
 * of its driver on a running router. Here it is in between, for the MAC stops
 * for a reading.
 */
#define B67_BE_TICK_MS			1024
#define B67_BE_TEMP_TICKS		30

/* The change of it that has stock calibrate anew, by the same state */
#define B67_BE_TEMP_CAL_MDEG		25000

/*
 * The first tick after an up or a switch: b67_set_chanspec() has the core
 * tuned by then. Stock's first measurement ends within 0.14 s of the end of an
 * init, 7 times in the capture of 2026-12-23 18:29.
 */
#define B67_BE_FIRST_MS			50

/* The next tick after the MAC could not be suspended */
#define B67_BE_STUCK_MS			60000

/**************************************************
 * The noise
 **************************************************/

/*
 * The noise engine: three times that grow with the width, a start bit, and
 * the result of each RF core in 0.25 dBm. Stock starts it and reads it with
 * the MAC enabled [T 1130651-1130668], [T 1131609-1131614].
 */
#define B67_BE_NOISE_CTL		0x0228
#define  B67_BE_NOISE_CTL_START		0x0010
#define  B67_BE_NOISE_CTL_RESET		0x0020
#define  B67_BE_NOISE_CTL_MODE		0x000d
#define  B67_BE_NOISE_CTL_KEEP		0x3e00
#define B67_BE_NOISE_TIME		0x022a
#define B67_BE_NOISE_GAP		0x022b
#define B67_BE_NOISE_WAIT		0x022d
#define B67_BE_NOISE_STATUS		0x0231
#define  B67_BE_NOISE_STATUS_DONE	0x0002
#define B67_BE_NOISE_RESULT		0x3589

/*
 * Measurements of a tick and of a scan's visit, and the pause after which one
 * is there. One that is not is left out and not made up for, as stock does it:
 * its ticks have 5 reads with such ones among them too, which were up to 1.2 %
 * at 5 GHz and 2.8 % at 2.4 GHz. A visit has room for two in the 30 ms before
 * its probe requests.
 */
#define B67_BE_NOISE_RUNS		5
#define B67_BE_NOISE_VISIT_RUNS		2
#define B67_BE_NOISE_MS			10

/*
 * The fixed part of a result: the thresholds step at the results of 3 modulo 4
 * [pmap: both at each value from -392 to -357]
 */
#define B67_BE_NOISE_OFFSET		11

/*
 * The thresholds by the noise behind the initial gain, one entry for a dB
 * from @first on, the first entry's value below it and the last one's above.
 * They, the ring and the steps of b67_be_noise_follow() give what stock wrote
 * in each of 6000 ticks of made-up results from -439 to -281, at 0x1006,
 * 0x1808, 0xd024, 0xd826, 0xe02a and 0xe832 [pmap]; one that moves elsewhere
 * would disprove it.
 */
struct b67_be_curve {
	s8 first;
	u8 n;
	const u8 *v;
};

static const u8 b67_be_crs_20[] = {
	39, 42, 45, 47, 50, 53, 55, 58, 61, 63, 66, 69, 71, 74, 77, 79, 82, 84,
	87, 89,
};

static const u8 b67_be_crs_40[] = {
	42, 44, 47, 50, 52, 55, 58, 60, 63, 66, 68, 71, 74, 76, 79, 81,
};

static const u8 b67_be_crs_80[] = {
	44, 47, 50, 52, 55, 58, 60, 63, 66, 68, 71, 74, 76, 79, 82,
};

static const u8 b67_be_crs_160[] = {
	43, 45, 48, 51, 53, 56, 59, 61, 64, 67, 69, 72, 74, 77, 80,
};

static const u8 b67_be_lesi[] = {
	64, 57, 50, 45, 40, 35, 32, 28, 25, 22, 20, 18, 16, 14, 12, 11, 10, 9,
	8, 7, 6, 5,
};

/* By the band, 2.4 GHz first, and the width */
static const struct b67_be_curve b67_be_crs_curves[2][4] = {
	{
		{ -39, ARRAY_SIZE(b67_be_crs_20), b67_be_crs_20 },
		{ -34, ARRAY_SIZE(b67_be_crs_40), b67_be_crs_40 },
	}, {
		{ -39, ARRAY_SIZE(b67_be_crs_20), b67_be_crs_20 },
		{ -34, ARRAY_SIZE(b67_be_crs_40), b67_be_crs_40 },
		{ -31, ARRAY_SIZE(b67_be_crs_80), b67_be_crs_80 },
		{ -28, ARRAY_SIZE(b67_be_crs_160), b67_be_crs_160 },
	},
};

static const struct b67_be_curve b67_be_lesi_curves[2][4] = {
	{
		{ -43, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
		{ -40, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
	}, {
		{ -43, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
		{ -37, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
		{ -34, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
		{ -30, ARRAY_SIZE(b67_be_lesi), b67_be_lesi },
	},
};

/* The registers of the thresholds, those of 5 GHz after the common ones */
static const u16 b67_be_crs_regs[] = {
	0x0324, 0x0330, 0x0321, 0x032d,
	0x0327, 0x0333, 0x032a, 0x0336, 0x134c, 0x1340, 0x134f, 0x1343, 0x1352,
	0x1346, 0x1355, 0x1349,
};

/* Of an RF core: what it has above the threshold, in both bytes */
static const u16 b67_be_crs_core_regs[] = {
	0x0710, 0x0712, 0x0711, 0x0713,
	0x1611, 0x1612, 0x1613, 0x1614,
};

static const u16 b67_be_lesi_regs[] = {
	0x1640, 0x1646, 0x164a,
	0x1647, 0x1648, 0x1649, 0x164b, 0x164c,
};

static u8 b67_be_curve(const struct b67_be_curve *c, int noise)
{
	return c->v[clamp(noise - c->first, 0, c->n - 1)];
}

static void b67_be_noise_start(struct b67_wl *wl)
{
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec);
	u16 ctl;

	b67_phy_set(wl, B67_BE_NOISE_CTL, B67_BE_NOISE_CTL_RESET);
	ctl = b67_phy_read(wl, B67_BE_NOISE_CTL) & B67_BE_NOISE_CTL_KEEP;
	b67_phy_write(wl, B67_BE_NOISE_CTL, ctl | B67_BE_NOISE_CTL_MODE);
	b67_phy_write(wl, B67_BE_NOISE_WAIT, 500 << bw);
	b67_phy_write(wl, B67_BE_NOISE_TIME, 400 << bw);
	b67_phy_write(wl, B67_BE_NOISE_GAP, min(40 << bw, 255));
	b67_phy_set(wl, B67_BE_NOISE_CTL, B67_BE_NOISE_CTL_START);
}

/* The noise of each RF core, in dBm */
static bool b67_be_noise_read(struct b67_wl *wl, s8 *noise)
{
	unsigned int core;
	int v;

	if (!(b67_phy_read(wl, B67_BE_NOISE_STATUS) & B67_BE_NOISE_STATUS_DONE))
		return false;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		v = (s16)b67_phy_read(wl, B67_BE_NOISE_RESULT +
				      core * B67_PHY_AX_CORE_STRIDE);
		noise[core] = clamp((v - B67_BE_NOISE_OFFSET) >> 2, -127, 0);
	}
	return true;
}

/*
 * The receiver's thresholds under interference take over from the noise's:
 * then only those of the LESI detector follow the noise [T 1162309], [pmap]
 */
static void b67_be_lesi_thresholds(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	bool is_5g = !b67_chanspec_2g(be->chanspec);
	const struct b67_be_curve *lesi =
		&b67_be_lesi_curves[is_5g][b67_chanspec_bw(be->chanspec)];
	unsigned int n = is_5g ? ARRAY_SIZE(b67_be_lesi_regs) : 3, core, i;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < n; i++)
			b67_phy_rmw(wl, b67_be_lesi_regs[i] +
				    core * B67_PHY_AX_CORE_STRIDE, 0x00ff,
				    b67_be_curve(lesi, be->level[core]));
}

static void b67_be_thresholds(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	bool is_5g = !b67_chanspec_2g(be->chanspec);
	unsigned int bw = b67_chanspec_bw(be->chanspec), core, i, n;
	const struct b67_be_curve *crs = &b67_be_crs_curves[is_5g][bw];
	u8 low, over;

	low = b67_be_curve(crs, min(be->level[0], be->level[1]));
	n = is_5g ? ARRAY_SIZE(b67_be_crs_regs) : 4;
	for (i = 0; i < n; i++)
		b67_phy_rmw(wl, b67_be_crs_regs[i], 0x00ff, low);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		over = b67_be_curve(crs, be->level[core]) - low;
		n = is_5g ? ARRAY_SIZE(b67_be_crs_core_regs) : 4;
		for (i = 0; i < n; i++)
			b67_phy_write(wl, b67_be_crs_core_regs[i] +
				      core * B67_PHY_AX_CORE_STRIDE,
				      over << 8 | over);
	}
	b67_be_lesi_thresholds(wl);
	be->crs = low;
}

/* The mean of the 4 lowest of the last 8, towards 0 */
static int b67_be_quiet(const struct b67_phy_be *be, unsigned int core)
{
	unsigned int n = min_t(unsigned int, be->ring_n, B67_BE_NOISE_RING);
	unsigned int taken = 0, i, k, best;
	int sum = 0;

	for (k = 0; k < min(n, 4U); k++) {
		best = n;
		for (i = 0; i < n; i++)
			if (!(taken & BIT(i)) &&
			    (best == n ||
			     be->ring[core][i] < be->ring[core][best]))
				best = i;
		taken |= BIT(best);
		sum += be->ring[core][best];
	}
	return sum / (int)min(n, 4U);
}

/*
 * The MAC suspended for a job. One that does not stop is the watch's to
 * restart: it is let on, and the next tick is that of the restart, or a minute
 * away, as each try takes B67_SUSPEND_TIMEOUT_US and a line of the log.
 */
static bool b67_be_watch_suspend(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;

	if (!b67_mac_suspend(wl))
		return true;
	b67_mac_resume(wl);
	be->watch_errs++;
	be->due = jiffies + msecs_to_jiffies(B67_BE_STUCK_MS);
	return false;
}

/*
 * A tick's quietest measurement, the one with the least sum of the cores,
 * goes in; the thresholds move when a core's level is 2 dB or more from the
 * one it last moved them at. The level is the noise behind the initial gain,
 * 64 dB at 2.4 GHz and 65 dB at 5 GHz, 1 dB less from 80 MHz on.
 */
static void b67_be_noise_follow(struct b67_wl *wl, const s8 *noise)
{
	struct b67_phy_be *be = wl->phy_be;
	int gain = b67_chanspec_2g(be->chanspec) ? 64 : 65;
	int level[B67_PHY_AX_CORES];
	bool first = !be->ring_n, moved[B67_PHY_AX_CORES], move = false;
	unsigned int core;

	if (b67_chanspec_bw(be->chanspec) >= 2)
		gain--;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		be->ring[core][be->ring_n % B67_BE_NOISE_RING] =
			min(noise[core] + gain, -1);
	/* It counts on from 8 to 15: more is not needed to tell them apart */
	if (++be->ring_n == 2 * B67_BE_NOISE_RING)
		be->ring_n = B67_BE_NOISE_RING;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		level[core] = b67_be_quiet(be, core);
		moved[core] = first || abs(level[core] - be->ref[core]) >= 2;
		move |= moved[core];
	}
	if (!move || !(b67_modparam_be_watch & B67_BE_JOB_CRS))
		return;
	if (!b67_be_watch_suspend(wl))
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		be->level[core] = level[core];
		if (moved[core])
			be->ref[core] = level[core];
	}
	if (be->desense.level)
		b67_be_lesi_thresholds(wl);
	else
		b67_be_thresholds(wl);
	b67_mac_resume(wl);
	be->crs_moves++;
}

/* Whether the jobs run: up, on a chanspec, not away for a scan */
static bool b67_be_watch_ready(struct b67_wl *wl)
{
	return wl->up && wl->tuned && wl->phy_be->chanspec && !wl->visit &&
	       !READ_ONCE(wl->scan);
}

/* The mean of the RF cores, for the channel's survey */
static void b67_be_noise_survey(struct b67_wl *wl, const s8 *noise)
{
	b67_survey_noise(wl, (noise[0] + noise[1]) * 100 / B67_PHY_AX_CORES);
}

/*
 * The next step of a tick's measurements, or of a scan's visit: the one that
 * runs is read, and another started. Returns the ms until the step after it,
 * or 0 at the end. The survey has the quietest one of a tick, as the thresholds
 * do. A visit has them for the survey alone, and each of them, as one of an
 * active scan can be over before the last.
 */
static unsigned int b67_be_noise_step(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	unsigned int runs = wl->visit ? B67_BE_NOISE_VISIT_RUNS :
					B67_BE_NOISE_RUNS;
	s8 noise[B67_PHY_AX_CORES];

	if (!be->run) {
		be->noise_any = false;
	} else if (!b67_be_noise_read(wl, noise)) {
		be->noise_misses++;
	} else {
		be->noise_runs++;
		if (!be->noise_any ||
		    noise[0] + noise[1] < be->best[0] + be->best[1])
			memcpy(be->best, noise, sizeof(be->best));
		be->noise_any = true;
		if (wl->visit)
			b67_be_noise_survey(wl, noise);
	}
	if (be->run < runs) {
		be->run++;
		b67_be_noise_start(wl);
		return B67_BE_NOISE_MS;
	}
	be->run = 0;
	if (!be->noise_any || wl->visit)
		return 0;
	b67_be_noise_survey(wl, be->best);
	if (b67_be_watch_ready(wl)) {
		memcpy(be->noise, be->best, sizeof(be->noise));
		b67_be_noise_follow(wl, be->best);
	}
	return 0;
}

/**************************************************
 * Desense
 **************************************************/

/*
 * The microcode's counts of false carriers and of bad PLCPs, of all PHY types
 * and of CCK. 400 of the first in a tick and 200 of the second move the level
 * the same, and not at 2.4 GHz if the CCK ones move as much [pmap]. Those of
 * CCK stayed at 0 in all captures, so stock's own level for CCK is left out.
 */
#define B67_BE_SHM_GLITCH		0x010e
#define B67_BE_SHM_BADPLCP		0x010c
#define B67_BE_SHM_GLITCH_CCK		0x0158
#define B67_BE_SHM_BADPLCP_CCK		0x015e

/*
 * Counts of a tick above which the level rises, and above which it falls more
 * slowly [pmap: 99, 100, 101, 299, 300, 301 and others]
 */
#define B67_BE_DESENSE_COUNTS		300
#define B67_BE_DESENSE_COUNTS_FEW	99
#define B67_BE_DESENSE_COUNTS_START	100

/*
 * The levels, in dB: up to the first the LESI detector is on; the last is
 * the end, and also what the weakest station's signal allows: 80 dB above
 * it and the first [pmap: stations at -43, -60, -70, -78 and -90 dBm; the
 * highest level was 44, so 48 is not shown]
 */
#define B67_BE_DESENSE_LESI		7
#define B67_BE_DESENSE_MAX		48
#define B67_BE_DESENSE_SIGNAL		80

static const u16 b67_be_gain_regs[] = {
	0x1674, 0x1675, 0x1676, 0x1677, 0x17d9, 0x17da, 0x17db, 0x17dc,
};

static const u16 b67_be_lesi_gain_regs[B67_BE_LESI_GAINS] = {
	0x1144, 0x1145, 0x1146, 0x1147, 0x1148, 0x1149, 0x114a, 0x114b, 0x114c,
	0x1244, 0x1245, 0x1246, 0x1247,
};

/* The threshold of a level: 2.75 for a dB, from level 8 on */
static int b67_be_desense_crs(int level)
{
	if (level < 8)
		return 0;
	return min(56 + DIV_ROUND_UP(11 * (level - 8), 4), 150);
}

/*
 * A level's registers, with the MAC suspended [T 1143524-1144781]. At the
 * levels 0 to 44 they are as stock's [pmap]; the LESI detector's gains
 * stay as they are from B67_BE_DESENSE_LESI on, where it is off.
 */
static void b67_be_desense_apply(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	bool is_5g = !b67_chanspec_2g(be->chanspec);
	int level = be->desense.level, low, high, i;
	const struct b67_be_curve *crs =
		&b67_be_crs_curves[is_5g][b67_chanspec_bw(be->chanspec)];
	unsigned int core, n;
	u16 add;

	b67_phy_write(wl, 0x02d1, level ? 0x2222 : 0x2024);
	b67_phy_write(wl, 0x02d2, level ? 0x2222 : 0x2224);
	n = is_5g ? ARRAY_SIZE(b67_be_gain_regs) : 4;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < n; i++)
			b67_phy_write(wl, b67_be_gain_regs[i] +
				      core * B67_PHY_AX_CORE_STRIDE,
				      level ? 0x5f62 : 0x454b);

	b67_phy_rmw(wl, 0x1140, 0x0003,
		    level < B67_BE_DESENSE_LESI ? 0x0003 : 0);
	if (level < B67_BE_DESENSE_LESI) {
		add = level * 0x1010 + (be->desense.half ? 0x0808 : 0);
		for (i = 0; i < B67_BE_LESI_GAINS; i++)
			b67_phy_write(wl, b67_be_lesi_gain_regs[i],
				      be->lesi_gain[i] + add);
	}

	/* Of the noisier core, or the init's before the first measurement */
	low = be->crs ? b67_be_curve(crs, max(be->level[0], be->level[1])) :
			be->crs_init;
	low = max3(low, 54, b67_be_desense_crs(level));
	high = clamp(b67_be_desense_crs(level - 19), 54, 70);
	n = is_5g ? ARRAY_SIZE(b67_be_crs_regs) : 4;
	for (i = 0; i < n; i++)
		b67_phy_write(wl, b67_be_crs_regs[i], high << 8 | low);
	n = is_5g ? ARRAY_SIZE(b67_be_crs_core_regs) : 4;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < n; i++)
			b67_phy_write(wl, b67_be_crs_core_regs[i] +
				      core * B67_PHY_AX_CORE_STRIDE, 0);
}

/*
 * What an init leaves, which the levels add to: at the end of an init. Stock's
 * first step came three ticks after its first one there [T 1143524].
 */
void b67_phy_be_desense_reset(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	unsigned int i;

	memset(&be->desense, 0, sizeof(be->desense));
	be->desense.skip = 2;
	for (i = 0; i < ARRAY_SIZE(be->desense.ring); i++)
		be->desense.ring[i] = B67_BE_DESENSE_COUNTS_START;
	for (i = 0; i < B67_BE_LESI_GAINS; i++)
		be->lesi_gain[i] = b67_phy_read(wl, b67_be_lesi_gain_regs[i]);
	be->crs_init = (b67_phy_read(wl, b67_be_crs_regs[0]) & 0x00ff) +
		       (b67_phy_read(wl, b67_be_crs_core_regs[0]) & 0x00ff);
}

/*
 * The mean of the two highest counts of the last 4 ticks against the limit:
 * above it, half the way to the last level that was too high, or 4 dB more
 * than ever; below it for some ticks, half the way to the last one that was
 * too low, or 2 dB less. While the LESI detector is on, a step down is 1 dB and
 * a half one. So stock moved in each of 7626 ticks of made-up counts at 0x1006,
 * 0xe02a and 0xd826 [pmap], but for those in which the counter of false
 * carriers wraps: it takes the count of the tick before then.
 */
static bool b67_be_desense_step(struct b67_be_desense *d, u32 count, int limit)
{
	int level = d->level, next = level;
	bool lesi = level <= B67_BE_DESENSE_LESI, half = d->half;
	unsigned int first = 0, second = 0, i, need;

	if (d->skip) {
		d->skip--;
		return false;
	}
	d->ring[d->pos] = count;
	d->pos = (d->pos + 1) % ARRAY_SIZE(d->ring);
	for (i = 0; i < ARRAY_SIZE(d->ring); i++) {
		if (d->ring[i] > first) {
			second = first;
			first = d->ring[i];
		} else {
			second = max(second, d->ring[i]);
		}
	}
	count = (first + second) / 2;

	if (count > B67_BE_DESENSE_COUNTS) {
		if (level > d->high)
			next = level + 4;
		else
			next = max((d->high + level) / 2,
				   level + (lesi ? 2 : 1));
		half &= lesi;
		d->low = level;
		d->ticks = 1;
	} else {
		need = level - d->low == 1 ? 12 :
		       count > B67_BE_DESENSE_COUNTS_FEW ? 8 : 4;
		if (lesi)
			need *= 2;
		if (d->ticks <= need) {
			d->ticks++;
		} else {
			if (!lesi) {
				next = level <= d->low ? level - 2 :
				       min((level + d->low) / 2, level - 1);
				half = false;
			} else if (half || !level) {
				half = false;
			} else {
				next = level - 1;
				half = true;
			}
			d->high = level;
			d->ticks = 1;
		}
	}
	next = min3(next, B67_BE_DESENSE_MAX, limit);
	if (next == level && half == d->half)
		return false;
	d->level = next;
	d->half = half;
	for (i = 0; i < ARRAY_SIZE(d->ring); i++)
		d->ring[i] = B67_BE_DESENSE_COUNTS_START;
	d->skip = 1;
	return true;
}

/*
 * The level that the weakest station allows. Without one it is
 * B67_BE_DESENSE_LESI, as stock's: 100 s there with 700 to 4400 false carriers
 * a tick, and up to 32 from the join of a station on [T 1143524 to the end].
 * After the last station it is back there in one step, to hear one far away.
 */
static int b67_be_desense_limit(struct b67_wl *wl)
{
	int weakest = b67_stas_weakest_signal(wl);

	if (!weakest)
		return B67_BE_DESENSE_LESI;
	return B67_BE_DESENSE_LESI + max(weakest + B67_BE_DESENSE_SIGNAL, 0);
}

/* The count is taken without the job too: for the debugfs file */
static void b67_be_desense_tick(struct b67_wl *wl)
{
	static const u16 shm[B67_BE_COUNTERS] = {
		B67_BE_SHM_GLITCH, B67_BE_SHM_BADPLCP,
		B67_BE_SHM_GLITCH_CCK, B67_BE_SHM_BADPLCP_CCK,
	};
	struct b67_phy_be *be = wl->phy_be;
	struct b67_be_desense *d = &be->desense;
	u16 now, delta[B67_BE_COUNTERS];
	bool based = d->based;
	unsigned int i;
	int count;

	for (i = 0; i < B67_BE_COUNTERS; i++) {
		now = b67_shm_read16(wl, B67_SHM_SHARED, shm[i]);
		delta[i] = now - d->last[i];
		d->last[i] = now;
	}
	d->based = true;
	if (!based)
		return;
	count = delta[0] + 2 * delta[1];
	if (b67_chanspec_2g(be->chanspec))
		count -= delta[2] + 2 * delta[3];
	d->count = max(count, 0);
	d->count_max = max(d->count_max, d->count);
	if (!(b67_modparam_be_watch & B67_BE_JOB_DESENSE) ||
	    !b67_be_desense_step(d, d->count, b67_be_desense_limit(wl)))
		return;
	be->desense_steps++;
	if (!b67_be_watch_suspend(wl))
		return;
	b67_be_desense_apply(wl);
	b67_mac_resume(wl);
}

/**************************************************
 * The temperature
 **************************************************/

/*
 * The radio's sensor goes through the receiver's ADC and the I/Q estimator
 * [T 842418-843400], [T wl0 #568223-570060].
 * What is written comes back in the order of these lists.
 */
static const u16 b67_be_temp_phy_saved[] = {
	0x1305, 0x0271, 0x0270, 0x0272, 0x0394, 0x0393, 0x040f, 0x0929, 0x0921,
	0x0928, 0x0920, 0x019e, 0x0180, 0x06a0, 0x06a1, 0x075d, 0x075c, 0x0754,
	0x073e, 0x0727, 0x073c, 0x0721, 0x0729, 0x0720, 0x0728, 0x0724, 0x0736,
	0x0725, 0x0739, 0x073a, 0x0722, 0x0734, 0x0730,
};

static const u16 b67_be_temp_radio_saved[] = {
	0x00d4, 0x00d5, 0x0052, 0x0051, 0x0050, 0x004e, 0x004f, 0x0086, 0x007e,
	0x004c, 0x004d, 0x0043, 0x0060, 0x0063, 0x0061,
};

struct b67_be_mod {
	u16 reg, mask, val;
};

/* The receiver's path of core 0 off, its ADC at the sensor */
static const struct b67_be_mod b67_be_temp_phy[] = {
	{ 0x019e, 0x05c0, 0x0000 }, { 0x073e, 0xffff, 0x0440 },
	{ 0x0727, 0x0002, 0x0002 }, { 0x073c, 0x000e, 0x0002 },
	{ 0x0727, 0x0001, 0x0001 }, { 0x073c, 0x0001, 0x0001 },
	{ 0x0721, 0x0100, 0x0100 }, { 0x0729, 0x0100, 0x0000 },
	{ 0x0720, 0x0020, 0x0020 }, { 0x0728, 0x0020, 0x0020 },
	{ 0x0720, 0x0040, 0x0040 }, { 0x0728, 0x0040, 0x0000 },
	{ 0x0720, 0x0010, 0x0010 }, { 0x0728, 0x0010, 0x0010 },
	{ 0x0736, 0xffff, 0x0154 }, { 0x0724, 0xffff, 0x03ff },
	{ 0x0734, 0x0007, 0x0000 }, { 0x0722, 0x0004, 0x0004 },
	{ 0x0722, 0x0002, 0x0002 }, { 0x0730, 0x3c00, 0x0000 },
	{ 0x06a0, 0xffff, 0x0000 }, { 0x06a1, 0xffff, 0x0000 },
	{ 0x075c, 0x0001, 0x0001 }, { 0x075c, 0x07fe, 0x0000 },
	{ 0x075d, 0x03ff, 0x0000 }, { 0x0754, 0x0008, 0x0008 },
	{ 0x0180, 0x0100, 0x0100 }, { 0x040f, 0x0200, 0x0000 },
};

static const struct b67_be_mod b67_be_temp_radio[] = {
	{ 0x0063, 0x0002, 0x0002 }, { 0x0061, 0x0004, 0x0004 },
	{ 0x0052, 0x0001, 0x0001 }, { 0x0051, 0x0001, 0x0001 },
	{ 0x0051, 0x0002, 0x0000 }, { 0x0050, 0x0002, 0x0002 },
	{ 0x004e, 0x0001, 0x0001 }, { 0x004e, 0x0030, 0x0000 },
	{ 0x00d4, 0x0001, 0x0001 }, { 0x00d5, 0x0001, 0x0001 },
	{ 0x0052, 0x0002, 0x0002 }, { 0x0051, 0x0070, 0x0010 },
	{ 0x0050, 0x0008, 0x0008 }, { 0x004e, 0x000e, 0x0002 },
	{ 0x0060, 0x0002, 0x0000 }, { 0x004d, 0x0001, 0x0001 },
	{ 0x0043, 0x0008, 0x0000 }, { 0x004d, 0x0004, 0x0004 },
	{ 0x0043, 0x0002, 0x0002 }, { 0x004c, 0x0400, 0x0400 },
	{ 0x0043, 0x0080, 0x0000 }, { 0x0086, 0x0001, 0x0001 },
	{ 0x007e, 0x0002, 0x0000 }, { 0x00d5, 0x0008, 0x0008 },
	{ 0x004e, 0x0800, 0x0800 }, { 0x0050, 0x0010, 0x0010 },
	{ 0x0060, 0x0001, 0x0001 }, { 0x0050, 0x0001, 0x0001 },
	{ 0x0050, 0x0004, 0x0004 }, { 0x004f, 0x03ff, 0x00a3 },
	{ 0x004e, 0x0700, 0x0000 },
};

/* The baseband multipliers of core 1, which is held at 5 GHz */
static const u16 b67_be_temp_bbmult[] = { 0x0067, 0x0077 };
#define B67_BE_TBL_BBMULT		0x32

/*
 * An estimate of 128 samples and the energy of core 0's I: four of them, the
 * sensor's bit 1 on and off in turn. Done within 20 us in the captures.
 */
#define B67_BE_TEMP_STEPS		4
#define B67_BE_EST_SAMPLES		128
#define B67_BE_EST_TRIES		100

static bool b67_be_temp_step(struct b67_wl *wl, bool sensor, u32 *energy)
{
	bool is_2g = b67_band_2g(wl);
	unsigned int i;

	b67_radio_set(wl, 0x00d4, 0x0001);
	b67_radio_set(wl, 0x00d5, 0x0001);
	b67_radio_set(wl, 0x00d4, 0x0002);
	b67_radio_rmw(wl, 0x00d5, 0x0002, sensor ? 0x0002 : 0);
	udelay(10);
	if (is_2g)
		b67_phy_set(wl, 0x0271, 0x4000);
	b67_phy_clear(wl, 0x0270, 0x0100);
	b67_phy_be_adc_pulse(wl);

	b67_phy_write(wl, 0x0272, B67_BE_EST_SAMPLES);
	b67_phy_rmw(wl, 0x0271, 0x3fff, 0x0020);
	b67_phy_clear(wl, 0x0270, 0x0002);
	if (!is_2g) {
		b67_phy_set(wl, 0x0920, 0x0001);
		b67_phy_clear(wl, 0x0928, 0x0001);
		b67_phy_set(wl, 0x0921, 0x0004);
		b67_phy_clear(wl, 0x0929, 0x0002);
	}
	udelay(1);
	b67_phy_set(wl, 0x0270, 0x0001);
	for (i = 0; i < B67_BE_EST_TRIES; i++) {
		udelay(10);
		if (!(b67_phy_read(wl, 0x0270) & 0x0001))
			break;
	}
	*energy = (u32)b67_phy_read(wl, 0x06c1) << 16;
	*energy |= b67_phy_read(wl, 0x06c0);

	b67_phy_set(wl, 0x1305, 0x4000);
	b67_phy_set(wl, 0x0270, 0x0100);
	b67_phy_clear(wl, 0x0270, 0x0002);
	if (is_2g)
		b67_phy_clear(wl, 0x0271, 0x4000);
	return i < B67_BE_EST_TRIES;
}

/*
 * The temperature from the difference of the rms with and without the
 * sensor's bit: a line within 1 degree of what stock makes of 800 sets of
 * made-up energies, from 0 to 68 degrees [pmap]
 */
static int b67_be_temp_mdeg(const u32 *energy)
{
	int rms[B67_BE_TEMP_STEPS], diff;
	unsigned int i;

	for (i = 0; i < B67_BE_TEMP_STEPS; i++)
		rms[i] = int_sqrt64(div_u64((u64)energy[i] * 1000000,
					    B67_BE_EST_SAMPLES));
	diff = (rms[0] - rms[1] + rms[2] - rms[3]) / 2;
	return 67500 - diff * 339 / 1000;
}

static u16 b67_be_bbmult(struct b67_wl *wl, u16 offset)
{
	u16 v;

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, B67_BE_TBL_BBMULT, offset, 16, 1, &v);
	b67_phy_ax_tbl_unlock(wl);
	return v;
}

/* With the MAC suspended */
static bool b67_be_temp_read(struct b67_wl *wl)
{
	u16 phy[ARRAY_SIZE(b67_be_temp_phy_saved)];
	u16 radio[ARRAY_SIZE(b67_be_temp_radio_saved)];
	u16 bbmult[ARRAY_SIZE(b67_be_temp_bbmult)] = { 0 };
	u32 energy[B67_BE_TEMP_STEPS];
	const struct b67_be_mod *m;
	u16 classes, clocks;
	unsigned int i;
	bool ok = true;

	classes = b67_phy_read(wl, B67_PHY_AX_CLASSCTL);
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classes & ~0x0003);
	clocks = b67_phy_read(wl, 0x0395);
	b67_phy_set(wl, 0x0395, 0x0004);
	for (i = 0; i < ARRAY_SIZE(phy); i++)
		phy[i] = b67_phy_read(wl, b67_be_temp_phy_saved[i]);
	for (i = 0; i < ARRAY_SIZE(radio); i++)
		radio[i] = b67_radio_read(wl, b67_be_temp_radio_saved[i]);
	if (!b67_band_2g(wl))
		for (i = 0; i < ARRAY_SIZE(bbmult); i++) {
			bbmult[i] = b67_be_bbmult(wl, b67_be_temp_bbmult[i]);
			b67_axtab_write(wl, B67_BE_TBL_BBMULT,
					b67_be_temp_bbmult[i], 16, 0);
		}

	for (i = 0; i < ARRAY_SIZE(b67_be_temp_phy); i++) {
		m = &b67_be_temp_phy[i];
		b67_phy_rmw(wl, m->reg, m->mask, m->val);
	}
	for (i = 0; i < ARRAY_SIZE(b67_be_temp_radio); i++) {
		m = &b67_be_temp_radio[i];
		b67_radio_rmw(wl, m->reg, m->mask, m->val);
	}
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	for (i = 0; i < B67_BE_TEMP_STEPS; i++)
		ok &= b67_be_temp_step(wl, !(i & 1), &energy[i]);

	for (i = 0; i < ARRAY_SIZE(phy); i++)
		b67_phy_write(wl, b67_be_temp_phy_saved[i], phy[i]);
	for (i = 0; i < ARRAY_SIZE(radio); i++)
		b67_radio_write(wl, b67_be_temp_radio_saved[i], radio[i]);
	if (!b67_band_2g(wl))
		for (i = 0; i < ARRAY_SIZE(bbmult); i++)
			b67_axtab_write(wl, B67_BE_TBL_BBMULT,
					b67_be_temp_bbmult[i], 16, bbmult[i]);
	b67_phy_write(wl, 0x0395, clocks);
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classes);
	if (ok)
		wl->phy_be->temp = b67_be_temp_mdeg(energy);
	return ok;
}

static void b67_be_temp_tick(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;

	if (!b67_be_watch_suspend(wl))
		return;
	if (b67_be_temp_read(wl)) {
		be->temp_max = be->temp_runs ? max(be->temp_max, be->temp) :
					       be->temp;
		be->temp_runs++;
		if (be->temp_cal == INT_MIN)
			be->temp_cal = be->temp;
	} else {
		be->temp_misses++;
	}
	b67_mac_resume(wl);
}

/*
 * Whether the calibration is of another temperature, once for each reading of
 * it. With the mutex held.
 */
bool b67_phy_be_recal(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;

	be->recal = (b67_modparam_be_cal & B67_BE_CAL_USE) &&
		    be->txcal.chanspec && be->temp_cal != INT_MIN &&
		    abs(be->temp - be->temp_cal) >= B67_BE_TEMP_CAL_MDEG;
	if (!be->recal || be->recal_run == be->temp_runs)
		return false;
	be->recal_run = be->temp_runs;
	return true;
}

/**************************************************
 * The job
 **************************************************/

static void b67_be_watch_queue(struct b67_wl *wl, unsigned int ms)
{
	/* A jiffy more, as a delayed work can run up to one sooner */
	ieee80211_queue_delayed_work(wl->hw, &wl->phy_be->work,
				     msecs_to_jiffies(ms) + 1);
}

/*
 * A tick, up to the start of its noise measurements; those are steps of their
 * own, so that nothing sleeps on mac80211's queue, which other works wait in.
 * Returns the ms until the first of them, or 0 without one.
 */
static unsigned int b67_be_tick(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;

	if (b67_be_watch_ready(wl)) {
		b67_be_desense_tick(wl);
		if ((b67_modparam_be_watch & B67_BE_JOB_TEMP) &&
		    !(be->ticks++ % B67_BE_TEMP_TICKS))
			b67_be_temp_tick(wl);
	} else {
		be->desense.based = false;
	}
	if (!(b67_modparam_be_watch & (B67_BE_JOB_NOISE | B67_BE_JOB_CRS)) ||
	    !wl->up || !wl->tuned || !be->chanspec)
		return 0;
	return b67_be_noise_step(wl);
}

/* An init and a switch end the measurements (@run) in between two steps */
static void b67_be_watch_work(struct work_struct *work)
{
	struct b67_phy_be *be = container_of(to_delayed_work(work),
					     struct b67_phy_be, work);
	struct b67_wl *wl = be->wl;
	unsigned int ms;

	mutex_lock(&wl->mutex);
	if (be->run) {
		ms = b67_be_noise_step(wl);
	} else {
		be->due = jiffies + msecs_to_jiffies(B67_BE_TICK_MS);
		ms = b67_be_tick(wl);
	}
	if (ms)
		b67_be_watch_queue(wl, ms);
	else
		ieee80211_queue_delayed_work(wl->hw, &be->work,
			max_t(long, be->due - jiffies, 1));
	mutex_unlock(&wl->mutex);
}

void b67_phy_be_watch_init(struct b67_phy_be *be)
{
	INIT_DELAYED_WORK(&be->work, b67_be_watch_work);
}

/* At the end of an up, and before the mutex at a down */
void b67_phy_be_watch_start(struct b67_wl *wl)
{
	if (b67_modparam_be_watch)
		b67_be_watch_queue(wl, B67_BE_FIRST_MS);
}

void b67_phy_be_watch_stop(struct b67_wl *wl)
{
	cancel_delayed_work_sync(&wl->phy_be->work);
}

/*
 * After a switch, under the mutex: a tick soon, for the noise there. A visit
 * is tuned when the mutex is free. If the work waits for the mutex now, its
 * tick comes before, finds the core not tuned yet and leaves this one queued.
 */
void b67_phy_be_watch_switch(struct b67_wl *wl, bool visit)
{
	if (!b67_modparam_be_watch)
		return;
	cancel_delayed_work(&wl->phy_be->work);
	b67_be_watch_queue(wl, visit ? 0 : B67_BE_FIRST_MS);
}

void b67_phy_be_watch_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_phy_be *be = wl->phy_be;

	mutex_lock(&wl->mutex);
	seq_printf(s, "jobs 0x%x, chanspec 0x%04x\n", b67_modparam_be_watch,
		   be->chanspec);
	if (be->noise_runs)
		seq_printf(s, "noise %d %d dBm, %u measurements, %u not done in time\n",
			   be->noise[0], be->noise[1], be->noise_runs,
			   be->noise_misses);
	if (be->crs)
		seq_printf(s, "threshold %u for levels %d %d, %u moves\n",
			   be->crs, be->level[0], be->level[1], be->crs_moves);
	else
		seq_puts(s, "threshold of the init\n");
	seq_printf(s, "desense %d%s dB, %u false carriers in the last tick, at most %u in one, %u steps, weakest station %d dBm\n",
		   be->desense.level, be->desense.half ? ".5" : "",
		   be->desense.count, be->desense.count_max, be->desense_steps,
		   b67_stas_weakest_signal(wl));
	if (be->temp_runs)
		seq_printf(s, "temperature %d, highest %d, at the calibration %d millidegrees C, %u readings, %u not done in time, %u calibrations for it\n",
			   be->temp, be->temp_max, be->temp_cal, be->temp_runs,
			   be->temp_misses, be->recals);
	seq_printf(s, "MAC not suspended %u times\n", be->watch_errs);
	mutex_unlock(&wl->mutex);
}
