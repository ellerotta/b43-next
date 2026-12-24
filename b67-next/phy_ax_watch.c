// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The PHY's periodic jobs (phy/periodic.md), behind ax_phywatch
 *
 * Stock's watchdog tick, 1.0043 s (job list [M]; 5a.1: 1.0040 s idle), does
 * not drift: its deadline is absolute here too. Two of its jobs are built:
 *
 * - The tempsense (job 2, 5a.2 [M]): every 10th tick, followed by three SHM
 *   words, and every 120th (5a.1 [M]), without them; the 10th of a count
 *   that a down does not reset, and the 120th since the up or a set's
 *   calibration (5a.25 Q4 [M]).
 *   One run, 442 accesses at 5 GHz and 315 at 2.4 GHz (5a.2, 5a.22), has the
 *   MAC suspended and restores everything it writes but the front end, which
 *   ends as the init leaves it. Core 0's four estimates give V and °C
 *   (5a.2, 5a.15, 5a.24: one conversion for both slices, no offset).
 * - Job 4's short form, the desense step (5a.5 [M]): the gain-init words
 *   P 0x1674-0x1677 of both cores to 0x5f62 when the glitch count rises, and
 *   back to 0x454b 14 ticks later, or at the tick after the last station
 *   left (5a.16 [M]). The rule (5a.23 [I, fitted 259 of 259]) is that of
 *   5 GHz at 20 and 80 MHz, and 40 MHz has the same writes (5a.25 Q7 [I]);
 *   at 2.4 GHz, whose rule is [U], the job does not step. A client counts as
 *   a station while associated (5a.25 Q5). The first tick after a set that
 *   restored 0x5f62 re-applies it (5a.25 Q14 6b [M]), by the short form.
 *
 * Not built, each a question of PHYWATCH.md: job 3 (the CRS update, its rule
 * [I] in part), job 4's long form (its values and its variants' choice [U])
 * and its other re-applies (5a.16, their trigger [U]), the tick's P 0x1688
 * read (0x0454 in every tick, role [U]) and the noise block.
 *
 * Nothing runs during a switch: the tick takes wl->mutex, as every PHY
 * writer, and skips its jobs unless the core is up and tuned. The tempsense
 * runs in a scan too, on the channel the PHY is on (5a.25 Q15 [M]); job 4
 * only on the chanspec itself, with no scan. Job 4's state is kept per
 * chanspec, as stock's (5a.25 Q14 6b [I], 15 of 15 sets): a channel set and
 * an up (Q9 6b [M]) restore the one the core last left there, the CRS
 * group's high byte with it, and a set that calibrated resets it. The
 * counters run on over a set (Q14 6b [M]), and so does the window.
 *
 * Nor does anything run while the station interface is in power save, HPS
 * set at PM 1 (5a.26 [M]): those ticks keep their time, but run no job and
 * count nothing (b67_phy_ax_watch_ps()). HPS set for a scan at PM 0 is not
 * power save (6h [M]): those ticks count, and the tempsense runs when due,
 * but job 4 does not.
 *
 * ax_dbg_pwjobs, a test knob read at the probe, can leave either job out.
 */

#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "b67.h"
#include "main.h"
#include "phy_ax.h"
#include "phy_ax_watch.h"
#include "phy_common.h"

bool b67_modparam_ax_phywatch = true;
module_param_named(ax_phywatch, b67_modparam_ax_phywatch, bool, 0444);
MODULE_PARM_DESC(ax_phywatch,
		 "802.11ax: the PHY's periodic jobs: the tempsense every 10th and 120th tick of 1.0043 s, and the desense step on glitches (default on)");

/*
 * Test only: which of the jobs run, so that an A/B on the router can tell
 * one job's cost from the other's. The ticks go on either way.
 */
unsigned int b67_modparam_ax_dbg_pwjobs = B67_PHY_AX_JOBS;
module_param_named(ax_dbg_pwjobs, b67_modparam_ax_dbg_pwjobs, uint, 0444);
MODULE_PARM_DESC(ax_dbg_pwjobs,
		 "Test only, with ax_phywatch: the jobs that run, bit 0 the tempsense, bit 1 the desense step (default 3, both)");

/* The tick, 1.0043 s, in 1/10000 s (job list [M]) */
#define B67_PHY_AX_TICK			10043
#define B67_PHY_AX_TICK_DIV		10000
/*
 * The tempsense's ticks (5a.1 [M]): every 10th, and every 120th. The 10th
 * of the ticks since the probe, which a down stops and its up does not
 * reset; the 120th since the up or the calibration of a set, whichever came
 * last, the first tick after it being the 1st. Both can fall on one tick,
 * the 120th's run first (5a.25 Q4 [M]).
 */
#define B67_PHY_AX_TEMP_TICKS		10
#define B67_PHY_AX_TEMP_LONG_TICKS	120

/* The job's bracket, read before it is set (job 2 step 1, idle5 #24240 [M]) */
#define B67_PHY_AX_TEMP_BRACKET		0x0395
#define  B67_PHY_AX_TEMP_BRACKET_ON	0x0004
#define B67_PHY_AX_TEMP_0180		0x0180
#define B67_PHY_AX_TEMP_MEAS		0x040f	/* Bit 9 saved (step 6) */
#define  B67_PHY_AX_TEMP_MEAS_BIT9	0x0200
/* The IQ estimator (step 8.2, 8.3 [M]), as the calibration's */
#define B67_PHY_AX_TEMP_EST_CMD		0x0270
#define  B67_PHY_AX_TEMP_EST_START	0x0001	/* Until it has ended */
#define  B67_PHY_AX_TEMP_EST_BIT1	0x0002
#define B67_PHY_AX_TEMP_EST_WAIT	0x0271
#define B67_PHY_AX_TEMP_EST_SAMPS	0x0272
#define B67_PHY_AX_TEMP_EST_II		0x06c2	/* Low half; then qq, iq */
#define B67_PHY_AX_TEMP_SAMPS		0x0080
/*
 * The poll of the estimator: a read at once, then every 10 us (5a.25 Q11
 * [M]: at most one busy read, the done read about 12 us after it; at
 * 2.4 GHz/20 nearly always busy once). The cap is not stock's (Q11 [U]).
 */
#define B67_PHY_AX_TEMP_EST_US		10
#define B67_PHY_AX_TEMP_EST_MAX_US	40000
/*
 * Two waits of stock's run, from its gaps in all 11 op lists with a run
 * (both bands [M]): P 0x0180 bit 8 set (step 4) to the radio's first read,
 * 8.1-14.5 us (median 10.5, 97 runs), where the MOD before it takes 4.3;
 * and the sensor's bits (radio 0x00d5, step 8) to the pulse, 14.2-36.4 us
 * (median 14.6, 388 steps), where a radio MOD to the next access takes
 * 4.4-5.0. [I] Waits of about 6 and 10 us, the sensor's settling.
 */
#define B67_PHY_AX_TEMP_0180_US		6
#define B67_PHY_AX_TEMP_SENSE_US	10

/*
 * T (°C) = 111.98 - 0.37771 V, in 1/1000 °C and V in 1/1000 (5a.2 [M] at
 * 149/80; 5a.15 [I] and 5a.24 [M]: both slices, 20 and 80 MHz, 2.4 and 5 GHz,
 * no slice offset)
 */
#define B67_PHY_AX_TEMP_MDEG0		111980
#define B67_PHY_AX_TEMP_SLOPE		37771
#define B67_PHY_AX_TEMP_SLOPE_DIV	100000

/* Job 4's step out, 14 ticks after the step in (5a.5, 5a.16, 5a.20 [M]) */
#define B67_PHY_AX_DESENSE_HOLD		14
/*
 * The step in: glitch + 2 badplcp over the two ticks before, those after the
 * last step out, above 507 (5a.23 [I, fitted]: no step up to 507, steps
 * from 508)
 */
#define B67_PHY_AX_DESENSE_SUM		507
#define B67_PHY_AX_DESENSE_BADPLCP_W	2
/* The ucode's chanim counters (mac/survey.md 4 [M]): 0x0043+2, 0x0043+0 */
#define B67_SHM_SH_GLITCH		0x010E
#define B67_SHM_SH_BADPLCP		0x010C
/*
 * The CRS min power group (job 3 [M]): its high byte goes 0x20 to 0x36 at
 * the step in (periodic-examples E [M]: all eight 0x2041 to 0x3641) and stays
 * (5a.6)
 */
#define  B67_PHY_AX_CRS_HIGH		0xff00
#define  B67_PHY_AX_CRS_HIGH_IN		0x3600
/*
 * Out, as a channel set leaves it with 0x454b and an up's init at 5 GHz
 * (5a.25 Q14 [M]: 20 of 20 sets and 11 ups, 0x5f62 with 0x36, 0x454b with
 * 0x20; a step out keeps 0x36, 5a.6)
 */
#define  B67_PHY_AX_CRS_HIGH_OUT	0x2000
/*
 * The offsets P 0x0710-0x0713 and 0x0910-0x0913, to 0 by halves at each
 * step (5a.5 step 4 [M]). A half is 5 bits at least (5a.25 Q2 [M]: the bits
 * that change are 0x1f1f, halves up to 0x18; 0xe0e0 never set)
 */
#define  B67_PHY_AX_OFFS_HI		0x1f00
#define  B67_PHY_AX_OFFS_LO		0x001f

static const u16 b67_phy_ax_crs_regs[] = {
	0x0324, 0x0330, 0x0321, 0x032d, 0x0327, 0x0333, 0x032a, 0x0336,
};

/* In the order of 5a.5 step 4, register and the half cleared */
static const u16 b67_phy_ax_offs[][2] = {
	{ 0x0710, B67_PHY_AX_OFFS_HI }, { 0x0712, B67_PHY_AX_OFFS_HI },
	{ 0x0710, B67_PHY_AX_OFFS_LO }, { 0x0712, B67_PHY_AX_OFFS_LO },
	{ 0x0711, B67_PHY_AX_OFFS_LO }, { 0x0713, B67_PHY_AX_OFFS_LO },
	{ 0x0711, B67_PHY_AX_OFFS_HI }, { 0x0713, B67_PHY_AX_OFFS_HI },
};

/*
 * The tempsense's core-0 RX gain block (job 2 step 3 [M]): 0x073e first, then
 * these, saved in this order and written back in it
 */
#define B67_PHY_AX_TEMP_GAIN0		0x073e
static const u16 b67_phy_ax_temp_gain[] = {
	0x0727, 0x073c, 0x0721, 0x0729, 0x0720, 0x0728, 0x0724, 0x0736,
	0x0725, 0x0739, 0x073a, 0x0722, 0x0734, 0x0730,
};

/* The radio's core 0 (step 5 [M]), saved and written back in this order */
static const u16 b67_radio_ax_temp_regs[] = {
	0x00d4, 0x00d5, 0x0052, 0x0051, 0x0050, 0x004e, 0x004f, 0x0086,
	0x007e, 0x004c, 0x004d, 0x0043, 0x0060, 0x0063, 0x0061,
};

/* A read-modify-write: register, bits cleared, bits set */
struct b67_phy_ax_mod {
	u16 reg, clear, set;
};

/*
 * The gain block's program, MOD by MOD (step 3 [M]; the bits are those that
 * change in the captures: tsmods). The writes of 0x0736 and 0x0724 come
 * between the two parts.
 */
static const struct b67_phy_ax_mod b67_phy_ax_temp_gain_mods[] = {
	{ 0x0727, 0, 0x0002 }, { 0x073c, 0, 0x0002 }, { 0x0727, 0, 0x0001 },
	{ 0x073c, 0, 0x0001 }, { 0x0721, 0, 0x0100 }, { 0x0729, 0, 0 },
	{ 0x0720, 0, 0x0020 }, { 0x0728, 0, 0x0020 }, { 0x0720, 0, 0x0040 },
	{ 0x0728, 0, 0 }, { 0x0720, 0, 0x0010 }, { 0x0728, 0, 0x0010 },
};

static const struct b67_phy_ax_mod b67_phy_ax_temp_gain_mods2[] = {
	{ 0x0734, 0x0002, 0 }, { 0x0722, 0, 0x0004 }, { 0x0722, 0, 0x0002 },
	{ 0x0730, 0, 0 },
};

/* The radio's program (step 5 [M]; idle5 #24366-#24474) */
static const struct b67_phy_ax_mod b67_radio_ax_temp_mods[] = {
	{ 0x0063, 0, 0 }, { 0x0061, 0, 0 }, { 0x0052, 0, 0 },
	{ 0x0051, 0, 0 }, { 0x0051, 0, 0 }, { 0x0050, 0, 0 },
	{ 0x004e, 0, 0 }, { 0x004e, 0, 0 }, { 0x00d4, 0, 0x0001 },
	{ 0x00d5, 0, 0x0001 }, { 0x0052, 0, 0 }, { 0x0051, 0x0030, 0x0010 },
	{ 0x0050, 0, 0 }, { 0x004e, 0x0006, 0x0002 }, { 0x0060, 0, 0 },
	{ 0x0060, 0, 0 }, { 0x004d, 0, 0x0001 }, { 0x0043, 0x0008, 0 },
	{ 0x004d, 0, 0x0004 }, { 0x0043, 0, 0 }, { 0x004c, 0, 0x0400 },
	{ 0x0043, 0, 0 }, { 0x0086, 0, 0x0001 }, { 0x007e, 0x0002, 0 },
	{ 0x0050, 0, 0x0001 }, { 0x0050, 0, 0x0004 },
	{ 0x004f, 0x00dc, 0x008c }, { 0x004e, 0x0400, 0 },
};

/*
 * Radio 0x00d5 of each step (step 8 [M]), bit 2 set or cleared first, then
 * bit 1; bit 0 is the program's
 */
#define B67_RADIO_AX_TEMP_SENSE		0x00d5
#define  B67_RADIO_AX_TEMP_SENSE_B2	0x0004
#define  B67_RADIO_AX_TEMP_SENSE_B1	0x0002
static const u16 b67_radio_ax_temp_steps[B67_PHY_AX_TEMP_STEPS] = {
	0x0003, 0x0001, 0x0007, 0x0005,
};

#define B67_RADIO_AX_TEMP_ON		0x00d4

/* The last value of each step's gain pulse (step 8.1 [M]) */
#define B67_PHY_AX_TEMP_GAIN_725	0x0245

static_assert(ARRAY_SIZE(b67_phy_ax_temp_gain) ==
	      ARRAY_SIZE(((struct b67_phy_ax_temp_saved *)NULL)->gain));
static_assert(ARRAY_SIZE(b67_radio_ax_temp_regs) ==
	      ARRAY_SIZE(((struct b67_phy_ax_temp_saved *)NULL)->radio));

static void b67_phy_ax_mods(struct b67_wl *wl,
			    const struct b67_phy_ax_mod *m, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		b67_phy_rmw(wl, m[i].reg, m[i].clear, m[i].set);
}

/*
 * One estimate, core @hold held out of it (5 GHz; step 8.3 [M], as the
 * calibration's but for P 0x0729) or none (-1, 2.4 GHz). The start is gated by
 * bit 1 of the table gate, as the poll's two more reads of P 0x0270, one before
 * the release and one after it (idle5 #24570-#24589, idle2 #218581-#218598
 * [M]).
 */
static int b67_phy_ax_temp_estimate(struct b67_wl *wl, int hold)
{
	u16 saved[B67_PHY_AX_RX_HOLD_REGS], val;
	int err;

	if (hold >= 0)
		b67_phy_ax_rx_hold(wl, hold, 0, saved);
	b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	b67_phy_set(wl, B67_PHY_AX_TEMP_EST_CMD, B67_PHY_AX_TEMP_EST_START);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	err = read_poll_timeout(b67_phy_read, val,
				!(val & B67_PHY_AX_TEMP_EST_START),
				B67_PHY_AX_TEMP_EST_US,
				B67_PHY_AX_TEMP_EST_MAX_US, false, wl,
				B67_PHY_AX_TEMP_EST_CMD);
	b67_phy_read(wl, B67_PHY_AX_TEMP_EST_CMD);
	if (hold >= 0)
		b67_phy_ax_rx_release(wl, hold, saved);
	b67_phy_read(wl, B67_PHY_AX_TEMP_EST_CMD);
	return err;
}

/* Core @c's estimate: ii, qq and iq, each high half first; ii kept */
static u32 b67_phy_ax_temp_read(struct b67_wl *wl, unsigned int c)
{
	u16 co = c * B67_PHY_AX_CORE_STRIDE, reg;
	u32 ii;

	reg = B67_PHY_AX_TEMP_EST_II + co;
	ii = (u32)b67_phy_read(wl, reg + 1) << 16;
	ii |= b67_phy_read(wl, reg);
	b67_phy_read(wl, reg + 3);
	b67_phy_read(wl, reg + 2);
	b67_phy_read(wl, reg - 1);
	b67_phy_read(wl, reg - 2);
	return ii;
}

/*
 * Step @step: the sensor's bits, a wait, the pulse, the estimator's set-up,
 * then an estimate of each core: at 5 GHz one each with the other held, at
 * 2.4 GHz one for both (5a.15, 5a.22 [M]: the band decides, not the width),
 * the band the PHY is on, a scan's too (5a.25 Q15)
 */
static int b67_phy_ax_temp_step(struct b67_wl *wl, unsigned int step,
				u32 *ii)
{
	u16 bits = b67_radio_ax_temp_steps[step];
	unsigned int c;
	int err;

	b67_radio_set(wl, B67_RADIO_AX_TEMP_ON, 0x0002);
	b67_radio_set(wl, B67_RADIO_AX_TEMP_ON, 0x0004);
	b67_radio_rmw(wl, B67_RADIO_AX_TEMP_SENSE, B67_RADIO_AX_TEMP_SENSE_B2,
		      bits & B67_RADIO_AX_TEMP_SENSE_B2);
	b67_radio_rmw(wl, B67_RADIO_AX_TEMP_SENSE, B67_RADIO_AX_TEMP_SENSE_B1,
		      bits & B67_RADIO_AX_TEMP_SENSE_B1);
	udelay(B67_PHY_AX_TEMP_SENSE_US);
	b67_phy_ax_gain_pulse(wl, B67_PHY_AX_TEMP_GAIN_725);
	b67_phy_write(wl, B67_PHY_AX_TEMP_EST_SAMPS, B67_PHY_AX_TEMP_SAMPS);
	b67_phy_rmw(wl, B67_PHY_AX_TEMP_EST_WAIT, 0x00ff, 0x0020);
	b67_phy_clear(wl, B67_PHY_AX_TEMP_EST_CMD, B67_PHY_AX_TEMP_EST_BIT1);
	if (b67_chanspec_2g(b67_phy_chanspec(wl))) {
		err = b67_phy_ax_temp_estimate(wl, -1);
		if (err)
			return err;
		*ii = b67_phy_ax_temp_read(wl, 0);
		b67_phy_ax_temp_read(wl, 1);
		return 0;
	}
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		err = b67_phy_ax_temp_estimate(wl, c ^ 1);
		if (err)
			return err;
		if (!c)
			*ii = b67_phy_ax_temp_read(wl, c);
		else
			b67_phy_ax_temp_read(wl, c);
	}
	return 0;
}

/*
 * V from core 0's four ii (5a.2 [M]): V = ((s0 - s1) + (s2 - s3)) / 2, with
 * s = sqrt(ii / 128), the rms of the 128 samples; and its °C
 */
int b67_phy_ax_temp_mdeg(const u32 *ii, int *v)
{
	s64 s[B67_PHY_AX_TEMP_STEPS];
	unsigned int i;
	s64 vm;

	for (i = 0; i < B67_PHY_AX_TEMP_STEPS; i++)
		s[i] = int_sqrt64(((u64)ii[i] * 1000000) >> 7);
	vm = ((s[0] - s[1]) + (s[2] - s[3])) / 2;
	*v = vm;
	return B67_PHY_AX_TEMP_MDEG0 -
	       div_s64(B67_PHY_AX_TEMP_SLOPE * vm, B67_PHY_AX_TEMP_SLOPE_DIV);
}

/*
 * One tempsense run (job 2 [M]), with the mutex held and the core tuned.
 * Everything written is restored, the front end as the init leaves it at the
 * width (5a.2, 5a.12 [M]). A run whose estimator does not end in time is
 * restored too, with no result.
 */
int b67_phy_ax_tempsense(struct b67_wl *wl, struct b67_phy_ax_temp *temp)
{
	struct b67_phy_ax_temp_saved *s = &temp->saved;
	bool on = wl->ax.bw;
	unsigned int i;
	int err;

	lockdep_assert_held(&wl->mutex);
	err = b67_mac_suspend(wl);
	if (err)
		return err;
	b67_phy_read(wl, B67_PHY_AX_TEMP_BRACKET);
	b67_phy_set(wl, B67_PHY_AX_TEMP_BRACKET, B67_PHY_AX_TEMP_BRACKET_ON);
	s->r0180 = b67_phy_read(wl, B67_PHY_AX_TEMP_0180);
	s->r019e = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x00c0);
	/* Step 3: the gain block of core 0 */
	s->gain0 = b67_phy_read(wl, B67_PHY_AX_TEMP_GAIN0);
	b67_phy_write(wl, B67_PHY_AX_TEMP_GAIN0, 0x0440);
	for (i = 0; i < ARRAY_SIZE(s->gain); i++)
		s->gain[i] = b67_phy_read(wl, b67_phy_ax_temp_gain[i]);
	b67_phy_ax_mods(wl, b67_phy_ax_temp_gain_mods,
			ARRAY_SIZE(b67_phy_ax_temp_gain_mods));
	b67_phy_write(wl, 0x0736, 0x0154);
	b67_phy_write(wl, 0x0724, 0x03ff);
	b67_phy_ax_mods(wl, b67_phy_ax_temp_gain_mods2,
			ARRAY_SIZE(b67_phy_ax_temp_gain_mods2));
	/* Step 4 */
	b67_phy_set(wl, B67_PHY_AX_TEMP_0180, 0x0100);
	udelay(B67_PHY_AX_TEMP_0180_US);
	/* Step 5: the radio's core 0 */
	for (i = 0; i < ARRAY_SIZE(s->radio); i++)
		s->radio[i] = b67_radio_read(wl, b67_radio_ax_temp_regs[i]);
	for (i = 0; i < ARRAY_SIZE(b67_radio_ax_temp_mods); i++)
		b67_radio_rmw(wl, b67_radio_ax_temp_mods[i].reg,
			      b67_radio_ax_temp_mods[i].clear,
			      b67_radio_ax_temp_mods[i].set);
	/* Step 6: the measurement control */
	b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
	s->r040f = b67_phy_read(wl, B67_PHY_AX_TEMP_MEAS);
	b67_phy_clear(wl, B67_PHY_AX_TEMP_MEAS, B67_PHY_AX_TEMP_MEAS_BIT9);
	s->r0394 = b67_phy_read(wl, 0x0394);
	s->r0393 = b67_phy_read(wl, 0x0393);
	/* Step 7: the front end off */
	s->r1100 = b67_phy_read(wl, 0x1100);
	b67_phy_ax_frontend(wl, false, 0x0324);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01ba, 0x003f);
	/* Step 8 */
	for (i = 0; i < B67_PHY_AX_TEMP_STEPS; i++) {
		err = b67_phy_ax_temp_step(wl, i, &temp->ii[i]);
		if (err)
			break;
	}
	/* Step 9 */
	b67_phy_ax_frontend(wl, on, 0x0324);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01ba, on ? 0x0048 : 0x003f);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	b67_phy_write(wl, 0x0394, s->r0394);
	b67_phy_write(wl, 0x0393, s->r0393);
	b67_phy_rmw(wl, B67_PHY_AX_TEMP_MEAS, B67_PHY_AX_TEMP_MEAS_BIT9,
		    s->r040f & B67_PHY_AX_TEMP_MEAS_BIT9);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	b67_phy_write(wl, B67_PHY_AX_TBL_GATE, s->r019e);
	b67_phy_write(wl, B67_PHY_AX_TEMP_0180, s->r0180);
	b67_phy_write(wl, B67_PHY_AX_TEMP_GAIN0, s->gain0);
	for (i = 0; i < ARRAY_SIZE(s->gain); i++)
		b67_phy_write(wl, b67_phy_ax_temp_gain[i], s->gain[i]);
	for (i = 0; i < ARRAY_SIZE(s->radio); i++)
		b67_radio_write(wl, b67_radio_ax_temp_regs[i], s->radio[i]);
	b67_phy_clear(wl, B67_PHY_AX_TEMP_BRACKET, B67_PHY_AX_TEMP_BRACKET_ON);
	b67_mac_resume(wl);
	if (err)
		return err;
	temp->mdeg = b67_phy_ax_temp_mdeg(temp->ii, &temp->v);
	return 0;
}

/* A run of the tick, @ten the 10th tick's, with its SHM words after it */
static void b67_phy_ax_watch_temp(struct b67_wl *wl, bool ten)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	struct b67_phy_ax_temp temp = {};
	int err;

	err = b67_phy_ax_tempsense(wl, &temp);
	if (err) {
		if (!w->temp_errs++)
			dev_warn(&wl->core->dev, "tempsense failed (%d)\n",
				 err);
		return;
	}
	w->runs[!ten]++;
	w->temp = temp;
	w->measured = true;
	if (ten)
		b67_switch_words(wl);
}

/*
 * Whether job 4 steps on this core's chanspec: at 5 GHz, any width (5a.25 Q7
 * [M]: stock steps at 36/40 too); not at 2.4 GHz, where stock re-applies
 * every 2 ticks with no 14-tick hold, by a rule that is [U]
 */
static bool b67_phy_ax_desense_on(struct b67_wl *wl)
{
	return !b67_band_2g(wl);
}

/* Whether job 4 runs and steps on the core's chanspec */
static bool b67_phy_ax_desense_here(struct b67_wl *wl)
{
	return (wl->phywatch->jobs & B67_PHY_AX_JOB_DESENSE) &&
	       b67_phy_ax_desense_on(wl);
}

/*
 * A station for job 4's gate (5a.12 [M]: an added one): a client of an AP of
 * the core, while its slot has its record; or, as a client, the association
 * (5a.25 Q5 [M]: stock as a client steps from the join). The station
 * interface's AP has a slot from before its authentication, which does not
 * count.
 */
static bool b67_phy_ax_desense_sta(struct b67_wl *wl)
{
	struct b67_sta *s;
	unsigned int slot;

	if (wl->mgd.on)
		return true;
	b67_for_each_sta(&wl->ap, s, slot)
		if (!s->mgd)
			return true;
	return false;
}

/* Job 4's short form (5a.5 [M]), in (0x5f62) or out (0x454b) */
static int b67_phy_ax_desense_step(struct b67_wl *wl, bool in)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	u16 word = in ? B67_PHY_AX_GAIN_INIT_IN : B67_PHY_AX_GAIN_INIT_OUT;
	unsigned int c, i;
	bool moved = false;
	u16 co, v, nv;
	int err;

	err = b67_mac_suspend(wl);
	if (err)
		return err;
	b67_phy_ax_gain_init(wl, word);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_crs_regs); i++)
		b67_phy_ax_rewrite(wl, b67_phy_ax_crs_regs[i]);
	b67_phy_ax_for_each_core(c, co)
		for (i = 0; i < ARRAY_SIZE(b67_phy_ax_offs); i++)
			b67_phy_clear(wl, b67_phy_ax_offs[i][0] + co,
				      b67_phy_ax_offs[i][1]);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_crs_regs); i++) {
		v = b67_phy_read(wl, b67_phy_ax_crs_regs[i]);
		nv = in ? (v & ~B67_PHY_AX_CRS_HIGH) | B67_PHY_AX_CRS_HIGH_IN :
			  v;
		b67_phy_write(wl, b67_phy_ax_crs_regs[i], nv);
		moved |= nv != v;
		if (!i)
			w->crs = nv;
	}
	b67_mac_resume(wl);
	w->crs_moves += moved;
	return 0;
}

/* Forget the counters' base and the window: the next delta counts from here */
static void b67_phy_ax_desense_forget(struct b67_phy_ax_watch *w)
{
	w->based = false;
	w->win[0] = 0;
	w->win[1] = 0;
}

/*
 * The bit of @chanspec in w->left, in the order of the calibration's results;
 * -1 for one that b67 does not tune
 */
static int b67_phy_ax_desense_slot(u16 chanspec)
{
	const struct b67_phy_ax_chanspec *cs = b67_phy_ax_find(chanspec);

	if (!cs)
		return -1;
	if (b67_chanspec_bw(chanspec))
		return b67_phy_ax_n_chanspecs +
		       (cs - b67_phy_ax_wide_chanspecs);
	return cs - b67_phy_ax_chanspecs;
}

/* The core leaves w->home: its state kept for the next set or up there */
static void b67_phy_ax_desense_leave(struct b67_phy_ax_watch *w)
{
	int slot = b67_phy_ax_desense_slot(w->home);

	if (slot >= 0)
		__assign_bit(slot, w->left, w->desensed);
}

/* The state the core last left @chanspec in: out if it never was there */
static bool b67_phy_ax_desense_left(struct b67_phy_ax_watch *w, u16 chanspec)
{
	int slot = b67_phy_ax_desense_slot(chanspec);

	return slot >= 0 && test_bit(slot, w->left);
}

/*
 * A state restored after an init, which wrote 0x454b, with the MAC
 * suspended: 0x5f62 if in, and the CRS group's high byte, 0x36 or 0x20,
 * which stock's set writes with the word (5a.25 Q14 6b [M]). The rest of
 * stock's restore in is the long form, whose values are [U].
 */
static void b67_phy_ax_desense_restore(struct b67_wl *wl, bool in)
{
	unsigned int i;

	if (in)
		b67_phy_ax_gain_init(wl, B67_PHY_AX_GAIN_INIT_IN);
	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_crs_regs); i++)
		b67_phy_rmw(wl, b67_phy_ax_crs_regs[i], B67_PHY_AX_CRS_HIGH,
			    in ? B67_PHY_AX_CRS_HIGH_IN :
				 B67_PHY_AX_CRS_HIGH_OUT);
}

/*
 * Job 4's decision on the two ticks before (5a.20, 5a.23), and its step. A
 * step out clears the window, and the delta read in its own tick is not
 * counted: two ticks after it, one tick must reach the sum (5a.23 [I]). The
 * first tick after a set that restored 0x5f62 re-applies it and starts the
 * hold again (5a.25 Q14 6b [M], 12 of 12), unless no station was there.
 * Stock's re-apply is the long form, whose values are [U]: the short form's
 * step in stands for it.
 */
static void b67_phy_ax_desense_decide(struct b67_wl *wl)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	bool step = false, in = false;

	if (w->desensed) {
		if (!w->hold || !w->sta) {
			step = true;
			w->outs_early += w->hold && !w->sta;
		} else if (w->reapply) {
			step = true;
			in = true;
		}
	} else if (w->sta && b67_phy_ax_desense_on(wl) &&
		   w->win[0] + w->win[1] > B67_PHY_AX_DESENSE_SUM) {
		step = true;
		in = true;
	}
	if (!step)
		return;
	if (b67_phy_ax_desense_step(wl, in)) {
		w->step_errs++;
	} else if (in && w->desensed) {
		w->hold = B67_PHY_AX_DESENSE_HOLD;
		w->reapplies++;
	} else if (in) {
		w->desensed = true;
		w->hold = B67_PHY_AX_DESENSE_HOLD;
		w->steps_in++;
	} else {
		w->desensed = false;
		w->hold = 0;
		w->steps_out++;
		b67_phy_ax_desense_forget(w);
	}
}

/* The counters, glitch and badplcp */
static void b67_phy_ax_desense_read(struct b67_wl *wl, u16 *c)
{
	c[0] = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_GLITCH);
	c[1] = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_BADPLCP);
}

/*
 * Job 4 at the start of a tick that runs its jobs: the decision and the
 * step, and this tick's counter deltas, 16-bit, and whether a station is
 * there, for the next decision. The first tick after a set reads the
 * counters before its writes (5a.25 Q14 6b [M], 13 of 13); the others after
 * their step (none of 137 before).
 */
static void b67_phy_ax_desense(struct b67_wl *wl, bool sta)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	u16 c[2];

	if (w->fresh) {
		b67_phy_ax_desense_read(wl, c);
		b67_phy_ax_desense_decide(wl);
	} else {
		b67_phy_ax_desense_decide(wl);
		b67_phy_ax_desense_read(wl, c);
	}
	w->win[1] = w->win[0];
	w->win[0] = w->based ?
		    (u16)(c[0] - w->glitch) +
		    B67_PHY_AX_DESENSE_BADPLCP_W * (u16)(c[1] - w->badplcp) :
		    0;
	w->glitch = c[0];
	w->badplcp = c[1];
	w->based = true;
	w->sta = sta;
	w->fresh = false;
	w->reapply = false;
}

/* A tick without job 4: no decision, the window starts again */
static void b67_phy_ax_desense_skip(struct b67_phy_ax_watch *w, bool sta)
{
	b67_phy_ax_desense_forget(w);
	w->sta = sta;
	w->fresh = false;
	w->reapply = false;
}

/*
 * Whether the tick's jobs run, with the mutex held: tuned, so up, to the
 * chanspec or to a scan's visit, its width known. The tempsense runs on a
 * visit's channel as on the chanspec (5a.25 Q15 [M]).
 */
static bool b67_phy_ax_watch_ready(struct b67_wl *wl)
{
	return wl->tuned && wl->ax.bw != B67_PHY_AX_BW_UNKNOWN;
}

/*
 * Whether the station interface has HPS set, with no BSS on. A BSS that is
 * on never dozes (b67_mgd_ps_awake()), and the rules of 5a.26 are of stock's
 * STA mode [I]: with one on, the ticks run as with HPS clear.
 */
static bool b67_phy_ax_watch_hps(const struct b67_wl *wl)
{
	return wl->mgd.ps.hps && !wl->ap.on;
}

/*
 * Whether job 4 runs: on the chanspec, not in a scan (stock's never
 * re-applies in one, 6h [M]), nor with HPS set out of power save. [I] That
 * HPS is mac80211's off-channel work's: a scan's outlasts wl->scan, as the
 * Null of PM 0 comes after sw_scan_complete, and a remain-on-channel sets
 * it with no scan.
 */
static bool b67_phy_ax_desense_ready(struct b67_wl *wl)
{
	return !wl->visit && !READ_ONCE(wl->scan) &&
	       !b67_phy_ax_watch_hps(wl);
}

/*
 * Whether the station interface is in power save: HPS set with mac80211's
 * IEEE80211_CONF_PS. Stock as a STA (5a.26 [M], session 6g at 2.4 GHz) runs
 * no tempsense, no job 3 or 4 and no noise read from HPS set to HPS clear
 * at PM 1, and its 10-tick count does not advance; at PM 0 the work starts
 * again at the next tick (items 1-5). HPS set for a scan at PM 0, by the
 * Null of PM 1 before it leaves the channel, is not power save (item 7, 6h
 * [M]).
 *
 * [I] IEEE80211_CONF_PS tells them apart: mac80211 clears it before it
 * leaves the channel, for a scan and a remain-on-channel alike, and sends
 * that Null only where it was clear (ieee80211_offchannel_ps_enable()); its
 * dynamic power save sets it again only with no queue stopped, so not off
 * the channel (ieee80211_dynamic_ps_enable_work()). HPS without it is a
 * scan's or a remain-on-channel's, or that of the Null of PM 1 at the start
 * of the power save up to its status, after which mac80211 sets it.
 */
static bool b67_phy_ax_watch_ps(const struct b67_wl *wl)
{
	return b67_phy_ax_watch_hps(wl) && wl->mgd.ps.conf;
}

/* One tick (5a.1 [M] order: job 4, the 120th tick's run, the 10th's) */
void b67_phy_ax_watch_tick(struct b67_wl *wl)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	bool sta = b67_phy_ax_desense_sta(wl);
	bool ten, long_run;

	lockdep_assert_held(&wl->mutex);
	/*
	 * In power save no job, and job 4's state, its hold, the CRS group and
	 * both tempsense counts stay as they are (5a.26 item 7 [I]). [I] The
	 * window starts again, so that the time counts toward none of it: the
	 * first tick after reads a base, as after a tick without jobs, and a
	 * step can come from the 3rd on (stock's first job-4 run after PM 0:
	 * the 4th tick, item 5 [M]).
	 */
	if (b67_phy_ax_watch_ps(wl)) {
		w->ps_ticks++;
		b67_phy_ax_desense_forget(w);
		return;
	}
	/*
	 * HPS out of power save, a scan's: the tick runs as one of a scan, both
	 * counts on and the tempsense when due on the channel the PHY is on
	 * (6h [M]), with no job 4 (b67_phy_ax_desense_ready())
	 */
	if (b67_phy_ax_watch_hps(wl))
		w->hps_ticks++;
	ten = !(++w->tens % B67_PHY_AX_TEMP_TICKS);
	long_run = !(++w->ticks % B67_PHY_AX_TEMP_LONG_TICKS);
	/* Only the runs of the jobs that run */
	if (!(w->jobs & B67_PHY_AX_JOB_TEMP)) {
		ten = false;
		long_run = false;
	}
	/* The hold is a timer: it runs on in a tick without jobs */
	if (w->hold)
		w->hold--;
	if (!b67_phy_ax_watch_ready(wl)) {
		w->idle++;
		w->missed += ten + long_run;
		b67_phy_ax_desense_skip(w, sta);
		return;
	}
	if ((w->jobs & B67_PHY_AX_JOB_DESENSE) &&
	    b67_phy_ax_desense_ready(wl))
		b67_phy_ax_desense(wl, sta);
	else
		b67_phy_ax_desense_skip(w, sta);
	if (long_run)
		b67_phy_ax_watch_temp(wl, false);
	if (ten)
		b67_phy_ax_watch_temp(wl, true);
}

/* The deadline one tick on */
static void b67_phy_ax_watch_next(struct b67_phy_ax_watch *w)
{
	w->frac += HZ * B67_PHY_AX_TICK;
	w->due += w->frac / B67_PHY_AX_TICK_DIV;
	w->frac %= B67_PHY_AX_TICK_DIV;
}

/* The next tick at its absolute time, which does not drift */
static void b67_phy_ax_watch_queue(struct b67_phy_ax_watch *w)
{
	unsigned long now = jiffies;

	b67_phy_ax_watch_next(w);
	/* Late by a whole tick or more: a tick from now, none caught up */
	if (time_before(w->due, now)) {
		w->due = now;
		w->frac = 0;
		b67_phy_ax_watch_next(w);
	}
	ieee80211_queue_delayed_work(w->wl->hw, &w->work, w->due - now);
}

static void b67_phy_ax_watch_work(struct work_struct *work)
{
	struct b67_phy_ax_watch *w = container_of(to_delayed_work(work),
						  struct b67_phy_ax_watch,
						  work);
	struct b67_wl *wl = w->wl;

	mutex_lock(&wl->mutex);
	b67_phy_ax_watch_tick(wl);
	mutex_unlock(&wl->mutex);
	b67_phy_ax_watch_queue(w);
}

int b67_phy_ax_watch_alloc(struct b67_wl *wl)
{
	struct b67_phy_ax_watch *w;

	if (!b67_modparam_ax_phywatch)
		return 0;
	w = kzalloc(sizeof(*w), GFP_KERNEL);
	if (!w)
		return -ENOMEM;
	w->left = bitmap_zalloc(b67_phy_ax_n_chanspecs +
				b67_phy_ax_n_wide_chanspecs, GFP_KERNEL);
	if (!w->left) {
		kfree(w);
		return -ENOMEM;
	}
	w->wl = wl;
	w->jobs = b67_modparam_ax_dbg_pwjobs & B67_PHY_AX_JOBS;
	INIT_DELAYED_WORK(&w->work, b67_phy_ax_watch_work);
	wl->phywatch = w;
	return 0;
}

void b67_phy_ax_watch_free(struct b67_wl *wl)
{
	struct b67_phy_ax_watch *w = wl->phywatch;

	if (!w)
		return;
	cancel_delayed_work_sync(&w->work);
	bitmap_free(w->left);
	kfree(w);
	wl->phywatch = NULL;
}

/*
 * At the end of an up, without the mutex: the ticks since the up count from
 * here, the 10-tick count goes on (5a.25 Q4 [M]). The init has left the
 * gain-init words at 0x454b and the CRS group's high byte at 0x20; job 4's
 * state is the one the core last left the chanspec in, as at a set: an up
 * after a down in 0x5f62 writes 0x5f62 and 0x36 (5a.25 Q9 6b [M], 10 of
 * 10), even when it calibrated. The counters' history is forgotten: the
 * first delta spans the up (Q9 [M]). With no station at the tick before,
 * the first tick steps out (Q9 6b [M]: stock at the 1st to 3rd). The totals
 * stay.
 */
void b67_phy_ax_watch_start(struct b67_wl *wl)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	bool in;

	if (!w)
		return;
	mutex_lock(&wl->mutex);
	w->ticks = 0;
	b67_phy_ax_desense_leave(w);
	w->home = wl->chanspec;
	w->cal_runs = wl->ax.cal_runs;
	in = b67_phy_ax_desense_here(wl) &&
	     b67_phy_ax_desense_left(w, w->home);
	w->desensed = false;
	w->hold = 0;
	if (in && b67_mac_suspend(wl)) {
		w->step_errs++;
	} else if (in) {
		b67_phy_ax_desense_restore(wl, true);
		b67_mac_resume(wl);
		w->desensed = true;
		w->hold = B67_PHY_AX_DESENSE_HOLD;
		w->up_restores++;
	}
	w->sta = false;
	w->fresh = false;
	w->reapply = false;
	b67_phy_ax_desense_forget(w);
	w->due = jiffies;
	w->frac = 0;
	mutex_unlock(&wl->mutex);
	b67_phy_ax_watch_queue(w);
}

/* At the down, before the mutex: no tick after it */
void b67_phy_ax_watch_stop(struct b67_wl *wl)
{
	if (wl->phywatch)
		cancel_delayed_work_sync(&wl->phywatch->work);
}

/*
 * After the init of a switch that succeeded, with the mutex and the MAC
 * suspended; the init has written 0x454b (b67_phy_ax_1674_setup()) and, at
 * 5 GHz, left the CRS group's high byte (b67_phy_ax_0324_setup()).
 *
 * A channel set restores the state the core last left the target chanspec
 * in (5a.25 Q14 6b [I], 15 of 15, the 4 whose state before differed among
 * them): 0x5f62 with the high byte 0x36, or 0x454b with 0x20 ([M], 20 of 20).
 * A set that calibrated resets it. At the levels that calibrate, b67's move
 * of a running BSS does at a first visit and at the first move back to the
 * up's chanspec (b67_phy_ax_cal_move()), where stock writes 0x454b and 0x20
 * whether or not it calibrates (Q14 6d [M], 4 of 5 left in 0x5f62); its
 * first visits wrote 0x454b too (channels.md E3c [M]). Such a set restarts
 * the count of the 120th tick, as an up does (Q4 6d [M]: j20c's run came
 * 120 ticks after its return's calibration, none 120 ticks after either
 * up). The hold starts again after a restored 0x5f62 ([M], 12 of 12), and
 * again at the first tick, which re-applies it.
 * The counters run on over a set ([M]: the deltas over a switch 23-1190
 * glitch, 12-88 badplcp), so the window stays; that tick reads them first.
 *
 * A scan's visit has none of it: stock's scans leave 0x454b (client5 and
 * cold1 [M]), and the window starts again. The way back home writes 0x5f62
 * again while desensed, the hold running on: what stock's way back does to
 * job 4 is [U].
 */
void b67_phy_ax_watch_switch(struct b67_wl *wl, bool visit)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	bool cal, run, in;

	if (!w)
		return;
	if (visit) {
		b67_phy_ax_desense_forget(w);
		return;
	}
	cal = wl->ax.cal_runs != w->cal_runs;
	w->cal_runs = wl->ax.cal_runs;
	if (cal)
		w->ticks = 0;
	w->fresh = true;
	if (wl->visit && wl->chanspec == w->home && !cal) {
		if (w->desensed) {
			b67_phy_ax_gain_init(wl, B67_PHY_AX_GAIN_INIT_IN);
			w->back_keeps++;
		}
		return;
	}
	b67_phy_ax_desense_leave(w);
	w->home = wl->chanspec;
	/* Neither where job 4 does not step nor without it: the init's */
	run = b67_phy_ax_desense_here(wl);
	in = run && !cal && b67_phy_ax_desense_left(w, w->home);
	w->desensed = in;
	w->hold = in ? B67_PHY_AX_DESENSE_HOLD : 0;
	w->reapply = in;
	if (!run)
		return;
	b67_phy_ax_desense_restore(wl, in);
	if (cal)
		w->cal_resets++;
	else
		w->restores[in]++;
}

/*
 * The state the last run found, written back at its end: what it keeps of it
 * sets the sensor path's gain, to compare with stock's runs at the channel
 */
static void b67_phy_ax_watch_dump_saved(struct seq_file *s,
					const struct b67_phy_ax_temp_saved *sv)
{
	unsigned int i;

	seq_printf(s, "tempsense read: P 0180 %04x 019e %04x 073e %04x 040f %04x 0394 %04x 0393 %04x 1100 %04x\n",
		   sv->r0180, sv->r019e, sv->gain0, sv->r040f, sv->r0394,
		   sv->r0393, sv->r1100);
	seq_puts(s, "tempsense read: P");
	for (i = 0; i < ARRAY_SIZE(sv->gain); i++)
		seq_printf(s, " %04x %04x", b67_phy_ax_temp_gain[i],
			   sv->gain[i]);
	seq_puts(s, "\ntempsense read: R");
	for (i = 0; i < ARRAY_SIZE(sv->radio); i++)
		seq_printf(s, " %04x %04x", b67_radio_ax_temp_regs[i],
			   sv->radio[i]);
	seq_putc(s, '\n');
}

/* debugfs phywatch: what the jobs found, with no access to the PHY */
void b67_phy_ax_watch_dump(struct b67_wl *wl, struct seq_file *s)
{
	struct b67_phy_ax_watch *w = wl->phywatch;
	const struct b67_phy_ax_temp *t = &w->temp;

	mutex_lock(&wl->mutex);
	seq_printf(s, "ticks %u since the up or a calibration, %u since the probe, without jobs %u\n",
		   w->ticks, w->tens, w->idle);
	seq_printf(s, "ticks skipped in power save %u\n", w->ps_ticks);
	seq_printf(s, "ticks with HPS out of power save %u\n", w->hps_ticks);
	seq_printf(s, "jobs: tempsense %s, desense step %s\n",
		   w->jobs & B67_PHY_AX_JOB_TEMP ? "on" : "off",
		   w->jobs & B67_PHY_AX_JOB_DESENSE ? "on" : "off");
	if (w->measured)
		seq_printf(s, "temperature %s%d.%03d C, V %s%d.%03d, ii %u %u %u %u\n",
			   t->mdeg < 0 ? "-" : "", abs(t->mdeg) / 1000,
			   abs(t->mdeg) % 1000, t->v < 0 ? "-" : "",
			   abs(t->v) / 1000, abs(t->v) % 1000, t->ii[0],
			   t->ii[1], t->ii[2], t->ii[3]);
	else
		seq_puts(s, "temperature none\n");
	if (w->measured)
		b67_phy_ax_watch_dump_saved(s, &t->saved);
	seq_printf(s, "tempsense runs: 10th tick %u, 120th tick %u, missed %u, failed %u\n",
		   w->runs[0], w->runs[1], w->missed, w->temp_errs);
	seq_printf(s, "desense %s, hold %u, station %u, %s; window %u %u\n",
		   w->desensed ? "in (0x5f62)" : "out (0x454b)", w->hold,
		   w->sta, b67_phy_ax_desense_on(wl) ? "on" : "off here",
		   w->win[0], w->win[1]);
	seq_printf(s, "steps in %u, out %u (early %u), re-applied %u, failed %u\n",
		   w->steps_in, w->steps_out, w->outs_early, w->reapplies,
		   w->step_errs);
	seq_printf(s, "state of 0x%04x; sets restored in %u, out %u, reset by a calibration %u; back from a scan in %u; ups restored in %u\n",
		   w->home, w->restores[1], w->restores[0], w->cal_resets,
		   w->back_keeps, w->up_restores);
	seq_printf(s, "CRS 0x%04x after the last step, moves %u\n", w->crs,
		   w->crs_moves);
	mutex_unlock(&wl->mutex);
}
