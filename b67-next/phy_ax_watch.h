/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PHY_AX_WATCH_H_
#define B67_PHY_AX_WATCH_H_

#include <linux/bits.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct b67_wl;
struct seq_file;

/* The four steps of a tempsense run (phy/periodic.md job 2 step 8 [M]) */
#define B67_PHY_AX_TEMP_STEPS		4

/* The jobs ax_dbg_pwjobs lets run (test only; both by default) */
#define B67_PHY_AX_JOB_TEMP		BIT(0)	/* The tempsense */
#define B67_PHY_AX_JOB_DESENSE		BIT(1)	/* Job 4's step */
#define B67_PHY_AX_JOBS			(B67_PHY_AX_JOB_TEMP | \
					 B67_PHY_AX_JOB_DESENSE)

/*
 * What a tempsense run read before its writes, and wrote back at its end
 * (job 2 steps 2-7 [M]); P 0x1100 is only read
 */
struct b67_phy_ax_temp_saved {
	u16 r0180, r019e, r040f, r0394, r0393, r1100, gain0;
	u16 gain[14];			/* Core 0's gain block, P 0x0727... */
	u16 radio[15];			/* The radio's core 0, R 0x00d4... */
};

/* What a tempsense run measured */
struct b67_phy_ax_temp {
	u32 ii[B67_PHY_AX_TEMP_STEPS];	/* Core 0's, P 0x06c3:0x06c2 */
	int v;				/* V of the run, in 1/1000 */
	int mdeg;			/* Its temperature, in 1/1000 °C */
	struct b67_phy_ax_temp_saved saved;
};

/*
 * The PHY's periodic jobs, with ax_phywatch: the tick, the tempsense of every
 * 10th and 120th tick, and job 4's short form, the desense step. Under
 * wl->mutex: all but the work.
 */
struct b67_phy_ax_watch {
	struct b67_wl *wl;
	struct delayed_work work;
	unsigned long due;		/* The next tick, in jiffies */
	unsigned int frac;		/* And its 1/10000 jiffies */
	u32 ticks;			/* Since the up or a set's calibration */
	u32 tens;			/* Since the probe: of the 10th */
	u32 idle;			/* Ticks with no job: not tuned... */
	u32 ps_ticks;			/* Skipped: a station in power save */
	u32 hps_ticks;			/* Run with HPS out of it: a scan */
	u32 jobs;			/* B67_PHY_AX_JOB_*, from the load */

	/* The tempsense: the last run that measured */
	struct b67_phy_ax_temp temp;
	bool measured;
	u32 runs[2];			/* Of the 10th and of the 120th tick */
	u32 missed;			/* Due on a tick with no job */
	u32 temp_errs;			/* No suspend, or no estimate */

	/* Job 4 */
	bool desensed;			/* The gain-init words are 0x5f62 */
	u8 hold;			/* Ticks to the step out */
	bool sta;			/* A station at the tick before */
	bool based;			/* The counters' last read is a base */
	bool fresh;			/* The first tick after a set */
	bool reapply;			/* And the set restored 0x5f62 */
	u16 glitch, badplcp;		/* At the last read */
	u32 win[2];			/* Glitch + 2 badplcp, ticks k-1, k-2 */
	u32 steps_in, steps_out;
	u32 outs_early;			/* Of the step outs: no station */
	u32 reapplies;			/* At the first tick after a set */
	u32 step_errs;			/* No suspend */
	u16 crs;			/* P 0x0324 after the last step */
	u32 crs_moves;			/* Steps that changed the group */
	/*
	 * The state per chanspec: in or not as the core last left it, those
	 * of 20 MHz first, then the wider, as the calibration's results
	 */
	unsigned long *left;
	u16 home;			/* The chanspec of the state */
	unsigned int cal_runs;		/* struct b67_phy_ax's, at the last */
	u32 restores[2];		/* Sets that restored out, in */
	u32 cal_resets;			/* Sets out by their calibration */
	u32 back_keeps;			/* 0x5f62 again after a scan */
	u32 up_restores;		/* Ups that restored 0x5f62 */
};

extern bool b67_modparam_ax_phywatch;
extern unsigned int b67_modparam_ax_dbg_pwjobs;

int b67_phy_ax_watch_alloc(struct b67_wl *wl);
void b67_phy_ax_watch_free(struct b67_wl *wl);
void b67_phy_ax_watch_start(struct b67_wl *wl);
void b67_phy_ax_watch_stop(struct b67_wl *wl);
void b67_phy_ax_watch_switch(struct b67_wl *wl, bool visit);
void b67_phy_ax_watch_tick(struct b67_wl *wl);
int b67_phy_ax_tempsense(struct b67_wl *wl, struct b67_phy_ax_temp *temp);
int b67_phy_ax_temp_mdeg(const u32 *ii, int *v);
void b67_phy_ax_watch_dump(struct b67_wl *wl, struct seq_file *s);

#endif /* B67_PHY_AX_WATCH_H_ */
