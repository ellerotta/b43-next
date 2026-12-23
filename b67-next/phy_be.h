/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PHY_BE_H_
#define B67_PHY_BE_H_

#include <linux/types.h>
#include <linux/workqueue.h>

#include "phy_ax.h"

struct b67_wl;

/* The noise measurements that the CCA's thresholds follow */
#define B67_BE_NOISE_RING	8

/* The state of the BCM6764's PHY, struct b67_wl's phy_be */
struct b67_phy_be {
	struct b67_wl *wl;
	u16 chanspec;			/* Of the last init or switch, or 0 */
	void __iomem *dsp;		/* The PHY DSP's data memory */
	/* Of the last init: what was measured, and what did not end in time */
	u16 rcal, rccal;
	s16 tssi[B67_PHY_AX_CORES];	/* The idle TSSI */
	unsigned int timeouts;
	/* The periodic job */
	struct delayed_work work;
	bool on;
	s8 noise[B67_PHY_AX_CORES];	/* The last one, in dBm */
	s8 ring[B67_PHY_AX_CORES][B67_BE_NOISE_RING];
	u8 ring_pos;
	s8 floor[B67_PHY_AX_CORES];	/* What the thresholds are for */
	u8 crs;				/* The threshold in force */
	unsigned int noise_runs, noise_errs, crs_moves;
};

#endif /* B67_PHY_BE_H_ */
