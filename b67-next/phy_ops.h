/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PHY_OPS_H_
#define B67_PHY_OPS_H_

#include <linux/bits.h>
#include <linux/types.h>

struct b67_wl;
struct seq_file;
enum b67_phy_ax_switch;

/* Of a chanspec that a PHY has data for */
#define B67_CHANDATA_WIDE		BIT(0)	/* Over 20 MHz */
#define B67_CHANDATA_NO_POWER		BIT(1)	/* Its TX power is unknown */

/*
 * What the rest of the driver asks of a chip's PHY: that of the AX chips is
 * in phy_ax.c, that of the BCM6764 in phy_be.c.
 */
struct b67_phy_ops {
	/* The state at the probe */
	void (*defaults)(struct b67_wl *wl);

	/*
	 * The chanspecs with data, by number, until one is not there: those
	 * of 20 MHz, then the wider. Whether one can be tuned.
	 */
	bool (*chandata)(unsigned int i, u16 *chanspec, u32 *flags);
	bool (*known)(u16 chanspec);

	/* The first set-up of an up, then the channel switches */
	int (*init_chanspec)(struct b67_wl *wl, u16 chanspec);
	int (*switch_chanspec)(struct b67_wl *wl, u16 chanspec,
			       enum b67_phy_ax_switch how);
	void (*switch_analog)(struct b67_wl *wl, bool on);
	bool (*cal_done)(struct b67_wl *wl, u16 chanspec);
	/* The PHY's part of an UL OFDMA schedule */
	int (*umsched)(struct b67_wl *wl, u16 chanspec, const u16 *list);

	/* TX power: a rate record's words, and the loop of the target */
	int (*power_cck)(const struct b67_wl *wl, u16 chanspec, int limit);
	/* Of a legacy OFDM rate, from 6 MBit/s; NULL: as the MCS alike */
	int (*power_ofdm)(const struct b67_wl *wl, u16 chanspec,
			  unsigned int bw, unsigned int rate, int limit);
	int (*power_mcs)(const struct b67_wl *wl, u16 chanspec,
			 unsigned int bw, unsigned int mcs, int limit,
			 unsigned int cores);
	int (*power_dbm)(const struct b67_wl *wl, u16 chanspec, int limit,
			 int *dbm);
	int (*power_target)(const struct b67_wl *wl, u16 chanspec, int limit,
			    int *qdbm);
	bool (*power_changes)(struct b67_wl *wl, u16 chanspec, int limit);
	int (*power_set)(struct b67_wl *wl, u16 chanspec, int limit);
	bool (*power_staged)(struct b67_wl *wl, u16 chanspec, int limit);
	int (*power_cut)(struct b67_wl *wl, u16 chanspec, int limit);
	bool (*power_settled)(struct b67_wl *wl, u16 *loop);
	void (*power_loop)(struct b67_wl *wl, u16 *est);
	void (*power_home)(struct b67_wl *wl, u16 chanspec);
	void (*power_resume)(struct b67_wl *wl, u16 chanspec, bool home);

	/* The periodic jobs; on the 802.11be cores the PHY's whole state too */
	int (*watch_alloc)(struct b67_wl *wl);
	void (*watch_free)(struct b67_wl *wl);
	void (*watch_start)(struct b67_wl *wl);
	void (*watch_stop)(struct b67_wl *wl);
	void (*watch_switch)(struct b67_wl *wl, bool visit);
	/* Whether the way back from a visit is to calibrate anew; or NULL */
	bool (*recal)(struct b67_wl *wl);
	void (*watch_dump)(struct b67_wl *wl, struct seq_file *s);

	/* The BSS colours */
	void (*bss_color)(struct b67_wl *wl, u8 color);
	void (*bss_color_write)(struct b67_wl *wl);
	void (*bss_color_change)(struct b67_wl *wl, u8 color);
	void (*sta_color)(struct b67_wl *wl, int color);

	/* The radar detector */
	void (*radar_fields)(struct b67_wl *wl, u16 chanspec);
	bool (*radar_extra)(struct b67_wl *wl, u16 chanspec);

	/* For debugfs */
	void (*dump)(struct b67_wl *wl, struct seq_file *s);
	void (*cores_regs)(struct b67_wl *wl, u16 *regs);
};

extern const struct b67_phy_ops b67_phy_ax_ops;
extern const struct b67_phy_ops b67_phy_be_ops;

#endif /* B67_PHY_OPS_H_ */
