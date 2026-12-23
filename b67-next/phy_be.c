// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The PHY of the BCM6764: rev 138 with the 20715 radio at 5 GHz, rev 136 with
 * the 20713 one at 2.4 GHz
 */

#include "b67.h"
#include "main.h"
#include "phy_be.h"

static void b67_phy_be_defaults(struct b67_wl *wl)
{
	wl->ax.txchain = B67_PHY_AX_CORE_MASK;
	wl->ax.rxchain = B67_PHY_AX_CORE_MASK;
}

static bool b67_phy_be_chandata(unsigned int i, u16 *chanspec, u32 *flags)
{
	return false;
}

static bool b67_phy_be_known(u16 chanspec)
{
	return false;
}

static int b67_phy_be_init_chanspec(struct b67_wl *wl, u16 chanspec)
{
	return -EOPNOTSUPP;
}

static int b67_phy_be_switch_chanspec(struct b67_wl *wl, u16 chanspec,
				      enum b67_phy_ax_switch how)
{
	return -EOPNOTSUPP;
}

static void b67_phy_be_switch_analog(struct b67_wl *wl, bool on)
{
}

static bool b67_phy_be_cal_done(struct b67_wl *wl, u16 chanspec)
{
	return false;
}

static int b67_phy_be_umsched(struct b67_wl *wl, u16 chanspec, const u16 *list)
{
	return -EOPNOTSUPP;
}

static int b67_phy_be_power_cck(u16 chanspec, int limit)
{
	return -EOPNOTSUPP;
}

static int b67_phy_be_power_mcs(u16 chanspec, unsigned int bw,
				unsigned int mcs, int limit, unsigned int cores)
{
	return -EOPNOTSUPP;
}

static int b67_phy_be_power_dbm(u16 chanspec, int limit, int *dbm)
{
	return -EOPNOTSUPP;
}

static int b67_phy_be_power_target(u16 chanspec, int limit, int *qdbm)
{
	return -EOPNOTSUPP;
}

static bool b67_phy_be_power_changes(struct b67_wl *wl, u16 chanspec, int limit)
{
	return false;
}

static int b67_phy_be_power_set(struct b67_wl *wl, u16 chanspec, int limit)
{
	return -EOPNOTSUPP;
}

static bool b67_phy_be_power_staged(struct b67_wl *wl, u16 chanspec, int limit)
{
	return false;
}

static int b67_phy_be_power_cut(struct b67_wl *wl, u16 chanspec, int limit)
{
	return -EOPNOTSUPP;
}

static bool b67_phy_be_power_settled(struct b67_wl *wl, u16 *loop)
{
	return false;
}

static void b67_phy_be_power_loop(struct b67_wl *wl, u16 *est)
{
}

static void b67_phy_be_power_home(struct b67_wl *wl, u16 chanspec)
{
}

static void b67_phy_be_power_resume(struct b67_wl *wl, u16 chanspec, bool home)
{
}

static int b67_phy_be_watch_alloc(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

static void b67_phy_be_watch_free(struct b67_wl *wl)
{
}

static void b67_phy_be_watch_start(struct b67_wl *wl)
{
}

static void b67_phy_be_watch_stop(struct b67_wl *wl)
{
}

static void b67_phy_be_watch_switch(struct b67_wl *wl, bool visit)
{
}

static void b67_phy_be_watch_dump(struct b67_wl *wl, struct seq_file *s)
{
}

static void b67_phy_be_bss_color(struct b67_wl *wl, u8 color)
{
}

static void b67_phy_be_bss_color_write(struct b67_wl *wl)
{
}

static void b67_phy_be_bss_color_change(struct b67_wl *wl, u8 color)
{
}

static void b67_phy_be_sta_color(struct b67_wl *wl, int color)
{
}

static void b67_phy_be_radar_fields(struct b67_wl *wl, u16 chanspec)
{
}

static bool b67_phy_be_radar_extra(struct b67_wl *wl, u16 chanspec)
{
	return false;
}

static void b67_phy_be_dump(struct b67_wl *wl, struct seq_file *s)
{
}

static void b67_phy_be_cores_regs(struct b67_wl *wl, u16 *regs)
{
}

const struct b67_phy_ops b67_phy_be_ops = {
	.defaults		= b67_phy_be_defaults,
	.chandata		= b67_phy_be_chandata,
	.known			= b67_phy_be_known,
	.init_chanspec		= b67_phy_be_init_chanspec,
	.switch_chanspec	= b67_phy_be_switch_chanspec,
	.switch_analog		= b67_phy_be_switch_analog,
	.cal_done		= b67_phy_be_cal_done,
	.umsched		= b67_phy_be_umsched,
	.power_cck		= b67_phy_be_power_cck,
	.power_mcs		= b67_phy_be_power_mcs,
	.power_dbm		= b67_phy_be_power_dbm,
	.power_target		= b67_phy_be_power_target,
	.power_changes		= b67_phy_be_power_changes,
	.power_set		= b67_phy_be_power_set,
	.power_staged		= b67_phy_be_power_staged,
	.power_cut		= b67_phy_be_power_cut,
	.power_settled		= b67_phy_be_power_settled,
	.power_loop		= b67_phy_be_power_loop,
	.power_home		= b67_phy_be_power_home,
	.power_resume		= b67_phy_be_power_resume,
	.watch_alloc		= b67_phy_be_watch_alloc,
	.watch_free		= b67_phy_be_watch_free,
	.watch_start		= b67_phy_be_watch_start,
	.watch_stop		= b67_phy_be_watch_stop,
	.watch_switch		= b67_phy_be_watch_switch,
	.watch_dump		= b67_phy_be_watch_dump,
	.bss_color		= b67_phy_be_bss_color,
	.bss_color_write	= b67_phy_be_bss_color_write,
	.bss_color_change	= b67_phy_be_bss_color_change,
	.sta_color		= b67_phy_be_sta_color,
	.radar_fields		= b67_phy_be_radar_fields,
	.radar_extra		= b67_phy_be_radar_extra,
	.dump			= b67_phy_be_dump,
	.cores_regs		= b67_phy_be_cores_regs,
};
