// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom 802.11ax wireless driver
  Spatial reuse (OBSS-PD) of the radio

  Moved out of beacon.c; the code and its copyright are that file's:

  Copyright (c) 2005 Martin Langer <martin-langer@gmx.de>
  Copyright (c) 2005 Stefano Brivio <stefano.brivio@polimi.it>
  Copyright (c) 2005-2009 Michael Buesch <m@bues.ch>
  Copyright (c) 2005 Danny van Dyk <kugelfang@gentoo.org>
  Copyright (c) 2005 Andreas Jaggi <andreas.jaggi@waterwave.ch>
  Copyright (c) 2010-2011 Rafał Miłecki <zajec5@gmail.com>
  Copyright (c) 2026 Alessio Ferri <alessio.ferri.3012@gmail.com>
  Copyright (c) 2026 Andreas Wendleder <andreas.wendleder@proton.me>
  Copyright (c) 2026 Ville Takio <ville+git@takio.fi>

*/

#include <linux/ieee80211.h>
#include <linux/minmax.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "b67.h"
#include "beacon.h"
#include "main.h"
#include "phy_ax.h"
#include "phy_common.h"
#include "sr.h"

/*
 * Spatial reuse (OBSS-PD), with ax_sr (sr-twt.md 2 and 4). The microcode
 * applies it itself [I] from shared memory: a block of thresholds and TX
 * power references at 0x3e4-0x3f0, which stock writes at every up with the
 * values below (2.2), two counters, an options word, and bit 1 of host flags
 * 2 (2.3). The thresholds are signed 16-bit dBm. Of the block, 0x3e6, 0x3e8
 * and 0x3ea are proven by writes (2.2, 2.8, 2.10); the others are inferred by
 * value and order (2.2 [I]). The SRG's two bitmaps alone are in PHY registers
 * (2.10 [M]); no other PHY, radio, table, PSM-X or D11 register write goes
 * with SR (2.4 [M]). Whether the microcode or the PHY tells an SRG PPDU by
 * them is not known [U]. Both cores run the same microcode, whose SHM it is;
 * only the 5 GHz core's was traced (Q-SR6).
 */
#define B67_SHM_SH_SR_NSRG_PDMIN	0x03E4
#define B67_SHM_SH_SR_NSRG_PDMAX	0x03E6
#define B67_SHM_SH_SR_SRG_PDMIN		0x03E8
#define B67_SHM_SH_SR_SRG_PDMAX		0x03EA
#define B67_SHM_SH_SR_TXPWRREF		0x03EC
/* The non-SRG and SRG txpwrref0, in an order that is not known */
#define B67_SHM_SH_SR_TXPWRREF0		0x03EE
#define B67_SHM_SH_SR_TXPWRREF0_2	0x03F0
#define B67_SHM_SH_SR_OPP_CNT		0x03F2	/* sr_opp_cnt */
#define B67_SHM_SH_SR_TX_CNT		0x03F4	/* sr_tx_cnt */
#define B67_SHM_SH_SR_OPTIONS		0x03F6
#define  B67_SR_OPTIONS_HE		0x0005	/* sr_config options 1 */
#define  B67_SR_OPTIONS_HE_VHT		0x0007	/* options 2: bit 1 VHT [I] */
#define  B67_SR_OPTIONS_SEEN		0x0007	/* Bits 0 and 2 are [U] */
#define B67_HOSTF2_SR			0x0002	/* Set by options 1 */

/* The block at stock's up, in dBm; -82 and -62 are 802.11's OBSS_PD min and non-SRG max [std] */
#define B67_SR_PD_MIN			(-82)
#define B67_SR_PD_MAX			(-62)
#define B67_SR_TXPWRREF			25
#define B67_SR_TXPWRREF0		5

static unsigned int modparam_ax_sr;
module_param_named(ax_sr, modparam_ax_sr, uint, 0644);
MODULE_PARM_DESC(ax_sr,
		 "802.11ax: spatial reuse (OBSS-PD) as mac80211's interfaces ask it, from its next change: 0 off (default), 1 on HE PPDUs, 2 on HE and VHT PPDUs");

/* What the interfaces ask, merged */
struct b67_sr_want {
	bool on;
	int nsrg_max;			/* dBm */
	u16 options;
	struct b67_sr_srg srg;
};

/* No SRG: its thresholds as at the up (sr-twt.md 2.2), no BSS in it */
static const struct b67_sr_srg b67_sr_srg_none = {
	.min = B67_SR_PD_MIN,
	.max = B67_SR_PD_MAX,
};

/*
 * The non-SRG OBSS-PD max of mac80211's settings, as mt7915's: -82 dBm plus
 * the Non-SRG OBSS PD Max Offset where it is present, -82 if non-SRG OBSS-PD
 * SR is disallowed, else -62, stock's default (sr-twt.md 4 [I]); at most -62
 * [std].
 */
static int b67_sr_nsrg_max(const struct ieee80211_he_obss_pd *pd)
{
	if (pd->sr_ctrl & IEEE80211_HE_SPR_NON_SRG_OBSS_PD_SR_DISALLOWED)
		return B67_SR_PD_MIN;
	if (pd->sr_ctrl & IEEE80211_HE_SPR_NON_SRG_OFFSET_PRESENT)
		return min(B67_SR_PD_MIN + pd->non_srg_max_offset,
			   B67_SR_PD_MAX);
	return B67_SR_PD_MAX;
}

/*
 * The SRG of mac80211's settings, where SRG Information is present: its
 * OBSS-PD min and max, -82 dBm plus their offsets, the max at most -62 dBm
 * (nl80211 takes offsets of 0 to 20) and the min at most the max [std]; its
 * BSS colour and partial BSSID bitmaps, octet 0 with bits 0-7 [std], whole, as
 * mt7915's (mt7915_mcu_set_obss_spr_bitmap()) [I]
 */
static void b67_sr_srg_of(struct b67_sr_srg *srg,
			  const struct ieee80211_he_obss_pd *pd)
{
	int max;

	if (!(pd->sr_ctrl & IEEE80211_HE_SPR_SRG_INFORMATION_PRESENT)) {
		*srg = b67_sr_srg_none;
		return;
	}
	max = min(B67_SR_PD_MIN + pd->max_offset, B67_SR_PD_MAX);
	*srg = (struct b67_sr_srg) {
		.on = true,
		.min = min(B67_SR_PD_MIN + pd->min_offset, max),
		.max = max,
		.colors = get_unaligned_le64(pd->bss_color_bitmap),
		.bssids = get_unaligned_le64(pd->partial_bssid_bitmap),
	};
}

static bool b67_sr_srg_same(const struct b67_sr_srg *a,
			    const struct b67_sr_srg *b)
{
	return a->on == b->on && a->min == b->min && a->max == b->max &&
	       a->colors == b->colors && a->bssids == b->bssids;
}

/*
 * An interface's settings into the merge: SR if each interface asks it, at
 * the lowest of their thresholds; an SRG if each has one, at the lowest of
 * its thresholds, of the BSSes in all of their bitmaps. The radio has one set
 * of words for all its BSSes (sr-twt.md 2.2, 2.10), so it takes what every one
 * of them allows (policy). mac80211 gives an AP's from hostapd's he_spr_*
 * options, a station's from its AP's SR Parameter Set element at the
 * association; an interface that is not HE asks none.
 */
static void b67_sr_take(struct b67_sr *sr, struct b67_sr_want *w,
			const struct ieee80211_bss_conf *conf)
{
	const struct ieee80211_he_obss_pd *pd = &conf->he_obss_pd;
	bool on = conf->he_support && pd->enable;
	struct b67_sr_srg srg;

	b67_sr_srg_of(&srg, pd);
	if (!sr->sources++) {
		sr->pd = *pd;
		w->on = on;
		w->nsrg_max = b67_sr_nsrg_max(pd);
		w->srg = srg;
		return;
	}
	if (memcmp(pd, &sr->pd, sizeof(*pd)))
		sr->differ = true;
	w->on = w->on && on;
	w->nsrg_max = min(w->nsrg_max, b67_sr_nsrg_max(pd));
	if (!w->srg.on || !srg.on) {
		w->srg = b67_sr_srg_none;
		return;
	}
	w->srg.min = min(w->srg.min, srg.min);
	w->srg.max = min(w->srg.max, srg.max);
	w->srg.colors &= srg.colors;
	w->srg.bssids &= srg.bssids;
}

/*
 * What the BSSes that are on and the associated station interface ask; in
 * AP+STA (ax_apsta), all of them.
 */
static void b67_sr_want(struct b67_wl *wl, struct b67_sr_want *w)
{
	const struct b67_ap *ap = &wl->ap;
	struct b67_sr *sr = &wl->sr;
	const struct b67_bss *bss;
	unsigned int n;

	memset(w, 0, sizeof(*w));
	sr->sources = 0;
	sr->differ = false;
	if (ap->on) {
		b67_for_each_bss_on(ap, bss, n)
			b67_sr_take(sr, w, &bss->vif->bss_conf);
	}
	if (wl->mgd.vif && wl->mgd.on)
		b67_sr_take(sr, w, &wl->mgd.vif->bss_conf);
	switch (READ_ONCE(modparam_ax_sr)) {
	case 1:
		w->options = B67_SR_OPTIONS_HE;
		break;
	case 2:
		w->options = B67_SR_OPTIONS_HE_VHT;
		break;
	default:
		w->on = false;
	}
	if (!w->on) {
		w->nsrg_max = B67_SR_PD_MAX;
		w->options = 0;
		w->srg = b67_sr_srg_none;
	}
}

static void b67_sr_word(struct b67_wl *wl, u16 offset, int val)
{
	b67_shm_write16(wl, B67_SHM_SHARED, offset, (u16)(s16)val);
}

static void b67_sr_flag(struct b67_wl *wl, bool on)
{
	b67_shm_maskset16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2,
			  (u16)~B67_HOSTF2_SR, on ? B67_HOSTF2_SR : 0);
}

/*
 * The SRG's thresholds (2.8 [M]) and bitmaps (2.10 [M]), at once for the
 * microcode: with the MAC suspended, as every PHY write of b67. A core that is
 * not tuned (a failed switch) or a MAC that does not suspend gets the up's
 * thresholds alone, and the bitmaps stay as they are, as after stock's up;
 * @srg is then none. Stock's up writes neither bitmap, nor does b67's PHY
 * init; whether they survive the core's reset is not known (2.10 [U]): every
 * on after an up writes them (b67_sr_down()).
 */
static void b67_sr_srg_write(struct b67_wl *wl, struct b67_sr_srg *srg)
{
	unsigned int i;

	if (!b67_mac_hold(wl)) {
		*srg = b67_sr_srg_none;
		b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMIN, srg->min);
		b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMAX, srg->max);
		return;
	}
	b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMIN, srg->min);
	b67_sr_word(wl, B67_SHM_SH_SR_SRG_PDMAX, srg->max);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		b67_phy_write(wl, B67_PHY_AX_SRG_COLORS + i,
			      (u16)(srg->colors >> (16 * i)));
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		b67_phy_write(wl, B67_PHY_AX_SRG_BSSIDS + i,
			      (u16)(srg->bssids >> (16 * i)));
	b67_mac_resume(wl);
}

/*
 * The words of @w, with the MAC on, as stock's (sr-twt.md 2.1, 2.4). Off, they
 * are as at stock's up and before SR: the flag clear (0x00a1 at the up,
 * mac-bringup.md U5), 0x3f6 = 0 (read 0 before SR, 2.2) and the block's
 * defaults. On, the block has the threshold, 0x3f6 the options word, and the
 * flag is set: both, as stock's options 1 writes both, until it is known
 * whether one alone enables SR (U-SR2). The order keeps the microcode from
 * SR with a block half written: the flag and 0x3f6 last when on, first when
 * off. Stock's order of the two is not known. The SRG's part, in its place in
 * the block, has its bitmaps too; off, none; @w has what was written. The
 * counters are not written: stock's up clears sr_opp_cnt only (2.2, 4-byte
 * word at 0x3f0).
 */
static void b67_sr_write(struct b67_wl *wl, struct b67_sr_want *w)
{
	if (!w->on) {
		b67_sr_flag(wl, false);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS, 0);
	}
	b67_sr_word(wl, B67_SHM_SH_SR_NSRG_PDMIN, B67_SR_PD_MIN);
	b67_sr_word(wl, B67_SHM_SH_SR_NSRG_PDMAX, w->nsrg_max);
	b67_sr_srg_write(wl, &w->srg);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF, B67_SR_TXPWRREF);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF0, B67_SR_TXPWRREF0);
	b67_sr_word(wl, B67_SHM_SH_SR_TXPWRREF0_2, B67_SR_TXPWRREF0);
	if (w->on) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS,
				w->options);
		b67_sr_flag(wl, true);
	}
}

/*
 * With the mutex held: the radio's SR as its interfaces ask it now, written if
 * it changed and the core is up: at a BSS's start and stop, at the
 * association, at the removal of the station interface, and at mac80211's
 * BSS_CHANGED_HE_OBSS_PD. ax_sr is read here. With it 0 from the load, nothing
 * is ever written. An up starts with SR off (b67_sr_down()).
 */
void b67_sr_update(struct b67_wl *wl)
{
	struct b67_sr *sr = &wl->sr;
	struct b67_sr_want w;

	/* Its words are not known of the 802.11be cores */
	if (!b67_cap(wl, B67_CAP_SR))
		return;
	b67_sr_want(wl, &w);
	if (!wl->up)
		return;
	if (!w.on && !sr->on)
		return;
	if (w.on && sr->on && !sr->test && w.nsrg_max == sr->nsrg_max &&
	    w.options == sr->options && b67_sr_srg_same(&w.srg, &sr->srg))
		return;
	b67_sr_write(wl, &w);
	sr->test = false;
	if (!w.on) {
		sr->on = false;
		sr->offs++;
		dev_info(&wl->core->dev, "spatial reuse off\n");
		return;
	}
	if (!sr->on)
		sr->ons++;
	sr->on = true;
	sr->nsrg_max = w.nsrg_max;
	sr->options = w.options;
	sr->srg = w.srg;
	dev_info(&wl->core->dev, "spatial reuse on, of %u interface%s: non-SRG OBSS-PD max %d dBm, SHM 0x%03x 0x%04x, host flags 2 0x%04x\n",
		 sr->sources, sr->sources == 1 ? "" : "s", w.nsrg_max,
		 B67_SHM_SH_SR_OPTIONS, w.options,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2));
	if (w.srg.on)
		dev_info(&wl->core->dev, "spatial reuse's SRG: OBSS-PD min %d max %d dBm, BSS colours 0x%016llx, partial BSSIDs 0x%016llx\n",
			 w.srg.min, w.srg.max, w.srg.colors, w.srg.bssids);
}

/*
 * At the down, with the mutex held and the core still up: SR off, so that
 * the next up starts without it, whether or not 0x3f6 survives a down (U-SR2).
 * mac80211's stop of the BSSes or the station's removal comes first, but not
 * in a restart; its replay gives them again.
 */
void b67_sr_down(struct b67_wl *wl)
{
	struct b67_sr *sr = &wl->sr;
	struct b67_sr_want off = {
		.nsrg_max = B67_SR_PD_MAX,
		.srg = b67_sr_srg_none,
	};

	if (!sr->on)
		return;
	if (wl->up)
		b67_sr_write(wl, &off);
	sr->on = false;
	sr->test = false;
	sr->offs++;
}

/*
 * debugfs: while SR is on, SHM 0x3f6 and the flag as given instead, for the A/B
 * of U-SR2 (sr-twt.md 6); @options -1 for its own again. The next change of
 * SR writes its own. Only the bits of 0x3f6 that stock was seen setting.
 */
int b67_sr_test(struct b67_wl *wl, int options, int flag)
{
	struct b67_sr *sr = &wl->sr;
	int err = 0;

	if (options < -1 || options > B67_SR_OPTIONS_SEEN || flag < 0 ||
	    flag > 1)
		return -EINVAL;
	mutex_lock(&wl->mutex);
	if (!wl->up || !sr->on) {
		err = -EPERM;
		goto out;
	}
	sr->test = options >= 0;
	sr->test_options = sr->test ? options : sr->options;
	sr->test_flag = sr->test ? flag : true;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SR_OPTIONS,
			sr->test_options);
	b67_sr_flag(wl, sr->test_flag);
	dev_info(&wl->core->dev, "spatial reuse%s: SHM 0x%03x 0x%04x, host flags 2 0x%04x\n",
		 sr->test ? " test" : "", B67_SHM_SH_SR_OPTIONS,
		 sr->test_options,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2));
out:
	mutex_unlock(&wl->mutex);
	return err;
}

/* Of the dump: the words' names, and whether a value is in dBm or a count */
static const struct {
	u16 offset;
	const char *name;
	char kind;			/* 'd' dBm, 'n' a count, else none */
} b67_sr_words[] = {
	{ B67_SHM_SH_SR_NSRG_PDMIN, "nsrg_pdmin", 'd' },
	{ B67_SHM_SH_SR_NSRG_PDMAX, "nsrg_pdmax", 'd' },
	{ B67_SHM_SH_SR_SRG_PDMIN, "srg_pdmin", 'd' },
	{ B67_SHM_SH_SR_SRG_PDMAX, "srg_pdmax", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF, "txpwrref", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF0, "txpwrref0", 'd' },
	{ B67_SHM_SH_SR_TXPWRREF0_2, "txpwrref0", 'd' },
	{ B67_SHM_SH_SR_OPP_CNT, "sr_opp_cnt", 'n' },
	{ B67_SHM_SH_SR_TX_CNT, "sr_tx_cnt", 'n' },
	{ B67_SHM_SH_SR_OPTIONS, "options", 0 },
	{ B67_SHM_SH_HOSTF2, "host flags 2", 0 },
};

/*
 * debugfs: the state, mac80211's settings of the first interface that asks,
 * and the words of a core that is up, read now: the counters are live; the
 * SRG's PHY registers if it is tuned
 */
void b67_sr_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_sr *sr = &wl->sr;
	const struct ieee80211_he_obss_pd *pd = &sr->pd;
	u16 colors[B67_PHY_AX_SRG_REGS], bssids[B67_PHY_AX_SRG_REGS];
	unsigned int i;
	u16 val;

	mutex_lock(&wl->mutex);
	seq_printf(s, "ax_sr %u, SR %s", READ_ONCE(modparam_ax_sr),
		   sr->on ? "on" : "off");
	if (sr->on)
		seq_printf(s, ": non-SRG OBSS-PD max %d dBm, options 0x%04x",
			   sr->nsrg_max, sr->options);
	if (sr->on && sr->srg.on)
		seq_printf(s, ", SRG OBSS-PD min %d max %d dBm, BSS colours 0x%016llx, partial BSSIDs 0x%016llx",
			   sr->srg.min, sr->srg.max, sr->srg.colors,
			   sr->srg.bssids);
	if (sr->test)
		seq_printf(s, ", test options 0x%04x and flag %u",
			   sr->test_options, sr->test_flag);
	seq_printf(s, "; %u times on, %u off\n", sr->ons, sr->offs);
	seq_printf(s, "of %u interface%s", sr->sources,
		   sr->sources == 1 ? "" : "s");
	if (sr->sources)
		seq_printf(s, ", the first's: enable %u, SR Control 0x%02x, non-SRG max offset %u, SRG offsets %u to %u, SRG colours %*phN, SRG partial BSSIDs %*phN%s",
			   pd->enable, pd->sr_ctrl, pd->non_srg_max_offset,
			   pd->min_offset, pd->max_offset,
			   (int)sizeof(pd->bss_color_bitmap),
			   pd->bss_color_bitmap,
			   (int)sizeof(pd->partial_bssid_bitmap),
			   pd->partial_bssid_bitmap,
			   sr->differ ? "; others differ" : "");
	seq_putc(s, '\n');
	if (!wl->up) {
		seq_puts(s, "SHM not read: the core is down\n");
		goto out;
	}
	for (i = 0; i < ARRAY_SIZE(b67_sr_words); i++) {
		val = b67_shm_read16(wl, B67_SHM_SHARED,
				     b67_sr_words[i].offset);
		seq_printf(s, "SHM 0x%03x %s 0x%04x", b67_sr_words[i].offset,
			   b67_sr_words[i].name, val);
		if (b67_sr_words[i].kind == 'd')
			seq_printf(s, " (%d dBm)", (s16)val);
		else if (b67_sr_words[i].kind == 'n')
			seq_printf(s, " (%u)", val);
		seq_putc(s, '\n');
	}
	if (!b67_mac_hold(wl)) {
		seq_puts(s, "PHY not read\n");
		goto out;
	}
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++) {
		colors[i] = b67_phy_read(wl, B67_PHY_AX_SRG_COLORS + i);
		bssids[i] = b67_phy_read(wl, B67_PHY_AX_SRG_BSSIDS + i);
	}
	b67_mac_resume(wl);
	seq_printf(s, "PHY 0x%04x SRG BSS colours", B67_PHY_AX_SRG_COLORS);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		seq_printf(s, " 0x%04x", colors[i]);
	seq_printf(s, "\nPHY 0x%04x SRG partial BSSIDs", B67_PHY_AX_SRG_BSSIDS);
	for (i = 0; i < B67_PHY_AX_SRG_REGS; i++)
		seq_printf(s, " 0x%04x", bssids[i]);
	seq_putc(s, '\n');
out:
	mutex_unlock(&wl->mutex);
}
