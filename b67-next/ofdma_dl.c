// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom 802.11ax wireless driver
  DL OFDMA: its users, as they join, leave and move with the channel

  Moved out of main.c; the code and its copyright are that file's:

  Copyright (c) 2005 Martin Langer <martin-langer@gmx.de>
  Copyright (c) 2005 Stefano Brivio <stefano.brivio@polimi.it>
  Copyright (c) 2005-2009 Michael Buesch <m@bues.ch>
  Copyright (c) 2005 Danny van Dyk <kugelfang@gentoo.org>
  Copyright (c) 2005 Andreas Jaggi <andreas.jaggi@waterwave.ch>
  Copyright (c) 2010-2011 Rafał Miłecki <zajec5@gmail.com>
  Copyright (c) 2026 Alessio Ferri <alessio.ferri.3012@gmail.com>
  Copyright (c) 2026 Andreas Wendleder <andreas.wendleder@proton.me>
  Copyright (c) 2026 Ville Takio <ville+git@takio.fi>

  SDIO support
  Copyright (c) 2009 Albert Herranz <albert_herranz@yahoo.es>

  Some parts of the code in this file are derived from the ipw2200
  driver  Copyright(c) 2003 - 2004 Intel Corporation.

*/

#include <linux/bitfield.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <net/mac80211.h>

#include "b67.h"
#include "beacon.h"
#include "main.h"
#include "ofdma.h"
#include "rc.h"
#include "xmit.h"

/* After how long a switch of users goes on with frames in flight */
#define B67_OFDMA_DRAIN_MS		500
/*
 * How long the switch of a move waits for the users' frames in flight
 * (b67_ofdma_move()): the stock driver's users' queues were empty at its
 * switch (ofdma-dl.md 16.16.13 (j), U6 [M]); the time is inferred, as the
 * drain of 230 MPDUs in 15 ms (U6 [M]) with room, and short of the beacon
 * interval after the count's last beacon. Also how long users that a move
 * kept wait after its switch for mac80211's new bandwidths, which come right
 * after it (b67_ofdma_step()).
 */
#define B67_OFDMA_MOVE_MS		50
/* PSM-X's fewest users of an HE MU PPDU (MINU), in two words */
#define B67_SHM_SH_X_MINU		0x18A0
#define B67_SHM_SH_X_MINU_2		0x18A2
#define B67_SHM_SH_X_UNK_01C		0x001C

/*
 * PSM-X's fewest users, as the stock driver's `msched mindlusers` writes them
 * with the MAC running: both words, then 0x1c read and written, which read 0
 * and was written 0 in every capture (ofdma-dl.md 16.16.13 U6 [M]; what the
 * write does is not known, and b67_phy_ax_psmx_init() writes it so). Above
 * the number of the users their HE MU PPDUs stop at once, and the frames on
 * their queues go out as SU PPDUs from them; at B67_OFDMA_USERS_MIN they are
 * as the up has them. With the mutex held.
 */
static void b67_ofdma_minu(struct b67_wl *wl, u8 minu)
{
	struct b67_ofdma *o = &wl->ap.ofdma;

	if ((o->minu ?: B67_OFDMA_USERS_MIN) == minu)
		return;
	b67_shmx_write16(wl, B67_SHM_SH_X_MINU, minu);
	b67_shmx_write16(wl, B67_SHM_SH_X_MINU_2, minu);
	b67_shmx_read16(wl, B67_SHM_SH_X_UNK_01C);
	b67_shmx_write16(wl, B67_SHM_SH_X_UNK_01C, 0);
	o->minu = minu;
}

/*
 * Whether DL or UL OFDMA may run on a chanspec, as far as its band goes: on 2.4
 * GHz at 40 MHz alone, where the stock driver has both (ofdma-dl.md 16.24,
 * ofdma-ul.md 14.11 [M]); at 20 MHz, at which no capture has either, each has
 * its own check: no layout (b67_tx_layout()) and no width (b67_ul_wide()).
 */
bool b67_ofdma_chan(u16 chanspec)
{
	return !b67_chanspec_2g(chanspec) ||
	       b67_chanspec_bw(chanspec) == IEEE80211_STA_RX_BW_40;
}

/*
 * Whether stations of BSS, one of ours, may be users: the first, or another
 * one that is on, also a nontransmitted one. No capture has the stock driver's
 * DL OFDMA in a BSS in addition (ofdma-dl.md 16.14.2 D10 [U]). A user's BSS is
 * in its link record, as any client's: the BSS index in word 0, with
 * B67_LINK_BSS_MBSS in a BSS in addition (b67_sta_bss(); records.md 5, ap.md
 * 5.1 [M]), next to the colour and the AID; the TX headers have the slot alone
 * (ofdma-dl.md 16.2 [M]). The microcode is taken to have the transmitter's
 * address from there too [I]: with b67's users in a BSS in addition all RTS,
 * NDPAs and Basic triggers (b67_ul_fit()) had that BSS's, and the block acks
 * came as in the first BSS [M], so the trigger frame in the A-MPDUs that asks
 * for them (16.18.8 [I]) has it as well. No nontransmitted one was tried [U]:
 * if its frames have another address, no block ack comes, and b67_tx_mu_run()
 * has the users leave.
 *
 * Another BSS's colour must be the first's, as in all BSSes of a radio of the
 * stock driver's (ap.md 2.7.1 [M]): the PHY's own one is the first's
 * (b67_conf_color()), and whether it takes HE TB PPDUs of another colour, the
 * block acks and UL OFDMA's, is not known [U]. So the users leave while a colour
 * change is done in one BSS and not in the other. With the mutex held.
 */
static bool b67_ofdma_bss_fit(const struct b67_wl *wl,
			      const struct b67_bss *bss)
{
	const struct b67_bss *first = wl->ap.first;

	return bss == first ||
	       (bss->on && b67_rec_color(bss->vif, &bss->beacon) ==
			   b67_rec_color(first->vif, &first->beacon));
}

/*
 * What DL and UL OFDMA both ask for: a BSS that is on, on such a chanspec (also
 * read without the mutex); an authorized HE station of a BSS that may have
 * users (b67_ofdma_bss_fit()), without a TWT agreement (twt.c); records at the
 * BSS's bandwidth, with no new one waiting for them, of a station whose OM
 * Control has not narrowed it to 20 MHz, for which no layout and no RU is
 * known. One at 40 MHz in a wider BSS stays a user, and so does one of DL
 * OFDMA whose OM Control disabled UL MU: the microcode has both in the link
 * record (b67_sta_om()), and sends such a station SU PPDUs from its queue,
 * where the stock driver changes nothing (ofdma-dl.md 16.22 [M]).
 */
bool b67_ofdma_bss(const struct b67_wl *wl)
{
	return READ_ONCE(wl->ap.on) &&
	       b67_ofdma_chan(READ_ONCE(wl->chanspec));
}

bool b67_ofdma_he(const struct b67_wl *wl, const struct b67_sta *s)
{
	if (s->twt || s->twt_gated)
		return false;
	return s->rates && s->authorized && b67_ofdma_bss_fit(wl, s->bss) &&
	       s->format == B67_FORMAT_HE;
}

bool b67_ofdma_bw(const struct b67_wl *wl, const struct b67_sta *s)
{
	return !b67_sta_bw_waits(wl, s) &&
	       b67_sta_bw(wl, s) == b67_chanspec_bw(wl->chanspec) &&
	       FIELD_GET(B67_OM_BW, s->link_om) != IEEE80211_STA_RX_BW_20;
}

/*
 * Whether a station's last OM Control narrows it to 20 MHz, also before its
 * link record has it (b67_sta_om()). No user of DL OFDMA has such a record,
 * as none has another bandwidth than the BSS's (ofdma-dl.md 16.16.13 Q7, Q8
 * [M]): one leaves first, with the record that it has, and the OM Control
 * follows once it is none (b67_ofdma_off(), b67_stas_om()). That is b67's
 * rule: the stock driver's user narrowed to 40 MHz in a BSS of 80 MHz stayed
 * one, by its record alone (16.22 [M]); one at 20 MHz was not captured [U]. A
 * user's record of 20 MHz in a BSS of 40 MHz, written with its frames in
 * flight, stalled the TX of b67 with UL OFDMA on.
 */
bool b67_ofdma_narrow(const struct b67_wl *wl, const struct b67_sta *s)
{
	return b67_sta_om_bw(s, b67_chanspec_bw(wl->chanspec)) ==
	       IEEE80211_STA_RX_BW_20;
}

/*
 * DL OFDMA, as the stock driver has it with its policy AUTO (ofdma-dl.md 16.3,
 * 16.12, 16.14): once enough HE stations are authorized, each gets a TX queue
 * for its frames (b67_tx_frame() says which), and bits in word 10 of its
 * link record, as the layout of their number at the bandwidth has them. The
 * hardware sends them in HE MU PPDUs as it sees fit. The settings of the up for
 * it are those of b67_phy_ax_psmx_init(), which writes them always.
 *
 * The stock driver made both users in one pass, after the second one's key and
 * 4-way handshake (16.14 Q13); here once mac80211 authorizes it, in
 * b67_ofdma_work(). The users are the stations that may be ones, as many as
 * the chip's max_dl_users and the layouts allow. Not known, and so done as it
 * seems safe: which station is which user of the layout (stock's rule is not
 * the order of association, the slot, the AID or the order of the copies,
 * 16.14 Q11; here the order of association, so that it is the same each time),
 * and how users leave or others join (here all leave once the users would not
 * be the same, then those that would be join). They are all of one BSS, the
 * first or another one (b67_ofdma_pick()). Not done: DL OFDMA to stations of
 * several BSSes at once, and to other stations.
 *
 * Also read without the mutex, for the TX statuses.
 */
bool b67_ofdma_on(const struct b67_wl *wl)
{
	return b67_dlofdma(wl) && b67_ofdma_bss(wl);
}

/*
 * Whether a user stays one through a move that keeps the users: as
 * b67_ofdma_fit(), at any bandwidth. Whether ax_txbf is on is no matter: the
 * stock driver admits, sounds and serves its users the same with txbf 0, which
 * is only the beamforming bit of the rate entries (ofdma-dl.md 16.23 [M]). But
 * the microcode does sound a user, and such a sounding has wedged the MAC
 * (DLSOUND.md): after a stall with users there are none until the module is
 * reloaded (b67_watch_txbf()). An HE beamformee has LDPC (b67_rc_bfee()): a
 * user's MCS and streams in an HE MU PPDU are those of its record's entry 0
 * (ofdma-dl.md 16.6 [M]), but its coding there is not known (16.13 U4), and
 * no station of BCC was a user of the stock driver's. Nor is a station whose
 * A-MPDUs the hardware alone keeps short (B67_AMPDU_LEN): whether it does in an
 * HE MU PPDU is not known [U], and one of 8 to 32 KB would leave most of its RU
 * to padding. Nor one that a user's mask leaves no HE rate: entry 0's MCS is
 * then one of VHT or HT, which may be above those of HE that the station has.
 * Nor one whose mask leaves HE the GI of 3.2 us alone, which no HE MU PPDU was
 * seen with (b67_rc_gis()): it is refused where DL OFDMA may run
 * (b67_op_set_bitrate_mask()), so that is one of a 2.4 GHz BSS at 20 MHz that
 * went to 40 MHz since.
 */
static bool b67_ofdma_stays(struct b67_wl *wl, struct b67_sta *s)
{
	const struct ieee80211_sta *sta = b67_sta_to_sta(s);

	return b67_ofdma_he(wl, s) && !READ_ONCE(s->mu_benched) &&
	       b67_rc_bfee(sta, s->format) &&
	       s->rc.format == B67_FORMAT_HE &&
	       !b67_rc_mask_longest(b67_sta_mask(wl, s)) &&
	       b67_sta_ampdu_log(s) >= IEEE80211_HE_HT_MAX_AMPDU_FACTOR &&
	       !READ_ONCE(wl->watch.txbf_off);
}

/*
 * Whether a station may be a user: as the stock driver's, an authorized HE SU
 * beamformee of any BSS whose records are at the BSS's bandwidth, and
 * whose word 10 is the one that the bits were seen added to; not while its HE
 * MU PPDUs went without a block ack (b67_tx_mu_run()), nor while a new
 * bandwidth waits for its records (b67_stas_relink()), nor while its rates are
 * at their start after a move (b67_ofdma_settled()). The
 * bandwidth is that of its records (b67_sta_bw()). So a station of 20 MHz in
 * a wider BSS is never a user, whatever its 242-tone RU bits (B4, B5 of HE
 * PHY byte 0): that is b67's rule, not the stock driver's, whose DL OFDMA of
 * such a station was never captured (rates-vht-he.md 9.11 [U]). Of one that its
 * OM Control narrowed, b67_ofdma_bw() and b67_ofdma_narrow() have the rule.
 */
static bool b67_ofdma_fit(struct b67_wl *wl, struct b67_sta *s)
{
	return b67_ofdma_stays(wl, s) && b67_ofdma_bw(wl, s) &&
	       !b67_ofdma_narrow(wl, s) && !READ_ONCE(s->readmit);
}

/*
 * Of a TX status with acked MPDUs of a station whose rates began anew at a
 * move, once they counted it (b67_tx_status_rates()); BHs are off. The
 * station may be a user of DL OFDMA again once its rates at the BSS's
 * bandwidth are past their start: an HE MU PPDU has entry 0 of a user's rate
 * record (ofdma-dl.md 16.6 [M]), and the stock driver's users began at its
 * top after its step back to 80 MHz, where one's parts failed for 383 ms
 * until the rate had stepped down (16.16.13 U6 [M]). A re-admitted user's MU
 * rate from the rate of its SU PPDUs is inferred [I]. The rates of one that its
 * OM Control narrowed are past their start at its bandwidth.
 */
void b67_ofdma_settled(struct b67_wl *wl, struct b67_sta *s)
{
	u16 chanspec = READ_ONCE(wl->chanspec);

	if (!b67_rc_settled(&s->rc,
			    b67_sta_om_bw(s, b67_chanspec_bw(chanspec))))
		return;
	WRITE_ONCE(s->readmit, false);
	b67_ap_ofdma_dirty(&wl->ap);
}

/* The station of a user, while it is the one that it was */
struct b67_sta *b67_ofdma_sta(struct b67_wl *wl, unsigned int i)
{
	const struct b67_ofdma *o = &wl->ap.ofdma;
	struct b67_sta *s;

	if (o->slot[i] < 0)
		return NULL;
	s = wl->ap.sta[o->slot[i]];
	return s && s->gen == o->gen[i] ? s : NULL;
}

/* Whether a station is a user, joining, on or leaving */
bool b67_ofdma_has(struct b67_wl *wl, const struct b67_sta *s)
{
	const struct b67_ofdma *o = &wl->ap.ofdma;
	unsigned int i;

	if (o->state == B67_OFDMA_OFF)
		return false;
	for (i = 0; i < o->layout->users; i++)
		if (b67_ofdma_sta(wl, i) == s)
			return true;
	return false;
}

/* Whether a station is a user that a move keeps */
bool b67_ofdma_moving(struct b67_wl *wl, const struct b67_sta *s)
{
	enum b67_ofdma_state state = wl->ap.ofdma.state;

	return (state == B67_OFDMA_MOVING || state == B67_OFDMA_MOVED) &&
	       b67_ofdma_has(wl, s);
}

/*
 * No users any more: a new bandwidth or OM Control of one that left, which
 * waited for that, goes to its record now (b67_stas_relink(), b67_stas_om())
 */
static void b67_ofdma_off(struct b67_wl *wl)
{
	struct b67_sta *s;
	unsigned int slot;

	wl->ap.ofdma.state = B67_OFDMA_OFF;
	b67_for_each_sta(&wl->ap, s, slot)
		if (s->rates && (b67_sta_bw_waits(wl, s) ||
				 (s->format == B67_FORMAT_HE &&
				  b67_sta_om(wl, s) != s->link_om))) {
			b67_ap_links_dirty(&wl->ap);
			return;
		}
}

/*
 * The users that BSS would have: of its stations that may be, those that
 * associated first, in that order, as many as a layout at the bandwidth has and
 * the chip takes, and B67_OFDMA_USERS_MIN at least. Returns their layout, or
 * NULL for none.
 */
static const struct b67_dl_layout *
b67_ofdma_pick_bss(struct b67_wl *wl, const struct b67_bss *bss,
		   struct b67_sta **pick)
{
	const struct b67_dl_layout *layout = NULL;
	unsigned int slot, i, max, n = 0;
	struct b67_sta *s;

	memset(pick, 0, B67_DL_USERS_MAX * sizeof(*pick));
	max = min_t(unsigned int, wl->chip->max_dl_users,
		    B67_DL_USERS_MAX);
	b67_for_each_sta(&wl->ap, s, slot) {
		if (s->bss != bss || !b67_ofdma_fit(wl, s))
			continue;
		for (i = 0; s && i < max; i++)
			if (!pick[i] || s->assoc < pick[i]->assoc)
				swap(s, pick[i]);
	}
	while (n < max && pick[n])
		n++;
	for (; n >= B67_OFDMA_USERS_MIN; n--) {
		layout = b67_tx_layout(wl->chanspec, n);
		if (layout)
			break;
	}
	/* Those after its users are none */
	for (i = layout ? layout->users : 0; i < B67_DL_USERS_MAX; i++)
		pick[i] = NULL;
	return layout;
}

/*
 * The users anew, all of one BSS, as an HE MU PPDU has one BSS colour and one
 * transmitter: of that with the most, and of several with as many the one that
 * had them first, by the association of the last of them, so that a pair that
 * comes later in another BSS ends none. Returns their layout, or NULL for none:
 * also while a move comes (b67_ofdma_next()), whose users are those of before.
 */
static const struct b67_dl_layout *
b67_ofdma_pick(struct b67_wl *wl, struct b67_sta **pick)
{
	const struct b67_dl_layout *layout = NULL, *l;
	struct b67_sta *s[B67_DL_USERS_MAX];
	const struct b67_bss *bss;
	unsigned int n, last;

	memset(pick, 0, B67_DL_USERS_MAX * sizeof(*pick));
	if (!b67_ofdma_on(wl) || wl->ap.ofdma.next)
		return NULL;
	b67_for_each_bss_on(&wl->ap, bss, n) {
		l = b67_ofdma_pick_bss(wl, bss, s);
		if (!l || (layout && l->users < layout->users))
			continue;
		last = l->users - 1;
		if (layout && l->users == layout->users &&
		    s[last]->assoc > pick[last]->assoc)
			continue;
		layout = l;
		memcpy(pick, s, sizeof(s));
	}
	return layout;
}

/* A station's link record as a user's, with its bits of word 10, or 0 */
static bool b67_ofdma_user(struct b67_wl *wl, struct b67_sta *s,
			   u16 dl_link)
{
	int err;

	s->dl_link = dl_link;
	err = b67_sta_link(wl, b67_sta_to_sta(s), true);
	if (err) {
		dev_err(&wl->core->dev, "no link record of DL OFDMA for the station in slot %u (%d)\n",
			s->slot, err);
		wl->ap.ofdma.failed++;
	}
	return !err;
}

/*
 * With their frames shut: the link records of the users that are there, in the
 * order of their slots as the stock driver's (ofdma-dl.md 16.3.2), with the
 * bits of their layout or without; then their queues. Returns whether all were
 * written.
 */
static bool b67_ofdma_link(struct b67_wl *wl, struct b67_sta **s,
			   bool join)
{
	const struct b67_dl_layout *layout = wl->ap.ofdma.layout;
	unsigned int slot, i;
	bool done = true;

	for (slot = 0; slot < B67_STAS; slot++)
		for (i = 0; i < layout->users; i++)
			if (s[i] && s[i]->slot == slot)
				done &= b67_ofdma_user(wl, s[i], join ?
						       layout->user[i].link :
						       0);
	for (i = 0; i < layout->users; i++)
		if (s[i])
			b67_tx_switched(wl->tx, s[i]->slot,
					join && done ? layout : NULL, i);
	return done;
}

/*
 * The users leave, as the stock driver's under load (ofdma-dl.md 16.16.13 U6
 * [M]): no HE MU PPDU from now on, the frames on their queues drain as SU
 * PPDUs, then their link records are written (b67_ofdma_step()). One more than
 * the users for any number of them is inferred.
 */
static void b67_ofdma_leave(struct b67_wl *wl, struct b67_sta **s)
{
	struct b67_ofdma *o = &wl->ap.ofdma;
	unsigned int i;

	b67_ofdma_minu(wl, o->layout->users + 1);
	for (i = 0; i < o->layout->users; i++)
		if (s[i]) {
			b67_tx_switch(wl->tx, s[i]->slot);
			b67_om_step(s[i], B67_OM_STEP_DL);
		}
	o->state = B67_OFDMA_LEAVING;
	o->since = jiffies;
}

/* A join that does not go on: none of their link records was written */
static void b67_ofdma_unjoin(struct b67_wl *wl, struct b67_sta **s)
{
	unsigned int i;

	for (i = 0; i < wl->ap.ofdma.layout->users; i++)
		if (s[i])
			b67_tx_switched(wl->tx, s[i]->slot, NULL, 0);
	b67_ofdma_off(wl);
}

/* Whether the users are shut: their frames in flight are done, or LATE */
static bool b67_ofdma_drained(struct b67_wl *wl, const u8 *slots,
			      unsigned int n, bool late)
{
	if (b67_tx_shut(wl->tx, slots, n, false))
		return true;
	if (late) {
		b67_tx_shut(wl->tx, slots, n, true);
		wl->ap.ofdma.forced++;
	}
	return late;
}

/* The users that are there, or NULL, and their slots; returns how many */
static unsigned int b67_ofdma_users(struct b67_wl *wl, struct b67_sta **s,
				    u8 *slots)
{
	unsigned int i, n = 0;

	for (i = 0; i < wl->ap.ofdma.layout->users; i++) {
		s[i] = b67_ofdma_sta(wl, i);
		if (s[i])
			slots[n++] = s[i]->slot;
	}
	return n;
}

/* Whether two layouts give each user the same queue and bits of word 10 */
static bool b67_ofdma_same(const struct b67_dl_layout *a,
			   const struct b67_dl_layout *b)
{
	unsigned int i;

	if (!a || !b || a->users != b->users)
		return false;
	for (i = 0; i < a->users; i++)
		if (a->user[i].txq != b->user[i].txq ||
		    a->user[i].link != b->user[i].link)
			return false;
	return true;
}

/*
 * Whether a move to CHANSPEC keeps the users: of the same primary channel, at
 * a bandwidth whose layout of their number gives each the queue and the bits
 * that it has. The stock driver kept its two users so at 40 <-> 80 MHz under
 * load (ofdma-dl.md 16.16.13 (j) [M]); 20 MHz has no layout, and the users
 * leave before the switch (16.16.13 U6 [M]).
 */
static bool b67_ofdma_keeps(const struct b67_wl *wl, u16 chanspec)
{
	const struct b67_dl_layout *layout = wl->ap.ofdma.layout;

	return b67_phy_ax_primary(chanspec) ==
	       b67_phy_ax_primary(wl->chanspec) &&
	       b67_ofdma_same(layout, b67_tx_layout(chanspec, layout->users));
}

/*
 * Whether a user's bandwidth is at the BSS's after a move: mac80211 narrows the
 * stations' before the switch and widens them after it
 * (chan.c ieee80211_chan_bw_change()). Not if its OM Control narrows it to 20
 * MHz: it leaves rather than have its record so (b67_ofdma_narrow()).
 */
static bool b67_ofdma_ready(const struct b67_wl *wl, const struct b67_sta *s)
{
	return b67_sta_rx_bw(s) >= b67_chanspec_bw(wl->chanspec) &&
	       !b67_ofdma_narrow(wl, s);
}

/*
 * After the switch of a move that keeps the users, once mac80211 has their
 * bandwidths: their link records at the BSS's new one, as the stock driver's
 * (ofdma-dl.md 16.16.13 (j) [M]). In one suspend: 48 bytes after command 9
 * for each, from the last slot to the first, in which only the bandwidth
 * changes; then the fixed-rate slot's 48 bytes, and their rate records at the
 * new bandwidth. Their frames, held since before the switch
 * (b67_ofdma_move()), go to their queues after the resume. Returns whether
 * all link records were written.
 */
static bool b67_ofdma_relink(struct b67_wl *wl, struct b67_sta **s)
{
	struct b67_ofdma *o = &wl->ap.ofdma;
	unsigned int slot, i;
	bool done = true;
	int err;
	u8 was;

	err = b67_mac_suspend(wl);
	if (err) {
		dev_err(&wl->core->dev, "no link records of DL OFDMA at the new bandwidth (%d)\n",
			err);
		o->failed++;
		return false;
	}
	for (slot = B67_STAS; slot-- > 0;)
		for (i = 0; i < o->layout->users; i++) {
			if (s[i]->slot != slot)
				continue;
			was = s[i]->bw;
			s[i]->bw = b67_sta_rx_bw(s[i]);
			err = __b67_sta_link(wl, b67_sta_to_sta(s[i]), true, true);
			if (!err)
				continue;
			s[i]->bw = was;
			o->failed++;
			done = false;
			dev_err(&wl->core->dev, "no link record of DL OFDMA at the new bandwidth for the station in slot %u (%d)\n",
				slot, err);
		}
	b67_self_relink(wl);
	for (i = 0; i < o->layout->users; i++) {
		err = b67_sta_rates(wl, s[i]);
		if (err)
			dev_err(&wl->core->dev, "no new rates for the station in slot %u (%d)\n",
				s[i]->slot, err);
	}
	b67_mac_resume(wl);
	return done;
}

/*
 * Whether a station of an 802.11be core may be a user: as the stock driver's
 * [its code], one of 40 or 80 MHz whose SMPS is not dynamic. Of the first BSS
 * alone, as the CM7 puts stations of any BSSes into one PPDU [its code], which
 * has one transmitter.
 */
static bool b67_be_ofdma_fit(struct b67_wl *wl, struct b67_sta *s)
{
	u8 bw = b67_sta_bw(wl, s);

	return b67_ofdma_stays(wl, s) && s->bss == wl->ap.first &&
	       bw >= IEEE80211_STA_RX_BW_40 && bw <= IEEE80211_STA_RX_BW_80 &&
	       b67_sta_to_sta(s)->deflink.smps_mode !=
	       IEEE80211_SMPS_DYNAMIC;
}

/*
 * DL OFDMA of the 802.11be cores: the CM7 makes the HE MU PPDUs out of the
 * queues that the stations have anyway, and gives each its RU, once the up has
 * its words (b67_be_mu_words()). All that is left to say is which stations may
 * be in one, in word 10 of their link records [L]; as the stock driver, from
 * two of them on, and none while a move comes.
 *
 * Their frames are marked too (B67_TXH_MAC_USER_BE). The CM7 takes a marked one
 * of a steered station that is no user for MU-MIMO [its code], so the mark
 * comes after the link record, and that is a user's until no frame of the
 * station is in flight: the last status calls this again (b67_ap_rates()).
 */
void b67_be_ofdma_step(struct b67_wl *wl)
{
	bool on = b67_ofdma_on(wl) && !wl->ap.ofdma.next;
	struct b67_ofdma *o = &wl->ap.ofdma;
	unsigned int slot, n = 0;
	struct b67_sta *s;
	bool user;
	int err;

	b67_for_each_sta(&wl->ap, s, slot)
		n += on && b67_be_ofdma_fit(wl, s);
	on = n >= B67_OFDMA_USERS_MIN;
	b67_for_each_sta(&wl->ap, s, slot) {
		user = on && b67_be_ofdma_fit(wl, s);
		if (!user && s->dl_mark) {
			WRITE_ONCE(s->dl_mark, false);
			o->leaves++;
		}
		if (user != !!s->dl_link) {
			if (!user && b67_tx_link_wait(wl->tx, slot))
				continue;
			s->dl_link = user;
			err = b67_sta_link(wl, b67_sta_to_sta(s), false);
			if (err) {
				dev_err(&wl->core->dev, "no link record of DL OFDMA for the station in slot %u (%d)\n",
					slot, err);
				s->dl_link = !user;
				o->failed++;
				continue;
			}
		}
		if (user && !s->dl_mark) {
			WRITE_ONCE(s->dl_mark, true);
			o->joins++;
		}
	}
}

/*
 * The users anew, as stations come, leave or change, or the channel does; with
 * the mutex held. A switch waits for their frames in flight, up to
 * B67_OFDMA_DRAIN_MS, in b67_ofdma_work() after the TX poll's statuses. At a
 * move, before their frames are taken again: those in flight are of the
 * channel before. A leave whose users are the ones again before their frames
 * were shut is undone: nothing of theirs was written for it. The users that a
 * move keeps stay while they may be ones at any bandwidth; after its switch,
 * once mac80211 has their bandwidths at the BSS's, they are relinked
 * (b67_ofdma_relink()), else they leave once B67_OFDMA_DRAIN_MS is over.
 */
void b67_ofdma_step(struct b67_wl *wl)
{
	struct b67_sta *s[B67_DL_USERS_MAX], *pick[B67_DL_USERS_MAX];
	struct b67_ofdma *o = &wl->ap.ofdma;
	const struct b67_dl_layout *layout;
	u8 slots[B67_DL_USERS_MAX];
	unsigned int i, n, users;
	bool keep, stay, late;

	/* Ordered with what it is for, as in b67_rc_init() */
	test_and_clear_bit(B67_AP_OFDMA, &wl->ap.dirty);
	if (wl->chip->be) {
		b67_be_ofdma_step(wl);
		return;
	}
again:
	layout = b67_ofdma_pick(wl, pick);
	users = o->state == B67_OFDMA_OFF ? 0 : o->layout->users;
	/* The same users, of the same layout */
	keep = layout && layout == o->layout;
	/* Those that a move keeps */
	stay = (o->state == B67_OFDMA_MOVING ||
		o->state == B67_OFDMA_MOVED) && b67_ofdma_on(wl) &&
	       (!o->next || b67_ofdma_keeps(wl, o->next));
	for (i = 0, n = 0; i < users; i++) {
		s[i] = b67_ofdma_sta(wl, i);
		/* One that is gone took its frames with it */
		if (!s[i])
			o->slot[i] = -1;
		else
			slots[n++] = s[i]->slot;
		keep &= s[i] && s[i] == pick[i];
		stay &= s[i] && b67_ofdma_stays(wl, s[i]);
	}
	late = time_after_eq(jiffies, o->since +
			     msecs_to_jiffies(B67_OFDMA_DRAIN_MS));
	switch (o->state) {
	case B67_OFDMA_OFF:
		if (!layout)
			return;
		/*
		 * As the stock driver's join under load: the fewest users as
		 * at the up, then the drain of 0x21, then the link records
		 * (16.16.13 U6 [M])
		 */
		b67_ofdma_minu(wl, B67_OFDMA_USERS_MIN);
		o->layout = layout;
		for (i = 0; i < layout->users; i++) {
			o->slot[i] = pick[i]->slot;
			o->gen[i] = pick[i]->gen;
			b67_tx_switch(wl->tx, pick[i]->slot);
		}
		o->state = B67_OFDMA_JOINING;
		o->since = jiffies;
		goto again;
	case B67_OFDMA_JOINING:
		if (!keep) {
			b67_ofdma_unjoin(wl, s);
			goto again;
		}
		if (!b67_ofdma_drained(wl, slots, n, late))
			break;
		if (!b67_ofdma_link(wl, s, true)) {
			b67_ofdma_link(wl, s, false);
			b67_ofdma_off(wl);
			return;
		}
		o->state = B67_OFDMA_ON;
		o->joins++;
		/* Their frames that wait */
		b67_tx_pull_now(wl);
		break;
	case B67_OFDMA_MOVING:
		/* Until the move: b67_ofdma_move() holds their frames */
		if (stay && o->next)
			break;
		/* None came, as the BSS stopped */
		if (keep) {
			o->state = B67_OFDMA_ON;
			break;
		}
		b67_ofdma_leave(wl, s);
		goto again;
	case B67_OFDMA_ON:
		if (keep)
			break;
		b67_ofdma_leave(wl, s);
		goto again;
	case B67_OFDMA_MOVED:
		if (!stay) {
			b67_ofdma_leave(wl, s);
			goto again;
		}
		/* Until the switch is done: b67_set_chanspec() */
		if (o->next)
			break;
		for (i = 0; i < users && stay; i++)
			stay = b67_ofdma_ready(wl, s[i]);
		/*
		 * mac80211 widens them right after the switch: one that it
		 * does not leaves, the others with it
		 */
		if (!stay && time_before(jiffies, o->since +
				msecs_to_jiffies(B67_OFDMA_MOVE_MS)))
			break;
		layout = b67_tx_layout(wl->chanspec, users);
		if (!stay || !b67_ofdma_same(o->layout, layout) ||
		    !b67_ofdma_relink(wl, s)) {
			b67_ofdma_leave(wl, s);
			goto again;
		}
		o->layout = layout;
		for (i = 0; i < users; i++) {
			b67_tx_switched(wl->tx, s[i]->slot, layout, i);
			/* As the stock driver's: on at their new rates */
			WRITE_ONCE(s[i]->readmit, false);
		}
		o->state = B67_OFDMA_ON;
		o->moves++;
		b67_tx_pull_now(wl);
		/* One may be none at once, by the OM Control in its record */
		goto again;
	case B67_OFDMA_LEAVING:
		/*
		 * The same users again: their frames are on their queues
		 * still, and their records have the layout's bits
		 */
		if (keep) {
			b67_ofdma_minu(wl, B67_OFDMA_USERS_MIN);
			for (i = 0; i < users; i++)
				b67_tx_switched(wl->tx, s[i]->slot, o->layout,
						i);
			o->state = B67_OFDMA_ON;
			o->stays++;
			b67_tx_pull_now(wl);
			break;
		}
		if (!b67_ofdma_drained(wl, slots, n, late))
			break;
		b67_ofdma_link(wl, s, false);
		b67_ofdma_off(wl);
		o->leaves++;
		b67_tx_pull_now(wl);
		goto again;
	}
	/* The users of a move wait for it, not for their frames */
	if (o->state != B67_OFDMA_ON && o->state != B67_OFDMA_MOVING &&
	    !(o->state == B67_OFDMA_MOVED && o->next))
		b67_ap_ofdma_dirty(&wl->ap);
}

/* After a move: of all stations, whose rates began anew at it */
void b67_stas_readmit(struct b67_wl *wl)
{
	struct b67_sta *s;
	unsigned int slot;

	b67_for_each_sta(&wl->ap, s, slot)
		if (s->rates)
			WRITE_ONCE(s->readmit, true);
}

/*
 * A move to CHANSPEC comes, with the mutex held: no user joins until it is
 * done (b67_ofdma_pick()). Users that it keeps stay; the others leave now, so
 * that their frames drain and their link records are written before its
 * switch, which mac80211 makes at least (count - 1) beacon intervals after the
 * start of its channel switch: never is the BSS at 20 MHz with a user
 * (ofdma-dl.md 16.16.13 U6 [M]).
 */
void b67_ofdma_next(struct b67_wl *wl, u16 chanspec)
{
	struct b67_ofdma *o = &wl->ap.ofdma;

	o->next = chanspec;
	if (o->state == B67_OFDMA_ON && b67_ofdma_keeps(wl, chanspec)) {
		o->state = B67_OFDMA_MOVING;
		o->since = jiffies;
	}
	b67_ap_ofdma_dirty(&wl->ap);
	if (wl->tuned)
		b67_ofdma_step(wl);
}

/*
 * A move to CHANSPEC begins (b67_set_chanspec()), without the mutex, which the
 * interrupt thread may need before it posts frames again: as mac80211's
 * channel switch announced it (b67_op_channel_switch_beacon()), or now. The
 * frames of the users that it keeps are held from now on to their relink
 * after the switch, those of users that leave since their leave; then their
 * frames in flight have B67_OFDMA_MOVE_MS to complete, as the stock driver's
 * users' queues were empty at its switch (ofdma-dl.md 16.16.13 (j), U6 [M]).
 * What is left then is b67_ofdma_shut()'s.
 */
void b67_ofdma_move(struct b67_wl *wl, u16 chanspec)
{
	unsigned long end = jiffies + msecs_to_jiffies(B67_OFDMA_MOVE_MS);
	struct b67_sta *s[B67_DL_USERS_MAX];
	struct b67_ofdma *o = &wl->ap.ofdma;
	u8 slots[B67_DL_USERS_MAX];
	unsigned int i, n = 0;

	mutex_lock(&wl->mutex);
	if (wl->up && wl->ap.on && chanspec != wl->chanspec) {
		if (o->next != chanspec)
			b67_ofdma_next(wl, chanspec);
		if (o->state == B67_OFDMA_MOVING ||
		    o->state == B67_OFDMA_MOVED ||
		    o->state == B67_OFDMA_LEAVING)
			n = b67_ofdma_users(wl, s, slots);
		if (o->state == B67_OFDMA_MOVING) {
			for (i = 0; i < n; i++)
				b67_tx_switch(wl->tx, slots[i]);
			o->state = B67_OFDMA_MOVED;
			o->since = jiffies;
		}
	}
	mutex_unlock(&wl->mutex);
	for (i = 0; i < n; i++)
		b67_tx_wait(wl->tx, slots[i], -1,
			    time_before(jiffies, end) ? end - jiffies : 0);
}

/*
 * Before the switch of a move, with the mutex held and the MAC running. Users
 * that it keeps, whose frames are all done, are shut, and their rate records
 * are written anew at the bandwidth before it, as the stock driver's 0.9 to
 * 1.8 ms before its switch (ofdma-dl.md 16.16.13 (j) [M]). Any other user
 * leaves now, also one that it would keep whose frames b67_ofdma_move() waited
 * for in vain: never is the switch with a user that a move does not keep, the
 * order that the stock driver's runs under load showed safe (16.16.13 U6
 * [M]), and never is a user relinked at a new bandwidth with frames in flight
 * (16.16.13 (j) [M]). Its link record is the one it has, but the bits of word
 * 10. The stock driver's frames were done before the switch; frames left on a
 * user's queue are not known to go out [U]. The 0x0c4 flush that the rule has
 * for them is inferred [I] and not done here.
 */
void b67_ofdma_shut(struct b67_wl *wl)
{
	struct b67_sta *s[B67_DL_USERS_MAX];
	struct b67_ofdma *o = &wl->ap.ofdma;
	u8 slots[B67_DL_USERS_MAX];
	unsigned int i, n;
	int err;

	if (o->state == B67_OFDMA_OFF)
		return;
	n = b67_ofdma_users(wl, s, slots);
	if (o->state == B67_OFDMA_JOINING) {
		b67_ofdma_unjoin(wl, s);
		return;
	}
	if (o->state == B67_OFDMA_MOVED &&
	    b67_tx_shut(wl->tx, slots, n, false)) {
		for (i = 0; i < o->layout->users; i++) {
			err = s[i] ? b67_sta_rates(wl, s[i]) : 0;
			if (err)
				dev_err(&wl->core->dev, "no rates before the switch for the station in slot %u (%d)\n",
					s[i]->slot, err);
		}
		return;
	}
	if (o->state != B67_OFDMA_LEAVING)
		b67_ofdma_leave(wl, s);
	if (!b67_tx_shut(wl->tx, slots, n, false)) {
		b67_tx_shut(wl->tx, slots, n, true);
		o->forced++;
		o->late++;
	}
	b67_ofdma_link(wl, s, false);
	b67_ofdma_off(wl);
	o->leaves++;
}

/* In process context, as the stock driver's (ofdma-dl.md 16.14 Q13) */
void b67_ofdma_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl,
					 ap.ofdma.work);

	mutex_lock(&wl->mutex);
	/* Not while the channel changes, nor once it is down */
	if (wl->tuned && test_bit(B67_AP_OFDMA, &wl->ap.dirty))
		b67_ofdma_step(wl);
	mutex_unlock(&wl->mutex);
}

/* In the interrupt thread, or with BHs off */
void b67_ap_ofdma(struct b67_wl *wl)
{
	if (test_bit(B67_AP_OFDMA, &wl->ap.dirty))
		ieee80211_queue_work(wl->hw, &wl->ap.ofdma.work);
}

/*
 * At the down: none is a user, the stations that are kept are new ones. Users
 * that joined leave with it, a restart's too (after a stall's latch, its
 * replay admits none: b67_watch_txbf()), and that is counted as a leave, so
 * that the joins and leaves match while there are no users. Users that were
 * joining were not counted as a join (b67_ofdma_step()), so not as a leave.
 */
void b67_ofdma_reset(struct b67_wl *wl)
{
	struct b67_ofdma *o = &wl->ap.ofdma;
	struct b67_sta *s;
	unsigned int slot;

	clear_bit(B67_AP_OFDMA, &wl->ap.dirty);
	if (o->state != B67_OFDMA_OFF && o->state != B67_OFDMA_JOINING)
		o->leaves++;
	o->state = B67_OFDMA_OFF;
	/* The next up writes them so */
	o->minu = 0;
	o->next = 0;
	b67_for_each_sta(&wl->ap, s, slot) {
		/* One of the 802.11be cores (b67_be_ofdma_step()) */
		if (s->dl_mark)
			o->leaves++;
		s->dl_link = 0;
		s->dl_mark = false;
		s->readmit = false;
	}
}
