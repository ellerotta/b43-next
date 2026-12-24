// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom 802.11ax wireless driver
  UL OFDMA: its users and their counters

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
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <net/ieee80211_radiotap.h>
#include <net/mac80211.h>

#include "b67.h"
#include "be.h"
#include "beacon.h"
#include "main.h"
#include "ofdma.h"
#include "plcp.h"
#include "rc.h"
#include "xmit.h"

/*
 * UL OFDMA, with ax_ulofdma (ofdma-ul.md 2, 9-11): the microcode builds and
 * sends the triggers (9.3 [M]); the host turns it on at the up
 * (b67_phy_ax_psmx_init()), and admits and evicts its users, each with an
 * event of frames on queue 0x25 and PSM-X's umsched block (9.2 [M]). As
 * stock's (2.3, 9.2.1 [M]): users are admitted once two or more HE stations
 * of a BSS send UL data, in descending order of their index, and evicted, all,
 * from the once-a-second sweep that finds one that sent too little (14.12),
 * in the order of the list; each record of an eviction has the user's UL MCS
 * and target RSSI of its last trigger, and the next admission's the same.
 *
 * What a station's OM Control announces goes to its link record first
 * (b67_stas_om()), then to UL OFDMA (b67_ul_step(); 15.6 [M]): one that
 * disables its UL MU leaves at once, alone, and joins at once when it enables
 * it again; a user's new streams go to its record with a frame of their own; of
 * its bandwidth the microcode takes care by the link record.
 *
 * The users are as many as umsched's maxclients, but records are known for
 * two (9.2.1, U-13): more are not admitted (B67_UL_USERS_KNOWN), and counted.
 * At 40 and 80 MHz on 5 GHz and at 40 MHz on 2.4 GHz, where the captures are:
 * they differ in the chanspec of the events and the block, and the RUs are the
 * microcode's choice (14.1, 14.11 [M]). Not at 20 MHz, which no capture has
 * (14.9, 14.11 [U]). DL OFDMA is apart from it: queues 0x04/0x05 and word 10 of
 * the link records against 0x25 and the umsched block; stock ran both at once
 * (U-1, 2.1).
 *
 * The RX path counts each station's UL data (b67_ul_rx()); the admission is
 * in b67_ul_work(), with the mutex, as DL OFDMA's; the eviction in the
 * survey's work, which is the once-a-second sweep (b67_ul_tick()).
 */
/*
 * A station joins once it sent this many QoS data MPDUs in a period of the
 * survey (a second): a policy value, after umsched's pktthrsh 100; what count
 * stock admits at is not known (14.12 [U]). The users stay while each of them
 * sends B67_UL_RX_KEEP MPDUs or more in a period (b67_ul_sent()), as stock's:
 * its limit is between 96 and 101 (14.12 [I]).
 */
#define B67_UL_RX_MIN			100
#define B67_UL_RX_KEEP			100
/* The most streams of a record, and of the chip's two RX cores */
#define B67_UL_NSS_MAX			2
/* Between the halves of an event: stock's "about 300 us" (9.2 [M]) */
#define B67_UL_EVENT_GAP_US		300

/* Whether there are users at the chanspec's bandwidth */
static bool b67_ul_wide(const struct b67_wl *wl)
{
	u8 bw = b67_chanspec_bw(wl->chanspec);

	return bw == IEEE80211_STA_RX_BW_40 || bw == IEEE80211_STA_RX_BW_80;
}

/* Also read without the mutex, in the RX path */
static bool b67_ul_on(struct b67_wl *wl)
{
	return b67_ulofdma(wl) && b67_ofdma_bss(wl) &&
	       !(wl->chip->be && READ_ONCE(wl->watch.txbf_off));
}

/*
 * The streams that a station sends, as its OM Control has them: those of its
 * link record, which a trigger does not ask more of than its record has
 * (14.7, 15.2 [M])
 */
static unsigned int b67_ul_nss(const struct b67_sta *s)
{
	return min_t(unsigned int, FIELD_GET(B67_OM_TX_NSTS, s->link_om) + 1,
		     B67_UL_NSS_MAX);
}

/*
 * The highest MCS that a station sends at NSS streams up to 80 MHz, of its HE
 * TX MCS map: 7, 9 or 11 [std]; or -1, none
 */
static int b67_ul_mcs_max(const struct ieee80211_sta *sta, unsigned int nss)
{
	u16 map = le16_to_cpu(sta->deflink.he_cap.he_mcs_nss_supp.tx_mcs_80);
	unsigned int field = (map >> (2 * (nss - 1))) &
			     IEEE80211_HE_MCS_NOT_SUPPORTED;

	if (field == IEEE80211_HE_MCS_NOT_SUPPORTED)
		return -1;
	return 7 + 2 * field;
}

/*
 * Whether a station may be a user: an authorized HE station of a BSS that may
 * have users (b67_ofdma_bss_fit()), at the BSS's bandwidth, as DL OFDMA's, that
 * can send two streams, as both of stock's (one whose capabilities have one was
 * never captured: what the host makes of its link record is not known), and
 * LDPC: every trigger's User Info asks for it, of RUs of 484 and 996 tones, and
 * the microcode builds them (4.4, 9.3 [M]). Its slot is its record's index,
 * which is taken to be the AMT entry (9.2.1 [I]); the index's bound is not
 * known, and here is kept under maxclients (B67_UL_USERS_MAX [I]). None whose
 * OM Control has UL MU or its data disabled (15.1 [M]). One that sends one
 * stream for now is one (b67_ul_nss()), so its map must have an MCS of one
 * stream too: the standard wants that, but the map is the station's.
 *
 * A station answers only a trigger of its own AP's address, or of its
 * transmitted BSS's if it takes those [std 26.5.2]. The microcode makes it, and
 * nothing that the host writes for a user names the BSS: its record has the
 * index (9.2.1 [M]), and the umsched block has none (9.1 [M]). Its link record
 * does, in word 0 next to the AID that the triggers have (records.md 3 and 5,
 * ap.md 5.1 [M]), and the microcode is taken to have both from there [I]: with
 * b67's two users in a BSS in addition all of 8738 Basic triggers had that
 * BSS's address as the transmitter's, and their data came as that of two in the
 * first BSS [M]. No trigger of a nontransmitted BSS was tried [U]. One to users
 * of two BSSes would have one address, so there is none (b67_ul_step()).
 *
 * On the 802.11be cores the CM7 has the users, each in a place of its own, so
 * any slot may be one; of the first BSS alone, as those of DL OFDMA
 * (b67_be_ofdma_fit()).
 */
static bool b67_ul_fit(struct b67_wl *wl, struct b67_sta *s)
{
	const struct ieee80211_sta *sta = b67_sta_to_sta(s);

	return b67_ofdma_he(wl, s) && !(s->link_om & B67_OM_UL_DIS) &&
	       b67_rc_he_ldpc(sta) &&
	       (wl->chip->be ? s->bss == wl->ap.first :
			       s->slot < B67_UL_USERS_MAX) &&
	       b67_ofdma_bw(wl, s) && b67_ul_mcs_max(sta, 1) >= 0 &&
	       b67_ul_mcs_max(sta, B67_UL_NSS_MAX) >= 0;
}

/* The most users that this driver has at once */
static unsigned int b67_ul_users_max(const struct b67_wl *wl)
{
	return wl->chip->be ? B67_BE_UL_USERS : B67_UL_USERS_KNOWN;
}

/* The station of a user, while it is the one that it was */
static struct b67_sta *b67_ul_sta(struct b67_wl *wl, unsigned int i)
{
	const struct b67_ul *ul = &wl->ap.ul;
	struct b67_sta *s = wl->ap.sta[ul->slot[i]];

	return s && s->gen == ul->gen[i] ? s : NULL;
}

/* QoS data MPDUs of a station in the period of the survey so far */
static u32 b67_ul_period(const struct b67_sta *s)
{
	return READ_ONCE(s->ul_mpdus) - READ_ONCE(s->ul_mpdus_at);
}

/*
 * What a user sent in the period, as the sweep counts it: those, and the QoS
 * nulls of its HE TB PPDUs, its answers to triggers that it has no data for
 * (14.12 [I]). With the mutex held.
 */
static u32 b67_ul_sent(const struct b67_sta *s)
{
	return b67_ul_period(s) +
	       (READ_ONCE(s->ul_tb_nulls) - s->ul_tb_nulls_at);
}

/*
 * The HE A-Control of a station's MPDU [std]: its control subfields, each a
 * 4-bit ID and the information of the ID's length, counted; UPH's last kept.
 * The padding is of zeros: the walk ends at an ID that is not known, or
 * that does not fit. What the scheduler makes of them is the microcode's
 * (10.5, 10.6 [I]). Returns the information of the OM Control, or -1.
 */
#define B67_ACTL_TRS			0
#define B67_ACTL_OM			1
#define B67_ACTL_HLA			2
#define B67_ACTL_BSR			3
#define B67_ACTL_UPH			4
#define B67_ACTL_BQR			5
#define B67_ACTL_CAS			6
#define B67_ACTL_ONES			15
#define B67_HTC_HE			GENMASK(1, 0)	/* Both: HE */

static int b67_ul_actl(struct b67_ul_ctl *c, u32 htc)
{
	static const u8 len[] = {
		[B67_ACTL_TRS] = 26, [B67_ACTL_OM] = 12, [B67_ACTL_HLA] = 26,
		[B67_ACTL_BSR] = 26, [B67_ACTL_UPH] = 8, [B67_ACTL_BQR] = 10,
		[B67_ACTL_CAS] = 8,
	};
	unsigned int pos = 2, id;
	int om = -1;

	if ((htc & B67_HTC_HE) != B67_HTC_HE)
		return om;
	while (pos + 4 <= 32 && htc >> pos) {
		id = (htc >> pos) & 0xf;
		pos += 4;
		if (id == B67_ACTL_ONES)
			return om;
		if (id >= ARRAY_SIZE(len) || pos + len[id] > 32) {
			c->other++;
			return om;
		}
		switch (id) {
		case B67_ACTL_UPH:
			c->uph++;
			c->uph_last = (htc >> pos) & 0xff;
			break;
		case B67_ACTL_CAS:
			c->cas++;
			break;
		case B67_ACTL_BSR:
			c->bsr++;
			break;
		case B67_ACTL_OM:
			c->om++;
			om = (htc >> pos) & 0xfff;
			break;
		default:
			c->other++;
		}
		pos += len[id];
	}
	return om;
}

/*
 * The QoS Control and HE A-Control of a station's QoS data MPDU or QoS null,
 * counted in C: with bit 4 set, as a non-AP station sends it, bits 8-15 are
 * the queue size of the TID; clear, a TXOP duration requested [std]. Only
 * counted, for debugfs: neither feeds the scheduling of UL OFDMA. Returns the
 * OM Control's information, or -1 without one.
 */
#define B67_QOS_QS_PRESENT		BIT(4)
#define B67_QOS_QS			GENMASK(15, 8)

static int b67_ul_ctl(struct b67_ul_ctl *c, struct ieee80211_hdr *hdr,
		      unsigned int hdrlen)
{
	u16 qos = get_unaligned_le16(ieee80211_get_qos_ctl(hdr));

	if (qos & B67_QOS_QS_PRESENT) {
		c->qs++;
		c->qs_last = FIELD_GET(B67_QOS_QS, qos);
		if (c->qs_last)
			c->qs_set++;
	}
	if (!ieee80211_has_order(hdr->frame_control))
		return -1;
	return b67_ul_actl(c, get_unaligned_le32((u8 *)hdr + hdrlen -
						 IEEE80211_HT_CTL_LEN));
}

/*
 * Whether the OM Control of a station's MPDU with a good FCS counts: of an
 * associated HE station, in an MPDU that it had an ack of [std 26.9]; one that
 * is protected only if the hardware decrypted it, and one of data that is not
 * only of a station without a key there. That is no proof of its sender: the
 * HT Control is not of what CCMP and GCMP protect, and a QoS null is never
 * protected [std], so it is believed as a frame's PM bit is, and no PN would
 * tell a replay. A retry and a duplicate count, as the first try may be lost.
 */
static bool b67_om_counts(const struct b67_sta *s, struct ieee80211_hdr *hdr,
			  const struct ieee80211_rx_status *st)
{
	if (!s->rates || s->format != B67_FORMAT_HE ||
	    (get_unaligned_le16(ieee80211_get_qos_ctl(hdr)) &
	     IEEE80211_QOS_CTL_ACK_POLICY_MASK) ==
	    IEEE80211_QOS_CTL_ACK_POLICY_NOACK)
		return false;
	if (ieee80211_has_protected(hdr->frame_control))
		return st->flag & RX_FLAG_DECRYPTED;
	return !s->key || !ieee80211_is_data_present(hdr->frame_control);
}

/*
 * In the RX path: a station's OM Control, which it may have in every MPDU, so
 * one as the last is nothing. Another is followed in process context
 * (b67_stas_om()): its link record, its rates, then UL OFDMA.
 */
static void b67_om_rx(struct b67_wl *wl, struct b67_sta *s, u16 om)
{
	unsigned int i;

	om |= B67_OM_SET;
	if (om == s->om)
		return;
	WRITE_ONCE(s->om_at, ktime_get());
	for (i = 0; i < B67_OM_STEPS; i++)
		WRITE_ONCE(s->om_us[i], U32_MAX);
	WRITE_ONCE(s->om, om);
	WRITE_ONCE(s->om_changes, s->om_changes + 1);
	/* After it: b67_ap_links() */
	smp_mb__before_atomic();
	b67_ap_links_dirty(&wl->ap);
}

/*
 * The time on the air of a PPDU of HT, VHT or HE from its L-SIG LENGTH, or 0
 * without one: (LENGTH + 3) / 3 symbols of HT and VHT, (LENGTH + 3 + m) / 3
 * of HE, with m 2 of HE SU and TB, whose LENGTH is 1 modulo 3, and 1 of HE
 * ER SU and MU (2 modulo 3), so the symbols are (LENGTH + 3) / 3 rounded up
 * in all, of 4 us after 20 us (dma.md 6.4 [std]); on 2.4 GHz, @g, with the 6 us
 * of the signal extension, which the LENGTH leaves out [std]
 */
static u32 b67_ul_lsig_us(int len, bool g)
{
	return len < 0 ? 0 : DIV_ROUND_UP(len + 3, 3) * 4 + 20 + (g ? 6 : 0);
}

/* Of the gaps from one HE TB PPDU to the next: their bins' bounds, in us */
static const u32 b67_ul_gap_us[B67_UL_GAPS - 1] = {
	500, 1000, 2000, 5000, 10000, 20000,
};

/*
 * For the file ul, in the RX path: a station's PPDU of QoS data or nulls, at
 * its first MPDU here, by its TSF stamp. All MPDUs of a PPDU have its stamp
 * (dma.md 12.10.4 [M]), and an HE TB PPDU has one RX-status
 * entry for all its users (ofdma-ul.md 10.2 [M]), whose stamp is the PPDU's
 * (10.3 [M]): taken here to be the same in the MPDUs of all its users [I].
 * Its time is of its L-SIG LENGTH, which is a TB PPDU's UL Length (10.3
 * [M]). The gap from an HE TB PPDU's stamp to the next one's is that from
 * its start to the next's (10.3 [M]: the stamp is at a fixed point), counted
 * by its bin, and if a station's other PPDU came between them. A PPDU whose
 * MPDUs all failed their FCS is not counted.
 */
static void b67_ul_ppdu(struct b67_wl *wl, struct b67_sta *s, u32 stamp,
			bool tb, int len)
{
	struct b67_ul *ul = &wl->ap.ul;
	unsigned int i;
	u32 us, gap;

	if (s->ul_stamped && s->ul_stamp == stamp)
		return;
	us = b67_ul_lsig_us(len, b67_band_2g(wl));
	s->ul_stamped = true;
	s->ul_stamp = stamp;
	if (!tb) {
		WRITE_ONCE(s->ul_su_ppdus, s->ul_su_ppdus + 1);
		WRITE_ONCE(s->ul_su_us, s->ul_su_us + us);
		WRITE_ONCE(ul->rx_su_ppdus, ul->rx_su_ppdus + 1);
		WRITE_ONCE(ul->rx_su_us, ul->rx_su_us + us);
		ul->su_since = true;
		return;
	}
	WRITE_ONCE(s->ul_tb_ppdus, s->ul_tb_ppdus + 1);
	WRITE_ONCE(s->ul_tb_us, s->ul_tb_us + us);
	/* Another user's MPDU of it came first */
	if (ul->tb_stamped && ul->tb_stamp == stamp)
		return;
	if (ul->tb_stamped) {
		gap = stamp - ul->tb_stamp;
		i = 0;
		while (i < ARRAY_SIZE(b67_ul_gap_us) && gap >= b67_ul_gap_us[i])
			i++;
		WRITE_ONCE(ul->tb_gaps[i], ul->tb_gaps[i] + 1);
		WRITE_ONCE(ul->tb_gap_su, ul->tb_gap_su + ul->su_since);
	}
	ul->tb_stamped = true;
	ul->tb_stamp = stamp;
	ul->su_since = false;
	WRITE_ONCE(ul->rx_tb_ppdus, ul->rx_tb_ppdus + 1);
	WRITE_ONCE(ul->rx_tb_us, ul->rx_tb_us + us);
}

/*
 * The bytes that a station sent, in the RX path of the 802.11be cores: each
 * B67_BE_UL_RATE_US with some of them their rate goes to the CM7, if the
 * station is a user, as the mean of it and the one before (policy)
 */
#define B67_BE_UL_RATE_US		4096
static void b67_ul_bytes(struct b67_wl *wl, struct b67_sta *s, u32 stamp,
			 unsigned int len)
{
	u32 us = stamp - s->ul_bytes_at;

	if (us >= B67_BE_UL_RATE_US) {
		s->ul_rate = (s->ul_rate +
			      (u32)div_u64((u64)s->ul_bytes << 10, us) + 1) / 2;
		s->ul_bytes = 0;
		s->ul_bytes_at = stamp;
		b67_be_ul_bytes(wl, s->slot, s->ul_rate);
	}
	s->ul_bytes += len;
}

/*
 * A frame of the RX path, with its radiotap fields, before mac80211; BHs off,
 * in an RCU read section. Of a station's QoS data and QoS nulls to the AP:
 * one in an HE TB PPDU gets the rate, RU, GI and HE-LTF of the trigger that
 * solicited it, as the RX data have none of them per user (ofdma-ul.md 10.4,
 * 10.6 [M, I]). That trigger is the one of the station's whose UL Length is
 * the PPDU's L-SIG LENGTH (10.3 [M]); its status comes after the TB PPDU
 * (9.2.1 [M]). If it is not there yet, or none of the station's kept has
 * that length, the frame gets the rate of the station's last trigger, not
 * marked known in radiotap: what the station's last RX rate shows is then
 * a recent one of its TB PPDUs, not HE-MCS 0 (b67_plcp_he_tb()). b67 had
 * about 2 % of the MPDUs so, 5-6 % with a download as well. Of a station
 * with none kept the rate stays not known. Each MPDU with data is
 * counted once, an A-MSDU's at its first subframe, with its HE A-Control and
 * queue size; each QoS null with its own. Without UL OFDMA only an MPDU with
 * an HT Control is looked at, for an OM Control, and nothing is counted or
 * given a rate. An OM Control is followed either way, at every width of both
 * bands: the stock driver announces it on 2.4 GHz as on 5 GHz (14.12 [M]);
 * what it does there with one was not captured, and is taken to be the same
 * [I] (b67_om_rx()).
 */
void b67_ul_rx(struct b67_wl *wl, struct sk_buff *skb)
{
	struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	struct ieee80211_radiotap_he *he = (void *)skb->data;
	unsigned int off = b67_rtap_len(st), hdrlen;
	struct ieee80211_radiotap_lsig *lsig;
	struct b67_ul *ul = &wl->ap.ul;
	bool tb, data, filled = false, last = false;
	struct b67_ul_ctl *ctl, uncounted = {};
	bool on = b67_ul_on(wl);
	struct ieee80211_hdr *hdr;
	struct ieee80211_sta *sta;
	struct b67_ul_trig trig;
	struct b67_sta *s;
	int len, om;

	if (st->flag & RX_FLAG_FAILED_FCS_CRC ||
	    skb->len < off + offsetof(struct ieee80211_hdr, addr4) + FCS_LEN)
		return;
	hdr = (void *)(skb->data + off);
	if (!ieee80211_is_data_qos(hdr->frame_control) ||
	    !ieee80211_has_tods(hdr->frame_control))
		return;
	if (!on && !ieee80211_has_order(hdr->frame_control))
		return;
	hdrlen = ieee80211_hdrlen(hdr->frame_control);
	if (skb->len < off + hdrlen + FCS_LEN)
		return;
	sta = ieee80211_find_sta_by_ifaddr(wl->hw, hdr->addr2, hdr->addr1);
	if (!sta)
		return;
	s = b67_sta_priv(sta);
	if (s->mgd)
		return;
	/* From DS as well: only of a 4-address station (ax_wds) */
	if (ieee80211_has_fromds(hdr->frame_control) && !READ_ONCE(s->wds))
		return;
	tb = st->flag & RX_FLAG_RADIOTAP_HE &&
	     le16_get_bits(he->data1,
			   IEEE80211_RADIOTAP_HE_DATA1_FORMAT_MASK) ==
	     IEEE80211_RADIOTAP_HE_DATA1_FORMAT_TRIG;
	/* b67_plcp_parse() gives the L-SIG after the HE field, if any */
	len = -1;
	if (st->flag & RX_FLAG_RADIOTAP_LSIG) {
		lsig = (void *)(skb->data +
				(st->flag & RX_FLAG_RADIOTAP_HE ?
				 sizeof(*he) : 0));
		len = le16_get_bits(lsig->data2,
				    IEEE80211_RADIOTAP_LSIG_DATA2_LENGTH);
	}
	if (on && tb && len >= 0) {
		if (b67_tx_ul_trig(wl->tx, s->slot, len, &trig))
			filled = b67_plcp_he_tb_trig(st, he, trig.ci, trig.ui,
						     true);
		else if (b67_tx_ul_trig(wl->tx, s->slot, -1, &trig))
			last = b67_plcp_he_tb_trig(st, he, trig.ci, trig.ui,
						   false);
	}
	if (on)
		b67_ul_ppdu(wl, s, st->device_timestamp, tb, len);
	if (on && wl->chip->be)
		b67_ul_bytes(wl, s, st->device_timestamp, skb->len - off);
	if (st->flag & RX_FLAG_ALLOW_SAME_PN)
		return;
	data = ieee80211_is_data_present(hdr->frame_control);
	ctl = !on ? &uncounted : data ? &s->ul_data_ctl : &s->ul_null_ctl;
	om = b67_ul_ctl(ctl, hdr, hdrlen);
	if (om >= 0 && b67_cap(wl, B67_CAP_OM) && b67_om_counts(s, hdr, st))
		b67_om_rx(wl, s, om);
	if (!on)
		return;
	if (!data) {
		s->ul_nulls++;
		WRITE_ONCE(s->ul_tb_nulls, s->ul_tb_nulls + tb);
		return;
	}
	WRITE_ONCE(s->ul_mpdus, s->ul_mpdus + 1);
	if (tb) {
		s->ul_tb++;
		ul->rx_tb++;
		ul->rx_tb_trig += filled;
		ul->rx_tb_last += last;
	} else if (st->flag & RX_FLAG_RADIOTAP_HE) {
		WRITE_ONCE(s->ul_su_mcs, st->nss >= B67_UL_NSS_MAX ?
					 st->rate_idx : st->rate_idx / 2);
	}

	/* Once a period: the work looks for the others */
	if (b67_ul_period(s) == B67_UL_RX_MIN &&
	    READ_ONCE(ul->n) < b67_ul_users_max(wl)) {
		b67_ap_ul_dirty(&wl->ap);
		ieee80211_queue_work(wl->hw, &ul->work);
	}
}

/*
 * h13's low byte of a record: stock's, or with umsched's mcs as stock's after
 * `umsched mcs`, from the next admission on (6.2 s6a, 9.2.1 s6a [M])
 */
static u8 b67_ul_h13_low(const struct b67_ul *ul)
{
	if (!ul->mcs_fixed)
		return B67_UL_H13_LOW;
	return (B67_UL_H13_LOW & ~B67_UL_H13_MCS) | B67_UL_H13_FIXED |
	       FIELD_PREP(B67_UL_H13_MCS, ul->mcs);
}

/*
 * A user's record, of its station's values now; its MCS no higher than the
 * station sends at its streams [std]. h11 is of its triggers, or with
 * ax_ultrig of its admissions since its association, as stock's (9.2.1 s6a
 * [I]). h13 and h21 have whether the station takes one stream (15.2 [M]).
 */
static void b67_ul_record(struct b67_wl *wl, struct b67_sta *s,
			  struct b67_ul_user *u)
{
	const struct ieee80211_sta *sta = b67_sta_to_sta(s);

	u->index = s->slot;
	u->nss = b67_ul_nss(s);
	u->mcs = min_t(int, s->ul_mcs, b67_ul_mcs_max(sta, u->nss));
	if (wl->chip->be && wl->ap.ul.mcs_fixed)
		u->mcs = min(u->mcs, wl->ap.ul.mcs);
	u->aid = b67_sta_aid(wl, sta);
	u->count = s->ul_count;
	u->mcs_map =
		le16_to_cpu(sta->deflink.he_cap.he_mcs_nss_supp.tx_mcs_80);
	u->rssi = s->ul_rssi;
	u->h13_low = b67_ul_h13_low(&wl->ap.ul);
	u->rx_one = !FIELD_GET(B67_OM_RX_NSS, s->link_om);
	if (u->rx_one)
		u->h13_low &= ~B67_UL_H13_UNK_4;
	u->triggered = b67_modparam_ax_ultrig & B67_ULTRIG_H11 ? s->ul_admitted :
							     s->ul_trig;
}

/*
 * The UL MCS and target RSSI of a user's last trigger, for its next record;
 * of none before its record began anew. On the 802.11be cores the host has
 * them (b67_be_ul_rate()).
 */
static void b67_ul_last(struct b67_wl *wl, struct b67_sta *s)
{
	struct b67_ul_trig trig;
	unsigned int n;

	if (wl->chip->be)
		return;
	n = b67_tx_ul_trig(wl->tx, s->slot, -1, &trig);
	if (!n || n == s->ul_trigs)
		return;
	s->ul_mcs = FIELD_GET(B67_TRIG_UI_MCS, trig.ui);
	s->ul_rssi = trig.rssi;
	s->ul_trig = true;
}

/* An event failed: none more until the down */
static void b67_ul_fail(struct b67_wl *wl, const char *what, u8 slot, int err)
{
	struct b67_ul *ul = &wl->ap.ul;

	ul->failed++;
	ul->broken = true;
	dev_err(&wl->core->dev, "UL OFDMA: the %s of slot %u failed (%d): no more events until the down\n",
		what, slot, err);
}

/*
 * User @i sends other streams now (b67_ul_nss()): its record alone, with the
 * UL MCS and target RSSI of its last trigger, and no block (15.6 [M]). Bit 4
 * of h13 is clear in the one to one stream, and h21 is not 0 then (15.6 [M]);
 * what they are is not known. Of a user that takes one stream as well none
 * was captured: here as of one that takes two [I]. With the mutex held.
 */
static int b67_ul_update(struct b67_wl *wl, unsigned int i)
{
	struct b67_sta *s = b67_ul_sta(wl, i);
	struct b67_ul *ul = &wl->ap.ul;
	struct b67_ul_user u;
	int err;

	b67_ul_last(wl, s);
	b67_ul_record(wl, s, &u);
	if (u.nss == 1)
		u.h13_low &= ~B67_UL_H13_UNK_4;
	err = b67_tx_ul_post(wl->tx, wl->chanspec, B67_UL_EVENT_UPDATE, &u);
	b67_om_step(s, B67_OM_STEP_UL);
	if (err) {
		b67_ul_fail(wl, "record", s->slot, err);
		return err;
	}
	s->ul_nss = u.nss;
	ul->updates++;
	return 0;
}

/*
 * User @i leaves, with half an event (9.2.1 [M]): its record with the UL MCS
 * and target RSSI of its last trigger, then the list with the users after it
 * moved down, of which the last stays as it was. With the mutex held.
 */
static int b67_ul_evict_one(struct b67_wl *wl, unsigned int i)
{
	struct b67_sta *s = b67_ul_sta(wl, i);
	struct b67_ul *ul = &wl->ap.ul;
	unsigned int after = ul->n - 1 - i;
	u8 slot = ul->slot[i];
	struct b67_ul_user u;
	int err;

	if (s) {
		b67_ul_last(wl, s);
		b67_ul_record(wl, s, &u);
		b67_om_step(s, B67_OM_STEP_UL);
	} else {
		/* Gone without its own eviction: not as stock's */
		memset(&u, 0, sizeof(u));
		u.index = slot;
		u.mcs = B67_UL_MCS_START;
		u.nss = B67_UL_NSS_MAX;
		u.rssi = B67_UL_RSSI_START;
		u.h13_low = b67_ul_h13_low(ul);
	}
	/*
	 * h13's low byte of its admission: an mcs set since reaches the
	 * records at the next admission (6.2 s6a [M]); of an eviction after
	 * one, or after the station went to one RX stream or back, stock's is
	 * not known
	 */
	if (!wl->chip->be) {
		u.h13_low = ul->list[i] & 0xff;
		u.rx_one = !(u.h13_low & B67_UL_H13_UNK_4);
	}
	err = b67_tx_ul_post(wl->tx, wl->chanspec, B67_UL_EVENT_EVICT, &u);
	memmove(&ul->list[i], &ul->list[i + 1], after * sizeof(ul->list[0]));
	memmove(&ul->slot[i], &ul->slot[i + 1], after * sizeof(ul->slot[0]));
	memmove(&ul->gen[i], &ul->gen[i + 1], after * sizeof(ul->gen[0]));
	WRITE_ONCE(ul->n, ul->n - 1);
	if (!err && !wl->chip->be)
		err = wl->phy->umsched(wl, wl->chanspec, ul->list);
	/* The CM7 looks for the user by its link record, which may go now */
	if (!err && wl->chip->be && !b67_tx_ul_wait(wl->tx))
		dev_warn_ratelimited(&wl->core->dev, "UL OFDMA: an eviction did not come back\n");
	b67_tx_ul_user(wl->tx, slot, false);
	ul->evicted++;
	if (err)
		b67_ul_fail(wl, "eviction", slot, err);
	return err;
}

/*
 * The users leave, in the order of the list (9.2.1 [M]). Without @events, of a
 * MAC that does not run, none is sent; after one that failed, none more. With
 * the mutex held.
 */
static void b67_ul_evict(struct b67_wl *wl, bool events)
{
	struct b67_ul *ul = &wl->ap.ul;
	bool first = true;

	while (ul->n && events) {
		if (!first)
			fsleep(B67_UL_EVENT_GAP_US);
		first = false;
		events = !b67_ul_evict_one(wl, 0);
	}
	if (!first)
		ul->evictions++;
	ul->dropped += ul->n;
	while (ul->n) {
		b67_tx_ul_user(wl->tx, ul->slot[ul->n - 1], false);
		WRITE_ONCE(ul->n, ul->n - 1);
	}
}

/*
 * The users join, each with half an event, in the order of @slots: its
 * record, then the list with its h13 after those before (9.2.1 [M]). The
 * first record after a change that restarts it has the start values
 * (b67_ul_look()). With the mutex held.
 */
static void b67_ul_admit(struct b67_wl *wl, const u8 *slots,
			 unsigned int n)
{
	struct b67_ul *ul = &wl->ap.ul;
	struct b67_ul_user u;
	struct b67_sta *s;
	unsigned int i;
	int err;

	for (i = 0; i < n; i++) {
		s = wl->ap.sta[slots[i]];
		if (s->ul_restart) {
			s->ul_mcs = B67_UL_MCS_START;
			s->ul_rssi = B67_UL_RSSI_START;
			s->ul_trigs = b67_tx_ul_trigs(wl->tx, s->slot);
			s->ul_restart = false;
		}
		/* The host finds the rate (b67_be_ul_rate()): from its own */
		if (wl->chip->be)
			s->ul_mcs = READ_ONCE(s->ul_su_mcs);
		b67_ul_record(wl, s, &u);
		b67_om_step(s, B67_OM_STEP_UL);
		if (i)
			fsleep(B67_UL_EVENT_GAP_US);
		/* Its triggers' statuses can come before the block's end */
		b67_tx_ul_user(wl->tx, s->slot, true);
		err = b67_tx_ul_post(wl->tx, wl->chanspec,
				     wl->chip->be ? B67_BE_UL_EVENT_ADMIT :
						    B67_UL_EVENT_ADMIT, &u);
		if (err) {
			b67_tx_ul_user(wl->tx, s->slot, false);
		} else {
			ul->slot[ul->n] = s->slot;
			ul->gen[ul->n] = s->gen;
			ul->list[ul->n] = b67_ul_h13(&u);
			WRITE_ONCE(ul->n, ul->n + 1);
			s->ul_nss = u.nss;
			s->ul_admitted = true;
			s->ul_whole = false;
			if (!wl->chip->be)
				err = wl->phy->umsched(wl, wl->chanspec,
						       ul->list);
		}
		if (err) {
			b67_ul_fail(wl, "admission", s->slot, err);
			b67_ul_evict(wl, true);
			return;
		}
	}
	ul->admissions++;
	ul->admitted += n;
}

bool b67_ul_user(const struct b67_ul *ul, unsigned int slot)
{
	unsigned int i;

	for (i = 0; i < ul->n; i++)
		if (ul->slot[i] == slot)
			return true;
	return false;
}

/*
 * What changed in the OM bits of the stations' link records since the last
 * look (15.1, 15.2 [M]): other RX streams or another bandwidth restart the
 * station's record at its next admission, and so does the end of UL MU or its
 * data disabled, which also has the station admitted at once. The microcode
 * follows the bandwidth of a user by its link record, and stock posted nothing
 * for it (15.6 [M]). For one RX stream of a user nothing is done here before
 * its next admission: what stock does is not known (15.7 [U]). Returns whether
 * anything changed. With the mutex held.
 */
static bool b67_ul_look(struct b67_wl *wl)
{
	struct b67_sta *s;
	unsigned int slot;
	bool any = false;
	u16 was;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || s->format != B67_FORMAT_HE ||
		    s->ul_om == s->link_om)
			continue;
		was = s->ul_om;
		s->ul_om = s->link_om;
		any = true;
		if ((was ^ s->ul_om) & (B67_OM_RX_NSS | B67_OM_BW))
			s->ul_restart = true;
		if (was & B67_OM_UL_DIS && !(s->ul_om & B67_OM_UL_DIS)) {
			s->ul_restart = true;
			s->ul_back = true;
		}
	}
	return any;
}

/*
 * The stations of BSS for an admission, of those that may be users: those that
 * sent B67_UL_RX_MIN QoS data MPDUs or more in this period, if there are
 * B67_UL_USERS_MIN of them or more with the users; and one whose UL MU came
 * back, alone if there is no other, as stock's (15.6 [M]). Returns how many,
 * in @slots by their MPDUs, the most first. With the mutex held.
 */
static unsigned int b67_ul_active(struct b67_wl *wl, const struct b67_bss *bss,
				  u8 *slots)
{
	const struct b67_ul *ul = &wl->ap.ul;
	unsigned int slot, i, n = 0;
	struct b67_sta *s;
	bool back = false;

	/* As many as fit: their slots are under B67_UL_USERS_MAX */
	for (slot = 0; (s = b67_sta_next(&wl->ap, &slot)) &&
	     n < B67_UL_USERS_MAX; slot++) {
		if (s->bss != bss || b67_ul_user(ul, slot) ||
		    !b67_ul_fit(wl, s) ||
		    (!s->ul_back && b67_ul_period(s) < B67_UL_RX_MIN))
			continue;
		back |= s->ul_back;
		/* By their MPDUs of the period, the most first */
		for (i = n++; i && b67_ul_period(wl->ap.sta[slots[i - 1]]) <
				   b67_ul_period(s); i--)
			slots[i] = slots[i - 1];
		slots[i] = s->slot;
	}
	return back || ul->n + n >= B67_UL_USERS_MIN ? n : 0;
}

/*
 * First the users that are there: one whose streams changed has its record
 * anew, then one that may be none any more, as by its OM Control, leaves,
 * alone and at once, in this order if both came (15.6 [M]); the others go at
 * the next sweep if they are too few (b67_ul_tick()). All leave so if their BSS
 * may have none any more, with the gap of an event's halves.
 *
 * Then those of an admission (b67_ul_active()), all of one BSS, whose address
 * the triggers have (b67_ul_fit()): of the users' BSS while there are any, so
 * another BSS's wait until these sent too little, else of the one whose
 * stations that would join sent the most. Of more than the records are known
 * for, those that sent the most; the others are counted. They join in
 * descending order of their index, as stock's (9.2.1 [M]; why is not known).
 * With the mutex held.
 */
static void b67_ul_step(struct b67_wl *wl)
{
	struct b67_ul *ul = &wl->ap.ul;
	u8 slots[B67_UL_USERS_MAX], active[B67_UL_USERS_MAX];
	unsigned int slot, n = 0, m, i, k, room;
	const struct b67_bss *bss;
	struct b67_sta *s = NULL;
	u32 sent, most = 0;
	bool left = false;

	/* Ordered with what it is for, as in b67_rc_init() */
	test_and_clear_bit(B67_AP_UL, &wl->ap.dirty);
	b67_ul_look(wl);
	/* The AP stopped with a BSS in addition's users (b67_ap_end()) */
	if (!b67_ul_on(wl))
		b67_ul_shut(wl);
	if (!b67_ul_on(wl) || ul->broken || wl->visit || !b67_ul_wide(wl))
		return;
	for (i = 0; i < ul->n && !ul->broken;) {
		s = b67_ul_sta(wl, i);
		if (s && s->ul_nss != b67_ul_nss(s) && b67_ul_update(wl, i))
			break;
		if (!s || b67_ul_fit(wl, s)) {
			i++;
			continue;
		}
		if (left)
			fsleep(B67_UL_EVENT_GAP_US);
		left = true;
		ul->evictions++;
		b67_ul_evict_one(wl, i);
	}
	if (ul->broken) {
		b67_ul_evict(wl, false);
		return;
	}
	room = b67_ul_users_max(wl) - min(ul->n, b67_ul_users_max(wl));
	s = ul->n ? b67_ul_sta(wl, 0) : NULL;
	b67_for_each_bss_on(&wl->ap, bss, i) {
		if (ul->n && (!s || s->bss != bss))
			continue;
		m = b67_ul_active(wl, bss, active);
		for (k = 0, sent = 0; k < min(m, room); k++)
			sent += b67_ul_period(wl->ap.sta[active[k]]);
		if (!m || (n && sent <= most))
			continue;
		n = m;
		most = sent;
		memcpy(slots, active, sizeof(slots));
	}
	b67_for_each_sta(&wl->ap, s, slot)
		s->ul_back = false;
	if (n > room) {
		ul->gated += n - room;
		n = room;
	}
	/* Descending index */
	for (i = 1; i < n; i++)
		for (k = i; k && slots[k - 1] < slots[k]; k--)
			swap(slots[k - 1], slots[k]);
	if (n)
		b67_ul_admit(wl, slots, n);
}

/*
 * After the link records (b67_ap_links()), in the same job as they, as stock's
 * reaction came 0.1 ms after its copy (15.6 [M]): whether an OM Control
 * changed what UL OFDMA goes by. With the mutex held.
 */
void b67_ul_om(struct b67_wl *wl)
{
	if (b67_ulofdma(wl) && b67_ul_look(wl))
		b67_ul_step(wl);
}

/*
 * After a BSS's stop or a change of its colour: whether the users may be ones
 * any more (b67_ofdma_bss_fit()), in process context as at an admission
 */
void b67_ap_ul(struct b67_wl *wl)
{
	if (!b67_ulofdma(wl))
		return;
	b67_ap_ul_dirty(&wl->ap);
	ieee80211_queue_work(wl->hw, &wl->ap.ul.work);
}

void b67_ul_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl, ap.ul.work);

	mutex_lock(&wl->mutex);
	/* Not while the channel changes, nor once it is down */
	if (wl->tuned && test_bit(B67_AP_UL, &wl->ap.dirty))
		b67_ul_step(wl);
	mutex_unlock(&wl->mutex);
}

/*
 * The words that `wl umsched` sets, by its names, for the file ul: each moves
 * its word alone (ofdma-ul.md 6.2 s6a [M], one knob per down, set and up;
 * 9.1 s6a [M]), and its field is of the bits of @mask. Of the block that the
 * up and each event write (__b67_phy_ax_umsched()), but the maxn ones, which
 * the up alone writes (b67_phy_ax_psmx_init()). The names of rxlowat0/1 and
 * txlmt are of their values against `wl umsched`'s print (9.1 [I]), of
 * minulusers of its value alone (6.2 s6a [I]), and of maxn20, maxn40 and
 * maxn160 of their place by maxn80's, which alone was set (6.2 s6a [I]).
 *
 * And murts, of `wl msched`, which the up alone writes: its number is in bits
 * 6:5 of its word, 0x05 for no MU-RTS, 0x25 for one before the MU PPDUs, 0x45
 * for one to stations of dynamic SMPS, stock's (mu-mimo.md 1.1 [M]).
 */
struct b67_ul_knob {
	const char *name;
	u16 addr;
	u16 mask;
};

static_assert(B67_UL_KNOBS <= BITS_PER_LONG);

static const struct b67_ul_knob b67_ul_knobs[B67_UL_KNOBS] = {
	{ "mctl", 0x1778, 0xffff },
	{ "txcnt", 0x177c, 0xffff },
	{ "maxdur", 0x177e, 0xffff },
	{ "cpltf", 0x1780, GENMASK(1, 0) },
	{ "nltf", 0x1780, GENMASK(3, 2) },
	{ "burst", 0x1782, 0xffff },
	{ "maxtw", 0x1784, 0xffff },
	{ "interval", 0x1786, 0xffff },
	{ "minidle", 0x1788, 0xffff },
	{ "rxlowat0", 0x178e, 0xffff },
	{ "rxlowat1", 0x1790, 0xffff },
	{ "fb", 0x17aa, BIT(10) },
	{ "minulusers", 0x17b0, 0xffff },
	{ "qnullthrsh", 0x18b0, 0xffff },
	{ "txlmt", 0x0108, 0xffff },
	{ "maxn20", 0x18a8, 0xffff },
	{ "maxn40", 0x18aa, 0xffff },
	{ "maxn80", 0x18ac, 0xffff },
	{ "maxn160", 0x18ae, 0xffff },
	{ "murts", 0x14c0, GENMASK(6, 5) },
};

/* The most of murts (mu-mimo.md 1.1) */
#define B67_UL_MURTS_MAX		2

/*
 * mctl's bit 2 is `mode 1`: `mode 0` clears it, and its block is of another
 * layout, which b67 does not write (6.2 s6a [M; the name I]); kept set
 */
#define B67_UL_MCTL_MODE		BIT(2)

/* The UL MCS of umsched's mcs: those of HE (6.2 s6a [M]: 3 and 7 set) */
#define B67_UL_MCS_MAX			11

/*
 * The value of PSM-X's word @addr to write, @val, stock's, with the fields of
 * the knobs of the start; and those fields kept as written. With the mutex
 * held, or in the up.
 */
u16 b67_ul_word(struct b67_wl *wl, u16 addr, u16 val)
{
	struct b67_ul *ul = &wl->ap.ul;
	const struct b67_ul_knob *k;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_ul_knobs); i++) {
		k = &b67_ul_knobs[i];
		if (k->addr != addr)
			continue;
		if (test_bit(i, &ul->knobs_on.set))
			val = (val & ~k->mask) |
			      field_prep(k->mask, ul->knobs_on.val[i]);
		ul->knobs_wrote.val[i] = field_get(k->mask, val);
		__set_bit(i, &ul->knobs_wrote.set);
	}
	return val;
}

/*
 * At the start, before the up: the knobs set take effect, as stock's set while
 * down do at its up (6.2 s6a, 9.1 [M])
 */
void b67_ul_latch(struct b67_wl *wl)
{
	struct b67_ul *ul = &wl->ap.ul;

	mutex_lock(&wl->mutex);
	memset(&ul->knobs_on, 0, sizeof(ul->knobs_on));
	memset(&ul->knobs_wrote, 0, sizeof(ul->knobs_wrote));
	if (b67_ulofdma(wl))
		ul->knobs_on = ul->knobs;
	mutex_unlock(&wl->mutex);
}

/*
 * The file ul's write, of debugfs.c's text: the knob @name, of a field's
 * value @val, from the next start on, or with @clear stock's; "mcs" the UL MCS
 * 0-11 of the records from the next admission on, as umsched's mcs (h13,
 * 9.2.1 s6a [M]), or with @clear adaptive; "-" all as stock's.
 */
static int __b67_ul_set(struct b67_wl *wl, const char *name, bool clear,
			u16 val)
{
	struct b67_ul *ul = &wl->ap.ul;
	const struct b67_ul_knob *k;
	unsigned int i;

	if (!strcmp(name, "-")) {
		memset(&ul->knobs, 0, sizeof(ul->knobs));
		ul->mcs_fixed = false;
		ul->mcs = 0;
		return 0;
	}
	if (!strcmp(name, "mcs")) {
		if (!clear && val > B67_UL_MCS_MAX)
			return -ERANGE;
		ul->mcs_fixed = !clear;
		ul->mcs = clear ? 0 : val;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(b67_ul_knobs); i++)
		if (!strcmp(name, b67_ul_knobs[i].name))
			break;
	/* The 802.11be cores have the block elsewhere: none of its words */
	if (i == ARRAY_SIZE(b67_ul_knobs) || wl->chip->be)
		return -ENOENT;
	k = &b67_ul_knobs[i];
	if (clear) {
		__clear_bit(i, &ul->knobs.set);
		ul->knobs.val[i] = 0;
		return 0;
	}
	if (val > k->mask >> __ffs(k->mask) ||
	    (k->addr == 0x1778 && !(val & B67_UL_MCTL_MODE)) ||
	    (k->addr == 0x14c0 && val > B67_UL_MURTS_MAX))
		return -ERANGE;
	__set_bit(i, &ul->knobs.set);
	ul->knobs.val[i] = val;
	return 0;
}

int b67_ul_set(struct b67_wl *wl, const char *name, bool clear, u16 val)
{
	int err;

	mutex_lock(&wl->mutex);
	err = __b67_ul_set(wl, name, clear, val);
	mutex_unlock(&wl->mutex);
	return err;
}

/* The counters of all now (enum b67_ulc); with the mutex held */
static void b67_ul_counts(struct b67_wl *wl, u32 *c)
{
	const struct b67_ul *ul = &wl->ap.ul;
	unsigned int i;

	b67_tx_ul_counts(wl->tx, c);
	c[B67_ULC_TB_PPDUS] = READ_ONCE(ul->rx_tb_ppdus);
	c[B67_ULC_TB_US] = READ_ONCE(ul->rx_tb_us);
	c[B67_ULC_TB_MPDUS] = READ_ONCE(ul->rx_tb);
	c[B67_ULC_TB_GAP_SU] = READ_ONCE(ul->tb_gap_su);
	for (i = 0; i < B67_UL_GAPS; i++)
		c[B67_ULC_TB_GAP + i] = READ_ONCE(ul->tb_gaps[i]);
	c[B67_ULC_SU_PPDUS] = READ_ONCE(ul->rx_su_ppdus);
	c[B67_ULC_SU_US] = READ_ONCE(ul->rx_su_us);
	c[B67_ULC_EVENTS] = ul->admissions + ul->evictions;
}

/* A station's now (enum b67_uls) */
static void b67_ul_sta_counts(struct b67_wl *wl, struct b67_sta *s, u32 *c)
{
	struct b67_air air;
	unsigned int i;

	c[B67_ULS_TRIGS] = b67_tx_ul_trigs(wl->tx, s->slot);
	c[B67_ULS_TB_PPDUS] = READ_ONCE(s->ul_tb_ppdus);
	c[B67_ULS_TB_US] = READ_ONCE(s->ul_tb_us);
	c[B67_ULS_TB_MPDUS] = READ_ONCE(s->ul_tb);
	c[B67_ULS_TB_NULLS] = READ_ONCE(s->ul_tb_nulls);
	c[B67_ULS_SU_PPDUS] = READ_ONCE(s->ul_su_ppdus);
	c[B67_ULS_SU_US] = READ_ONCE(s->ul_su_us);
	c[B67_ULS_SU_MPDUS] = READ_ONCE(s->ul_mpdus) - c[B67_ULS_TB_MPDUS];
	c[B67_ULS_DL_FRAMES] = READ_ONCE(s->turns.frames);
	b67_tx_air_get(wl->tx, &s->air, &air);
	c[B67_ULS_DL_STATUSES] = 0;
	for (i = 0; i < B67_SIZES; i++)
		c[B67_ULS_DL_STATUSES] += air.sizes[i];
	c[B67_ULS_DL_MPDUS] = air.mpdus;
	c[B67_ULS_DL_ACKED] = air.acked;
	c[B67_ULS_DL_SUPP] = air.supp;
	c[B67_ULS_DL_US] = air.us;
	b67_tx_ul_brought(wl->tx, s->slot, &c[B67_ULS_TRIG_MPDUS],
			  &c[B67_ULS_TRIG_NULLS]);
}

/*
 * At the survey's tick: the counters now, and those of the period that ends;
 * of a station from its second tick in its slot on. With the mutex held.
 */
static void b67_ul_stats_tick(struct b67_wl *wl)
{
	struct b67_ul_stats *st = &wl->ap.ul.stats;
	DECLARE_BITMAP(seen, B67_STAS) = {};
	u64 now = ktime_get_mono_fast_ns();
	u32 c[B67_ULCS], cs[B67_ULSS];
	unsigned int slot, i;
	struct b67_sta *s;

	b67_ul_counts(wl, c);
	if (st->tick_ns) {
		st->period_ms = div_u64(now - st->tick_ns, NSEC_PER_MSEC);
		for (i = 0; i < B67_ULCS; i++)
			st->last[i] = c[i] - st->at[i];
	}
	memcpy(st->at, c, sizeof(st->at));
	st->tick_ns = now;
	b67_for_each_sta(&wl->ap, s, slot) {
		__set_bit(slot, seen);
		b67_ul_sta_counts(wl, s, cs);
		if (st->sta[slot].on && st->sta[slot].gen == s->gen)
			for (i = 0; i < B67_ULSS; i++)
				st->sta[slot].last[i] = cs[i] -
							st->sta[slot].at[i];
		else
			memset(st->sta[slot].last, 0,
			       sizeof(st->sta[slot].last));
		memcpy(st->sta[slot].at, cs, sizeof(st->sta[slot].at));
		st->sta[slot].on = true;
		st->sta[slot].gen = s->gen;
	}
	for (slot = 0; slot < B67_STAS; slot++)
		if (!test_bit(slot, seen))
			st->sta[slot].on = false;
}

/* The names of the file ul's counters, of enum b67_ulc and b67_uls */
static const char * const b67_ulc_names[B67_ULCS] = {
	[B67_ULC_TRIGS] = "trigs",
	[B67_ULC_TRIGS_BACK] = "trigs_back",
	[B67_ULC_TRIG_STATUSES] = "trig_statuses",
	[B67_ULC_TRIG_1USER] = "trig_statuses_1user",
	[B67_ULC_TRIG_2USERS] = "trig_statuses_2users",
	[B67_ULC_TB_PPDUS] = "tb_ppdus",
	[B67_ULC_TB_US] = "tb_us",
	[B67_ULC_TB_MPDUS] = "tb_mpdus",
	[B67_ULC_TB_GAP_SU] = "tb_gaps_su_between",
	[B67_ULC_TB_GAP] = "tb_gaps_lt500us",
	[B67_ULC_TB_GAP + 1] = "tb_gaps_lt1000us",
	[B67_ULC_TB_GAP + 2] = "tb_gaps_lt2000us",
	[B67_ULC_TB_GAP + 3] = "tb_gaps_lt5000us",
	[B67_ULC_TB_GAP + 4] = "tb_gaps_lt10000us",
	[B67_ULC_TB_GAP + 5] = "tb_gaps_lt20000us",
	[B67_ULC_TB_GAP + 6] = "tb_gaps_ge20000us",
	[B67_ULC_SU_PPDUS] = "su_ppdus",
	[B67_ULC_SU_US] = "su_us",
	[B67_ULC_EVENTS] = "events",
	[B67_ULC_POSTED] = "q25_posted",
	[B67_ULC_BACK] = "q25_back",
	[B67_ULC_LOST] = "q25_lost",
	[B67_ULC_TX_US] = "tx_us",
};

static const char * const b67_uls_names[B67_ULSS] = {
	[B67_ULS_TRIGS] = "trig_statuses",
	[B67_ULS_TB_PPDUS] = "tb_ppdus",
	[B67_ULS_TB_US] = "tb_us",
	[B67_ULS_TB_MPDUS] = "tb_mpdus",
	[B67_ULS_TB_NULLS] = "tb_qos_nulls",
	[B67_ULS_SU_PPDUS] = "su_ppdus",
	[B67_ULS_SU_US] = "su_us",
	[B67_ULS_SU_MPDUS] = "su_mpdus",
	[B67_ULS_DL_FRAMES] = "dl_frames",
	[B67_ULS_DL_STATUSES] = "dl_statuses",
	[B67_ULS_DL_MPDUS] = "dl_mpdus",
	[B67_ULS_DL_ACKED] = "dl_mpdus_acked",
	[B67_ULS_DL_SUPP] = "dl_mpdus_suppressed",
	[B67_ULS_DL_US] = "dl_us",
	[B67_ULS_TRIG_MPDUS] = "trig_mpdus",
	[B67_ULS_TRIG_NULLS] = "trig_qos_nulls",
};

/* @last of @ms a second, or 0 */
static u32 b67_ul_per_s(u32 last, u32 ms)
{
	return ms ? div_u64((u64)last * MSEC_PER_SEC, ms) : 0;
}

/* " NAME value" of knob @i in @knobs, or " NAME -" without one */
static void b67_ul_knob_dump(struct seq_file *m, const char *name,
			     const struct b67_ul_knobs *knobs, unsigned int i)
{
	if (test_bit(i, &knobs->set))
		seq_printf(m, " %s %u", name, knobs->val[i]);
	else
		seq_printf(m, " %s -", name);
}

/*
 * The file ul's read: of the survey's last tick, "<name> <total> <of the
 * period> <a second>" of all, then of each station, then the knobs:
 * "knob <name> <PSM-X word> <mask> set <value> start <value> written
 * <field>", "-" for none, and the UL MCS of the records.
 */
void b67_ul_file_dump(struct b67_wl *wl, struct seq_file *m)
{
	const struct b67_ul *ul = &wl->ap.ul;
	const struct b67_ul_stats *st = &ul->stats;
	const struct b67_ul_knob *k;
	unsigned int i, slot;
	struct b67_sta *s;

	mutex_lock(&wl->mutex);
	seq_printf(m, "UL OFDMA %s, ax_ultrig 0x%x, %u users; period %u ms, tick %lld ms ago\n",
		   b67_ul_on(wl) ? "on" : "off", b67_modparam_ax_ultrig, ul->n,
		   st->period_ms,
		   st->tick_ns ? div_s64(ktime_get_mono_fast_ns() - st->tick_ns,
					 NSEC_PER_MSEC) : -1);
	for (i = 0; i < B67_ULCS; i++)
		seq_printf(m, "all %s %u %u %u\n", b67_ulc_names[i], st->at[i],
			   st->last[i], b67_ul_per_s(st->last[i],
						     st->period_ms));
	b67_for_each_sta(&wl->ap, s, slot) {
		if (!st->sta[slot].on)
			continue;
		seq_printf(m, "sta%u aid %u%s%s\n", slot,
			   b67_sta_to_sta(s)->aid,
			   b67_ul_user(ul, slot) ? " user" : "",
			   s->ul_admitted ? " admitted" : "");
		for (i = 0; i < B67_ULSS; i++)
			seq_printf(m, "sta%u %s %u %u %u\n", slot,
				   b67_uls_names[i], st->sta[slot].at[i],
				   st->sta[slot].last[i],
				   b67_ul_per_s(st->sta[slot].last[i],
						st->period_ms));
	}
	for (i = 0; i < ARRAY_SIZE(b67_ul_knobs); i++) {
		k = &b67_ul_knobs[i];
		seq_printf(m, "knob %s 0x%04x 0x%04x", k->name, k->addr,
			   k->mask);
		b67_ul_knob_dump(m, "set", &ul->knobs, i);
		b67_ul_knob_dump(m, "start", &ul->knobs_on, i);
		b67_ul_knob_dump(m, "written", &ul->knobs_wrote, i);
		seq_putc(m, '\n');
	}
	if (ul->mcs_fixed)
		seq_printf(m, "mcs %u (h13 low byte 0x%02x)\n", ul->mcs,
			   b67_ul_h13_low(ul));
	else
		seq_printf(m, "mcs - (h13 low byte 0x%02x)\n",
			   b67_ul_h13_low(ul));
	mutex_unlock(&wl->mutex);
}

/*
 * The UL rate of a user of the 802.11be cores, whose CM7 leaves it to the host
 * [the stock driver's code]; the steps are this driver's: from the MCS that the
 * station had by itself, one down where a quarter of the MPDUs of a period was
 * bad, two where half was, and one up where no more than one in twenty was, but
 * not for B67_BE_UL_HOLD periods after a step down.
 */
#define B67_BE_UL_RATE_MPDUS		32
#define B67_BE_UL_HOLD			10
static void b67_be_ul_rate(struct b67_wl *wl, struct b67_sta *s)
{
	int max = b67_ul_mcs_max(b67_sta_to_sta(s), b67_ul_nss(s));
	unsigned int mpdus, good;
	struct b67_ul_user u;

	b67_tx_ul_good(wl->tx, s->slot, &mpdus, &good);
	if (mpdus < B67_BE_UL_RATE_MPDUS || wl->ap.ul.mcs_fixed || max < 0)
		return;
	if (s->ul_hold)
		s->ul_hold--;
	s->ul_mcs = min_t(int, s->ul_mcs, max);
	if (4 * good < 3 * mpdus && s->ul_mcs) {
		s->ul_mcs -= min_t(u8, s->ul_mcs, 2 * good < mpdus ? 2 : 1);
		s->ul_hold = B67_BE_UL_HOLD;
	} else if (20 * good >= 19 * mpdus && s->ul_mcs < max && !s->ul_hold) {
		s->ul_mcs++;
	} else {
		return;
	}
	s->ul_count = (s->ul_count + 1) & 7;
	b67_ul_record(wl, s, &u);
	if (b67_tx_ul_post(wl->tx, wl->chanspec, B67_BE_UL_EVENT_RATES, &u))
		wl->ap.ul.failed++;
}

/*
 * The survey's once-a-second work, stock's sweep: one user that sent fewer
 * than B67_UL_RX_KEEP MPDUs in the period that ends is enough for all to leave
 * (14.12 [I]), and so are fewer users than B67_UL_USERS_MIN, as the last one
 * after another's UL MU disabled (15.6 [M]), or one that may be none any more.
 * A user that joined in the period has none to count yet: stock's stayed so
 * (14.12 [M]). Then the next period begins. With the mutex held.
 */
void b67_ul_tick(struct b67_wl *wl)
{
	struct b67_ul *ul = &wl->ap.ul;
	unsigned int i, slot;
	struct b67_sta *s;
	bool stay;

	if (!b67_ulofdma(wl))
		return;
	stay = ul->n >= B67_UL_USERS_MIN;
	for (i = 0; i < ul->n && stay; i++) {
		s = b67_ul_sta(wl, i);
		stay = s && b67_ul_fit(wl, s) &&
		       (!s->ul_whole || b67_ul_sent(s) >= B67_UL_RX_KEEP);
	}
	if (ul->n && !stay && b67_home(wl))
		b67_ul_evict(wl, true);
	for (i = 0; wl->chip->be && b67_home(wl) && i < ul->n; i++) {
		s = b67_ul_sta(wl, i);
		if (s)
			b67_be_ul_rate(wl, s);
	}
	b67_for_each_sta(&wl->ap, s, slot) {
		s->ul_period = b67_ul_period(s);
		WRITE_ONCE(s->ul_mpdus_at, s->ul_mpdus_at + s->ul_period);
		s->ul_tb_nulls_at = READ_ONCE(s->ul_tb_nulls);
	}
	for (i = 0; i < ul->n; i++) {
		s = b67_ul_sta(wl, i);
		if (s)
			s->ul_whole = true;
	}
	b67_ul_stats_tick(wl);
}

/*
 * The users leave before what the hardware does not do with them: a switch,
 * a visit, one's removal (mac80211 removes a BSS's stations before its
 * stop). With events while the MAC runs on the chanspec, without else. With
 * the mutex held.
 */
void b67_ul_shut(struct b67_wl *wl)
{
	b67_ul_evict(wl, b67_home(wl) && !wl->ap.ul.broken);
}

/* A station leaves: if it is a user, all are, as fewer than two are left */
void b67_ul_leave(struct b67_wl *wl, struct b67_sta *s)
{
	struct b67_ul *ul = &wl->ap.ul;
	unsigned int i;

	for (i = 0; i < ul->n; i++)
		if (b67_ul_sta(wl, i) == s) {
			b67_ul_shut(wl);
			return;
		}
}

/* At the down: none is a user, and the up writes the list empty */
void b67_ul_reset(struct b67_wl *wl)
{
	struct b67_ul *ul = &wl->ap.ul;

	clear_bit(B67_AP_UL, &wl->ap.dirty);
	b67_ul_evict(wl, false);
	memset(ul->list, 0, sizeof(ul->list));
	ul->broken = false;
	memset(&ul->rx, 0, sizeof(ul->rx));
	memset(&ul->stats, 0, sizeof(ul->stats));
}

void b67_ul_dump(struct b67_wl *wl, struct seq_file *m)
{
	const struct b67_ul *ul = &wl->ap.ul;
	unsigned int i;

	seq_printf(m, "UL OFDMA: %s%s; %u admissions, %u evictions, %u users admitted, %u evicted, %u records of new streams, %u events failed, %u stations not admitted for want of records, %u users dropped without an event; %u MPDUs of HE TB PPDUs, %u of them with their trigger's rate; users in slots",
		   b67_ul_on(wl) ? "on" : "off",
		   ul->broken ? " (broken)" : "", ul->admissions,
		   ul->evictions, ul->admitted, ul->evicted, ul->updates,
		   ul->failed,
		   ul->gated, ul->dropped, READ_ONCE(ul->rx_tb),
		   READ_ONCE(ul->rx_tb_trig));
	for (i = 0; i < ul->n; i++)
		seq_printf(m, " %u", ul->slot[i]);
	seq_puts(m, "; list");
	for (i = 0; i < B67_UL_USERS_MAX; i++)
		seq_printf(m, " %04x", ul->list[i]);
	seq_putc(m, '\n');
}

/*
 * The rates that the RX path gave the MPDUs of HE TB PPDUs since the up, for
 * the file rx: those of their triggers, of their users' last ones (not marked
 * known), none. It counts on: the total is read last, as it is the first
 * counted.
 */
void b67_ul_rx_dump(struct b67_wl *wl, struct seq_file *m)
{
	const struct b67_ul *ul = &wl->ap.ul;
	unsigned int trig, last, tb;

	if (!b67_ulofdma(wl))
		return;
	trig = READ_ONCE(ul->rx_tb_trig);
	last = READ_ONCE(ul->rx_tb_last);
	tb = max(READ_ONCE(ul->rx_tb), trig + last);
	seq_printf(m, "UL OFDMA: %u MPDUs of HE TB PPDUs: %u with their trigger's rate, %u with their user's last trigger's, not marked known, %u with none\n",
		   tb, trig, last, tb - trig - last);
}

/* A station's OM Control, and how often it changed */
void b67_om_dump(const struct b67_sta *s, struct seq_file *m)
{
	static const char *const what[B67_OM_STEPS] = {
		[B67_OM_STEP_DL] = "the leave of DL OFDMA",
		[B67_OM_STEP_LINK] = "the link record",
		[B67_OM_STEP_UL] = "an event of UL OFDMA",
	};
	u16 om = READ_ONCE(s->om);
	u32 changes = READ_ONCE(s->om_changes);
	unsigned int i;
	u32 us;

	if (!(om & B67_OM_SET)) {
		seq_puts(m, "UL: OM Control: none\n");
		return;
	}
	seq_printf(m, "UL: OM Control: 0x%03lx, %u changes: %lu RX streams, %u MHz, %lu TX streams%s%s%s%s\n",
		   om & ~B67_OM_SET, changes, FIELD_GET(B67_OM_RX_NSS, om) + 1,
		   20U << FIELD_GET(B67_OM_BW, om),
		   FIELD_GET(B67_OM_TX_NSTS, om) + 1,
		   om & B67_OM_UL_MU_DIS ? ", UL MU disabled" : "",
		   om & B67_OM_UL_MU_DATA_DIS ? ", UL MU data disabled" : "",
		   om & B67_OM_ER_SU_DIS ? ", ER SU disabled" : "",
		   om & B67_OM_RESOUND ? ", resounding asked for" : "");
	seq_puts(m, "UL: after the last OM Control, in us:");
	for (i = 0; i < B67_OM_STEPS; i++) {
		us = READ_ONCE(s->om_us[i]);
		seq_printf(m, "%s %s ", i ? "," : "", what[i]);
		if (us == U32_MAX)
			seq_puts(m, "none");
		else
			seq_printf(m, "%u", us);
	}
	seq_putc(m, '\n');
}

/* A station's, with the mutex held */
void b67_ul_sta_dump(struct b67_wl *wl, struct b67_sta *s, struct seq_file *m)
{
	const struct b67_ul_ctl *d = &s->ul_data_ctl, *n = &s->ul_null_ctl;
	struct b67_ul_trig trig;
	unsigned int t;

	seq_printf(m, "UL: %u QoS data MPDUs, %u of them in HE TB PPDUs, %u in the last period; %u QoS nulls; A-Control: %u UPH (last 0x%02x), %u CAS, %u BSR, %u OM, %u others; record: MCS %u, target RSSI %u%s\n",
		   READ_ONCE(s->ul_mpdus), READ_ONCE(s->ul_tb), s->ul_period,
		   READ_ONCE(s->ul_nulls), READ_ONCE(d->uph),
		   READ_ONCE(d->uph_last), READ_ONCE(d->cas),
		   READ_ONCE(d->bsr), READ_ONCE(d->om),
		   READ_ONCE(d->other), s->ul_mcs, s->ul_rssi,
		   s->ul_trig ? ", triggered" : "");
	seq_printf(m, "UL: QoS nulls' A-Control: %u UPH (last 0x%02x), %u CAS, %u BSR, %u OM, %u others; queue sizes: %u of QoS data, %u of them not 0, the last %u; %u of QoS nulls, %u of them not 0, the last %u\n",
		   READ_ONCE(n->uph), READ_ONCE(n->uph_last), READ_ONCE(n->cas),
		   READ_ONCE(n->bsr), READ_ONCE(n->om), READ_ONCE(n->other),
		   READ_ONCE(d->qs), READ_ONCE(d->qs_set), READ_ONCE(d->qs_last),
		   READ_ONCE(n->qs), READ_ONCE(n->qs_set),
		   READ_ONCE(n->qs_last));
	b67_om_dump(s, m);
	t = b67_tx_ul_trig(wl->tx, s->slot, -1, &trig);
	if (t)
		seq_printf(m, "UL: %u trigger statuses; the last: Common Info %010llx, User Info %08x (RU %lu, MCS %lu, streams %lu), target RSSI %u\n",
			   t, trig.ci, trig.ui,
			   FIELD_GET(B67_TRIG_UI_RU, trig.ui),
			   FIELD_GET(B67_TRIG_UI_MCS, trig.ui),
			   FIELD_GET(B67_TRIG_UI_NSS, trig.ui) + 1,
			   trig.rssi);
}
