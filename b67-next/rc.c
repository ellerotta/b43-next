// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The rates of the 802.11ax cores' stations
 *
 * A station's rate record has four, which the hardware tries in turn for each
 * of its frames. mac80211's rate control is not asked: it knows neither the
 * records nor which rates are known to work.
 *
 * What a rate is worth comes from the TX status alone, which has the tries and
 * the acknowledged MPDUs of each of the four and names the record they are
 * from. Of those an average share of success is kept for each rate. A record
 * has the best rate first, by the share and by the time that a frame takes,
 * and slower ones after it, the last for the weakest link. From time to time
 * the next faster one is put before it: a trial, which the same status decides.
 * Of more streams only the rate that the stock driver probes is tried.
 * A first rate that is not the best one waits for its next trial, twice as long
 * every time. At the start, while neither the first rate nor a faster one has
 * had an ack, a status in which the first one had none takes it a step down at
 * once, without a trial. There are no frames for probing, and nothing here
 * depends on the format but the list of the rates; of a station without HT they
 * are its legacy ones. Only one that the user leaves a single rate has a fixed
 * one.
 *
 * The hardware takes the MCS and the streams of a user of DL OFDMA from the
 * first rate of its record too, for its RU of an HE MU PPDU (ofdma-dl.md 16.6).
 * There the same rate may do much worse than alone, on the upper RU above all,
 * and which RU a user gets is the microcode's choice, which changes within
 * seconds. So each rate has a second share, of HE MU PPDUs alone, and what it
 * is worth to a user is by both, each as much as the first rate's tries of late
 * were of its kind: what the mix of PPDUs that the station gets delivers of it.
 * In an HE MU PPDU the slower rates of a record are never tried, so those have
 * no share there of their own: the next one that has none is hoped to do well
 * below one that fails, and is tried then (b67_rc_untried()). A station without
 * HE MU PPDUs has none of this.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bug.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/moduleparam.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <net/mac80211.h>

#include "b67.h"
#include "main.h"
#include "ofdma.h"
#include "plcp.h"
#include "rc.h"
#include "txrec.h"

#define B67_RC_STREAMS			2
#define B67_RC_MCSES			14

/* All of these were chosen, none is from the stock driver */
#define B67_RC_SHARE			4096	/* Every try is acked */
#define B67_RC_TRIES			8	/* Of the first, for an update */
#define B67_RC_MS			100	/* Between two updates */
#define B67_RC_TRIAL_MS			20	/* To the end of a trial */
#define B67_RC_WAIT_MAX			16	/* s */
#define B67_RC_BITS			12000	/* Of an MPDU */
#define B67_RC_US			300	/* Of a PPDU besides its MPDUs */

/* And of users of DL OFDMA */
#define B67_RC_MU_S			3	/* To the end of a share */
#define B67_RC_MU_LOST			16	/* Lost in a row: an update */
#define B67_RC_MU_WAIT_MAX		4	/* s: as the RUs change */
#define B67_RC_MU_LEAST			(B67_RC_SHARE / 16)

/*
 * Not chosen: the stock driver's is above 97.5 and at most 102.083 MBit/s, of
 * entry 0's rate at its own GI (rates-ax.md 2 E16, 7 [M]). No HE rate of 20 to
 * 80 MHz, of one or two streams and any of the three GIs, is in between.
 */
#define B67_RC_FAST			1000

/*
 * Off by default. The microcode sounds a station for its beamformed rate
 * entries alone, and its first sounding of an HE beamformee (an RTL8852CE)
 * wedged the MAC right after the station's report, each time, at 149/80 and
 * 36/80: no beacon, no ACK, no TX status. Without such entries nothing was
 * sounded and nothing wedged. The stock driver sounds the same station at HE
 * with the same NDPA; what of its set-up keeps the microcode from wedging is
 * not known (BFFIX.md). At VHT no beamformee that answers a sounding has met
 * this driver yet. The microcode also sounds the users of DL OFDMA, without
 * such entries and so whatever this is, with an HE NDPA of one STA, as the
 * stock driver's with txbf 0 (ofdma-dl.md 16.23 [M]); that wedged the MAC the
 * same way at an MT7922's report (DLSOUND.md).
 *
 * The 802.11be cores have another microcode, which sounds a station for the
 * same entries [its code]. They take the parameter at the load, with the
 * capabilities (b67_rc_txbf_be()); off later, it is off for them too.
 */
static bool modparam_ax_txbf;
module_param_named(ax_txbf, modparam_ax_txbf, bool, 0644);
MODULE_PARM_DESC(ax_txbf,
		 "802.11ax: beamform to SU beamformees, from their next rates; their sounding may wedge the MAC (default off). An RTL8852CE client's first HE sounding did, and other stations may lose their association during the stall. DL OFDMA's users (ax_dlofdma) are sounded whatever this is. A TX stall while a station is beamformed or a user of DL OFDMA turns both off until the module is reloaded");

/* Six times the data bits of a subcarrier of a stream, by the MCS */
static const u8 b67_rc_bits[] = {
	3, 6, 9, 12, 18, 24, 27, 30, 36, 40, 45, 50, 54, 60,
};

/* The data subcarriers of 20, 40, 80 and 160 MHz */
static const u16 b67_rc_tones[] = { 52, 108, 234, 468 };
/* Of HE and EHT */
static const u16 b67_rc_he_tones[] = { 234, 468, 980, 1960 };

/*
 * The GIs of the rates, as the columns of the known ones (b67_rate_known()):
 * the long one, the short one, and of HE and EHT the longest, which a list has
 * with ax_he32 or where the user asks for it (b67_rc_he_gis()). Where a rate
 * fails, one of a longer GI is no faster than one of a lower MCS: the list is
 * not gone down by the GI alone.
 */
enum b67_rc_gis {
	B67_RC_GI_LONG,			/* HE, EHT: 1.6 us with the 2x LTF */
	B67_RC_GI_SHORT,		/* HE, EHT: 0.8 us with the 2x LTF */
	B67_RC_GI_LONGEST,		/* HE, EHT: 3.2 us with the 4x LTF */
	B67_RC_GIS,
};

/* That of a format, as the rates have it (b67_rate.gi) */
static u8 b67_rc_gi(u8 format, unsigned int g)
{
	static const u8 he[B67_RC_GIS] = {
		B67_RATE_HE_GI_1_6, B67_RATE_HE_GI_0_8, B67_RATE_HE_GI_3_2,
	};

	if (format >= B67_FORMAT_HE)
		return he[g];
	return g == B67_RC_GI_SHORT;
}

/* The GI of a rate, B67_RC_GI_*: of a legacy one the long one */
static unsigned int b67_rc_g(const struct b67_rate *rate)
{
	unsigned int g;

	for (g = 0; rate->format >= B67_FORMAT_HT && g < B67_RC_GIS; g++)
		if (rate->gi == b67_rc_gi(rate->format, g))
			return g;
	return B67_RC_GI_LONG;
}

static bool b67_rc_sgi(const struct b67_rate *rate)
{
	return b67_rc_g(rate) == B67_RC_GI_SHORT;
}

/*
 * The GI that a step down from a rate keeps: the longest, or else the long
 * one, as the stock driver's records go down at the long GI (rates-vht-he.md
 * 10.6)
 */
static unsigned int b67_rc_held(const struct b67_rate *rate)
{
	return b67_rc_g(rate) == B67_RC_GI_LONGEST ? B67_RC_GI_LONGEST :
						     B67_RC_GI_LONG;
}

/*
 * How near a rate of the GI @have is to one of @want, of the same MCS or of
 * a list of slower ones: 0 the same, then the long one, then the short one;
 * the longest only where it is asked for, -1 else. Rate control gets to the
 * longest one only by its slowest first rate (b67_rc_below()), and from there
 * by the rates of it.
 */
static int b67_rc_near(unsigned int want, unsigned int have)
{
	if (have == want)
		return 0;
	if (have == B67_RC_GI_LONGEST)
		return -1;
	return have == B67_RC_GI_LONG ? 1 : 2;
}

/*
 * A step of a search for the rate with the GI @want, or with the nearest one:
 * takes rate @i of the list if its GI is nearer than @best, that of the rate
 * @found before (-1: none, INT_MAX). Returns whether it is @want itself, so
 * that no later one is nearer.
 */
static bool b67_rc_nearer(const struct b67_rc *rc, unsigned int want, int i,
			  int *found, int *best)
{
	int near = b67_rc_near(want, b67_rc_g(&rc->r[i].rate));

	if (near >= 0 && near < *best) {
		*found = i;
		*best = near;
	}
	return !*best;
}

/*
 * In 100 kBit/s: of HT and VHT a symbol of 4 us, 3.6 us with the short GI, and
 * of HE and EHT one of 14.4 us, 13.6 us with the GI of 0.8 us and 16 us with
 * that of 3.2 us [std]. The divisors are 60 times the symbol in us.
 */
static u16 b67_rc_bitrate(const struct b67_rate *rate)
{
	static const u16 he[B67_RC_GIS] = { 864, 816, 960 };
	u32 bits = b67_rc_bits[rate->mcs] * rate->streams;
	bool sgi = b67_rc_sgi(rate);

	if (rate->format >= B67_FORMAT_HE)
		return DIV_ROUND_CLOSEST(bits * b67_rc_he_tones[rate->bw] *
					 100, he[b67_rc_g(rate)]);
	return DIV_ROUND_CLOSEST(bits * b67_rc_tones[rate->bw] * 100,
				 sgi ? 216 : 240);
}

/* Returns whether a record may have it, on the cores of a mask */
static bool b67_rc_rate_mcs(struct b67_rate *rate, u8 format, u8 streams,
			    u8 mcs, unsigned int g, bool ldpc, bool stbc,
			    u8 bw, u8 cores)
{
	*rate = (struct b67_rate) {
		.format = format,
		.streams = streams,
		.mcs = mcs,
		.bw = bw,
		.gi = b67_rc_gi(format, g),
		.ldpc = ldpc,
		.stbc = stbc,
		.cores = cores,
	};
	return b67_rate_known(rate);
}

/*
 * Those of a format that the user leaves, a bit for each MCS of a stream. EHT
 * has HE's, and MCS 12 and 13 where all of HE's are left.
 */
static u16 b67_rc_mask_mcs(const struct b67_rc_mask *mask, u8 format,
			   unsigned int s)
{
	switch (format) {
	case B67_FORMAT_HT:
		return mask->ht[s];
	case B67_FORMAT_VHT:
		return mask->vht[s];
	case B67_FORMAT_EHT:
		return mask->he[s] == GENMASK(11, 0) ? GENMASK(13, 0) :
						       mask->he[s];
	default:
		return mask->he[s];
	}
}

/*
 * The GIs of HE that the user leaves, a bit for each B67_RC_GI_*: 0.8 and
 * 1.6 us with the 2x LTF, and 3.2 us with the 4x one, which every HE station
 * takes [std]. That one with ax_he32 (b67_rate_he32()), or where the user asks
 * for it, by its GI or its LTF: the stock driver's rate control never writes
 * it, and its forced rates do (rates-ax.md 2, E16 [M]). Neither the 1x LTF nor
 * the 4x one with 0.8 us was ever written (rates-ax.md 2, 11 [M]).
 */
static u8 b67_rc_he_gis(const struct b67_rc_mask *mask)
{
	u8 gis = GENMASK(B67_RC_GIS - 1, 0);

	if (mask->he_gi == 0xFF && mask->he_ltf == 0xFF && !b67_rate_he32())
		return BIT(B67_RC_GI_LONG) | BIT(B67_RC_GI_SHORT);
	switch (mask->he_gi) {
	case NL80211_RATE_INFO_HE_GI_0_8:
		gis &= BIT(B67_RC_GI_SHORT);
		break;
	case NL80211_RATE_INFO_HE_GI_1_6:
		gis &= BIT(B67_RC_GI_LONG);
		break;
	case NL80211_RATE_INFO_HE_GI_3_2:
		gis &= BIT(B67_RC_GI_LONGEST);
		break;
	}
	switch (mask->he_ltf) {
	case 0xFF:
		break;
	case NL80211_RATE_INFO_HE_2XLTF:
		gis &= ~BIT(B67_RC_GI_LONGEST);
		break;
	case NL80211_RATE_INFO_HE_4XLTF:
		gis &= BIT(B67_RC_GI_LONGEST);
		break;
	default:
		gis = 0;
	}
	return gis;
}

/*
 * A format with rates, but none that a record may have of both cores at the
 * long GI, or of HE with LDPC at a GI that the user leaves, is refused. Those
 * of 20 MHz tell: of HE with LDPC each MCS is known at each GI and bandwidth
 * (b67_rates_known), so that only a GI and an LTF that leave none are refused.
 */
static bool b67_rc_mask_format(const struct b67_rc_mask *mask, u8 format)
{
	u8 gis = format == B67_FORMAT_HE ? b67_rc_he_gis(mask) :
					   BIT(B67_RC_GI_LONG);
	struct b67_rate rate;
	unsigned int s, mcs, g;
	bool any = false;
	u16 left;

	for (s = 0; s < B67_RC_STREAMS; s++) {
		left = b67_rc_mask_mcs(mask, format, s);
		any |= left;
		for (mcs = 0; mcs < B67_RC_MCSES; mcs++)
			for (g = 0; g < B67_RC_GIS; g++)
				if (left & BIT(mcs) && gis & BIT(g) &&
				    b67_rc_rate_mcs(&rate, format, s + 1, mcs,
						    g, format == B67_FORMAT_HE,
						    false, 0, B67_RATE_CORES))
					return true;
	}
	return !any;
}

bool b67_rc_mask_ok(const struct b67_rc_mask *mask)
{
	return b67_rc_mask_format(mask, B67_FORMAT_HT) &&
	       b67_rc_mask_format(mask, B67_FORMAT_VHT) &&
	       b67_rc_mask_format(mask, B67_FORMAT_HE);
}

/*
 * Whether the user asks for HE of 3.2 us, by its GI or its LTF, of HE MCS
 * that it leaves: ax_he32's, of no mask, is not asked for
 */
bool b67_rc_mask_longest(const struct b67_rc_mask *mask)
{
	return (mask->he[0] || mask->he[1]) &&
	       (mask->he_gi != 0xFF || mask->he_ltf != 0xFF) &&
	       b67_rc_he_gis(mask) & BIT(B67_RC_GI_LONGEST);
}

/* The fastest comes first */
static void b67_rc_add(struct b67_rc *rc, const struct b67_rc_rate *r)
{
	unsigned int i;

	if (WARN_ON_ONCE(rc->n >= B67_RC_RATES))
		return;
	for (i = rc->n; i && rc->r[i - 1].bitrate < r->bitrate; i--)
		rc->r[i] = rc->r[i - 1];
	rc->r[i] = *r;
	rc->n++;
}

static void b67_rc_legacy(struct b67_rc_rate *r, const struct b67_wl *wl,
			  unsigned int idx)
{
	const struct ieee80211_supported_band *sband = &wl->sband;

	*r = (struct b67_rc_rate) {
		.bitrate = sband->bitrates[idx].bitrate,
	};
	b67_rate_legacy(&r->rate, sband->bitrates[idx].hw_value,
			wl->ax.txchain);
}

/* The legacy rates of the station, the known ones that the user leaves */
static u32 b67_rc_supp(const struct b67_wl *wl,
		       const struct ieee80211_sta *sta)
{
	const struct ieee80211_supported_band *sband = &wl->sband;
	u32 supp = sta->deflink.supp_rates[sband->band] &
		   b67_sta_mask(wl, b67_sta_priv(sta))->legacy;
	struct b67_rate rate;
	unsigned int i;

	for (i = 0; i < sband->n_bitrates; i++) {
		b67_rate_legacy(&rate, sband->bitrates[i].hw_value,
				wl->ax.txchain);
		if (!b67_rate_known(&rate))
			supp &= ~BIT(i);
	}
	return supp;
}

/* Whether an HE station takes LDPC: else it has BCC alone [std] */
bool b67_rc_he_ldpc(const struct ieee80211_sta *sta)
{
	return sta->deflink.he_cap.he_cap_elem.phy_cap_info[1] &
	       IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD;
}

/*
 * The best format that the station has. HE without LDPC is known at 20 MHz
 * alone, as BCC is of RUs of up to 242 tones [std] (b67_rates_known): such a
 * station is of HE only where it has no wider HE channel width on either band
 * (HE PHY byte 0), which mac80211 takes its bandwidth from. One that has is
 * of VHT or HT. EHT is of the stations that mac80211 has it of, only where the
 * band has it (be_eht), and with LDPC alone: no entry of BCC is known.
 */
u8 b67_rc_format(const struct ieee80211_sta *sta)
{
	const struct ieee80211_link_sta *link = &sta->deflink;

	if (link->eht_cap.has_eht && b67_rc_he_ldpc(sta))
		return B67_FORMAT_EHT;
	if (link->he_cap.has_he &&
	    (b67_rc_he_ldpc(sta) ||
	     !(link->he_cap.he_cap_elem.phy_cap_info[0] &
	       (IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
		IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
		IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G |
		IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_80PLUS80_MHZ_IN_5G))))
		return B67_FORMAT_HE;
	if (link->vht_cap.vht_supported)
		return B67_FORMAT_VHT;
	if (link->ht_cap.ht_supported)
		return B67_FORMAT_HT;
	return B67_FORMAT_OFDM;
}

/*
 * The highest MCS of EHT that a station receives at a bandwidth of so many
 * streams, or -1: of one of 20 MHz alone, by HE's widths as mac80211 has it
 * (ieee80211_eht_mcs_nss_size()), another map
 */
static int b67_rc_eht_mcs(const struct ieee80211_sta *sta, u8 bw,
			  unsigned int streams)
{
	const struct ieee80211_link_sta *link = &sta->deflink;
	const struct ieee80211_eht_mcs_nss_supp *map =
		&link->eht_cap.eht_mcs_nss_supp;
	const struct ieee80211_eht_mcs_nss_supp_bw *wide =
		bw == 3 ? &map->bw._160 : &map->bw._80;
	u8 n[4] = { 0, wide->rx_tx_mcs9_max_nss, wide->rx_tx_mcs11_max_nss,
		    wide->rx_tx_mcs13_max_nss };
	int i;

	if (!(link->he_cap.he_cap_elem.phy_cap_info[0] &
	      (IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
	       IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
	       IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G)))
		memcpy(n, &map->only_20mhz, sizeof(n));
	for (i = ARRAY_SIZE(n) - 1; i >= 0; i--)
		if (u8_get_bits(n[i], IEEE80211_EHT_MCS_NSS_RX) >= streams)
			return 7 + 2 * i;
	return -1;
}

/*
 * Those of a format that the station has at a bandwidth, a bit for each MCS of
 * a stream
 */
static u16 b67_rc_sta_mcs(const struct ieee80211_sta *sta, u8 format,
			  u8 bw, unsigned int s)
{
	const struct ieee80211_link_sta *link = &sta->deflink;
	const struct ieee80211_he_mcs_nss_supp *he =
		&link->he_cap.he_mcs_nss_supp;
	unsigned int map;

	/* Of VHT and HE two bits a stream count, with the same for none */
	switch (format) {
	case B67_FORMAT_HT:
		return link->ht_cap.mcs.rx_mask[s];
	case B67_FORMAT_VHT:
		if (!link->vht_cap.vht_supported)
			return 0;
		map = le16_to_cpu(link->vht_cap.vht_mcs.rx_mcs_map);
		map = map >> 2 * s & 3;
		return map == IEEE80211_VHT_MCS_NOT_SUPPORTED ?
		       0 : GENMASK(7 + map, 0);
	case B67_FORMAT_EHT:
		return BIT(b67_rc_eht_mcs(sta, bw, s + 1) + 1) - 1;
	default:
		map = le16_to_cpu(bw == 3 ? he->rx_mcs_160 : he->rx_mcs_80);
		map = map >> 2 * s & 3;
		return map == IEEE80211_HE_MCS_NOT_SUPPORTED ?
		       0 : GENMASK(7 + 2 * map, 0);
	}
}

/*
 * The GIs of a format at a bandwidth that the station takes and the user
 * leaves, a bit for each B67_RC_GI_*. Every station of HE takes those of HE
 * (b67_rc_he_gis()), and one of EHT the same of EHT [std]; its 3.2 us, with
 * ax_he32, is not taken where DL OFDMA may make the station a user: an HE MU
 * PPDU has the GI of its lower-RU user's entry 0, and only 0.8 and 1.6 us were
 * seen there (ofdma-dl.md 16.14 Q16 [M]). The mask of it is refused with
 * ax_dlofdma there (b67_op_set_bitrate_mask()), and a station that has one of
 * before is no user (b67_ofdma_stays()). That of VHT at 20 and 40 MHz is in the
 * HT capabilities, as minstrel_ht has it.
 */
static u8 b67_rc_gis(const struct b67_wl *wl,
		     const struct ieee80211_sta *sta, u8 format, u8 bw)
{
	static const u16 ht[] = { IEEE80211_HT_CAP_SGI_20,
				  IEEE80211_HT_CAP_SGI_40 };
	const struct b67_rc_mask *mask = b67_sta_mask(wl, b67_sta_priv(sta));
	const struct ieee80211_link_sta *link = &sta->deflink;
	bool sgi;
	u8 gis;

	if (format >= B67_FORMAT_HE) {
		gis = b67_rc_he_gis(mask);
		if (b67_ofdma_on(wl) && !b67_rc_mask_longest(mask))
			gis &= ~BIT(B67_RC_GI_LONGEST);
		return gis;
	}
	if (bw == 3)
		sgi = link->vht_cap.cap & IEEE80211_VHT_CAP_SHORT_GI_160;
	else if (bw == 2)
		sgi = link->vht_cap.cap & IEEE80211_VHT_CAP_SHORT_GI_80;
	else
		sgi = link->ht_cap.cap & ht[bw];
	return sgi && mask->gi != NL80211_TXRATE_FORCE_LGI ?
	       BIT(B67_RC_GI_LONG) | BIT(B67_RC_GI_SHORT) :
	       BIT(B67_RC_GI_LONG);
}

/*
 * Whether the station takes LDPC in the format: of HT where it says so and the
 * band does (mac80211 leaves it only then), of VHT and HE where it says so; EHT
 * has no bit of its own [std]
 */
static bool b67_rc_ldpc(const struct ieee80211_sta *sta, u8 format)
{
	if (format == B67_FORMAT_HT)
		return sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_LDPC_CODING;
	if (format == B67_FORMAT_VHT)
		return sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXLDPC;
	return b67_rc_he_ldpc(sta);
}

/*
 * Whether the station takes STBC of one stream in the format, of HT and VHT:
 * mac80211 leaves its RX STBC only where the band has TX STBC. Never of HE,
 * whatever the station's STBC_RX_UNDER_80MHZ: the stock driver never writes it
 * by default, and its microcode stopped again and again at the one HE STBC
 * entry that `wl stbc_tx 1` made (rates-vht-he.md 9.3, H4 [M]).
 */
static bool b67_rc_stbc(const struct ieee80211_sta *sta, u8 format)
{
	if (format == B67_FORMAT_HT)
		return sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_RX_STBC;
	if (format == B67_FORMAT_VHT)
		return sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXSTBC_MASK;
	return false;
}

/*
 * Whether the station is an SU beamformee in the format, of VHT and HE.
 * mac80211 leaves that of VHT only where the band has the SU beamformer. Of
 * HE with LDPC alone: no station of BCC was captured, so the stock driver's
 * sounding of one (link word 10) and its beamformed entries of BCC are not
 * known [U]. That keeps it out of DL OFDMA too (b67_ofdma_stays()). None in
 * EHT, whose sounding is not there.
 */
bool b67_rc_bfee(const struct ieee80211_sta *sta, u8 format)
{
	const struct ieee80211_link_sta *link = &sta->deflink;

	if (format == B67_FORMAT_VHT)
		return link->vht_cap.cap & IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE;
	if (format == B67_FORMAT_HE)
		return b67_rc_he_ldpc(sta) &&
		       link->he_cap.he_cap_elem.phy_cap_info[4] &
		       IEEE80211_HE_PHY_CAP4_SU_BEAMFORMEE;
	return false;
}

/*
 * How many streams an NDP to a beamformee may have, less 1, up to 80 MHz. A
 * VHT station of mac80211 lowers it to its AP's own number, 0 for this driver's
 * (ieee80211_add_vht_ie()): the stock driver sounds none that has 0 [its code]
 */
u8 b67_rc_bfee_nsts(const struct ieee80211_sta *sta, u8 format)
{
	const struct ieee80211_link_sta *link = &sta->deflink;

	if (format == B67_FORMAT_VHT)
		return FIELD_GET(IEEE80211_VHT_CAP_BEAMFORMEE_STS_MASK,
				 link->vht_cap.cap);
	return FIELD_GET(IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_UNDER_80MHZ_MASK,
			 link->he_cap.he_cap_elem.phy_cap_info[4]);
}

/*
 * Whether the BSS announces the SU beamformer of the format, of VHT and HE. A
 * station need not answer a sounding of an AP that does not: rtw89 sets up its
 * beamformee only for one that does (rtw89_sta_has_beamformer_cap()), and
 * mt7915 and ath11k beamform only where their BSS announces it. The stock
 * driver's beacons announce it, with txbf 0 too (rates-vht-he.md 8.2).
 */
static bool b67_rc_bfer(const struct ieee80211_bss_conf *conf, u8 format)
{
	if (format == B67_FORMAT_VHT)
		return conf->vht_su_beamformer;
	if (format == B67_FORMAT_HE)
		return conf->he_su_beamformer;
	return false;
}

/*
 * Whether stations may be beamformed, and so sounded: with ax_txbf, until a
 * TX stall comes while one is, or is a user of DL OFDMA (b67_watch_txbf()).
 */
bool b67_rc_txbf(const struct b67_wl *wl)
{
	return b67_cap(wl, B67_CAP_TXBF) && READ_ONCE(modparam_ax_txbf) &&
	       (!wl->chip->be || wl->be_txbf) &&
	       !READ_ONCE(wl->watch.txbf_off);
}

/*
 * With the band's capabilities, while the core is down: whether an 802.11be
 * core may sound. Its next up writes the words for that (b67_be_mac_words()),
 * and only a BSS that announces the beamformer has stations beamformed
 * (b67_rc_bfer()), so the parameter turned on later does nothing.
 */
void b67_rc_txbf_be(struct b67_wl *wl)
{
	wl->be_txbf = wl->chip->be && READ_ONCE(modparam_ax_txbf) &&
		      wl->ax.txchain == B67_PHY_AX_CORE_MASK;
}

/*
 * At the station's first ADDBA request, with the mutex held: from then on it
 * may be beamformed, where its BSS announces the SU beamformer of its format.
 * The stock driver's first record with beamformed entries is the one of its
 * first ADDBA request, after link word 10, in all 34 captured associations
 * (rates-vht-he.md 9.1 and 9.6). Returns whether the rates change.
 */
bool b67_rc_steer(struct b67_rc *rc, const struct b67_wl *wl,
		  const struct ieee80211_sta *sta,
		  const struct ieee80211_bss_conf *conf)
{
	u8 format = b67_rc_format(sta);
	bool was = rc->steer;

	rc->steer = b67_rc_bfer(conf, format);
	return !was && rc->steer && b67_rc_txbf(wl) &&
	       b67_rc_bfee(sta, format);
}

/*
 * Whether the station has a beamformed rate, with the mutex held: then the
 * microcode may sound it
 */
bool b67_rc_steered(struct b67_rc *rc)
{
	bool bf = false;
	unsigned int i;

	spin_lock_bh(&rc->lock);
	for (i = 0; i < rc->n && !bf; i++)
		bf = rc->r[i].rate.bf;
	spin_unlock_bh(&rc->lock);
	return bf;
}

/*
 * A rate if a record may have it, with LDPC where the station takes it and BCC
 * where not, and of one stream beamformed, or with STBC if it may and the rate
 * is known with it; returns whether. The stock driver beamforms one stream of
 * VHT and HE to an SU beamformee, and then has no STBC (rates-vht-he.md 8.3).
 * Here that is of the station's own format alone, which its link record has,
 * and not of VHT MCS 8 and 9 where they have no beamformed power
 * (b67_rate_bf_power()); from the first ADDBA request on, where the BSS
 * announces it. Neither is of one TX core: the stock driver's records of one
 * have no beamforming (phy/chains.md 6).
 */
static bool b67_rc_add_mcs(struct b67_rc *rc, const struct b67_wl *wl,
			   const struct ieee80211_sta *sta, u8 format,
			   u8 streams, u8 mcs, unsigned int g, u8 bw)
{
	bool both = wl->ax.txchain == B67_PHY_AX_CORE_MASK;
	bool ldpc = b67_rc_ldpc(sta, format);
	bool bf = both && streams == 1 && rc->steer && b67_rc_txbf(wl) &&
		  format == b67_rc_format(sta) &&
		  b67_rc_bfee(sta, format) &&
		  (!wl->chip->be || b67_rc_bfee_nsts(sta, format)) &&
		  b67_rate_bf_power(wl, format, streams, mcs);
	bool stbc = both && streams == 1 && !bf && b67_rc_stbc(sta, format);
	const struct b67_sta *s = b67_sta_priv(sta);
	struct b67_rc_rate r = {};
	const u8 *bssid;

	if (!b67_rc_rate_mcs(&r.rate, format, streams, mcs, g, ldpc, stbc, bw,
			     wl->ax.txchain) &&
	    !b67_rc_rate_mcs(&r.rate, format, streams, mcs, g, ldpc, false, bw,
			     wl->ax.txchain))
		return false;
	r.rate.bf = bf;
	if (format >= B67_FORMAT_HE)
		r.rate.color = b67_sta_color(wl, s);
	/*
	 * The AP of the station interface: see b67_rate_plcp(). Not a TDLS
	 * peer: the PPDUs of a direct link are not to an AP, with VHT group ID
	 * 63 and HE's UL 0 [std]; they go as an AP's to its clients, with the
	 * partial AID 0 of the stock AP's (rates-vht-he.md 1 [M]), not the
	 * peer's [I]
	 */
	if (s->mgd && !s->tdls && format >= B67_FORMAT_VHT) {
		bssid = wl->mgd.vif->bss_conf.bssid;
		r.rate.ul = true;
		r.rate.paid = bssid[5] << 1 | bssid[4] >> 7;
	}
	r.bitrate = b67_rc_bitrate(&r.rate);
	b67_rc_add(rc, &r);
	return true;
}

/*
 * Those of a format that the station and the user leave of the known ones, at
 * a bandwidth, each MCS with each GI: HT has none of 80 MHz. Of one TX core,
 * one stream.
 */
static void b67_rc_init_mcs(struct b67_rc *rc, const struct b67_wl *wl,
			    const struct ieee80211_sta *sta, u8 format,
			    u8 bw)
{
	const struct b67_rc_mask *mask = b67_sta_mask(wl, b67_sta_priv(sta));
	unsigned int s, mcs, g, streams;
	u16 left;
	u8 gis;

	if (format == B67_FORMAT_HT)
		bw = min_t(u8, bw, 1);
	gis = b67_rc_gis(wl, sta, format, bw);
	streams = clamp_t(unsigned int, b67_sta_rx_nss(b67_sta_priv(sta)), 1,
			  B67_RC_STREAMS);
	if (sta->deflink.smps_mode == IEEE80211_SMPS_STATIC)
		streams = 1;
	streams = min_t(unsigned int, streams, hweight8(wl->ax.txchain));
	for (s = 0; s < streams; s++) {
		left = b67_rc_sta_mcs(sta, format, bw, s) &
		       b67_rc_mask_mcs(mask, format, s);
		for (mcs = 0; mcs < B67_RC_MCSES; mcs++)
			for (g = 0; g < B67_RC_GIS; g++)
				if (left & BIT(mcs) && gis & BIT(g))
					b67_rc_add_mcs(rc, wl, sta, format,
						       s + 1, mcs, g, bw);
	}
}

/*
 * The first rate of the list after @from of fewer streams than @streams, or of
 * as many and an MCS below @mcs: the first such with the GI @want, or if none
 * has it the first with the nearest one (b67_rc_near()); -1 none
 */
static int b67_rc_lower(const struct b67_rc *rc, unsigned int from,
			u8 streams, u8 mcs, unsigned int want)
{
	int i, found = -1, best = INT_MAX;
	const struct b67_rate *b;

	for (i = from + 1; i < rc->n_first; i++) {
		b = &rc->r[i].rate;
		if (b->streams > streams ||
		    (b->streams == streams && b->mcs >= mcs))
			continue;
		if (b67_rc_nearer(rc, want, i, &found, &best))
			break;
	}
	return found;
}

/*
 * The next slower rate of a lower MCS or of fewer streams, with the GI that
 * the step keeps (b67_rc_held()) if there is one: what failed at an MCS is not
 * tried again at the same one with the longer GI. Below the lowest the slowest
 * first rate, which is of the longest GI where there are rates of it: so a
 * link that fails at the long one gets to the longest one. Of legacy rates the
 * next slower one.
 */
static u8 b67_rc_below(const struct b67_rc *rc, u8 i)
{
	const struct b67_rate *a = &rc->r[i].rate;
	int j;

	if (a->format < B67_FORMAT_HT)
		return min_t(unsigned int, i + 1, rc->n_first - 1);
	j = b67_rc_lower(rc, i, a->streams, a->mcs, b67_rc_held(a));
	return j >= 0 ? j : rc->n_first - 1;
}

/* The rates of a record: that of a trial, or -1, then the best one */
static void b67_rc_chain(struct b67_rc *rc, int trial, u8 best)
{
	unsigned int i = 0;

	if (trial >= 0)
		rc->chain[i++] = trial;
	rc->chain[i++] = best;
	for (; i < B67_STA_RATES - 1; i++)
		rc->chain[i] = b67_rc_below(rc, rc->chain[i - 1]);
	rc->chain[i] = rc->n - 1;
}

/*
 * The last rate of a record: of those that have been seen there the one for
 * the weakest link, 1 MBit/s on 2.4 GHz and the lowest MCS on 5 GHz; of 20 MHz
 * at 80 MHz, with the longest GI that the list has. The first one is the
 * fastest, with the long GI if there are rates of it, else with the short one,
 * else with the longest: the stock driver's first records
 * begin with the station's fastest rates (at 20 MHz HT MCS 15, VHT MCS 8 of two
 * streams, HE MCS 11 of two) and go down from there.
 * Begun at a slow rate, a station with little traffic stays there: client 2
 * (RTL8812AU) acks and drops MPDUs of 107 and 108 bytes at 468 data bits a
 * symbol (VHT 80 MHz MCS 3 of one stream, MCS 1 of two), which were the first
 * rates of 100 MBit/s there.
 */
static void b67_rc_chain_mcs(struct b67_rc *rc,
			     const struct b67_wl *wl,
			     const struct ieee80211_sta *sta)
{
	const struct b67_rc_mask *mask = b67_sta_mask(wl, b67_sta_priv(sta));
	static const u8 last[] = { B67_RC_GI_LONGEST, B67_RC_GI_LONG,
				   B67_RC_GI_SHORT };
	int i, first = -1, best = INT_MAX;
	struct b67_rc_rate r;
	u8 format, gis;

	rc->n_first = rc->n;
	/* A single rate is one to be tested */
	if (rc->n > 1 && b67_band_2g(wl) &&
	    b67_rc_supp(wl, sta) & BIT(0)) {
		b67_rc_legacy(&r, wl, 0);
		b67_rc_add(rc, &r);
	} else if (rc->n > 1 && rc->r[rc->n - 1].rate.bw) {
		format = rc->r[rc->n - 1].rate.format;
		gis = b67_rc_gis(wl, sta, format, 0);
		if (b67_rc_sta_mcs(sta, format, 0, 0) &
		    b67_rc_mask_mcs(mask, format, 0) & BIT(0))
			for (i = 0; i < ARRAY_SIZE(last); i++)
				if (gis & BIT(last[i]) &&
				    b67_rc_add_mcs(rc, wl, sta, format, 1, 0,
						   last[i], 0))
					break;
	}
	for (i = 0; i < rc->n_first; i++)
		if (b67_rc_nearer(rc, B67_RC_GI_LONG, i, &first, &best))
			break;
	b67_rc_chain(rc, -1, first >= 0 ? first : 0);
}

/*
 * Of a station without HT: its legacy rates that a record may have, or the
 * lowest of the band if there is none. The fastest is the first, and the
 * slowest the last of a record: 1 MBit/s on 2.4 GHz if it has it.
 */
static void b67_rc_chain_legacy(struct b67_rc *rc,
				const struct b67_wl *wl,
				const struct ieee80211_sta *sta)
{
	u32 supp = b67_rc_supp(wl, sta);
	struct b67_rc_rate r;
	unsigned int i;

	for (i = 0; i < wl->sband.n_bitrates; i++)
		if (supp & BIT(i) || (!supp && !i)) {
			b67_rc_legacy(&r, wl, i);
			b67_rc_add(rc, &r);
		}
	rc->n_first = rc->n;
	b67_rc_chain(rc, -1, 0);
}

/* A station's bandwidth: of its records, or its OM Control's if less */
static u8 b67_rc_bw(const struct b67_wl *wl, const struct ieee80211_sta *sta)
{
	const struct b67_sta *s = b67_sta_priv(sta);

	return b67_sta_om_bw(s, b67_sta_bw(wl, s));
}

/*
 * What there is for a station; with the mutex held: the rates of its best
 * format that has any of those that the user leaves
 */
void b67_rc_init(struct b67_rc *rc, const struct b67_wl *wl,
		 const struct ieee80211_sta *sta)
{
	unsigned int i;
	u8 format, bw;

	/*
	 * Before its capabilities are read: test_and_clear_bit() is ordered
	 * with them, as clear_bit() is not
	 */
	test_and_clear_bit(B67_RC_STALE_RESET, &rc->stale);
	test_and_clear_bit(B67_RC_STALE_CHECK, &rc->stale);
	bw = b67_rc_bw(wl, sta);
	rc->nss = b67_sta_rx_nss(b67_sta_priv(sta));
	rc->smps = sta->deflink.smps_mode;
	spin_lock_bh(&rc->lock);
	/* With the rates, for b67_rc_settled() */
	rc->bw = bw;
	rc->n = 0;
	rc->images = 0;
	rc->mpdus = 0;
	rc->status = 0;
	rc->next = jiffies + msecs_to_jiffies(B67_RC_MS);
	rc->su_tries = 0;
	rc->mu_tries = 0;
	rc->mu_lost = 0;
	rc->mu_part = 0;
	rc->fall = false;
	rc->down = -1;
	/* Each set-up has a start of its own, as at the first ADDBA request */
	rc->setups++;
	rc->setup_falls = 0;
	for (format = b67_rc_format(sta); format >= B67_FORMAT_HT && !rc->n;
	     format--)
		b67_rc_init_mcs(rc, wl, sta, format, bw);
	if (rc->n)
		b67_rc_chain_mcs(rc, wl, sta);
	else
		b67_rc_chain_legacy(rc, wl, sta);
	rc->best = rc->chain[0];
	rc->last = rc->chain[0];
	rc->all_vht = true;
	for (i = 0; i < rc->n; i++)
		rc->all_vht &= rc->r[i].rate.format >= B67_FORMAT_VHT;
	/* Also read without the mutex: b67_sta_ampdu_log() */
	WRITE_ONCE(rc->format, rc->r[0].rate.format);
	spin_unlock_bh(&rc->lock);
}

/*
 * Whether a station's bandwidth, streams or SMPS are other than those that its
 * rates were set up for; with the mutex held. An update from mac80211 has
 * them begin anew only then: after a color change a client had two updates,
 * and its throughput was 0 for 0.2 s after the restart that came of them
 * (FULL.md 7.63). The stock driver begins anew at a change of the TX chains,
 * not at one of the TX power (rates-vht-he.md 10.7).
 */
bool b67_rc_other(const struct b67_rc *rc, const struct b67_wl *wl,
		  const struct ieee80211_sta *sta)
{
	return b67_rc_bw(wl, sta) != rc->bw ||
	       b67_sta_rx_nss(b67_sta_priv(sta)) != rc->nss ||
	       sta->deflink.smps_mode != rc->smps;
}

/*
 * Its BSS has a new color, which its HE and EHT rates take: the rest stays, as
 * at a change of the power (rates-vht-he.md 10.7)
 */
void b67_rc_color(struct b67_rc *rc, u8 color)
{
	unsigned int i;

	spin_lock_bh(&rc->lock);
	for (i = 0; i < rc->n; i++)
		if (rc->r[i].rate.format >= B67_FORMAT_HE)
			rc->r[i].rate.color = color;
	spin_unlock_bh(&rc->lock);
}

/* The four of the record, which the copy with that count is going to have */
void b67_rc_image(struct b67_rc *rc, u8 count, struct b67_rate *rates)
{
	unsigned int i;

	spin_lock_bh(&rc->lock);
	for (i = 0; i < B67_STA_RATES; i++)
		rates[i] = rc->r[rc->chain[i]].rate;
	memcpy(rc->image[count], rc->chain, sizeof(rc->chain));
	rc->images |= BIT(count);
	spin_unlock_bh(&rc->lock);
}

/*
 * A rate as mac80211 and nl80211 have it: of legacy ones the bitrate, of HT
 * the MCS index of all streams, of the others the MCS and the streams, of HE
 * and EHT the GI, whose codes are the same. The width is that of the PPDU.
 */
static void b67_rc_rate_info(const struct b67_rc_rate *r,
			     struct rate_info *info)
{
	static const u8 he_gi[B67_RC_GIS] = {
		NL80211_RATE_INFO_HE_GI_1_6, NL80211_RATE_INFO_HE_GI_0_8,
		NL80211_RATE_INFO_HE_GI_3_2,
	};
	const struct b67_rate *rate = &r->rate;
	bool sgi = b67_rc_sgi(rate);

	*info = (struct rate_info) { .bw = b67_bws[rate->bw] };
	switch (rate->format) {
	case B67_FORMAT_EHT:
		info->flags = RATE_INFO_FLAGS_EHT_MCS;
		info->mcs = rate->mcs;
		info->nss = rate->streams;
		info->eht_gi = he_gi[b67_rc_g(rate)];
		return;
	case B67_FORMAT_HE:
		info->flags = RATE_INFO_FLAGS_HE_MCS;
		info->mcs = rate->mcs;
		info->nss = rate->streams;
		info->he_gi = he_gi[b67_rc_g(rate)];
		return;
	case B67_FORMAT_VHT:
		info->flags = RATE_INFO_FLAGS_VHT_MCS;
		info->mcs = rate->mcs;
		info->nss = rate->streams;
		break;
	case B67_FORMAT_HT:
		info->flags = RATE_INFO_FLAGS_MCS;
		info->mcs = b67_rate_ht_idx(rate);
		break;
	default:
		info->legacy = r->bitrate;
		return;
	}
	if (sgi)
		info->flags |= RATE_INFO_FLAGS_SHORT_GI;
}

/*
 * Whether the image of a status's count is known; with the lock held. The
 * 802.11be cores' count has more bits, which no record of b67's sets.
 */
static bool b67_rc_known(const struct b67_rc *rc, u8 count)
{
	return count < B67_RC_IMAGES && rc->images & BIT(count);
}

/*
 * Of a status: the rate @i of its image, the last one tried. @info stays as it
 * is if the image is not known. BHs are off.
 */
void b67_rc_report(struct b67_rc *rc, u8 count, u8 i, struct rate_info *info)
{
	spin_lock(&rc->lock);
	if (b67_rc_known(rc, count))
		b67_rc_rate_info(&rc->r[rc->image[count][i]], info);
	spin_unlock(&rc->lock);
}

/* The rate of the last try that was acked */
void b67_rc_last(struct b67_rc *rc, struct rate_info *info)
{
	spin_lock_bh(&rc->lock);
	b67_rc_rate_info(&rc->r[rc->last], info);
	spin_unlock_bh(&rc->lock);
}

static bool b67_rc_due(const struct b67_rc *rc)
{
	const struct b67_rc_rate *first = &rc->r[rc->chain[0]];

	return rc->n_first > 1 &&
	       (time_after_eq(jiffies, rc->next) ||
		rc->mu_lost >= B67_RC_MU_LOST) &&
	       first->tries + first->mu.tries >= B67_RC_TRIES;
}

/* Whether a rate has had an ack, alone or in an HE MU PPDU */
static bool b67_rc_acked(const struct b67_rc_rate *r)
{
	return r->acked_all || r->mu.acked_all;
}

/*
 * The start: the record has no trial, and neither its first rate nor a faster
 * one has had an ack since the rates were set up
 */
static bool b67_rc_start(const struct b67_rc *rc)
{
	unsigned int i;

	if (rc->n_first < 2 || rc->chain[0] != rc->best)
		return false;
	for (i = 0; i <= rc->best; i++)
		if (b67_rc_acked(&rc->r[i]))
			return false;
	return true;
}

/*
 * Whether the rates are past their start (b67_rc_start()) and of the bandwidth
 * BW, IEEE80211_STA_RX_BW_*. BHs are off.
 */
bool b67_rc_settled(struct b67_rc *rc, u8 bw)
{
	bool settled;

	spin_lock(&rc->lock);
	settled = rc->bw == bw && !b67_rc_start(rc);
	spin_unlock(&rc->lock);
	return settled;
}

/* Whether a status says anything of the rates of the image with its count */
static bool b67_rc_tells(struct b67_rc *rc, u8 count, bool no_cts)
{
	if (no_cts) {
		rc->no_cts++;
		return false;
	}
	if (!b67_rc_known(rc, count)) {
		rc->unknown++;
		return false;
	}
	return true;
}

/*
 * The end of a status, with its MPDUs and whether the first rate of its image
 * had none acked; returns whether an update is due. At the start a first rate
 * that had no ack is left at once: the stock driver's records go down an MCS a
 * record, a few ms apart (rates-vht-he.md 10.2, 10.3). Not for a status of an
 * older record, whose first rate was left already.
 */
static bool b67_rc_counted(struct b67_rc *rc, u8 count, unsigned int mpdus,
			   bool failed)
{
	if (failed && rc->image[count][0] == rc->chain[0] &&
	    b67_rc_start(rc))
		rc->fall = true;
	rc->mpdus += mpdus;
	rc->status++;
	return rc->fall || b67_rc_due(rc);
}

/*
 * The tries of a status and the acked ones of them, at each of the four rates
 * of the image. Those that got no CTS say nothing of the rate. Returns whether
 * an update is due. BHs are off.
 */
bool b67_rc_status(struct b67_rc *rc, u8 count, const u16 *tries,
		   const u16 *acks, unsigned int mpdus, bool no_cts)
{
	struct b67_rc_rate *r;
	unsigned int i, n, acked;
	bool due = false;

	spin_lock(&rc->lock);
	if (!b67_rc_tells(rc, count, no_cts))
		goto out;
	for (i = 0; i < B67_STA_RATES; i++) {
		n = tries[i];
		acked = min_t(unsigned int, acks[i], n);
		r = &rc->r[rc->image[count][i]];
		if (acked)
			rc->last = rc->image[count][i];
		r->tries += n;
		r->acked += acked;
		r->tries_all += n;
		r->acked_all += acked;
	}
	rc->su_tries += tries[0];
	due = b67_rc_counted(rc, count, mpdus, tries[0] && !acks[0]);
out:
	spin_unlock(&rc->lock);
	return due;
}

/*
 * The MPDUs sent and acked of a status of an HE MU PPDU to the station: at the
 * MCS and the streams of the first rate of the image (ofdma-dl.md 16.6), and at
 * the GI of the first user's (16.14 Q16), another user's choice on the upper
 * RU. They count for that first rate at any GI, as it is all that the station's
 * record has to say in an HE MU PPDU. Returns whether an update is due. BHs are
 * off.
 */
bool b67_rc_mu_status(struct b67_rc *rc, u8 count, u16 sent, u16 acked,
		      bool no_cts)
{
	struct b67_rc_mu *mu;
	bool due = false;
	u8 first;

	spin_lock(&rc->lock);
	if (!b67_rc_tells(rc, count, no_cts))
		goto out;
	first = rc->image[count][0];
	mu = &rc->r[first].mu;
	acked = min(acked, sent);
	if (acked)
		rc->last = first;
	mu->tries += sent;
	mu->acked += acked;
	mu->tries_all += sent;
	mu->acked_all += acked;
	rc->mu_tries += sent;
	if (first == rc->chain[0])
		rc->mu_lost = acked ? 0 : rc->mu_lost + 1;
	due = b67_rc_counted(rc, count, sent, sent && !acked);
out:
	spin_unlock(&rc->lock);
	return due;
}

/*
 * A rate's share of one kind of PPDU, HE MU ones or those to the station alone:
 * its own if it was tried in them, or else a guess by the nearest faster and
 * slower rates of as many streams that were: between those of both, as good as
 * the slower one, or with a faster one alone in full, that the next one below a
 * rate that fails is tried. -1 without any.
 */
static int b67_rc_share(const struct b67_rc *rc, unsigned int i, bool mu)
{
	int j, step, share[2] = { -1, -1 };
	const struct b67_rc_rate *r;
	unsigned int slower;

	for (slower = 0; slower < 2; slower++) {
		step = slower ? 1 : -1;
		for (j = i; j >= 0 && j < rc->n_first; j += step) {
			r = &rc->r[j];
			if (r->rate.streams != rc->r[i].rate.streams ||
			    !(mu ? r->mu.seen : r->seen))
				continue;
			share[slower] = mu ? r->mu.share : r->share;
			if (j == i)
				return share[slower];
			break;
		}
	}
	if (share[0] < 0)
		return share[1];
	return share[1] < 0 ? B67_RC_SHARE : (share[0] + share[1]) / 2;
}

/*
 * A rate's share of what the station gets lately: of a user of DL OFDMA the
 * mean of its two, by the part that each kind of PPDU has of the first rate's
 * tries. MPDUs of one rate take the same time in both, as a user of half the
 * channel has half of the time too: so this is what is delivered in a time.
 */
static unsigned int b67_rc_mixed(const struct b67_rc *rc, unsigned int i)
{
	int alone, mu;

	if (!rc->mu_part)
		return rc->r[i].share;
	alone = b67_rc_share(rc, i, false);
	mu = b67_rc_share(rc, i, true);
	if (alone < 0)
		alone = max(mu, 0);
	if (mu < 0)
		mu = alone;
	return (rc->mu_part * mu + (B67_RC_SHARE - rc->mu_part) * alone) /
	       B67_RC_SHARE;
}

/*
 * What a rate is worth: MPDUs for a time, that of one in ns. In us the fastest
 * rates are not told apart: an MPDU takes 11 us at 1081 MBit/s and at 1021.
 */
static u32 b67_rc_worth(const struct b67_rc *rc, unsigned int i)
{
	const struct b67_rc_rate *r = &rc->r[i];
	unsigned int mpdus = rc->status ? max(rc->mpdus / rc->status, 1) : 1;

	return div_u64((u64)b67_rc_mixed(rc, i) << 28,
		       b67_rc_ns(B67_RC_BITS, r->bitrate) +
		       B67_RC_US * 1000 / mpdus);
}

/*
 * The station is no user of DL OFDMA, or has had no HE MU PPDU for a while: its
 * rates are by what they do alone again. A rate that was tried in such PPDUs
 * alone waited for their sake, and is tried at once. The shares of those stay
 * until they are too old, for a user that is one again soon.
 */
static void b67_rc_alone(struct b67_rc *rc)
{
	unsigned int i;

	rc->mu_part = 0;
	rc->mu_tries = 0;
	rc->mu_lost = 0;
	for (i = 0; i < rc->n; i++)
		if (!rc->r[i].seen)
			rc->r[i].wait = 0;
}

/* The same, of a user that is to be none. BHs are off. */
void b67_rc_mu_end(struct b67_rc *rc)
{
	spin_lock(&rc->lock);
	b67_rc_alone(rc);
	spin_unlock(&rc->lock);
}

/*
 * The part of HE MU PPDUs in the first rate's tries, averaged as the shares; of
 * those that are over it ends at a small one
 */
static void b67_rc_part(struct b67_rc *rc)
{
	unsigned int tries = rc->su_tries + rc->mu_tries;

	if (!tries)
		return;
	rc->mu_part = (3 * rc->mu_part +
		       rc->mu_tries * B67_RC_SHARE / tries) / 4;
	if (rc->mu_part && rc->mu_part < B67_RC_MU_LEAST && !rc->mu_tries)
		b67_rc_alone(rc);
	rc->su_tries = 0;
	rc->mu_tries = 0;
}

/*
 * As b67_rc_shares() of a rate's share of HE MU PPDUs. The RU of a user changes
 * within seconds, and a trial has but one of them: so the share of before is
 * kept at a trial, and counts the less the older it is, as nothing after
 * B67_RC_MU_S s. None acked of a few tries is no more than chance, as on the
 * upper RU whole PPDUs are lost at a rate that delivers: it is worth nothing at
 * once only if @lost, after B67_RC_MU_LOST of them in a row.
 */
static void b67_rc_mu_share(struct b67_rc_mu *mu, bool lost)
{
	unsigned long age = (jiffies - mu->at) / HZ;
	unsigned int share;

	if (!mu->seen && !mu->tries)
		return;
	if (age >= B67_RC_MU_S)
		mu->seen = false;
	if (!mu->tries)
		return;
	share = mu->acked * B67_RC_SHARE / mu->tries;
	if (mu->seen && (mu->acked || !lost))
		share = ((B67_RC_MU_S - age) * mu->share + (age + 1) * share) /
			(B67_RC_MU_S + 1);
	mu->share = share;
	mu->seen = true;
	mu->at = jiffies;
	mu->tries = 0;
	mu->acked = 0;
}

/*
 * The share of each rate tried since the last update, averaged with the one
 * before. A rate none of whose tries was acked is worth nothing at once, or a
 * best that fails altogether would stay for seconds on what it was worth
 * before; the stock driver goes down by a step a record (rates-vht-he.md 10.3).
 */
static void b67_rc_shares(struct b67_rc *rc)
{
	bool lost = rc->mu_lost >= B67_RC_MU_LOST;
	struct b67_rc_rate *r;
	unsigned int i, share;

	for (i = 0; i < rc->n; i++) {
		r = &rc->r[i];
		b67_rc_mu_share(&r->mu, lost && i == rc->chain[0]);
		if (!r->tries)
			continue;
		share = r->acked * B67_RC_SHARE / r->tries;
		r->share = r->seen && r->acked ? (3 * r->share + share) / 4 :
						 share;
		r->seen = true;
		r->tries = 0;
		r->acked = 0;
	}
	b67_rc_part(rc);
}

/*
 * Whether a rate may be the best: one that was tried, of a user of DL OFDMA in
 * HE MU PPDUs, or there the first of the record, the last best, or @next
 */
static bool b67_rc_may(const struct b67_rc *rc, int i, int next)
{
	if (!rc->mu_part)
		return rc->r[i].seen;
	return rc->r[i].mu.seen || i == rc->chain[0] || i == rc->best ||
	       i == next;
}

/*
 * The first rate has been tried since the last update: it is seen. @next: of a
 * user of DL OFDMA, the rate to go down to untried, or -1 (b67_rc_untried())
 */
static unsigned int b67_rc_best(const struct b67_rc *rc, int next)
{
	unsigned int i, best = rc->chain[0];

	for (i = 0; i < rc->n_first; i++)
		if (b67_rc_may(rc, i, next) &&
		    (b67_rc_worth(rc, i) > b67_rc_worth(rc, best) ||
		     /* The slower one */
		     (i > best && b67_rc_worth(rc, i) ==
				  b67_rc_worth(rc, best))))
			best = i;
	return best;
}

/* Whether a rate of so many streams has had an ack */
static bool b67_rc_streams_acked(const struct b67_rc *rc, u8 streams)
{
	unsigned int i;

	for (i = 0; i < rc->n_first; i++)
		if (rc->r[i].rate.streams == streams &&
		    b67_rc_acked(&rc->r[i]))
			return true;
	return false;
}

/*
 * A step down from a best that had no ack at the start. If no rate of its
 * streams has had one either, to the fastest of fewer streams with the GI that
 * a step keeps, or with the nearest if the list has not that (rates-vht-he.md
 * 10.6): the stock driver gets to fewer streams only by a rate that it probes,
 * from two streams at MCS 2 to 6 (10.5). Those are no faster, and a trial here
 * is.
 */
static unsigned int b67_rc_fall(const struct b67_rc *rc)
{
	const struct b67_rate *a = &rc->r[rc->best].rate;
	int i;

	if (a->format < B67_FORMAT_HT || a->streams < 2 ||
	    b67_rc_streams_acked(rc, a->streams))
		return b67_rc_below(rc, rc->best);
	/* An MCS below 0 is none: those of fewer streams alone */
	i = b67_rc_lower(rc, rc->best, a->streams, 0, b67_rc_held(a));
	return i >= 0 ? i : b67_rc_below(rc, rc->best);
}

static bool b67_rc_waits(const struct b67_rc_rate *r)
{
	return r->wait && time_before(jiffies, r->trial);
}

/* Whether @a and @b are the same rate but for the GI */
static bool b67_rc_same_but_gi(const struct b67_rate *a,
			       const struct b67_rate *b)
{
	return a->format == b->format && a->streams == b->streams &&
	       a->mcs == b->mcs && a->bw == b->bw;
}

/*
 * Whether a rate is the one of its MCS at the GI @want: of that GI, or of the
 * nearest one that the list has the same but for it (b67_rc_near())
 */
static bool b67_rc_at_gi(const struct b67_rc *rc,
			 const struct b67_rate *rate, unsigned int want)
{
	int near = b67_rc_near(want, b67_rc_g(rate)), other;
	const struct b67_rate *b;
	unsigned int i;

	for (i = 0; near > 0 && i < rc->n_first; i++) {
		b = &rc->r[i].rate;
		other = b67_rc_near(want, b67_rc_g(b));
		if (b67_rc_same_but_gi(b, rate) && other >= 0 && other < near)
			return false;
	}
	return near >= 0;
}

/*
 * The MCS of the other stream count that the stock driver probes, by the
 * streams, the format from HT on and the MCS, or -1 where it was not seen
 * (rates-vht-he.md 10.5, 10.8, 10.9 Q1). It has none from two streams at HE
 * MCS 7 to 11 and VHT 6 to 8. Of HT only MCS 7 and 12 were seen, each probing
 * the other (rates-ax-qa.md), as VHT does; from one stream at MCS 4 to 6 it is
 * inferred to be as VHT too, whose rates these are. None was seen of EHT: up to
 * MCS 11 it has HE's, as the rates are the same.
 */
static const s8 b67_rc_probes[B67_RC_STREAMS][4][B67_RC_MCSES] = {
	{
		{ -1, -1, -1, -1, 2, 3, 4, 4, -1, -1, -1, -1, -1, -1 },
		{ -1, -1, -1, -1, 2, 3, 4, 4, 5, 5, -1, -1, -1, -1 },
		{ -1, -1, -1, 1, 2, 3, 4, 4, 5, 5, 5, 6, -1, -1 },
		{ -1, -1, -1, 1, 2, 3, 4, 4, 5, 5, 5, 6, -1, -1 },
	}, {
		{ -1, -1, -1, -1, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1 },
		{ -1, -1, 4, 5, 7, 9, -1, -1, -1, -1, -1, -1, -1, -1 },
		{ -1, -1, 4, 5, 7, 10, 11, -1, -1, -1, -1, -1, -1, -1 },
		{ -1, -1, 4, 5, 7, 10, 11, -1, -1, -1, -1, -1, -1, -1 },
	},
};

/*
 * The rate of the list like another but of so many streams and that MCS, with
 * the GI @want, or with the nearest one if the list has not that one
 * (b67_rc_near()); -1 none
 */
static int b67_rc_find(const struct b67_rc *rc, const struct b67_rate *like,
		       u8 streams, u8 mcs, unsigned int want)
{
	int i, found = -1, best = INT_MAX;
	const struct b67_rate *b;

	for (i = 0; i < rc->n_first; i++) {
		b = &rc->r[i].rate;
		if (b->format != like->format || b->streams != streams ||
		    b->mcs != mcs || b->bw != like->bw)
			continue;
		if (b67_rc_nearer(rc, want, i, &found, &best))
			break;
	}
	return found;
}

/*
 * The next lower MCS than the best's that has no share of HE MU PPDUs, at as
 * many streams and the GI that a step keeps; -1 none, or no user of DL OFDMA
 */
static int b67_rc_untried(const struct b67_rc *rc)
{
	const struct b67_rate *a = &rc->r[rc->best].rate;
	unsigned int held = b67_rc_held(a);
	int i, mcs;

	if (!rc->mu_part || a->format < B67_FORMAT_HT)
		return -1;
	for (mcs = a->mcs - 1; mcs >= 0; mcs--) {
		i = b67_rc_find(rc, a, a->streams, mcs, held);
		if (i >= 0 && !rc->r[i].mu.seen)
			return i;
	}
	return -1;
}

/*
 * The rate of the other stream count that may be tried from the best, or -1.
 * The stock driver's records change the stream count only by taking over a
 * probed rate, or at a new start (rates-vht-he.md 10.3, 10.5, 10.7). This is
 * the rate that it probes, with the long GI (10.5, 10.9 Q1), or with the
 * longest from a best of it (b67_rc_held()): from one stream at MCS 3 of HE and
 * 4 of the others to 5 one as fast but for the GI, from 6 on a faster one; from
 * two a slower one or one as fast. Of one stream, where none was seen (HE MCS 0
 * to 2, the others 0 to 3) or the list has not that MCS, the slowest of two
 * streams that is faster, at that GI if the list has its MCS with it
 * (b67_rc_at_gi()): or a station whose start ended at one stream on a weak link
 * would not try two again. Of two none else: there is no faster rate of more
 * streams.
 */
static int b67_rc_probe(const struct b67_rc *rc, unsigned int best)
{
	const struct b67_rate *a = &rc->r[best].rate, *b;
	unsigned int held;
	int i, mcs;

	if (a->format < B67_FORMAT_HT)
		return -1;
	held = b67_rc_held(a);
	mcs = b67_rc_probes[a->streams - 1][a->format - B67_FORMAT_HT][a->mcs];
	if (mcs >= 0) {
		i = b67_rc_find(rc, a, 3 - a->streams, mcs, held);
		if (i >= 0)
			return i;
	}
	for (i = best - 1; i >= 0; i--) {
		b = &rc->r[i].rate;
		if (rc->r[i].bitrate > rc->r[best].bitrate &&
		    b->streams > a->streams && b67_rc_at_gi(rc, b, held))
			return i;
	}
	return -1;
}

/* Whether the best is of two streams, from which the stock driver probes one */
static bool b67_rc_probed(const struct b67_rc *rc)
{
	return rc->r[rc->best].rate.streams > 1 &&
	       b67_rc_probe(rc, rc->best) >= 0;
}

/*
 * The step down from the best. Of two streams where the stock driver probes
 * one, the probe's MCS with the best's GI if all of the probe was acked, as its
 * takes keep the GI of the rate that they replace, else the next lower MCS of
 * two: it leaves two streams only through a probe, at once or at the next step
 * down after one that was all acked (rates-vht-he.md 10.5, 10.9 Q2, Q3).
 * Elsewhere the next slower rate: there its records keep two streams below (HE
 * MCS 7 to 11, VHT 6 to 8, 10.8), or that is not known. The rates of a record
 * below its first stay those of b67_rc_below(), which reach one stream: the
 * stock driver's stay at the stream count (10.4), and where two streams fail
 * its MPDUs go at the last, slowest rate.
 */
static u8 b67_rc_step(const struct b67_rc *rc)
{
	const struct b67_rate *a = &rc->r[rc->best].rate, *d;
	int i, mcs;

	if (!b67_rc_probed(rc))
		return b67_rc_below(rc, rc->best);
	if (rc->down >= 0) {
		d = &rc->r[rc->down].rate;
		return b67_rc_find(rc, d, d->streams, d->mcs, b67_rc_g(a));
	}
	for (mcs = a->mcs - 1; mcs >= 0; mcs--) {
		i = b67_rc_find(rc, a, a->streams, mcs, b67_rc_held(a));
		if (i >= 0)
			return i;
	}
	return b67_rc_below(rc, rc->best);
}

/*
 * The next faster rate that does not wait, or -1: of more streams than the best
 * only its probe, and that first if it is no faster, as no faster rate leads to
 * them. The probe of fewer streams first if down (the best was just stepped
 * down to, or failed tries with no next step down known: the stock driver
 * probes a few statuses after each step, rates-vht-he.md 10.9 Q3), else when no
 * faster rate is to be tried. One no faster is no trial, nor one of a lower MCS
 * of as many streams, which only a longer GI of the best's makes slower. One of
 * the longest GI only from a best of it. One with the short GI waits while one
 * of its MCS with a longer GI does: it is no better where that one fails.
 */
static int b67_rc_trial(const struct b67_rc *rc, unsigned int best,
			bool down)
{
	const struct b67_rate *a, *b, *c = &rc->r[best].rate;
	int i, probe = b67_rc_probe(rc, best);
	unsigned int j;
	bool more;

	more = probe >= 0 && rc->r[probe].rate.streams > c->streams;
	if (probe >= 0 && !b67_rc_waits(&rc->r[probe]) &&
	    (more ? rc->r[probe].bitrate <= rc->r[best].bitrate : down))
		return probe;
	for (i = best - 1; i >= 0; i--) {
		if (b67_rc_waits(&rc->r[i]) ||
		    rc->r[i].bitrate <= rc->r[best].bitrate)
			continue;
		a = &rc->r[i].rate;
		if (a->format >= B67_FORMAT_HT &&
		    a->streams > c->streams && i != probe)
			continue;
		if (a->format >= B67_FORMAT_HT && a->streams == c->streams &&
		    a->mcs < c->mcs)
			continue;
		if (b67_rc_g(a) == B67_RC_GI_LONGEST &&
		    b67_rc_g(c) != B67_RC_GI_LONGEST)
			continue;
		for (j = i + 1; b67_rc_sgi(a) && j < rc->n_first; j++) {
			b = &rc->r[j].rate;
			if (b67_rc_same_but_gi(b, a) &&
			    b67_rc_waits(&rc->r[j]))
				break;
		}
		if (!b67_rc_sgi(a) || j == rc->n_first)
			break;
	}
	if (i < 0 && probe >= 0 && !more && !b67_rc_waits(&rc->r[probe]))
		return probe;
	return i;
}

/* Whether all tries of the record's first rate were acked */
static bool b67_rc_first_full(const struct b67_rc *rc)
{
	return (rc->mu_part || rc->r[rc->chain[0]].seen) &&
	       b67_rc_mixed(rc, rc->chain[0]) == B67_RC_SHARE;
}

/*
 * Whether the record's first rate is the probe of more streams from the best,
 * no slower than it but for the GI, and all of its tries were acked: it is
 * taken, with the GI of the best, as the stock driver's takes keep it
 * (rates-vht-he.md 10.9 Q3), that the faster rates of two streams are tried
 * from there. The stock driver takes only the faster ones (10.9 Q2): from HE
 * MCS 3 to 5 and VHT 4 and 5 of one stream it does not go to two, where two
 * may be faster at a higher MCS.
 */
static bool b67_rc_take(const struct b67_rc *rc)
{
	const struct b67_rc_rate *p = &rc->r[rc->chain[0]];
	struct b67_rate lgi = rc->r[rc->best].rate;

	if (rc->chain[0] != b67_rc_probe(rc, rc->best) ||
	    p->rate.streams <= lgi.streams || !b67_rc_first_full(rc))
		return false;
	lgi.gi = b67_rc_gi(lgi.format, b67_rc_held(&lgi));
	return p->bitrate >= b67_rc_bitrate(&lgi);
}

/*
 * The TX power level in force went up: the rates faster than the best, and
 * those of more streams, are tried again at once, with no share or tries from
 * before, as at a trial's start; those were of the lower level. Their waits
 * for a trial double while a cut holds the best down, up to
 * B67_RC_WAIT_MAX s. The stock driver keeps the state of its rates at a
 * change of the level (rates-vht-he.md 10.7).
 */
void b67_rc_power_up(struct b67_rc *rc)
{
	const struct b67_rc_rate *best;
	struct b67_rc_rate *r;
	unsigned int i;

	spin_lock_bh(&rc->lock);
	best = &rc->r[rc->best];
	for (i = 0; i < rc->n; i++) {
		r = &rc->r[i];
		if (r->bitrate <= best->bitrate &&
		    r->rate.streams <= best->rate.streams)
			continue;
		r->wait = 0;
		r->seen = false;
		r->tries = 0;
		r->acked = 0;
		r->mu.seen = false;
		r->mu.tries = 0;
		r->mu.acked = 0;
	}
	spin_unlock_bh(&rc->lock);
}

/* Returns whether there is a new record to load */
bool b67_rc_update(struct b67_rc *rc)
{
	struct b67_rc_rate *first, *r;
	u8 chain[B67_STA_RATES];
	bool new = false, fall, weak, down;
	unsigned int best, step, g;
	int trial, via = -1;

	spin_lock_bh(&rc->lock);
	/* Not if a status since has had an ack */
	fall = rc->fall && b67_rc_start(rc);
	rc->fall = false;
	if (!fall && !b67_rc_due(rc))
		goto out;
	r = &rc->r[rc->best];
	weak = r->acked < r->tries || r->mu.acked < r->mu.tries;
	b67_rc_shares(rc);
	first = &rc->r[rc->chain[0]];
	/* A probe of fewer streams: all acked, it is the next step down */
	if (!fall && rc->chain[0] != rc->best &&
	    first->rate.streams < rc->r[rc->best].rate.streams &&
	    rc->chain[0] == b67_rc_probe(rc, rc->best))
		rc->down = b67_rc_first_full(rc) ? rc->chain[0] : -1;
	/*
	 * Down by one step from the best at most, as the stock driver's
	 * records go, but of a user of DL OFDMA, whose rates have no share of
	 * HE MU PPDUs below the first until they are it: past those that were
	 * and failed. Up by a trial or a take, with the GI of the best.
	 */
	g = b67_rc_g(&rc->r[rc->best].rate);
	if (fall) {
		best = b67_rc_fall(rc);
	} else if (b67_rc_take(rc)) {
		best = b67_rc_find(rc, &first->rate, first->rate.streams,
				   first->rate.mcs, g);
		via = rc->chain[0];
	} else {
		/*
		 * From two streams that the stock driver probes to one down
		 * only by the step, not by the share of a slower rate of one
		 * stream (rates-vht-he.md 10.9 Q2); up to a faster one by its
		 * share, which the stock driver's records do not try (10.4)
		 */
		best = b67_rc_best(rc, b67_rc_untried(rc));
		if (best > rc->best) {
			step = b67_rc_step(rc);
			if ((best > step && !rc->mu_part) ||
			    (b67_rc_probed(rc) &&
			     rc->r[best].rate.streams <
			     rc->r[rc->best].rate.streams))
				best = step;
			if (best == step && b67_rc_probed(rc) && rc->down >= 0)
				via = rc->down;
		}
	}
	/*
	 * Reached by a probe with the other GI, taken or as the next step down:
	 * its share is the probe's, as its own is from before
	 */
	if (via >= 0 && via != best) {
		r = &rc->r[best];
		r->share = rc->r[via].share;
		r->seen = true;
		r->mu.share = rc->r[via].mu.share;
		r->mu.seen = rc->r[via].mu.seen;
		r->mu.at = rc->r[via].mu.at;
	}
	/* Taken, with its own GI or that of the best that it replaces */
	if (best == rc->chain[0] ||
	    (best != rc->best &&
	     rc->r[best].rate.streams == first->rate.streams &&
	     rc->r[best].rate.mcs == first->rate.mcs)) {
		first->wait = 0;
	} else {
		first->wait = clamp(2 * first->wait, 1,
				    rc->mu_part ? B67_RC_MU_WAIT_MAX :
						  B67_RC_WAIT_MAX);
		first->trial = jiffies + first->wait * HZ;
	}
	/*
	 * Each new first rate of the stock driver has the long GI before the
	 * short one is tried (rates-vht-he.md 10.6); at the start nothing
	 * faster has worked. A user of DL OFDMA tries one in HE MU PPDUs first
	 * that was hoped to do well.
	 */
	down = (best > rc->best && via < 0) || (weak && rc->down < 0);
	trial = fall || (rc->mu_part && !rc->r[best].mu.seen) ? -1 :
		b67_rc_trial(rc, best, down);
	if (trial >= 0)
		rc->r[trial].seen = false;

	memcpy(chain, rc->chain, sizeof(chain));
	if (fall && best != rc->best) {
		rc->falls++;
		rc->setup_falls++;
	}
	if (rc->r[best].rate.streams != rc->r[rc->best].rate.streams ||
	    rc->r[best].rate.mcs != rc->r[rc->best].rate.mcs)
		rc->down = -1;
	rc->best = best;
	b67_rc_chain(rc, trial, best);
	new = memcmp(chain, rc->chain, sizeof(chain));
	rc->next = jiffies + msecs_to_jiffies(trial >= 0 ? B67_RC_TRIAL_MS :
							   B67_RC_MS);
	rc->mpdus = 0;
	rc->status = 0;
	rc->mu_lost = 0;
	rc->updates++;
out:
	spin_unlock_bh(&rc->lock);
	return new;
}

/* Whether the best rate is one of those with the higher limits of A-MPDUs */
bool b67_rc_fast(struct b67_rc *rc)
{
	bool fast;

	spin_lock_bh(&rc->lock);
	fast = rc->r[rc->best].bitrate >= B67_RC_FAST;
	spin_unlock_bh(&rc->lock);
	return fast;
}

/* The bitrate of the record's first rate, in 100 kBit/s, or 0: a legacy one */
u16 b67_rc_first(struct b67_rc *rc)
{
	const struct b67_rc_rate *r;
	u16 bitrate;

	spin_lock_bh(&rc->lock);
	r = &rc->r[rc->chain[0]];
	bitrate = r->rate.format >= B67_FORMAT_HT ? r->bitrate : 0;
	spin_unlock_bh(&rc->lock);
	return bitrate;
}

void b67_rc_dump(struct b67_rc *rc, struct seq_file *s)
{
	const struct b67_rc_rate *r;
	unsigned int i, j;

	spin_lock_bh(&rc->lock);
	seq_printf(s, "rates: %u updates, %u of them steps at the start, %u since the last of %u set-ups; status: %u of unknown records, %u without a CTS\n",
		   rc->updates, rc->falls, rc->setup_falls, rc->setups,
		   rc->unknown, rc->no_cts);
	if (rc->mu_part)
		seq_printf(s, "in HE MU PPDUs: %u/%u of the first rate's tries of late\n",
			   rc->mu_part, B67_RC_SHARE);
	/* As its records have it (b67_rc_color()) */
	for (i = 0; i < rc->n; i++)
		if (rc->r[i].rate.format >= B67_FORMAT_HE) {
			seq_printf(s, "colour of the HE rates: %u\n",
				   rc->r[i].rate.color);
			break;
		}
	for (i = 0; i < rc->n; i++) {
		r = &rc->r[i];
		if (r->rate.format > B67_FORMAT_HT)
			seq_printf(s, "%s MCS %u of %u streams",
				   r->rate.format == B67_FORMAT_EHT ? "EHT" :
				   r->rate.format == B67_FORMAT_HE ?
				   "HE" : "VHT", r->rate.mcs, r->rate.streams);
		else if (r->rate.format == B67_FORMAT_HT)
			seq_printf(s, "MCS %u", b67_rate_ht_idx(&r->rate));
		else
			seq_puts(s, "legacy");
		if (r->rate.bw)
			seq_printf(s, " at %u MHz", 20 << r->rate.bw);
		if (b67_rc_sgi(&r->rate))
			seq_puts(s, r->rate.format >= B67_FORMAT_HE ?
				 ", GI 0.8 us" : ", short GI");
		else if (b67_rc_g(&r->rate) == B67_RC_GI_LONGEST)
			seq_puts(s, ", GI 3.2 us");
		if (r->rate.stbc)
			seq_puts(s, ", STBC");
		if (r->rate.format == B67_FORMAT_HE && !r->rate.ldpc)
			seq_puts(s, ", BCC");
		if (r->rate.bf)
			seq_puts(s, ", beamformed");
		seq_printf(s, ", %u.%u MBit/s: %u tries, %u acked",
			   r->bitrate / 10, r->bitrate % 10, r->tries_all,
			   r->acked_all);
		if (r->seen)
			seq_printf(s, ", share %u/%u", r->share,
				   B67_RC_SHARE);
		if (r->mu.tries_all || r->mu.seen)
			seq_printf(s, ", in HE MU PPDUs %u tries, %u acked",
				   r->mu.tries_all, r->mu.acked_all);
		if (r->mu.seen)
			seq_printf(s, ", share %u/%u", r->mu.share,
				   B67_RC_SHARE);
		if (r->wait)
			seq_printf(s, ", waited %u s for a trial", r->wait);
		for (j = 0; j < B67_STA_RATES; j++)
			if (rc->chain[j] == i)
				seq_printf(s, ", rate %u of the record", j);
		if (rc->down == (int)i)
			seq_puts(s, ", the next step down");
		seq_putc(s, '\n');
	}
	spin_unlock_bh(&rc->lock);
}
