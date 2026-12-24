/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_TXREC_H_
#define B67_TXREC_H_

#include <linux/bits.h>
#include <linux/ieee80211.h>
#include <linux/types.h>

struct b67_txrec;
struct b67_wl;
struct seq_file;

/* The second slave port of the 802.11 core, in the window of the bus */
#define B67_SP1_WINDOW			0x800000

/* The records' slots, by the address match table's index */
#define B67_SLOTS			64

/*
 * The link records of the BSSes other than the first, in the slots from this
 * one on: the stock driver has the second and the third BSS of the 5 GHz slice
 * in 0xED and 0xEE. They have no rate records.
 */
#define B67_SLOT_MBSS			0xED
#define B67_MBSS_AX			2
/* BSS indices, which are the low nibble of the BSSID */
#define B67_BSSES			16
/* At most, on the 802.11be cores (b67_wl.mbss) */
#define B67_MBSS			(B67_BSSES - 1)
/*
 * On the 802.11be cores, by the BSS index: the BSS n of stock's code has
 * 0xEC + n, of 16
 */
#define B67_SLOT_BE_BSS(idx)		(0xEC + (idx))
/* Of the frames: the stations', the fixed-rate one and those of the BSSes */
#define B67_TX_SLOTS			(B67_SLOT_BE_BSS(0) + B67_BSSES)

/* The rates of a station's rate record */
#define B67_STA_RATES			4

/* Of a rate record's entry */
struct b67_rate {
	u8 format;
	u8 streams;
	u8 mcs;			/* Of one stream */
	u8 bw;			/* 0, 1 and 2 for 20, 40 and 80 MHz */
	u8 subband;		/* Of the channel at that bandwidth; the fill sets it */
	u8 gi;			/* HT and VHT: short GI; HE, EHT: with the LTF */
#define B67_RATE_HE_GI_0_8	1	/* us, with the 2x LTF */
#define B67_RATE_HE_GI_1_6	2	/* us, with the 2x LTF */
#define B67_RATE_HE_GI_3_2	3	/* us, with the 4x LTF */
	u8 color;		/* HE and EHT: of the BSS */
	u8 cores;		/* Mask, as the PHY's TX cores */
#define B67_RATE_CORES		0x3	/* Both */
	bool ldpc;
	bool stbc;
	bool bf;		/* Beamformed: VHT and HE of one stream */
	bool ul;		/* VHT and HE: to an AP */
	u16 legacy;		/* Of CCK and OFDM: hw_value */
	u16 paid;		/* VHT to an AP: the partial AID */
	/* Of a station's BSS on 2.4 GHz, as mac80211 has it (b67_sta_erp()) */
	bool prot;		/* ERP protection, with ax_erp */
	bool short_pre;		/* The short preamble, with ax_cckshort */
};

/* The MCS index of an HT rate: 8 of each stream */
static inline u8 b67_rate_ht_idx(const struct b67_rate *rate)
{
	return rate->mcs + 8 * (rate->streams - 1);
}

/* The streams and the MCS of a VHT, HE or EHT rate, as mac80211's VHT index */
static inline u8 b67_rate_vht_idx(const struct b67_rate *rate)
{
	return (rate->streams - 1) << 4 | rate->mcs;
}

/*
 * The key word of a link record: the entry of the key table and its algorithm,
 * as in the other cores' key index block, and above them 7 for a group key and
 * the slot for a pairwise one: of the slots from 8 on its low bits, which do not
 * choose the key, and slot 7's are not taken for a group key's [M]. The
 * algorithms: CCMP-128 5 (records.md 4 [M]), GCMP-256 9 (ciphers.md 9.2 [M]),
 * and of group keys that the MAC encrypted with, CCMP-256 4 and GCMP-128 8
 * (FULL.md 7.108 [M]).
 */
#define B67_KEYW_ALGO			GENMASK(3, 0)
#define B67_KEYW_ALGOS			16	/* Of B67_KEYW_ALGO's bits */
#define  B67_KEYW_ALGO_CCMP_256		4
#define  B67_KEYW_ALGO_CCMP		5
#define  B67_KEYW_ALGO_GCMP		8
#define  B67_KEYW_ALGO_GCMP_256		9
#define B67_KEYW_ENTRY			GENMASK(12, 4)
#define B67_KEYW_SLOT			GENMASK(15, 13)
#define  B67_KEYW_SLOT_GROUP		7
#define B67_KEYW_NO_GROUP		0x7FE5	/* Of CCMP, before the key */

/*
 * Of the link records of a BSS other than the first and of its stations, with
 * the BSS index below it
 */
#define B67_LINK_BSS_MBSS		0x80

/* Of a station's link record */
struct b67_link {
	u8 bss;			/* BSS index, and B67_LINK_BSS_MBSS */
	u16 aid;
	u16 key;		/* Key word */
	bool ap;		/* The AP of the station interface */
	u8 format;		/* Of its rates */
	u32 agg;		/* Word 2 with A-MPDUs, less the limit, or 0 */
	/* With A-MPDUs */
	u8 sessions;		/* The TIDs with a block ack field */
	u8 window[IEEE80211_FIRST_TSPEC_TSID];	/* Of each of them */
	bool low;		/* The limit: that of the slow rates */
	u8 spacing;		/* Of MPDUs, in 4 us */
	/* With HT and up */
	u8 bw;			/* As of a rate */
	u8 color;		/* HE and EHT: of the BSS */
	u16 om;			/* HE: B67_OM_*, without B67_OM_SET */
	bool bfee;		/* An SU beamformee in the format */
	bool bfer;		/* HE: the interface's AP, an SU beamformer */
	u16 dl_link;		/* HE: bits of word 10 of a user of DL OFDMA */
	bool moved;		/* A part: of a relink at a new width */
	bool twt;		/* In a TWT agreement that is active */
	/* Of the 802.11be cores, with HE and EHT: b67_txrec_link_caps() */
	u8 nss;			/* To it and from it */
	u32 bfi;		/* Soundings, DL OFDMA: b67_txrec_link_bf() */
	u8 he_caps;		/* B67_LINK_HE_* */
#define B67_LINK_HE_RX_1024_SMALL_RU	BIT(0)
#define B67_LINK_HE_TX_1024_SMALL_RU	BIT(1)
#define B67_LINK_HE_LDPC		BIT(2)
#define B67_LINK_HE_BSR			BIT(3)
};

/* The records of the TWT schedule ring (b67_txrec_twt()) */
#define B67_TWT_RING			4
/* A service period's number, in 16 bits of them: its start's TSF from here on */
#define B67_TWT_SP_SHIFT		13

void b67_rate_legacy(struct b67_rate *rate, u16 hw_value, u8 cores);
bool b67_rate_bf_power(const struct b67_wl *wl, u8 format, u8 streams, u8 mcs);
bool b67_rate_known(const struct b67_rate *rate);
bool b67_rate_he32(void);
void b67_txrec_link_caps(struct b67_link *link,
			 const struct ieee80211_sta *sta);
void b67_txrec_link_bf(struct b67_link *link, const struct ieee80211_sta *sta,
		       bool sound);
u16 b67_txrec_ru(unsigned int bw, unsigned int users, unsigned int user);
int b67_txrec_ul_place(const struct b67_txrec *txrec, u8 slot);
void b67_txrec_be_dump(const struct b67_txrec *txrec, u8 slot,
		       struct seq_file *m);

struct b67_txrec *b67_txrec_alloc(struct b67_wl *wl);
void b67_txrec_free(struct b67_txrec *txrec);
int b67_txrec_load_early(struct b67_txrec *txrec);
int b67_txrec_load(struct b67_txrec *txrec);
int b67_txrec_load_rate_at(struct b67_txrec *txrec, u16 chanspec, int power);
int b67_txrec_load_rate(struct b67_txrec *txrec);
void b67_txrec_slot(struct b67_txrec *txrec, u8 slot);
int b67_txrec_bss(struct b67_txrec *txrec, u8 bss, u16 key, bool first);
int b67_txrec_bss_stop(struct b67_txrec *txrec, u16 key);
u8 b67_txrec_idle_bss(const struct b67_txrec *txrec);
int b67_txrec_mbss(struct b67_txrec *txrec, u8 slot, u8 bss, u16 key,
		   bool first);
int b67_txrec_sta_link(struct b67_txrec *txrec, u8 slot,
		       const struct b67_link *link, bool first,
		       bool part);
u8 b67_txrec_sta_count(const struct b67_txrec *txrec, u8 slot);
int b67_txrec_sta_rates(struct b67_txrec *txrec, u8 slot,
			const struct b67_rate *rates);
int b67_txrec_sta_free(struct b67_txrec *txrec, u8 slot);
int b67_txrec_twt(struct b67_txrec *txrec, unsigned int i, u64 start,
		  u8 slot, bool trigger, bool announced);
int b67_txrec_set(struct b67_txrec *txrec, const char *type, u8 slot,
		  const u32 *words, unsigned int n_words);
void b67_txrec_dump(struct b67_txrec *txrec, struct seq_file *s);

#endif /* B67_TXREC_H_ */
