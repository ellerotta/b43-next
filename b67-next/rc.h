/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_RC_H_
#define B67_RC_H_

#include <linux/math64.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <net/mac80211.h>

#include "txrec.h"

struct b67_wl;
struct seq_file;

/*
 * Rates to choose from for a station at most: 14 MCS (of EHT) of each of two
 * streams with each of three GIs (of HE and EHT, b67_rc_gi()), and the last one
 */
#define B67_RC_RATES			85

/* Of a station's rate record: as many as its counter tells apart */
#define B67_RC_IMAGES			16

/*
 * What the user leaves of the rates, as in cfg80211_bitrate_mask, which has none
 * of EHT in 6.12: those of HE are its too (b67_rc_mask_mcs())
 */
struct b67_rc_mask {
	u32 legacy;
	u8 ht[2];
	u16 vht[2];
	u16 he[2];
	u8 gi;				/* Of HT and VHT: NL80211_TXRATE_* */
	u8 he_gi;			/* NL80211_RATE_INFO_HE_GI_*, 0xFF any */
	u8 he_ltf;			/* NL80211_RATE_INFO_HE_*XLTF, 0xFF any */
};

/*
 * What HE MU PPDUs to the station, a user of DL OFDMA, did with the rate first
 * in its record, whose MCS and streams they have, at whatever GI
 */
struct b67_rc_mu {
	bool seen;			/* There is a share, not too old */
	u16 share;			/* Of the tries that are acked */
	u32 tries;			/* Of MPDUs, since the last update */
	u32 acked;
	unsigned long at;		/* Jiffies: of the last tries */
	u32 tries_all;
	u32 acked_all;
};

/*
 * One of the rates that a station's record may have: seen to acked_all are of
 * the PPDUs to the station alone
 */
struct b67_rc_rate {
	struct b67_rate rate;
	u16 bitrate;			/* In 100 kBit/s */

	bool seen;			/* There is a share */
	u16 share;			/* Of the tries that are acked */
	u32 tries;			/* Of MPDUs, since the last update */
	u32 acked;
	u8 wait;			/* s: for another trial, 0 for at once */
	unsigned long trial;		/* Jiffies: from when on */
	u32 tries_all;
	u32 acked_all;
	struct b67_rc_mu mu;
};

/* The bits of b67_rc.stale */
enum b67_rc_stale {
	B67_RC_STALE_RESET,		/* What the station can do */
	/* Its bandwidth, streams or SMPS may not be those of the rates */
	B67_RC_STALE_CHECK,		/* b67_rc_other() */
};

/* Rate control of a station */
struct b67_rc {
	unsigned long stale;		/* B67_RC_STALE_* */
	bool steer;			/* May be beamformed now: mutex */
	/* Those that the rates were set up for: the mutex; bw also the lock */
	u8 bw;				/* IEEE80211_STA_RX_BW_* */
	u8 nss;
	bool all_vht;			/* All rates are of VHT or newer */
	u8 format;			/* B67_FORMAT_*, of the first one */
	enum ieee80211_smps_mode smps;

	spinlock_t lock;		/* Everything below */
	u8 n;				/* Rates, the fastest one first */
	u8 n_first;			/* Those that may be a record's first */
	u8 best;			/* The first of the record but for a trial */
	u8 last;			/* That of the last try that was acked */
	u8 chain[B67_STA_RATES];	/* Those of the record, in r */
	u16 images;			/* Known, a bit for each */
	u8 image[B67_RC_IMAGES][B67_STA_RATES];
	unsigned long next;		/* Jiffies: no update before */
	bool fall;			/* The first rate failed at the start */
	s8 down;			/* A probe of the best, all acked, or -1 */
	unsigned int mpdus;		/* Since the last update: in status */
	unsigned int status;
	unsigned int unknown;		/* Status of an image that is not known */
	unsigned int no_cts;		/* Status without a CTS */
	/* Tries of the first rate since the last update: alone, and in MU */
	unsigned int su_tries;
	unsigned int mu_tries;
	unsigned int mu_lost;		/* HE MU PPDUs in a row, none acked */
	u16 mu_part;			/* Of its tries lately: in MU */
	unsigned int updates;
	unsigned int falls;		/* Of them, steps at the start */
	unsigned int setups;		/* Times the rates were set up */
	unsigned int setup_falls;	/* Steps at the start since the last */
	struct b67_rc_rate r[B67_RC_RATES];
};

bool b67_rc_mask_ok(const struct b67_rc_mask *mask);
bool b67_rc_mask_longest(const struct b67_rc_mask *mask);
bool b67_rc_he_ldpc(const struct ieee80211_sta *sta);
u8 b67_rc_format(const struct ieee80211_sta *sta);
bool b67_rc_bfee(const struct ieee80211_sta *sta, u8 format);
u8 b67_rc_bfee_nsts(const struct ieee80211_sta *sta, u8 format);
bool b67_rc_txbf(const struct b67_wl *wl);
void b67_rc_txbf_be(struct b67_wl *wl);
bool b67_rc_steer(struct b67_rc *rc, const struct b67_wl *wl,
		  const struct ieee80211_sta *sta,
		  const struct ieee80211_bss_conf *conf);
bool b67_rc_steered(struct b67_rc *rc);
void b67_rc_init(struct b67_rc *rc, const struct b67_wl *wl,
		 const struct ieee80211_sta *sta);
bool b67_rc_other(const struct b67_rc *rc, const struct b67_wl *wl,
		  const struct ieee80211_sta *sta);
void b67_rc_color(struct b67_rc *rc, u8 color);
void b67_rc_image(struct b67_rc *rc, u8 count, struct b67_rate *rates);
void b67_rc_report(struct b67_rc *rc, u8 count, u8 i, struct rate_info *info);
void b67_rc_last(struct b67_rc *rc, struct rate_info *info);
bool b67_rc_settled(struct b67_rc *rc, u8 bw);
bool b67_rc_status(struct b67_rc *rc, u8 count, const u16 *tries,
		   const u16 *acks, unsigned int mpdus, bool no_cts);
bool b67_rc_mu_status(struct b67_rc *rc, u8 count, u16 sent, u16 acked,
		      bool no_cts);
void b67_rc_mu_end(struct b67_rc *rc);
void b67_rc_power_up(struct b67_rc *rc);
bool b67_rc_update(struct b67_rc *rc);
bool b67_rc_fast(struct b67_rc *rc);
u16 b67_rc_first(struct b67_rc *rc);

/*
 * The bytes that a bitrate of b67_rc_first() sends in @us: 100 kBit/s in a us
 * are 1/80 byte
 */
static inline unsigned int b67_rc_bytes(unsigned int bitrate, unsigned int us)
{
	return bitrate * us / 80;
}
void b67_rc_dump(struct b67_rc *rc, struct seq_file *s);

/* The time that @bits take at @bitrate (100 kBit/s, not 0), in ns */
static inline u64 b67_rc_ns(u64 bits, u16 bitrate)
{
	return div_u64(bits * 10000, bitrate);
}

#endif /* B67_RC_H_ */
