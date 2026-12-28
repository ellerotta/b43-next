/* SPDX-License-Identifier: GPL-2.0 */
#ifndef B67_XMIT_H_
#define B67_XMIT_H_

#include <net/mac80211.h>
#include <linux/bits.h>
#include <linux/types.h>

#include "main.h"

/* The words of a TX status that are kept: of the AX cores all, 8 */
#define B67_TXS_RAW		13

/*
 * A TX status, as xmit.c's b67_txs_fill() decodes it (tx.md 5.2), or
 * b67_be_txs_read()
 */
struct b67_txstatus {
	u16 cookie;		/* The frame ID from the TX header */
	u8 supp_reason;		/* B67_TXST_SUPP_* */
	u8 acked;		/* Acknowledged */
	u16 rate_tries[B67_STA_RATES];	/* Attempts at each rate block */
	u16 rate_acked[B67_STA_RATES];	/* Of them acknowledged */
	u16 mpdus;		/* MPDUs the status covers */
	u16 mpdus_acked;	/* Of them acknowledged */
	u16 mpdu_index;		/* The MPDU being reported, from 0 */
	u16 ppdus;		/* Its tries, 0 if the rates' tell them */
	u32 us;			/* The time of the exchange on the air */
	u8 count;		/* That of the rate record it was sent with */
	bool mu;		/* Of a user of an HE MU PPDU */
	u32 mu_rate;		/* Of that: B67_TXS_MU_*, and its MPDUs */
	u16 mu_sent;
	u16 mu_acked;
	bool alone;		/* BE: and of tries that were in none */
	bool tried;		/* It was on the air, if only its RTS */
	bool no_cts;		/* No CTS came for its RTS */
	bool pm;		/* PM indicated */
	u16 ba_ssn;		/* A-MPDU: sequence number of the first MPDU */
	u64 ba_bitmap;		/* A-MPDU: block ack bitmap from ba_ssn */
	/* BE: a bit for each of @mpdus and those after them, in the record */
	const __le32 *received;
	u32 raw[B67_TXS_RAW];	/* The two packages, or the record's start */
};

bool b67_txstatus_ba_has(const struct b67_txstatus *status,
			 const struct ieee80211_hdr *hdr);

/* The suppress reasons, in b43's numbering (tx.md 5.2, 5.3) */
enum {
	B67_TXST_SUPP_NONE,	/* Not suppressed */
	B67_TXST_SUPP_PMQ,	/* Suppressed due to PMQ entry */
	B67_TXST_SUPP_FLUSH,	/* Suppressed due to flush request */
	B67_TXST_SUPP_PREV,	/* Previous fragment failed */
	B67_TXST_SUPP_CHAN,	/* Channel mismatch */
	B67_TXST_SUPP_LIFE,	/* Lifetime expired */
	B67_TXST_SUPP_UNDER,	/* Buffer underflow */
	B67_TXST_SUPP_ABNACK,	/* Afterburner NACK */
	B67_TXST_SUPP_FAILED,	/* Not tried, after one that failed (tx.md 5.3) */
	/*
	 * Still queued as a TWT service period ended (w0 low byte 0xd3): the
	 * microcode closes it at about 7.3 ms (mac/sr-twt.md 3.10.2 [M])
	 */
	B67_TXST_SUPP_TWT = 13,
};

u32 b67_plcp_legacy(u16 octets, u16 hw_value);

struct b67_wl;
struct b67_air;
struct b67_dl_layout;
struct b67_sta;
struct b67_ul_trig;
struct b67_ul_user;
struct b67_tx;
struct ieee80211_hw;
struct seq_file;
struct sk_buff;
struct sk_buff_head;

/*
 * TX header of the 802.11ax cores: b43_txhdr_ac, rearranged and without the
 * rates, the cipher and the key, which are in the records of the slot. Of the
 * fields without a name nothing is known, the number is their offset from
 * tso_info in decimal.
 *
 * The 802.11be cores have the same one, with these differences [L: 841 headers
 * of the running stock driver]: the frame ID has no queue, whose
 * number is in @be_queue instead, and each queue has a count of its own;
 * @unk_24 is the number of the rate record, and with B67_TXH_MAC_FIX_RATE
 * bits 14:12 pick the entry of the fixed record; @be_turns counts, for each
 * access class, how often the frames change to another station; group data
 * has a sequence number of the host's. Stock may have the frame's lifetime
 * above bit 5 of @hdr_len and the time of the post in @unk_18, both 0 on what
 * it sends from its flow cache; the ID of a TWT session is in @twt_sp, and
 * bits 14:12 of @unk_06 are its scheduler's.
 */
struct b67_txhdr {
	__u8 toe[4];			/* TX offload header */
	__le16 tso_info;
	__le16 mac_ctl_lo;		/* MAC TX control, low */
	__le16 mac_ctl_hi;		/* MAC TX control, high */
	__le16 unk_06;			/* 0, but on a queue of a user */
	__le16 chanspec;
	__le16 cookie;			/* Frame ID */
	__le16 seq;			/* 0 with ASEQ */
	__le16 frame_len;
	__le16 hdr_len;			/* Of 802.11; not only that on probe frames */
	__le32 unk_18;			/* Time on probe responses, else 0 */
	__le16 slot;			/* AMT index of the records, and TID */
	__le16 unk_24;
	__le16 be_turns;		/* 0 on AX, as those after twt_sp */
	__le16 twt_sp;			/* Of a TWT member's: its service period */
	__u8 be_queue;
	__u8 unk_31;
} __packed;

/* The TX offload header's second byte, by the class of the frame */
#define B67_TXH_TOE_MGMT		0x40
#define B67_TXH_TOE_CTL			0x80
/* Its third byte: aggregate context boundary, not passthrough */
#define B67_TXH_TOE_EPOCH		BIT(1)

/* The slot of the frames with the fixed rate, B67_AMT_SELF */
#define B67_TXH_SLOT_SELF		0x003F
#define B67_TXH_SLOT_EAPOL		0x5000	/* With the station's slot */
/* That of QoS data to a station has its TID too (ofdma-dl.md 16.16.4) */
#define B67_TXH_SLOT_TID		GENMASK(15, 12)

/*
 * MAC TX control, low. IACK, STMSDU and ASEQ, AMPDU and LFRM are the ones of
 * the AC cores.
 */
#define B67_TXH_MAC_HWCRYPT		0x0020	/* The hardware encrypts */
#define B67_TXH_MAC_AMPDU		0x0040	/* Aggregatable */
#define B67_TXH_MAC_IACK		0x0080	/* Expect an immediate ACK */
#define B67_TXH_MAC_LFRM		0x0100	/* Long frame retry limit */
/*
 * On queue 0x24 (inferred). Stock's BE driver sets it on the frames for
 * stations that doze too: past the PMQ (inferred). Of all bits of a station's
 * state, changed one at a time in a run of its function, only one brings it.
 */
#define B67_TXH_MAC_GROUP		0x0200
#define B67_TXH_MAC_AGG			0x0400	/* In a session (inferred) */
#define B67_TXH_MAC_ASEQ		0x0800	/* ucode assigns the sequence number */
#define B67_TXH_MAC_STMSDU		0x4000	/* First MSDU */
/* MAC TX control, high. FIX_RATE and SVHT are the ones of the AC cores. */
#define B67_TXH_MAC_FIX_RATE		0x0002	/* Primary rate only */
#define B67_TXH_MAC_SVHT		0x0004	/* Single VHT MPDU A-MPDU */
#define B67_TXH_MAC_RATES		0x0008	/* The station's rates (inferred) */
/*
 * Of the QoS data on the queues of the stock driver's two users of DL OFDMA,
 * with B67_TXH_UNK06_USER: bits that it sets on all of it, besides
 * B67_TXH_MAC_RATES, so 0x0A08 (ofdma-dl.md 16.14 Q3). What each means,
 * whether the hardware needs it, and whether it is each user's or the same for
 * all, is not known.
 */
#define B67_TXH_MAC_USER		0x0A00
/*
 * Of every frame on the stock driver's queues of a TWT member, which has no
 * B67_TXH_MAC_RATES then, with the service period's number in twt_sp. Whether
 * the microcode needs them is not known (mac/sr-twt.md 3.11.6 [M]).
 */
#define B67_TXH_MAC_TWT			0x1000
#define B67_TXH_UNK06_USER		0x0001
/*
 * The same on the 802.11be cores: in all headers that I have of the stock
 * driver's to its three HE stations, all users of DL OFDMA, and in none to a
 * VHT station [L]. The CM7 looks for users only among the queues whose next
 * frame has both, and B67_TXH_MAC_AMPDU [its code].
 */
#define B67_TXH_MAC_USER_BE		0x0200

/* Frame ID: the queue, and a count that the queues share */
#define B67_TXH_COOKIE_QUEUE		GENMASK(5, 0)
#define  B67_TXH_COOKIE_QUEUE_GROUP	0x24
#define B67_TXH_COOKIE_COUNT		GENMASK(15, 7)

#define B67_TXH_F_EPOCH			0x01
#define B67_TXH_F_ACK			0x02	/* Wants one */
#define B67_TXH_F_RATES			0x04	/* Those of the slot's rate record */
#define B67_TXH_F_EAPOL			0x08	/* To a station with such a record */
#define B67_TXH_F_CRYPT			0x10	/* With the slot's key, by the hardware */
#define B67_TXH_F_AMPDU			0x20	/* In a block ack session */
#define B67_TXH_F_SVHT			0x40	/* To VHT or HE, not in one */
#define B67_TXH_F_GROUP			0x80	/* On the queue of a DTIM's */
/* On the 802.11be cores */
#define B67_TXH_F_BE			0x100
#define B67_TXH_F_PS			0x200	/* To a station that dozes */
#define B67_TXH_F_SEQ			0x400	/* The host's sequence number */
#define B67_TXH_F_USER			0x800	/* To a user of DL OFDMA */

/* The driver's own frame, which mac80211 does not know */
#define B67_TX_F_RAW			0x01
/* A frame that was posted before */
#define B67_TX_F_AGAIN			0x02
/* One of mac80211's that waited (b67_tx_frame()), from the waiting list */
#define B67_TX_F_WAITED			0x04
/*
 * More of the turn come after it: its queue's pointers are written after the
 * last, by b67_tx_admit() as the turn ends or by b67_tx_kick()
 */
#define B67_TX_F_MORE			0x08
/*
 * A frame of a turn: the station's rates are looked up once for the turn's
 * frames, which b67_tx_admit() begins
 */
#define B67_TX_F_TURN			0x10
/* A probe request of a scan's visit, on its chanspec (b67_tx_visit()) */
#define B67_TX_F_VISIT			0x20
/*
 * With B67_TX_F_TURN: once it is posted, whether the next one of the turn goes
 * too, in the same hold of the lock, which the next b67_tx_admit() returns
 */
#define B67_TX_F_LOOK			0x40

/*
 * The buffers of a frame, each with an XMT descriptor: the head, which has the
 * TX header, then the subframes of an A-MSDU of mac80211. The stock driver
 * posted one for each MSDU, and up to four for an MPDU.
 */
#define B67_TX_PIECES			4

struct b67_tx *b67_tx_alloc(struct b67_wl *wl,
			    struct ieee80211_hw *hw);
void b67_tx_free(struct b67_tx *tx);
void b67_tx_init(struct b67_tx *tx);
void b67_tx_stop(struct b67_tx *tx);
void b67_tx_allow(struct b67_tx *tx, u16 chanspec);
void b67_tx_visit(struct b67_tx *tx, u16 chanspec);
void b67_tx_pause(struct b67_tx *tx);
void b67_tx_unpause(struct b67_tx *tx);
bool b67_tx_paused(const struct b67_tx *tx);
bool b67_tx_waits(const struct b67_tx *tx);
struct sk_buff *b67_tx_waited(struct b67_tx *tx);
bool b67_tx_room(struct b67_tx *tx, unsigned int ac);
/* What a station's sessions may have in flight in a turn: b67_tx_limit() */
struct b67_tx_limit {
	unsigned int len;		/* Bytes over which none goes */
	unsigned int gate;		/* Under which one goes without a refill */
};

void b67_tx_limit(struct b67_sta *sta, unsigned int taken,
		  struct b67_tx_limit *limit);
bool b67_tx_admit(struct b67_tx *tx, unsigned int ac, struct b67_sta *sta,
		  const struct b67_tx_limit *limit, bool first,
		  enum b67_turn *end);
void b67_tx_kick(struct b67_tx *tx);
bool b67_tx_pending(struct b67_tx *tx);
/* For the TX-stall watchdog: b67_tx_progress() */
struct b67_tx_progress {
	unsigned int status;		/* TX statuses read since the up */
	unsigned int posted;		/* Without one yet, but on 0x24 */
	bool paused;			/* For a switch of the channel */
	/* Samples that a queue waits for a status of its own, and 0x24 */
	unsigned int still;
	unsigned int group_still;
};

void b67_tx_progress(struct b67_tx *tx, bool beacons,
		     struct b67_tx_progress *p);
/* b67_tx_wait() of all queues, of all but the group queue 0x24, of 0x24 */
#define B67_TX_WAIT_ALL			(-1)
#define B67_TX_WAIT_UNICAST		(-2)
#define B67_TX_WAIT_GROUP		(-3)
/* For @tid: of the frames with the key of the slot, on all queues */
#define B67_TX_WAIT_KEY			(-2)
unsigned int b67_tx_wait(struct b67_tx *tx, int slot, int tid,
			 unsigned long timeout);
bool b67_tx_enabled(void);
unsigned int b67_tx_slot_pending(struct b67_tx *tx, u8 slot);
bool __b67_tx_link_wait(struct b67_tx *tx, u8 slot);
bool b67_tx_link_wait(struct b67_tx *tx, u8 slot);
void b67_tx_lock(struct b67_tx *tx);
void b67_tx_unlock(struct b67_tx *tx);
unsigned int b67_tx_slot_ps(struct b67_tx *tx, u8 slot);
unsigned int b67_tx_key_pending(struct b67_tx *tx, u8 slot);
unsigned int b67_tx_tid_pending(struct b67_tx *tx, u8 slot, u8 tid);
void b67_tx_join(struct b67_tx *tx, struct b67_sta *sta);
int b67_tx_ul_post(struct b67_tx *tx, u16 chanspec, u16 event,
		   const struct b67_ul_user *u);
void b67_tx_ul_user(struct b67_tx *tx, u8 slot, bool on);
bool b67_tx_ul_wait(struct b67_tx *tx);
void b67_tx_ul_good(struct b67_tx *tx, u8 slot, unsigned int *mpdus,
		    unsigned int *good);
unsigned int b67_tx_ul_trig(struct b67_tx *tx, u8 slot, int len,
			    struct b67_ul_trig *trig);
void b67_tx_ul_counts(struct b67_tx *tx, u32 *c);
u32 b67_tx_ul_trigs(struct b67_tx *tx, u8 slot);
void b67_tx_ul_brought(struct b67_tx *tx, u8 slot, u32 *mpdus, u32 *nulls);
void b67_tx_leave(struct b67_tx *tx, u8 slot);
void b67_tx_sta(struct b67_tx *tx, u8 slot, struct b67_sta *sta);
void b67_tx_switch(struct b67_tx *tx, u8 slot);
bool b67_tx_shut(struct b67_tx *tx, const u8 *slots, unsigned int n,
		 bool force);
void b67_tx_switched(struct b67_tx *tx, u8 slot,
		     const struct b67_dl_layout *layout,
		     unsigned int user);
const struct b67_dl_layout *b67_tx_layout(u16 chanspec,
					  unsigned int users);
void b67_tx_key_wait(struct b67_tx *tx, u8 bss, bool on);
bool b67_tx_keys_off(struct b67_tx *tx);
void b67_tx_reclaim(struct b67_tx *tx);
unsigned int b67_tx_flush_slot(struct b67_tx *tx, u8 slot);
void b67_tx_link_written(struct b67_tx *tx, u8 slot);
void b67_tx_key(struct b67_tx *tx, u8 slot,
		struct ieee80211_key_conf *key);
void b67_tx_key_group(struct b67_tx *tx, u8 slot, u8 bss,
		      struct ieee80211_key_conf *key);
void b67_tx_bss(struct b67_tx *tx, u8 bss, u8 slot);
unsigned int b67_tx_group(struct b67_tx *tx, u8 bss, u16 *id);
void b67_tx_group_hold(struct b67_tx *tx, u8 bss, bool on);
unsigned int b67_tx_group_held(struct b67_tx *tx, u8 bss);
unsigned int b67_tx_group_release(struct b67_tx *tx, u8 bss, u16 chanspec);
int b67_tx_frame(struct b67_tx *tx, struct sk_buff *skb,
		 u16 chanspec, struct b67_sta *sta,
		 unsigned int flags);
bool b67_tx_status(struct b67_tx *tx, struct sk_buff_head *done,
		   unsigned int budget);

/*
 * The driver's area of a frame's TX status, from the status to its delivery:
 * the slot and generation of the frame's station, which the delivery looks
 * up (b67_tx_cb_sta()), and its last rate, as rate_info has it, if the status
 * has one. A cleared one has neither. The delivery clears it: mac80211 sends
 * a filtered frame again, with its control data in the same place.
 */
struct b67_tx_cb {
	u32 gen;
	u8 slot;
	bool sta;			/* @slot and @gen are a station's */
	struct_group_tagged(b67_tx_cb_rate, rate,
		u16 legacy;		/* In 100 kBit/s */
		u8 flags;	/* RATE_INFO_FLAGS_*; no rate: 0, legacy 0 */
		u8 mcs;
		u8 nss;
		u8 bw;			/* RATE_INFO_BW_* */
		u8 he_gi;	/* NL80211_RATE_INFO_HE_GI_*, or EHT's */
	);
};

static inline struct b67_tx_cb *b67_tx_cb(struct ieee80211_tx_info *info)
{
	BUILD_BUG_ON(sizeof(struct b67_tx_cb) >
		     sizeof(info->status.status_driver_data));
	return (void *)info->status.status_driver_data;
}

struct ieee80211_sta *b67_tx_cb_sta(struct b67_tx *tx,
				    const struct b67_tx_cb *cb);
unsigned int b67_tx_held(struct b67_tx *tx);
bool b67_tx_came_back(struct b67_tx *tx);
unsigned int b67_tx_status_pm(struct b67_tx *tx);
bool b67_tx_slot_held(struct b67_tx *tx, u8 slot);
bool b67_tx_tid_busy(struct b67_tx *tx, u8 slot, const u8 *addr, u8 tid);
bool b67_tx_blocked(struct b67_tx *tx, u8 slot);
unsigned int b67_tx_again(struct b67_tx *tx, struct b67_sta *sta);
int b67_tx_twt_alloc(struct b67_tx *tx);
void b67_tx_twt(struct b67_tx *tx, u8 slot, bool on);
void b67_tx_twt_sp(struct b67_tx *tx, u8 slot, u8 of, u16 sp);
unsigned int b67_tx_twt_back(const struct b67_tx *tx, u8 of);
unsigned long b67_tx_doze(struct b67_tx *tx, struct b67_sta *sta,
			  struct sk_buff_head *done);
void b67_tx_wakes(struct b67_tx *tx, u8 slot);
void b67_tx_filtered(struct b67_tx *tx, u8 slot,
		     struct sk_buff_head *done);
void b67_tx_drop(struct b67_tx *tx, u8 slot);
void b67_tx_summary(struct b67_tx *tx);
void b67_tx_dump(struct b67_tx *tx, struct seq_file *s);
void b67_tx_air_get(struct b67_tx *tx, const struct b67_air *of,
		    struct b67_air *air);
void b67_tx_air_dump(struct b67_tx *tx, const struct b67_air *of,
		     struct seq_file *s);

#endif /* B67_XMIT_H_ */
