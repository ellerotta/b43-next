/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_RX_H_
#define B67_RX_H_

#include <linux/compiler.h>
#include <linux/nl80211.h>
#include <linux/timekeeping.h>
#include <linux/types.h>

/* Indirect DMA queue select; queue 0x20 also owns the RX engine */
#define B67_MMIO_INDQSEL		0x0C0
#define  B67_INDQSEL_FIFO0		0x20

struct bcmn_device;
struct b67_wl;
struct seq_file;
struct sk_buff_head;
struct b67_rx;

extern bool b67_modparam_ax_rx_times;

/* The parts of receive that ax_rx_times times, for debugfs */
enum b67_rx_part {
	B67_RXT_RUN,		/* A poll's look: the rings, then mac80211 */
	B67_RXT_EPISODE,	/* The rings: b67_rx_episode() */
	B67_RXT_FRAME,		/* Of that, each buffer taken */
	B67_RXT_STATUS,		/* Of that, its frame status word */
	B67_RXT_COPY,		/* Its skb, made and filled */
	B67_RXT_CRC,		/* The FCS, checked by the CRC */
	B67_RXT_MAC80211,	/* ieee80211_rx_list() */
	B67_RXT_FORWARD,	/* The Ethernet driver's flows: the frames taken */
	B67_RXT_STACK,		/* The network stack, its forwarding included */
	B67_RXT_PARTS,
};

/*
 * The RX poll stopped at a frame status word not yet written polls again
 * after this (IRQ.md 7): a starting value, not a hardware fact, since how
 * far the word may lag CD is not known
 */
#define B67_RXB_REPOLL_US		20

/*
 * The RX poll takes at most B67_RX_POLL_CHUNK buffers at a time, and stops
 * after B67_RX_POLL_US with its budget returned (IRQ.md 13): choices, not
 * hardware facts. A threaded NAPI's kthread reschedules between polls, so a
 * thread woken on its CPU waits for one poll at most: about B67_RX_POLL_US
 * and a chunk.
 */
#define B67_RX_POLL_CHUNK		16
/*
 * Without the NAPI: for all the buffers posted, and as many again for status
 * words not written yet
 */
#define B67_RX_LAST_LOOKS		64
#define B67_RX_POLL_US			500
/*
 * Until a frame that was on the air is in the RX ring: the longest MPDU of a
 * legacy rate, 2346 bytes at 1 Mbit/s, takes 18.8 ms and a preamble, one of a
 * PPDU of HT and later less than 5.5 ms
 */
#define B67_RX_AIR_MS			20

struct b67_rx *b67_rx_alloc(struct b67_wl *wl,
			    enum nl80211_band band);
void b67_rx_free(struct b67_rx *rx);
int b67_rx_init(struct b67_rx *rx);
void b67_rx_release(struct b67_rx *rx);
void b67_rx_limit(struct b67_rx *rx);
void b67_rx_keep_bad(struct b67_rx *rx, bool on);
void b67_rx_status_init(struct b67_rx *rx);
bool b67_rx_irq_ack(struct b67_rx *rx);
bool b67_rx_dma_irq_ack(struct b67_rx *rx);
void b67_rx_irq_mask(struct b67_rx *rx, bool mask);
bool b67_rx_status_waits(const struct b67_rx *rx);
bool b67_rx_dead(const struct b67_rx *rx);
int b67_rx_sta_signal(const struct b67_rx *rx, unsigned int slot);
void b67_rx_sta_forget(struct b67_rx *rx, unsigned int slot);
struct bcmn_device *b67_rx_m2m(const struct b67_rx *rx);
unsigned int b67_rx_episode(struct b67_rx *rx, struct sk_buff_head *frames,
			    unsigned int budget);
void b67_rx_handed(struct b67_rx *rx);
bool b67_rx_passed(const struct b67_rx *rx, unsigned long at);
void b67_rx_summary(struct b67_rx *rx);
void b67_rx_dump(struct b67_rx *rx, struct seq_file *s);

/* The clock of ax_rx_times, in ns; 0 if it is off */
static inline u64 b67_rx_clock(void)
{
	return READ_ONCE(b67_modparam_ax_rx_times) ?
	       ktime_get_mono_fast_ns() : 0;
}

void b67_rx_time(struct b67_rx *rx, enum b67_rx_part part, u64 since,
		 unsigned int n);
void b67_rx_status_stop(struct b67_rx *rx);
void b67_rx_stop(struct b67_rx *rx);

/*
 * be_hwa.c: the status rings of the 802.11be cores. A TX status is a record of
 * B67_TXS_WORDS words. The TX NAPI's poll takes them one after the other with
 * b67_txs_next(), each valid until it gives all of them back with
 * b67_txs_done(). The masks and the acknowledgements are under wl->irq_lock.
 */
#define B67_TXS_WORDS			20

const __le32 *b67_txs_next(struct b67_wl *wl);
bool b67_txs_done(struct b67_wl *wl);
bool b67_txs_irq_ack(struct b67_wl *wl);
void b67_txs_irq_mask(struct b67_wl *wl, bool mask);

/* What a PHY status begins with, as b67_hwa_rxs_find() has it */
#define B67_PHYS_LEN			12

/* For rx.c */
struct bcmn_device *b67_hwa_alloc(struct b67_wl *wl);
void b67_hwa_free(struct b67_wl *wl);
void b67_hwa_init(struct b67_wl *wl);
void b67_hwa_stop(struct b67_wl *wl);
bool b67_hwa_rxs_irq_ack(struct b67_wl *wl);
void b67_hwa_rxs_irq_mask(struct b67_wl *wl, bool mask);
unsigned int b67_hwa_rxs_look(struct b67_wl *wl);
const u8 *b67_hwa_rxs_find(struct b67_wl *wl, u16 ref);
void b67_hwa_dump(struct b67_wl *wl, struct seq_file *s);

#endif /* B67_RX_H_ */
