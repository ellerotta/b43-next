// SPDX-License-Identifier: GPL-2.0-or-later
/*

  Broadcom 802.11ax wireless driver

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

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/workqueue.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/skbuff.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/dma-mapping.h>
#include <linux/slab.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/seq_file.h>
#include <linux/math64.h>
#include <linux/int_log.h>
#include <linux/timekeeping.h>
#include <net/ieee80211_radiotap.h>
#include <linux/interrupt.h>
#include <linux/hrtimer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>

#include "b67.h"
#include "be.h"
#include "bfgap.h"
#include "driver.h"
#include "main.h"
#include "phy_common.h"
#include "phy_ax.h"
#include "dma.h"
#include "xmit.h"
#include "beacon.h"
#include "ofdma.h"
#include "plcp.h"
#include "rx.h"
#include "sr.h"
#include "tables_phy_ax.h"
#include "twt.h"
#include "txrec.h"

#if __has_include("linux/bcmbca_sysport.h")
#include <linux/bcmbca_sysport.h>
#else
/* A kernel whose Ethernet driver does not forward for others */
static inline unsigned int bcmbca_sysport_forward_list(struct list_head *list)
{
	return 0;
}
#endif

MODULE_FIRMWARE("b67/ucode_mu130_1.fw");
MODULE_FIRMWARE("b67/ucodex_mu130_1.fw");
MODULE_FIRMWARE("b67/ax51initvals130_1.fw");
MODULE_FIRMWARE("b67/ax51initvalsx130_1.fw");
MODULE_FIRMWARE("b67/ax51bsinitvals130_1.fw");
MODULE_FIRMWARE("b67/vasip_11ax_2x2_pmw.fw");
MODULE_FIRMWARE("b67/vasip_11ax_2x2_dmw.fw");
MODULE_FIRMWARE("b67/smc1.fw");
/* The BCM6764's 5 GHz and 2.4 GHz cores */
MODULE_FIRMWARE("b67/ucode_mu139.fw");
MODULE_FIRMWARE("b67/ax138initvals139.fw");
MODULE_FIRMWARE("b67/ax138initvalsx139.fw");
MODULE_FIRMWARE("b67/ax138bsinitvals139.fw");
MODULE_FIRMWARE("b67/smac_instr_mu139.fw");
MODULE_FIRMWARE("b67/smac_data_mu139.fw");
MODULE_FIRMWARE("b67/ucode_mu140.fw");
MODULE_FIRMWARE("b67/ax136initvals140.fw");
MODULE_FIRMWARE("b67/ax136initvalsx140.fw");
MODULE_FIRMWARE("b67/ax136bsinitvals140.fw");
MODULE_FIRMWARE("b67/smac_instr_mu140.fw");
MODULE_FIRMWARE("b67/smac_data_mu140.fw");
MODULE_FIRMWARE("b67/smc_rev134.fw");
MODULE_FIRMWARE("b67/wareng_v7d1.fw");
MODULE_FIRMWARE("b67/phydsp_11be_2x2_itcm.fw");

static const struct bcmn_device_id b67_bcma_tbl[] = {
	BCMN_CORE(BCMN_MANUF_BCM, BCMN_CORE_80211, 0x82, BCMN_ANY_CLASS),
	BCMN_CORE(BCMN_MANUF_BCM, BCMN_CORE_80211, 0x8B, BCMN_ANY_CLASS),
	BCMN_CORE(BCMN_MANUF_BCM, BCMN_CORE_80211, 0x8C, BCMN_ANY_CLASS),
	{},
};

/*
 * The SHM accessors: in B67_SHM_SHARED @offset is an even byte offset, and
 * one that is not a multiple of 4 goes through the unaligned data port; in
 * the other routings it is the index of a word.
 */
u32 b67_shm_read32(struct b67_wl *wl, u16 routing, u16 offset)
{
	u32 ret;

	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			ret = b67_read16(wl, B67_MMIO_SHM_DATA_UNALIGNED);
			b67_shm_control_word(wl, routing, (offset >> 2) + 1);
			ret |= ((u32)b67_read16(wl, B67_MMIO_SHM_DATA)) << 16;

			goto out;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	ret = b67_read32(wl, B67_MMIO_SHM_DATA);
out:
	return ret;
}

u16 b67_shm_read16(struct b67_wl *wl, u16 routing, u16 offset)
{
	u16 ret;

	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			ret = b67_read16(wl, B67_MMIO_SHM_DATA_UNALIGNED);

			goto out;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	ret = b67_read16(wl, B67_MMIO_SHM_DATA);
out:
	return ret;
}

void b67_shm_write32(struct b67_wl *wl, u16 routing, u16 offset, u32 value)
{
	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			b67_write16(wl, B67_MMIO_SHM_DATA_UNALIGNED,
				    value & 0xFFFF);
			b67_shm_control_word(wl, routing, (offset >> 2) + 1);
			b67_write16(wl, B67_MMIO_SHM_DATA,
				    (value >> 16) & 0xFFFF);
			return;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	b67_write32(wl, B67_MMIO_SHM_DATA, value);
}

void b67_shm_write16(struct b67_wl *wl, u16 routing, u16 offset, u16 value)
{
	if (routing == B67_SHM_SHARED) {
		if (offset & 0x0003) {
			/* Unaligned access */
			b67_shm_control_word(wl, routing, offset >> 2);
			b67_write16(wl, B67_MMIO_SHM_DATA_UNALIGNED, value);
			return;
		}
		offset >>= 2;
	}
	b67_shm_control_word(wl, routing, offset);
	b67_write16(wl, B67_MMIO_SHM_DATA, value);
}

/* As b67_maskset16(): @mask has the bits that stay */
void b67_shm_maskset16(struct b67_wl *wl, u16 routing, u16 offset, u16 mask,
		       u16 set)
{
	b67_shm_write16(wl, routing, offset,
			(b67_shm_read16(wl, routing, offset) & mask) | set);
}

void b67_tsf_read(struct b67_wl *wl, u64 *tsf)
{
	u32 low, high;

	/* The hardware guarantees us an atomic read, if we
	 * read the low register first. */
	low = b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
	high = b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);

	*tsf = high;
	*tsf <<= 32;
	*tsf |= low;
}

/* With the time lock held; as the read, the low word first */
void b67_tsf_write_locked(struct b67_wl *wl, u64 tsf)
{
	b67_write32(wl, B67_MMIO_REV3PLUS_TSF_LOW, lower_32_bits(tsf));
	b67_write32(wl, B67_MMIO_REV3PLUS_TSF_HIGH, upper_32_bits(tsf));
}

void b67_time_lock(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_TBTTHOLD);
	/* Commit the write */
	b67_read32(wl, B67_MMIO_MACCTL);
}

void b67_time_unlock(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_TBTTHOLD, 0);
	/* Commit the write */
	b67_read32(wl, B67_MMIO_MACCTL);
}

/*
 * One entry of the address match table: two words at index * 2 of
 * B67_SHM_RCMTA, the address with its low byte first, and the flags in the
 * half-word above its last two bytes. The second word is written 32 bits wide
 * so that the flags go with it: a write of 16 bits leaves whatever they were.
 * Both words are read before they are written, as the stock driver does on
 * every row at the bus. B67_AMT_KEEP_FLAGS, which no caller passes yet, writes
 * the flags that read returned.
 */
#define B67_AMT_KEEP_FLAGS	0xffff

void b67_amt_write(struct b67_wl *wl, u16 index, const u8 *addr, u16 flags)
{
	u32 lo = 0, hi = 0, old_hi;

	b67_shm_read32(wl, B67_SHM_RCMTA, (index * 2) + 0);
	old_hi = b67_shm_read32(wl, B67_SHM_RCMTA, (index * 2) + 1);

	if (addr) {
		lo = get_unaligned_le32(addr);
		hi = get_unaligned_le16(addr + 4);
	}

	if (flags == B67_AMT_KEEP_FLAGS)
		hi |= old_hi & 0xffff0000;
	else
		hi |= (u32)flags << 16;

	b67_shm_write32(wl, B67_SHM_RCMTA, (index * 2) + 0, lo);
	b67_shm_write32(wl, B67_SHM_RCMTA, (index * 2) + 1, hi);
}

void b67_set_slot_time(struct b67_wl *wl, u16 slot_time)
{
	/*
	 * slot_time is in usec. From core revision 42 on both are written on
	 * either band, the IFS slot register first: the bus captures of the
	 * agcombo (7.14) and of the MacBookAir6,1 (6.30) write 0x0207 and then
	 * 9 on 5 GHz. The 802.11be cores have 0x1038 for 9 and 0x1090 for 20
	 * [T wl0 #184278, wl1 #370615], the scale between them is inferred.
	 */
	b67_write16(wl, B67_MMIO_IFSSLOT,
		    wl->chip->be ? 0x1000 + 8 * slot_time - 16 :
				   510 + slot_time);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SLOTT, slot_time);
}

/* @count records of an initvals file from @iv (b67_iv_ok()), each to its MMIO offset */
static void b67_write_initvals(struct b67_wl *wl, const struct b67_iv *iv,
			       u32 count)
{
	u16 offset;

	BUILD_BUG_ON(sizeof(struct b67_iv) != 6);
	for (; count; count--) {
		offset = be16_to_cpu(iv->offset_size);
		if (offset & B67_IV_32BIT) {
			b67_write32(wl, offset & B67_IV_OFFSET_MASK,
				    get_unaligned_be32(&iv->data.d32));
			iv = (const void *)((const u8 *)iv + sizeof(__be16) +
					    sizeof(__be32));
		} else {
			b67_write16(wl, offset & B67_IV_OFFSET_MASK,
				    be16_to_cpu(iv->data.d16));
			iv = (const void *)((const u8 *)iv + sizeof(__be16) +
					    sizeof(__be16));
		}
	}
}

/*
 * The entry of a legacy rate in the direct and basic maps of its kind: the
 * low nibble of its code
 */
static u16 b67_rate_direct(u16 hw_value)
{
	return FIELD_GET(B67_RATE_CODE, hw_value) & 0xF;
}

void b67_update_basic_rates(struct b67_wl *wl,
			    struct ieee80211_supported_band *sband, u32 brates)
{
	const struct ieee80211_rate *rate;
	int i;
	u16 basic, direct, offset, basic_offset, rateptr;

	for (i = 0; i < sband->n_bitrates; i++) {
		rate = &sband->bitrates[i];

		if (FIELD_GET(B67_RATE_FORMAT, rate->hw_value) ==
		    B67_FORMAT_CCK) {
			direct = B67_SHM_SH_CCKDIRECT;
			basic = B67_SHM_SH_CCKBASIC;
		} else {
			direct = B67_SHM_SH_OFDMDIRECT;
			basic = B67_SHM_SH_OFDMBASIC;
		}
		offset = b67_rate_direct(rate->hw_value);

		rate = ieee80211_get_response_rate(sband, brates, rate->bitrate);
		basic_offset = b67_rate_direct(rate->hw_value);

		/*
		 * Get the pointer that we need to point to
		 * from the direct map
		 */
		rateptr = b67_shm_read16(wl, B67_SHM_SHARED,
					 direct + 2 * basic_offset);
		/* and write it to the basic map */
		b67_shm_write16(wl, B67_SHM_SHARED, basic + 2 * offset,
				rateptr);
	}
}

/*
 * The 802.11ax cores of the BCA SoCs
 *
 * Monitor interfaces, on the chanspecs that have PHY data: 20 and 40 MHz,
 * and 80 MHz on 5 GHz. With ax_tx=1 they inject frames, and there can be one
 * access point.
 */

#define B67_FLUSH_MS			500

/*
 * The largest block ack window of a session that we send in: stock's (64,
 * rates-ax.md 7 [M]; whether it takes more is not known), as many as the
 * bitmap of a TX status has (tx.md 5.2). A larger one is taken as this.
 */
#define B67_AGG_WINDOW			64
#define B67_AGG_ASK_MS			1000	/* From one to the next */

/*
 * A-MSDUs of mac80211, of the TIDs of BE (0, 3) and BK (1, 2) as the stock
 * driver's. mac80211 holds the frame and the next MSDU against its limit
 * before it adds 14 bytes of the first subframe header, 8 of the next one's
 * LLC/SNAP and up to 3 of padding; the MIC of the station's key (struct
 * b67_sta's) and the FCS come after.
 */
#define B67_AMSDU_TIDS			GENMASK(3, 0)
#define B67_AMSDU_OVER			25
/* As minstrel_ht's limits, about: what the first rate sends in this time (us) */
#define B67_AMSDU_US			400
/*
 * MSDUs in an A-MSDU, as the stock driver has on a link, of short MSDUs too: of
 * BE 4 at 80 MHz and 2 at 20 and 40 MHz, of BK 3 at 80 MHz; of BK below 80 MHz
 * not seen, as of BE here. mac80211 holds them to hw->max_tx_fragments too.
 */
#define B67_AMSDU_MSDUS			2
#define B67_AMSDU_MSDUS_80		4
#define B67_AMSDU_MSDUS_80_BK		3
#define B67_AMSDU_BK			(BIT(1) | BIT(2))	/* TIDs */

/*
 * Entries of the key table. Of the group keys, 1 and 2 have been seen. The
 * pairwise ones have the pairs of entries after them, 8 to 71 with 32 of them
 * (b67_chip.key_pairs), each the lowest free one, whatever its station's slot,
 * as the stock driver's (ciphers.md 2 [M]). A key of 32 bytes takes both entries of its pair: the
 * stock driver's GCMP-256 group key (ciphers.md 2 [M]); of a pairwise one that
 * is inferred (ciphers.md 1 item 2 [I]).
 */
#define B67_KEY_GROUP(keyidx)		(2 * (keyidx))
#define B67_KEY_PAIR(pair)		(8 + 2 * (pair))
/*
 * The group keys of a BSS in addition on the 802.11be cores, past those: the
 * link record names any entry of their table of 512 (b67_link_be_key()), and
 * which one is the host's choice [I]
 */
#define B67_KEY_BE_GROUP(idx, keyidx)	(64 + 4 * (idx) + 2 * ((keyidx) - 1))
/*
 * The group keys of the station interface's AP on the 802.11be cores, by key
 * ID, past those of the pairs: the key word of the ID names any entry
 */
#define B67_KEY_MGD_GROUP(keyidx)	(36 + 2 * (keyidx))

/* The queue of the stations' power save, in B67_MMIO_PS_STATUS */
#define B67_PMQ_NOT_EMPTY		BIT(3)
#define B67_PMQ_POP			0x0002
#define B67_PMQ_OFF			BIT(16)
#define B67_PMQ_ON			BIT(17)
#define B67_MMIO_PMQ_ADDR_LOW		0x144
#define B67_MMIO_PMQ_ADDR_HIGH		0x148
#define B67_PMQ_MAX			64
/*
 * Times that a suppressed frame of a station is posted again in a wake, until
 * none has come back for B67_AGAIN_MS. Of a frame, not of a station: one doze
 * brings hundreds back, in more batches than this.
 */
#define B67_AGAIN_MAX			8
#define B67_AGAIN_MS			1000
/*
 * How long frames that came back wait for mac80211 to know what the PMQ said
 * of their station: it has the same from the frame's RX, or never
 */
#define B67_DOZE_MS			500
/*
 * How long the frames of a station's block ack sessions wait here for its
 * wake, which the TIM asks for, until they are dropped: as long as mac80211
 * buffers a frame (STA_TX_BUFFER_EXPIRE)
 */
#define B67_DOZE_KEEP_MS		10000
/* In the upper half of word 1 of an entry of B67_SHM_PMQ_STA */
#define B67_PMQ_STA_ON			0x0002

bool b67_modparam_ax_hwcrypt = true;
module_param_named(ax_hwcrypt, b67_modparam_ax_hwcrypt, bool, 0644);
MODULE_PARM_DESC(ax_hwcrypt,
		 "802.11ax: CCMP, CCMP-256, GCMP and GCMP-256 in the hardware (default on)");

/*
 * A station's pairwise key replaced while it stays (a PTK0 rekey, mac80211's
 * NL80211_EXT_FEATURE_CAN_REPLACE_PTK0). A new key that comes while frames in
 * flight still have the old one waits, unused, in entries of its own, and the
 * words switch to it once they are done (b67_key_sta_switch()). Off, such a key
 * is refused and mac80211 keeps it, and mac80211 flushes its queues before each
 * rekey. Not validated on the hardware.
 */
bool b67_modparam_ax_ptk0;
module_param_named(ax_ptk0, b67_modparam_ax_ptk0, bool, 0444);
MODULE_PARM_DESC(ax_ptk0,
		 "802.11ax: a station's pairwise key replaced while frames are in flight (PTK0 rekey); not validated (default off)");

/*
 * A scan's probe requests on its visits (sta-mode.md 6.1 row 11 [M], as an
 * AP's scan), one for each of mac80211's; off, every scan is passive
 */
static bool modparam_ax_active_scan = true;
module_param_named(ax_active_scan, modparam_ax_active_scan, bool, 0644);
MODULE_PARM_DESC(ax_active_scan,
		 "802.11ax: scans send mac80211's probe requests on the channels that they visit (default on)");

static bool modparam_ax_ampdu = true;
module_param_named(ax_ampdu, modparam_ax_ampdu, bool, 0644);
MODULE_PARM_DESC(ax_ampdu,
		 "802.11ax: new sessions of A-MPDUs to stations (default on)");

/*
 * The AP interfaces of each radio of the 802.11be cores, for guest networks:
 * each has its own beacon, SSID, keys and power save, and all are on the
 * radio's channel. A BSS's index has 4 bits, and 16 of them have sent their
 * beacons at once [hw].
 */
static uint modparam_be_aps = 1;
module_param_named(be_aps, modparam_be_aps, uint, 0444);
MODULE_PARM_DESC(be_aps,
		 "802.11be: AP interfaces of each radio, 1 to 16 (default 1)");

/*
 * A station interface on each radio of the 802.11be cores, alone on it, or
 * next to its AP interfaces with ax_apsta, with 4-address frames with ax_wds
 * and power save with ax_staps
 */
static bool modparam_be_sta;
module_param_named(be_sta, modparam_be_sta, bool, 0444);
MODULE_PARM_DESC(be_sta,
		 "802.11be: a station interface of each radio; not validated (default off)");

/*
 * The 802.11be (EHT) rates to and from the stations of the access points, on a
 * single link (b67_band_eht()). What they need of the registers is there
 * without: the stock driver of all captures announced EHT.
 */
static bool modparam_be_eht;
module_param_named(be_eht, modparam_be_eht, bool, 0444);
MODULE_PARM_DESC(be_eht,
		 "802.11be: EHT rates up to MCS 13 for access points, on a single link (default off)");

/*
 * Multiple BSSID sets: the BSSes in addition as nontransmitted BSSes, whose
 * profiles are in the beacons of their transmitted BSS, with none of their
 * own (b67_nontx_start()). The stock driver sends a beacon for each BSS
 * (ap.md 2.11 item 8 [M]): this is b67's own.
 */
bool b67_modparam_ax_mbssid;
module_param_named(ax_mbssid, b67_modparam_ax_mbssid, bool, 0444);
MODULE_PARM_DESC(ax_mbssid,
		 "802.11ax: multiple BSSID sets of up to three BSSes, EMA with ax_ema (default off)");

/*
 * EMA (enhanced multi-BSSID advertisement) of the sets of ax_mbssid:
 * hostapd's mbssid=2 puts the profiles in up to as many Multiple BSSID
 * elements as the set has nontransmitted BSSes, one beacon of the set for
 * each, in turn at the TBTTs (b67_beacon_ema()). A template write for each
 * TBTT, as a protected beacon's (b67_each_tbtt()).
 */
bool b67_modparam_ax_ema;
module_param_named(ax_ema, b67_modparam_ax_ema, bool, 0444);
MODULE_PARM_DESC(ax_ema,
		 "802.11ax: EMA of the multiple BSSID sets of ax_mbssid, their profiles in turn in the beacons (default off)");

bool b67_modparam_ax_dlofdma;
module_param_named(ax_dlofdma, b67_modparam_ax_dlofdma, bool, 0444);
MODULE_PARM_DESC(ax_dlofdma,
		 "802.11ax: DL OFDMA to two HE stations of one BSS at 40 MHz on both bands and at 80 MHz (default off). The microcode sounds its users, also without ax_txbf; after a TX stall with users there are none until the module is reloaded. On the BCM6764 to up to four of the first BSS, not sounded for it");

/*
 * UL OFDMA: off, as stock's default, with which it lowered the UL throughput
 * (ofdma-ul.md 8, 11 [M]). Read at the up, by the TX DMA's setup at the
 * probe, and by PSM-X's setup: it does not change.
 */
bool b67_modparam_ax_ulofdma;
module_param_named(ax_ulofdma, b67_modparam_ax_ulofdma, bool, 0444);
MODULE_PARM_DESC(ax_ulofdma,
		 "802.11ax: UL OFDMA of two HE stations of one BSS at 40 MHz on both bands and at 80 MHz, triggered by the microcode (default off). On the BCM6764 of up to four of the first BSS");

/*
 * With ax_ulofdma, for A/B tests of the trigger rate (ULTRIG.md): where b67's
 * UL OFDMA differs from stock's and the spec has stock's, stock's.
 * B67_ULTRIG_H11: h11 of a record is 6 only at a station's first admission
 * since its association (ofdma-ul.md 9.2.1 s6a [I, 3 of 3]), not until it had
 * a trigger. B67_ULTRIG_CAPS: the AP's HE MAC capabilities of stock's that
 * b67's lack (b67_ul_he_caps()). Read at the probe.
 */
uint b67_modparam_ax_ultrig;
module_param_named(ax_ultrig, b67_modparam_ax_ultrig, uint, 0444);
MODULE_PARM_DESC(ax_ultrig,
		 "802.11ax: with ax_ulofdma, as stock's UL OFDMA where b67's differs: bit 0 h11 of the users' records, bit 1 the AP's BSR and OM control UL MU data disable RX capabilities (default 0, none)");

static uint modparam_ax_amsdu = 1;
module_param_named(ax_amsdu, modparam_ax_amsdu, uint, 0444);
MODULE_PARM_DESC(ax_amsdu,
		 "802.11ax: A-MSDUs in A-MPDUs: 0 none, 1 a DMA descriptor for each MSDU, 2 in one buffer (default 1)");

/* As the switches of main.h, of this file's own */
static bool b67_amsdu_tx(const struct b67_wl *wl)
{
	return modparam_ax_amsdu && b67_cap(wl, B67_CAP_AMSDU_TX);
}

static bool modparam_ax_tx_pull_worker = true;
module_param_named(ax_tx_pull_worker, modparam_ax_tx_pull_worker, bool, 0644);
MODULE_PARM_DESC(ax_tx_pull_worker,
		 "802.11ax: frames are taken from mac80211's TX queues by a thread, not where the queues are woken (default on)");

static bool modparam_ax_amsdu_peer = true;
module_param_named(ax_amsdu_peer, modparam_ax_amsdu_peer, bool, 0444);
MODULE_PARM_DESC(ax_amsdu_peer,
		 "802.11ax: A-MSDUs as long as a VHT station receives, not as the AP (default on)");

/*
 * 4-address frames (FULLAX G9): mac80211's AP_VLAN interfaces with a
 * 4-address station (hostapd's wds_sta), and 4-address station interfaces.
 * mac80211 builds and parses the headers [std]; the RX path takes their length
 * (the pad of +4 bit 3, b67_rx_amsdu_hdr()), and the TX header has it at +16
 * (b67_txhdr_fill(); tx.md, [I]). Whether the hardware takes a 30- or 32-byte
 * header in its length field, A-MSDUs and the CCMP AAD with A4 is not known
 * (sta-mode.md row 19 [U], S-12), nor whether the microcode passes and
 * acknowledges frames with both To DS and From DS. Off, mac80211's 4-address
 * flags are cleared at the probe and cfg80211 refuses both.
 */
static bool modparam_ax_wds;
module_param_named(ax_wds, modparam_ax_wds, bool, 0444);
MODULE_PARM_DESC(ax_wds,
		 "802.11ax: 4-address frames, of AP_VLAN stations (hostapd wds_sta) and station interfaces (default off)");

/*
 * AP+STA (FULLAX G10): a station interface with the AP interfaces, in the
 * interface combination and the addresses (b67_combinations()); what the
 * hardware needs for it is not known (b67_mgd_add() in beacon.c)
 */
static bool modparam_ax_apsta;
module_param_named(ax_apsta, modparam_ax_apsta, bool, 0444);
MODULE_PARM_DESC(ax_apsta,
		 "802.11ax: a station interface with the AP interfaces, on their channel (default off)");

/*
 * Mesh points (FULLAX G12, 802.11s): a BSS as an AP's, with mac80211's mesh
 * beacons in its template (b67_mesh_changed()). Its peers are stations in
 * slots, with mac80211's keys (b67_key_set()), and without HE: the interface
 * type has no HE capabilities. Its data frames have 4-address headers, with
 * what ax_wds has not known. Not validated with a peer.
 */
static bool modparam_ax_mesh;
module_param_named(ax_mesh, modparam_ax_mesh, bool, 0444);
MODULE_PARM_DESC(ax_mesh,
		 "802.11ax: mesh point interfaces (802.11s), without HE; not validated with a peer (default off)");

/*
 * P2P (FULLAX G13): P2P group owner interfaces, which mac80211 hands the
 * driver as an AP's with vif->p2p, and P2P clients, as station interfaces
 * (b67_op_add_interface()). Neither notice of absence nor a CT window: the
 * wiphy offers neither (b67_p2p_hw()). No CCK, as P2P has it: on 2.4 GHz the
 * fixed-rate slot's frames go at OFDM 6 MBit/s too while a P2P interface is on
 * the core (b67_txrec_load_rate_at()), those of its other interfaces with
 * them; the beacons at the lowest basic rate (b67_beacon_rate()), a P2P
 * group's OFDM.
 */
bool b67_modparam_ax_p2p;
module_param_named(ax_p2p, b67_modparam_ax_p2p, bool, 0444);
MODULE_PARM_DESC(ax_p2p,
		 "802.11ax: P2P group owner and client interfaces, without notice of absence; not validated (default off)");

/*
 * TDLS (FULLAX G14): direct links of the station interface to stations of its
 * BSS. The supplicant sets them up through the AP (WIPHY_FLAG_SUPPORTS_TDLS,
 * with mac80211's TDLS_EXTERNAL_SETUP) and adds the peer, a station of the
 * interface with sta->tdls: a slot, an AMT row and a pairwise key as the AP's
 * (b67_sta_add()), rates of its own. Neither TDLS channel switching nor peer
 * U-APSD or buffer STA: mac80211 announces none of them in its TDLS frames.
 * No spec item is of TDLS: what the microcode does with a direct link's frames
 * is as with an AP's clients [I], not validated.
 */
static bool modparam_ax_tdls;
module_param_named(ax_tdls, modparam_ax_tdls, bool, 0444);
MODULE_PARM_DESC(ax_tdls,
		 "802.11ax: TDLS direct links of the station interface, without channel switching or peer U-APSD (default off)");

/*
 * Power save of the station interface (FULLAX G8): mac80211's SUPPORTS_PS with
 * PS_NULLFUNC_STACK, its dynamic power save, Nulls and PS-Polls; maccontrol's
 * HPS and WAKE as the stock driver's (b67_mgd_ps_work()). mac80211 sends no
 * frame of a station interface by its fast path then, nor takes its AP's frames
 * by its fast RX path while power save is on.
 */
bool b67_modparam_ax_staps;
module_param_named(ax_staps, b67_modparam_ax_staps, bool, 0444);
MODULE_PARM_DESC(ax_staps,
		 "802.11ax: power save of the station interface, mac80211's dynamic one with Nulls and PS-Polls; not validated (default off)");

/*
 * TX power insertion (b67_tx_tpc()): the wiphy has
 * NL80211_FEATURE_TX_POWER_INSERTION, by which hostapd and wpa_supplicant
 * leave the TX power fields of link measurement frames to the driver
 */
static bool modparam_ax_tpc;
module_param_named(ax_tpc, modparam_ax_tpc, bool, 0444);
MODULE_PARM_DESC(ax_tpc,
		 "802.11ax: the TX power in link measurement and TPC report frames (default off)");

/*
 * hostapd's beacon_rate (FULLAX AP5): NL80211_EXT_FEATURE_BEACON_RATE_LEGACY,
 * with which mac80211 gives the rate at a BSS's start (b67_beacon_rate_of()),
 * one for all BSSes. The host writes the beacons' PLCP header and their PHY
 * control in SHM (mac/ap.md 2.11 item 9 [M], 12.4 [I]); whether the microcode
 * sends a rate other than stock's is not known (2.11 item 9 [U]): stock's are
 * CCK 1 and OFDM 6 MBit/s on 2.4 GHz (12.6 [M]) and OFDM 6 on 5 GHz. Without
 * it, hostapd refuses a beacon_rate, and the beacons have the lowest basic
 * rate (b67_beacon_rate()).
 */
static bool modparam_ax_bcnrate;
module_param_named(ax_bcnrate, modparam_ax_bcnrate, bool, 0444);
MODULE_PARM_DESC(ax_bcnrate,
		 "802.11ax: beacons at hostapd's beacon_rate, a legacy rate, one for all BSSes (default off)");

/*
 * Beacon protection (802.11-2020 BIGTK, FULLAX G6):
 * NL80211_EXT_FEATURE_BEACON_PROTECTION, without which nl80211 refuses the
 * BIGTK of hostapd's beacon_prot=1. mac80211 keeps it in software, as the
 * stock driver did BIP (mac/ciphers.md 1 item 6 [M]), and adds the MME with
 * the next IPN and its MIC at each beacon it gives; the microcode sends the
 * template as written, so a BSS with one has its template written again at
 * each TBTT (b67_bcnprot()). The MIC covers the DTIM count and the group bit
 * of the TBTT, so only with a mac80211 whose templates have the count that the
 * driver sets (ieee80211_beacon_set_dtim_count(), compat.h). Not validated on
 * the hardware: the stock driver never had a protected BSS (ciphers.md 9.5).
 */
bool b67_modparam_ax_bcnprot;
module_param_named(ax_bcnprot, b67_modparam_ax_bcnprot, bool, 0444);
MODULE_PARM_DESC(ax_bcnprot,
		 "802.11ax: beacon protection (BIGTK), the template of a protected BSS written at each TBTT, with a mac80211 that has ieee80211_beacon_set_dtim_count(); not validated (default off)");

/* mac80211's RTS threshold, in SHM (b67_op_set_rts_threshold()) */
static bool modparam_ax_rtsth;
module_param_named(ax_rtsth, modparam_ax_rtsth, bool, 0444);
MODULE_PARM_DESC(ax_rtsth,
		 "802.11ax: an RTS threshold by length, for frames at rates without RTS (default off)");

/*
 * ERP on 2.4 GHz (b67_sta_erp()): mac80211's CTS protection of a station's
 * BSS, by an RTS of CCK 11 MBit/s before its HT, VHT and HE frames, as the
 * stock driver's (b67_rate_rts()); and its short preamble, by the CCK 2, 5.5
 * and 11 MBit/s entries of its stations (b67_rate_short()). Read at the
 * load.
 */
bool b67_modparam_ax_erp;
module_param_named(ax_erp, b67_modparam_ax_erp, bool, 0444);
MODULE_PARM_DESC(ax_erp,
		 "802.11ax: on 2.4 GHz, ERP protection as mac80211's BSS has it: the RTS before HT, VHT and HE frames at CCK 11 Mbit/s (default off)");

/*
 * On by default: the short preamble as the BSS has it, the standard's rule,
 * which upstream drivers follow too. Off is b67's old rule, CCK 11 MBit/s
 * with RTS short whatever the BSS has, also to a station without the short
 * preamble.
 */
bool b67_modparam_ax_cckshort = true;
module_param_named(ax_cckshort, b67_modparam_ax_cckshort, bool, 0444);
MODULE_PARM_DESC(ax_cckshort,
		 "802.11ax: on 2.4 GHz, a station's CCK 2, 5.5 and 11 Mbit/s with the short preamble while mac80211's BSS has it, else the long one (default on; off: 11 Mbit/s with RTS short whatever the BSS has, b67's old rule)");

/*
 * The TX-stall watchdog (b67_tx_watch()): frames that wait this long in the
 * rings for a TX status are a stall. Read at each run; 0 turns it off. Its
 * default, B67_TX_STALL_MS, is a policy value, not the hardware's.
 */
static uint modparam_ax_tx_watch_ms = B67_TX_STALL_MS;
module_param_named(ax_tx_watch_ms, modparam_ax_tx_watch_ms, uint, 0644);
MODULE_PARM_DESC(ax_tx_watch_ms,
		 "802.11ax: a TX stall after frames wait this many ms for a TX status, 0 off (default 2000)");

/*
 * Microcode fatal errors (b67_fatal_irq()): their interrupts, which stock
 * unmasks, and a restart at once that skips the PSMs' suspend and keeps the
 * VASIP and SMC, as stock's reinit does (rates-vht-he.md 8.5.4). Off, a
 * wedged MAC waits for the TX-stall watchdog. Not validated on the hardware.
 */
static bool modparam_ax_fatal;
module_param_named(ax_fatal, modparam_ax_fatal, bool, 0444);
MODULE_PARM_DESC(ax_fatal,
		 "802.11ax: a restart at once at a microcode fatal error, as stock's; not validated (default off)");

/*
 * Not const: mac80211 sets flags in it, the same for both bands' users. The
 * bitrates are in 100 kbit/s.
 */
#define B67_LEGACY_RATE(_bitrate, _hw_value) \
	{ .bitrate = (_bitrate), .hw_value = (_hw_value) }
static struct ieee80211_rate b67_rates[] = {
	B67_LEGACY_RATE(10, B67_CCK_RATE_1MB),
	B67_LEGACY_RATE(20, B67_CCK_RATE_2MB),
	B67_LEGACY_RATE(55, B67_CCK_RATE_5MB),
	B67_LEGACY_RATE(110, B67_CCK_RATE_11MB),
	B67_LEGACY_RATE(60, B67_OFDM_RATE_6MB),
	B67_LEGACY_RATE(90, B67_OFDM_RATE_9MB),
	B67_LEGACY_RATE(120, B67_OFDM_RATE_12MB),
	B67_LEGACY_RATE(180, B67_OFDM_RATE_18MB),
	B67_LEGACY_RATE(240, B67_OFDM_RATE_24MB),
	B67_LEGACY_RATE(360, B67_OFDM_RATE_36MB),
	B67_LEGACY_RATE(480, B67_OFDM_RATE_48MB),
	B67_LEGACY_RATE(540, B67_OFDM_RATE_54MB),
};

#undef B67_LEGACY_RATE

/*
 * mac80211 leaves the duration to a driver that chooses the rates. It is that
 * of an ACK at the lowest rate; the MAC may have its own.
 */
static void b67_tx_duration(struct b67_wl *wl, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)skb->data;

	if (ieee80211_is_ctl(hdr->frame_control))
		return;
	hdr->duration_id = 0;
	if (!is_multicast_ether_addr(hdr->addr1) &&
	    !(info->flags & IEEE80211_TX_CTL_NO_ACK))
		hdr->duration_id =
			ieee80211_generic_frame_duration(wl->hw,
							 info->control.vif,
							 wl->sband.band, 10,
							 wl->sband.bitrates);
}

/*
 * Why there are no A-MPDUs to the station, or NULL if there are. One that
 * takes less than the longest ones of HT has them too: the hardware ends each
 * at the length in its link record (B67_AMPDU_LEN).
 */
static const char *b67_agg_refusal(const struct ieee80211_sta *sta)
{
	if (!modparam_ax_ampdu)
		return "ax_ampdu is off";
	if (!sta->deflink.ht_cap.ht_supported)
		return "no HT";
	return NULL;
}

/*
 * Those of the eight priorities, voice too, as the stock driver's (ofdma-dl.md
 * 16.17.1: TIDs 1, 5 and 6 in sessions; VO in A-MPDUs of 40 MPDUs on average),
 * and none of a TSPEC, as mac80211 has none. EAPOL frames have mac80211's
 * sequence numbers, as the other frames of their TID.
 */
static bool b67_agg_tid(u16 tid)
{
	return tid < IEEE80211_FIRST_TSPEC_TSID;
}

/*
 * Asks for a session of the frame's TID, but the frame goes out without one.
 * Not for an EAPOL frame of the station interface on the 802.11be cores:
 * mac80211 holds the next one until the session is there, and the last message
 * of a handshake then goes out after the new key is set, with a key that the
 * AP has not yet.
 */
static void b67_agg_ask(struct b67_wl *wl, struct ieee80211_sta *sta,
			struct sk_buff *skb)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct b67_sta *s = b67_sta_priv(sta);
	struct ieee80211_hdr *hdr = (void *)skb->data;
	struct b67_agg *agg = &s->agg;
	u16 tid;

	if (info->flags & IEEE80211_TX_CTL_AMPDU ||
	    !b67_is_qos_data(hdr->frame_control))
		return;
	if (wl->chip->be && s->mgd &&
	    info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO)
		return;
	tid = ieee80211_get_tid(hdr);
	if (b67_agg_refusal(sta) || !b67_agg_tid(tid) ||
	    time_before(jiffies, agg->asked +
				 msecs_to_jiffies(B67_AGG_ASK_MS)))
		return;
	agg->asked = jiffies;
	ieee80211_start_tx_ba_session(sta, tid, 0);
}

/*
 * Any context: a pass of the 802.11 line's thread for @bits (B67_CTL_*), as
 * an interrupt of it would run one
 */
void b67_ctl_kick(struct b67_wl *wl, u32 bits)
{
	unsigned int irq = 0;
	unsigned long flags;

	spin_lock_irqsave(&wl->irq_lock, flags);
	if (wl->irq_on && wl->irqs[B67_IRQ_D11]) {
		if (!wl->irq_reason && !wl->irq_soft)
			wl->irq_at = ktime_get_mono_fast_ns();
		wl->irq_soft |= bits;
		wl->ctl_kicks++;
		irq = wl->irqs[B67_IRQ_D11];
	}
	spin_unlock_irqrestore(&wl->irq_lock, flags);
	/* One freed meanwhile has no action of ours: none is woken */
	if (irq)
		irq_wake_thread(irq, wl);
}

/*
 * A frame on a visit of a scan: with ax_active_scan, a probe request of the
 * scan's goes out on the visit's chanspec, at the visit's TX power and with
 * the fixed-rate slot's record of it (b67_visit_ready()), on the queue of
 * management frames (0x23), one try and no ack for one to the broadcast
 * address, from the switch of the visit and bit 27 on (sta-mode.md 6.1 row
 * 11 [M], as an AP's scan; channels.md E5). That is one for each of
 * mac80211's, with IEEE80211_TX_INTFL_OFFCHAN_TX_OK: mac80211's software scan
 * sends one for each SSID of the scan on each channel that it may send on,
 * as for the upstream drivers of a software scan. Stock's second of a
 * channel is not copied [M]: it leaves 11 ms after the first in a dwell of
 * 50 ms, and 126 ms after it in one of 280 ms (E5), so a copy at once would
 * not be it, and would only double the airtime with a frame whose status
 * mac80211 does not get. No other frame leaves.
 */
static bool b67_visit_tx(struct b67_wl *wl, struct sk_buff *skb, u16 visit)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr = (void *)skb->data;

	if (!(info->flags & IEEE80211_TX_INTFL_OFFCHAN_TX_OK) ||
	    !ieee80211_is_probe_req(hdr->frame_control)) {
		atomic_inc(&wl->visit_drops);
		goto free;
	}
	if (!modparam_ax_active_scan || !b67_tx_enabled())
		goto unsent;
	skb_set_queue_mapping(skb, IEEE80211_AC_VO);
	b67_tx_duration(wl, skb);
	if (b67_tx_frame(wl->tx, skb, visit, NULL, B67_TX_F_VISIT))
		goto unsent;
	atomic_inc(&wl->visit_probes);
	return true;
unsent:
	atomic_inc(&wl->visit_unsent);
free:
	ieee80211_free_txskb(wl->hw, skb);
	return false;
}

/*
 * As b67_tx_frame(). One that answers a PS-Poll or a trigger
 * (IEEE80211_TX_CTRL_PS_RESPONSE) is to go out as its station dozes: the
 * thread takes its station out of the PMQ's word if it is in it
 * (b67_pmq_names()).
 */
static int b67_tx_post(struct b67_wl *wl, struct b67_sta *s,
		       struct sk_buff *skb, unsigned int flags)
{
	bool ps = s && IEEE80211_SKB_CB(skb)->control.flags &
		       IEEE80211_TX_CTRL_PS_RESPONSE;
	int err;

	err = b67_tx_frame(wl->tx, skb, wl->chanspec, s, flags);
	if (!err && ps && READ_ONCE(wl->ap.suppressed) == s->slot)
		b67_ctl_kick(wl, B67_CTL_HELD);
	return err;
}

static int b67_chanspec_power(const struct b67_wl *wl, u16 chanspec);

/*
 * The TX power fields of an action frame, from the header's end: a Link
 * Measurement Request's Transmit Power and Max Transmit Power after the
 * category, the action and the dialog token; the TPC Report element's
 * Transmit Power, after its ID and length, in a Link Measurement Report and in
 * a TPC Report frame (802.11-2020 9.6.6.4, 9.6.6.5, 9.6.2.4, 9.4.2.16)
 */
#define B67_TPC_LM_REQ		3
#define B67_TPC_REPORT		5

/*
 * Of the TPC Report element of a beacon or a probe response: stock's beacons
 * had the Maximum Tx Power Target + 1 dB at five targets (mac/ap.md 2.7.3
 * [M]), to the nearest dB, x.50 up: 16 dBm of a target of 15.25 dBm, 17 of
 * 15.50 and 15.75 (2.7.4, 2.7.5 [M]). Whether its element in an action frame
 * has the 1 dB too is not known (2.7.3 [U]): there it is the level
 * (b67_tx_tpc()).
 */
#define B67_TPC_BEACON_DB	1

/*
 * The TPC Report element in the elements IES of LEN of a beacon or a probe
 * response (ax_tpc): its Transmit Power, in dBm, the target of the PHY's
 * tables in force (b67_power_now()) + B67_TPC_BEACON_DB, to the nearest dBm,
 * x.50 up. That target is P 0x646's, which a level below the floor leaves at
 * the floor: stock's TPC at 8 dBm was 11 (2.7.5 [M]). The link margin,
 * reserved there [std] and 0 in stock's, stays the sender's. hostapd builds
 * no such element: one is there by its vendor_elements (APFEAT.md D1). A
 * probe response's has the beacon's value: stock's probe responses were not
 * captured, nor whether it filled their element. In any context, as
 * b67_tx_tpc().
 */
bool b67_tpc_elem(struct b67_wl *wl, u8 *ies, unsigned int len)
{
	const struct element *elem;
	int now;

	if (!modparam_ax_tpc)
		return false;
	elem = cfg80211_find_elem(WLAN_EID_TPC_REPORT, ies, len);
	if (!elem || !elem->datalen ||
	    wl->phy->power_target(wl, READ_ONCE(wl->chanspec),
				  b67_power_now(wl), &now))
		return false;
	/* Of 0.25 dBm, never below 0: x.25 down, x.50 and x.75 up */
	ies[elem->data - ies] = (now + 2) / 4 + B67_TPC_BEACON_DB;
	return true;
}

/*
 * TX power insertion (ax_tpc), as ath11k's host fills these fields
 * (ath11k_mac_mgmt_action_frame_fill_elem_data()): the TX power, the level of
 * the PHY's tables in force (b67_power_now(), as b67_op_get_txpower() tells
 * the limit's), and as the maximum, the level at the channel's limit, in dBm.
 * Each is the target of the chanspec at that limit (mac/tx.md 11.1); how a
 * target relates to the power of one frame, at its rate, is not in the spec.
 * Stock's beacons' TPC Report element had the target + 1 dB (mac/ap.md 2.7.3
 * [M]), that of an action frame was not captured: it has the target. No
 * spec item has the microcode write into a frame, so the host does. The link
 * margin of a report stays the sender's. A protected frame is mac80211's,
 * encrypted (IEEE80211_KEY_FLAG_SW_MGMT_TX): it goes as it is, counted. A
 * probe response's TPC Report element is as the beacon's (b67_tpc_elem()). In
 * any context: the level and the chanspec are read without the mutex, before
 * or after a change.
 */
static void b67_tx_tpc(struct b67_wl *wl, struct sk_buff *skb)
{
	const unsigned int hdr = offsetof(struct ieee80211_mgmt, u);
	const unsigned int ies = offsetof(struct ieee80211_mgmt,
					  u.probe_resp.variable);
	const struct ieee80211_mgmt *mgmt = (void *)skb->data;
	u8 *body = skb->data + hdr;
	unsigned int at;
	int now, max;
	u16 chanspec;

	if (ieee80211_is_probe_resp(mgmt->frame_control)) {
		if (skb->len > ies &&
		    b67_tpc_elem(wl, skb->data + ies, skb->len - ies))
			atomic_inc(&wl->tpc_filled);
		return;
	}
	if (!ieee80211_is_action(mgmt->frame_control) ||
	    skb->len < hdr + B67_TPC_LM_REQ + 2)
		return;
	if (ieee80211_has_protected(mgmt->frame_control)) {
		atomic_inc(&wl->tpc_unread);
		return;
	}
	if (body[0] == WLAN_CATEGORY_RADIO_MEASUREMENT &&
	    body[1] == WLAN_RM_ACTION_LINK_MEASUREMENT_REQUEST)
		at = B67_TPC_LM_REQ;
	else if (ieee80211_action_contains_tpc(skb))
		at = B67_TPC_REPORT;
	else
		return;
	chanspec = READ_ONCE(wl->chanspec);
	if (wl->phy->power_dbm(wl, chanspec, b67_power_now(wl), &now) ||
	    wl->phy->power_dbm(wl, chanspec, b67_chanspec_power(wl, chanspec),
				 &max))
		return;
	body[at] = now;
	if (at == B67_TPC_LM_REQ)
		body[at + 1] = max;
	atomic_inc(&wl->tpc_filled);
}

/*
 * A frame of mac80211's; of a turn, with B67_TX_F_MORE while it goes on.
 * Whether it was posted, or waits: if not, it is freed.
 */
static bool b67_tx_one(struct b67_wl *wl, struct ieee80211_sta *sta,
		       struct sk_buff *skb, unsigned int flags)
{
	struct b67_sta *s = sta ? b67_sta_priv(sta) : NULL;
	/* That of a recalibration, whose visit begins and ends within a pause */
	bool wait = b67_tx_paused(wl->tx);
	u16 visit = READ_ONCE(wl->visit);

	if (sta)
		b67_agg_ask(wl, sta, skb);
	if (visit && !wait)
		return b67_visit_tx(wl, skb, visit);
	if (modparam_ax_tpc)
		b67_tx_tpc(wl, skb);
	b67_tx_duration(wl, skb);
	if (!b67_tx_enabled() || b67_tx_post(wl, s, skb, flags)) {
		ieee80211_free_txskb(wl->hw, skb);
		return false;
	}
	return true;
}

static void b67_op_tx(struct ieee80211_hw *hw,
		      struct ieee80211_tx_control *control,
		      struct sk_buff *skb)
{
	if (b67_mgd_pm(hw->priv) && b67_mgd_ps_hold(hw->priv, skb))
		return;
	b67_tx_one(hw->priv, control->sta, skb, 0);
}

/*
 * A frame that b67_mgd_ps_hold() took, to the station interface's AP, or one
 * of b67_twt_tell(); the station is looked up anew: it may have gone since
 */
void b67_tx_mgd(struct b67_wl *wl, struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (void *)skb->data;

	local_bh_disable();
	rcu_read_lock();
	b67_tx_one(wl, ieee80211_find_sta(IEEE80211_SKB_CB(skb)->control.vif,
					  hdr->addr1),
		   skb, 0);
	rcu_read_unlock();
	local_bh_enable();
}

/* The end of a turn, for the counters; with the pull lock held */
static void b67_tx_turn(struct b67_pulls *p, struct b67_sta *s,
			enum b67_turn end, unsigned int frames)
{
	p->turns.end[end]++;
	p->turns.frames += frames;
	if (s) {
		s->turns.end[end]++;
		s->turns.frames += frames;
	}
}

/*
 * Frames of a TX queue, as far as there is room; returns why it ended. Without
 * room on its station's queue of a user, or none as it switches, or with its
 * sessions full, the round goes on (B67_TURN_FULL). The queues' pointers are
 * written once for the turn's frames: after the last that mac80211 has, or
 * as b67_tx_admit() ends the turn.
 */
static enum b67_turn b67_tx_take(struct b67_wl *wl,
				 struct ieee80211_txq *txq,
				 struct b67_sta *s,
				 unsigned int *frames)
{
	bool session = s && test_bit(txq->tid, &s->agg.tids);
	struct ieee80211_hw *hw = wl->hw;
	struct b67_tx_limit limit;
	unsigned long more;
	struct sk_buff *skb;
	enum b67_turn end;
	bool first = true;

	if (session)
		b67_tx_limit(s, 0, &limit);
	while (b67_tx_admit(wl->tx, txq->ac, s, session ? &limit : NULL, first,
			    &end)) {
		first = false;
		skb = ieee80211_tx_dequeue(hw, txq);
		if (!skb) {
			/* It had more as the last one was taken */
			b67_tx_kick(wl->tx);
			return ieee80211_txq_airtime_check(hw, txq) ?
			       B67_TURN_EMPTY : B67_TURN_AQL;
		}
		ieee80211_txq_get_depth(txq, &more, NULL);
		b67_tx_one(wl, txq->sta, skb,
			   B67_TX_F_TURN | B67_TX_F_LOOK |
			   (more ? B67_TX_F_MORE : 0));
		(*frames)++;
	}
	return end;
}

/* One lag, into the bin of its time in us */
static void b67_pull_lag_add(struct b67_pull_lag *lag, u64 ns)
{
	u32 us = div_u64(ns, NSEC_PER_USEC);
	unsigned int bin = us < 16 ? 0 : ilog2(us) - 3;

	lag->n++;
	lag->ns += ns;
	lag->max_us = max(lag->max_us, us);
	lag->bins[min(bin, B67_LAG_BINS - 1)]++;
}

/*
 * Take frames of mac80211's TX queues as far as there is room. A round ends
 * with the room, so that the next one begins at the TX queue after the last:
 * ieee80211_handle_wake_tx_queue() goes on over the others, which get nothing,
 * and has the same one first again.
 *
 * A TX queue that takes no more for now but has frames, as its station's
 * sessions are full or its frames that came back wait, goes back to mac80211
 * after the round. With airtime fairness mac80211 puts it at the head, and
 * ieee80211_next_txq() would end the round there, before the other stations,
 * which may take frames.
 *
 * One round, which the run's clock times: the caller reads it before the
 * first, and each one reads it at its end, for the next.
 */
static void b67_tx_pull(struct b67_wl *wl, u8 ac, struct b67_pull_run *run)
{
	struct b67_pulls *p = &wl->pulls[ac];
	struct b67_txq_priv *t, *next;
	struct ieee80211_hw *hw = wl->hw;
	unsigned int frames = 0, n;
	struct ieee80211_txq *txq;
	u64 start = run->clock;
	enum b67_turn end;
	struct b67_sta *s;
	LIST_HEAD(held);
	bool room;

	spin_lock_bh(&wl->pull_lock);
	/*
	 * A wake for the worker before this is this round's: its TX queue was
	 * scheduled before it, so before the round's start, which the clear
	 * comes before.
	 */
	if (atomic_long_read(&wl->pull_woken) & BIT(ac))
		atomic_long_andnot(BIT(ac), &wl->pull_woken);
	rcu_read_lock();
	ieee80211_txq_schedule_start(hw, ac);
	p->rounds++;
	room = b67_tx_room(wl->tx, ac);
	while (room && (txq = ieee80211_next_txq(hw, ac))) {
		/*
		 * It dozes since it was returned, or waits for its TWT service
		 * period: scheduled when it wakes, or at the period
		 */
		s = txq->sta ? b67_sta_priv(txq->sta) : NULL;
		if (s && (READ_ONCE(s->ps) || READ_ONCE(s->twt_gated))) {
			b67_tx_turn(p, s, B67_TURN_DOZING, 0);
			continue;
		}
		t = (void *)txq->drv_priv;
		n = 0;
		end = b67_tx_take(wl, txq, s, &n);
		b67_tx_turn(p, s, end, n);
		frames += n;
		/* The turn's last look had room but for the end for its lack */
		room = end != B67_TURN_ROOM;
		/* Its frames that came back go first: in the next round */
		if (end == B67_TURN_FULL || end == B67_TURN_HELD) {
			t->force = end == B67_TURN_HELD;
			list_add_tail(&t->held, &held);
		} else {
			ieee80211_return_txq(hw, txq, false);
		}
	}
	list_for_each_entry_safe(t, next, &held, held) {
		list_del(&t->held);
		txq = container_of((void *)t, struct ieee80211_txq, drv_priv);
		ieee80211_return_txq(hw, txq, t->force);
	}
	if (!room)
		p->no_room++;
	p->frames_max = max(p->frames_max, frames);
	ieee80211_txq_schedule_end(hw, ac);
	rcu_read_unlock();
	if (frames && run->lag) {
		b67_pull_lag_add(run->lag, start - run->from);
		run->lag = NULL;
	}
	run->frames += frames;
	run->clock = ktime_get_mono_fast_ns();
	p->ns += run->clock - start;
	spin_unlock_bh(&wl->pull_lock);
}

/*
 * A run of the thread: the rounds of the access categories woken since its
 * last run, in the order of their priority
 */
static void b67_pull_woken(struct b67_wl *wl)
{
	struct b67_pull_run run = { .lag = &wl->worker.lag };
	unsigned long acs;
	u8 ac;

	acs = atomic_long_xchg(&wl->pull_woken, 0);
	if (acs && READ_ONCE(wl->started)) {
		run.from = READ_ONCE(wl->pull_woken_at);
		run.clock = ktime_get_mono_fast_ns();
		for_each_set_bit(ac, &acs, IEEE80211_NUM_ACS)
			b67_tx_pull(wl, ac, &run);
	}
	spin_lock_bh(&wl->pull_lock);
	wl->worker.runs++;
	wl->worker.idle += !acs;
	wl->worker.frames += run.frames;
	spin_unlock_bh(&wl->pull_lock);
}

/*
 * ax_tx_pull_worker's thread, as mt76's workers. It sleeps while no access
 * category is woken: a wake sets its bit before it wakes the thread, and the
 * thread sets its state before it looks at the bits, so a wake that comes
 * after the look leaves it running, and the loop runs again. Between runs
 * that come one after another, cond_resched() lets the others run, as in
 * mt76's.
 */
static int b67_pull_thread(void *data)
{
	struct b67_wl *wl = data;

	while (!kthread_should_stop()) {
		set_current_state(TASK_INTERRUPTIBLE);
		if (kthread_should_park()) {
			kthread_parkme();
			continue;
		}
		if (!atomic_long_read(&wl->pull_woken)) {
			schedule();
			continue;
		}
		__set_current_state(TASK_RUNNING);
		b67_pull_woken(wl);
		cond_resched();
	}
	return 0;
}

/*
 * At the stop: the thread's run is over, and it waits, parked, for the start;
 * no wake is left for it
 */
static void b67_pull_stop(struct b67_wl *wl)
{
	kthread_park(wl->pull_task);
	atomic_long_set(&wl->pull_woken, 0);
}

/*
 * mac80211 wakes a TX queue for each frame that it queues, where it is
 * queued: on the CPU that forwards it, in its softirq. With the thread, that
 * is no more than a bit and, for the first since the thread's run, the
 * thread woken; a round of the interrupt thread takes the bits of its
 * access category, so the thread's run after it has none to do. The time of
 * the first is written before its bit, which the run reads it after; it is
 * an older one only if the run took the bits between the look and the bit.
 */
static void b67_op_wake_tx_queue(struct ieee80211_hw *hw,
				 struct ieee80211_txq *txq)
{
	struct b67_wl *wl = hw->priv;
	struct b67_pull_run run = {};

	if (READ_ONCE(modparam_ax_tx_pull_worker)) {
		if (!atomic_long_read(&wl->pull_woken))
			WRITE_ONCE(wl->pull_woken_at, ktime_get_mono_fast_ns());
		if (!atomic_long_fetch_or(BIT(txq->ac), &wl->pull_woken))
			wake_up_process(wl->pull_task);
		return;
	}
	run.clock = ktime_get_mono_fast_ns();
	b67_tx_pull(wl, txq->ac, &run);
}

/* The MPDU length of the VHT capabilities; mac80211 takes 3 as 0 */
static u16 b67_vht_mpdu(u32 cap)
{
	switch (cap & IEEE80211_VHT_CAP_MAX_MPDU_MASK) {
	case IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454:
		return IEEE80211_MAX_MPDU_LEN_VHT_11454;
	case IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_7991:
		return IEEE80211_MAX_MPDU_LEN_VHT_7991;
	default:
		return IEEE80211_MAX_MPDU_LEN_VHT_3895;
	}
}

/*
 * The MPDU length that a station receives, from its (re)association request:
 * mac80211 takes no more than the AP's own, which is what the AP receives.
 * Kept by address, as hostapd may add the station anew after the request.
 */
static void b67_ap_assoc_req(struct b67_ap *ap, struct sk_buff *skb)
{
	const struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	const struct ieee80211_mgmt *mgmt;
	const struct element *elem;
	unsigned int off, len, ies, i;
	u16 mpdu = 0;

	if (st->flag & RX_FLAG_FAILED_FCS_CRC)
		return;
	off = b67_rtap_len(st);
	if (skb->len < off + offsetof(struct ieee80211_mgmt, u) + FCS_LEN)
		return;
	mgmt = (const void *)(skb->data + off);
	len = skb->len - off - FCS_LEN;
	if (ieee80211_is_assoc_req(mgmt->frame_control))
		ies = offsetof(struct ieee80211_mgmt, u.assoc_req.variable);
	else if (ieee80211_is_reassoc_req(mgmt->frame_control))
		ies = offsetof(struct ieee80211_mgmt, u.reassoc_req.variable);
	else
		return;
	if (len < ies || is_multicast_ether_addr(mgmt->da))
		return;
	elem = cfg80211_find_elem(WLAN_EID_VHT_CAPABILITY, (const u8 *)mgmt + ies,
				  len - ies);
	if (elem && elem->datalen >= sizeof(struct ieee80211_vht_cap))
		mpdu = b67_vht_mpdu(get_unaligned_le32(elem->data));

	/* The station's older one, or else the oldest, makes way */
	spin_lock_bh(&ap->assoc_lock);
	for (i = 0; i < B67_ASSOCS - 1; i++)
		if (ether_addr_equal(ap->assoc[i].addr, mgmt->sa))
			break;
	memmove(&ap->assoc[1], &ap->assoc[0], i * sizeof(ap->assoc[0]));
	ether_addr_copy(ap->assoc[0].addr, mgmt->sa);
	ap->assoc[0].mpdu = mpdu;
	spin_unlock_bh(&ap->assoc_lock);
}

/* That of the station's last request, or 0 */
static u16 b67_ap_assoc_mpdu(struct b67_ap *ap, const u8 *addr)
{
	unsigned int i;
	u16 mpdu = 0;

	spin_lock_bh(&ap->assoc_lock);
	for (i = 0; i < B67_ASSOCS; i++)
		if (ether_addr_equal(ap->assoc[i].addr, addr)) {
			mpdu = ap->assoc[i].mpdu;
			break;
		}
	spin_unlock_bh(&ap->assoc_lock);
	return mpdu;
}

/*
 * mac80211's frames that waited (b67_tx_frame()), in turn, to the stations
 * that have their addresses now, until one waits again. Under the pull lock,
 * so that those of two runs keep their order; not taken while none waits.
 */
static void b67_tx_drain(struct b67_wl *wl)
{
	struct ieee80211_sta *sta;
	struct ieee80211_hdr *hdr;
	struct sk_buff *skb;
	int err;

	if (!b67_tx_waits(wl->tx))
		return;
	spin_lock_bh(&wl->pull_lock);
	rcu_read_lock();
	while ((skb = b67_tx_waited(wl->tx))) {
		hdr = (void *)skb->data;
		sta = ieee80211_find_sta_by_ifaddr(wl->hw, hdr->addr1,
						   hdr->addr2);
		err = b67_tx_post(wl, sta ? b67_sta_priv(sta) : NULL, skb,
				  B67_TX_F_WAITED);
		if (err == -EAGAIN)
			break;
		if (err)
			ieee80211_free_txskb(wl->hw, skb);
	}
	rcu_read_unlock();
	spin_unlock_bh(&wl->pull_lock);
}

/*
 * With bottom halves off: the frames that waited first, then those of
 * mac80211's TX queues. @at is the time of the interrupt of the TX status
 * that it is for, or 0.
 */
static void b67_tx_pull_all(struct b67_wl *wl, u64 at)
{
	struct b67_pull_run run = {
		.from = at,
		.lag = at ? &wl->status_lag : NULL,
	};
	u8 ac;

	if (!wl->started)
		return;
	b67_tx_drain(wl);
	run.clock = ktime_get_mono_fast_ns();
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++)
		b67_tx_pull(wl, ac, &run);
}

/* The same, in process context */
void b67_tx_pull_now(struct b67_wl *wl)
{
	local_bh_disable();
	b67_tx_pull_all(wl, 0);
	local_bh_enable();
}

/*
 * A TWT member's service period opens (twt.c): its TX queues with frames,
 * which b67_tx_pull() left out while it waited, are scheduled again, as
 * mt76's of a station that wakes, and taken
 */
void b67_tx_sta_wake(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	unsigned long frames;
	unsigned int i;

	spin_lock_bh(&wl->pull_lock);
	for (i = 0; i < ARRAY_SIZE(sta->txq); i++) {
		if (!sta->txq[i])
			continue;
		ieee80211_txq_get_depth(sta->txq[i], &frames, NULL);
		if (frames)
			ieee80211_schedule_txq(wl->hw, sta->txq[i]);
	}
	spin_unlock_bh(&wl->pull_lock);
	b67_tx_pull_now(wl);
}

/*
 * HOST_BROADCAST_PS_BUFFERING (ax_bcnprot): the group frames that mac80211
 * holds for VIF, once its beacon with the DTIM count 0 and the group bit is
 * taken (tx.c ieee80211_get_buffered_bc()), none otherwise; through the TX
 * path, with bottom halves off as there, so on queue 0x24 as mac80211 marks
 * them (IEEE80211_TX_CTL_SEND_AFTER_DTIM). Not in a scan's visits, where no
 * frame may leave (b67_visit()) and no beacon has their bit: mac80211 keeps
 * them for the next DTIM. Returns how many were posted or wait.
 */
unsigned int b67_tx_buffered_bc(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	struct sk_buff *skb;
	unsigned int n = 0;

	if (wl->ap.quiet && !wl->ap.moved)
		return 0;
	local_bh_disable();
	while ((skb = ieee80211_get_buffered_bc(wl->hw, vif)))
		n += b67_tx_one(wl, NULL, skb, 0);
	local_bh_enable();
	return n;
}

/*
 * The end of a pause (b67_tx_pause()): the frames that waited go out first,
 * on the chanspec if it is allowed now; then those of mac80211's TX queues.
 */
void b67_tx_resume(struct b67_wl *wl)
{
	b67_tx_unpause(wl->tx);
	b67_tx_pull_now(wl);
}

/*
 * The frames of @list that are of the Ethernet driver's flows go from here to
 * its port: it takes them off. It knows them by skb->dev, the interface of
 * any type that mac80211 gave them.
 */
static void b67_rx_forward(struct b67_wl *wl, struct list_head *list)
{
	u64 t = b67_rx_clock();
	unsigned int n;

	if (list_empty(list))
		return;
	n = bcmbca_sysport_forward_list(list);
	WRITE_ONCE(wl->rx_forwarded, wl->rx_forwarded + n);
	b67_rx_time(wl->rx, B67_RXT_FORWARD, t, n);
}

/*
 * The most frames or TX statuses that mac80211 gets in one hold of
 * wl->rx_lock: a choice, as many as the buffers of a look of the RX poll. Each
 * frame may also release what mac80211 has in a session's reorder buffer
 * behind it.
 */
#define B67_RX_LOCK_FRAMES	16

/* What the driver has of a frame, before mac80211 and without wl->rx_lock */
static void b67_rx_look(struct b67_wl *wl, struct sk_buff *skb)
{
	struct ieee80211_vif *mgd = READ_ONCE(wl->mgd.vif);

	if (mgd)
		b67_mgd_rx(wl, skb);
	/* An AP's, also with the station interface in AP+STA */
	if (!mgd || wl->apsta) {
		b67_ap_assoc_req(&wl->ap, skb);
		b67_ul_rx(wl, skb);
		if (READ_ONCE(wl->twt))
			b67_twt_rx(wl, skb);
	}
}

/*
 * mac80211's RX under wl->rx_lock, then the Ethernet driver's flows, then the
 * stack's of the others: by GRO in @napi's poll where rx_gro is on (mt76's
 * way), else as a list
 */
void b67_rx_deliver(struct b67_wl *wl, struct sk_buff_head *frames,
		    struct napi_struct *napi)
{
	unsigned int n = skb_queue_len(frames), i;
	struct sk_buff *skb, *tmp;
	LIST_HEAD(list);
	u64 t;

	if (n)
		WRITE_ONCE(wl->last_rx, jiffies);
	if (!wl->started) {
		__skb_queue_purge(frames);
		return;
	}
	local_bh_disable();
	t = b67_rx_clock();
	rcu_read_lock();
	skb_queue_walk(frames, skb)
		b67_rx_look(wl, skb);
	while (!skb_queue_empty(frames)) {
		spin_lock(&wl->rx_lock);
		for (i = 0; i < B67_RX_LOCK_FRAMES; i++) {
			skb = __skb_dequeue(frames);
			if (!skb)
				break;
			ieee80211_rx_list(wl->hw, NULL, skb, &list);
		}
		spin_unlock(&wl->rx_lock);
	}
	rcu_read_unlock();
	b67_rx_handed(wl->rx);
	b67_rx_time(wl->rx, B67_RXT_MAC80211, t, n);
	b67_rx_forward(wl, &list);
	t = b67_rx_clock();
	if (napi && READ_ONCE(wl->rx_gro)) {
		list_for_each_entry_safe(skb, tmp, &list, list) {
			skb_list_del_init(skb);
			napi_gro_receive(napi, skb);
		}
	} else {
		netif_receive_skb_list(&list);
	}
	/* With the softirqs that were raised meanwhile, which may be others' */
	local_bh_enable();
	b67_rx_time(wl->rx, B67_RXT_STACK, t, 1);
}

/* A frame status word that was not written: the RX NAPI's poll again */
static enum hrtimer_restart b67_rx_repoll(struct hrtimer *timer)
{
	struct b67_wl *wl = container_of(timer, struct b67_wl, rx_repoll);

	napi_schedule(&wl->rx_napi);
	return HRTIMER_NORESTART;
}

/* With the IRQ lock held: the 802.11 core's mask, but what is held */
static void b67_irq_write_mask(struct b67_wl *wl)
{
	lockdep_assert_held(&wl->irq_lock);
	if (wl->irq_on)
		b67_write32(wl, B67_MMIO_GEN_IRQ_MASK,
			    wl->irq_mask & ~wl->irq_held);
}

/*
 * The RX NAPI's poll: at most @budget buffers, whose frames mac80211 and the
 * stack take here, B67_RX_POLL_CHUNK at a time. A chunk short of what it
 * asked for ends a look: it took the ring to the CD it read, or to a frame
 * that waits for its entry. Short of the budget it looks once more, for a
 * PPDU that ended meanwhile; then it completes and unmasks the M2M line. An
 * entry written while the line was masked raises it at the unmask, as INT_RXS
 * latches while masked. Stopped at a frame status word not written, which
 * raises nothing, it polls again after B67_RXB_REPOLL_US, or at the M2M
 * line's interrupt of a later PPDU.
 *
 * After B67_RX_POLL_US it stops and returns @budget, so NAPI polls it again.
 * A threaded NAPI's kthread reschedules between polls, which bounds the wait
 * of a thread woken on its CPU, the control thread's, even under
 * PREEMPT_NONE.
 */
static int b67_rx_poll(struct napi_struct *napi, int budget)
{
	struct b67_wl *wl = container_of(napi, struct b67_wl, rx_napi);
	u64 start = local_clock(), t;
	struct sk_buff_head frames;
	int done = 0, looks = 0, ask, n;
	bool stop = false;

	for (;;) {
		ask = min(budget - done, B67_RX_POLL_CHUNK);
		__skb_queue_head_init(&frames);
		t = b67_rx_clock();
		n = b67_rx_episode(wl->rx, &frames, ask);
		b67_rx_time(wl->rx, B67_RXT_EPISODE, t, 1);
		b67_rx_deliver(wl, &frames, napi);
		b67_rx_time(wl->rx, B67_RXT_RUN, t, 1);
		done += n;
		if (!n || done >= budget || b67_rx_status_waits(wl->rx))
			break;
		if (n < ask && ++looks == 2)
			break;
		if (local_clock() - start >= B67_RX_POLL_US * NSEC_PER_USEC) {
			stop = true;
			break;
		}
	}
	WRITE_ONCE(wl->rx_polls, wl->rx_polls + 1);
	if (stop) {
		WRITE_ONCE(wl->rx_polls_stopped, wl->rx_polls_stopped + 1);
		return budget;
	}
	if (done >= budget) {
		WRITE_ONCE(wl->rx_polls_full, wl->rx_polls_full + 1);
		return budget;
	}
	if (napi_complete_done(napi, done)) {
		spin_lock_irq(&wl->irq_lock);
		if (wl->irq_on) {
			b67_rx_irq_mask(wl->rx, false);
			if (wl->chip->be) {
				wl->irq_held &= ~B67_IRQ_DMA;
				b67_irq_write_mask(wl);
			}
			if (b67_rx_status_waits(wl->rx))
				hrtimer_start(&wl->rx_repoll,
					      us_to_ktime(B67_RXB_REPOLL_US),
					      HRTIMER_MODE_REL);
		}
		spin_unlock_irq(&wl->irq_lock);
	}
	return done;
}

/* What the RX ring has, to mac80211 in order, while the RX NAPI is idle */
static void b67_rx_last(struct b67_wl *wl)
{
	struct sk_buff_head frames;
	unsigned int i, n;

	__skb_queue_head_init(&frames);
	for (i = 0; i < B67_RX_LAST_LOOKS; i++) {
		/* As in its poll */
		local_bh_disable();
		n = b67_rx_episode(wl->rx, &frames, B67_RX_POLL_CHUNK);
		b67_rx_deliver(wl, &frames, NULL);
		local_bh_enable();
		if (b67_rx_status_waits(wl->rx))
			udelay(B67_RXB_REPOLL_US);
		else if (n < B67_RX_POLL_CHUNK)
			break;
		cond_resched();
	}
}

/*
 * Whether @s's status before this one left mac80211 all that this one would
 * with ieee80211_tx_info. Of an acked data frame that is the jiffies of the
 * last ack and packet, no lost packets, and the TID's BAR sent if one waited:
 * nothing new after one of the same TID and jiffy. Every other status goes
 * whole: of a frame that failed, was filtered or got no block ack, that ends a
 * service period or was injected, and of a station of no AP (a mesh's metric, a
 * station interface's WMM AC and probes); and all while there is a monitor,
 * which gets them. With rx_lock held.
 */
static bool b67_tx_status_same(struct b67_wl *wl, struct b67_sta *s,
			       struct sk_buff *skb)
{
	const struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const u32 flags = IEEE80211_TX_STAT_ACK |
			  IEEE80211_TX_STAT_AMPDU_NO_BACK |
			  IEEE80211_TX_STATUS_EOSP | IEEE80211_TX_CTL_INJECTED;
	struct ieee80211_hdr *hdr = (void *)skb->data;
	unsigned long now = jiffies;
	u8 tid = IEEE80211_NUM_TIDS;
	bool same;

	if (s->client && (info->flags & flags) == IEEE80211_TX_STAT_ACK &&
	    ieee80211_is_data_qos(hdr->frame_control) &&
	    ieee80211_is_data_present(hdr->frame_control))
		tid = ieee80211_get_tid(hdr);
	same = tid < IEEE80211_NUM_TIDS && tid == s->acked_tid &&
	       now == s->acked_at &&
	       !(wl->hw->conf.flags & IEEE80211_CONF_MONITOR);
	s->acked_tid = tid;
	s->acked_at = now;
	return same;
}

/*
 * The last rate of a frame, if its status has one, is in the driver's data, and
 * so are the slot and generation of its station, by which it is looked up, in
 * the RCU read section of the delivery (b67_tx_cb_sta()). As mt76's, the
 * status has its rate as rate_info alone: none of ieee80211_tx_rate, whose
 * tries mac80211 would count, is reported, and the station's tries are the
 * driver's (b67_op_sta_statistics()). One that says nothing new goes without
 * ieee80211_tx_info, as mt76's: mac80211 takes its rate, its time for AQL and
 * who waits for it. The frames to free go on @freed. With rx_lock held.
 */
static void b67_tx_deliver_one(struct b67_wl *wl, struct sk_buff *skb,
			       struct list_head *freed)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct b67_tx_cb cb = *b67_tx_cb(info);
	struct ieee80211_rate_status rate;
	struct ieee80211_tx_status status = {
		.info = info,
		.skb = skb,
		.sta = b67_tx_cb_sta(wl->tx, &cb),
		.free_list = freed,
	};

	memset(b67_tx_cb(info), 0, sizeof(cb));
	info->status.rates[0].idx = -1;
	if (cb.flags || cb.legacy) {
		rate = (struct ieee80211_rate_status) {
			.rate_idx = {
				.flags = cb.flags,
				.legacy = cb.legacy,
				.mcs = cb.mcs,
				.nss = cb.nss,
				.bw = cb.bw,
				.he_gi = cb.he_gi,
				.eht_gi = cb.he_gi,
			},
		};
		status.rates = &rate;
		status.n_rates = 1;
	}
	if (b67_mgd_pm(wl))
		b67_mgd_ps_status(wl, skb);
	if (status.sta &&
	    b67_tx_status_same(wl, b67_sta_priv(status.sta), skb))
		status.info = NULL;
	ieee80211_tx_status_ext(wl->hw, &status);
}

/* In the TX poll, of the TX_OK at @at; in the interrupt thread, @at 0 */
void b67_tx_deliver(struct b67_wl *wl, struct sk_buff_head *done, u64 at)
{
	struct sk_buff *skb, *tmp;
	LIST_HEAD(freed);
	unsigned int i;

	local_bh_disable();
	rcu_read_lock();
	while (!skb_queue_empty(done)) {
		if (!wl->started) {
			ieee80211_purge_tx_queue(wl->hw, done);
			break;
		}
		spin_lock(&wl->rx_lock);
		for (i = 0; i < B67_RX_LOCK_FRAMES; i++) {
			skb = __skb_dequeue(done);
			if (!skb)
				break;
			b67_tx_deliver_one(wl, skb, &freed);
		}
		spin_unlock(&wl->rx_lock);
	}
	rcu_read_unlock();
	/* In the thread too, with bottom halves off as in a poll */
	list_for_each_entry_safe(skb, tmp, &freed, list) {
		skb_list_del_init(skb);
		napi_consume_skb(skb, 1);
	}
	b67_tx_pull_all(wl, at);
	local_bh_enable();
}

/*
 * Whether the PMQ's word may name a station that dozes: it has frames in
 * flight, and none that answers its PS-Poll or trigger (b67_tx_slot_ps()).
 * Those are to go out while it dozes, and the MAC sends to a station that
 * dozes as long as the word does not name it (ap.md 5.5 [I]). Its other
 * frames go with them meanwhile, to a station that is awake for them; once
 * the answers are back, the word names it again for those that are left.
 */
static bool b67_pmq_names(struct b67_wl *wl, unsigned int slot)
{
	return b67_tx_slot_pending(wl->tx, slot) &&
	       !b67_tx_slot_ps(wl->tx, slot);
}

/* The first slot of a station that dozes that the word may name; B67_STAS */
static unsigned int b67_pmq_slot(struct b67_wl *wl)
{
	unsigned int slot;

	for_each_set_bit(slot, wl->ap.dozing, B67_STAS)
		if (b67_pmq_names(wl, slot))
			break;
	return slot;
}

/*
 * Once the PMQ's entry for a station that dozes is read, the microcode would
 * send the frames that are in the queues: it gets the station's address, until
 * they have come back. It has place for more, but one at a time is what the
 * stock driver does.
 */
static void b67_pmq_update(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	unsigned int slot = b67_pmq_slot(wl);
	u32 lo = 0, hi = 0;

	if (slot >= B67_STAS) {
		if (ap->suppressed < 0)
			return;
		ap->suppressed = -1;
	} else {
		if (ap->suppressed == slot)
			return;
		ap->suppressed = slot;
		ap->suppressions++;
		lo = get_unaligned_le32(&ap->sta_addr[slot][0]);
		hi = get_unaligned_le16(&ap->sta_addr[slot][4]) |
		     B67_PMQ_STA_ON << 16;
	}
	b67_shm_write32(wl, B67_SHM_PMQ_STA, 0, lo);
	b67_shm_write32(wl, B67_SHM_PMQ_STA, 1, hi);
}

/*
 * Without the mutex: whether b67_pmq_update() would write the word, as frames
 * of a station that dozes came back. The thread looks again under it.
 */
static bool b67_pmq_due(struct b67_wl *wl)
{
	const struct b67_ap *ap = &wl->ap;
	int suppressed = READ_ONCE(ap->suppressed);
	unsigned int slot;

	if (!READ_ONCE(ap->on))
		return false;
	slot = b67_pmq_slot(wl);
	if (slot < B67_STAS)
		return (int)slot != suppressed;
	return suppressed >= 0;
}

/* In the interrupt thread, after frames have come back */
void b67_ap_suppress(struct b67_wl *wl)
{
	if (!READ_ONCE(wl->ap.on))
		return;
	mutex_lock(&wl->mutex);
	if (wl->ap.on)
		b67_pmq_update(wl);
	mutex_unlock(&wl->mutex);
}

/*
 * A peer's address is in one AMT row at a time. The same client in two of our
 * BSSes, as in an FT roam or any move between them, has a slot in each until
 * hostapd takes it out of the old one; which of two rows of an address the
 * receive side takes, and so whose key decrypts, is not known (sta-mode.md row
 * 14 [U]). The row is of the slot that associated last (b67_row_take()), or of
 * the first one. With the mutex held: the slot of the address's row, or -1.
 */
static int b67_row_find(const struct b67_ap *ap, const u8 *addr)
{
	unsigned int slot;

	for_each_set_bit(slot, ap->rows, B67_STAS)
		if (ether_addr_equal(ap->sta_addr[slot], addr))
			return slot;
	return -1;
}

/* The row of @slot's address, with the key flag, as b67_key_sta() writes it */
static void b67_row_write(struct b67_wl *wl, u8 slot)
{
	b67_amt_write(wl, slot, NULL, 0);
	b67_amt_write(wl, slot, wl->ap.sta_addr[slot], B67_AMT_F_KEY);
}

/*
 * A station that associates, before the response: the row of its address is
 * its own from now on, so that the frames of the client with its key, which
 * may be in place before (FT), are decrypted with it. The row of the other
 * slot goes first, so that no two rows have the address.
 */
static void b67_row_take(struct b67_wl *wl, u8 slot)
{
	struct b67_ap *ap = &wl->ap;
	int was;

	if (test_bit(slot, ap->rows))
		return;
	was = b67_row_find(ap, ap->sta_addr[slot]);
	if (was >= 0) {
		__clear_bit(was, ap->rows);
		b67_amt_write(wl, was, NULL, 0);
	}
	__set_bit(slot, ap->rows);
	b67_row_write(wl, slot);
	ap->rows_moved++;
}

/*
 * A slot with the row of its address leaves: the row goes to another slot of
 * the address if there is one, the one that associated last. With the mutex
 * held, the leaving one's row cleared.
 */
static void b67_row_leave(struct b67_wl *wl, u8 slot)
{
	struct b67_ap *ap = &wl->ap;
	const struct b67_sta *s;
	unsigned int i;
	int next = -1;

	if (!__test_and_clear_bit(slot, ap->rows))
		return;
	for_each_set_bit(i, ap->slots, B67_STAS) {
		if (i == slot ||
		    !ether_addr_equal(ap->sta_addr[i], ap->sta_addr[slot]))
			continue;
		s = ap->sta[i];
		if (next < 0 || (s && (!ap->sta[next] ||
				       s->assoc > ap->sta[next]->assoc)))
			next = i;
	}
	if (next < 0)
		return;
	__set_bit(next, ap->rows);
	if (wl->up)
		b67_row_write(wl, next);
	ap->rows_moved++;
}

/*
 * The PMQ's status, and if B67_PMQ_NOT_EMPTY is in it, its first entry popped,
 * of the address in @addr. On the 802.11be cores the reads take the entry, and
 * one write follows the last of them, then a look at what came meanwhile [T
 * run of 1223-1818, wl1 #1058443-1058450].
 */
static u32 b67_pmq_pop(struct b67_wl *wl, u8 *addr)
{
	u32 pmq = b67_read32(wl, B67_MMIO_PS_STATUS);

	if (!(pmq & B67_PMQ_NOT_EMPTY) && wl->ap.pmq_taken) {
		wl->ap.pmq_taken = false;
		b67_write16(wl, B67_MMIO_PS_STATUS, B67_PMQ_POP);
		pmq = b67_read32(wl, B67_MMIO_PS_STATUS);
	}
	if (!(pmq & B67_PMQ_NOT_EMPTY))
		return pmq;
	put_unaligned_le32(b67_read32(wl, B67_MMIO_PMQ_ADDR_LOW), &addr[0]);
	put_unaligned_le16(b67_read32(wl, B67_MMIO_PMQ_ADDR_HIGH) & 0xFFFF,
			   &addr[4]);
	if (wl->chip->be)
		wl->ap.pmq_taken = true;
	else
		b67_write16(wl, B67_MMIO_PS_STATUS, B67_PMQ_POP);
	return pmq;
}

/*
 * At the up, with the tables cleared: the entries that the PMQ has from
 * before are popped as b67_ap_pmq() pops them (ap.md 5.5 [M]). Whether a
 * down and the core's reset empty it is [needs hw fact]: in a radio's up
 * after an AP, a station interface had the PMQ interrupt pending, which it
 * did not have in the first up of a load (STA.md 5). The log has the count.
 */
static void b67_pmq_drain(struct b67_wl *wl)
{
	u8 addr[ETH_ALEN] __aligned(2);
	u32 pmq, first = 0;
	unsigned int i;

	wl->ap.pmq_taken = false;
	wl->ap.pmq_alone = 0;
	wl->ap.pmq_alone_head = 0;
	for (i = 0; i < B67_PMQ_MAX; i++) {
		pmq = b67_pmq_pop(wl, addr);
		if (!(pmq & B67_PMQ_NOT_EMPTY))
			break;
		if (!i)
			first = pmq;
	}
	if (i)
		dev_info(&wl->core->dev, "PMQ: %u%s entries from before the up popped, the first 0x%08x\n",
			 i, i == B67_PMQ_MAX ? " or more" : "", first);
}

/* An entry while no BSS runs: DISCARD_PMQ is set then (b67_bss_end()) */
static void b67_pmq_alone(struct b67_wl *wl, u32 pmq)
{
	struct b67_ap *ap = &wl->ap;

	if (!ap->pmq_alone++)
		dev_info(&wl->core->dev, "PMQ: the first entry without a BSS since the up, 0x%08x\n",
			 pmq);
	ap->pmq_alone_head = pmq;
}

/*
 * In the interrupt thread, first in its pass: the RX poll may give mac80211
 * the frames that told of it before or after, and mac80211 has the power save
 * from those. The interrupt is on from the up, BSS or not, as the
 * stock driver's is from the start (ap.md 5.5 [M], T1), and every entry is
 * popped; without a BSS it is only counted. [I] (STA.md 5.8) Such entries are
 * not only power save: on our hardware they come with the failed A-MPDUs of a
 * session, an AP or not (head 0x00200008, bit 21: a kind no capture has, [U]).
 * An AP pops them as "other" ones and its reposted frames go out; a station
 * interface, whose PMQ interrupt was off, left one unpopped, and from then on
 * every frame came back not tried (reason 8), those to the AP on 0x23 too,
 * until the down. That the pop is what ends it is the inference.
 */
void b67_ap_pmq(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	u8 addr[ETH_ALEN] __aligned(2);
	unsigned int i;
	int slot;
	u32 pmq;

	mutex_lock(&wl->mutex);
	for (i = 0; i < B67_PMQ_MAX; i++) {
		pmq = b67_pmq_pop(wl, addr);
		if (!(pmq & B67_PMQ_NOT_EMPTY))
			break;
		if (!ap->on) {
			b67_pmq_alone(wl, pmq);
			continue;
		}
		/* Of the client's frames: the slot of its row */
		slot = b67_row_find(ap, addr);
		/*
		 * Not of a peer of the station interface in AP+STA: mac80211
		 * keeps the power save of an AP's stations alone (rx.c), and
		 * frames for one that dozed here would wait for it to know.
		 * A TDLS peer dozes on the direct link with peer U-APSD or
		 * peer PSM alone, which b67 has neither of.
		 */
		if (slot >= 0 && ap->sta[slot] && ap->sta[slot]->mgd)
			slot = -1;
		if (wl->twt && slot >= 0)
			b67_twt_pmq(wl, slot);
		if (pmq & B67_PMQ_ON) {
			ap->pmq_on++;
			if (slot >= 0) {
				if (!__test_and_set_bit(slot, ap->dozing))
					ap->doze_at[slot] = jiffies;
				WRITE_ONCE(ap->dozes[slot],
					   ap->dozes[slot] + 1);
				ap->again[slot] = 0;
			}
		} else if (pmq & B67_PMQ_OFF) {
			ap->pmq_off++;
			if (slot >= 0)
				__clear_bit(slot, ap->dozing);
		} else {
			ap->pmq_other++;
		}
	}
	if (ap->on)
		b67_pmq_update(wl);
	mutex_unlock(&wl->mutex);
}

/*
 * Whether the held frames of a station that dozes wait here for its wake
 * (b67_tx_doze()). Not of one that asks for its frames one by one, with
 * PS-Polls or by U-APSD, for which mac80211 has them.
 */
static bool b67_doze_keeps(const struct b67_sta *s)
{
	return s->client && !READ_ONCE(s->polls) && !s->twt &&
	       !b67_sta_to_sta(s)->uapsd_queues;
}

/* mac80211 sets the station's TIM bit for the TIDs of its frames that wait here */
static void b67_doze_tids(struct b67_sta *s, unsigned long tids, bool waits)
{
	unsigned int tid;

	for_each_set_bit(tid, &tids, IEEE80211_NUM_TIDS)
		ieee80211_sta_set_buffered(b67_sta_to_sta(s), tid, waits);
}

/* The held frames of one that dozes, which b67_doze_keeps() is true of */
static void b67_doze_keep(struct b67_wl *wl, struct b67_sta *s,
			  struct sk_buff_head *done)
{
	unsigned long tids;

	if (s->doze_tids &&
	    time_after(jiffies, s->doze_since +
				msecs_to_jiffies(B67_DOZE_KEEP_MS))) {
		b67_tx_drop(wl->tx, s->slot);
		b67_doze_tids(s, s->doze_tids, false);
		s->doze_tids = 0;
		return;
	}
	tids = b67_tx_doze(wl->tx, s, done);
	if (tids && !s->doze_tids)
		s->doze_since = jiffies;
	s->doze_tids |= tids;
	/* A wake may have been so short that this did not see it */
	if (!READ_ONCE(s->doze_told)) {
		WRITE_ONCE(s->doze_told, true);
		tids = s->doze_tids;
	}
	b67_doze_tids(s, tids, true);
}

/*
 * In the interrupt thread, after the TX poll's statuses, which kick it. The
 * suppressed frames of a station that is awake are posted again, as the stock
 * driver does, those that were not tried, and those that failed in a block ack
 * session. Those of one that dozes wait for its wake if they are of such a
 * session (b67_doze_keeps()); the others are for mac80211 to buffer, but not
 * before it knows: it would send them again at once, then drop them. If it does
 * not for B67_DOZE_MS, as it did not get the frame with PM 1 or leaves out such a
 * one (of a fragment), the station is awake here too. Returns whether the count
 * of the held ones changed, as those that left them do; the TX statuses that
 * run at once may add some.
 */
bool b67_ap_held(struct b67_wl *wl, struct sk_buff_head *done)
{
	unsigned int held = b67_tx_held(wl->tx);
	struct b67_ap *ap = &wl->ap;
	unsigned int slot, times;
	struct b67_sta *s;
	bool dozing;

	if (!held)
		return false;
	mutex_lock(&wl->mutex);
	for (slot = 0; slot < B67_STAS; slot++) {
		/* Not the locks of a slot that has none */
		if (!b67_tx_slot_held(wl->tx, slot))
			continue;
		s = ap->sta[slot];
		dozing = test_bit(slot, ap->dozing);
		if (dozing && s && !READ_ONCE(s->ps) &&
		    time_after(jiffies, ap->doze_at[slot] +
					msecs_to_jiffies(B67_DOZE_MS))) {
			__clear_bit(slot, ap->dozing);
			b67_pmq_update(wl);
			dozing = false;
		}
		if (time_after(jiffies, ap->again_at[slot] +
					msecs_to_jiffies(B67_AGAIN_MS)))
			ap->again[slot] = 0;
		if (s && dozing && READ_ONCE(s->ps) && b67_doze_keeps(s)) {
			b67_doze_keep(wl, s, done);
			continue;
		}
		if (s && s->doze_tids) {
			b67_doze_tids(s, s->doze_tids, false);
			s->doze_tids = 0;
		}
		if (!s) {
			b67_tx_drop(wl->tx, slot);
		} else if (!dozing && (s->twt || READ_ONCE(s->twt_gated))) {
			/* For its next TWT service period (twt.c) */
			continue;
		} else if (!dozing && ap->again[slot] < B67_AGAIN_MAX) {
			times = b67_tx_again(wl->tx, s);
			if (times) {
				ap->again[slot] = max_t(u8, ap->again[slot],
							times);
				ap->again_at[slot] = jiffies;
			}
		} else if (!dozing || READ_ONCE(s->ps)) {
			b67_tx_filtered(wl->tx, slot, done);
		}
	}
	mutex_unlock(&wl->mutex);
	return b67_tx_held(wl->tx) != held;
}

/* With the IRQ lock held: a time from an interrupt at @at, in ns, to @t */
static void b67_lat_add(struct b67_lat *l, u64 at, u64 t)
{
	u32 us = t > at ? min_t(u64, div_u64(t - at, NSEC_PER_USEC),
				U32_MAX) : 0;

	l->n++;
	l->us += us;
	l->max = max(l->max, us);
	l->hist[us < 100 ? 0 : us < 1000 ? 1 : us < 3000 ? 2 : 3]++;
}

/*
 * After TX statuses: whether the thread is to look at the frames that came
 * back, the held ones but those that wait for a wake, or at the PMQ's word.
 * Read without the mutex, under which the thread looks again.
 */
static bool b67_tx_returned(struct b67_wl *wl)
{
	return b67_tx_came_back(wl->tx) || b67_pmq_due(wl);
}

/*
 * The TX NAPI's poll: at most @budget TX statuses, then their frames to
 * mac80211 and the pull of what they made room for, inline (TX-COST.md 7).
 * The thread is kicked for the frames held back, and while a beacon write
 * waits (due). Then it completes and unmasks TX_OK, which a status that came
 * meanwhile latched.
 */
static int b67_tx_poll(struct napi_struct *napi, int budget)
{
	struct b67_wl *wl = container_of(napi, struct b67_wl, tx_napi);
	struct sk_buff_head done;
	u32 kick = 0;
	bool left;
	u64 at;

	spin_lock_irq(&wl->irq_lock);
	at = wl->tx_irq_at;
	/* The first poll of an interrupt: its wait, for the FIFO's depth */
	if (wl->tx_irq_new)
		b67_lat_add(&wl->tx_lat, at, ktime_get_mono_fast_ns());
	wl->tx_irq_new = false;
	spin_unlock_irq(&wl->irq_lock);
	__skb_queue_head_init(&done);
	left = b67_tx_status(wl->tx, &done, budget);
	b67_tx_deliver(wl, &done, at);
	if (b67_tx_returned(wl))
		kick |= B67_CTL_HELD;
	/* Or a start waits for some of them, as one may be the last */
	if (!bitmap_empty(wl->ap.agg_waiting, B67_STAS))
		kick |= B67_CTL_AGG;
	/*
	 * A pass while a write waits for the templates, as each TX_OK had one
	 * in the thread: the timer's may come late (b67_free_timer())
	 */
	if (READ_ONCE(wl->ap.due))
		kick |= B67_CTL_DUE;
	if (kick)
		b67_ctl_kick(wl, kick);
	/* Kept slots are freed as their frames finish */
	b67_ap_jobs(wl);
	/* As the frames of the users drain */
	b67_ap_ofdma(wl);
	WRITE_ONCE(wl->tx_polls, wl->tx_polls + 1);
	if (left) {
		WRITE_ONCE(wl->tx_polls_full, wl->tx_polls_full + 1);
		return budget;
	}
	if (napi_complete_done(napi, 0)) {
		spin_lock_irq(&wl->irq_lock);
		if (!wl->chip->be) {
			wl->irq_held &= ~B67_IRQ_TX_OK;
			b67_irq_write_mask(wl);
		} else if (wl->irq_on) {
			b67_txs_irq_mask(wl, false);
		}
		spin_unlock_irq(&wl->irq_lock);
	}
	return 0;
}

static void b67_sta_clear(struct b67_wl *wl, u8 slot)
{
	__clear_bit(slot, wl->ap.slots);
	__clear_bit(slot, wl->ap.dozing);
	wl->ap.sta[slot] = NULL;
	if (wl->up)
		b67_amt_write(wl, slot, NULL, 0);
	b67_row_leave(wl, slot);
	if (wl->up)
		b67_pmq_update(wl);
}

/*
 * The A-MSDUs that mac80211 may build for the station, of as many MSDUs as the
 * stock driver's on its link; with the mutex held. Only in a session whose
 * agreement takes them: so they go out in A-MPDUs at the station's rates, not
 * alone at the fixed rate. None to a station of HT alone, as the stock driver,
 * nor to one whose A-MPDUs end at 8 KB: an A-MSDU can be longer than that, and
 * MSDUs of 1500 bytes fill it better alone, five to four in A-MSDUs. No longer
 * than the station takes, nor than the first rate sends in 400 us, as mac80211
 * asks rate control of a driver for.
 */
static void b67_sta_amsdu(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct ieee80211_sta_aggregates *agg = &sta->deflink.agg;
	struct b67_sta *s = b67_sta_priv(sta);
	unsigned int slack = B67_AMSDU_OVER + s->mic + FCS_LEN;
	unsigned int max = 0, rate = 0, tid, len;
	u8 bw = b67_sta_bw(wl, s);
	u16 longest = 0;
	u8 msdus;

	if (!b67_amsdu_tx(wl))
		return;
	if (s->rates && s->format >= B67_FORMAT_VHT &&
	    b67_sta_ampdu_log(s) > IEEE80211_HT_MAX_AMPDU_FACTOR) {
		/* The station's own, as mac80211 sets no more than the AP's */
		if (modparam_ax_amsdu_peer && s->vht_mpdu &&
		    sta->deflink.vht_cap.vht_supported)
			WRITE_ONCE(agg->max_amsdu_len, s->vht_mpdu);
		max = agg->max_amsdu_len;
		/*
		 * No longer than 4095 bytes, the longest MPDU of an A-MPDU of
		 * HT and of a legacy rate, unless all rates that its record
		 * may get are of VHT or HE. On 2.4 GHz the last one is CCK,
		 * and at 40 and 80 MHz a VHT station may have HT's.
		 */
		if (!s->rc.all_vht)
			max = min(max, IEEE80211_MAX_MPDU_LEN_HT_BA);
		rate = b67_rc_bytes(b67_rc_first(&s->rc), B67_AMSDU_US);
	}
	/* 0 is no limit */
	WRITE_ONCE(agg->max_rc_amsdu_len, clamp(rate, 1, U16_MAX));
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		len = 1;
		msdus = 1;
		if (max > slack && test_bit(tid, &s->agg.amsdu) &&
		    BIT(tid) & B67_AMSDU_TIDS) {
			len = max - slack;
			longest = min(len, rate) + B67_AMSDU_OVER;
			msdus = B67_AMSDU_MSDUS;
			if (bw >= IEEE80211_STA_RX_BW_80)
				msdus = BIT(tid) & B67_AMSDU_BK ?
					B67_AMSDU_MSDUS_80_BK :
					B67_AMSDU_MSDUS_80;
		}
		WRITE_ONCE(agg->max_tid_amsdu_len[tid], len);
		WRITE_ONCE(s->agg.msdus[tid], msdus);
	}
	WRITE_ONCE(s->agg.amsdu_len, longest);
}

/*
 * Whether an MSDU may join an A-MSDU of mac80211, of QoS data: so far as the
 * station has them of the TID, a number and not a length, as small MSDUs are
 * held to it too. Two are within any station's number, which is looked up only
 * for more.
 */
static bool b67_op_can_aggregate_in_amsdu(struct ieee80211_hw *hw,
					  struct sk_buff *head,
					  struct sk_buff *skb)
{
	struct ieee80211_vif *vif = IEEE80211_SKB_CB(head)->control.vif;
	struct ieee80211_hdr *hdr = (void *)head->data;
	struct ieee80211_sta *sta;
	struct b67_sta *s;
	struct sk_buff *frag;
	unsigned int n = 2;
	bool ok = false;

	skb_walk_frags(head, frag)
		n++;
	if (n <= B67_AMSDU_MSDUS)
		return true;
	rcu_read_lock();
	sta = ieee80211_find_sta(vif, hdr->addr1);
	if (sta) {
		s = b67_sta_priv(sta);
		ok = n <= READ_ONCE(s->agg.msdus[ieee80211_get_tid(hdr)]);
	}
	rcu_read_unlock();
	return ok;
}

/* What a station is to us, for the log */
static const char *b67_sta_kind(const struct b67_sta *s)
{
	if (s->tdls)
		return "TDLS peer";
	return s->mgd ? "AP" : "station";
}

/*
 * In a station's link record: the BSS index, with B67_LINK_BSS_MBSS if it
 * is not of the BSS with the own address's set (b67_bss_slot()), as under the
 * stock driver. On the 802.11be cores the same: with it the RTS and the block
 * acks to a station of the second BSS came from that BSS's address [hw]. The
 * AP of the station interface has that of the fixed-rate slot without a BSS
 * (records.md 5 [M]): the interface has no BSS index of its own, and what the
 * AP's record wants is not known (sta-mode.md row 10 [U], S-4). So has a TDLS
 * peer [I]. On the 802.11be cores it is that of the interface's address, as a
 * BSS's.
 */
static u8 b67_sta_bss(const struct b67_wl *wl,
		      const struct b67_sta *s)
{
	if (s->mgd && wl->chip->be)
		return b67_bss_idx(wl->mgd.vif->addr) |
		       (wl->mgd.own ? 0 : B67_LINK_BSS_MBSS);
	if (s->mgd)
		return b67_txrec_idle_bss(wl->txrec);
	if (s->bss->slot != B67_TXH_SLOT_SELF)
		return B67_LINK_BSS_MBSS | s->bss->idx;
	return s->bss->idx;
}

/*
 * The key word of a station's link record without a key of its own. The AP of
 * the station interface has none: as that of a client of an open BSS (ap.md
 * 5.1 [M]), as its group key is not in the hardware (b67_key_set()). Nor has a
 * TDLS peer, whose link has its pairwise key alone.
 */
static u16 b67_sta_bss_key(const struct b67_wl *wl,
			   const struct b67_sta *s)
{
	return s->mgd ? 0 : s->bss->key;
}

/*
 * The AID in a station's link record (ap.md 5.1 [M], as an AP): of the AP of
 * the station interface the own one, as in the stock driver's record of its AP
 * from the association response on (sta-mode.md 6.3.3 [M]); mac80211 has it
 * before the AP's association. A TDLS peer has its own AID in the BSS, as the
 * supplicant has it from the setup, as an AP's record of a client has the
 * client's [I]: no two records with the own one.
 */
u16 b67_sta_aid(const struct b67_wl *wl, const struct ieee80211_sta *sta)
{
	const struct b67_sta *s = b67_sta_priv(sta);

	return s->mgd && !s->tdls ? wl->mgd.vif->cfg.aid : sta->aid;
}

/*
 * The mean signal of the weakest station of the APs in dBm, of those that sent
 * data; 0 without one, and on the 802.11ax cores. With the mutex held.
 */
int b67_stas_weakest_signal(struct b67_wl *wl)
{
	int signal, weakest = 0;
	unsigned int slot;

	lockdep_assert_held(&wl->mutex);
	for_each_set_bit(slot, wl->ap.slots, B67_STAS) {
		if (!wl->ap.sta[slot] || wl->ap.sta[slot]->mgd)
			continue;
		signal = b67_rx_sta_signal(wl->rx, slot);
		weakest = min(weakest, signal);
	}
	return weakest;
}

/*
 * A station that authenticates, before the response. One of another BSS has a
 * slot as one of the first. The AP of the station interface, before the
 * authentication, has one as a client of an AP has: which slot and AMT
 * attribute the stock driver gives it is not known (sta-mode.md row 10 [U],
 * S-4), but on the 802.11be cores the same as a client's: slot 0 there
 * [T of 2026-12-24 wl1 #5598279, L]. So has a TDLS peer of the interface
 * (ax_tdls), which the supplicant adds at its setup, the AP's slot taken: its
 * frames come with its address in A2, as a client's to an AP, and those to it
 * have its slot [I].
 */
static int b67_sta_add(struct b67_wl *wl, struct ieee80211_vif *vif,
		       struct ieee80211_sta *sta)
{
	bool mgd = vif->type == NL80211_IFTYPE_STATION;
	struct b67_bss *bss = mgd ? NULL : b67_vif_bss(vif);
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_ap *ap = &wl->ap;
	DECLARE_BITMAP(taken, B67_STAS);
	struct b67_link link = {};
	unsigned int slot;
	int err;

	mutex_lock(&wl->mutex);
	err = -ENETDOWN;
	if (!wl->tuned || (mgd ? vif != wl->mgd.vif :
				 !ap->on || (bss != ap->first && !bss->on)))
		goto out;
	err = -ENOSPC;
	bitmap_or(taken, ap->slots, ap->kept, B67_STAS);
	slot = find_first_zero_bit(taken, B67_STAS);
	if (slot >= B67_STAS)
		goto out;
	s->bss = bss;
	s->mgd = mgd;
	s->tdls = sta->tdls;
	s->slot = slot;
	s->format = B67_FORMAT_OFDM;
	s->key = 0;
	s->mic = IEEE80211_CCMP_MIC_LEN;
	s->rates = false;
	s->erp = 0;
	s->wds = false;
	s->rekeyed = false;
	s->key_next = NULL;
	b67_rx_sta_forget(wl->rx, slot);
	s->assoc = 0;
	s->dl_link = 0;
	s->dl_mark = false;
	memset(&s->ul, 0, sizeof(s->ul));
	s->ul_mcs = B67_UL_MCS_START;
	s->ul_rssi = B67_UL_RSSI_START;
	s->ul_trigs = 0;
	/* None: so its first record begins anew */
	s->ul_om = 0;
	s->ul_count = 0;
	s->ul_hold = 0;
	s->ul_restart = false;
	s->ul_back = false;
	memset(&s->agg, 0, sizeof(s->agg));
	s->agg.asked = jiffies;
	s->rc.stale = 0;
	s->rc.steer = false;
	spin_lock_init(&s->rc.lock);
	u64_stats_init(&s->rx_syncp);
	s->client = vif->type == NL80211_IFTYPE_AP;
	s->acked_tid = IEEE80211_NUM_TIDS;
	b67_sta_amsdu(wl, sta);
	b67_tx_join(wl->tx, s);
	ap->sta[slot] = s;
	ap->again[slot] = 0;
	/*
	 * One of mac80211's replay after a restart may doze: mac80211 keeps
	 * that and tells only of changes, so s->ps stays as it was (a new one
	 * has none set). The PMQ names it at the next of its frames, but not
	 * at one before this: if it woke there, its frames do not wait for
	 * B67_DOZE_MS once mac80211 knows.
	 */
	__assign_bit(slot, ap->dozing, s->ps);
	ap->doze_at[slot] = jiffies - msecs_to_jiffies(B67_DOZE_MS) - 1;
	ether_addr_copy(ap->sta_addr[slot], sta->addr);
	/* Not if another BSS has the client: its row, until it associates */
	if (b67_row_find(ap, sta->addr) < 0) {
		__set_bit(slot, ap->rows);
		b67_amt_write(wl, slot, NULL, 0);
		b67_amt_write(wl, slot, sta->addr, B67_AMT_F_VALID);
		b67_row_write(wl, slot);
	}
	__set_bit(slot, ap->slots);
	b67_shm_write16(wl, B67_SHM_SHARED, b67_shm_amt_info(wl, slot), 0);
	err = b67_mac_suspend(wl);
	if (!err) {
		b67_tx_reclaim(wl->tx);
		b67_txrec_slot(wl->txrec, slot);
		link.bss = b67_sta_bss(wl, s);
		link.aid = b67_sta_aid(wl, sta);
		link.ap = s->mgd && !s->tdls;
		link.key = b67_sta_bss_key(wl, s);
		err = b67_txrec_sta_link(wl->txrec, slot, &link, true,
					 false);
		if (!err)
			b67_tx_link_written(wl->tx, slot);
		b67_mac_resume(wl);
	}
	if (err) {
		b67_tx_leave(wl->tx, slot);
		b67_sta_clear(wl, slot);
	}
out:
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "no slot for a station (%d)\n", err);
	return err;
}

/*
 * Whether a station is the AP that may sound the interface as an SU
 * beamformee: an HE AP, with both TX and RX cores. Its record has word 10 as
 * the stock driver's, from the first copy after the association response on
 * (sta-mode.md 6.3.1 [M]): the first NDPA came 6 ms after that response at the
 * earliest. Whether the microcode needs the word to answer is not known [U].
 * Not a VHT AP, as no beamformee of VHT is announced, nor a TDLS peer.
 */
static bool b67_sta_sounds(const struct b67_wl *wl, const struct b67_sta *s)
{
	return s->mgd && !s->tdls && s->format == B67_FORMAT_HE &&
	       wl->ax.txchain == B67_PHY_AX_CORE_MASK &&
	       wl->ax.rxchain == B67_PHY_AX_CORE_MASK;
}

/*
 * For word 2 of the link record: the maximum length of the A-MPDUs, as a power
 * of two (rates-vht-he.md, w2 bits 20:16)
 */
static u32 b67_sta_agg(const struct b67_sta *s)
{
	return b67_sta_ampdu_log(s) << 16;
}

/*
 * The OM bits of a station's link record now: b67_sta_om()'s, but for a user
 * of DL OFDMA that its OM Control narrows to 20 MHz, whose record keeps those
 * that it has until it is none (b67_ofdma_narrow()), of a width never above
 * its record's: a move to a narrower BSS narrows them too (16.16.13 Q7 [M])
 */
static u16 b67_sta_link_om_now(struct b67_wl *wl, const struct b67_sta *s)
{
	u8 bw;

	if (!b67_ofdma_has(wl, s) || !b67_ofdma_narrow(wl, s))
		return b67_sta_om(wl, s);
	bw = min_t(u8, FIELD_GET(B67_OM_BW, s->link_om), b67_sta_bw(wl, s));
	return (s->link_om & ~B67_OM_BW) | FIELD_PREP(B67_OM_BW, bw);
}

/*
 * A station's link record as it is now. MOVED: the 48 bytes of a user of DL
 * OFDMA at the BSS's new bandwidth (b67_ofdma_relink()), in which only the
 * bandwidth changes: the limits stay those of the record there.
 */
static void b67_sta_link_now(struct b67_wl *wl, struct ieee80211_sta *sta,
			     bool part, bool moved, struct b67_link *link)
{
	const struct ieee80211_he_cap_elem *he =
		&sta->deflink.he_cap.he_cap_elem;
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	struct b67_sta *s = b67_sta_priv(sta);
	bool sounds = b67_sta_sounds(wl, s);

	*link = (struct b67_link){
		.bss = b67_sta_bss(wl, s),
		.aid = b67_sta_aid(wl, sta),
		.ap = s->mgd && !s->tdls,
		.key = s->key ?: b67_sta_bss_key(wl, s),
		.format = s->format,
		.sessions = s->agg.fields,
		.spacing = BIT(max(ht->ampdu_density,
				   IEEE80211_HT_MPDU_DENSITY_4) -
			       IEEE80211_HT_MPDU_DENSITY_4),
		.bw = b67_sta_bw(wl, s),
		.color = b67_sta_color(wl, s),
		.om = b67_sta_link_om_now(wl, s),
		/* The interface's AP is not beamformed: see b67_agg_steer() */
		.bfee = (!s->mgd || sounds) && b67_rc_bfee(sta, s->format),
		.bfer = sounds && he->phy_cap_info[3] &
				  IEEE80211_HE_PHY_CAP3_SU_BEAMFORMER,
		.dl_link = s->dl_link,
		.moved = moved,
		.twt = s->twt,
	};
	b67_txrec_link_caps(link, sta);
	if (wl->chip->be && link->bfee && (b67_rc_txbf(wl) || s->dl_link))
		b67_txrec_link_bf(link, sta, b67_rc_txbf(wl));
	memcpy(link->window, s->agg.window, sizeof(link->window));
	/* Before a session the limits of HT are by the rates too */
	link->low = moved ? s->agg.low :
		    (s->agg.on || s->format == B67_FORMAT_HT) &&
		    !b67_rc_fast(&s->rc);
	if (s->format > B67_FORMAT_HT ||
	    (s->format == B67_FORMAT_HT && part))
		link->agg = b67_sta_agg(s);
}

/*
 * The OM bits that a copy wrote into a station's link record, @om; with the
 * mutex held. Once the station sent an OM Control, after whichever copy had
 * them first: its rates begin anew for another bandwidth or other RX streams
 * alone (b67_rc_other(); ofdma-ul.md 15.2, rates-ax.md 6 [M]), and UL OFDMA
 * follows in the station jobs (b67_ul_om()), as after the stock driver's copy
 * (15.6 [M]). Returns whether the width changed.
 */
static bool b67_sta_link_om(struct b67_wl *wl, struct b67_sta *s, u16 om)
{
	u16 was = s->link_om;

	s->link_om = om;
	if (om == was || !(READ_ONCE(s->om) & B67_OM_SET))
		return false;
	b67_om_step(s, B67_OM_STEP_LINK);
	if (b67_rc_other(&s->rc, wl, b67_sta_to_sta(s))) {
		set_bit(B67_RC_STALE_CHECK, &s->rc.stale);
		b67_ap_rates_dirty(&wl->ap);
	}
	b67_ap_links_dirty(&wl->ap);
	return (om ^ was) & B67_OM_BW;
}

/* With the MAC suspended */
int __b67_sta_link(struct b67_wl *wl, struct ieee80211_sta *sta,
		   bool part, bool moved)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_link link;
	int err;

	b67_sta_link_now(wl, sta, part, moved, &link);
	err = b67_txrec_sta_link(wl->txrec, s->slot, &link, false, part);
	if (!err) {
		s->agg.low = link.low;
		s->agg.len = link.agg >> 16;
		b67_sta_link_om(wl, s, link.om);
		b67_tx_link_written(wl->tx, s->slot);
	}
	return err;
}

int b67_sta_link(struct b67_wl *wl, struct ieee80211_sta *sta, bool part)
{
	int err;

	err = b67_mac_suspend(wl);
	if (err)
		return err;
	err = __b67_sta_link(wl, sta, part, false);
	b67_mac_resume(wl);
	return err;
}

/*
 * The link record of a user of DL OFDMA, with the MAC suspended: 48 bytes,
 * and none while a frame of its slot is in flight, as the stock driver
 * copies no user's record then (ofdma-dl.md 16.16.13 Q7, Q8 [M]). The TX
 * lock is taken from the look at those to the end of the copy, so that no
 * frame is posted in between, as none was nor any status taken in the stock
 * driver's suspends that held a command (16.16.11 Q4 [M]). Returns 1 if the
 * record waits for the frames: the status that leaves the slot none queues
 * the station jobs again (__b67_tx_link_wait()).
 */
static int __b67_sta_link_user(struct b67_wl *wl, struct b67_sta *s)
{
	struct b67_link link;
	int err = 1;

	b67_sta_link_now(wl, b67_sta_to_sta(s), true, false, &link);
	b67_tx_lock(wl->tx);
	if (!__b67_tx_link_wait(wl->tx, s->slot))
		err = b67_txrec_sta_link(wl->txrec, s->slot, &link, false,
					 true);
	b67_tx_unlock(wl->tx);
	if (!err) {
		s->agg.low = link.low;
		s->agg.len = link.agg >> 16;
		b67_sta_link_om(wl, s, link.om);
	}
	return err;
}

/*
 * What a station's rate entries take of the ERP of its BSS (ax_erp,
 * ax_cckshort), on 2.4 GHz, as mac80211 has it: hostapd's for a BSS of ours,
 * which has the short preamble only while every station of it has it (the
 * Barker Preamble Mode [std]); that of the AP of the station interface, from
 * its beacons. A mesh point's as mac80211 leaves them. With the mutex held.
 */
#define B67_ERP_PROT		BIT(0)
#define B67_ERP_SHORT		BIT(1)

static u8 b67_sta_erp(const struct b67_wl *wl, const struct b67_sta *s)
{
	const struct ieee80211_vif *vif = s->mgd ? wl->mgd.vif : s->bss->vif;
	u8 erp = 0;

	if (!vif || !b67_band_2g(wl))
		return 0;
	if (b67_modparam_ax_erp && vif->bss_conf.use_cts_prot)
		erp |= B67_ERP_PROT;
	if (b67_modparam_ax_cckshort && vif->bss_conf.use_short_preamble)
		erp |= B67_ERP_SHORT;
	return erp;
}

/* The rate record, for the channel; with the mutex held */
static int b67_sta_record(struct b67_wl *wl, struct b67_sta *s)
{
	struct b67_rate rates[B67_STA_RATES];
	u8 erp = b67_sta_erp(wl, s);
	unsigned int i;
	int err;

	b67_rc_image(&s->rc, b67_txrec_sta_count(wl->txrec, s->slot),
		     rates);
	for (i = 0; i < B67_STA_RATES; i++) {
		rates[i].prot = erp & B67_ERP_PROT;
		rates[i].short_pre = erp & B67_ERP_SHORT;
	}
	err = b67_txrec_sta_rates(wl->txrec, s->slot, rates);
	if (!err)
		s->erp = erp;
	return err;
}

/* Before the association response */
static int b67_sta_assoc(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	const struct b67_rc *rc = &s->rc;
	const char *refusal;
	int err;

	mutex_lock(&wl->mutex);
	err = -ENETDOWN;
	if (!b67_peers_on(wl) || !wl->tuned)
		goto out;
	if (wl->twt)
		b67_twt_leave(wl, s, true);
	/* Not beamformed before its first ADDBA request */
	s->rc.steer = false;
	s->bw = b67_sta_rx_bw(s);
	b67_rc_init(&s->rc, wl, sta);
	s->format = b67_rc_format(sta);
	/* Of the AP of the station interface, mac80211's of its capabilities */
	s->vht_mpdu = s->mgd ? 0 : b67_ap_assoc_mpdu(&wl->ap, sta->addr);
	memset(&s->agg, 0, sizeof(s->agg));
	s->agg.asked = jiffies;
	/* The stock driver's order: with VHT the first one is sta_add()'s */
	err = 0;
	if (s->format != B67_FORMAT_VHT)
		err = b67_sta_link(wl, sta, false);
	if (!err)
		err = b67_sta_record(wl, s);
	if (!err)
		err = b67_sta_link(wl, sta, true);
	if (!err && s->format > B67_FORMAT_HT)
		err = b67_sta_record(wl, s);
	if (!err && s->format > B67_FORMAT_HT)
		err = b67_sta_link(wl, sta, false);
	if (err)
		goto out;
	b67_shm_txcores(wl);
	s->rates = true;
	b67_row_take(wl, s->slot);
	b67_tx_sta(wl->tx, s->slot, s);
	b67_sta_amsdu(wl, sta);
	/* Of DL OFDMA: the order of the users, once it is authorized */
	s->assoc = ++wl->ap.ofdma.assocs;
	if (wl->twt)
		b67_twt_assoc(wl, s);
	refusal = b67_agg_refusal(sta);
	dev_info(&wl->core->dev, "%s in slot %u, AID %u: rates %u, %u, %u, %u; %sA-MPDUs%s%s\n",
		 b67_sta_kind(s), s->slot, b67_sta_aid(wl, sta),
		 rc->r[rc->chain[0]].bitrate,
		 rc->r[rc->chain[1]].bitrate, rc->r[rc->chain[2]].bitrate,
		 rc->r[rc->chain[3]].bitrate, refusal ? "no " : "",
		 refusal ? ": " : "", refusal ?: "");
out:
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "no records for the station in slot %u (%d)\n",
			s->slot, err);
	return err;
}

/* A station's rates anew, with the mutex held */
int b67_sta_rates(struct b67_wl *wl, struct b67_sta *s)
{
	b67_rc_init(&s->rc, wl, b67_sta_to_sta(s));
	return b67_sta_record(wl, s);
}

/*
 * Those of all stations, or of the ones that MASK is of, with the mutex held.
 * The limits that go with them follow in jobs_work, as the MAC may be
 * suspended here.
 */
static int b67_stas_rates_of(struct b67_wl *wl, const struct b67_rc_mask *mask)
{
	struct b67_sta *s;
	unsigned int slot;
	int err = 0;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || (mask && b67_sta_mask(wl, s) != mask))
			continue;
		err = b67_sta_rates(wl, s);
		if (err)
			break;
	}
	b67_ap_rates_dirty(&wl->ap);
	return err;
}

int b67_stas_rates(struct b67_wl *wl)
{
	return b67_stas_rates_of(wl, NULL);
}

/*
 * The records of all stations again, of the power that their entries take
 * from the setting, with the mutex held. Their rates stay, and so does the
 * rate control with its counts: the stock driver's next record of a station
 * after a change of the power has the same rates, its count one more, and the
 * counts of the statuses run on; it begins anew only at a change of the
 * chains or a new association (rates-vht-he.md 10.7). It writes that record at
 * the station's next frame; here they are written at once, in the change.
 * At a level that went up (UP), the faster rates are tried again at once
 * (b67_rc_power_up()).
 */
static int b67_stas_power(struct b67_wl *wl, bool up)
{
	struct b67_sta *s;
	unsigned int slot;
	int err = 0;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates)
			continue;
		if (up)
			b67_rc_power_up(&s->rc);
		err = b67_sta_record(wl, s);
		if (err)
			break;
	}
	return err;
}

/*
 * The records of the stations whose BSS has another ERP, as their entries take
 * it (b67_sta_erp()), with the mutex held: at once, with the MAC on, as every
 * rate copy, their rates and the rate control kept, as at a change of the
 * power. Stock's change of the protection wrote no SHM word or register: only
 * its entries took it (mac/ap.md 12.3 [M]). With neither ax_erp nor
 * ax_cckshort, none.
 */
void b67_stas_erp(struct b67_wl *wl)
{
	struct b67_sta *s;
	unsigned int slot;
	int err;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || b67_sta_erp(wl, s) == s->erp)
			continue;
		err = b67_sta_record(wl, s);
		if (err)
			dev_err(&wl->core->dev, "no new ERP for the station in slot %u (%d)\n",
				slot, err);
	}
}

/* After the PHY's tables of the power, of a level that went UP or not */
static int b67_power_records(struct b67_wl *wl, bool up)
{
	int err = 0;

	if (b67_tx_enabled())
		err = b67_txrec_load_rate(wl->txrec);
	if (!err)
		err = b67_stas_power(wl, up);
	b67_ap_power(wl);
	return err;
}

/*
 * A level below the least target waits for the loop's index there (mac/tx.md
 * 11.1.9 PW10): b67's index was there within 0.5 s, stock's at each first
 * read, 2.9 s or more after the change. Read every B67_POWER_POLL_MS, at most
 * B67_POWER_POLLS times: the level's tables come then, also if the index
 * held, as stock's would.
 */
#define B67_POWER_POLL_MS	100
#define B67_POWER_POLLS		30

static void b67_power_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(to_delayed_work(work), struct b67_wl,
					 power_work);
	u16 loop[B67_PHY_AX_CORES];
	unsigned int idx[2];
	int err = 0, power;
	bool settled;

	mutex_lock(&wl->mutex);
	power = wl->power;
	/* A later change, a switch or the down had the level */
	if (!wl->power_polls || !b67_home(wl))
		goto out;
	err = b67_mac_suspend(wl);
	if (err) {
		/* The least target's tables stay, as the PHY's state has it */
		wl->power_polls = 0;
		goto out;
	}
	settled = wl->phy->power_settled(wl, loop);
	if (!settled && --wl->power_polls) {
		b67_mac_resume(wl);
		ieee80211_queue_delayed_work(wl->hw, &wl->power_work,
					     msecs_to_jiffies(B67_POWER_POLL_MS));
		goto out;
	}
	idx[0] = FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, loop[0]);
	idx[1] = FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, loop[1]);
	if (settled)
		dev_dbg(&wl->core->dev, "TX power: the loop's index at %u %u after %u reads, for %d dBm\n",
			idx[0], idx[1], B67_POWER_POLLS + 1 - wl->power_polls,
			power);
	else
		dev_warn(&wl->core->dev, "TX power: the loop's index held at %u %u, for %d dBm\n",
			 idx[0], idx[1], power);
	wl->power_polls = 0;
	err = wl->phy->power_set(wl, wl->chanspec, power);
	/* From the least target's level down */
	if (!err)
		err = b67_power_records(wl, false);
	b67_mac_resume(wl);
out:
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "power not limited to %d dBm (%d)\n",
			power, err);
}

/* The fixed-rate slot's link record again, with a BSS on and the MAC suspended */
void b67_self_relink(struct b67_wl *wl)
{
	const struct b67_bss *first = wl->ap.first;
	int err = b67_bss_record(wl, first, first->key, false);

	if (err)
		dev_err(&wl->core->dev, "no new link record for the fixed-rate slot (%d)\n",
			err);
}

/*
 * A BSS has another color: for the stations with HE, with the mutex held. As
 * the stock driver's handler of count 1, the same under MU load as in SU
 * (ofdma-dl.md 16.16.11 Q4, 16.16.12 [M]): with frames in flight, no drain,
 * and in one suspend, each station's link record of 48 bytes after its
 * command, then that of the fixed-rate slot (stock's slot 63), which has no
 * color. So the MAC never runs with the link records of DL OFDMA's users at
 * two colors, which one suspend for each station allowed: an HE MU PPDU has
 * one color for all its users. Then the PHY's own color COLOR, if it is one
 * (not negative): stock wrote it after the resume, with the MAC on; here it
 * comes before the resume, as every PHY write of b67, and whether that matters
 * is not known [U]. The rate records follow, with the MAC on, as every rate
 * copy: stock's took the color at the slot's next copy, 205 us to 11 s later,
 * and its MU PPDUs were acked with the rate record's color still the old one
 * (16.16.12 [M]). The rest of the rate control stays.
 */
void b67_stas_color(struct b67_wl *wl, int color)
{
	struct ieee80211_sta *sta;
	struct b67_sta *s;
	unsigned int slot;
	int err;

	if (b67_mac_suspend(wl))
		return;
	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || s->format < B67_FORMAT_HE)
			continue;
		sta = b67_sta_to_sta(s);
		err = __b67_sta_link(wl, sta, true, false);
		if (err)
			dev_err(&wl->core->dev, "no new color for the station in slot %u (%d)\n",
				slot, err);
	}
	if (wl->ap.on)
		b67_self_relink(wl);
	if (color >= 0)
		wl->phy->bss_color_change(wl, color);
	b67_mac_resume(wl);

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || s->format < B67_FORMAT_HE)
			continue;
		b67_rc_color(&s->rc, b67_sta_color(wl, s));
		err = b67_sta_record(wl, s);
		if (err)
			dev_err(&wl->core->dev, "no new color for the station in slot %u (%d)\n",
				slot, err);
	}
	/* One BSS's alone may end users or allow them (b67_ofdma_bss_fit()) */
	b67_ap_ofdma_dirty(&wl->ap);
	b67_ap_ofdma(wl);
	b67_ap_ul(wl);
}

/*
 * The link records of the stations of BSS, which has become the first BSS
 * (b67_ap_takeover()): their BSS byte without B67_LINK_BSS_MBSS
 * (b67_sta_bss(); ap.md 3.5, 5.1 [M]). The BSS byte is in word 0: an
 * associated one's in the 48 bytes of a part, as at a session's change, and as
 * the stock driver's handler of a colour's count 1 wrote those of its
 * stations, in one suspend, with frames in flight and no drain (ofdma-dl.md
 * 16.16.11 Q4, 16.16.12 [M]). One before its association in 64 bytes, as the
 * association's first copy of a station without VHT (b67_sta_assoc()). Users of
 * DL and UL OFDMA among them stay (b67_ofdma_bss_fit()): with the MAC suspended,
 * it never runs with one's record of the first BSS and the other's not. That
 * such a change is as safe for them as a colour's is inferred [I]. With the
 * mutex held; the number of stations, or an error.
 */
int b67_stas_rebss(struct b67_wl *wl, const struct b67_bss *bss)
{
	struct b67_sta *s;
	unsigned int slot;
	int err, n = 0;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (s->mgd || s->bss != bss)
			continue;
		err = __b67_sta_link(wl, b67_sta_to_sta(s), s->rates, false);
		if (err) {
			dev_err(&wl->core->dev, "no link record of the first BSS for the station in slot %u (%d)\n",
				slot, err);
			return err;
		}
		n++;
	}
	return n;
}

/*
 * Whether a station's bandwidth waits for its records: one that they do not
 * have, as wide as the channel allows (b67_sta_bw())
 */
bool b67_sta_bw_waits(const struct b67_wl *wl, const struct b67_sta *s)
{
	u8 max = b67_chanspec_bw(wl->chanspec);

	return min(b67_sta_rx_bw(s), max) != min(s->bw, max);
}

/*
 * The link records of those with HT, VHT or HE, of all or of those whose new
 * bandwidth waits for them, for the bandwidth and subband in them: of the
 * station and of the BSS's channel. All 64 bytes, as the last copy at the
 * association: the 48 of a part end before them, and words 12 and 13 have the
 * bandwidth too. Of HT the 48, which are its last: it has no subband, and its
 * 64 none of the A-MPDU words. In one suspend, as the stock driver's rewrites
 * of several stations that keep the MU set (ofdma-dl.md 16.16.11 Q4 [M]), so
 * that the MAC does not run with some of DL OFDMA's users rewritten and others
 * not. With the mutex held.
 *
 * A new bandwidth not to a user of DL OFDMA: the stock driver copies an
 * admitted user's record in 48 bytes only, and with the bandwidth of the BSS,
 * and changes the users only once their frames drained (16.16.13 Q7, Q8,
 * 16.16.11 Q4 [M]). Such a user is none for b67_ofdma_fit(): it leaves
 * first, and its record follows once it is not one (b67_ofdma_off()). The
 * users that a move keeps are relinked by b67_ofdma_relink(). A user's record
 * that is written anyway, as one that failed before the station joined, is
 * one of those 48 bytes, at the BSS's bandwidth, which it has, and waits for
 * the next jobs_work while a frame of its slot is in flight, with no suspend
 * for it (__b67_sta_link_user()).
 */
void b67_stas_relink(struct b67_wl *wl, bool all)
{
	u8 max = b67_chanspec_bw(wl->chanspec), next, was;
	struct ieee80211_sta *sta;
	bool marked, user, held = false, bw = false;
	struct b67_sta *s;
	unsigned int slot;
	int err;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || s->format < B67_FORMAT_HT ||
		    b67_ofdma_moving(wl, s))
			continue;
		user = b67_ofdma_has(wl, s);
		next = b67_sta_rx_bw(s);
		/* One that the records have already, as wide as they may be */
		if (min(next, max) == min(s->bw, max))
			s->bw = next;
		marked = s->bw != next && !user;
		if (!marked && !all && !s->relink)
			continue;
		/* The record's for now, as __b67_sta_link() writes it */
		was = s->bw;
		if (marked)
			s->bw = next;
		err = user && b67_tx_link_wait(wl->tx, slot);
		if (!err && !held) {
			err = b67_mac_suspend(wl);
			held = !err;
		}
		sta = b67_sta_to_sta(s);
		if (!err)
			err = user ? __b67_sta_link_user(wl, s) :
				     __b67_sta_link(wl, sta,
						    s->format == B67_FORMAT_HT,
						    false);
		s->relink = err;
		if (err) {
			/*
			 * The bandwidth stays that of the record that is
			 * there; it is written again in the next jobs_work,
			 * which a user's frames queue once they are done
			 */
			s->bw = was;
			set_bit(B67_AP_LINKS, &wl->ap.dirty);
			if (err < 0)
				dev_err(&wl->core->dev, "no new link record for the station in slot %u (%d)\n",
					slot, err);
		} else if (marked) {
			/* Its rates after it, in this jobs_work */
			set_bit(B67_RC_STALE_CHECK, &s->rc.stale);
			bw = true;
		}
	}
	if (held)
		b67_mac_resume(wl);
	if (bw) {
		b67_ap_rates_dirty(&wl->ap);
		/* Of DL OFDMA: it may be a user now, or another layout fit */
		b67_ap_ofdma_dirty(&wl->ap);
	}
}

/*
 * The OM Controls that the link records of their stations do not have, as the
 * stock driver's at the frame that has one (records.md 3, ofdma-ul.md 15.6
 * [M]): the whole value, in 48 bytes of which only those bits change, so with
 * the limits that the record has; at once and also to a user of DL or UL
 * OFDMA, with its frames in flight, as at a new colour (b67_stas_color()). The
 * stock driver's came 0.2 ms after the RX interrupt under such load; the rates
 * and UL OFDMA follow (b67_sta_link_om()). Not of users whose move is under
 * way, whose records follow at its end (b67_ofdma_relink()), nor of a user
 * that it narrows to 20 MHz: that one leaves DL OFDMA first, and its record
 * follows once it is none (b67_ofdma_narrow()). With the mutex held.
 */
static void b67_stas_om(struct b67_wl *wl)
{
	bool held = false, bw = false;
	struct ieee80211_sta *sta;
	struct b67_link link;
	struct b67_sta *s;
	unsigned int slot;
	int err;

	b67_for_each_sta(&wl->ap, s, slot) {
		if (!s->rates || s->format != B67_FORMAT_HE ||
		    b67_sta_om(wl, s) == s->link_om ||
		    (wl->ap.ofdma.state == B67_OFDMA_MOVED &&
		     b67_ofdma_has(wl, s)))
			continue;
		if (b67_ofdma_has(wl, s) && b67_ofdma_narrow(wl, s)) {
			bw = true;
			continue;
		}
		sta = b67_sta_to_sta(s);
		err = held ? 0 : b67_mac_suspend(wl);
		if (!err) {
			held = true;
			b67_sta_link_now(wl, sta, true, false, &link);
			link.low = s->agg.low;
			err = b67_txrec_sta_link(wl->txrec, slot, &link, false,
						 true);
		}
		if (err) {
			/* Again with the next job */
			set_bit(B67_AP_LINKS, &wl->ap.dirty);
			dev_err(&wl->core->dev, "no link record of the OM Control of the station in slot %u (%d)\n",
				slot, err);
			continue;
		}
		s->agg.len = link.agg >> 16;
		bw |= b67_sta_link_om(wl, s, link.om);
	}
	if (held)
		b67_mac_resume(wl);
	/* One at 20 MHz is no user of DL OFDMA (b67_ofdma_narrow()) */
	if (bw) {
		b67_ap_ofdma_dirty(&wl->ap);
		b67_ap_ofdma(wl);
	}
}

/*
 * In jobs_work: of the stations whose new bandwidth or OM Control waits for
 * their records
 */
void b67_ap_links(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;

	if (!test_bit(B67_AP_LINKS, &ap->dirty))
		return;
	mutex_lock(&wl->mutex);
	/* Not while the channel changes */
	if (wl->tuned) {
		test_and_clear_bit(B67_AP_LINKS, &ap->dirty);
		b67_stas_relink(wl, false);
		b67_stas_om(wl);
		b67_ul_om(wl);
	}
	mutex_unlock(&wl->mutex);
}

/*
 * mac80211 authorizes a station after its 4-way handshake, or not any more:
 * the stock driver's users were made ones after it (ofdma-dl.md 16.14 Q13)
 */
static void b67_sta_authorized(struct b67_wl *wl,
			       struct ieee80211_sta *sta, bool authorized)
{
	struct b67_sta *s = b67_sta_priv(sta);

	mutex_lock(&wl->mutex);
	s->authorized = authorized;
	b67_ap_ofdma_dirty(&wl->ap);
	b67_ap_ofdma(wl);
	mutex_unlock(&wl->mutex);
}

/*
 * In a session: the limits that go with the rates, and the A-MPDUs' length,
 * which goes with their format (b67_sta_ampdu_log()). Not of a user that a move
 * keeps, from its switch to its relink: its link record has the bandwidth of
 * before the switch until the relink writes it at the new one with the limits
 * that it has (b67_ofdma_relink()); they follow the rates from then on. Nor of
 * a user while a frame of its slot is in flight (__b67_sta_link_user()): the
 * status that leaves it none brings them back here.
 */
static int b67_sta_limits(struct b67_wl *wl, struct b67_sta *s)
{
	int err;

	if (!s->agg.on ||
	    (s->agg.low == !b67_rc_fast(&s->rc) &&
	     s->agg.len == b67_sta_ampdu_log(s)) ||
	    (wl->ap.ofdma.state == B67_OFDMA_MOVED && b67_ofdma_has(wl, s)))
		return 0;
	if (!b67_ofdma_has(wl, s))
		return b67_sta_link(wl, b67_sta_to_sta(s), true);
	/* No suspend for them */
	if (b67_tx_link_wait(wl->tx, s->slot))
		return 0;
	err = b67_mac_suspend(wl);
	if (err)
		return err;
	err = __b67_sta_link_user(wl, s);
	b67_mac_resume(wl);
	return min(err, 0);
}

/*
 * The limits come before the rates that they go with; those of a user with
 * frames in flight come after them, once they are done (b67_sta_limits())
 */
static int b67_sta_update(struct b67_wl *wl, struct b67_sta *s)
{
	struct ieee80211_sta *sta = b67_sta_to_sta(s);
	bool record = true;
	int err, err2 = 0;

	if (test_and_clear_bit(B67_RC_STALE_CHECK, &s->rc.stale) &&
	    b67_rc_other(&s->rc, wl, sta))
		set_bit(B67_RC_STALE_RESET, &s->rc.stale);
	if (test_bit(B67_RC_STALE_RESET, &s->rc.stale))
		b67_rc_init(&s->rc, wl, sta);
	else
		record = b67_rc_update(&s->rc);
	b67_sta_amsdu(wl, sta);
	err = b67_sta_limits(wl, s);
	if (record)
		err2 = b67_sta_record(wl, s);
	return err ?: err2;
}

/* In jobs_work: of the TX statuses, the ops and the set-ups */
void b67_ap_rates(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct b67_sta *s;
	unsigned int slot;
	int err;

	if (!test_bit(B67_AP_RATES, &ap->dirty))
		return;
	mutex_lock(&wl->mutex);
	/* Not while the channel changes */
	if (!wl->tuned)
		goto out;
	test_and_clear_bit(B67_AP_RATES, &ap->dirty);
	b67_for_each_sta(ap, s, slot) {
		err = s->rates ? b67_sta_update(wl, s) : 0;
		if (err)
			dev_err_ratelimited(&wl->core->dev, "no new rates for the station in slot %u (%d)\n",
					    slot, err);
	}
	/* Those that are no users any more, once their frames are done */
	if (wl->chip->be)
		b67_be_ofdma_step(wl);
out:
	mutex_unlock(&wl->mutex);
}

static void b67_turns_dump(const struct b67_turns *t,
			   struct seq_file *m)
{
	seq_printf(m, "turns: %u frames taken; ended %u empty, %u by the airtime limit, %u full, %u for lack of room, %u for frames that came back, %u dozing\n",
		   t->frames, t->end[B67_TURN_EMPTY],
		   t->end[B67_TURN_AQL], t->end[B67_TURN_FULL],
		   t->end[B67_TURN_ROOM], t->end[B67_TURN_HELD],
		   t->end[B67_TURN_DOZING]);
}

static void b67_sta_dump(struct b67_wl *wl, struct b67_sta *s,
			 struct seq_file *m)
{
	const struct ieee80211_sta *sta = b67_sta_to_sta(s);
	const struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	const struct ieee80211_sta_he_cap *he = &sta->deflink.he_cap;
	const struct ieee80211_sta_eht_cap *eht = &sta->deflink.eht_cap;
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	const char *refusal = b67_agg_refusal(sta);
	struct b67_turns turns;
	unsigned int tid;

	seq_printf(m, "slot %u: %pM, AID %u, key word %04x%s%s; %u frames in flight%s%s%s\n",
		   s->slot, sta->addr, sta->aid, s->key,
		   s->rekeyed ? ", not the first" : "",
		   READ_ONCE(s->wds) ? ", 4-address" : "",
		   b67_tx_slot_pending(wl->tx, s->slot),
		   test_bit(s->slot, wl->ap.dozing) ? ", dozes" : "",
		   READ_ONCE(s->ps) ? ", dozes for mac80211" : "",
		   READ_ONCE(s->readmit) ?
		   ", no DL OFDMA until its rates settle" : "");
	/* Of its (re)association request's WMM element (hostapd's) */
	if (sta->wme)
		seq_printf(m, "WMM: U-APSD of ACs %x (VO, VI, BK, BE from bit 0), max SP %u; %u answers to PS-Polls and triggers in flight\n",
			   sta->uapsd_queues, sta->max_sp,
			   b67_tx_slot_ps(wl->tx, s->slot));
	if (ht->ht_supported)
		seq_printf(m, "HT: capabilities %04x, MCSes %*ph, A-MPDU factor %u, density %u\n",
			   ht->cap, IEEE80211_HT_MCS_MASK_LEN, ht->mcs.rx_mask,
			   ht->ampdu_factor, ht->ampdu_density);
	if (vht->vht_supported)
		seq_printf(m, "VHT: capabilities %08x, MCS map %04x\n",
			   vht->cap, le16_to_cpu(vht->vht_mcs.rx_mcs_map));
	if (he->has_he)
		seq_printf(m, "HE: capabilities %*phN %*phN, MCS map %04x\n",
			   (int)sizeof(he->he_cap_elem.mac_cap_info),
			   he->he_cap_elem.mac_cap_info,
			   (int)sizeof(he->he_cap_elem.phy_cap_info),
			   he->he_cap_elem.phy_cap_info,
			   le16_to_cpu(he->he_mcs_nss_supp.rx_mcs_80));
	if (eht->has_eht)
		seq_printf(m, "EHT: capabilities %*phN %*phN, MCS and streams %*phN\n",
			   (int)sizeof(eht->eht_cap_elem.mac_cap_info),
			   eht->eht_cap_elem.mac_cap_info,
			   (int)sizeof(eht->eht_cap_elem.phy_cap_info),
			   eht->eht_cap_elem.phy_cap_info,
			   (int)sizeof(eht->eht_mcs_nss_supp),
			   &eht->eht_mcs_nss_supp);
	if (b67_ulofdma(wl))
		b67_ul_sta_dump(wl, s, m);
	else
		b67_om_dump(s, m);
	seq_printf(m, "A-MPDUs: %s, limits %s%s\n",
		   refusal ?: "allowed", s->agg.low ? "low" : "high",
		   s->agg.on ? " of a session" : "");
	if (s->agg.fields) {
		seq_printf(m, "block ack fields in the link record: of TIDs %02lx, windows",
			   s->agg.fields);
		for_each_set_bit(tid, &s->agg.fields, IEEE80211_FIRST_TSPEC_TSID)
			seq_printf(m, " %u", s->agg.window[tid]);
		seq_putc(m, '\n');
	}
	if (b67_amsdu_tx(wl)) {
		seq_printf(m, "A-MSDUs: of TIDs %02lx, the longest %u bytes, %u at the first rate; MPDUs of %u bytes, its own %u\n",
			   s->agg.amsdu, READ_ONCE(s->agg.amsdu_len),
			   READ_ONCE(sta->deflink.agg.max_rc_amsdu_len),
			   READ_ONCE(sta->deflink.agg.max_amsdu_len),
			   s->vht_mpdu);
		seq_printf(m, "A-MSDUs posted: %u of 2 MSDUs, %u of 3, %u of 4, %u others\n",
			   s->agg.amsdus[0], s->agg.amsdus[1],
			   s->agg.amsdus[2], s->agg.amsdus[3]);
	}
	for_each_set_bit(tid, &s->agg.waiting, IEEE80211_FIRST_TSPEC_TSID)
		seq_printf(m, "start of TID %u delayed for its frames: SSN %u, for %u ms\n",
			   tid, s->agg.ssn[tid],
			   jiffies_to_msecs(jiffies - s->agg.wait_at[tid]));
	for_each_set_bit(tid, &s->agg.tids, IEEE80211_NUM_TIDS)
		seq_printf(m, "session of TID %u: next SN %u, %u frames in flight\n",
			   tid, READ_ONCE(s->agg.next[tid]),
			   b67_tx_tid_pending(wl->tx, s->slot, tid));
	spin_lock_bh(&wl->pull_lock);
	turns = s->turns;
	spin_unlock_bh(&wl->pull_lock);
	b67_turns_dump(&turns, m);
	b67_tx_air_dump(wl->tx, &s->air, m);
	if (s->rates)
		b67_rc_dump(&s->rc, m);
	else
		seq_puts(m, "no rates yet\n");
}

/* The times to the first rounds that took frames, in powers of 2 of us */
static void b67_pull_lag_dump(struct seq_file *m, const char *from,
			      const struct b67_pull_lag *lag)
{
	unsigned int i;

	seq_printf(m, "lags of the %s, in us: below 16 %u", from, lag->bins[0]);
	for (i = 1; i < B67_LAG_BINS - 1; i++)
		seq_printf(m, ", %u-%u %u", 8U << i, (16U << i) - 1,
			   lag->bins[i]);
	seq_printf(m, ", from %u %u\n", 8U << i, lag->bins[i]);
}

static void b67_lat_print(struct seq_file *m, const char *what,
			  const struct b67_lat *l)
{
	seq_printf(m, "%s: %u, %llu us on average, at most %u; under 100 us %u, under 1 ms %u, under 3 ms %u, more %u\n",
		   what, l->n, l->n ? div_u64(l->us, l->n) : 0, l->max,
		   l->hist[0], l->hist[1], l->hist[2], l->hist[3]);
}

/* Of its kthread, or 0: the wiphy lock keeps it, as b67_napi_threaded() */
static pid_t b67_napi_pid(const struct napi_struct *napi)
{
	return napi->thread ? task_pid_nr(napi->thread) : 0;
}

/*
 * The interrupts and what handles them since the up: the lines' hard
 * handlers, the NAPIs and the 802.11 line's thread (IRQ.md 9.2). With the
 * wiphy lock.
 */
void b67_irq_dump(struct b67_wl *wl, struct seq_file *m)
{
	unsigned int handled, none, rx, tx, timer, kicks;
	struct b67_lat tx_lat, ap_lat, ap_mutex;

	spin_lock_irq(&wl->irq_lock);
	handled = wl->irq_handled;
	none = wl->irq_none;
	rx = wl->irq_rx;
	tx = wl->irq_tx;
	timer = wl->irq_timer;
	kicks = wl->ctl_kicks;
	tx_lat = wl->tx_lat;
	ap_lat = wl->ap_lat;
	ap_mutex = wl->ap_mutex;
	spin_unlock_irq(&wl->irq_lock);

	seq_printf(m, "read at %llu ms\n",
		   div_u64(ktime_get_mono_fast_ns(), NSEC_PER_MSEC));
	seq_printf(m, "interrupts: %u handled, %u with RX status, %u with TX status, %u not ours, %u of the timer\n",
		   handled, rx, tx, none, timer);
	seq_printf(m, "RX NAPI: %u polls, %u of them at the budget; threaded %u, GRO %u; %u frames taken by the Ethernet driver's flows; kthread PID %d\n",
		   READ_ONCE(wl->rx_polls), READ_ONCE(wl->rx_polls_full),
		   READ_ONCE(wl->napi_dev->threaded), READ_ONCE(wl->rx_gro),
		   READ_ONCE(wl->rx_forwarded),
		   b67_napi_pid(&wl->rx_napi));
	seq_printf(m, "RX poll time bound: %u us, chunks of %u buffers; %u polls stopped by it\n",
		   B67_RX_POLL_US, B67_RX_POLL_CHUNK,
		   READ_ONCE(wl->rx_polls_stopped));
	seq_printf(m, "TX NAPI: %u polls, %u of them with statuses left; kthread PID %d\n",
		   READ_ONCE(wl->tx_polls), READ_ONCE(wl->tx_polls_full),
		   b67_napi_pid(&wl->tx_napi));
	b67_lat_print(m, "TX_OK to its poll", &tx_lat);
	b67_lat_print(m, "beacon interrupt to its handling", &ap_lat);
	b67_lat_print(m, "waits there for the mutex", &ap_mutex);
	seq_printf(m, "thread kicks: %u\n", kicks);
}

/*
 * How mac80211's TX queues were taken, by access category, and how long the
 * interrupt thread had to wait and ran; with the time, for rates
 */
void b67_pull_dump(struct b67_wl *wl, struct seq_file *m)
{
	static const char *const names[] = { "VO", "VI", "BE", "BK" };
	struct b67_pulls pulls[IEEE80211_NUM_ACS];
	struct b67_pull_worker worker;
	struct b67_pull_lag status;
	unsigned int threads, ac;
	u32 wait_max, run_max;
	u64 wait, run;

	BUILD_BUG_ON(ARRAY_SIZE(names) != IEEE80211_NUM_ACS);
	spin_lock_bh(&wl->pull_lock);
	memcpy(pulls, wl->pulls, sizeof(pulls));
	worker = wl->worker;
	status = wl->status_lag;
	spin_unlock_bh(&wl->pull_lock);
	spin_lock_irq(&wl->irq_lock);
	threads = wl->irq_threads;
	wait = wl->irq_wait_us;
	run = wl->irq_run_us;
	wait_max = wl->irq_wait_max;
	run_max = wl->irq_run_max;
	spin_unlock_irq(&wl->irq_lock);

	seq_printf(m, "read at %llu ms\n",
		   div_u64(ktime_get_mono_fast_ns(), NSEC_PER_MSEC));
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		seq_printf(m, "rounds of %s: %u, %u ended for lack of room, at most %u frames in one; ",
			   names[ac], pulls[ac].rounds, pulls[ac].no_room,
			   pulls[ac].frames_max);
		b67_turns_dump(&pulls[ac].turns, m);
	}
	seq_printf(m, "interrupt thread: %u runs, %llu us waited for, at most %u, %llu us run, at most %u\n",
		   threads, wait, wait_max, run, run_max);
	seq_puts(m, "time in the rounds:");
	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++)
		seq_printf(m, " %s %llu us", names[ac],
			   div_u64(pulls[ac].ns, NSEC_PER_USEC));
	seq_putc(m, '\n');
	seq_printf(m, "from a TX status's interrupt to the first round that took frames: %u times, %llu us in all, at most %u\n",
		   status.n, div_u64(status.ns, NSEC_PER_USEC), status.max_us);
	seq_printf(m, "worker: %u runs, %u with nothing to take, %llu frames; from the wake to the first round that took frames: %u times, %llu us in all, at most %u\n",
		   worker.runs, worker.idle, worker.frames, worker.lag.n,
		   div_u64(worker.lag.ns, NSEC_PER_USEC), worker.lag.max_us);
	b67_pull_lag_dump(m, "TX statuses' interrupts", &status);
	b67_pull_lag_dump(m, "worker's wakes", &worker.lag);
}

void b67_stas_dump(struct b67_wl *wl, struct seq_file *m)
{
	static const char *const states[] = {
		[B67_OFDMA_OFF] = "off", [B67_OFDMA_JOINING] = "joining",
		[B67_OFDMA_ON] = "on", [B67_OFDMA_LEAVING] = "leaving",
		[B67_OFDMA_MOVING] = "moving", [B67_OFDMA_MOVED] = "moved",
	};
	const struct b67_ofdma *o = &wl->ap.ofdma;
	unsigned int slot, i, users, n;
	struct b67_sta *s;

	mutex_lock(&wl->mutex);
	if (b67_dlofdma(wl) && wl->chip->be) {
		seq_printf(m, "DL OFDMA: %s; %u joins, %u leaves, %u link records not written; next chanspec 0x%04x; users in slots",
			   READ_ONCE(wl->watch.txbf_off) ? "off after a stall" :
			   b67_ofdma_on(wl) ? "on" : "off", o->joins,
			   o->leaves, o->failed, o->next);
		b67_for_each_sta(&wl->ap, s, slot)
			if (s->dl_mark)
				seq_printf(m, " %u", slot);
		seq_putc(m, '\n');
	} else if (b67_dlofdma(wl)) {
		seq_printf(m, "DL OFDMA: %s; %u joins, %u leaves, %u stays, %u moves, %u with frames in flight, %u of them at a switch, %u link records not written; fewest users %u; next chanspec 0x%04x; users in slots",
			   states[o->state], o->joins, o->leaves, o->stays,
			   o->moves, o->forced, o->late, o->failed,
			   o->minu ?: B67_OFDMA_USERS_MIN, o->next);
		users = o->state == B67_OFDMA_OFF ? 0 : o->layout->users;
		for (i = 0; i < users; i++)
			seq_printf(m, " %d", o->slot[i]);
		seq_putc(m, '\n');
	}
	if (b67_ulofdma(wl))
		b67_ul_dump(wl, m);
	n = 0;
	b67_for_each_sta(&wl->ap, s, slot)
		n += hweight_long(s->agg.waiting);
	seq_printf(m, "block ack starts delayed for the frames of their TID: %u, %u confirmed after them, %u given up, %u stopped first, %u delayed now\n",
		   wl->ap.agg_waited, wl->ap.agg_went_on, wl->ap.agg_given_up,
		   wl->ap.agg_stopped, n);
	b67_for_each_sta(&wl->ap, s, slot)
		b67_sta_dump(wl, s, m);
	mutex_unlock(&wl->mutex);
}

/* Those of a slot that were posted, in a session of the TID if there is one */
static void b67_flush(struct b67_wl *wl, u8 slot, int tid)
{
	unsigned int pending = b67_tx_wait(wl->tx, slot, tid,
					   msecs_to_jiffies(B67_FLUSH_MS));

	if (pending)
		dev_warn(&wl->core->dev, "slot %u left with %u frames in flight\n",
			 slot, pending);
}

static void b67_key_write(struct b67_wl *wl, unsigned int entry,
			  const u8 *key)
{
	unsigned int i;

	for (i = 0; i < B67_SEC_KEYSIZE; i += sizeof(u32))
		b67_shm_write32(wl, B67_SHM_KEY,
				(entry * B67_SEC_KEYSIZE + i) / sizeof(u32),
				key ? get_unaligned_le32(&key[i]) : 0);
}

/*
 * A key at its entry, and the second half of one of 32 bytes at the entry after
 * it (B67_KEY_GROUP()), which is zero for one of 16 bytes; NULL clears both
 */
static void b67_key_put(struct b67_wl *wl, unsigned int entry,
			const struct ieee80211_key_conf *key)
{
	b67_key_write(wl, entry, key ? key->key : NULL);
	b67_key_write(wl, entry + 1, key && key->keylen > B67_SEC_KEYSIZE ?
				     &key->key[B67_SEC_KEYSIZE] : NULL);
}

/*
 * The first entry of the lowest pair that no key has and that does not rest,
 * for a pairwise key; or 0, and mac80211 encrypts and decrypts. A pair is given
 * back once its key and all words that name it are cleared, which waits for the
 * frames in flight that have the key (b67_key_sta_keep()). Then it rests, until
 * mac80211 has all frames that the key may have decrypted: as those of the next
 * key of the pair they would be taken for good, and their packet numbers would
 * hold back a new key of the station that sent them.
 */
static unsigned int b67_key_pair_get(struct b67_wl *wl)
{
	DECLARE_BITMAP(taken, B67_KEY_PAIRS);
	struct b67_ap *ap = &wl->ap;
	unsigned int pair;

	/* What the RX status can name */
	BUILD_BUG_ON(B67_KEY_PAIR(B67_KEY_PAIRS) > B67_RX_KEYS);
	for_each_set_bit(pair, ap->key_rests, B67_KEY_PAIRS)
		if (b67_rx_passed(wl->rx, ap->key_rest_at[pair]))
			__clear_bit(pair, ap->key_rests);
	bitmap_or(taken, ap->key_pairs, ap->key_rests, B67_KEY_PAIRS);
	pair = find_first_zero_bit(taken, B67_KEY_PAIRS);
	if (pair >= wl->chip->key_pairs)
		return 0;
	__set_bit(pair, ap->key_pairs);
	return B67_KEY_PAIR(pair);
}

/* A pair, cleared: it rests from now on */
static void b67_key_pair_free(struct b67_wl *wl, unsigned int entry)
{
	unsigned int pair = (entry - B67_KEY_PAIR(0)) / 2;

	clear_bit(entry, wl->rx_keys);
	wl->ap.key_rest_at[pair] = jiffies;
	__set_bit(pair, wl->ap.key_rests);
	__clear_bit(pair, wl->ap.key_pairs);
}

/* That of a slot's key */
static void b67_key_sta_free(struct b67_wl *wl, u8 slot)
{
	b67_key_pair_free(wl, wl->ap.key_entry[slot]);
	wl->ap.key_entry[slot] = 0;
}

/* The records of a slot without frames in flight, and a key kept for them */
static void b67_sta_free(struct b67_wl *wl, u8 slot)
{
	int err = 0;

	if (__test_and_clear_bit(slot, wl->ap.key_kept)) {
		b67_key_put(wl, wl->ap.key_entry[slot], NULL);
		b67_shm_write16(wl, B67_SHM_SHARED,
				b67_shm_keyw(wl, slot), 0);
		b67_key_sta_free(wl, slot);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, b67_shm_amt_info(wl, slot), 0);
	if (wl->tuned)
		err = b67_mac_suspend(wl);
	if (!err) {
		err = b67_txrec_sta_free(wl->txrec, slot);
		if (wl->tuned)
			b67_mac_resume(wl);
	}
	if (err)
		dev_err(&wl->core->dev, "slot %u not left in order (%d)\n",
			slot, err);
}

/*
 * The frames in flight of a station that leaves go out with its records, and
 * with its key if it could not be cleared: both stay until they are done, and
 * no station gets the slot.
 */
static void b67_sta_keep(struct b67_wl *wl, u8 slot, unsigned int frames)
{
	__set_bit(slot, wl->ap.kept);
	wl->ap.kept_slots++;
	b67_ap_kept_dirty(&wl->ap);
	if (!test_bit(slot, wl->ap.key_kept))
		dev_warn(&wl->core->dev, "slot %u kept for %u frames in flight\n",
			 slot, frames);
}

/* mac80211 can have frames for the station still, which are not posted */
static void b67_sta_remove(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	unsigned int frames;
	u8 slot = s->slot;

	mutex_lock(&wl->mutex);
	if (wl->twt)
		b67_twt_leave(wl, s, false);
	b67_ul_leave(wl, s);
	wl->ap.sta[slot] = NULL;
	/* Its starts that waited mac80211 stopped before (b67_agg_stop()) */
	s->agg.waiting = 0;
	__clear_bit(slot, wl->ap.agg_waiting);
	/* A TDLS peer's: the doze, as no resume comes while its slot is kept */
	if (s->tdls && b67_modparam_ax_staps)
		b67_mgd_ps_apply(wl);
	b67_tx_leave(wl->tx, slot);
	/* A user that leaves: the other one's frames go back to 0x21 now */
	b67_ap_ofdma_dirty(&wl->ap);
	if (wl->tuned)
		b67_ofdma_step(wl);
	mutex_unlock(&wl->mutex);
	b67_flush(wl, slot, -1);
	mutex_lock(&wl->mutex);
	b67_tx_sta(wl->tx, slot, NULL);
	s->rates = false;
	frames = b67_tx_slot_pending(wl->tx, slot);
	if (frames && wl->chip->be && wl->tuned && !b67_mac_suspend(wl)) {
		frames = b67_tx_flush_slot(wl->tx, slot);
		b67_mac_resume(wl);
	}
	if (frames)
		b67_sta_keep(wl, slot, frames);
	else if (wl->up)
		b67_sta_free(wl, slot);
	b67_sta_clear(wl, slot);
	mutex_unlock(&wl->mutex);
}

/*
 * The ciphers that the MAC encrypts and decrypts with: their algorithms in a
 * key word, their key lengths, and the MICs that it appends to their frames,
 * as mac80211's icv_len: CCMP's 8 bytes (records.md 6 [M]) and the 16 of the
 * others (FULL.md 7.108 [M], with group keys). The MAC decrypts frames of
 * CCMP (dma.md 12.1 [M]); those of the others, which keep their header and
 * MIC as CCMP's [I], are taken as its RX status says (b67_rx_decrypted()),
 * and mac80211 checks their packet numbers. One that the MAC does not say it
 * decrypted, mac80211 decrypts with the key.
 */
static const struct b67_cipher {
	u32 suite;
	u8 algo;
	u8 len;
	u8 mic;
} b67_ciphers[] = {
	{ WLAN_CIPHER_SUITE_CCMP, B67_KEYW_ALGO_CCMP, WLAN_KEY_LEN_CCMP,
	  IEEE80211_CCMP_MIC_LEN },
	{ WLAN_CIPHER_SUITE_CCMP_256, B67_KEYW_ALGO_CCMP_256,
	  WLAN_KEY_LEN_CCMP_256, IEEE80211_CCMP_256_MIC_LEN },
	{ WLAN_CIPHER_SUITE_GCMP, B67_KEYW_ALGO_GCMP, WLAN_KEY_LEN_GCMP,
	  IEEE80211_GCMP_MIC_LEN },
	{ WLAN_CIPHER_SUITE_GCMP_256, B67_KEYW_ALGO_GCMP_256,
	  WLAN_KEY_LEN_GCMP_256, IEEE80211_GCMP_MIC_LEN },
};

/* The algorithm of a key for the hardware, 0 for one that stays in software */
static u8 b67_key_algo(const struct ieee80211_key_conf *key)
{
	const struct b67_cipher *c;

	/* The header that the host writes: b67_tx_pn() */
	BUILD_BUG_ON(IEEE80211_GCMP_HDR_LEN != IEEE80211_CCMP_HDR_LEN);
	BUILD_BUG_ON(IEEE80211_CCMP_256_HDR_LEN != IEEE80211_CCMP_HDR_LEN);
	BUILD_BUG_ON(WLAN_KEY_LEN_GCMP_256 > 2 * B67_SEC_KEYSIZE);
	for (c = b67_ciphers; c < b67_ciphers + ARRAY_SIZE(b67_ciphers); c++)
		if (c->suite == key->cipher)
			return key->keylen == c->len && key->icv_len == c->mic ?
			       c->algo : 0;
	return 0;
}

/* Of a slot, its low bits */
static u16 b67_key_word(u8 slot, unsigned int entry, u8 algo)
{
	return FIELD_PREP(B67_KEYW_SLOT, slot & FIELD_MAX(B67_KEYW_SLOT)) |
	       FIELD_PREP(B67_KEYW_ENTRY, entry) |
	       FIELD_PREP(B67_KEYW_ALGO, algo);
}

/*
 * The MIC of a station's pairwise key, of mac80211 or of the hardware, which
 * its A-MSDUs leave room for (b67_sta_amsdu()) and its A-MPDUs count
 * (b67_tx_limit())
 */
static void b67_sta_mic(struct b67_wl *wl, struct ieee80211_sta *sta,
			const struct ieee80211_key_conf *key)
{
	struct b67_sta *s = b67_sta_priv(sta);
	u8 mic = max_t(u8, key->icv_len, IEEE80211_CCMP_MIC_LEN);

	if (READ_ONCE(s->mic) == mic)
		return;
	mutex_lock(&wl->mutex);
	WRITE_ONCE(s->mic, mic);
	b67_sta_amsdu(wl, sta);
	mutex_unlock(&wl->mutex);
}

/* The group key in use of a BSS: the last one set that is still there */
static struct ieee80211_key_conf *b67_gtk(const struct b67_bss *bss)
{
	return bss->gtk[bss->gtk_last] ?: bss->gtk[!bss->gtk_last];
}

/*
 * Whether the group keys of a BSS are in the hardware: those of the first BSS
 * from its start on to its stop, and on the 802.11be cores those of each,
 * whose link record names them (b67_bss_slot())
 */
static bool b67_gtk_on(const struct b67_wl *wl, const struct b67_bss *bss)
{
	if (bss == wl->ap.first)
		return wl->ap.on;
	return wl->chip->be && bss->on;
}

/* The BSS that has them there, of the link record SLOT; NULL without one */
static struct b67_bss *b67_gtk_bss(const struct b67_wl *wl, u8 slot)
{
	struct b67_bss *bss;
	unsigned int n;

	b67_for_each_bss_on(&wl->ap, bss, n)
		if (b67_gtk_on(wl, bss) && bss->slot == slot)
			return bss;
	return NULL;
}

/* The word of the group key kept for frames in flight of the record, or 0 */
u16 *b67_group_kept(struct b67_ap *ap, u8 slot)
{
	return &ap->group_kept[slot == B67_TXH_SLOT_SELF ?
			       0 : 1 + slot - B67_SLOT_BE_BSS(0)];
}

/* The entry of a group key of the BSS with the link record SLOT */
static unsigned int b67_key_group_entry(u8 slot, u8 keyidx)
{
	if (slot == B67_TXH_SLOT_SELF)
		return B67_KEY_GROUP(keyidx);
	return B67_KEY_BE_GROUP(slot - B67_SLOT_BE_BSS(0), keyidx);
}

/*
 * With the mutex held: a BSS whose group keys are in the hardware uses the last
 * of them, which can be a moment before mac80211 takes it
 */
static int b67_key_group_use(struct b67_wl *wl, struct b67_bss *bss)
{
	struct ieee80211_key_conf *key = b67_gtk(bss);
	u16 word;
	int err;

	word = key ? b67_key_word(B67_KEYW_SLOT_GROUP,
				  b67_key_group_entry(bss->slot, key->keyidx),
				  b67_key_algo(key)) :
		     b67_beacon_key(&bss->beacon);
	if (wl->tuned) {
		err = b67_mac_suspend(wl);
		if (err)
			return err;
		err = b67_bss_record(wl, bss, word, false);
		b67_mac_resume(wl);
		if (err)
			return err;
	}
	bss->key = word;
	b67_tx_key_group(wl->tx, bss->slot, bss->idx, key);
	return 0;
}

/*
 * The group keys that mac80211 gives the hardware are of a BSS, up to their
 * delete (bss->gtk[]): it keeps them over the BSS's stop, and hostapd sets
 * them before start_ap where the BSS's beacon waits for others'
 * (hostapd_setup_bss() with start_beacon false, mbssid=1: wpa_init_keys()
 * first). In the hardware are those of b67_gtk_on() alone
 * (b67_key_group_sync()).
 */
static int b67_key_group_set(struct b67_wl *wl, struct b67_bss *bss,
			     struct ieee80211_key_conf *key)
{
	const struct ieee80211_key_conf *old = b67_gtk(bss);
	unsigned int i = key->keyidx - 1, entry;
	int err;

	if (key->keyidx != 1 && key->keyidx != 2)
		return -EOPNOTSUPP;
	bss->gtk[i] = key;
	bss->gtk_last = i;
	if (!b67_gtk_on(wl, bss))
		return 0;
	if (*b67_group_kept(&wl->ap, bss->slot)) {
		b67_key_group_sync(wl, bss->slot);
		return 0;
	}
	/* The wait's time is over: no number of theirs again with this key */
	if (old && b67_tx_key_pending(wl->tx, bss->slot))
		atomic64_add(atomic64_read(&old->tx_pn), &key->tx_pn);
	entry = b67_key_group_entry(bss->slot, key->keyidx);
	b67_key_put(wl, entry, key);
	err = b67_key_group_use(wl, bss);
	if (err) {
		bss->gtk[i] = NULL;
		b67_key_put(wl, entry, NULL);
	}
	return err;
}

/*
 * With the mutex held: no more frames go out with the group key of the link
 * record SLOT. Returns whether some are in flight: until they are done the key
 * stays in its entry and its word in the record, as a station's does
 * (b67_key_sta_keep()).
 */
bool b67_key_group_keep(struct b67_wl *wl, u8 slot)
{
	struct b67_ap *ap = &wl->ap;
	u16 *kept = b67_group_kept(ap, slot);
	unsigned int frames;

	b67_tx_key_group(wl->tx, slot, 0, NULL);
	frames = b67_tx_key_pending(wl->tx, slot);
	if (!frames) {
		*kept = 0;
	} else if (!*kept) {
		*kept = b67_gtk_bss(wl, slot)->key;
		ap->kept_keys++;
		b67_ap_kept_dirty(ap);
		dev_warn(&wl->core->dev, "group key kept for %u frames in flight\n",
			 frames);
	}
	return frames;
}

/*
 * At a start of a BSS, after its record (b67_bss_set()) as the stock driver's
 * (tx.md 10.2 [M]), and once it has stopped, another has its place, its key in
 * use is gone or the frames that one was kept for are: the group keys in the
 * hardware of the link record SLOT are those of its BSS, if it has one
 */
void b67_key_group_sync(struct b67_wl *wl, u8 slot)
{
	struct b67_bss *bss = b67_gtk_bss(wl, slot);
	unsigned int i;
	int err;

	if (b67_key_group_keep(wl, slot))
		return;
	for (i = 0; i < ARRAY_SIZE(bss->gtk); i++)
		b67_key_put(wl, b67_key_group_entry(slot, i + 1),
			    bss ? bss->gtk[i] : NULL);
	if (!bss || (!b67_gtk(bss) &&
		     bss->key == b67_beacon_key(&bss->beacon)))
		return;
	err = b67_key_group_use(wl, bss);
	if (err)
		dev_err(&wl->core->dev, "group key not in use (%d): the BSS's group frames are dropped\n",
			err);
}

/* None goes out with the group key from now on, and those in flight have */
static void b67_key_group_drain(struct b67_wl *wl, const struct b67_bss *bss)
{
	b67_tx_key_group(wl->tx, bss->slot, 0, NULL);
	b67_tx_wait(wl->tx, bss->slot, B67_TX_WAIT_KEY,
		    msecs_to_jiffies(B67_FLUSH_MS));
}

static void b67_key_group_clear(struct b67_wl *wl, struct b67_bss *bss,
				struct ieee80211_key_conf *key)
{
	bool on = b67_gtk_on(wl, bss), used;
	unsigned int i = key->keyidx - 1;

	/* Nor one of before b67_forget(), until mac80211's replay */
	if ((key->keyidx != 1 && key->keyidx != 2) || bss->gtk[i] != key)
		return;
	used = on && b67_gtk(bss) == key;
	if (used)
		b67_key_group_drain(wl, bss);
	mutex_lock(&wl->mutex);
	bss->gtk[i] = NULL;
	if (used && wl->up)
		b67_key_group_sync(wl, bss->slot);
	else if (on && wl->up)
		b67_key_put(wl, b67_key_group_entry(bss->slot, key->keyidx),
			    NULL);
	mutex_unlock(&wl->mutex);
}

/*
 * The steps that a key being there or not has in common, with its algorithm in
 * the word, as the stock driver's of CCMP (ciphers.md 2 [M])
 */
static int b67_key_sta(struct b67_wl *wl, struct ieee80211_sta *sta,
		       const struct ieee80211_key_conf *key, u8 algo)
{
	const struct b67_sta *s = b67_sta_priv(sta);
	/* A slot without the row of its address has the key for later */
	bool row = test_bit(s->slot, wl->ap.rows);
	unsigned int entry = wl->ap.key_entry[s->slot];
	int err;

	if (row)
		b67_amt_write(wl, s->slot, NULL, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, b67_shm_keyw(wl, s->slot),
			b67_key_word(0, entry, algo));
	b67_key_put(wl, entry, key);
	if (row)
		b67_amt_write(wl, s->slot, sta->addr, B67_AMT_F_KEY);
	if (!wl->tuned)
		return -ENETDOWN;
	err = b67_sta_link(wl, sta, true);
	b67_shm_write16(wl, B67_SHM_SHARED, b67_shm_amt_info(wl, s->slot), 0);
	if (!err)
		err = b67_sta_link(wl, sta, true);
	return err;
}

static int b67_key_sta_clear(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	u8 algo = FIELD_GET(B67_KEYW_ALGO, s->key) ?: B67_KEYW_ALGO_CCMP;
	int err = 0;

	s->key = 0;
	/* None: of a switch that failed, its record as it may be, or of a down */
	if (!wl->ap.key_entry[s->slot])
		return wl->tuned ? b67_sta_link(wl, sta, true) : 0;
	clear_bit(wl->ap.key_entry[s->slot], wl->rx_keys);
	if (wl->up) {
		err = b67_key_sta(wl, sta, NULL, algo);
		b67_shm_write16(wl, B67_SHM_SHARED, b67_shm_keyw(wl, s->slot),
				0);
		if (!err)
			err = b67_sta_link(wl, sta, true);
	}
	b67_key_sta_free(wl, s->slot);
	return err;
}

/*
 * Frames in flight go out with the key and its numbers. Until they are done its
 * entry and the words that name it stay, and there is no other for the station.
 */
static void b67_key_sta_keep(struct b67_wl *wl, u8 slot,
			     unsigned int frames)
{
	clear_bit(wl->ap.key_entry[slot], wl->rx_keys);
	__set_bit(slot, wl->ap.key_kept);
	wl->ap.kept_keys++;
	b67_ap_kept_dirty(&wl->ap);
	dev_warn(&wl->core->dev, "key of slot %u kept for %u frames in flight\n",
		 slot, frames);
}

/*
 * A pairwise key at @entry, of b67_key_pair_get(), with the words that name it,
 * for the frames that the hardware decrypts and those it encrypts
 */
static int b67_key_sta_on(struct b67_wl *wl, struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key, unsigned int entry,
			  u8 algo)
{
	struct b67_sta *s = b67_sta_priv(sta);
	int err;

	wl->ap.key_entry[s->slot] = entry;
	s->key = b67_key_word(s->slot, entry, algo);
	WRITE_ONCE(wl->rx_algo[entry], algo);
	WRITE_ONCE(wl->rx_mic[entry], key->icv_len);
	/* Before the bit: b67_rx_decrypted(), b67_rx_amsdu_mic() */
	smp_wmb();
	set_bit(entry, wl->rx_keys);
	err = b67_key_sta(wl, sta, key, algo);
	if (!err)
		err = b67_sta_link(wl, sta, true);
	if (err) {
		b67_key_sta_clear(wl, sta);
		return err;
	}
	key->hw_key_idx = entry;
	b67_tx_key(wl->tx, s->slot, key);
	return 0;
}

/*
 * A slot's new key that waited for the frames in flight of the one before,
 * once they are done (ax_ptk0): in its own entries, which the words name from
 * now on, and the old ones cleared. No frame that mac80211 gave the
 * new key was posted while it waited (b67_tx_key()), and those of the old key
 * that come back are not posted again (b67_tx_over()): none goes out with the
 * other key, as mac80211's NL80211_EXT_FEATURE_CAN_REPLACE_PTK0 asks.
 */
static void b67_key_sta_switch(struct b67_wl *wl, struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct ieee80211_key_conf *key = s->key_next;
	unsigned int old = wl->ap.key_entry[s->slot];
	int err;

	s->key_next = NULL;
	err = b67_key_sta_on(wl, sta, key, key->hw_key_idx,
			     b67_key_algo(key));
	b67_key_put(wl, old, NULL);
	b67_key_pair_free(wl, old);
	if (err) {
		dev_err(&wl->core->dev, "key of slot %u not switched (%d)\n",
			s->slot, err);
		return;
	}
	wl->ap.keys_switched++;
}

/*
 * With the mutex held: what was kept for frames that are done now, and the keys
 * that waited for them. Returns whether it was all.
 */
static bool b67_kept_free(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	struct ieee80211_sta *sta;
	struct b67_sta *s;
	unsigned int slot, i;
	int err;

	for_each_set_bit(slot, ap->key_kept, B67_STAS) {
		s = ap->sta[slot];
		if (!s || b67_tx_key_pending(wl->tx, slot))
			continue;
		sta = b67_sta_to_sta(s);
		__clear_bit(slot, ap->key_kept);
		if (s->key_next) {
			b67_key_sta_switch(wl, sta);
			continue;
		}
		err = b67_key_sta_clear(wl, sta);
		if (err)
			dev_err(&wl->core->dev, "key of slot %u not cleared in order (%d)\n",
				slot, err);
	}
	for_each_set_bit(slot, ap->kept, B67_STAS) {
		if (b67_tx_slot_pending(wl->tx, slot))
			continue;
		__clear_bit(slot, ap->kept);
		b67_sta_free(wl, slot);
	}
	for (i = 0; i < ARRAY_SIZE(ap->group_kept); i++)
		if (ap->group_kept[i])
			b67_key_group_sync(wl, i ? B67_SLOT_BE_BSS(i - 1) :
						   B67_TXH_SLOT_SELF);
	return !memchr_inv(ap->group_kept, 0, sizeof(ap->group_kept)) &&
	       bitmap_empty(ap->kept, B67_STAS) &&
	       bitmap_empty(ap->key_kept, B67_STAS);
}

/* In jobs_work, which the TX statuses queue again until it is done */
void b67_ap_kept(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;

	if (!test_bit(B67_AP_KEPT, &ap->dirty))
		return;
	mutex_lock(&wl->mutex);
	if (b67_peers_on(wl) && wl->tuned && b67_kept_free(wl))
		clear_bit(B67_AP_KEPT, &ap->dirty);
	mutex_unlock(&wl->mutex);
}

/*
 * The station jobs, in process context, as they are set rather than at the next
 * interrupt; each takes wl->mutex and may MAC-suspend, which the interrupt
 * thread no longer does for them. A job that cannot be done yet, while the
 * channel changes or with no AP, keeps its bit, and is queued again by
 * b67_ap_jobs(): at the up, at the end of a channel set, at the AP's start, at
 * the station interface's add and after TX statuses. A plain work on mac80211's
 * queue, as the others, and not wiphy work, which would wait behind b67_flush()
 * under the wiphy lock.
 */
static void b67_jobs_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl, jobs_work);

	b67_ap_links(wl);
	b67_ap_rates(wl);
	b67_ap_kept(wl);
}

/* Any context: a station job to be done */
void b67_ap_job(struct b67_ap *ap, unsigned int job)
{
	struct b67_wl *wl = container_of(ap, struct b67_wl, ap);

	set_bit(job, &ap->dirty);
	ieee80211_queue_work(wl->hw, &wl->jobs_work);
}

/* Any context: the jobs left to be done, once they may be */
void b67_ap_jobs(struct b67_wl *wl)
{
	if (READ_ONCE(wl->ap.dirty) & B67_AP_JOBS)
		ieee80211_queue_work(wl->hw, &wl->jobs_work);
}

static int b67_key_sta_set(struct b67_wl *wl, struct ieee80211_sta *sta,
			   struct ieee80211_key_conf *key, u8 algo)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_ap *ap = &wl->ap;
	unsigned int entry;
	u8 slot = s->slot;
	bool kept;

	if (key->keyidx)
		return -EOPNOTSUPP;
	b67_kept_free(wl);
	kept = test_bit(slot, ap->key_kept);
	if (kept && (!b67_modparam_ax_ptk0 || s->key_next)) {
		ap->keys_refused++;
		return -EOPNOTSUPP;
	}
	entry = b67_key_pair_get(wl);
	if (!entry)
		return -EOPNOTSUPP;
	if (b67_modparam_ax_ptk0 && s->rekeyed)
		ap->keys_replaced++;
	if (kept) {
		/* Not used before the switch (b67_key_sta_switch()) */
		s->key_next = key;
		key->hw_key_idx = entry;
		ap->keys_waited++;
		return 0;
	}
	return b67_key_sta_on(wl, sta, key, entry, algo);
}

/*
 * The group key of the station interface's AP on the 802.11be cores: the
 * default key words, by key ID, name its entry, as stock's code has it, and
 * the microcode takes it for the group frames of a transmitter with a row (its
 * code, RX_TA_SEARCH). The AP's alone has to come from there: a BSS of ours
 * receives no group frames, and those of its clients to the DS are unicast.
 */
static void b67_key_mgd_group(struct b67_wl *wl, u8 keyidx,
			      const struct ieee80211_key_conf *key, u8 algo)
{
	u16 word = wl->chip->regs->shm_keyw + 2 * keyidx;
	unsigned int entry = B67_KEY_MGD_GROUP(keyidx);

	clear_bit(entry, wl->rx_keys);
	b67_shm_write16(wl, B67_SHM_SHARED, word, 0);
	b67_key_put(wl, entry, key);
	if (!key)
		return;
	WRITE_ONCE(wl->rx_algo[entry], algo);
	WRITE_ONCE(wl->rx_mic[entry], key->icv_len);
	/* Before the bit: b67_rx_decrypted(), b67_rx_amsdu_mic() */
	smp_wmb();
	set_bit(entry, wl->rx_keys);
	b67_shm_write16(wl, B67_SHM_SHARED, word, b67_key_word(0, entry, algo));
}

static int b67_key_mgd_group_set(struct b67_wl *wl,
				 struct ieee80211_key_conf *key, u8 algo)
{
	if (key->keyidx >= B67_KEYWS_DEFAULT)
		return -EOPNOTSUPP;
	b67_key_mgd_group(wl, key->keyidx, key, algo);
	key->hw_key_idx = B67_KEY_MGD_GROUP(key->keyidx);
	return 0;
}

/*
 * Robust management frames that the MAC encrypts, which mac80211 gives the key
 * for: those of an AP to a station, with CCMP (FULL.md 7.108 [M]: ADDBA, SA
 * Query and deauthentication frames in the class of management frames). The
 * stock driver encrypted them in software (ciphers.md 5.1 [M]), and so does
 * mac80211 with the other ciphers and as a station, which were not tried.
 */
static bool b67_key_mgmt(const struct ieee80211_vif *vif,
			 const struct ieee80211_key_conf *key, u8 algo)
{
	return vif->type == NL80211_IFTYPE_AP &&
	       key->flags & IEEE80211_KEY_FLAG_PAIRWISE &&
	       algo == B67_KEYW_ALGO_CCMP;
}

static int b67_key_set(struct b67_wl *wl, struct ieee80211_vif *vif,
		       struct ieee80211_sta *sta,
		       struct ieee80211_key_conf *key)
{
	bool pairwise = key->flags & IEEE80211_KEY_FLAG_PAIRWISE;
	struct b67_bss *bss = b67_vif_bss(vif);
	u8 algo = b67_key_algo(key);
	bool mgd;
	int err;

	if (pairwise && sta)
		b67_sta_mic(wl, sta, key);
	/* A BIGTK (802.11-2020 key IDs 6 and 7): BIP, mac80211's */
	if (key->keyidx == 6 || key->keyidx == 7)
		b67_ap_bigtk(wl, vif, true);
	if (!b67_modparam_ax_hwcrypt || !algo ||
	    (vif->type != NL80211_IFTYPE_AP &&
	     vif->type != NL80211_IFTYPE_STATION) || pairwise != !!sta)
		return -EOPNOTSUPP;
	/*
	 * Where the group key of another BSS would be is not known on AX, nor
	 * where a STA's group key for the frames it receives would be
	 * (sta-mode.md row 12 [U], S-9): mac80211 has those. The STA's pairwise
	 * key is as that of a client of an AP (row 12 [I]). The 802.11be cores
	 * have it in the link record of the BSS, as the first one's: a station
	 * of the second BSS got its group frames so, also after a new key [hw].
	 * They also have a place for the STA's group key (b67_key_mgd_group()).
	 */
	mgd = vif->type == NL80211_IFTYPE_STATION;
	if (!pairwise && !wl->chip->be && (mgd || bss != wl->ap.first))
		return -EOPNOTSUPP;

	/*
	 * The group frames in flight go out with the key word of then: those
	 * posted with the key of before first, also after their DTIM, for as
	 * long as a flush; newer ones wait for this key
	 */
	if (!pairwise && !mgd) {
		b67_tx_key_wait(wl->tx, bss->idx, true);
		if (b67_gtk_on(wl, bss))
			b67_tx_wait(wl->tx, bss->slot, B67_TX_WAIT_KEY,
				    msecs_to_jiffies(B67_FLUSH_MS));
	}
	mutex_lock(&wl->mutex);
	if (!wl->tuned || (pairwise && !b67_peers_on(wl)))
		err = -EOPNOTSUPP;
	else if (pairwise)
		err = b67_key_sta_set(wl, sta, key, algo);
	else if (mgd)
		err = b67_key_mgd_group_set(wl, key, algo);
	else
		err = b67_key_group_set(wl, bss, key);
	mutex_unlock(&wl->mutex);
	if (!pairwise && !mgd)
		b67_tx_key_wait(wl->tx, bss->idx, false);
	if (!err) {
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV;
		if (!b67_key_mgmt(vif, key, algo))
			key->flags |= IEEE80211_KEY_FLAG_SW_MGMT_TX;
	} else if (err != -EOPNOTSUPP) {
		dev_err(&wl->core->dev, "key %u not set (%d)\n", key->keyidx,
			err);
	}
	return err;
}

static void b67_key_clear(struct b67_wl *wl, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key)
{
	struct b67_sta *s;
	unsigned int frames;
	int err = 0;

	/* The station interface sends no frames with its AP's group key */
	if (!sta && vif->type == NL80211_IFTYPE_STATION) {
		mutex_lock(&wl->mutex);
		if (wl->up)
			b67_key_mgd_group(wl, key->keyidx, NULL, 0);
		mutex_unlock(&wl->mutex);
		return;
	}
	if (!sta) {
		b67_key_group_clear(wl, b67_vif_bss(vif), key);
		return;
	}
	s = b67_sta_priv(sta);
	/*
	 * A key that waits for the switch (ax_ptk0) goes with nothing of the
	 * hardware's; under the mutex, as the switch is
	 */
	if (b67_modparam_ax_ptk0) {
		mutex_lock(&wl->mutex);
		if (s->key_next == key) {
			s->key_next = NULL;
			b67_key_pair_free(wl, key->hw_key_idx);
			wl->ap.keys_cancelled++;
			key = NULL;
		}
		mutex_unlock(&wl->mutex);
		if (!key)
			return;
	}
	b67_tx_key(wl->tx, s->slot, NULL);
	b67_flush(wl, s->slot, -1);
	mutex_lock(&wl->mutex);
	/* Not with another key; those of a session have its numbers */
	b67_tx_drop(wl->tx, s->slot);
	WRITE_ONCE(s->rekeyed, true);
	frames = b67_tx_key_pending(wl->tx, s->slot);
	if (frames)
		b67_key_sta_keep(wl, s->slot, frames);
	else
		err = b67_key_sta_clear(wl, sta);
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "key %u of slot %u not cleared in order (%d)\n",
			key->keyidx, s->slot, err);
}

static int b67_set_key(struct b67_wl *wl, enum set_key_cmd cmd,
		       struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		       struct ieee80211_key_conf *key)
{
	if (cmd == SET_KEY)
		return b67_key_set(wl, vif, sta, key);
	b67_key_clear(wl, vif, sta, key);
	return 0;
}

/* In a down, if no frames in flight have keys, or with the MAC suspended */
void b67_key_table_clear(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < wl->chip->keys; i++)
		b67_key_write(wl, i, NULL);
	for (i = 0; i < B67_KEYWS_DEFAULT + wl->chip->amt_entries; i++)
		b67_shm_write16(wl, B67_SHM_SHARED,
				wl->chip->regs->shm_keyw + 2 * i, 0);
}

void b67_keys_clear(struct b67_wl *wl)
{
	b67_key_table_clear(wl);
	bitmap_zero(wl->ap.kept, B67_STAS);
	bitmap_zero(wl->ap.key_kept, B67_STAS);
	memset(wl->ap.group_kept, 0, sizeof(wl->ap.group_kept));
	/* Nor does a pair rest: the next up's RX ring begins anew */
	bitmap_zero(wl->ap.key_pairs, B67_KEY_PAIRS);
	bitmap_zero(wl->ap.key_rests, B67_KEY_PAIRS);
	memset(wl->ap.key_entry, 0, sizeof(wl->ap.key_entry));
}

/*
 * The channel survey (mac/survey.md): from the ucode's counters of its own TX
 * time, of the RX time of frames to the BSS and of the RX-side busy time, in
 * us. They run free: the host never writes them and a read does not clear
 * them (1, 2.2). Whether a reset zeroes them is not known, so an interval is
 * within an up. Each interval between two reads goes to the control channel
 * of the chanspec it was on. The counters stop in a switch (1, item 3), so an
 * interval ends before each switch, of a visit or not, and the next begins
 * after it: the time of a switch is of no channel. The TSF, read right after
 * the counters as stock does, gives the time. With wl->mutex.
 */
#define B67_SURVEY_TRIES		3

/* High half, low half, high half: the value if both highs are the same (1) */
static int b67_survey_ctr(struct b67_wl *wl, u16 offset, u32 *val)
{
	u16 high = b67_shm_read16(wl, B67_SHM_SHARED, offset + 2);
	unsigned int i;
	u16 low, again;

	for (i = 0; i < B67_SURVEY_TRIES; i++) {
		low = b67_shm_read16(wl, B67_SHM_SHARED, offset);
		again = b67_shm_read16(wl, B67_SHM_SHARED, offset + 2);
		if (again == high) {
			*val = (u32)high << 16 | low;
			return 0;
		}
		high = again;
	}
	return -EIO;
}

static int b67_survey_read(struct b67_wl *wl, struct b67_survey_at *at)
{
	const struct b67_regs *regs = wl->chip->regs;
	int err;

	err = b67_survey_ctr(wl, regs->shm_survey_tx, &at->tx);
	if (!err)
		err = b67_survey_ctr(wl, regs->shm_survey_bss_rx,
				     &at->bss_rx);
	if (!err)
		err = b67_survey_ctr(wl, regs->shm_survey_rx_busy,
				     &at->rx_busy);
	if (!err)
		b67_tsf_read(wl, &at->tsf);
	return err;
}

/* The channel of the band that is the control channel of @chanspec, or -1 */
static int b67_survey_idx(const struct b67_wl *wl, u16 chanspec)
{
	unsigned int bw = FIELD_GET(B67_CHANSPEC_BW, chanspec), num, i;

	if (bw < B67_CHANSPEC_BW_20 || bw > B67_CHANSPEC_BW_160)
		return -1;
	num = FIELD_GET(B67_CHANSPEC_CHAN, b67_phy_ax_primary(chanspec));
	for (i = 0; i < wl->sband.n_channels; i++)
		if (FIELD_GET(B67_CHANSPEC_CHAN, wl->channels[i].hw_value) ==
		    num)
			return i;
	return -1;
}

/*
 * The background noise sample (mac/survey.md 5.2), as stock takes it at each
 * tick: the block zeroed, maccommand 0x10, then macintstatus bit 18, which
 * the host acks. It reads the block a median of 1.72 ms after the command,
 * never sooner than 1.34 ms, and always after bit 18: P0 high, low, high,
 * then, if bit 15 of its high half is clear (a valid sample [I]), P1 low and
 * high. A sample is of the channel of the interval of the survey it was asked
 * in, and is given up at a switch. A channel keeps the samples of one
 * chanspec, the last it was sampled on: the block rises with the width (5.2),
 * so those of a scan's visit at 20 MHz and those of the channel in use at
 * 80 MHz are not averaged together. With wl->mutex.
 *
 * Stock asks once a tick and does not ask again (5.2). Here a sample that
 * gives no value is asked again at once, up to B67_NOISE_TRIES in a row: one
 * without bit 18 when it is read, with bit 15 (an aborted sample, more often
 * on busy air [I]), of 0, or torn. A visit of a scan has one interval, and
 * after one scan 4 of the 8 channels it visited besides the one in use had
 * no noise [M impl].
 */
/* Two ms at least, as a delayed work can run up to a jiffy sooner */
#define B67_NOISE_WAIT			(msecs_to_jiffies(2) + 1)
/*
 * As many as a visit of a scan holds: mac80211's, of 30 ms before its probe
 * requests and 30 after them, took 72 to 92 ms [M impl], and each sample takes
 * B67_NOISE_WAIT, 10 to 20 ms at HZ 100
 */
#define B67_NOISE_TRIES			4
/*
 * 10 log10(P) - 142 dBm per core [I]: the offset is fitted at 5 GHz 80 MHz
 * alone, against stock's floor per antenna (sd 0.8 dB). How it goes with the
 * width and the gain is not known: the power is some 8 dB lower at 5 GHz
 * 20 MHz than at 80 MHz (5.2).
 */
#define B67_NOISE_OFFSET		(-14200)	/* In 1/100 dB */

/* Of a power that is not 0, in 1/100 dBm: intlog10() is log10 in 8.24 */
static int b67_noise_cdbm(u32 p)
{
	return (int)(((u64)intlog10(p) * 1000 + BIT_ULL(23)) >> 24) +
	       B67_NOISE_OFFSET;
}

/* A sample of the channel of the interval, which is on */
static void b67_noise_ask(struct b67_wl *wl)
{
	unsigned int i;

	/* That of a sample given up on */
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_NOISESAMPLE_OK);
	for (i = 0; i < B67_NOISE_HALVES; i++)
		b67_shm_write16(wl, B67_SHM_SHARED,
				wl->chip->regs->shm_noise + 2 * i, 0);
	b67_write32(wl, B67_MMIO_MACCMD, B67_MACCMD_BGNOISE);
	wl->noise_idx = wl->survey_idx;
	wl->noise_chanspec = wl->survey_chanspec;
	wl->noise_at = jiffies;
	wl->noise_tries++;
	ieee80211_queue_delayed_work(wl->hw, &wl->noise_work, B67_NOISE_WAIT);
}

/*
 * The first sample of an interval, if none is asked. The stock driver never
 * gives B67_MACCMD_BGNOISE on the 802.11be cores, whose PHY measures the noise
 * by itself (phy_be_watch.c).
 */
static void b67_noise_start(struct b67_wl *wl)
{
	if (wl->survey_idx < 0 || wl->noise_idx >= 0 ||
	    !b67_cap(wl, B67_CAP_NOISE))
		return;
	wl->noise_tries = 0;
	b67_noise_ask(wl);
}

static bool b67_noise_due(const struct b67_wl *wl)
{
	return !time_before(jiffies, wl->noise_at + B67_NOISE_WAIT);
}

/* A sample of the channel @idx, taken on @chanspec, in 1/100 dBm */
static void b67_noise_add(struct b67_wl *wl, int idx, u16 chanspec, int cdbm)
{
	struct b67_survey *s = &wl->survey[idx];

	if (s->noise_chanspec != chanspec) {
		s->noise_chanspec = chanspec;
		s->noise_n = 0;
		s->noise_pos = 0;
	}
	s->noise[s->noise_pos] = cdbm;
	s->noise_pos = (s->noise_pos + 1) % B67_NOISE_SAMPLES;
	if (s->noise_n < B67_NOISE_SAMPLES)
		s->noise_n++;
	wl->noise_samples++;
}

/* What the PHY measured by itself on the channel that the core is on */
void b67_survey_noise(struct b67_wl *wl, int cdbm)
{
	lockdep_assert_held(&wl->mutex);
	if (wl->survey_idx >= 0)
		b67_noise_add(wl, wl->survey_idx, wl->survey_chanspec, cdbm);
}

/*
 * The sample asked, if it is due: the mean of its valid cores. Returns whether
 * it was due and gave no value.
 */
static bool b67_noise_take(struct b67_wl *wl)
{
	const u16 noise = wl->chip->regs->shm_noise;
	int cdbm, idx = wl->noise_idx;
	u32 p0, p1;

	if (idx < 0 || !b67_noise_due(wl))
		return false;
	wl->noise_idx = -1;
	if (!(b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) &
	      B67_IRQ_NOISESAMPLE_OK)) {
		wl->noise_missed++;
		return true;
	}
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_NOISESAMPLE_OK);
	if (b67_survey_ctr(wl, noise, &p0)) {
		wl->noise_torn++;
		return true;
	}
	if (!p0) {
		wl->noise_empty++;
		return true;
	}
	if (p0 & B67_NOISE_INVALID) {
		wl->noise_aborted++;
		return true;
	}
	cdbm = b67_noise_cdbm(p0);
	p1 = b67_shm_read16(wl, B67_SHM_SHARED, noise + 4);
	p1 |= (u32)b67_shm_read16(wl, B67_SHM_SHARED, noise + 6) << 16;
	/* The spec has bit 15 of P0 alone: such a P1 is left out as P0 is */
	if (p1 && !(p1 & B67_NOISE_INVALID))
		cdbm = DIV_ROUND_CLOSEST(cdbm + b67_noise_cdbm(p1), 2);
	b67_noise_add(wl, idx, wl->noise_chanspec, cdbm);
	return false;
}

/* The mean of a channel's samples, in dBm */
static s8 b67_noise_dbm(const struct b67_survey *s)
{
	int sum = 0;
	unsigned int i;

	for (i = 0; i < s->noise_n; i++)
		sum += s->noise[i];
	return clamp_val(DIV_ROUND_CLOSEST(sum, s->noise_n * 100), S8_MIN,
			 S8_MAX);
}

/*
 * At an up: the channels' times and noise, and the counts of the survey and of
 * its samples, start anew, so that a new BSS does not report those of the run
 * before
 */
static void b67_survey_reset(struct b67_wl *wl)
{
	memset(wl->survey, 0, sizeof(wl->survey));
	wl->survey_idx = -1;
	wl->survey_drops = 0;
	wl->noise_idx = -1;
	memset(&wl->noise_stats, 0, sizeof(wl->noise_stats));
}

/*
 * An interval on @chanspec, which the core is tuned to and receives on, with
 * a noise sample of it
 */
void b67_survey_begin(struct b67_wl *wl, u16 chanspec)
{
	wl->survey_idx = b67_survey_idx(wl, chanspec);
	wl->survey_chanspec = chanspec;
	if (wl->survey_idx >= 0 && b67_survey_read(wl, &wl->survey_at)) {
		wl->survey_idx = -1;
		wl->survey_drops++;
	}
	b67_noise_start(wl);
}

/*
 * The end of the interval, which goes to its channel; with @again, the next
 * begins there at once. An interval is not taken if a read fails, or if the
 * TSF went back or on by 2^32 us or more, in which a counter may have wrapped
 * (1). The counters' deltas are modulo 2^32. Each is no more than the time,
 * as the busy time, of own TX and the RX side, is not when they overlap (3.2).
 */
void b67_survey_end(struct b67_wl *wl, bool again)
{
	struct b67_survey_at now, *at = &wl->survey_at;
	int idx = wl->survey_idx;
	u32 tx, bss_rx, rx_busy;
	struct b67_survey *s;
	u64 us;

	/* Before a switch, the noise sample now or never */
	if (!again) {
		b67_noise_take(wl);
		if (wl->noise_idx >= 0)
			wl->noise_given_up++;
		wl->noise_idx = -1;
	}
	if (idx < 0)
		return;
	wl->survey_idx = -1;
	if (b67_survey_read(wl, &now)) {
		wl->survey_drops++;
		return;
	}
	/* A TSF that went back is more than U32_MAX on too */
	us = now.tsf - at->tsf;
	if (us > U32_MAX) {
		wl->survey_drops++;
	} else {
		s = &wl->survey[idx];
		tx = now.tx - at->tx;
		bss_rx = now.bss_rx - at->bss_rx;
		rx_busy = now.rx_busy - at->rx_busy;
		s->time += us;
		s->tx += min_t(u64, tx, us);
		s->bss_rx += min_t(u64, bss_rx, us);
		s->busy += min_t(u64, (u64)tx + rx_busy, us);
	}
	if (again) {
		*at = now;
		wl->survey_idx = idx;
	}
}

/*
 * The times of a channel in ms, up to now for the channel the core is on, and
 * the mean of its last valid noise samples, of one chanspec (mac/survey.md
 * 5.2, 6). What the two counters of 80 MHz alone count, for the extension
 * busy time, is a weak inference (1, item 7; 6). nl80211's dump passes the
 * same @survey for each channel, as the one before left it, so all of it is
 * written.
 */
static int b67_op_get_survey(struct ieee80211_hw *hw, int idx,
			     struct survey_info *survey)
{
	struct b67_wl *wl = hw->priv;
	const struct b67_survey *s;

	if (idx < 0 || idx >= wl->sband.n_channels)
		return -ENOENT;
	memset(survey, 0, sizeof(*survey));
	survey->channel = &wl->channels[idx];
	mutex_lock(&wl->mutex);
	if (idx == wl->survey_idx)
		b67_survey_end(wl, true);
	s = &wl->survey[idx];
	if (s->time) {
		survey->filled = SURVEY_INFO_TIME | SURVEY_INFO_TIME_TX |
				 SURVEY_INFO_TIME_BSS_RX |
				 SURVEY_INFO_TIME_BUSY;
		survey->time = div_u64(s->time, USEC_PER_MSEC);
		survey->time_tx = div_u64(s->tx, USEC_PER_MSEC);
		survey->time_bss_rx = div_u64(s->bss_rx, USEC_PER_MSEC);
		survey->time_busy = div_u64(s->busy, USEC_PER_MSEC);
	}
	if (s->noise_n) {
		survey->filled |= SURVEY_INFO_NOISE_DBM;
		survey->noise = b67_noise_dbm(s);
	}
	if (wl->up && idx == b67_survey_idx(wl, wl->chanspec))
		survey->filled |= SURVEY_INFO_IN_USE;
	mutex_unlock(&wl->mutex);
	return 0;
}

/*
 * Stock's tick (mac/survey.md 1 item 2, 5.2), far less than the 71.6 min in
 * which a counter wraps (1)
 */
#define B67_SURVEY_PERIOD		HZ

/*
 * An interval ends and the next begins, or one begins after a read that
 * failed, on a core that is tuned; and a noise sample
 */
static void b67_survey_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(to_delayed_work(work), struct b67_wl,
					 survey_work);

	mutex_lock(&wl->mutex);
	if (wl->survey_idx >= 0)
		b67_survey_end(wl, true);
	else if (wl->tuned)
		b67_survey_begin(wl, b67_phy_chanspec(wl));
	b67_noise_start(wl);
	b67_ul_tick(wl);
	mutex_unlock(&wl->mutex);
	ieee80211_queue_delayed_work(wl->hw, &wl->survey_work,
				     B67_SURVEY_PERIOD);
}

static void b67_noise_work(struct work_struct *work)
{
	struct b67_wl *wl = container_of(to_delayed_work(work), struct b67_wl,
					 noise_work);

	mutex_lock(&wl->mutex);
	/* That of a sample given up on can run before this one's is due */
	if (wl->noise_idx >= 0 && !b67_noise_due(wl))
		ieee80211_queue_delayed_work(wl->hw, &wl->noise_work,
					     wl->noise_at + B67_NOISE_WAIT -
					     jiffies);
	else if (b67_noise_take(wl) && wl->survey_idx >= 0 &&
		 wl->noise_tries < B67_NOISE_TRIES)
		b67_noise_ask(wl);
	mutex_unlock(&wl->mutex);
}

static void b67_dump(struct b67_wl *wl, bool clocked);

/*
 * mac80211's restart replays its interfaces, stations and keys from nothing
 * (ieee80211_reconfig()): forget them, as their removal would, without the
 * hardware, which is down. The stop has given back the frames in flight and
 * held (b67_tx_stop()) and cleared the core's keys and the kept slots and
 * keys (b67_keys_clear()); the up clears the rest of the TX state
 * (b67_tx_init()). Kept: the association requests (ap.assoc[]), of stations
 * that mac80211 replays, and the counts of the rate records, as over any
 * down. At a restart, so that mac80211's ops before its replay find nothing
 * to write, and at each start, for what those ops added: at a start of
 * mac80211's own, after its stop, there is nothing.
 */
static void b67_forget(struct b67_wl *wl)
{
	struct b67_ap *ap = &wl->ap;
	unsigned int i;

	mutex_lock(&wl->mutex);
	if (wl->twt)
		b67_twt_forget(wl);
	/* No callback of a start that waited: mac80211 stops it after its replay */
	bitmap_zero(ap->agg_waiting, B67_STAS);
	for_each_set_bit(i, ap->slots, B67_STAS) {
		if (ap->sta[i])
			ap->sta[i]->agg.waiting = 0;
		b67_tx_leave(wl->tx, i);
		b67_tx_sta(wl->tx, i, NULL);
		b67_sta_clear(wl, i);
		eth_zero_addr(ap->sta_addr[i]);
	}
	bitmap_zero(ap->kept, B67_STAS);
	bitmap_zero(ap->key_kept, B67_STAS);
	bitmap_zero(ap->rows, B67_STAS);
	bitmap_zero(ap->dozing, B67_STAS);
	for (i = 0; i < B67_MBSS; i++) {
		if (!ap->mbss[i])
			continue;
		ap->mbss[i]->on = false;
		ap->mbss[i]->key = B67_KEYW_NO_GROUP;
		WRITE_ONCE(ap->mbss[i]->tx, NULL);
		memset(ap->mbss[i]->gtk, 0, sizeof(ap->mbss[i]->gtk));
		ap->mbss[i] = NULL;
	}
	ap->on = false;
	if (ap->first) {
		memset(ap->first->gtk, 0, sizeof(ap->first->gtk));
		WRITE_ONCE(ap->first->dirty, 0);
	}
	ap->first = NULL;
	WRITE_ONCE(ap->dirty, 0);
	WRITE_ONCE(wl->mgd.vif, NULL);
	WRITE_ONCE(wl->mgd.on, false);
	bitmap_zero(wl->rx_keys, B67_RX_KEYS);
	b67_tx_visit(wl->tx, 0);
	mutex_unlock(&wl->mutex);
}

/* The body of mac80211's stop: once, as a restart's stop comes before it */
static void b67_stop(struct b67_wl *wl, enum b67_down_how how)
{
	if (!wl->started)
		return;
	b67_summary(wl);
	b67_down(wl, how);
	/*
	 * The interrupts are off and their thread has ended: the restart of a
	 * fatal error that waits is this up's, which is over
	 */
	wiphy_work_cancel(wl->hw->wiphy, &wl->watch.fatal.work);
	wiphy_work_cancel(wl->hw->wiphy, &wl->watch.replay_work);
	cancel_work_sync(&wl->jobs_work);
	cancel_work_sync(&wl->ap.ofdma.work);
	cancel_work_sync(&wl->ap.ul.work);
	cancel_work_sync(&wl->mgd.ps.work);
	cancel_delayed_work_sync(&wl->power_work);
	b67_pull_stop(wl);
	mutex_lock(&wl->mutex);
	b67_ofdma_reset(wl);
	b67_ul_reset(wl);
	b67_mgd_ps_stop(wl);
	/* mac80211 gives them anew after the next start: the up's are stock's */
	wl->qos_given = 0;
	wl->qos_due = 0;
	mutex_unlock(&wl->mutex);
	wl->started = false;
}

static void b67_watch_arm(struct b67_wl *wl, unsigned long delay)
{
	wiphy_delayed_work_queue(wl->hw->wiphy, &wl->watch.work, delay);
}

/* From the up's sample on */
static void b67_watch_start(struct b67_wl *wl)
{
	struct b67_watch *w = &wl->watch;
	struct b67_tx_progress p;

	b67_tx_progress(wl->tx, false, &p);
	w->status = p.status;
	w->since = jiffies;
	w->tbtts = READ_ONCE(wl->ap.beacon_tbtts);
	w->beacon_at = jiffies;
	w->fault = false;
	w->stalled = false;
	w->held = false;
	w->busy = false;
	b67_watch_arm(wl, msecs_to_jiffies(B67_TX_WATCH_MS));
}

/*
 * At mac80211's stop: in a restart, its own, which ends the restart. Also
 * at a start that failed, which mac80211 does not stop: it knows of it, and
 * ends its interfaces. The next start samples again, after a wedge too, as
 * its up is a new one; the row of the restarts stays, with its limits. No
 * b67_replay_work() comes to wake the queues that the restart stopped.
 */
static void b67_watch_stop(struct b67_wl *wl)
{
	struct b67_watch *w = &wl->watch;

	wiphy_delayed_work_cancel(wl->hw->wiphy, &w->work);
	w->state = B67_WATCH_ON;
	/* The next start, mac80211's own, loads the VASIP and SMC */
	w->fatal.keep = false;
	ieee80211_wake_queues(wl->hw);
}

static void b67_watch_wedge(struct b67_wl *wl, const char *why)
{
	struct b67_watch *w = &wl->watch;

	w->state = B67_WATCH_WEDGED;
	w->wedged++;
	dev_err(&wl->core->dev, "TX watchdog wedged: %s; no more restarts until the interfaces are down\n",
		why);
}

/*
 * mac80211's queues stopped, then the down, then mac80211's restart, which
 * waits for the wiphy lock. From ieee80211_restart_hw() to the end of its
 * replay mac80211 drops each frame it is given, which the MAC has
 * acknowledged: a station that said so that it dozes is taken for awake. So
 * it is called with the MAC off and all that came before handed up
 * (b67_core_down()), and what the up receives waits in its ring for the
 * replay's end (b67_replay_work()), as do the queues. If no reconfig_complete
 * comes in B67_TX_REPLAY_MS, the watch's alarm wedges it. A fast restart, at a
 * fatal error, is not one of the row, whose limits b67_fatal_work() has its
 * own for. Its down does not wait for the PSMs, which have stopped, and its up
 * keeps the VASIP and SMC, as stock's reinit at a fatal error, which follows
 * it within 11 ms and reloads nothing (rates-vht-he.md 8.5.1, 8.5.4 [M]).
 */
static void b67_restart(struct b67_wl *wl, enum b67_restart_why why)
{
	bool fast = why == B67_RESTART_FATAL_FAST;
	struct b67_watch *w = &wl->watch;

	if (!fast)
		w->row++;
	w->restarts++;
	w->last = jiffies;
	w->why = why;
	w->state = B67_WATCH_RESTARTING;
	if (why == B67_RESTART_STALL)
		dev_err(&wl->core->dev, "TX stall: restart %u, %u in a row\n",
			w->restarts, w->row);
	else if (fast)
		dev_err(&wl->core->dev, "microcode fatal error: restart %u at once\n",
			w->restarts);
	else
		dev_err(&wl->core->dev, "microcode fatal error: restart %u, %u in a row\n",
			w->restarts, w->row);
	ieee80211_stop_queues(wl->hw);
	synchronize_net();
	b67_stop(wl, fast ? B67_DOWN_FATAL : B67_DOWN_RESTART);
	w->fatal.keep = fast;
	b67_forget(wl);
	ieee80211_restart_hw(wl->hw);
	/* A sample that came due since runs next, as the alarm */
	wiphy_delayed_work_cancel(wl->hw->wiphy, &w->work);
	b67_watch_arm(wl, msecs_to_jiffies(B67_TX_REPLAY_MS));
}

/* Of the stalls' lines: 3 a minute (policy) */
static DEFINE_RATELIMIT_STATE(b67_stall_rs, 60 * HZ, 3);

/* The bytes of b67_watch_slots()'s text, for B67_STAS slots below 100 */
#define B67_WATCH_SLOTS			(16 + 4 * B67_STAS)

/* @slots as "slot 1 was" or "slots 0, 1 were", in @buf */
static void b67_watch_slots(char *buf, size_t size,
			    const unsigned long *slots)
{
	bool more = bitmap_weight(slots, B67_STAS) > 1;
	const char *sep = " ";
	unsigned int i;
	size_t len;

	len = scnprintf(buf, size, "%s", more ? "slots" : "slot");
	for_each_set_bit(i, slots, B67_STAS) {
		len += scnprintf(buf + len, size - len, "%s%u", sep, i);
		sep = ", ";
	}
	scnprintf(buf + len, size - len, " %s", more ? "were" : "was");
}

/*
 * A stall while stations have beamformed rates, or are users of DL OFDMA:
 * neither from now on, until the module is reloaded, so that the restart's
 * replay makes every station's rates without it and takes no users
 * (b67_ofdma_stays()). The microcode sounds a station for those rates alone,
 * and a user of DL OFDMA without them, and its sounding of an HE beamformee
 * wedged the MAC either way (rc.c's ax_txbf); with this, a beamformee's report
 * wedges it once at most. The line names every slot that had them: which
 * station's sounding wedged the MAC is not known here. A microcode fatal
 * error (@fatal) is such a wedge, seen at once. The 802.11be cores' UL OFDMA,
 * which has not run on the hardware, goes the same way.
 */
static void b67_watch_txbf(struct b67_wl *wl, bool fatal)
{
	const struct b67_ofdma *o = &wl->ap.ofdma;
	struct b67_watch *w = &wl->watch;
	struct b67_ap *ap = &wl->ap;
	char s[B67_WATCH_SLOTS];
	struct b67_sta *sta;
	unsigned int i;

	if (w->txbf_off)
		return;
	mutex_lock(&wl->mutex);
	b67_for_each_sta(ap, sta, i) {
		/* A user of the 802.11be cores' OFDMA */
		if (wl->chip->be &&
		    (sta->dl_link || b67_ul_user(&ap->ul, i)))
			w->txbf_mu = true;
		else if (!b67_rc_steered(&sta->rc))
			continue;
		__set_bit(i, w->txbf_slots);
	}
	for (i = 0; o->state != B67_OFDMA_OFF && i < o->layout->users; i++)
		if (b67_ofdma_sta(wl, i)) {
			__set_bit(o->slot[i], w->txbf_slots);
			w->txbf_mu = true;
		}
	mutex_unlock(&wl->mutex);
	if (bitmap_empty(w->txbf_slots, B67_STAS))
		return;
	w->txbf_fatal = fatal;
	/* The slots before the switch: b67_watch_dump() reads them after it */
	smp_store_release(&w->txbf_off, true);
	b67_watch_slots(s, sizeof(s), w->txbf_slots);
	dev_warn(&wl->core->dev, "Beamforming and DL OFDMA off until the module is reloaded: a %s while %s beamformed%s\n",
		 fatal ? "microcode fatal error" : "TX stall", s,
		 w->txbf_mu ? " or in OFDMA" : "");
}

/*
 * The limits of a restart of the row, at a stall or a fatal error (@fatal):
 * held, once counted, while the row is long and the last one recent. None is
 * the last for good: what the restarts did not help against may end by itself.
 */
static bool b67_watch_limits(struct b67_wl *wl, unsigned long now,
			     bool fatal)
{
	struct b67_watch *w = &wl->watch;
	unsigned int hold;

	if (w->row &&
	    time_after_eq(now, w->last + msecs_to_jiffies(B67_TX_CALM_MS)))
		w->row = 0;
	if (w->row < B67_TX_RESTARTS_HOLD)
		return true;
	hold = w->row < B67_TX_RESTARTS_MAX ? B67_TX_HOLD_MS : B67_TX_CALM_MS;
	if (time_after_eq(now, w->last + msecs_to_jiffies(hold)))
		return true;
	if (!w->held) {
		w->held = true;
		w->holds++;
		dev_err(&wl->core->dev, "%s: restart %u in a row held, to %u ms after the last\n",
			fatal ? "microcode fatal error" : "TX stall",
			w->row + 1, hold);
	}
	return false;
}

/*
 * A stall, for a reason @why or of all frames, counted once: dev_err, not
 * WARN, which is for the driver's bugs. The counts and the PSMs' state
 * (b67_dump()), nothing of the core's memory, so no key. Then the restart,
 * within the limits: held, once counted, while the row is long and the last
 * one recent.
 */
static void b67_watch_stall(struct b67_wl *wl,
			    const struct b67_tx_progress *p,
			    const char *why, unsigned long now)
{
	struct b67_watch *w = &wl->watch;

	if (!w->stalled) {
		w->stalled = true;
		w->stalls++;
		if (wl->bfgap)
			b67_bfgap_stall(wl);
		if (__ratelimit(&b67_stall_rs)) {
			if (why)
				dev_err(&wl->core->dev, "TX stall %u: %s, %u TX statuses since the up\n",
					w->stalls, why, p->status);
			else
				dev_err(&wl->core->dev, "TX stall %u: %u frames posted without a TX status for %u ms, %u TX statuses since the up\n",
					w->stalls, p->posted,
					jiffies_to_msecs(now - w->since),
					p->status);
			b67_dump(wl, true);
		}
		/* For another reason the MAC goes on */
		if (!why || w->unstopped)
			b67_watch_txbf(wl, false);
	}
	if (b67_watch_limits(wl, now, false))
		b67_restart(wl, B67_RESTART_STALL);
}

/*
 * Which kind of queue has waited too long for a status of its own, NULL if
 * none has: that of its last frame was lost, and nothing else lets it take
 * frames again (b67_txq_waits())
 */
static const char *b67_watch_queue(const struct b67_wl *wl,
				   const struct b67_tx_progress *p)
{
	unsigned int ms = B67_TX_QUEUE_MS;

	if (p->still * B67_TX_WATCH_MS >= ms)
		return "no TX status for a queue that waits for one, unicast";
	/* A TU is 1.024 ms */
	ms += B67_TX_QUEUE_DTIMS * wl->ap.beacon_int * wl->ap.dtim_period;
	if (p->group_still * B67_TX_WATCH_MS >= ms)
		return "no TX status for a queue that waits for one, group";
	return NULL;
}

/*
 * What an op or a work that failed has left, which nothing else repairs:
 * mac80211 ignores most errors, or has no way to be told. NULL if nothing.
 * The MAC that did not stop is off, or at work on its own, and what it was to
 * stop for is not done; that of a switch that failed has no channel; a half
 * of a power change leaves rates above the limit; and without the beacon of
 * the new channel none goes out after a move. Such an error is only left
 * behind where it happens: the restart here is its one repair.
 */
static const char *b67_watch_fault(const struct b67_wl *wl)
{
	if (READ_ONCE(wl->watch.unstopped))
		return "the MAC did not stop for a change";
	if (!wl->tuned)
		return "no channel after a switch that failed";
	if (READ_ONCE(wl->ax.power_stale))
		return "a change of the TX power that failed";
	if (b67_rx_dead(wl->rx))
		return "an RX FIFO that is dead";
	if (wl->ap.on && wl->ap.moved)
		return "no beacon for the channel moved to";
	return NULL;
}

/*
 * An AP with no frame in its rings has only its beacons to show that the
 * microcode runs. None for B67_WATCH_BEACONS intervals may also be the medium,
 * busy for that long: so the MAC is stopped for a moment, which microcode that
 * runs does, and which is a fault if it does not (b67_mac_suspend()). Not
 * where another fault or a visit holds the beacons.
 */
static void b67_watch_beacons(struct b67_wl *wl, unsigned long now)
{
	struct b67_watch *w = &wl->watch;
	struct b67_ap *ap = &wl->ap;

	mutex_lock(&wl->mutex);
	if (!ap->on || ap->beacons != w->beacons || wl->visit ||
	    b67_watch_fault(wl)) {
		w->beacons = ap->beacons;
		w->beacon_at = now;
	} else if (time_after_eq(now, w->beacon_at +
				 msecs_to_jiffies(B67_WATCH_BEACONS *
						  ap->beacon_int))) {
		w->beacon_at = now;
		if (!b67_mac_suspend(wl))
			b67_mac_resume(wl);
	}
	mutex_unlock(&wl->mutex);
}

/*
 * Whether the frames wait for the medium and not for the MAC: from the last
 * progress on the AP's beacons, which do not go through the rings, went out at
 * fewer than three of four TBTTs as well, a TU as 1 ms. That of microcode that
 * has stopped is a fault by then (b67_watch_beacons()). Without an AP it is
 * not known, and so it is a stall.
 */
static bool b67_watch_busy(const struct b67_wl *wl, unsigned long now)
{
	const struct b67_watch *w = &wl->watch;
	const struct b67_ap *ap = &wl->ap;
	unsigned int sent = READ_ONCE(ap->beacon_tbtts) - w->tbtts;

	return ap->on && 4 * sent * ap->beacon_int <
			 3 * jiffies_to_msecs(now - w->since);
}

/*
 * The medium is busy: a restart would only take away what goes out, so there
 * is none, and the next B67_TX_STALL_MS are looked at anew. But if nothing has
 * been sent for B67_TX_HOLD_MS, it may be the receiver that only takes it for
 * busy, which an init of the PHY may end: one restart then, and the next after
 * B67_TX_CALM_MS.
 */
static void b67_watch_medium(struct b67_wl *wl, unsigned long now)
{
	struct b67_watch *w = &wl->watch;
	unsigned int sent = READ_ONCE(wl->ap.beacon_tbtts) - w->tbtts;

	if (!w->busy) {
		w->busy = true;
		w->busy_at = w->since;
		w->busies++;
		if (__ratelimit(&b67_stall_rs))
			dev_warn(&wl->core->dev, "the medium is busy: no frame and the beacons of %u TBTTs went out in %u ms\n",
				 sent, jiffies_to_msecs(now - w->since));
	}
	w->since = now;
	w->tbtts += sent;
	if (time_after_eq(now, w->busy_at + msecs_to_jiffies(B67_TX_HOLD_MS)) &&
	    (!w->restarts || time_after_eq(now, w->last +
					   msecs_to_jiffies(B67_TX_CALM_MS))))
		b67_restart(wl, B67_RESTART_STALL);
}

/*
 * Each B67_TX_WATCH_MS while started, with the wiphy lock: between mac80211's
 * ops, and not in its replay, which holds the lock to its reconfig_complete.
 * A sample is progress if the count of TX statuses moved, or if no frame is in
 * the rings, but not while a queue waits for a status of its own for too long
 * (b67_watch_queue()); if none may go out: on a visit or in a switch's pause;
 * and at the end of a fault (b67_watch_fault()), but not while there is one.
 * Frames that wait from the last progress for ax_tx_watch_ms are a stall, if
 * not for a busy medium (b67_watch_busy()), and so is a fault that lasts that
 * long. In a restart it is the alarm.
 */
static void b67_tx_watch(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl, watch.work.work);
	unsigned int ms = READ_ONCE(modparam_ax_tx_watch_ms);
	struct b67_watch *w = &wl->watch;
	unsigned long now = jiffies;
	const char *fault, *why;
	struct b67_tx_progress p;

	switch (w->state) {
	case B67_WATCH_ON:
		break;
	case B67_WATCH_RESTARTING:
		b67_watch_wedge(wl, "the core not started again after the restart");
		return;
	case B67_WATCH_RESTARTED:
		b67_watch_wedge(wl, "mac80211's replay not completed after the restart");
		return;
	case B67_WATCH_WEDGED:
		return;
	}
	if (!wl->started)
		return;
	/* The starts of sessions that wait, also when no status comes */
	b67_agg_held(wl);
	if (ms)
		b67_watch_beacons(wl, now);
	b67_tx_progress(wl->tx, wl->ap.on && !wl->ap.moved, &p);
	fault = b67_watch_fault(wl);
	why = fault ?: b67_watch_queue(wl, &p);
	if (!ms || (!why && (p.status != w->status || !p.posted)) ||
	    (!fault && (w->fault || READ_ONCE(wl->visit) || p.paused))) {
		w->status = p.status;
		w->since = now;
		w->tbtts = READ_ONCE(wl->ap.beacon_tbtts);
		w->stalled = false;
		w->held = false;
		w->busy = false;
	} else if (time_after_eq(now, w->since + msecs_to_jiffies(ms))) {
		if (!fault && b67_watch_busy(wl, now))
			b67_watch_medium(wl, now);
		else
			b67_watch_stall(wl, &p, why, now);
	}
	w->fault = fault;
	if (w->state != B67_WATCH_ON)
		return;
	if (!fault && !w->stalled)
		b67_recalibrate(wl);
	b67_watch_arm(wl, msecs_to_jiffies(B67_TX_WATCH_MS));
}

/*
 * A microcode fatal error that the thread took (b67_fatal_irq()), with the
 * wiphy lock, between mac80211's ops: as stock, a restart at once, whose
 * replay keeps mac80211's BSSes, stations and keys. None while the watch is
 * not on: a restart or a stop is on its way, and the up after it unmasks the
 * bits again. Beyond B67_FATAL_FAST in B67_FATAL_FAST_MS, a stall's restart,
 * within the row's limits. Beamforming goes off as at a stall: a sounding of
 * an HE beamformee raises a fatal error (BFDIAG).
 */
static void b67_fatal_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl,
					 watch.fatal.work);
	struct b67_watch *w = &wl->watch;
	struct b67_fatal *f = &w->fatal;
	unsigned long now = jiffies, *oldest;

	if (w->state != B67_WATCH_ON || !wl->started || !wl->up) {
		f->ignored++;
		return;
	}
	b67_watch_txbf(wl, true);
	oldest = &f->fast_at[f->fast % B67_FATAL_FAST];
	if (f->fast >= B67_FATAL_FAST &&
	    time_before(now, *oldest + msecs_to_jiffies(B67_FATAL_FAST_MS))) {
		f->fallbacks++;
		dev_err(&wl->core->dev, "microcode fatal error: %u restarts at once in %u ms already, a stall's restart\n",
			B67_FATAL_FAST, B67_FATAL_FAST_MS);
		if (b67_watch_limits(wl, now, true))
			b67_restart(wl, B67_RESTART_FATAL);
		return;
	}
	*oldest = now;
	f->fast++;
	b67_restart(wl, B67_RESTART_FATAL_FAST);
}

/*
 * For the debugfs file restart: a restart with all that is associated, as at a
 * TX stall, or with @fast as at a microcode fatal error, of a core that works.
 * It counts in the row, as the watch's own.
 */
int b67_watch_test(struct b67_wl *wl, bool fast)
{
	struct b67_watch *w = &wl->watch;
	int err = 0;

	wiphy_lock(wl->hw->wiphy);
	if (w->state != B67_WATCH_ON || !wl->started || !wl->up) {
		err = -ENETDOWN;
	} else if (!b67_watch_limits(wl, jiffies, false)) {
		err = -EBUSY;
	} else if (fast) {
		spin_lock_irq(&wl->irq_lock);
		w->fatal.at = ktime_get_mono_fast_ns();
		spin_unlock_irq(&wl->irq_lock);
		b67_restart(wl, B67_RESTART_FATAL_FAST);
	} else {
		b67_restart(wl, B67_RESTART_STALL);
	}
	wiphy_unlock(wl->hw->wiphy);
	return err;
}

/*
 * The PSM-X debug words of a fatal error's log, 0x1D0 twice, into @buf: read
 * only if 0x1C0 has TIMER0, as stock's short log (rates-vht-he.md 8.5.3,
 * 8.5.4: not read at a GP0 of the main PSM); else "not read", not the zeros
 * they are kept as
 */
static const char *b67_fatal_xpos(char *buf, size_t size,
				  const struct b67_fatal_regs *r)
{
	if (!(r->psmx_status & B67_IRQ_TIMER0))
		return "not read";
	scnprintf(buf, size, "0x%08x 0x%08x", r->psmx_pos[0], r->psmx_pos[1]);
	return buf;
}

/* debugfs watch's lines of the fatal errors, with ax_fatal */
static void b67_fatal_dump(struct b67_wl *wl, struct seq_file *m)
{
	const struct b67_fatal *f = &wl->watch.fatal;
	char x[sizeof("0x00000000 0x00000000")];
	struct b67_fatal_regs r;
	unsigned int seen, alone;

	spin_lock_irq(&wl->irq_lock);
	seen = f->seen;
	alone = f->alone;
	r = f->regs;
	spin_unlock_irq(&wl->irq_lock);

	seq_printf(m, "microcode fatal errors (ax_fatal): a restart at once, at most %u in %u ms, else a stall's\n",
		   B67_FATAL_FAST, B67_FATAL_FAST_MS);
	seq_printf(m, "fatal errors %u\n", seen);
	seq_printf(m, "fatal restarts %u\n", f->fast);
	seq_printf(m, "fatal fallbacks %u\n", f->fallbacks);
	seq_printf(m, "fatal ignored %u\n", f->ignored);
	seq_printf(m, "PHY changed alone %u\n", alone);
	if (seen)
		seq_printf(m, "last fatal error: status 0x%08x, PSM-X status 0x%08x, PSM debug 0x%08x 0x%08x, PSM-X debug %s, PHY debug 0x%08x\n",
			   r.status, r.psmx_status, r.psm_pos[0], r.psm_pos[1],
			   b67_fatal_xpos(x, sizeof(x), &r), r.phy_debug);
}

/* debugfs watch, with the wiphy lock */
void b67_watch_dump(struct b67_wl *wl, struct seq_file *m)
{
	static const char *const states[] = {
		[B67_WATCH_ON] = "on",
		[B67_WATCH_RESTARTING] = "restarting",
		[B67_WATCH_RESTARTED] = "restarted",
		[B67_WATCH_WEDGED] = "wedged",
	};
	const struct b67_watch *w = &wl->watch;
	char s[B67_WATCH_SLOTS];

	seq_printf(m, "a stall after %u ms of frames posted without a TX status (ax_tx_watch_ms, 0 off), sampled each %u ms\n",
		   READ_ONCE(modparam_ax_tx_watch_ms), B67_TX_WATCH_MS);
	seq_printf(m, "state %s\n", states[w->state]);
	seq_printf(m, "stalls %u\n", w->stalls);
	seq_printf(m, "busy medium %u\n", w->busies);
	seq_printf(m, "restarts %u\n", w->restarts);
	seq_printf(m, "replayed %u\n", w->replayed);
	seq_printf(m, "holds %u\n", w->holds);
	seq_printf(m, "wedged %u\n", w->wedged);
	seq_printf(m, "in a row %u\n", w->row);
	/* Pairs with the release in b67_watch_txbf(): the slots are set */
	if (smp_load_acquire(&w->txbf_off)) {
		b67_watch_slots(s, sizeof(s), w->txbf_slots);
		seq_printf(m, "beamforming and DL OFDMA off: a %s while %s beamformed%s\n",
			   w->txbf_fatal ? "microcode fatal error" : "stall",
			   s, w->txbf_mu ? " or in OFDMA" : "");
	}
	if (w->restarts)
		seq_printf(m, "last restart %u ms ago\n",
			   jiffies_to_msecs(jiffies - w->last));
	if (modparam_ax_fatal)
		b67_fatal_dump(wl, m);
}

/*
 * A replay has ended, and mac80211 takes frames again: first those that came
 * in it, in order, so that it knows who dozes as its queues wake; then the RX
 * NAPI goes on, whose poll unmasks the M2M line
 */
static void b67_replay_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct b67_wl *wl = container_of(work, struct b67_wl,
					 watch.replay_work);

	b67_rx_last(wl);
	ieee80211_wake_queues(wl->hw);
	if (wl->twt)
		b67_twt_replayed(wl);
	local_bh_disable();
	napi_schedule(&wl->rx_napi);
	local_bh_enable();
}

/*
 * mac80211's replay of a restart has ended: from its sample on. mac80211 drops
 * frames until this has returned, so those of the replay wait for a work,
 * which gets the wiphy lock after it.
 */
static void b67_op_reconfig_complete(struct ieee80211_hw *hw,
				     enum ieee80211_reconfig_type type)
{
	struct b67_wl *wl = hw->priv;
	struct b67_watch *w = &wl->watch;
	u64 at;

	if (w->replay)
		wiphy_work_queue(hw->wiphy, &w->replay_work);
	w->replay = false;
	if (type != IEEE80211_RECONFIG_TYPE_RESTART ||
	    w->state != B67_WATCH_RESTARTED)
		return;
	w->state = B67_WATCH_ON;
	w->replayed++;
	if (w->why == B67_RESTART_STALL) {
		dev_info(&wl->core->dev, "TX stall: restart %u replayed in %u ms\n",
			 w->restarts, jiffies_to_msecs(jiffies - w->last));
	} else {
		spin_lock_irq(&wl->irq_lock);
		at = w->fatal.at;
		spin_unlock_irq(&wl->irq_lock);
		dev_info(&wl->core->dev, "microcode fatal error: restart %u replayed in %u ms, %llu ms after the error\n",
			 w->restarts, jiffies_to_msecs(jiffies - w->last),
			 div_u64(ktime_get_mono_fast_ns() - at, NSEC_PER_MSEC));
	}
	b67_watch_start(wl);
}

/*
 * Also the first op of mac80211's replay after a restart, which has no stop
 * before it: b67_restart() stops first, and so does a start that finds the
 * core started. Then what mac80211's ops added since is forgotten. In a
 * replay the queues stay stopped to b67_replay_work().
 */
static int b67_op_start(struct ieee80211_hw *hw)
{
	struct b67_wl *wl = hw->priv;
	struct b67_watch *w = &wl->watch;
	int err;

	w->replay = wl->started || w->state != B67_WATCH_ON;
	if (w->replay)
		ieee80211_stop_queues(hw);
	b67_stop(wl, B67_DOWN);
	b67_forget(wl);
	b67_ul_latch(wl);
	wl->started = true;
	err = b67_up(wl);
	/* The VASIP and SMC are kept by a fast restart's up alone */
	w->fatal.keep = false;
	if (err) {
		wl->started = false;
		b67_watch_stop(wl);
		return err;
	}
	kthread_unpark(wl->pull_task);
	if (w->state == B67_WATCH_ON) {
		b67_watch_start(wl);
	} else {
		/* Wedged: after the alarm, or mac80211's own restart */
		w->state = B67_WATCH_RESTARTED;
		b67_watch_arm(wl, msecs_to_jiffies(B67_TX_REPLAY_MS));
	}
	return 0;
}

static void b67_op_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct b67_wl *wl = hw->priv;

	b67_watch_stop(wl);
	b67_stop(wl, B67_DOWN);
}

/*
 * mac80211's flush: before a scan leaves the channel and at each return
 * (scan.c), off-channel (offchannel.c), at idle (iface.c), before and after a
 * deauthentication or disassociation (mlme.c), at a PTK rekey (key.c). As
 * ath11k's and iwlwifi mld's wait, until the frames posted have their status,
 * at most B67_FLUSH_MS: mac80211 holds the wiphy lock meanwhile. One
 * interface's frames are those of all queues (an AP's BSSes, or the station
 * interface; monitor interfaces inject on the same ones), so @vif and @queues
 * do not narrow it. The group queue only while a BSS is on: its frames go
 * after a DTIM, which there is none of once the BSS has ended
 * (b67_op_stop_ap() waits for them before).
 *
 * @drop: the frames held to be posted again (b67_tx_hold()) are dropped.
 * Those posted are waited for as without it: whether the hardware can take
 * a frame back from its rings is [needs hw fact] (dma.md has no cancel; the
 * only frames that come back unsent are tx.md's suppressed ones, with a
 * status).
 */
static void b67_op_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 u32 queues, bool drop)
{
	struct b67_wl *wl = hw->priv;
	unsigned int slot, pending;

	/* The Nulls and PS-Polls that wait for the work go first */
	if (b67_mgd_pm(wl)) {
		if (drop)
			b67_mgd_ps_drop(wl);
		flush_work(&wl->mgd.ps.work);
	}
	if (drop) {
		mutex_lock(&wl->mutex);
		for (slot = 0; slot < B67_STAS; slot++)
			b67_tx_drop(wl->tx, slot);
		mutex_unlock(&wl->mutex);
	}
	pending = b67_tx_wait(wl->tx, READ_ONCE(wl->ap.on) ?
				      B67_TX_WAIT_ALL : B67_TX_WAIT_UNICAST,
			      -1, msecs_to_jiffies(B67_FLUSH_MS));
	if (pending)
		dev_warn_ratelimited(&wl->core->dev, "flush: %u frames left in flight\n",
				     pending);
}

/*
 * At a station's de-authorisation, before its keys go (sta_info.c), in place
 * of mac80211's flush of all queues: its held frames are dropped, and those
 * posted are waited for, as in b67_op_flush(). Its removal waits again
 * (b67_sta_remove()), for the frames posted after this.
 */
static void b67_op_flush_sta(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif,
			     struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_wl *wl = hw->priv;

	mutex_lock(&wl->mutex);
	b67_tx_drop(wl->tx, s->slot);
	mutex_unlock(&wl->mutex);
	b67_flush(wl, s->slot, -1);
}

static int b67_bss_power(const struct ieee80211_vif *vif, bool on, int power)
{
	if (vif && on && vif->bss_conf.txpower != INT_MIN)
		return min(power, vif->bss_conf.txpower);
	return power;
}

/*
 * The least of the started BSSes' and the station interface's, INT_MAX if
 * none, with the mutex held. The station interface's is of its channel and
 * its AP's constraint, and stays in mac80211 once it has left the AP, with
 * no BSSID then.
 */
static int b67_bsses_power(const struct b67_wl *wl)
{
	const struct ieee80211_vif *sta = wl->mgd.vif;
	const struct b67_ap *ap = &wl->ap;
	int power;
	unsigned int n;

	power = b67_bss_power(ap->first ? ap->first->vif : NULL, ap->on,
			      INT_MAX);
	for (n = 0; n < B67_MBSS; n++)
		if (ap->mbss[n])
			power = b67_bss_power(ap->mbss[n]->vif,
					      ap->mbss[n]->on, power);
	return b67_bss_power(sta, sta && !is_zero_ether_addr(sta->bss_conf.bssid),
			     power);
}

/* The place in the band of a 20 MHz chanspec's channel, or -1: not listed */
static int b67_band_idx(const struct b67_wl *wl, u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < wl->sband.n_channels; i++)
		if (wl->channels[i].hw_value == chanspec)
			return i;
	return -1;
}

static const struct ieee80211_channel *
b67_band_chan(const struct b67_wl *wl, u16 chanspec)
{
	int i = b67_band_idx(wl, chanspec);

	return i < 0 ? NULL : &wl->channels[i];
}

/* The 20 MHz chanspec of a chanspec's subchannel @sb, from the lowest on */
static u16 b67_chanspec_sub(u16 chanspec, unsigned int sb)
{
	return b67_phy_ax_primary((chanspec & ~B67_CHANSPEC_SB) |
				  FIELD_PREP(B67_CHANSPEC_SB, sb));
}

/*
 * Whether a 20 MHz channel of @chanspec has the radar flag, which cfg80211
 * sets from the regulatory domain: a BSS there needs the radar detector, as
 * cfg80211_chandef_dfs_required() tells mac80211
 */
static bool b67_chanspec_radar(const struct b67_wl *wl, u16 chanspec)
{
	const struct ieee80211_channel *ch;
	unsigned int sb;

	for (sb = 0; sb < BIT(b67_chanspec_bw(chanspec)); sb++) {
		ch = b67_band_chan(wl, b67_chanspec_sub(chanspec, sb));
		if (ch && ch->flags & IEEE80211_CHAN_RADAR)
			return true;
	}
	return false;
}

/*
 * That of the chanspec's primary channel, or INT_MAX if the channel is not
 * the band's, is disabled, or has no limit above 0 dBm
 */
static int b67_chan_max_power(const struct b67_wl *wl, u16 chanspec)
{
	const struct ieee80211_channel *ch;

	ch = b67_band_chan(wl, b67_phy_ax_primary(chanspec));
	if (ch && !(ch->flags & IEEE80211_CHAN_DISABLED) && ch->max_power > 0)
		return ch->max_power;
	return INT_MAX;
}

/*
 * Without a BSS's limit, that of the chanspec's primary channel, which
 * mac80211 gives a BSS there without a user's limit
 * (ieee80211_chandef_max_power() at 20 to 80 MHz). mac80211's own level is of
 * its last channel config, which may be of a visit or of its default
 * channel, and does not follow a change of an interface's limit. A user's
 * limit of the wiphy is not seen here. mac80211's level if there is none
 * (b67_chan_max_power()).
 */
static int b67_chanspec_power(const struct b67_wl *wl, u16 chanspec)
{
	int power = b67_chan_max_power(wl, chanspec);

	return power == INT_MAX ? wl->hw->conf.power_level : power;
}

/*
 * The least of the started BSSes' and the station interface's, on the
 * chanspec: mac80211 has the user's limit and the channel's in each, but at a
 * channel switch that of the channel before until the switch is done. Without
 * them, the channel's. With the wiphy's lock held.
 */
static int b67_power(struct b67_wl *wl, u16 chanspec)
{
	int power;

	mutex_lock(&wl->mutex);
	power = b67_bsses_power(wl);
	mutex_unlock(&wl->mutex);
	return power == INT_MAX ? b67_chanspec_power(wl, chanspec) :
				  min(power, b67_chan_max_power(wl, chanspec));
}

/*
 * The chanspec of a channel: of the channel's own at 20 MHz, else of the
 * centre channel, the bandwidth and the sideband, which is the index of the
 * primary 20 MHz in it
 */
static int b67_chandef_chanspec(const struct cfg80211_chan_def *def)
{
	u16 cs = def->chan->hw_value;
	unsigned int bw;

	switch (def->width) {
	case NL80211_CHAN_WIDTH_20_NOHT:
	case NL80211_CHAN_WIDTH_20:
		return cs;
	case NL80211_CHAN_WIDTH_40:
		bw = 1;
		break;
	case NL80211_CHAN_WIDTH_80:
		bw = 2;
		break;
	case NL80211_CHAN_WIDTH_160:
		bw = 3;
		break;
	default:
		return -EOPNOTSUPP;
	}
	return (cs & B67_CHANSPEC_BAND) |
	       FIELD_PREP(B67_CHANSPEC_BW, B67_CHANSPEC_BW_20 + bw) |
	       FIELD_PREP(B67_CHANSPEC_SB,
			  (def->chan->center_freq + 10 * (BIT(bw) - 1) -
			   def->center_freq1) / 20) |
	       FIELD_PREP(B67_CHANSPEC_CHAN,
			  ieee80211_frequency_to_channel(def->center_freq1));
}

static int b67_config_chan(struct ieee80211_hw *hw, u32 changed)
{
	struct b67_wl *wl = hw->priv;
	int chanspec;

	/*
	 * Off the channel for a visit of a scan. Else, as between two
	 * channels, mac80211 goes to its default one: the core stays.
	 */
	if (hw->conf.flags & IEEE80211_CONF_OFFCHANNEL) {
		if (!wl->scan || !(changed & IEEE80211_CONF_CHANGE_CHANNEL))
			return 0;
		chanspec = b67_chandef_chanspec(&hw->conf.chandef);
		return chanspec < 0 ? chanspec :
		       b67_visit(wl, chanspec, hw->conf.power_level);
	}
	if (!(changed & IEEE80211_CONF_CHANGE_CHANNEL))
		return changed & IEEE80211_CONF_CHANGE_POWER ?
		       b67_set_power(wl, b67_power(wl, wl->chanspec)) : 0;
	chanspec = b67_chandef_chanspec(&hw->conf.chandef);
	if (chanspec < 0)
		return chanspec;
	return b67_set_chanspec(wl, chanspec, b67_power(wl, chanspec));
}

/*
 * With radar_enabled, which mac80211 sets for the channel of a CAC and of an
 * AP on a DFS channel: the detector, programmed as the core is on the channel
 * (b67_radar_apply()), also when only radar_enabled changed
 */
static int b67_op_config(struct ieee80211_hw *hw, B43N_OP_RADIO_IDX
			 u32 changed)
{
	struct b67_wl *wl = hw->priv;
	int err;

	b67_radar_want(wl, hw->conf.radar_enabled);
	err = b67_config_chan(hw, changed);
	b67_radar_update(wl);
	if (b67_modparam_ax_staps && changed & IEEE80211_CONF_CHANGE_PS)
		b67_mgd_ps_config(wl, hw->conf.flags & IEEE80211_CONF_PS);
	return err;
}

/*
 * mac80211's channel switch (CSA) of a BSS begins: its beacons have the count
 * from now on, and the switch is mac80211's config after it
 * (b67_set_chanspec()). This hook of an AP's comes only once the switch is on
 * its way (cfg.c __ieee80211_channel_switch()), so that one that fails before
 * leaves nothing behind; pre_channel_switch() comes before checks that may
 * fail and have no abort_channel_switch() for an AP. Users of DL OFDMA that
 * the new chanspec does not keep leave now (b67_ofdma_next()).
 */
static void b67_op_channel_switch_beacon(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 struct cfg80211_chan_def *chandef)
{
	int chanspec = b67_chandef_chanspec(chandef);
	struct b67_wl *wl = hw->priv;

	/* The switch fails at the config */
	if (chanspec < 0)
		return;
	mutex_lock(&wl->mutex);
	if (wl->ap.on && chanspec != wl->chanspec)
		b67_ofdma_next(wl, chanspec);
	mutex_unlock(&wl->mutex);
}

/*
 * The level that b67_power() has the TX power limited to, in dBm rounded
 * down, one for all BSSes and links. Without it, mac80211 would tell its own
 * level of the last channel set (chanctx emulation), not that of a change of
 * a BSS's limit since. With the wiphy's lock held, as at those changes.
 */
static int b67_op_get_txpower(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif, B43N_OP_LINK_ID
			      int *dbm)
{
	struct b67_wl *wl = hw->priv;
	int power = b67_power(wl, wl->chanspec);

	/* None set yet, as mac80211 tells it */
	if (power == INT_MIN)
		return -EINVAL;
	return wl->phy->power_dbm(wl, wl->chanspec, power, dbm);
}

static void b67_op_sw_scan_start(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 const u8 *mac_addr)
{
	struct b67_wl *wl = hw->priv;

	wl->scan = true;
}

/* Without a BSS, mac80211's last channel is the default one: back from it */
static void b67_op_sw_scan_complete(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	struct b67_wl *wl = hw->priv;

	wl->scan = false;
	if (wl->visit)
		b67_set_chanspec(wl, wl->chanspec,
				 b67_power(wl, wl->chanspec));
}

/*
 * After a P2P group owner's or client's interface came or went: the fixed-rate
 * slot's record again, which has no CCK on 2.4 GHz while one is on the core
 * (b67_txrec_load_rate_at()). Not before the up, whose load of the records
 * takes the interfaces there then (b67_tx_up()), nor in a visit of a scan,
 * which has the visited chanspec's record, and the way back the channel's
 * (b67_set_chanspec()).
 */
static void b67_p2p_changed(struct b67_wl *wl)
{
	int err = 0;

	mutex_lock(&wl->mutex);
	if (wl->up && !wl->visit && b67_tx_enabled())
		err = b67_txrec_load_rate(wl->txrec);
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "no fixed-rate record after a P2P interface's change (%d)\n",
			err);
}

static int b67_op_add_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct b67_wl *wl = hw->priv;
	int err;

	/* A P2P group owner's is an AP's, a P2P client's a station's (ax_p2p) */
	if (vif->p2p && !b67_modparam_ax_p2p)
		return -EOPNOTSUPP;
	switch (vif->type) {
	case NL80211_IFTYPE_MONITOR:
		return 0;
	case NL80211_IFTYPE_AP:
		err = b67_vif_add(wl, vif);
		break;
	case NL80211_IFTYPE_MESH_POINT:
		/* A BSS as an AP's (ax_mesh, b67_mesh_changed()) */
		if (!modparam_ax_mesh)
			return -EOPNOTSUPP;
		return b67_vif_add(wl, vif);
	case NL80211_IFTYPE_STATION:
		err = b67_mgd_add(wl, vif);
		break;
	default:
		return -EOPNOTSUPP;
	}
	if (!err && vif->p2p)
		b67_p2p_changed(wl);
	return err;
}

static void b67_op_remove_interface(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	if (vif->type == NL80211_IFTYPE_AP ||
	    vif->type == NL80211_IFTYPE_MESH_POINT)
		b67_vif_remove(hw->priv, vif);
	else if (vif->type == NL80211_IFTYPE_STATION)
		b67_mgd_remove(hw->priv, vif);
	if (vif->p2p)
		b67_p2p_changed(hw->priv);
}

/*
 * On a channel with the radar flag, mac80211 has radar_enabled on before the
 * start (the CAC's and the service's detector, b67_radar_wanted()). Without
 * it, the CAC before ran without a detector, and b67 does not start a BSS
 * that would claim a channel that it did not check.
 */
static int b67_op_start_ap(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif,
			   struct ieee80211_bss_conf *link_conf)
{
	struct b67_wl *wl = hw->priv;
	bool unchecked;
	u16 chanspec;

	mutex_lock(&wl->mutex);
	chanspec = wl->chanspec;
	unchecked = b67_chanspec_radar(wl, chanspec) && !b67_radar_wanted(wl);
	mutex_unlock(&wl->mutex);
	if (unchecked) {
		dev_warn(&wl->core->dev, "no BSS on chanspec 0x%04x: radar detection is not on\n",
			 chanspec);
		return -EINVAL;
	}
	return b67_vif_start(wl, vif, link_conf);
}

/*
 * mac80211 has removed the BSS's stations before (their frames were waited
 * for, b67_sta_remove()). Its group frames on 0x24 go after the next DTIM,
 * while it is on: they are waited for before it ends, else they would stay in
 * flight until the down. So are those of the first BSS on all queues that have
 * its group key, which ends with it. Of an AP's and a mesh point's.
 */
static void b67_bss_down(struct b67_wl *wl, struct ieee80211_vif *vif)
{
	const struct b67_bss *bss = (void *)vif->drv_priv;
	unsigned int pending;

	if (b67_gtk_on(wl, bss))
		b67_key_group_drain(wl, bss);
	/* Of the 802.11be cores its own alone: others' go on while it stops */
	pending = b67_tx_wait(wl->tx, wl->chip->be && b67_vif_on(wl, vif) ?
				      bss->slot : B67_TX_WAIT_GROUP, -1,
			      msecs_to_jiffies(B67_FLUSH_MS));
	if (pending)
		dev_warn(&wl->core->dev, "BSS stopped with %u group frames in flight\n",
			 pending);
	b67_vif_stop(wl, vif);
	/* With its channel switch, which mac80211 ends before */
	mutex_lock(&wl->mutex);
	wl->ap.ofdma.next = 0;
	b67_ap_ofdma_dirty(&wl->ap);
	mutex_unlock(&wl->mutex);
	b67_ap_ofdma(wl);
	b67_ap_ul(wl);
	/* Without that BSS's limit */
	b67_set_power(wl, b67_power(wl, wl->chanspec));
}

static void b67_op_stop_ap(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif,
			   struct ieee80211_bss_conf *link_conf)
{
	b67_bss_down(hw->priv, vif);
	b67_ap_bigtk(hw->priv, vif, false);
}

/*
 * A mesh point's BSS (ax_mesh): mac80211 starts and stops it with
 * enable_beacon (its ieee80211_start_mesh() and ieee80211_stop_mesh()), not
 * with start_ap and stop_ap. Its offchannel work clears and sets
 * enable_beacon too, around a scan's visits to other channels and a
 * remain-on-channel. The BSS stays on over them, with its peers, as an AP's
 * does, whose beacons b67 holds itself in a visit: only ieee80211_stop_mesh()
 * takes the interface's carrier, before the clear. The TSF is the BSS's own:
 * b67_op_set_tsf() leaves it, and with it the offset synchronization of
 * mac80211's mesh.
 */
static void b67_mesh_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
			     struct ieee80211_bss_conf *info, u64 changed)
{
	bool on;
	int err;

	if (!(changed & BSS_CHANGED_BEACON_ENABLED))
		return;
	on = b67_vif_on(wl, vif);
	if (info->enable_beacon && !on) {
		err = b67_vif_start(wl, vif, info);
		if (err)
			dev_err(&wl->core->dev, "mesh point %pM not started (%d)\n",
				vif->addr, err);
		else
			dev_info(&wl->core->dev, "mesh point %pM started\n",
				 vif->addr);
	} else if (!info->enable_beacon && on &&
		   !netif_carrier_ok(ieee80211_vif_to_wdev(vif)->netdev)) {
		b67_bss_down(wl, vif);
		dev_info(&wl->core->dev, "mesh point %pM stopped\n",
			 vif->addr);
	}
}

static void b67_op_bss_info_changed(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif,
				    struct ieee80211_bss_conf *info,
				    u64 changed)
{
	struct b67_wl *wl = hw->priv;

	if (vif->type != NL80211_IFTYPE_AP &&
	    vif->type != NL80211_IFTYPE_MESH_POINT &&
	    vif->type != NL80211_IFTYPE_STATION)
		return;
	if (vif->type == NL80211_IFTYPE_MESH_POINT)
		b67_mesh_changed(wl, vif, info, changed);
	/* A level, or whose levels count (b67_bsses_power()) */
	if (changed & (BSS_CHANGED_TXPOWER | BSS_CHANGED_BSSID |
		       BSS_CHANGED_BEACON_ENABLED))
		b67_set_power(wl, b67_power(wl, wl->chanspec));
	if (vif->type == NL80211_IFTYPE_STATION)
		b67_mgd_changed(wl, vif, info, changed);
	else
		b67_vif_changed(wl, vif, info, changed);
}

/* The TSF registers (d11-registers.md, ap.md 2.4 [M]) */
static u64 b67_op_get_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct b67_wl *wl = hw->priv;
	u64 tsf = 0;

	mutex_lock(&wl->mutex);
	if (wl->up)
		b67_tsf_read(wl, &tsf);
	mutex_unlock(&wl->mutex);
	return tsf;
}

/*
 * Of the station interface only, without a BSS that is on (AP+STA): an AP's
 * is its beacons'
 */
static void b67_op_set_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			   u64 tsf)
{
	struct b67_wl *wl = hw->priv;

	mutex_lock(&wl->mutex);
	if (wl->up && vif == wl->mgd.vif && !wl->ap.on) {
		b67_time_lock(wl);
		b67_tsf_write_locked(wl, tsf);
		b67_time_unlock(wl);
	}
	mutex_unlock(&wl->mutex);
}

/* Of the station's BSS */
static int b67_op_set_tim(struct ieee80211_hw *hw,
			  struct ieee80211_sta *sta, bool set)
{
	const struct b67_sta *s = sta ? b67_sta_priv(sta) : NULL;
	struct b67_wl *wl = hw->priv;
	struct b67_bss *bss = s ? s->bss : wl->ap.first;

	if (bss)
		b67_bss_beacon_dirty(bss);
	return 0;
}

static void b67_op_sta_notify(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      enum sta_notify_cmd cmd,
			      struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_wl *wl = hw->priv;

	if (cmd == STA_NOTIFY_AWAKE) {
		WRITE_ONCE(s->doze_told, false);
		b67_tx_wakes(wl->tx, s->slot);
	}
	WRITE_ONCE(s->ps, cmd == STA_NOTIFY_SLEEP);
	/* Held frames of one that dozes go back once mac80211 knows */
	if (b67_tx_held(wl->tx))
		b67_ctl_kick(wl, B67_CTL_HELD);
}

/*
 * The TIDs that b67_op_release_buffered_frames() takes frames of, in turn:
 * those of VO first, then VI, BE and BK, as mac80211 takes its own
 * (ieee80211_sta_ps_get_frames())
 */
static const u8 b67_ps_tids[] = { 7, 6, 5, 4, 3, 0, 2, 1 };

/* Whether the station's TX queues of @tids have frames left */
static bool b67_ps_left(struct ieee80211_sta *sta, u16 tids)
{
	unsigned long frames;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_ps_tids); i++) {
		if (!(tids & BIT(b67_ps_tids[i])) || !sta->txq[b67_ps_tids[i]])
			continue;
		ieee80211_txq_get_depth(sta->txq[b67_ps_tids[i]], &frames,
					NULL);
		if (frames)
			return true;
	}
	return false;
}

/*
 * A frame of the TX queues for a PS-Poll or a service period, as mac80211
 * marks its own (ieee80211_sta_ps_deliver_response()): More Data while frames
 * are left (@more), and with the last one the end of it, which the status
 * says to mac80211 (IEEE80211_TX_STATUS_EOSP) and, of a service period, the
 * EOSP bit of a QoS data frame. Not IEEE80211_TX_CTL_NO_PS_BUFFER: mac80211
 * frees a filtered frame with it, and buffers one without it again
 * (ieee80211_handle_filtered_frame()), as mt76's mt76_queue_ps_skb() leaves
 * it. Whether it was posted.
 */
static bool b67_ps_post(struct b67_wl *wl, struct ieee80211_sta *sta,
			struct sk_buff *skb, bool last, bool more,
			enum ieee80211_frame_release_type reason)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)skb->data;
	bool qos = ieee80211_is_data_qos(hdr->frame_control);

	info->control.flags |= IEEE80211_TX_CTRL_PS_RESPONSE;
	if (more)
		hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	else
		hdr->frame_control &= ~cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	if (last && (reason == IEEE80211_FRAME_RELEASE_PSPOLL || qos)) {
		info->flags |= IEEE80211_TX_STATUS_EOSP |
			       IEEE80211_TX_CTL_REQ_TX_STATUS;
		if (reason == IEEE80211_FRAME_RELEASE_UAPSD)
			*ieee80211_get_qos_ctl(hdr) |= IEEE80211_QOS_CTL_EOSP;
	}
	return b67_tx_one(wl, sta, skb,
			  B67_TX_F_TURN | (last ? 0 : B67_TX_F_MORE));
}

/*
 * A PS-Poll's frame or a service period's (@reason) of a station that dozes,
 * from its TX queues of @tids, which the pulls leave while it does (s->ps):
 * frames that were queued before it dozed; mac80211 buffers the later ones
 * itself (ieee80211_tx_h_ps_buf()). At most @n_frames, as far as there is room
 * (b67_tx_admit()), with More Data while they or others (@more_data) are
 * left, and the end with the last, as mt76's mt76_release_buffered_frames().
 * Each one is posted after the look for the next, which says whether it is
 * the last: so the limit of a session leaves room for it (b67_tx_limit()),
 * and the soft one of a queue's frames (B67_TXQ_PULL) and the refill of a
 * session's TX status may be one over.
 * A service period of a frame that is not QoS data ends with mac80211's QoS
 * null, as it does after its own (ieee80211_sta_ps_deliver_response()); one
 * without a frame with that alone, as 802.11 has a frame end each one [std].
 * A PS-Poll without one ends with nothing sent, as mt76's does
 * (ieee80211_sta_eosp()), and so does one whose last frame was not posted:
 * else mac80211 would take no PS-Poll or trigger of the station until it
 * wakes. mac80211 asks only of a station that dozes (b67_op_sta_notify()); of
 * one that does not, the pulls take the frames, and it ends at once. So does
 * the first PS-Poll of one whose held frames wait for its wake: mac80211 gets
 * them for the next one, and later ones of the station at once. In
 * mac80211's RX, under wl->rx_lock: the pull lock keeps the turns of the
 * pulls out, whose rates B67_TX_F_TURN shares.
 */
static void b67_op_release_buffered_frames(struct ieee80211_hw *hw,
					   struct ieee80211_sta *sta,
					   u16 tids, int n_frames,
					   enum ieee80211_frame_release_type reason,
					   bool more_data)
{
	bool uapsd = reason == IEEE80211_FRAME_RELEASE_UAPSD;
	struct b67_sta *s = b67_sta_priv(sta);
	struct sk_buff *skb, *last = NULL;
	const struct ieee80211_hdr *hdr;
	struct b67_wl *wl = hw->priv;
	struct b67_ap *ap = &wl->ap;
	bool first = true, room = true, qos = false, posted = false, null;
	struct b67_tx_limit limit;
	struct ieee80211_txq *txq;
	enum b67_turn end;
	int tid = -1;
	unsigned int i;
	bool session;

	spin_lock_bh(&wl->pull_lock);
	if (!READ_ONCE(s->ps)) {
		ap->release_awake++;
		spin_unlock_bh(&wl->pull_lock);
		ieee80211_sta_eosp(sta);
		return;
	}
	if (!uapsd && !s->polls) {
		WRITE_ONCE(s->polls, true);
		if (b67_tx_slot_held(wl->tx, s->slot)) {
			ap->release_held++;
			spin_unlock_bh(&wl->pull_lock);
			b67_ctl_kick(wl, B67_CTL_HELD);
			ieee80211_sta_eosp(sta);
			return;
		}
	}
	ap->releases[uapsd]++;
	for (i = 0; i < ARRAY_SIZE(b67_ps_tids) && n_frames > 0 && room; i++) {
		if (!(tids & BIT(b67_ps_tids[i])))
			continue;
		/* The null of one without a frame is of the first */
		if (tid < 0)
			tid = b67_ps_tids[i];
		txq = sta->txq[b67_ps_tids[i]];
		if (!txq)
			continue;
		session = test_bit(txq->tid, &s->agg.tids);
		if (session)
			b67_tx_limit(s, 1, &limit);
		while (n_frames > 0) {
			room = b67_tx_admit(wl->tx, txq->ac, s,
					    session ? &limit : NULL, first,
					    &end);
			first = false;
			if (!room)
				break;
			skb = ieee80211_tx_dequeue(hw, txq);
			if (!skb)
				break;
			n_frames--;
			if (last && b67_ps_post(wl, sta, last, false, true,
						reason))
				ap->released++;
			last = skb;
			tid = txq->tid;
		}
	}
	if (last) {
		hdr = (void *)last->data;
		qos = ieee80211_is_data_qos(hdr->frame_control);
		posted = b67_ps_post(wl, sta, last, true,
				     more_data || b67_ps_left(sta, tids),
				     reason);
		if (posted)
			ap->released++;
	}
	null = uapsd && (!last || (posted && !qos));
	if (!last)
		ap->release_empty++;
	else if (!posted)
		ap->release_unsent++;
	if (null)
		ap->release_nulls++;
	/* Those that B67_TX_F_MORE left */
	b67_tx_kick(wl->tx);
	spin_unlock_bh(&wl->pull_lock);

	if (null)
		ieee80211_send_eosp_nullfunc(sta, tid < 0 ? 7 : tid);
	else if (!posted)
		ieee80211_sta_eosp(sta);
}

static int b67_op_sta_state(struct ieee80211_hw *hw,
			    struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta,
			    enum ieee80211_sta_state old_state,
			    enum ieee80211_sta_state new_state)
{
	struct b67_wl *wl = hw->priv;

	if (old_state == IEEE80211_STA_NOTEXIST) {
		/* A restart's replay has a mesh point's before its BSS */
		if (vif->type == NL80211_IFTYPE_MESH_POINT)
			b67_mesh_changed(wl, vif, &vif->bss_conf,
					 BSS_CHANGED_BEACON_ENABLED);
		return b67_sta_add(wl, vif, sta);
	}
	if (old_state == IEEE80211_STA_AUTH &&
	    new_state == IEEE80211_STA_ASSOC)
		return b67_sta_assoc(wl, sta);
	if (old_state == IEEE80211_STA_ASSOC &&
	    new_state == IEEE80211_STA_AUTHORIZED)
		b67_sta_authorized(wl, sta, true);
	if (old_state == IEEE80211_STA_AUTHORIZED &&
	    new_state == IEEE80211_STA_ASSOC)
		b67_sta_authorized(wl, sta, false);
	/* Its OM Control ends with its association; a replay has no such step */
	if (old_state == IEEE80211_STA_ASSOC &&
	    new_state == IEEE80211_STA_AUTH) {
		WRITE_ONCE(b67_sta_priv(sta)->om, 0);
		WRITE_ONCE(b67_sta_priv(sta)->om_changes, 0);
	}
	if (new_state == IEEE80211_STA_NOTEXIST)
		b67_sta_remove(wl, sta);
	return 0;
}

/*
 * mac80211 frees a station after the RCU wait that follows this op, with none
 * after its sta_state() to NOTEXIST. A TX status's delivery looks the station
 * up in its RCU read section (b67_tx_cb_sta()): from here on it finds none,
 * as after the station has left, and the frames in flight go without it.
 */
static void b67_op_sta_pre_rcu_remove(struct ieee80211_hw *hw,
				      struct ieee80211_vif *vif,
				      struct ieee80211_sta *sta)
{
	struct b67_wl *wl = hw->priv;
	struct b67_sta *s = b67_sta_priv(sta);

	b67_tx_sta(wl->tx, s->slot, NULL);
}

/*
 * A station whose frames have 4-address headers, or no longer (ax_wds): one
 * that hostapd's wds_sta moves to an AP_VLAN, with its keys, or the AP of a
 * 4-address station interface. mac80211 builds and parses the headers, and
 * VIF is the AP's for a station of an AP_VLAN. Nothing of the hardware is
 * known to need it (sta-mode.md row 19 [U], S-12): kept for the dump and the
 * log, which the hardware test reads, and for UL OFDMA's accounting of its
 * frames (b67_ul_rx()).
 */
static void b67_op_sta_set_4addr(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta, bool enabled)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_wl *wl = hw->priv;

	WRITE_ONCE(s->wds, enabled);
	dev_info(&wl->core->dev, "%s in slot %u: 4-address frames %s\n",
		 b67_sta_kind(s), s->slot, enabled ? "on" : "off");
}

static int b67_op_conf_tx(struct ieee80211_hw *hw,
			  struct ieee80211_vif *vif, unsigned int link_id,
			  u16 ac,
			  const struct ieee80211_tx_queue_params *params)
{
	return b67_conf_tx(hw->priv, ac, params);
}

/*
 * mac80211's filter flags, by the bits of maccontrol that pass those frames
 * on this hardware (monitor.md 2): other BSSs' beacons with bit 20, control
 * frames with bit 22 and other BSSs' data with bit 24. The stock driver sets
 * none of 21-24. What bit 21, b43's bad-PLCP one, does is not known, so
 * FIF_PLCPFAIL is not taken. A monitor's own flags are other BSSs' and
 * control frames, and mac80211 adds the beacons while it has one, as section
 * 2's recipe has them, with AP clear and INFRA set as the MAC is without a
 * BSS.
 *
 * FIF_FCSFAIL is left out on purpose. Bit 23, b43's KEEP_BAD, passes the
 * FCS-failed frames (monitor.md 2), but [M impl] from its first write on the
 * RX header's MAC status, TSF and RX-status entry are those of other frames,
 * while the PHY area is the frame's own: the PPDUs and their chains' signal
 * are lost, while the bit is set and after it is cleared, until the
 * interface is stopped and started again. What the bit changes, and what
 * resets that short of a stop and start, are not known.
 */
static void b67_op_configure_filter(struct ieee80211_hw *hw,
				    unsigned int changed,
				    unsigned int *total, u64 multicast)
{
	u32 filter = 0;

	*total &= FIF_BCN_PRBRESP_PROMISC | FIF_CONTROL | FIF_OTHER_BSS;
	if (*total & FIF_BCN_PRBRESP_PROMISC)
		filter |= B67_MACCTL_BEACPROMISC;
	if (*total & FIF_CONTROL)
		filter |= B67_MACCTL_KEEP_CTL;
	if (*total & FIF_OTHER_BSS)
		filter |= B67_MACCTL_PROMISC;
	b67_set_filter(hw->priv, filter);
}

/*
 * The RTS threshold (ax_rtsth): mac80211's value in SHM 0x54, unchanged, as
 * stock's `wl rtsthresh` writes it (mac/tx.md 15.4 [M]). On a rate entry
 * without USE_RTS (OFDM, the fixed rate of slot 63: management frames among
 * them) the microcode sends an RTS once the frame's length on the air, with
 * the CCMP header, the MIC and the FCS, + 4 >= the value [M]. The entries with
 * USE_RTS, every HT, VHT, HE and CCK one of a station (txrec.c), have one at
 * any length, as stock's. That is not mac80211's own rule (a length without
 * the CCMP header and MIC, with the FCS, above the value), by which a CCMP
 * frame would start 21 bytes later: stock's is kept. Off (U32_MAX) is 2347,
 * stock's value at the up; above 0xffff, 0xffff. Whether the MIC counts
 * with another cipher or none is not known [U]. Without ax_rtsth, the rate
 * entries alone, and only off is taken.
 */
#define B67_RTS_THRESH_OFF	2347

static int b67_op_set_rts_threshold(struct ieee80211_hw *hw, B43N_OP_RADIO_IDX
				    u32 value)
{
	struct b67_wl *wl = hw->priv;

	if (!modparam_ax_rtsth)
		return value == U32_MAX ? 0 : -EOPNOTSUPP;
	mutex_lock(&wl->mutex);
	wl->rts_thresh = value == U32_MAX ? B67_RTS_THRESH_OFF :
					    min_t(u32, value, U16_MAX);
	if (wl->up)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_RTSTHRESH,
				wl->rts_thresh);
	mutex_unlock(&wl->mutex);
	return 0;
}

/*
 * Of the interface's stations, as cfg80211 has a mask of each interface: their
 * rates begin anew, those of the others' go on. As with mt76, it is not of the
 * other frames, which keep the radio's fixed rate, nor of the beacons. The
 * short GI is not forced: a station may not take it. Of HE, a GI and an LTF
 * that leave no rate that is known are refused (b67_rc_mask_ok()): the 1x LTF,
 * 3.2 us with the 2x LTF, and 0.8 or 1.6 us with the 4x one. The user's ask for
 * 3.2 us with the 4x LTF (b67_rc_mask_longest()) is taken on both bands: the
 * stock driver's forced entries of it on 2.4 GHz are those of 5 GHz, and went
 * out with the 4x LTF (rates-ax.md 2, E16, session 6d [M]). It is refused with
 * ax_dlofdma where DL OFDMA may run, on 5 GHz and on 2.4 GHz at 40 MHz: no
 * station's list has it there (b67_rc_gis()), and HE stations would be left
 * without HE. On 2.4 GHz at 20 MHz the lists keep it, and once the BSS goes to
 * 40 MHz its stations are no users of DL OFDMA while it is set
 * (b67_ofdma_stays()).
 */
static int b67_op_set_bitrate_mask(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   const struct cfg80211_bitrate_mask *mask)
{
	struct b67_wl *wl = hw->priv;
	struct b67_rc_mask m, *own;
	int err;

	if (vif->type == NL80211_IFTYPE_AP ||
	    vif->type == NL80211_IFTYPE_MESH_POINT)
		own = &b67_vif_bss(vif)->mask;
	else if (vif == wl->mgd.vif)
		own = &wl->mgd.mask;
	else
		return -EOPNOTSUPP;
	m.legacy = mask->control[wl->sband.band].legacy;
	memcpy(m.ht, mask->control[wl->sband.band].ht_mcs, sizeof(m.ht));
	memcpy(m.vht, mask->control[wl->sband.band].vht_mcs, sizeof(m.vht));
	memcpy(m.he, mask->control[wl->sband.band].he_mcs, sizeof(m.he));
	m.gi = mask->control[wl->sband.band].gi;
	m.he_gi = mask->control[wl->sband.band].he_gi;
	m.he_ltf = mask->control[wl->sband.band].he_ltf;
	if (m.gi == NL80211_TXRATE_FORCE_SGI || !b67_rc_mask_ok(&m))
		return -EOPNOTSUPP;
	if (b67_dlofdma(wl) &&
	    b67_ofdma_chan(READ_ONCE(wl->chanspec)) &&
	    b67_rc_mask_longest(&m)) {
		dev_info(&wl->core->dev, "no HE rates of 3.2 us with the 4x LTF with ax_dlofdma: DL OFDMA takes them out of every list, HE stations would have none\n");
		return -EINVAL;
	}
	mutex_lock(&wl->mutex);
	*own = m;
	err = wl->tuned ? b67_stas_rates_of(wl, own) : 0;
	/* Without 3.2 us alone they may be users again (b67_ofdma_stays()) */
	if (b67_dlofdma(wl)) {
		b67_ap_ofdma_dirty(&wl->ap);
		b67_ap_ofdma(wl);
	}
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * The tries after the first, which mac80211 does not count without the
 * ieee80211_tx_rate of a status (b67_tx_deliver_one()), and the rate of the
 * last try that was acked
 */
static void b67_op_sta_statistics(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta,
				  struct station_info *sinfo)
{
	struct b67_sta *s = b67_sta_priv(sta);
	unsigned int start;

	/* mac80211 adds its own, as this is not in @sinfo->filled */
	do {
		start = u64_stats_fetch_begin(&s->rx_syncp);
		sinfo->rx_bytes = u64_stats_read(&s->rx_sub_hdrs);
	} while (u64_stats_fetch_retry(&s->rx_syncp, start));
	sinfo->tx_retries = READ_ONCE(s->tx_retries);
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_RETRIES);
	if (!s->rates)
		return;
	b67_rc_last(&s->rc, &sinfo->txrate);
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);
}

/*
 * Any context: a station has other streams, SMPS or rates, or @bw another
 * bandwidth, of mac80211's. Its rates begin anew, with B67_RC_STALE_CHECK of
 * @stale if what they were set up for changed.
 */
void b67_sta_changed(struct b67_wl *wl, struct b67_sta *s, unsigned int stale,
		     bool bw)
{
	/* After what changed: b67_rc_init() */
	smp_mb__before_atomic();
	set_bit(stale, &s->rc.stale);
	/*
	 * As at a channel switch: its link record has the bandwidth, a user's
	 * of DL OFDMA once it left (b67_stas_relink())
	 */
	if (bw) {
		b67_ap_links_dirty(&wl->ap);
		b67_ap_ofdma_dirty(&wl->ap);
		/* Users that a move kept wait for it (b67_ofdma_step()) */
		if (READ_ONCE(wl->ap.ofdma.state) == B67_OFDMA_MOVED)
			b67_ap_ofdma(wl);
	}
	b67_ap_rates_dirty(&wl->ap);
}

/* It must not sleep */
static void b67_op_link_sta_rc_update(struct ieee80211_hw *hw,
				      struct ieee80211_vif *vif,
				      struct ieee80211_link_sta *link_sta,
				      u32 changed)
{
	b67_sta_changed(hw->priv, b67_sta_priv(link_sta->sta),
			changed & IEEE80211_RC_SUPP_RATES_CHANGED ?
			B67_RC_STALE_RESET : B67_RC_STALE_CHECK,
			changed & IEEE80211_RC_BW_CHANGED);
}

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
static void b67_op_sta_rc_update(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta, u32 changed)
{
	b67_op_link_sta_rc_update(hw, vif, &sta->deflink, changed);
}
#endif

static int b67_op_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			  struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key)
{
	return b67_set_key(hw->priv, cmd, vif, sta, key);
}

/*
 * The station's first ADDBA request: it is beamformed from then on, if its BSS
 * announces the beamformer, and the record with that comes before the request,
 * as from the stock driver (rates-vht-he.md 9.6). If that cannot be now,
 * jobs_work makes the rates.
 */
static void b67_agg_steer(struct b67_wl *wl, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta)
{
	struct b67_sta *s = b67_sta_priv(sta);
	int err = -ENETDOWN;

	/*
	 * Not the AP of the station interface: how a STA would sound its AP is
	 * not known, as nothing of a STA was captured (sta-mode.md 1)
	 */
	if (s->mgd)
		return;
	mutex_lock(&wl->mutex);
	if (s->rates && b67_rc_steer(&s->rc, wl, sta, &vif->bss_conf)) {
		if (wl->tuned)
			err = b67_sta_rates(wl, s);
		if (err) {
			set_bit(B67_RC_STALE_RESET, &s->rc.stale);
			b67_ap_rates_dirty(&wl->ap);
		}
	}
	mutex_unlock(&wl->mutex);
}

/*
 * Frames of the TID to the station that are held, wait for room or a pause's
 * end, or are in flight, of which a status may hold some, would be posted
 * (again) after the BAR, behind the station's window by then: the start waits
 * until there are none, as iwlwifi's waits for its queue of the TID to drain,
 * and mac80211 keeps its TX queue of the TID stopped meanwhile. Those of other
 * TIDs and stations are no matter. The interrupt thread lets it go on
 * (b67_agg_held()), after a pass of its own for those that went before the
 * slot's bit was set. With the mutex and the pull lock, under which the
 * frames go from one list to another (b67_tx_tid_busy()).
 */
static bool b67_agg_wait(struct b67_wl *wl, struct ieee80211_vif *vif,
			 const struct ieee80211_ampdu_params *params)
{
	struct b67_sta *s = b67_sta_priv(params->sta);
	struct b67_agg *agg = &s->agg;
	u16 tid = params->tid;
	bool wait;

	mutex_lock(&wl->mutex);
	spin_lock_bh(&wl->pull_lock);
	wait = b67_tx_tid_busy(wl->tx, s->slot, params->sta->addr, tid);
	spin_unlock_bh(&wl->pull_lock);
	if (wait) {
		__set_bit(tid, &agg->waiting);
		agg->wait_at[tid] = jiffies;
		agg->ssn[tid] = params->ssn;
		agg->vif = vif;
		__set_bit(s->slot, wl->ap.agg_waiting);
		wl->ap.agg_waited++;
	} else {
		WRITE_ONCE(agg->next[tid], params->ssn);
	}
	mutex_unlock(&wl->mutex);
	if (wait)
		b67_ctl_kick(wl, B67_CTL_AGG);
	return wait;
}

/*
 * The record that steers comes before the ADDBA request also of one that
 * waits, which mac80211 sends after b67_agg_held()'s callback
 */
static int b67_agg_start(struct b67_wl *wl, struct ieee80211_vif *vif,
			 const struct ieee80211_ampdu_params *params)
{
	if (b67_agg_refusal(params->sta) || !b67_agg_tid(params->tid))
		return -EOPNOTSUPP;
	b67_agg_steer(wl, vif, params->sta);
	if (b67_agg_wait(wl, vif, params))
		return IEEE80211_AMPDU_TX_START_DELAY_ADDBA;
	return IEEE80211_AMPDU_TX_START_IMMEDIATE;
}

/*
 * There is a session: the link record is for A-MPDUs from the first one on,
 * until the station leaves, and has the block ack field of the TID, as the
 * stock driver's second copy of an opening (records.md 3, Q43), with the
 * window of the ADDBA response as stock's at 16 and 64 (rates-ax.md 7,
 * session 6f [M]), B67_AGG_WINDOW at most; mac80211 takes no response with a
 * window of 0. Then comes a BAR, as from the stock driver, for what has been
 * posted before it in single frames. What stock does with the field at the
 * session's end or a new association is not known; here it stays until the
 * station leaves, as TID 0's did before the fields were known, and takes the
 * window of the TID's next session.
 */
static int b67_agg_operational(struct b67_wl *wl,
			       struct ieee80211_vif *vif,
			       const struct ieee80211_ampdu_params *params)
{
	struct b67_sta *s = b67_sta_priv(params->sta);
	u16 tid = params->tid;
	int err = -EOPNOTSUPP;

	mutex_lock(&wl->mutex);
	if (b67_peers_on(wl) && wl->tuned) {
		s->agg.on = true;
		__set_bit(tid, &s->agg.fields);
		s->agg.window[tid] = clamp_t(u16, params->buf_size, 1,
					     B67_AGG_WINDOW);
		err = b67_sta_link(wl, params->sta, true);
	}
	if (!err) {
		__assign_bit(tid, &s->agg.amsdu, params->amsdu);
		b67_sta_amsdu(wl, params->sta);
	}
	mutex_unlock(&wl->mutex);
	if (err) {
		dev_warn(&wl->core->dev, "no A-MPDUs of TID %u to slot %u, window %u (%d)\n",
			 tid, s->slot, params->buf_size, err);
		ieee80211_stop_tx_ba_session(params->sta, tid);
		return err;
	}
	set_bit(tid, &s->agg.tids);
	ieee80211_send_bar(vif, params->sta->addr, tid,
			   IEEE80211_SN_TO_SEQ(READ_ONCE(s->agg.next[tid])));
	return 0;
}

/* With the mutex held: of a start that waits, which goes no further */
static void __b67_agg_unwait(struct b67_wl *wl, struct b67_sta *s, u16 tid)
{
	__clear_bit(tid, &s->agg.waiting);
	if (!s->agg.waiting)
		__clear_bit(s->slot, wl->ap.agg_waiting);
}

/*
 * A session ends: the A-MSDUs that mac80211 has of it may still go, alone. Of
 * a start that waits, no callback comes after this.
 */
static void b67_agg_stop(struct b67_wl *wl, struct ieee80211_sta *sta,
			 u16 tid)
{
	struct b67_sta *s = b67_sta_priv(sta);

	mutex_lock(&wl->mutex);
	if (test_bit(tid, &s->agg.waiting)) {
		__b67_agg_unwait(wl, s, tid);
		wl->ap.agg_stopped++;
	}
	if (__test_and_clear_bit(tid, &s->agg.amsdu))
		b67_sta_amsdu(wl, sta);
	mutex_unlock(&wl->mutex);
}

/*
 * In the interrupt thread, after the pass of the held frames, and in the TX
 * watch: the starts that wait (b67_agg_wait()) go on once the frames of their
 * TID are gone, with the SSN of the start for the BAR. One whose frames are
 * not gone in B67_AGG_ASK_MS is given up, as mac80211 holds the TID's frames
 * as long: it may ask again, and the next ask is B67_AGG_ASK_MS later, as
 * after a refusal.
 */
void b67_agg_held(struct b67_wl *wl)
{
	unsigned long now = jiffies, ms = msecs_to_jiffies(B67_AGG_ASK_MS);
	struct b67_ap *ap = &wl->ap;
	struct ieee80211_sta *sta;
	struct b67_agg *agg;
	unsigned int slot, tid;
	struct b67_sta *s;
	bool busy;

	/* Each is set under the mutex, then a pass: read again under it */
	if (bitmap_empty(ap->agg_waiting, B67_STAS))
		return;
	mutex_lock(&wl->mutex);
	for_each_set_bit(slot, ap->agg_waiting, B67_STAS) {
		s = ap->sta[slot];
		if (!s) {
			__clear_bit(slot, ap->agg_waiting);
			continue;
		}
		sta = b67_sta_to_sta(s);
		agg = &s->agg;
		for_each_set_bit(tid, &agg->waiting,
				 IEEE80211_FIRST_TSPEC_TSID) {
			spin_lock_bh(&wl->pull_lock);
			busy = b67_tx_tid_busy(wl->tx, slot, sta->addr, tid);
			spin_unlock_bh(&wl->pull_lock);
			if (!busy) {
				__b67_agg_unwait(wl, s, tid);
				ap->agg_went_on++;
				WRITE_ONCE(agg->next[tid], agg->ssn[tid]);
				ieee80211_start_tx_ba_cb_irqsafe(agg->vif,
								 sta->addr,
								 tid);
			} else if (time_after_eq(now, agg->wait_at[tid] + ms)) {
				__b67_agg_unwait(wl, s, tid);
				ap->agg_given_up++;
				agg->asked = now;
				ieee80211_stop_tx_ba_session(sta, tid);
			}
		}
	}
	mutex_unlock(&wl->mutex);
}

/*
 * The core answers A-MPDUs and BARs of any station without being told of the
 * agreement, and mac80211 has the reorder buffer.
 */
static int b67_op_ampdu_action(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       struct ieee80211_ampdu_params *params)
{
	struct b67_sta *s = b67_sta_priv(params->sta);
	struct b67_wl *wl = hw->priv;

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START:
	case IEEE80211_AMPDU_RX_STOP:
		return 0;
	case IEEE80211_AMPDU_TX_START:
		return b67_agg_start(wl, vif, params);
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		return b67_agg_operational(wl, vif, params);
	case IEEE80211_AMPDU_TX_STOP_CONT:
		clear_bit(params->tid, &s->agg.tids);
		b67_agg_stop(wl, params->sta, params->tid);
		b67_flush(wl, s->slot, params->tid);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, params->sta->addr,
						params->tid);
		return 0;
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		clear_bit(params->tid, &s->agg.tids);
		b67_agg_stop(wl, params->sta, params->tid);
		return 0;
	}
	return -EOPNOTSUPP;
}

/*
 * 40 MHz of a channel, with the one above (sideband 0) or below (1): where
 * that chanspec is known. Of 2.4 GHz, 1 to 7 have it above and 5 to 11 below:
 * 12 to 14 have no data and are not listed, so 8 to 11 have none above in the
 * domains that allow 12 and 13 either. Of 5 GHz, 36, 44, 149 and 157 have it
 * above, 40, 48, 153 and 161 below, and 165 neither.
 *
 * Only the notifier sets these flags, after cfg80211's own. At the
 * registration and at each change of the regulatory domain, cfg80211 makes
 * the channels' flags anew from the registration's and the rules'. It then
 * sets NO_HT40PLUS where the channel 20 MHz above is missing, disabled or has
 * both flags, and clears it elsewhere, and the same for NO_HT40MINUS below
 * (reg_process_ht_flags_channel()). Then it calls the notifier. Were these
 * flags the registration's too, a channel with both, as 165, would take
 * HT40+ from the one below in each pass, known or not.
 * The notifier only adds flags, so what the rules and cfg80211 take away
 * stays away. The registration holds the RTNL until the notifier has run,
 * and nl80211 takes it to read the channels.
 */
static void b67_chan_ht40(struct b67_wl *wl, struct ieee80211_channel *chan)
{
	u8 num = FIELD_GET(B67_CHANSPEC_CHAN, chan->hw_value);
	u16 cs = (chan->hw_value & B67_CHANSPEC_BAND) |
		 FIELD_PREP(B67_CHANSPEC_BW, B67_CHANSPEC_BW_20 + 1);
	u16 above = cs | FIELD_PREP(B67_CHANSPEC_CHAN, num + 2);
	u16 below = cs | FIELD_PREP(B67_CHANSPEC_SB, 1) |
		    FIELD_PREP(B67_CHANSPEC_CHAN, num - 2);

	if (!wl->phy->known(above))
		chan->flags |= IEEE80211_CHAN_NO_HT40PLUS;
	if (num <= 2 || !wl->phy->known(below))
		chan->flags |= IEEE80211_CHAN_NO_HT40MINUS;
}

static void b67_reg_notifier(struct wiphy *wiphy,
			     struct regulatory_request *request)
{
	struct b67_wl *wl = wiphy_to_ieee80211_hw(wiphy)->priv;
	unsigned int i;

	for (i = 0; i < wl->sband.n_channels; i++)
		b67_chan_ht40(wl, &wl->channels[i]);
}

static struct ieee80211_channel *b67_add_channel(struct b67_wl *wl,
						 u16 chanspec)
{
	struct ieee80211_supported_band *sband = &wl->sband;
	u8 num = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);
	struct ieee80211_channel *chan;

	if (WARN_ON(sband->n_channels >= ARRAY_SIZE(wl->channels)))
		return NULL;
	chan = &wl->channels[sband->n_channels++];
	chan->hw_value = chanspec;
	/*
	 * HT40+ and HT40- are the notifier's (b67_chan_ht40()); 160 MHz goes
	 * with its chanspecs (b67_band_add_inner())
	 */
	chan->flags = IEEE80211_CHAN_NO_160MHZ;
	/* mac80211 has no VHT without 80 MHz channels */
	if (!sband->vht_cap.vht_supported)
		chan->flags |= IEEE80211_CHAN_NO_80MHZ;
	if (!b67_tx_enabled())
		chan->flags |= IEEE80211_CHAN_NO_IR;
	chan->band = sband->band;
	chan->center_freq = ieee80211_channel_to_frequency(num, sband->band);
	return chan;
}

/*
 * Of what is received: 20 and 40 MHz, two streams, the short GI, LDPC and STBC
 * of one stream; and STBC is sent; on 2.4 GHz DSSS and CCK in a BSS of 40 MHz
 * too. The stock driver announces these too (rates-vht-he.md 6; its beacons of
 * 40 MHz on 2.4 GHz). Nothing is known to be set up for received STBC: the
 * PLCP has it, and the receive path reads it there (plcp.c). The MPDUs of
 * an A-MPDU are 4 us apart at least, as the stock driver has them on the same
 * hardware; what the receiver needs is not known. A-MSDUs of up to 7935 bytes,
 * as the stock driver announces on both bands (rates-vht-he.md 6, channels.md
 * G3, dma.md 12.10.7): each subframe comes in a receive buffer of its own
 * (dma.md 12), and one of a layout that is not known is dropped. mac80211
 * leaves a station's short GI and LDPC only where this has them, and its RX
 * STBC only with the TX STBC here.
 */
static void b67_ht_cap(struct ieee80211_sta_ht_cap *ht, bool g)
{
	ht->ht_supported = true;
	ht->cap = IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		  WLAN_HT_CAP_SM_PS_DISABLED << IEEE80211_HT_CAP_SM_PS_SHIFT |
		  IEEE80211_HT_CAP_LDPC_CODING | IEEE80211_HT_CAP_SGI_20 |
		  IEEE80211_HT_CAP_SGI_40 | IEEE80211_HT_CAP_TX_STBC |
		  1 << IEEE80211_HT_CAP_RX_STBC_SHIFT |
		  IEEE80211_HT_CAP_MAX_AMSDU;
	if (g)
		ht->cap |= IEEE80211_HT_CAP_DSSSCCK40;
	ht->ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	ht->ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
	ht->mcs.rx_mask[0] = 0xFF;
	ht->mcs.rx_mask[1] = 0xFF;
	/*
	 * No highest rate (0: not given), as the stock driver's beacons of both
	 * bands have it: the MCS mask says which are received.
	 */
	ht->mcs.rx_highest = 0;
	ht->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
}

/*
 * As of HT, with 80 MHz, its short GI and MCS 9, MPDUs of up to 7991 bytes and
 * A-MPDUs of up to 1 MiB as the stock driver's (rates-vht-he.md 6, dma.md
 * 12.10.7); stock took A-MSDUs of 6140 bytes in A-MPDUs (dma.md 12.8). Each
 * MSDU takes a receive buffer of the 500 posted: a session has 64 MPDUs at
 * most (mac80211's max_rx_aggregation_subframes), of 8 MSDUs at most as the
 * extended capabilities say.
 * The SU beamformer of two sounding dimensions (field 1), as the stock
 * driver's (rates-vht-he.md 8.3). No SU beamformee: mac80211 has one VHT
 * capability of the band, an AP's too, and no NDPA of VHT to the stock driver
 * as a station was captured, so no answer either (sta-mode.md 6.3.5 [U]).
 */
static void b67_vht_cap(struct ieee80211_sta_vht_cap *vht)
{
	vht->vht_supported = true;
	vht->cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_7991 |
		   IEEE80211_VHT_CAP_RXLDPC |
		   IEEE80211_VHT_CAP_SHORT_GI_80 |
		   IEEE80211_VHT_CAP_TXSTBC | IEEE80211_VHT_CAP_RXSTBC_1 |
		   IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
		   1 << IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_SHIFT |
		   IEEE80211_VHT_MAX_AMPDU_1024K <<
		   IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT;
	vht->vht_mcs.rx_mcs_map = cpu_to_le16(0xFFFA);
	vht->vht_mcs.tx_mcs_map = cpu_to_le16(0xFFFA);
}

/* Whether the PHY has a chanspec of 160 MHz: never on the 802.11ax cores */
static bool b67_has_160(const struct b67_wl *wl)
{
	unsigned int i;
	u32 flags;
	u16 cs;

	if (b67_band_2g(wl))
		return false;
	for (i = 0; wl->phy->chandata(i, &cs, &flags); i++)
		if (b67_chanspec_bw(cs) == 3)
			return true;
	return false;
}

/*
 * 160 MHz too: of the VHT and HE that the band has, the same two streams and
 * GIs, and no 80+80 MHz: what its chanspec is on the 802.11be cores, if there
 * is one, is not known
 */
static void b67_band_160(struct b67_wl *wl)
{
	struct ieee80211_sta_he_cap *he;
	unsigned int i;

	wl->sband.vht_cap.cap |= IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160MHZ |
				 IEEE80211_VHT_CAP_SHORT_GI_160;
	if (!b67_tx_enabled())
		return;
	for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++) {
		he = &wl->iftype_data[i].he_cap;
		he->he_cap_elem.phy_cap_info[0] |=
			IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G;
		he->he_mcs_nss_supp.rx_mcs_160 = he->he_mcs_nss_supp.rx_mcs_80;
		he->he_mcs_nss_supp.tx_mcs_160 = he->he_mcs_nss_supp.tx_mcs_80;
	}
}

/*
 * 20 and 40 MHz, on 5 GHz 80 MHz too, two streams. The stock driver asks for
 * the longest packet extension at all rates too, and for A-MPDUs four times as
 * long as those of VHT, or of HT on 2.4 GHz (rates-vht-he.md 2 and 6), on both
 * bands; of a session's 64 MPDUs as of VHT. The SU beamformer of two
 * sounding dimensions up to 80 MHz (field 1), as the stock driver's
 * (rates-vht-he.md 8.3). The NDP of the 4x LTF and 3.2 us (B17) on both
 * bands, as the stock driver's beacons (ofdma-ul.md 3 [M]) and its
 * association requests as a station (sta-mode.md 6.2, sessions 6b and 6e
 * [M]); what it changes of a sounding is not known: no NDP of the hardware's
 * was decoded (rates-vht-he.md 8.2.3 [U]).
 *
 * The AP takes an HE A-Control (+HTC-HE) and OM Control, as the stock
 * driver's beacon has them (ofdma-ul.md 3, 14.12 [M]). An AP of mac80211
 * parses none of it: an OM Control is followed at every width of both bands
 * (b67_om_rx()). With ax_ulofdma the UPH, CAS, BSR and OM are counted, of QoS
 * data and QoS nulls apart and with the QoS Control's queue sizes
 * (b67_ul_ctl()), which stock's clients send with UL OFDMA (ofdma-ul.md 10.5
 * [M]), but nothing acts on the first three: the microcode schedules the
 * users. BSR is announced only for an A/B test (b67_ul_he_caps()).
 * The receive path takes the HT Control's 4 bytes from Order
 * (b67_rx_amsdu_hdr()). A non-HT PPDU with one, out of spec (a client's retry
 * at a legacy rate), is decrypted wrongly by the MAC and is lost, counted as a
 * decrypt error (b67_rx_decrypted()).
 *
 * The AP takes HE ER SU PPDUs of 106 tones as those of 242 [hw]; it sends
 * none. The stock driver receives both too, but doesn't announce those of 106
 * tones, as its beacons have ER SU Disable (rates-ax.md 11 [M]). That is
 * hostapd's he_er_su_disable here, off by default.
 *
 * The station interface's are the AP's, of HE SU, without +HTC-HE, not
 * measured as a station, and without the beamformer, which needs
 * b67_agg_steer()'s sounding, and its number of sounding dimensions, reserved
 * without it [std]. The response to a trigger is not known (sta-mode.md row 17
 * [U], S-10): nothing of UL MU is set, so an AP that sends basic triggers
 * anyway gets no HE TB PPDU of the hardware's, as far as is known.
 *
 * And a station is an SU beamformee, as the stock driver's association
 * requests have it on both bands (6.2, sessions 6b and 6e [M]): the microcode
 * answers an NDPA with a report of its own, which the host neither posts nor
 * sees (session 6c [M]). Its 133 reports to an AP of four antennas, at 80 MHz
 * on 5 GHz and at 20 MHz on 2.4 GHz, were all of four rows and two columns, of
 * every fourth tone and with the codebook {6, 4} (Nr index 3, Nc index 1, Ng
 * 4; 6.3.5 [M]), so the NDP may have four space-time streams and Max Nc is 1.
 * The NDPAs asked for none of that: with one station addressed it is the
 * beamformee's choice [I]. Stock's also announced Ng 16, {4, 2} and, on 5 GHz,
 * the feedback after a trigger, of which no report was seen: they are not set.
 */
/*
 * Of both interfaces, with the bits that are the AP's alone: @mac0, @mac3,
 * @phy3, @phy5 and @phy6 of the MAC and PHY capabilities
 */
#define B67_IFTYPE_HE(types, mac0, mac3, phy3, phy5, phy6)			\
	.types_mask = (types),							\
	.he_cap = {								\
		.has_he = true,							\
		.he_cap_elem = {						\
			.mac_cap_info[0] = (mac0),				\
			.mac_cap_info[3] = (mac3) |				\
				IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_2,	\
			.phy_cap_info[1] =					\
				IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD,	\
			.phy_cap_info[2] =					\
				IEEE80211_HE_PHY_CAP2_NDP_4x_LTF_AND_3_2US,	\
			.phy_cap_info[3] = (phy3),				\
			.phy_cap_info[5] = (phy5),				\
			.phy_cap_info[6] = (phy6) |				\
				IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT,	\
			.phy_cap_info[9] =					\
				IEEE80211_HE_PHY_CAP9_NOMINAL_PKT_PADDING_16US << \
				IEEE80211_HE_PHY_CAP9_NOMINAL_PKT_PADDING_POS,	\
		},								\
		.he_mcs_nss_supp = {						\
			.rx_mcs_80 = cpu_to_le16(0xFFFA),			\
			.tx_mcs_80 = cpu_to_le16(0xFFFA),			\
			.rx_mcs_160 = cpu_to_le16(0xFFFF),			\
			.tx_mcs_160 = cpu_to_le16(0xFFFF),			\
			.rx_mcs_80p80 = cpu_to_le16(0xFFFF),			\
			.tx_mcs_80p80 = cpu_to_le16(0xFFFF),			\
		},								\
	}

/* With ax_p2p, a P2P group owner's HE as an AP's, a P2P client's as a station's */
static u16 b67_p2p_types(u16 types)
{
	if (!b67_modparam_ax_p2p)
		return 0;
	return types & BIT(NL80211_IFTYPE_AP) ? BIT(NL80211_IFTYPE_P2P_GO) :
						BIT(NL80211_IFTYPE_P2P_CLIENT);
}

/*
 * The AP's TWT Responder (B2), as mt7915's and mt7996's: with it hostapd's
 * he_twt_responder decides whether a BSS has twt_responder, without which
 * mac80211 hands no TWT Setup to the driver (twt.c)
 */
static const struct ieee80211_sband_iftype_data b67_iftype_data[] = {
	{
		B67_IFTYPE_HE(BIT(NL80211_IFTYPE_AP),
			      IEEE80211_HE_MAC_CAP0_HTC_HE |
			      IEEE80211_HE_MAC_CAP0_TWT_RES,
			      IEEE80211_HE_MAC_CAP3_OMI_CONTROL,
			      IEEE80211_HE_PHY_CAP3_SU_BEAMFORMER,
			      IEEE80211_HE_PHY_CAP5_BEAMFORMEE_NUM_SND_DIM_UNDER_80MHZ_2,
			      IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE)
	},
	{
		B67_IFTYPE_HE(BIT(NL80211_IFTYPE_STATION), 0, 0, 0, 0, 0),
		/* The SU beamformee */
		.he_cap.he_cap_elem.phy_cap_info[4] =
			IEEE80211_HE_PHY_CAP4_SU_BEAMFORMEE |
			IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_UNDER_80MHZ_4,
		.he_cap.he_cap_elem.phy_cap_info[7] =
			IEEE80211_HE_PHY_CAP7_MAX_NC_1,
	},
};

/* Without what the AP's HE takes that is not known of the chip */
static void b67_he_less(const struct b67_wl *wl,
			struct ieee80211_he_cap_elem *elem)
{
	if (!b67_cap(wl, B67_CAP_TWT))
		elem->mac_cap_info[0] &= ~IEEE80211_HE_MAC_CAP0_TWT_RES;
	if (!b67_cap(wl, B67_CAP_OM))
		elem->mac_cap_info[3] &= ~IEEE80211_HE_MAC_CAP3_OMI_CONTROL;
	if (!b67_cap(wl, B67_CAP_ER_SU_106))
		elem->phy_cap_info[6] &=
			~IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE;
}

/*
 * With ax_ulofdma and ax_ultrig's B67_ULTRIG_CAPS: the AP's HE MAC capabilities
 * of stock's that b67's lack, at both bands (ofdma-ul.md 3, 14.12 [M]): BSR
 * and OM control UL MU data disable RX, for the A/B of whether the clients
 * answer triggers otherwise. A BSR is counted (b67_ul_ctl()); only UL OFDMA
 * acts on an OM Control's UL MU data disable (b67_ul_fit()).
 */
static void b67_ul_he_caps(const struct b67_wl *wl,
			   struct ieee80211_sband_iftype_data *data)
{
	u8 *mac = data->he_cap.he_cap_elem.mac_cap_info;

	if (!b67_ulofdma(wl) ||
	    !(b67_modparam_ax_ultrig & B67_ULTRIG_CAPS) ||
	    !(data->types_mask & BIT(NL80211_IFTYPE_AP)))
		return;
	mac[2] |= IEEE80211_HE_MAC_CAP2_BSR;
	mac[5] |= IEEE80211_HE_MAC_CAP5_OM_CTRL_UL_MU_DATA_DIS_RX;
}

/*
 * The PPE thresholds of @nss streams at the RU sizes of ru, BIT(0) for 242
 * tones (and fewer), BIT(1) for 484, BIT(2) for 996 and BIT(3) for 2x996: at
 * each PPET16 of BPSK and PPET8 of none, so 16 us of packet extension at every
 * constellation, as the nominal padding has it. The stock driver's are the
 * same, of two streams, of 242 and 484 tones on 2.4 GHz, even in a BSS of 20
 * MHz, and of all four sizes on 5 GHz, 2x996 too, which here goes with 160 MHz
 * (rates-vht-he.md 6). They are of the streams received: of fewer RX cores, of
 * as many streams as they take, as mt76's are of its chains.
 */
static void b67_he_ppe(u8 *ppe, u8 ru, unsigned int nss)
{
	unsigned int bit, end = 7 + nss * hweight8(ru) * 2 *
				IEEE80211_PPE_THRES_INFO_PPET_SIZE;

	ppe[0] = FIELD_PREP(IEEE80211_PPE_THRES_NSS_MASK, nss - 1) |
		 FIELD_PREP(IEEE80211_PPE_THRES_RU_INDEX_BITMASK_MASK, ru);
	/* Each PPET16 is 0, each PPET8 after it 7 */
	for (bit = 7; bit < end; bit++)
		if ((bit - 7) % (2 * IEEE80211_PPE_THRES_INFO_PPET_SIZE) >=
		    IEEE80211_PPE_THRES_INFO_PPET_SIZE)
			ppe[bit / 8] |= BIT(bit % 8);
}

/* Without STBC, to send it or, unless @rx, to receive it either */
static void b67_band_no_stbc(struct b67_wl *wl, bool rx)
{
	struct ieee80211_supported_band *sband = &wl->sband;

	sband->ht_cap.cap &= ~IEEE80211_HT_CAP_TX_STBC;
	if (!rx)
		sband->ht_cap.cap &= ~IEEE80211_HT_CAP_RX_STBC;
	if (b67_band_2g(wl))
		return;
	sband->vht_cap.cap &= ~IEEE80211_VHT_CAP_TXSTBC;
	if (!rx)
		sband->vht_cap.cap &= ~IEEE80211_VHT_CAP_RXSTBC_MASK;
}

/* Without the SU beamformer */
static void b67_band_no_bf(struct b67_wl *wl)
{
	struct ieee80211_he_cap_elem *elem;
	unsigned int i;

	if (!b67_band_2g(wl))
		wl->sband.vht_cap.cap &=
			~(IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
			  IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_MASK);
	/* The AP's and the station interface's */
	for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++) {
		elem = &wl->iftype_data[i].he_cap.he_cap_elem;
		elem->phy_cap_info[3] &= ~IEEE80211_HE_PHY_CAP3_SU_BEAMFORMER;
		elem->phy_cap_info[5] &=
			~IEEE80211_HE_PHY_CAP5_BEAMFORMEE_NUM_SND_DIM_UNDER_80MHZ_MASK;
	}
}

/*
 * Of one TX core: one stream to send, and neither STBC nor the SU beamformer,
 * which take two, as mt76's capabilities of one TX chain. What is received is
 * of the RX cores (b67_band_rx()). mac80211 leaves a station no more streams
 * than are sent here.
 */
static void b67_band_one(struct b67_wl *wl)
{
	unsigned int i;

	b67_band_no_stbc(wl, true);
	if (!b67_tx_enabled())
		return;
	b67_band_no_bf(wl);
	if (!b67_band_2g(wl))
		wl->sband.vht_cap.vht_mcs.tx_mcs_map = cpu_to_le16(0xFFFE);
	for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++)
		wl->iftype_data[i].he_cap.he_mcs_nss_supp.tx_mcs_80 =
			cpu_to_le16(0xFFFE);
}

/*
 * With a TX or RX core less, no SU beamformee: the stock driver's reports were
 * of both cores (sta-mode.md 6.2, session 6c [M]), and what the microcode
 * reports of one is not known [U]
 */
static void b67_he_no_bfee(struct ieee80211_sta_he_cap *he)
{
	he->he_cap_elem.phy_cap_info[4] &=
		~(IEEE80211_HE_PHY_CAP4_SU_BEAMFORMEE |
		  IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_UNDER_80MHZ_MASK);
	he->he_cap_elem.phy_cap_info[7] &= ~IEEE80211_HE_PHY_CAP7_MAX_NC_MASK;
}

/* Of a VHT or HE MCS map: no stream from @nss + 1 on */
static void b67_mcs_map_nss(__le16 *map, unsigned int nss)
{
	u16 m = le16_to_cpu(*map);
	unsigned int i;

	for (i = nss; i < NL80211_VHT_NSS_MAX; i++)
		m |= IEEE80211_VHT_MCS_NOT_SUPPORTED << (2 * i);
	*map = cpu_to_le16(m);
}

/*
 * Of @nss RX cores, fewer than the hardware has: as many streams to receive,
 * in the MCS set of HT and the RX maps of VHT and HE, as mt76's and ath11k's
 * of their RX chains. STBC to receive stays, as mt76's: one core receives
 * it too.
 */
static void b67_band_rx(struct b67_wl *wl, unsigned int nss)
{
	struct ieee80211_supported_band *sband = &wl->sband;
	struct ieee80211_sta_he_cap *he;
	unsigned int i;

	for (i = nss; i < IEEE80211_HT_MCS_UNEQUAL_MODULATION_START_BYTE; i++)
		sband->ht_cap.mcs.rx_mask[i] = 0;
	if (!b67_band_2g(wl))
		b67_mcs_map_nss(&sband->vht_cap.vht_mcs.rx_mcs_map, nss);
	if (!b67_tx_enabled())
		return;
	for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++) {
		he = &wl->iftype_data[i].he_cap;
		b67_mcs_map_nss(&he->he_mcs_nss_supp.rx_mcs_80, nss);
	}
}

/*
 * HE PHY byte 0, the channel width set, of every interface type: 40 MHz on
 * 2.4 GHz, 40 and 80 MHz on 5 GHz, with the band's bit of 242-tone RUs, B4 on
 * 2.4 GHz and B5 on 5 GHz, as the stock driver's beacons, 0x22 and 0x44
 * (rates-vht-he.md 9.11, ofdma-ul.md 3 [M]), and its association requests as
 * a station on both bands (sta-mode.md 6.2 H1.8, sessions 6b and 6e [M]), to
 * an AP of 20 MHz alone too. No host write is tied to the bits (9.11 [U]).
 * mac80211 keeps them for a station limited to 20 MHz, whose widths it takes
 * away (ieee80211_get_adjusted_he_cap()): the stock driver's at a limit of its
 * own was never captured, and whether the hardware then receives a 242-tone
 * RU of a wider HE MU PPDU is not known (sta-mode.md 6.2 H1.5, H1.6 [U]).
 */
static u8 b67_he_widths(const struct b67_wl *wl)
{
	if (!b67_band_2g(wl))
		return IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
		       IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_5G;
	return IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G |
	       IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G;
}

/*
 * EHT of the access points of the 802.11be cores (be_eht), of PPDUs to and from
 * one station: MCS 0 to 13 at @ntx streams to send and @nrx to receive, at the
 * widths of HE. The stock driver's beacons have the same MCS and streams, and a
 * nominal packet padding of 16 us for all of them [T4 wl0 #244], [L], which is
 * all that is taken of them. They also announce the beamformer and the
 * beamformee, OFDMA and MU-MIMO, SCS and OM Control, which b67 has not, or not
 * in EHT. MCS 14 (EHT DUP) is of 6 GHz [std], and stock has no MCS 15 either.
 */
static void b67_band_eht(struct b67_wl *wl, unsigned int ntx, unsigned int nrx)
{
	u8 nss = u8_encode_bits(nrx, IEEE80211_EHT_MCS_NSS_RX) |
		 u8_encode_bits(ntx, IEEE80211_EHT_MCS_NSS_TX);
	const struct ieee80211_eht_mcs_nss_supp_bw map = {
		.rx_tx_mcs9_max_nss = nss,
		.rx_tx_mcs11_max_nss = nss,
		.rx_tx_mcs13_max_nss = nss,
	};
	struct ieee80211_sta_eht_cap *eht;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++) {
		if (!(wl->iftype_data[i].types_mask & BIT(NL80211_IFTYPE_AP)))
			continue;
		eht = &wl->iftype_data[i].eht_cap;
		eht->has_eht = true;
		eht->eht_cap_elem.phy_cap_info[5] =
			u8_encode_bits(IEEE80211_EHT_PHY_CAP5_COMMON_NOMINAL_PKT_PAD_16US,
				       IEEE80211_EHT_PHY_CAP5_COMMON_NOMINAL_PKT_PAD_MASK);
		eht->eht_mcs_nss_supp.bw._80 = map;
		if (b67_has_160(wl))
			eht->eht_mcs_nss_supp.bw._160 = map;
	}
}

/*
 * The capabilities: HT of what is received, and so is VHT on 5 GHz, without
 * which mac80211 has no channel of 80 MHz: a monitor without TX has it too,
 * as the stock driver receives at 80 MHz (monitor.md 3), and without TX no
 * station sees it. HE is for an AP and a station interface, with TX alone,
 * without HE STBC and DCM to receive: the PHY as b67 sets it up decoded
 * neither [hw], and the setting that would make it is not known [U].
 * With TX they are of the TX and RX cores; hostapd takes them at its start,
 * mac80211 those of a station interface at each association. Of other TX
 * than RX streams, HT has the number of TX streams in its TX parameters
 * (IEEE 802.11-2020 9.4.2.55.4); VHT and HE have a TX and an RX map.
 */
static void b67_band_caps(struct b67_wl *wl)
{
	unsigned int ntx = hweight8(wl->ax.txchain);
	unsigned int nrx = hweight8(wl->ax.rxchain);
	struct ieee80211_supported_band *sband = &wl->sband;
	struct ieee80211_sta_he_cap *he;
	bool wide = b67_has_160(wl);
	unsigned int i;

	b67_ht_cap(&sband->ht_cap, b67_band_2g(wl));
	if (!b67_band_2g(wl))
		b67_vht_cap(&sband->vht_cap);
	if (b67_tx_enabled()) {
		BUILD_BUG_ON(ARRAY_SIZE(wl->iftype_data) !=
			     ARRAY_SIZE(b67_iftype_data));
		for (i = 0; i < ARRAY_SIZE(wl->iftype_data); i++) {
			wl->iftype_data[i] = b67_iftype_data[i];
			wl->iftype_data[i].types_mask |=
				b67_p2p_types(b67_iftype_data[i].types_mask);
			he = &wl->iftype_data[i].he_cap;
			he->he_cap_elem.phy_cap_info[0] = b67_he_widths(wl);
			b67_he_less(wl, &he->he_cap_elem);
			b67_ul_he_caps(wl, &wl->iftype_data[i]);
			b67_he_ppe(he->ppe_thres,
				   b67_band_2g(wl) ? GENMASK(1, 0) :
				   wide ? GENMASK(3, 0) : GENMASK(2, 0), nrx);
			if (min(ntx, nrx) < B67_PHY_AX_CORES)
				b67_he_no_bfee(he);
		}
		_ieee80211_set_sband_iftype_data(sband, wl->iftype_data,
						 ARRAY_SIZE(wl->iftype_data));
	}
	if (!b67_cap(wl, B67_CAP_STBC))
		b67_band_no_stbc(wl, false);
	b67_rc_txbf_be(wl);
	if (!b67_cap(wl, B67_CAP_TXBF) || (wl->chip->be && !wl->be_txbf))
		b67_band_no_bf(wl);
	if (nrx < B67_PHY_AX_CORES)
		b67_band_rx(wl, nrx);
	if (ntx == 1)
		b67_band_one(wl);
	/* From what is left at 80 MHz */
	if (wide)
		b67_band_160(wl);
	if (b67_tx_enabled() && wl->chip->be && modparam_be_eht)
		b67_band_eht(wl, ntx, nrx);
	if (ntx != nrx)
		sband->ht_cap.mcs.tx_params |=
			IEEE80211_HT_MCS_TX_RX_DIFF |
			FIELD_PREP(IEEE80211_HT_MCS_TX_MAX_STREAMS_MASK, ntx - 1);
}

/*
 * The 20 MHz channels of @chanspec that the band does not list yet; one of 160
 * MHz allows that width on all of its
 */
static void b67_band_add_inner(struct b67_wl *wl, u16 chanspec)
{
	struct ieee80211_channel *chan;
	unsigned int sb;
	u16 sub;
	int i;

	for (sb = 0; sb < BIT(b67_chanspec_bw(chanspec)); sb++) {
		sub = b67_chanspec_sub(chanspec, sb);
		i = b67_band_idx(wl, sub);
		if (i >= 0) {
			chan = &wl->channels[i];
		} else {
			chan = b67_add_channel(wl, sub);
			if (!chan)
				continue;
			chan->flags |= IEEE80211_CHAN_NO_20MHZ;
		}
		if (b67_chanspec_bw(chanspec) == 3)
			chan->flags &= ~IEEE80211_CHAN_NO_160MHZ;
	}
}

/*
 * The band's channels by frequency, in place: an insertion sort, which keeps
 * the order of equal ones (none: each channel is listed once)
 */
static void b67_band_sort(struct b67_wl *wl)
{
	struct ieee80211_channel *c = wl->channels;
	struct ieee80211_channel t;
	unsigned int i, j;

	for (i = 1; i < wl->sband.n_channels; i++) {
		t = c[i];
		for (j = i; j && c[j - 1].center_freq > t.center_freq; j--)
			c[j] = c[j - 1];
		c[j] = t;
	}
}

/*
 * The band of the chanspec, with the 20 MHz channels of the PHY's tables in
 * ascending order, as hostapd's Country element needs them: it has a triplet
 * for each run of consecutive channels in the order of the registration
 * (beacon.c hostapd_fill_subband_triplets()), so 1-11 is one, 36-48 and
 * 149-165 two; with the measured DFS chanspecs listed, 36-64, 100-144 and
 * 149-165. The band is sorted by frequency once all are in, the inner
 * channels of the wider chanspecs too, so the order holds whatever the
 * tables' order and whichever of their entries are hidden. The chanspec of
 * ax_chanspec is not put first: the core comes up on it and stays there until
 * a channel context is in use, as mac80211's default channel, the first
 * registered, is off-channel for the driver without one (b67_op_config()).
 * Only a monitor interface whose channel is not set goes to the default
 * channel, the band's lowest, as with other drivers: its channel context is
 * mac80211's default (iface.c ieee80211_add_virtual_monitor()).
 */
static void b67_band_init(struct b67_wl *wl)
{
	struct ieee80211_supported_band *sband = &wl->sband;
	unsigned int i;
	u32 flags;
	u16 cs;

	sband->channels = wl->channels;
	if (b67_band_2g(wl)) {
		sband->band = NL80211_BAND_2GHZ;
		sband->bitrates = b67_rates;
		sband->n_bitrates = ARRAY_SIZE(b67_rates);
	} else {
		sband->band = NL80211_BAND_5GHZ;
		sband->bitrates = b67_rates + B67_RATES_CCK;
		sband->n_bitrates = ARRAY_SIZE(b67_rates) -
				    B67_RATES_CCK;
	}
	b67_band_caps(wl);
	/*
	 * cfg80211 wants each 20 MHz of a wider channel listed
	 * (cfg80211_chandef_usable()). Those of a known wider chanspec that
	 * have no data of their own are listed without 20 MHz.
	 */
	for (i = 0; wl->phy->chandata(i, &cs, &flags); i++) {
		if (flags & B67_CHANDATA_NO_POWER ||
		    (cs ^ wl->chanspec) & B67_CHANSPEC_BAND ||
		    !b67_radar_listed(wl, cs))
			continue;
		if (flags & B67_CHANDATA_WIDE)
			b67_band_add_inner(wl, cs);
		else
			b67_add_channel(wl, cs);
	}
	b67_band_sort(wl);
}

/*
 * The BSSes of the stock driver's 5 GHz slice, on the channel, all with one
 * beacon interval: the registers of the TBTT are of the first one. Mesh
 * points among them with ax_mesh; in AP+STA a station interface besides, with
 * the address after theirs (b67_addrs()). A station interface alone needs
 * none: mac80211 checks none for one interface.
 */
static void b67_combinations(struct b67_wl *wl)
{
	struct ieee80211_iface_combination *c = &wl->if_comb;
	struct ieee80211_iface_limit *l = wl->if_limits;

	BUILD_BUG_ON(ARRAY_SIZE(wl->addrs) != 1 + B67_MBSS + 1);
	l[0].max = 1 + wl->mbss;
	l[0].types = BIT(NL80211_IFTYPE_AP);
	/* A mesh point's is a BSS too, which counts as one of them */
	if (modparam_ax_mesh)
		l[0].types |= BIT(NL80211_IFTYPE_MESH_POINT);
	/* So is a P2P group owner's, and a P2P client is a station interface */
	if (b67_modparam_ax_p2p)
		l[0].types |= BIT(NL80211_IFTYPE_P2P_GO);
	c->limits = l;
	c->n_limits = 1;
	c->max_interfaces = 1 + wl->mbss;
	if (wl->apsta) {
		l[1].max = 1;
		l[1].types = BIT(NL80211_IFTYPE_STATION);
		if (b67_modparam_ax_p2p)
			l[1].types |= BIT(NL80211_IFTYPE_P2P_CLIENT);
		c->n_limits = 2;
		c->max_interfaces++;
	}
	c->num_different_channels = 1;
	c->beacon_int_infra_match = true;
}

/*
 * mac80211's extended capabilities of all interfaces, which cfg80211 wants in
 * those of each interface type too: extended channel switching, as mac80211
 * emulates the channel contexts (CHANCTX_STA_CSA), and operating mode
 * notification. And A-MSDUs of 8 MSDUs at most, the stock driver's: each MSDU
 * of a session's 64 MPDUs takes a receive buffer. The stock AP's element is
 * 04000800000000c001 at 5 GHz and 05000800000000c001 at 2.4 GHz
 * (rates-vht-he.md 6): bytes 0, 7 and 8 are these. Its BSS transition (bit 19)
 * and 20/40 coexistence (bit 0) are hostapd's to set: a bit here is in every
 * beacon.
 */
static const u8 b67_ext_capa[] = {
	[0] = WLAN_EXT_CAPA1_EXT_CHANNEL_SWITCHING,
	[7] = WLAN_EXT_CAPA8_OPMODE_NOTIF |
	      WLAN_EXT_CAPA8_MAX_MSDU_IN_AMSDU_LSB,
	[8] = WLAN_EXT_CAPA9_MAX_MSDU_IN_AMSDU_MSB,
};

#define B67_IFTYPE_EXT_CAPA(type)					\
	.iftype = (type),						\
	.extended_capabilities = b67_ext_capa,				\
	.extended_capabilities_mask = b67_ext_capa,			\
	.extended_capabilities_len = sizeof(b67_ext_capa)

/*
 * The same of a station interface, whose are in its association requests,
 * and with ax_p2p those of P2P group owners and clients, the last two
 */
static const struct wiphy_iftype_ext_capab b67_iftype_ext_capa[] = {
	{ B67_IFTYPE_EXT_CAPA(NL80211_IFTYPE_AP) },
	{ B67_IFTYPE_EXT_CAPA(NL80211_IFTYPE_STATION) },
	{ B67_IFTYPE_EXT_CAPA(NL80211_IFTYPE_P2P_GO) },
	{ B67_IFTYPE_EXT_CAPA(NL80211_IFTYPE_P2P_CLIENT) },
};

/*
 * P2P group owners and clients (ax_p2p), with the extended capabilities of an
 * AP and a station; without it, neither those nor the types. No notice of
 * absence and no CT window: mac80211 offers the CT window and opportunistic
 * power save of a group owner's BSS, which b67 has not, as BSS parameters,
 * which cfg80211's register turns into NL80211_FEATURE_P2P_GO_CTWIN and
 * NL80211_FEATURE_P2P_GO_OPPPS. A group owner's notice of absence, which a
 * client's mac80211 tells the driver (BSS_CHANGED_P2P_PS), is not kept to.
 */
static void b67_p2p_hw(struct ieee80211_hw *hw)
{
	if (!b67_modparam_ax_p2p) {
		hw->wiphy->num_iftype_ext_capab -= 2;
		return;
	}
	hw->wiphy->interface_modes |= BIT(NL80211_IFTYPE_P2P_GO);
	if (((struct b67_wl *)hw->priv)->sta)
		hw->wiphy->interface_modes |= BIT(NL80211_IFTYPE_P2P_CLIENT);
	else
		hw->wiphy->num_iftype_ext_capab--;
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 18, 0)
	hw->wiphy->bss_param_support &= ~(WIPHY_BSS_PARAM_P2P_CTWINDOW |
					  WIPHY_BSS_PARAM_P2P_OPPPS);
#endif
}

/*
 * The address and, for the BSSes in addition to the first and a station
 * interface in AP+STA, locally administered ones with the next indices in the
 * block of 16 that the low nibble is: SHM 0x308 has one address for them, as
 * b43's mbss_addrs. The first BSS can have any address. Userspace takes them
 * in order.
 */
static void b67_addrs(struct b67_wl *wl)
{
	unsigned int i;
	u8 *a;

	ether_addr_copy(wl->addrs[0].addr, wl->addr);
	for (i = 1; i < ARRAY_SIZE(wl->addrs); i++) {
		a = wl->addrs[i].addr;
		cfg80211_gen_new_bssid(wl->addr, ilog2(B67_BSSES), i, a);
		a[0] |= 0x02;
	}
}

/*
 * The TX and RX cores, as the stock driver's "wl txchain" and "wl rxchain"
 * (phy/chains.md 3, 8.3.1), with the capabilities of their streams: while
 * stopped, from the next start on. The stock driver changes either while
 * up, but mac80211 takes no set while started and has no way to announce
 * other capabilities then, which hostapd took at its start and each
 * station at its association; mt76, ath11k, iwlwifi and rtw89 set theirs
 * while stopped alone too. On 2.4 GHz both cores alone: no capture has one
 * TX or RX core there (chains.md 8, G5); the RX change was captured at
 * 36/20, and it is taken at each chanspec of 5 GHz, as the TX change is.
 */
static int b67_op_set_antenna(struct ieee80211_hw *hw, B43N_OP_RADIO_IDX
			      u32 tx_ant, u32 rx_ant)
{
	struct b67_wl *wl = hw->priv;
	int err = 0;

	if (!tx_ant || tx_ant & ~B67_PHY_AX_CORE_MASK ||
	    !rx_ant || rx_ant & ~B67_PHY_AX_CORE_MASK ||
	    (b67_band_2g(wl) && (tx_ant != B67_PHY_AX_CORE_MASK ||
				 rx_ant != B67_PHY_AX_CORE_MASK)))
		return -EINVAL;
	mutex_lock(&wl->mutex);
	if (wl->started) {
		err = -EBUSY;
	} else {
		wl->ax.txchain = tx_ant;
		wl->ax.rxchain = rx_ant;
		b67_band_caps(wl);
	}
	mutex_unlock(&wl->mutex);
	return err;
}

static int b67_op_get_antenna(struct ieee80211_hw *hw, B43N_OP_RADIO_IDX
			      u32 *tx_ant, u32 *rx_ant)
{
	struct b67_wl *wl = hw->priv;

	*tx_ant = wl->ax.txchain;
	*rx_ant = wl->ax.rxchain;
	return 0;
}

static const struct ieee80211_ops b67_hw_ops = {
	.add_chanctx		= ieee80211_emulate_add_chanctx,
	.remove_chanctx		= ieee80211_emulate_remove_chanctx,
	.change_chanctx		= ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx	= ieee80211_emulate_switch_vif_chanctx,
	.tx			= b67_op_tx,
	.wake_tx_queue		= b67_op_wake_tx_queue,
	.start			= b67_op_start,
	.stop			= b67_op_stop,
	.reconfig_complete	= b67_op_reconfig_complete,
	.config			= b67_op_config,
	.channel_switch_beacon	= b67_op_channel_switch_beacon,
	.get_txpower		= b67_op_get_txpower,
	.sw_scan_start		= b67_op_sw_scan_start,
	.sw_scan_complete	= b67_op_sw_scan_complete,
	.add_interface		= b67_op_add_interface,
	.remove_interface	= b67_op_remove_interface,
	.start_ap		= b67_op_start_ap,
	.stop_ap		= b67_op_stop_ap,
	.bss_info_changed	= b67_op_bss_info_changed,
	.get_tsf		= b67_op_get_tsf,
	.set_tsf		= b67_op_set_tsf,
	.set_tim		= b67_op_set_tim,
	.sta_notify		= b67_op_sta_notify,
	.add_twt_setup		= b67_twt_op_setup,
	.twt_teardown_request	= b67_twt_op_teardown,
	.release_buffered_frames = b67_op_release_buffered_frames,
	.sta_state		= b67_op_sta_state,
	.sta_pre_rcu_remove	= b67_op_sta_pre_rcu_remove,
	.sta_set_4addr		= b67_op_sta_set_4addr,
	.flush			= b67_op_flush,
	.flush_sta		= b67_op_flush_sta,
	.set_key		= b67_op_set_key,
	.conf_tx		= b67_op_conf_tx,
	.set_rts_threshold	= b67_op_set_rts_threshold,
	.set_bitrate_mask	= b67_op_set_bitrate_mask,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
	.link_sta_rc_update	= b67_op_link_sta_rc_update,
#else
	.sta_rc_update		= b67_op_sta_rc_update,
#endif
	.can_aggregate_in_amsdu	= b67_op_can_aggregate_in_amsdu,
	.sta_statistics		= b67_op_sta_statistics,
	.ampdu_action		= b67_op_ampdu_action,
	.configure_filter	= b67_op_configure_filter,
	.get_survey		= b67_op_get_survey,
	.set_antenna		= b67_op_set_antenna,
	.get_antenna		= b67_op_get_antenna,
};

/*
 * mac80211's throughput trigger of the radio (FULLAX G20), "phy<N>tpt": on
 * while the radio is, and blinking faster with more traffic, at mt76's
 * steps (throughput in kbit/s, the blink in ms). The WiFi LEDs are the
 * board's own, GPIO LEDs of their own device (stock's WL0Act_14 and
 * WL1Act_15, mac/ap.md 12.1.1): its configuration binds them to the trigger.
 */
static const struct ieee80211_tpt_blink b67_tpt_blink[] = {
	{ .throughput = 0, .blink_time = 334 },
	{ .throughput = 1 * 1024, .blink_time = 260 },
	{ .throughput = 5 * 1024, .blink_time = 220 },
	{ .throughput = 10 * 1024, .blink_time = 190 },
	{ .throughput = 20 * 1024, .blink_time = 170 },
	{ .throughput = 50 * 1024, .blink_time = 150 },
	{ .throughput = 70 * 1024, .blink_time = 130 },
	{ .throughput = 100 * 1024, .blink_time = 110 },
	{ .throughput = 200 * 1024, .blink_time = 80 },
	{ .throughput = 300 * 1024, .blink_time = 50 },
};

/*
 * What the hardware and the driver do, for mac80211 and cfg80211; after
 * b67_prepare()
 */
static void b67_hw_caps(struct b67_wl *wl)
{
	struct ieee80211_hw *hw = wl->hw;

	b67_band_init(wl);
	hw->wiphy->bands[wl->sband.band] = &wl->sband;
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_MONITOR);
	hw->wiphy->reg_notifier = b67_reg_notifier;
	hw->sta_data_size = sizeof(struct b67_sta);
	hw->txq_data_size = sizeof(struct b67_txq_priv);
	hw->vif_data_size = sizeof(struct b67_bss);
	hw->max_rates = B67_STA_RATES;
	ieee80211_hw_set(hw, RX_INCLUDES_FCS);
	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, HAS_RATE_CONTROL);
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	/*
	 * The A-MSDU bit of the ADDBA request and response, as the stock
	 * driver's (dma.md 12.10.7): rx.c takes their subframes
	 */
	ieee80211_hw_set(hw, SUPPORTS_AMSDU_IN_AMPDU);
	/*
	 * mac80211 takes HT, VHT and HE, which the bands have without TX too,
	 * only with a queue for each access category. Without TX no frame
	 * gets to the hardware: .tx frees each, also those that the pulls of
	 * mac80211's TX queues hand it. No queue is stopped or woken but for a
	 * restart (b67_restart()).
	 */
	hw->queues = IEEE80211_NUM_ACS;
	if (b67_tx_enabled()) {
		/* A station interface alone, or in AP+STA (b67_combinations()) */
		hw->wiphy->interface_modes |= BIT(NL80211_IFTYPE_AP);
		if (wl->sta)
			hw->wiphy->interface_modes |=
				BIT(NL80211_IFTYPE_STATION);
		if (modparam_ax_mesh)
			hw->wiphy->interface_modes |=
				BIT(NL80211_IFTYPE_MESH_POINT);
		hw->wiphy->max_ap_assoc_sta = B67_STAS;
		hw->wiphy->iftype_ext_capab = b67_iftype_ext_capa;
		hw->wiphy->num_iftype_ext_capab =
			ARRAY_SIZE(b67_iftype_ext_capa);
		b67_p2p_hw(hw);
		/*
		 * With U-APSD in the WMM element of hostapd's beacons: the
		 * service periods are mac80211's, of its frames and those of
		 * the TX queues (b67_op_release_buffered_frames())
		 */
		hw->wiphy->flags |= WIPHY_FLAG_HAS_CHANNEL_SWITCH |
				    WIPHY_FLAG_AP_UAPSD;
		/* The BSS's bandwidth, as of 20/40 coexistence: a move */
		hw->wiphy->features |= NL80211_FEATURE_AP_MODE_CHAN_WIDTH_CHANGE;
		/* mac80211 sets both: 4-address frames with ax_wds only */
		if (!modparam_ax_wds)
			hw->wiphy->flags &= ~(WIPHY_FLAG_4ADDR_AP |
					      WIPHY_FLAG_4ADDR_STATION);
		if (modparam_ax_tdls)
			hw->wiphy->flags |= WIPHY_FLAG_SUPPORTS_TDLS;
		if (b67_modparam_ax_staps) {
			ieee80211_hw_set(hw, SUPPORTS_PS);
			ieee80211_hw_set(hw, PS_NULLFUNC_STACK);
		}
		if (modparam_ax_tpc)
			hw->wiphy->features |=
				NL80211_FEATURE_TX_POWER_INSERTION;
		if (modparam_ax_bcnrate)
			wiphy_ext_feature_set(hw->wiphy,
					      NL80211_EXT_FEATURE_BEACON_RATE_LEGACY);
		/*
		 * mac80211 holds the group frames for after a DTIM, so that the
		 * group bit in the MIC of a protected beacon is its own
		 * (b67_bss_decide())
		 */
		if (b67_modparam_ax_bcnprot && !B67_HAVE_DTIM_COUNT) {
			dev_warn(&wl->core->dev, "no beacon protection (ax_bcnprot): mac80211 has no ieee80211_beacon_set_dtim_count()\n");
			b67_modparam_ax_bcnprot = false;
		}
		if (b67_bcnprot_on(wl)) {
			wiphy_ext_feature_set(hw->wiphy,
					      NL80211_EXT_FEATURE_BEACON_PROTECTION);
			ieee80211_hw_set(hw, HOST_BROADCAST_PS_BUFFERING);
		}
		wl->apsta = modparam_ax_apsta && wl->sta;
		b67_addrs(wl);
		hw->wiphy->addresses = wl->addrs;
		hw->wiphy->n_addresses = 1;
		/* One interface alone is no combination */
		if (wl->mbss || wl->apsta) {
			b67_combinations(wl);
			/* With ax_dfs, the radar widths for mac80211's CAC */
			hw->wiphy->iface_combinations =
				b67_radar_comb(wl, &wl->if_comb);
			hw->wiphy->n_iface_combinations = 1;
			hw->wiphy->n_addresses += wl->mbss + wl->apsta;
		}
		hw->wiphy->available_antennas_tx = B67_PHY_AX_CORE_MASK;
		hw->wiphy->available_antennas_rx = B67_PHY_AX_CORE_MASK;
		ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
		ieee80211_hw_set(hw, MFP_CAPABLE);
		hw->extra_tx_headroom = sizeof(struct b67_txhdr);
		wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_AQL);
		/* The TX status has the airtime */
		wiphy_ext_feature_set(hw->wiphy,
				      NL80211_EXT_FEATURE_AIRTIME_FAIRNESS);
		/*
		 * mac80211's BSS color change: its count is a channel
		 * switch's (b67_cntdwn()), and the color is in the
		 * stations' link records and HE PLCP only (rates-vht-he.md 1,
		 * rates-ax.md 2)
		 */
		wiphy_ext_feature_set(hw->wiphy,
				      NL80211_EXT_FEATURE_BSS_COLOR);
		/*
		 * A station's pairwise key replaced without mac80211's flush
		 * of all queues: the slot's frames in flight keep the old key
		 * (b67_key_sta_set())
		 */
		if (b67_modparam_ax_ptk0)
			wiphy_ext_feature_set(hw->wiphy,
					      NL80211_EXT_FEATURE_CAN_REPLACE_PTK0);
		/*
		 * Multiple BSSID sets of all the AP interfaces at most. Without
		 * EMA all profiles are in each beacon, which b67_beacon_get()
		 * takes up to the template's size. With ax_ema they take turns
		 * in the beacons, a template write for each TBTT, in the
		 * timing of beacon protection's (b67_each_tbtt()): a beacon of
		 * the set for each nontransmitted BSS at most, as hostapd puts
		 * one profile at least in each Multiple BSSID element
		 * (hostapd_eid_mbssid_elem()), and nl80211 takes no more
		 * elements than the periodicity.
		 */
		if (b67_modparam_ax_mbssid &&
		    b67_cap(wl, B67_CAP_MBSSID)) {
			hw->wiphy->mbssid_max_interfaces = 1 + wl->mbss;
			if (b67_modparam_ax_ema)
				hw->wiphy->ema_max_profile_periodicity =
					wl->mbss;
		}
	}
	/* mac80211 builds A-MSDUs only on its fast path, which data then takes */
	if (b67_tx_enabled() && b67_amsdu_tx(wl)) {
		ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
		ieee80211_hw_set(hw, TX_AMSDU);
		hw->max_tx_fragments = B67_TX_PIECES;
		if (modparam_ax_amsdu == 1)
			ieee80211_hw_set(hw, TX_FRAG_LIST);
	}
	hw->radiotap_mcs_details |= IEEE80211_RADIOTAP_MCS_HAVE_FEC |
				    IEEE80211_RADIOTAP_MCS_HAVE_STBC;
	hw->radiotap_vht_details |= IEEE80211_RADIOTAP_VHT_KNOWN_STBC;
	/* Of the TSF, at a point of the frame that is not known */
	hw->radiotap_timestamp.units_pos =
		IEEE80211_RADIOTAP_TIMESTAMP_UNIT_US |
		IEEE80211_RADIOTAP_TIMESTAMP_SPOS_UNKNOWN;
	/* None without mac80211's LEDs */
	ieee80211_create_tpt_led_trigger(hw, IEEE80211_TPT_LEDTRIG_FL_RADIO,
					 b67_tpt_blink,
					 ARRAY_SIZE(b67_tpt_blink));
}

static char *modparam_ax_mac[2];
module_param_array_named(ax_mac, modparam_ax_mac, charp, NULL, 0444);
MODULE_PARM_DESC(ax_mac,
		 "MAC address of the 802.11ax core, per bus, on the BCM6764 of the 5 GHz one, then the 2.4 GHz one; default: 02:00:00:00:00 and the number");

static int b67_mac_addr(struct b67_wl *wl)
{
	unsigned int unit = wl->core->bus->unit;
	const char *mac = NULL;

	if (unit < ARRAY_SIZE(modparam_ax_mac))
		mac = modparam_ax_mac[unit];
	if (!mac) {
		/* Locally administered, one for each bus */
		wl->addr[0] = 0x02;
		wl->addr[ETH_ALEN - 1] = unit;
		return 0;
	}
	if (mac_pton(mac, wl->addr) && is_valid_ether_addr(wl->addr))
		return 0;
	dev_err(&wl->core->dev, "ax_mac: %s is no interface's address\n", mac);
	return -EINVAL;
}

static int b67_probe(struct bcmn_device *core)
{
	struct bcmn_device *phy = bcmn_find_core(core->bus, BCMN_CORE_PHY_AC);
	const struct b67_chip *chip;
	struct ieee80211_hw *hw;
	struct b67_wl *wl;
	int err;

	dev_info(&core->dev, "802.11 core rev %u, AC-PHY core rev %d\n",
		 core->id.rev, phy ? phy->id.rev : -1);
	dev_info(&core->dev, "802.11 core wrapper: ioctl 0x%08x, iost 0x%08x, resetctrl 0x%08x\n",
		 bcmn_aread32(core, BCMN_IOCTL),
		 bcmn_aread32(core, BCMN_IOST),
		 bcmn_aread32(core, BCMN_RESET_CTL));
	chip = b67_chip_find(core);
	if (!chip) {
		dev_info(&core->dev, "no firmware known for chip %u core rev %u\n",
			 core->bus->chipinfo.id, core->id.rev);
		return -EOPNOTSUPP;
	}
	if (!core->wrap2) {
		dev_err(&core->dev, "second master wrapper not found\n");
		return -ENODEV;
	}

	hw = ieee80211_alloc_hw(sizeof(*wl), &b67_hw_ops);
	if (!hw)
		return -ENOMEM;
	wl = hw->priv;
	wl->hw = hw;
	wl->core = core;
	wl->chip = chip;
	wl->phy = chip->phy;
	wl->phy->defaults(wl);
	if (b67_cap(wl, B67_CAP_GAPDUMP))
		b67_bfgap_alloc(wl);
	spin_lock_init(&wl->irq_lock);
	spin_lock_init(&wl->pull_lock);
	spin_lock_init(&wl->rx_lock);
	spin_lock_init(&wl->ap.assoc_lock);
	mutex_init(&wl->mutex);
	INIT_WORK(&wl->ap.ofdma.work, b67_ofdma_work);
	INIT_WORK(&wl->ap.ul.work, b67_ul_work);
	INIT_DELAYED_WORK(&wl->power_work, b67_power_work);
	INIT_DELAYED_WORK(&wl->survey_work, b67_survey_work);
	INIT_DELAYED_WORK(&wl->noise_work, b67_noise_work);
	INIT_WORK(&wl->jobs_work, b67_jobs_work);
	INIT_WORK(&wl->mgd.ps.work, b67_mgd_ps_work);
	skb_queue_head_init(&wl->mgd.ps.held);
	spin_lock_init(&wl->mgd.ps.lock);
	wiphy_delayed_work_init(&wl->watch.work, b67_tx_watch);
	wiphy_work_init(&wl->watch.fatal.work, b67_fatal_work);
	wiphy_work_init(&wl->watch.replay_work, b67_replay_work);
	wl->survey_idx = -1;
	wl->noise_idx = -1;
	wl->power = INT_MAX;
	wl->rts_thresh = B67_RTS_THRESH_OFF;
	if (b67_cap(wl, B67_CAP_MBSS))
		wl->mbss = B67_MBSS_AX;
	else if (chip->be)
		wl->mbss = clamp(modparam_be_aps, 1U, 1U + B67_MBSS) - 1;
	wl->sta = b67_cap(wl, B67_CAP_STA) ||
		  (wl->chip->be && modparam_be_sta);
	err = b67_mac_addr(wl);
	if (!err && chip->be)
		err = b67_be_attach(wl);
	if (err)
		goto err_free;

	/*
	 * Not bound to a CPU, so that the scheduler runs it on one that is free,
	 * not on the one that forwards the frames; FIFO at the lowest priority,
	 * as mt76's TX worker: it runs before the normal tasks, ksoftirqd among
	 * them, and after the interrupt threads. Parked until the start.
	 */
	wl->pull_task = kthread_create(b67_pull_thread, wl, "b67-tx-%s",
				       wiphy_name(hw->wiphy));
	if (IS_ERR(wl->pull_task)) {
		err = PTR_ERR(wl->pull_task);
		wl->pull_task = NULL;
		goto err_free;
	}
	sched_set_fifo_low(wl->pull_task);
	kthread_park(wl->pull_task);
	/*
	 * Threaded from the first up (b67_napi_on()), so that the scheduler
	 * places the polls, the RX one with the forwarding work of the frames,
	 * off the CPU of the interrupts. GRO on; both are switches in debugfs.
	 */
	wl->napi_dev = alloc_netdev_dummy(0);
	if (!wl->napi_dev) {
		err = -ENOMEM;
		goto err_free;
	}
	strscpy(wl->napi_dev->name, wiphy_name(hw->wiphy),
		sizeof(wl->napi_dev->name));
	netif_napi_add(wl->napi_dev, &wl->rx_napi, b67_rx_poll);
	netif_napi_add_tx(wl->napi_dev, &wl->tx_napi, b67_tx_poll);
	hrtimer_setup(&wl->rx_repoll, b67_rx_repoll, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	wl->rx_gro = true;
	err = b67_prepare(wl);
	if (err)
		goto err_free;
	err = b67_radar_alloc(wl);
	if (err)
		goto err_unprepare;
	err = wl->phy->watch_alloc(wl);
	if (err)
		goto err_unprepare;

	b67_hw_caps(wl);
	SET_IEEE80211_DEV(hw, &core->dev);
	SET_IEEE80211_PERM_ADDR(hw, wl->addr);
	err = ieee80211_register_hw(hw);
	if (err) {
		dev_err(&core->dev, "not registered with mac80211 (%d)\n",
			err);
		goto err_unprepare;
	}
	bcmn_set_drvdata(core, hw);
	b67_debugfs_add(wl);
	dev_info(&core->dev, "%s: receive%s, %d channels, the first at %u MHz\n",
		 wiphy_name(hw->wiphy),
		 b67_tx_enabled() ? " and transmit" : " only",
		 wl->sband.n_channels,
		 wl->channels[0].center_freq);
	return 0;

err_unprepare:
	wl->phy->watch_free(wl);
	b67_radar_free(wl);
	b67_unprepare(wl);
err_free:
	if (wl->napi_dev) {
		netif_napi_del(&wl->tx_napi);
		netif_napi_del(&wl->rx_napi);
		free_netdev(wl->napi_dev);
	}
	if (wl->pull_task)
		kthread_stop(wl->pull_task);
	b67_be_detach(wl);
	ieee80211_free_hw(hw);
	return err;
}

static void b67_remove(struct bcmn_device *core)
{
	struct ieee80211_hw *hw = bcmn_get_drvdata(core);
	struct b67_wl *wl = hw->priv;

	b67_debugfs_remove(wl);
	/*
	 * The alarm of a restart whose start failed: mac80211 does not stop
	 * a driver that it has not started, and its unregister does not
	 * cancel a delayed work's timer
	 */
	wiphy_lock(hw->wiphy);
	wiphy_delayed_work_cancel(hw->wiphy, &wl->watch.work);
	wiphy_unlock(hw->wiphy);
	ieee80211_unregister_hw(hw);
	netif_napi_del(&wl->tx_napi);
	netif_napi_del(&wl->rx_napi);
	free_netdev(wl->napi_dev);
	kthread_stop(wl->pull_task);
	wl->phy->watch_free(wl);
	b67_radar_free(wl);
	b67_unprepare(wl);
	b67_be_detach(wl);
	ieee80211_free_hw(hw);
}

static struct bcmn_driver b67_bcma_driver = {
	.name		= "b67",
	.id_table	= b67_bcma_tbl,
	.probe		= b67_probe,
	.remove		= b67_remove,
};

int __init b67_driver_init(void)
{
	return bcmn_driver_register(&b67_bcma_driver);
}

void b67_driver_exit(void)
{
	bcmn_driver_unregister(&b67_bcma_driver);
}

/*
 * The 802.11ax cores of the BCA SoCs (rev 128 on): up and down
 *
 * An up brings the core to running microcode on both of its PSMs, with the
 * VASIP and SMC code loaded, initialises the PHY and radio for one chanspec,
 * and enables the MAC and the interrupts.
 */

static ushort modparam_ax_chanspec[2];
module_param_array_named(ax_chanspec, modparam_ax_chanspec, ushort, NULL,
			 0444);
MODULE_PARM_DESC(ax_chanspec,
		 "Chanspec of the 802.11ax core at its up, per bus as ax_mac; 0: 6/20 on the 2.4 GHz core, 36/20 on the 5 GHz one, 36/80 on the BCM6764's");

#define B67_PMU_MAXRES			0x7FFFFFFF
#define B67_PMU_SETTLE_US		15000	/* Longest resource transition */
#define B67_PMU_IDLE_US			64	/* Two ILP periods */
#define B67_XTAL_KHZ			50000
/* PLL control 2 and 3 for spur avoidance: MAC clock 240.04 MHz, not 242.25 */
#define B67_PMU_PLL2_SPURAVOID		0x00000391
#define B67_PMU_PLL3_SPURAVOID		0x0009C400

#define B67_PSM_TIMEOUT_US		20000
#define B67_SUSPEND_TIMEOUT_US		83000	/* Outlasts a frame at 1 Mbit/s */
/* For the frames posted on the PHY's chanspec, before a visit or the way back */
#define B67_VISIT_DRAIN_US		30000
#define B67_UCODE_ACTIVE_US		20000
#define B67_IRQ_TEST_US			1000	/* Timer that tests the 802.11 line */
#define B67_SHM_SC_KEEP			0x0009	/* Unknown; kept across initvals */

/* Coreinit */
#define B67_MMIO_QT_UNK_B60		0xB60
#define B67_MMIO_QT_UNK_9EE		0x9EE
#define B67_MMIO_QT_READY		0x9CC
#define  B67_QT_READY_START		0x0005
#define  B67_QT_READY_DONE		0x0004
#define B67_MMIO_QT_UNK_9DA		0x9DA
/* An entry is selected, written and committed (inferred) */
#define B67_MMIO_QT_SEL			0x9D2
#define  B67_QT_SEL_COMMIT		0x0400
#define B67_MMIO_QT_UNK_9D4		0x9D4
#define B67_MMIO_QT_UNK_9D6		0x9D6
#define B67_MMIO_QT_UNK_9D8		0x9D8
#define B67_MMIO_QT_UNK_9E0		0x9E0
#define B67_MMIO_QT_UNK_A12		0xA12
#define B67_MMIO_QT_UNK_CD6		0xCD6
#define B67_MMIO_QT_UNK_9F2		0x9F2
#define B67_MMIO_QT_UNK_B9E		0xB9E
/* A command, with the first and last entry and their count (inferred) */
#define B67_MMIO_QT_CMD			0x9C0
#define  B67_QT_CMD_BUSY		0x8000
#define  B67_QT_CMD_ENTRY		0x0FF0
#define B67_MMIO_QT_CMD_COUNT		0x9C2
#define B67_MMIO_QT_CMD_FIRST		0x9C4
#define B67_MMIO_QT_CMD_LAST		0x9C6
#define B67_QT_POLLS			1000
#define B67_SRCHM_ENTRIES		16
#define B67_PSMX_IRQ_MASK		0x00002000
#define B67_MMIO_UNK_6A2		0x6A2
#define B67_PWRUP_DLY			0x0612
#define B67_MMIO_UNK_884		0x884
#define  B67_UNK_884_GPIO		0x0002	/* Set with the GPIO handover */
#define B67_SHM_SH_UNK_056		0x0056
#define B67_SHM_SH_PARAMS		0x1B48

/* GPIO 0..2, which the PHY init hands to chip control */
#define B67_GPIO_PHY			0x00000007

/* The VASIP program and data, from the AX-PHY core's base */
#define B67_VASIP_WINDOW		SZ_128K

/* The error log of a slave wrapper */
#define B67_AI_ERRLOGCTRL		0x0900
#define  B67_AI_ERRLOGCTRL_TO_EN	0x00000200	/* Timeout enable */
#define  B67_AI_ERRLOGCTRL_TO_EXP	0x000001F0	/* Timeout: 2^n cycles */
#define B67_AI_ERRLOGDONE		0x0904
#define  B67_AI_ERRLOGDONE_CLEAR	0x00000003
#define B67_AI_ERRLOGSTATUS		0x0908	/* 1 slave error, 2 timeout, 3 decode error */
#define  B67_AI_ERRLOGSTATUS_TIMEOUT		0x00000002
#define B67_AI_ERRLOGADDRLO		0x090C
#define B67_AI_ERRLOGADDRHI		0x0910
#define B67_AI_ERRLOGFLAGS		0x091C
#define B67_BP_TIMEOUT_EXP		19
#define B67_AI_ERRLOGCTRL_BP_TIMEOUT \
	(B67_AI_ERRLOGCTRL_TO_EN | \
	 FIELD_PREP(B67_AI_ERRLOGCTRL_TO_EXP, B67_BP_TIMEOUT_EXP))
#define B67_WINDOW_RECOVER_US		20000	/* Logged within 2.7 ms so far */

#define B67_PHY_AX_UNK_1409		0x1409
#define  B67_PHY_AX_UNK_1409_SET	0x8000
#define B67_PHY_AX_UNK_1410		0x1410
#define B67_PHY_AX_UNK_140B		0x140b
#define  B67_PHY_AX_UNK_140B_SET1	0x0001
#define  B67_PHY_AX_UNK_140B_SET2	0x0002
/* Saved before the PHY reset release and written back after it */
#define B67_PHY_AX_UNK_0645		0x0645
#define B67_PHY_AX_UNK_0845		0x0845

static const struct b67_regs b67_regs_ax = {
	.ifsctl			= 0x688,
	.unk_69c		= 0x69c,
	.pwrup_dly		= 0x6c8,
	.unk_874		= 0x874,
	.unk_878		= 0x878,
	.unk_87e		= 0x87e,
	.shm_ready		= 0x0422,
	.shm_noise		= 0x03b0,
	.shm_bssid		= 0x0456,
	.shm_bss_mask		= 0x0314,
	.shm_pretbtt2		= 0x031a,
	.shm_pwr_ofdm6		= 0x0512,
	.shm_pwr_cck1		= 0x0612,
	.shm_survey_tx		= 0x1440,
	.shm_survey_bss_rx	= 0x1444,
	.shm_survey_rx_busy	= 0x14e8,
	.shm_amt_info		= 0x1558,
	.shm_keyw		= 0x1758,
};

/*
 * MMIO as the capture's writes have it, at the places of the AX ones in the
 * same functions; shared memory by the tables of offsets in the stock driver's
 * data, and by the capture of 1223-1803, which has accesses of all of these but
 * 0x4ee and 0x3d4
 */
static const struct b67_regs b67_regs_be = {
	.ifsctl			= 0x69a,
	.unk_69c		= 0x688,
	.pwrup_dly		= 0x6ee,
	.unk_874		= 0x7fa,
	.unk_878		= 0x7fe,
	.unk_87e		= 0x8b4,
	.shm_ready		= 0x04ee,
	.shm_noise		= 0x03d4,
	.shm_bssid		= 0x046c,
	.shm_bss_mask		= 0x0310,
	.shm_pretbtt2		= 0x0316,
	.shm_pwr_ofdm6		= 0x054a,
	.shm_pwr_cck1		= 0x064a,
	.shm_survey_tx		= 0x1b68,
	.shm_survey_bss_rx	= 0x1b6c,
	.shm_survey_rx_busy	= 0x1c10,
	.shm_amt_info		= 0x1c80,
	.shm_keyw		= 0x2080,
};

static const struct b67_qt b67_qt_ax = {
	.unk_9ee	= 0x0500,
	.unk_9da	= 0x7418,
	.unk_a12	= 38,
	.entries	= 42,
	.queues		= 38,
	.span		= 3,
	.queue_9d4	= 0x04d6,
	.queue_9d6	= 0x0010,
	.unk_100	= 0x00c0,
};

/* [T wl0 #110928-111275, wl1 #299385-299738] */
static const struct b67_qt b67_qt_be_5g = {
	.unk_9ee	= 0x0540,
	.unk_a12	= 37,
	.entries	= 41,
	.queues		= 8,
	.span		= 4,
	.queue_9d4	= 0x0516,
	.queue_9d6	= 0x001a,
	.unk_100	= 0x0188,
	.unk_101	= 0x0040,
};

static const struct b67_qt b67_qt_be_2g = {
	.unk_9ee	= 0x0440,
	.unk_a12	= 37,
	.entries	= 41,
	.queues		= 8,
	.span		= 4,
	.queue_9d4	= 0x0416,
	.queue_9d6	= 0x001a,
	.unk_100	= 0x0188,
	.unk_101	= 0x0050,
};

static const struct b67_chip b67_chips[] = {
	{
		.chip_id	= BCMN_CHIP_ID_BCM63178,	/* BCM6755 */
		.core_rev	= 130,
		.core_minor	= 1,
		.ucode		= "ucode_mu130_1",
		.ucodex		= "ucodex_mu130_1",
		.initvals	= "ax51initvals130_1",
		.initvalsx	= "ax51initvalsx130_1",
		.bsinitvals	= "ax51bsinitvals130_1",
		.vasip_prog	= "vasip_11ax_2x2_pmw",
		.vasip_data	= "vasip_11ax_2x2_dmw",
		.smc		= "smc1",
		.chanspec	= { 0x1006, 0xd024 },	/* 6/20, 36/20 */
		/*
		 * TODO: the most that the hardware takes. Two, as the stock
		 * driver had on the air, is the most that is known; the queues
		 * of more are not (ofdma-dl.md 16.14 Q1, Q2). The stock
		 * driver's limits are 4 users of a PPDU at 40 and 80 MHz, none
		 * at 20 and 160 MHz, and 128 stations of DL OFDMA.
		 */
		.max_dl_users	= 2,
		.caps		= B67_CAP_UL_OFDMA | B67_CAP_TXBF |
				  B67_CAP_STBC | B67_CAP_SR |
				  B67_CAP_AMSDU_TX | B67_CAP_MBSSID |
				  B67_CAP_DFS | B67_CAP_GAPDUMP |
				  B67_CAP_SP1 | B67_CAP_NOISE |
				  B67_CAP_STA | B67_CAP_MBSS | B67_CAP_TWT |
				  B67_CAP_OM | B67_CAP_ER_SU_106 |
				  B67_CAP_BCNPROT | B67_CAP_DTIMC,
		.amt_entries	= 256,
		.pmq_words	= 256,
		.keys		= 256,
		.key_pairs	= B67_KEY_PAIRS,
		.regs		= &b67_regs_ax,
		.qt		= &b67_qt_ax,
		.phy		= &b67_phy_ax_ops,
	},
	/*
	 * The BCM6764: with the capabilities that ran on the 2.4 GHz radio alone;
	 * the 5 GHz one has not run on hardware yet
	 */
	{
		.chip_id	= BCMN_CHIP_ID_BCM6764_5G,
		.core_rev	= 139,
		.ucode		= "ucode_mu139",
		.initvals	= "ax138initvals139",
		.initvalsx	= "ax138initvalsx139",
		.bsinitvals	= "ax138bsinitvals139",
		.smc		= "smc_rev134",
		.wareng		= "wareng_v7d1",
		.cm7_prog	= "smac_instr_mu139",
		.cm7_data	= "smac_data_mu139",
		.phydsp		= "phydsp_11be_2x2_itcm",
		.chanspec	= { 0xe02a, 0xe02a },	/* 36/80 */
		.caps		= B67_CAP_AMSDU_TX | B67_CAP_TXBF |
				  B67_CAP_UL_OFDMA,
		.amt_entries	= 512,
		.pmq_words	= 512,
		.keys		= 512,
		.key_pairs	= 14,
		.max_dl_users	= 4,
		.regs		= &b67_regs_be,
		.qt		= &b67_qt_be_5g,
		.phy		= &b67_phy_be_ops,
		.be		= true,
	},
	{
		.chip_id	= BCMN_CHIP_ID_BCM6764_2G,
		.core_rev	= 140,
		.ucode		= "ucode_mu140",
		.initvals	= "ax136initvals140",
		.initvalsx	= "ax136initvalsx140",
		.bsinitvals	= "ax136bsinitvals140",
		.smc		= "smc_rev134",
		.wareng		= "wareng_v7d1",
		.cm7_prog	= "smac_instr_mu140",
		.cm7_data	= "smac_data_mu140",
		.phydsp		= "phydsp_11be_2x2_itcm",
		.chanspec	= { 0x1006, 0x1006 },	/* 6/20 */
		.caps		= B67_CAP_AMSDU_TX | B67_CAP_TXBF |
				  B67_CAP_UL_OFDMA,
		.amt_entries	= 512,
		.pmq_words	= 512,
		.keys		= 512,
		.key_pairs	= 14,
		.max_dl_users	= 4,
		.regs		= &b67_regs_be,
		.qt		= &b67_qt_be_2g,
		.phy		= &b67_phy_be_ops,
		.be		= true,
	},
};

const struct b67_chip *b67_chip_find(struct bcmn_device *core)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_chips); i++) {
		const struct b67_chip *n = &b67_chips[i];

		if (n->chip_id == core->bus->chipinfo.id &&
		    n->core_rev == core->id.rev)
			return n;
	}
	return NULL;
}

/*
 * A firmware file: its header's size word, and what follows the header, which
 * b67_request_fw() has found to be there
 */
static u32 b67_fw_size(const struct firmware *fw)
{
	return be32_to_cpu(((const struct b67_fw_header *)fw->data)->size);
}

static const void *b67_fw_data(const struct firmware *fw)
{
	return fw->data + sizeof(struct b67_fw_header);
}

static size_t b67_fw_len(const struct firmware *fw)
{
	return fw->size - sizeof(struct b67_fw_header);
}

/*
 * An initvals file: b67_fw_size() records, each a big-endian halfword of the
 * MMIO offset (below 0x1000) with B67_IV_32BIT for a 32-bit value, then the
 * value. The records fill the file.
 */
static bool b67_iv_ok(const struct firmware *fw)
{
	size_t left = b67_fw_len(fw);
	const u8 *p = b67_fw_data(fw);
	u32 count = b67_fw_size(fw);
	size_t len;
	u16 offset;

	for (; count; count--) {
		if (left < sizeof(__be16))
			return false;
		offset = get_unaligned_be16(p);
		len = sizeof(__be16) + (offset & B67_IV_32BIT ? sizeof(__be32) :
								sizeof(__be16));
		if ((offset & B67_IV_OFFSET_MASK) >= 0x1000 || left < len)
			return false;
		p += len;
		left -= len;
	}
	return !left;
}

/* @unit: the size of the file's words, 0 for initvals */
static int b67_request_fw(struct b67_wl *wl, const char *name,
			  enum b67_fw_file file, u8 type, unsigned int unit)
{
	struct device *dev = &wl->core->dev;
	const struct b67_fw_header *hdr;
	const struct firmware *blob;
	char fwname[64];
	int err;

	snprintf(fwname, sizeof(fwname), "b67/%s.fw", name);
	err = request_firmware(&blob, fwname, dev);
	if (err == -ENOENT) {
		dev_err(dev, "Firmware file \"%s\" not found\n", fwname);
		return err;
	} else if (err) {
		dev_err(dev, "Firmware file \"%s\" request failed (err=%d)\n",
			fwname, err);
		return err;
	}
	if (blob->size < sizeof(*hdr))
		goto err_format;
	hdr = (const struct b67_fw_header *)blob->data;
	switch (hdr->type) {
	case B67_FW_TYPE_UCODE:
		if (b67_fw_size(blob) != b67_fw_len(blob))
			goto err_format;
		break;
	case B67_FW_TYPE_IV:
		if (!b67_iv_ok(blob))
			goto err_format;
		break;
	default:
		goto err_format;
	}
	if (hdr->ver != 1)
		goto err_format;
	wl->fw[file] = blob;

	if (hdr->type != type || (unit && b67_fw_size(blob) % unit)) {
		dev_err(dev, "%s: not a '%c' file\n", fwname, type);
		return -EINVAL;
	}
	return 0;

err_format:
	dev_err(dev, "Firmware file \"%s\" format error.\n", fwname);
	release_firmware(blob);
	return -EPROTO;
}

/*
 * The first two records of initvals and initvalsx write the shared memory
 * word of @routing that holds the core revision halfword at @rev_offset,
 * through the object window (b67_write_initvals_rev()).
 */
static int b67_iv_rev_check(struct b67_wl *wl, const struct firmware *fw,
			    u16 routing, u16 rev_offset)
{
	/* With 32-bit values, so whole structs */
	const struct b67_iv *iv = b67_fw_data(fw);
	u32 control;
	u16 word;

	if (b67_fw_size(fw) < 2 || b67_fw_len(fw) < 2 * sizeof(*iv) ||
	    be16_to_cpu(iv[0].offset_size) !=
			(B67_IV_32BIT | B67_MMIO_SHM_CONTROL) ||
	    be16_to_cpu(iv[1].offset_size) !=
			(B67_IV_32BIT | B67_MMIO_SHM_DATA))
		goto err_format;

	control = get_unaligned_be32(&iv[0].data.d32);
	word = (control & 0xFFFF) * 4;
	if (((control >> 16) & 0xFF) != routing ||
	    (rev_offset != word && rev_offset != word + 2))
		goto err_format;
	return 0;

err_format:
	dev_err(&wl->core->dev, "initvals routing %u: unexpected first records\n",
		routing);
	return -EINVAL;
}

static int b67_request_all_fw(struct b67_wl *wl)
{
	const struct b67_chip *n = wl->chip;
	const struct {
		const char *name;
		u8 type;
		u8 unit;
	} files[B67_NR_FW] = {
		[B67_FW_UCODE]		= { n->ucode, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_UCODEX]		= { n->ucodex, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_INITVALS]	= { n->initvals, B67_FW_TYPE_IV, 0 },
		[B67_FW_INITVALSX]	= { n->initvalsx, B67_FW_TYPE_IV, 0 },
		[B67_FW_BSINITVALS]	= { n->bsinitvals, B67_FW_TYPE_IV, 0 },
		[B67_FW_VASIP_PROG]	= { n->vasip_prog, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_VASIP_DATA]	= { n->vasip_data, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_SMC]		= { n->smc, B67_FW_TYPE_UCODE, n->be ? 4 : 2 },
		[B67_FW_WARENG]		= { n->wareng, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_CM7_PROG]	= { n->cm7_prog, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_CM7_DATA]	= { n->cm7_data, B67_FW_TYPE_UCODE, 4 },
		[B67_FW_PHYDSP]		= { n->phydsp, B67_FW_TYPE_UCODE, 4 },
	};
	unsigned int i;
	int err = 0;

	for (i = 0; i < B67_NR_FW && !err; i++)
		if (files[i].name)
			err = b67_request_fw(wl, files[i].name, i,
					     files[i].type, files[i].unit);
	if (!err)
		err = b67_iv_rev_check(wl, wl->fw[B67_FW_INITVALS],
				       B67_SHM_SHARED, B67_SHM_SH_WLCOREREV);
	if (err)
		return err;
	return n->be ? b67_be_fw_check(wl) :
		       b67_iv_rev_check(wl, wl->fw[B67_FW_INITVALSX],
					B67_SHM_SHARED_X,
					B67_SHM_SH_X_WLCOREREV);
}

static void b67_release_all_fw(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < B67_NR_FW; i++) {
		release_firmware(wl->fw[i]);
		wl->fw[i] = NULL;
	}
}

/* Wait until no PMU resource has been pending for two ILP periods. */
static int b67_pmu_wait_steady(struct bcmn_drv_cc *cc)
{
	ktime_t timeout = ktime_add_us(ktime_get(), B67_PMU_SETTLE_US);
	ktime_t idle_since = 0;
	bool idle = false;

	for (;;) {
		ktime_t now = ktime_get();

		if (bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_PEND)) {
			idle = false;
		} else if (!idle) {
			idle = true;
			idle_since = now;
		} else if (ktime_us_delta(now, idle_since) >=
			   B67_PMU_IDLE_US) {
			return 0;
		}
		if (ktime_after(now, timeout))
			return -ETIMEDOUT;
		udelay(4);
	}
}

/*
 * What the stock attach sets up and CFE does not: no ILP clock while the
 * PMU waits, the interrupts of the resource requests, a PLL control update
 * and the slow clock period of the crystal. The stock driver runs with spur
 * avoidance, which an earlier instance had set in every capture; CFE leaves
 * it off. The PLL keeps it until a reboot.
 */
static void b67_pmu_init(struct bcmn_device *core)
{
	struct bcmn_drv_cc *cc = &core->bus->drv_cc;

	bcmn_pmu_set32(cc, BCMN_CC_PMU_CTL, BCMN_CC_PMU_CTL_NOILPONW);
	bcmn_pmu_set32(cc, B67_PMU_INTCTRL0, B67_PMU_INTCTRL0_REQ);
	bcmn_pmu_set32(cc, B67_PMU_INTMASK0, B67_PMU_INTMASK0_TIMER0);
	bcmn_chipco_pll_write(cc, BCMN_CC_PMU_PLL_CTL2,
			      B67_PMU_PLL2_SPURAVOID);
	bcmn_chipco_pll_write(cc, BCMN_CC_PMU_PLL_CTL3,
			      B67_PMU_PLL3_SPURAVOID);
	bcmn_pmu_set32(cc, BCMN_CC_PMU_CTL, BCMN_CC_PMU_CTL_PLL_UPD);
	bcmn_pmu_write32(cc, B67_PMU_SLOWCLK_PERIOD,
			 B67_PMU_SLOWCLK_ONEMHZ |
			 B67_PMU_SLOWCLK_ALP(B67_XTAL_KHZ));

	dev_info(&core->dev, "PMU set up: control 0x%08x, PLL control 0x%08x 0x%08x, slow clock period 0x%08x, interrupt mask 0x%08x, control 0x%08x\n",
		 bcmn_pmu_read32(cc, BCMN_CC_PMU_CTL),
		 bcmn_chipco_pll_read(cc, BCMN_CC_PMU_PLL_CTL2),
		 bcmn_chipco_pll_read(cc, BCMN_CC_PMU_PLL_CTL3),
		 bcmn_pmu_read32(cc, B67_PMU_SLOWCLK_PERIOD),
		 bcmn_pmu_read32(cc, B67_PMU_INTMASK0),
		 bcmn_pmu_read32(cc, B67_PMU_INTCTRL0));
}

/*
 * CFE leaves the slice powered and its resources set up: check that, set up
 * what the stock attach does, and allow every resource as it does for these
 * chips.
 */
static int b67_pmu_check(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	struct bcmn_drv_cc *cc = &core->bus->drv_cc;
	u32 maxres;
	int err;

	if (!cc->pmu.core) {
		dev_err(&core->dev, "no PMU\n");
		return -ENODEV;
	}

	maxres = bcmn_pmu_read32(cc, BCMN_CC_PMU_MAXRES_MSK);
	dev_info(&core->dev, "PMU control 0x%08x, resources 0x%08x (pending 0x%08x, min 0x%08x, max 0x%08x)\n",
		 bcmn_pmu_read32(cc, BCMN_CC_PMU_CTL),
		 bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_STAT),
		 bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_PEND),
		 bcmn_pmu_read32(cc, BCMN_CC_PMU_MINRES_MSK), maxres);

	err = b67_pmu_wait_steady(cc);
	if (!err) {
		if (wl->chip->be)
			b67_be_pmu_init(wl);
		else
			b67_pmu_init(core);
		if (maxres != B67_PMU_MAXRES)
			bcmn_pmu_write32(cc, BCMN_CC_PMU_MAXRES_MSK,
					 B67_PMU_MAXRES);
		err = b67_pmu_wait_steady(cc);
		dev_info(&core->dev, "PMU max resources 0x%08x, resources 0x%08x\n",
			 bcmn_pmu_read32(cc, BCMN_CC_PMU_MAXRES_MSK),
			 bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_STAT));
	}
	if (err)
		dev_err(&core->dev, "PMU resources still pending: 0x%08x of 0x%08x\n",
			bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_PEND),
			bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_STAT));
	return err;
}

/*
 * The chanspec: one of the core's band that has init data; one of DFS only
 * with ax_dfs, as the band lists them (b67_band_init()). The radar struct is
 * not there yet: without ax_dfs b67_radar_listed() is of the chanspec alone.
 */
static int b67_chanspec(struct b67_wl *wl)
{
	unsigned int unit = wl->core->bus->unit;
	u16 def = 0, cs = 0;

	if (unit < ARRAY_SIZE(wl->chip->chanspec)) {
		def = wl->chip->chanspec[unit];
		cs = modparam_ax_chanspec[unit] ?: def;
	}
	if (!def ||
	    (cs & B67_CHANSPEC_BAND) != (def & B67_CHANSPEC_BAND) ||
	    !wl->phy->known(cs) ||
	    (!b67_dfs(wl) && !b67_radar_listed(wl, cs))) {
		dev_err(&wl->core->dev, "chanspec 0x%04x: not one of this core's band with init data\n",
			cs);
		return -EINVAL;
	}
	wl->chanspec = cs;
	return 0;
}

void b67_ioctl_maskset(struct bcmn_device *core, u32 mask, u32 set)
{
	bcmn_awrite32(core, BCMN_IOCTL,
		      (bcmn_aread32(core, BCMN_IOCTL) & mask) | set);
	bcmn_aread32(core, BCMN_IOCTL);
}

/* The core's registers are read only if it was found clocked. */
static void b67_dump(struct b67_wl *wl, bool clocked)
{
	struct bcmn_device *core = wl->core;
	const struct bcmn_host_ops *ops = core->bus->ops;
	u32 ioctl = bcmn_aread32(core, BCMN_IOCTL);
	u32 resetctrl = bcmn_aread32(core, BCMN_RESET_CTL);

	dev_err(&core->dev, "wrapper: ioctl 0x%08x, resetctrl 0x%08x, resetstatus 0x%08x\n",
		ioctl, resetctrl, bcmn_aread32(core, BCMN_RESET_ST));
	dev_err(&core->dev, "second wrapper: ioctl 0x%08x, resetctrl 0x%08x, resetstatus 0x%08x\n",
		ops->aread32_wrap2(core, BCMN_IOCTL),
		ops->aread32_wrap2(core, BCMN_RESET_CTL),
		ops->aread32_wrap2(core, BCMN_RESET_ST));
	if (!clocked || (resetctrl & BCMN_RESET_CTL_RESET) ||
	    !(ioctl & BCMN_IOCTL_CLK))
		return;
	dev_err(&core->dev, "clk_ctl_st 0x%08x, PSM: maccontrol 0x%08x, status 0x%08x, PSM-X: maccontrol 0x%08x, status 0x%08x\n",
		bcmn_read32(core, BCMN_CLKCTLST),
		b67_read32(wl, B67_MMIO_MACCTL),
		b67_read32(wl, B67_MMIO_GEN_IRQ_REASON),
		b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON));
}

/*
 * Reset through both master wrappers, then the clocks: HT forced, the PHY
 * taken out of reset at the chanspec's bandwidth with the PLL reference
 * selected, its analog part powered, and the 802.11 and PHY PLLs. On success
 * the core is clocked and its registers can be accessed.
 */
static int b67_core_up(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	const u32 bw = b67_phy_ax_ioctl_bw(wl->chanspec);
	u16 save0, save1, wepctl;
	u32 tmp;
	int err;

	err = bcmn_core_reset(core,
			      B67_BCMA_IOCTL_PHY_CLKEN | B67_BCMA_IOCTL_PLLREFSEL,
			      B67_BCMA_IOCTL_PLLREFSEL);
	if (err)
		return err;
	tmp = bcmn_aread32(core, BCMN_IOCTL);
	if ((tmp & (BCMN_IOCTL_CLK | BCMN_IOCTL_FGC)) != BCMN_IOCTL_CLK ||
	    bcmn_aread32(core, BCMN_RESET_CTL)) {
		dev_err(&core->dev, "not clocked after the reset\n");
		return -EIO;
	}

	b67_ioctl_maskset(core, ~0, B67_IOCTL_DAC_LOW);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_CLKEN, 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);

	b67_write32(wl, B67_MMIO_MACCTL,
		    B67_MACCTL_AWAKE | B67_MACCTL_IHR_ENABLED);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL, B67_MACCTL_IHR_ENABLED);

	bcmn_core_set_clockmode(core, BCMN_CLKMODE_FAST);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if (!(tmp & BCMN_CLKCTLST_HAVEHT)) {
		dev_err(&core->dev, "no HT clock: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}

	save1 = b67_phy_read(wl, B67_PHY_AX_UNK_0845);
	save0 = b67_phy_read(wl, B67_PHY_AX_UNK_0645);

	/* PHY reset release */
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_BW,
			  bw | B67_BCMA_IOCTL_PHY_RESET | BCMN_IOCTL_FGC);
	b67_ioctl_maskset(core, ~B67_BCMA_IOCTL_PHY_BW, bw);
	b67_ioctl_maskset(core, ~(B67_BCMA_IOCTL_PHY_RESET |
				  B67_BCMA_IOCTL_PHY_CLKEN |
				  BCMN_IOCTL_FGC), 0);
	b67_ioctl_maskset(core, ~0, B67_BCMA_IOCTL_PHY_CLKEN);

	wepctl = b67_read16(wl, B67_MMIO_WEPCTL);
	b67_write16(wl, B67_MMIO_WEPCTL, wepctl | B67_WEPCTL_PHY_ACCESS);
	b67_phy_set(wl, B67_PHY_AX_UNK_1409, B67_PHY_AX_UNK_1409_SET);
	b67_write16(wl, B67_MMIO_WEPCTL, wepctl);
	wl->phy->switch_analog(wl, true);
	b67_phy_rmw(wl, B67_PHY_AX_UNK_0845, 0xffff, save1);
	b67_phy_rmw(wl, B67_PHY_AX_UNK_0645, 0xffff, save0);

	bcmn_core_pll_ctl(core, B67_CLKCTLST_PLL_REQ,
			  BCMN_CLKCTLST_EXTRESST, true);
	tmp = bcmn_read32(core, BCMN_CLKCTLST);
	if ((tmp & BCMN_CLKCTLST_EXTRESST) != BCMN_CLKCTLST_EXTRESST) {
		dev_err(&core->dev, "no PLL: clk_ctl_st 0x%08x\n", tmp);
		return -ETIMEDOUT;
	}

	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	bcmn_core_pll_ctl(core, B67_CLKCTLST_PLL_REQ, 0, false);

	/* Only the I/O control sets G mode; MACCTL reads it back. */
	b67_ioctl_maskset(core, ~0, b67_band_2g(wl) ?
					B67_BCMA_IOCTL_GMODE : 0);

	dev_info(&core->dev, "clocked: ioctl 0x%08x, clk_ctl_st 0x%08x, maccontrol 0x%08x\n",
		 bcmn_aread32(core, BCMN_IOCTL),
		 bcmn_read32(core, BCMN_CLKCTLST),
		 b67_read32(wl, B67_MMIO_MACCTL));
	return 0;
}

/* The versions of the PHY and the radio, and their cores */
static int b67_identify(struct b67_wl *wl)
{
	u16 ver, phyver, cap, rev, id;

	ver = b67_read16(wl, B67_MMIO_PHY_VER);
	phyver = b67_phy_read(wl, B67_PHY_AX_VERSION);
	cap = b67_phy_read(wl, B67_PHY_AX_CORECAP);
	rev = b67_radio_read(wl, B67_RADIO_AX_REV);
	id = b67_radio_read(wl, B67_RADIO_AX_ID);
	dev_info(&wl->core->dev, "PHY version 0x%04x (PHY 0x%04x): type 0x%x, rev %u, %u RF cores (0x%04x); radio 0x%04x (%u) rev %u\n",
		 ver, phyver, FIELD_GET(B67_PHYVER_TYPE, ver),
		 ver & B67_PHYVER_VERSION, cap & B67_PHY_AX_CORECAP_CORES, cap,
		 id, id, rev);
	if (FIELD_GET(B67_PHYVER_TYPE, ver) != B67_PHYTYPE_AX ||
	    (ver & B67_PHYVER_VERSION) != 51 || phyver != ver ||
	    (cap & B67_PHY_AX_CORECAP_CORES) != 2 ||
	    id != B67_RADIO_AX_ID_20704) {
		dev_err(&wl->core->dev, "not the AX-PHY and radio expected\n");
		return -ENODEV;
	}
	wl->ax.phy_rev = ver & B67_PHYVER_VERSION;
	wl->ax.radio_id = id;
	wl->ax.radio_rev = rev;
	return 0;
}

/*
 * The AX-PHY window does not answer the first write after a boot, and the
 * bus stalls. With the slave wrapper's timeout on, that write times out
 * instead, and once its error is cleared the window works until the next
 * boot. Each slice needs this once; later runs find the window answering.
 * The window is never read here.
 */
static int b67_window_recover(struct b67_wl *wl, struct bcmn_device *phy,
			      void __iomem *win, u32 word)
{
	struct device *dev = &wl->core->dev;
	u32 ctrl, held, status;
	void __iomem *io;
	ktime_t start;
	int err;

	if (!phy->wrap) {
		dev_err(dev, "AX-PHY core: no slave wrapper\n");
		return -ENODEV;
	}
	io = ioremap(phy->wrap, BCMN_CORE_SIZE);
	if (!io)
		return -ENOMEM;
	ctrl = readl(io + B67_AI_ERRLOGCTRL);
	if (ctrl != B67_AI_ERRLOGCTRL_BP_TIMEOUT)
		writel(B67_AI_ERRLOGCTRL_BP_TIMEOUT,
		       io + B67_AI_ERRLOGCTRL);
	held = readl(io + B67_AI_ERRLOGSTATUS);
	if (held) {
		writel(B67_AI_ERRLOGDONE_CLEAR, io + B67_AI_ERRLOGDONE);
		status = readl(io + B67_AI_ERRLOGSTATUS);
		dev_info(dev, "AX-PHY slave wrapper error log held status 0x%08x before the window write; cleared: 0x%08x\n",
			 held, status);
		if (status) {
			err = -EIO;
			goto out;
		}
	}

	start = ktime_get();
	writel(word, win);
	err = readl_poll_timeout(io + B67_AI_ERRLOGSTATUS, status, status,
				 10, B67_WINDOW_RECOVER_US);
	if (err) {
		dev_info(dev, "AX-PHY window answered: no error logged in %lld us\n",
			 ktime_us_delta(ktime_get(), start));
		err = 0;
		goto out;
	}
	dev_info(dev, "AX-PHY window write: error log status 0x%08x after %lld us, address 0x%08x:%08x, flags 0x%08x\n",
		 status, ktime_us_delta(ktime_get(), start),
		 readl(io + B67_AI_ERRLOGADDRHI),
		 readl(io + B67_AI_ERRLOGADDRLO),
		 readl(io + B67_AI_ERRLOGFLAGS));
	if (status != B67_AI_ERRLOGSTATUS_TIMEOUT) {
		err = -EIO;
		goto out;
	}
	writel(B67_AI_ERRLOGDONE_CLEAR, io + B67_AI_ERRLOGDONE);
	status = readl(io + B67_AI_ERRLOGSTATUS);
	dev_info(dev, "AX-PHY window error log cleared: status 0x%08x\n",
		 status);
	if (status)
		err = -EIO;

out:
	if (ctrl != B67_AI_ERRLOGCTRL_BP_TIMEOUT)
		writel(ctrl, io + B67_AI_ERRLOGCTRL);
	iounmap(io);
	return err;
}

/*
 * The VASIP program and data go into the AX-PHY core's own window, the
 * program at its base and each data record at twice its half address. Table
 * 0x29 opens and closes the load.
 */
static int b67_load_vasip(struct b67_wl *wl)
{
	const struct firmware *prog = wl->fw[B67_FW_VASIP_PROG];
	const struct firmware *data = wl->fw[B67_FW_VASIP_DATA];
	struct bcmn_device *phy;
	unsigned int records = 0;
	size_t i, n, pos, len, words = 0;
	const __be32 *w;
	void __iomem *win;
	u32 count, half;
	int err;

	phy = bcmn_find_core(wl->core->bus, BCMN_CORE_PHY_AC);
	if (!phy) {
		dev_err(&wl->core->dev, "no AX-PHY core\n");
		return -ENODEV;
	}
	n = b67_fw_len(prog) / sizeof(__be32);
	if (!n || n * sizeof(__be32) > B67_VASIP_WINDOW)
		goto err_format;
	win = ioremap(phy->addr, B67_VASIP_WINDOW);
	if (!win)
		return -ENOMEM;
	dev_info(&wl->core->dev, "AX-PHY core at 0x%08x, wrapper 0x%08x: 0x%x bytes mapped for the VASIP load\n",
		 phy->addr, phy->wrap, B67_VASIP_WINDOW);

	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0);
	b67_axtab_write(wl, B67_PHY_AX_TAB_VASIP_CTL,
			B67_PHY_AX_VASIP_CTL_LOAD_START, 32, 1);

	w = b67_fw_data(prog);
	err = b67_window_recover(wl, phy, win, be32_to_cpu(w[0]));
	if (err)
		goto out;
	for (i = 0; i < n; i++)
		writel(be32_to_cpu(w[i]), win + i * sizeof(u32));

	w = b67_fw_data(data);
	len = b67_fw_len(data) / sizeof(__be32);
	for (pos = 0; pos + 2 <= len; pos += 2 + count) {
		count = be32_to_cpu(w[pos]);
		half = be32_to_cpu(w[pos + 1]);
		/* In words, which a u32 holds of any half address */
		if (count > len - pos - 2 || half & 1 ||
		    half / 2 + count > B67_VASIP_WINDOW / sizeof(u32)) {
			err = -EINVAL;
			break;
		}
		for (i = 0; i < count; i++)
			writel(be32_to_cpu(w[pos + 2 + i]),
			       win + (half / 2 + i) * sizeof(u32));
		records++;
		words += count;
	}
	if (!err && pos != len)
		err = -EINVAL;

	b67_axtab_write(wl, B67_PHY_AX_TAB_VASIP_CTL,
			B67_PHY_AX_VASIP_CTL_LOAD_END, 32, 1);
	iounmap(win);
	if (err)
		goto err_format;
	dev_info(&wl->core->dev, "VASIP loaded at 0x%08x: program %zu words, data %u records, %zu words\n",
		 phy->addr, n, records, words);
	return 0;

out:
	iounmap(win);
	return err;

err_format:
	dev_err(&wl->core->dev, "VASIP: bad program or data file\n");
	return -EINVAL;
}

/* The SMC code: table 0x2f, three 16-bit words to a 48-bit cell */
static int b67_load_smc(struct b67_wl *wl)
{
	const struct firmware *fw = wl->fw[B67_FW_SMC];
	const __be16 *src = b67_fw_data(fw);
	size_t i, cells = b67_fw_len(fw) / (3 * sizeof(__be16));
	u16 *words;

	words = kmalloc_array(cells * 3, sizeof(*words), GFP_KERNEL);
	if (!words)
		return -ENOMEM;
	for (i = 0; i < cells * 3; i++)
		words[i] = be16_to_cpu(src[i]);
	b67_axtab_write_bulk(wl, B67_PHY_AX_TAB_SMC, 0, 48, cells, words);
	kfree(words);
	dev_info(&wl->core->dev, "SMC loaded: %zu cells\n", cells);
	return 0;
}

/*
 * What the first up after the driver is loaded does between the microcode
 * and the PSM start. The up of a fast restart keeps the VASIP and SMC, as
 * stock's later ups and its reinits at a fatal error do (rates-vht-he.md
 * 8.5.1 and 8.5.4 [M]): table 0x29's two entries back to back, without the
 * window, P 0x140B = 0, the WEPCTL pulse and the SMC.
 */
static int b67_load_phy_fw(struct b67_wl *wl)
{
	u16 wepctl;
	int err;

	if (wl->watch.fatal.keep) {
		b67_phy_set(wl, B67_PHY_AX_UNK_173, 0);
		b67_axtab_write(wl, B67_PHY_AX_TAB_VASIP_CTL,
				B67_PHY_AX_VASIP_CTL_LOAD_START, 32, 1);
		b67_axtab_write(wl, B67_PHY_AX_TAB_VASIP_CTL,
				B67_PHY_AX_VASIP_CTL_LOAD_END, 32, 1);
		dev_info(&wl->core->dev, "VASIP and SMC not loaded again: a fatal error's up\n");
	} else {
		err = b67_load_vasip(wl);
		if (err)
			return err;
		b67_phy_write(wl, B67_PHY_AX_UNK_140B, 0);
		wepctl = b67_read16(wl, B67_MMIO_WEPCTL);
		b67_write16(wl, B67_MMIO_WEPCTL,
			    wepctl | B67_WEPCTL_PHY_ACCESS);
		b67_write16(wl, B67_MMIO_WEPCTL, wepctl);
		err = b67_load_smc(wl);
		if (err)
			return err;
	}
	b67_phy_set(wl, B67_PHY_AX_UNK_1409, B67_PHY_AX_UNK_1409_SET);
	b67_phy_set(wl, B67_PHY_AX_UNK_1410, 0);
	b67_phy_set(wl, B67_PHY_AX_UNK_140B, B67_PHY_AX_UNK_140B_SET1);
	b67_phy_set(wl, B67_PHY_AX_UNK_140B, B67_PHY_AX_UNK_140B_SET2);
	return 0;
}

/*
 * Shared memory access, by the words that will hold the microcode revision.
 * They keep what an earlier run left there: clear them, as b43 clears the
 * shared memory before an upload, so that what is read later comes from
 * this microcode.
 */
int b67_shm_test(struct b67_wl *wl)
{
	static const u16 pattern[][2] = { { 0x55AA, 0xAA55 }, { 0xAA55, 0x55AA } };
	u16 rev, patch, lo, hi;
	unsigned int i;

	rev = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV);
	patch = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH);
	for (i = 0; i < ARRAY_SIZE(pattern); i++) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV,
				pattern[i][0]);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH,
				pattern[i][1]);
		lo = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV);
		hi = b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH);
		if (lo != pattern[i][0] || hi != pattern[i][1]) {
			dev_err(&wl->core->dev, "SHM wrote 0x%04x/0x%04x, read 0x%04x/0x%04x\n",
				pattern[i][0], pattern[i][1], lo, hi);
			return -EIO;
		}
	}
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH, 0);
	dev_info(&wl->core->dev, "SHM access good; it held microcode %u.%u\n",
		 rev, patch);
	return 0;
}

/* A microcode image, through the object window in one auto-increment run. */
int b67_upload_ucode(struct b67_wl *wl, u16 routing,
		     const struct firmware *fw)
{
	u32 control = (u32)(routing | B67_SHM_AUTOINC_RW) << 16, tmp;
	size_t i, len = b67_fw_len(fw) / sizeof(__be32);
	const __be32 *data = b67_fw_data(fw);

	b67_write32(wl, B67_MMIO_SHM_CONTROL, control);
	tmp = b67_read32(wl, B67_MMIO_SHM_CONTROL);
	if (tmp != control) {
		dev_err(&wl->core->dev, "object window control 0x%08x reads 0x%08x\n",
			control, tmp);
		return -EIO;
	}
	for (i = 0; i < len; i++)
		b67_write32(wl, B67_MMIO_SHM_DATA, be32_to_cpu(data[i]));
	return 0;
}

int b67_wait_suspended(struct b67_wl *wl, u16 reason, const char *psm)
{
	u32 tmp;
	int err;

	err = read_poll_timeout(b67_read32, tmp, tmp & B67_IRQ_MAC_SUSPENDED,
				10, B67_SUSPEND_TIMEOUT_US, false,
				wl, reason);
	if (err)
		dev_err(&wl->core->dev, "%s not suspended: status 0x%08x\n",
			psm, tmp);
	return err;
}

/* After WAKE is set, the microcode may still be leaving its sleep */
static int b67_wait_awake(struct b67_wl *wl)
{
	u16 stat;
	int err;

	err = read_poll_timeout(b67_shm_read16, stat,
				stat != B67_SHM_SH_UCODESTAT_SLEEP, 10,
				B67_PSM_TIMEOUT_US, false, wl,
				B67_SHM_SHARED, B67_SHM_SH_UCODESTAT);
	if (err)
		dev_err(&wl->core->dev, "microcode still asleep\n");
	return err;
}

/*
 * Both PSMs from address 0, the main one first. Each is ready when it
 * reports itself suspended; the bit is not acked until the MAC is enabled.
 */
int b67_psm_start(struct b67_wl *wl)
{
	u32 macctl = B67_MACCTL_AWAKE | B67_MACCTL_INFRA |
		     B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_RUN;
	int err;

	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, ~0);
	b67_write32(wl, B67_MMIO_MACCTL, macctl | B67_MACCTL_PSM_JMP0);
	b67_write32(wl, B67_MMIO_MACCTL, macctl);
	err = b67_wait_suspended(wl, B67_MMIO_GEN_IRQ_REASON, "PSM");
	if (err)
		return err;

	/* On the 802.11be cores the CM7 has started: b67_be_firmware() */
	if (!wl->chip->be)
		b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, ~0);
	b67_write32(wl, B67_MMIO_PSMX_MACCTL,
		    B67_MACCTL_IHR_ENABLED | B67_MACCTL_PSM_RUN);
	return b67_wait_suspended(wl, B67_MMIO_PSMX_IRQ_REASON, "PSM-X");
}

/* A 32-bit word of a memory other than the shared one, by 16-bit halves */
static u32 b67_shm_read_halves(struct b67_wl *wl, u16 routing,
			       u16 index)
{
	u32 val = b67_shm_read16(wl, routing, index);

	b67_shm_control_word(wl, routing, index);
	return val | (u32)b67_read16(wl, B67_MMIO_SHM_DATA_UNALIGNED) << 16;
}

void b67_shm_write_halves(struct b67_wl *wl, u16 routing, u16 index,
			  u32 val)
{
	b67_shm_write16(wl, routing, index, val & 0xFFFF);
	b67_shm_control_word(wl, routing, index);
	b67_write16(wl, B67_MMIO_SHM_DATA_UNALIGNED, val >> 16);
}

/* The address match table and the PMQ station table */
void b67_clear_tables(struct b67_wl *wl)
{
	unsigned int i;

	for (i = 0; i < wl->chip->amt_entries; i++)
		b67_amt_write(wl, i, NULL, 0);

	b67_shm_control_word(wl, B67_SHM_PMQ_STA | B67_SHM_AUTOINC_RW, 0);
	b67_read32(wl, B67_MMIO_SHM_CONTROL);
	for (i = 0; i < wl->chip->pmq_words; i++)
		b67_write32(wl, B67_MMIO_SHM_DATA, 0);

	/* R7 is zeroed: no station's frames are suppressed (ap.md 5.5 [M]) */
	wl->ap.suppressed = -1;
	b67_pmq_drain(wl);
}

/*
 * The first two records of initvals and initvalsx write the shared memory
 * word that holds the core revision halfword, through the object window
 * (b67_iv_rev_check()). The microcode gets that halfword with bit 12 clear;
 * the driver writes it whole after initvals.
 */
static void b67_write_initvals_rev(struct b67_wl *wl,
				   const struct firmware *fw, u16 rev_offset)
{
	const struct b67_iv *iv = b67_fw_data(fw);
	u32 control = get_unaligned_be32(&iv[0].data.d32);
	u32 value = get_unaligned_be32(&iv[1].data.d32);
	u16 word = (control & 0xFFFF) * 4;
	/* The halfword is the word's low half or its high one */
	u32 clear = rev_offset == word ? BIT(12) : BIT(12 + 16);

	b67_write32(wl, B67_MMIO_SHM_CONTROL, control);
	b67_write32(wl, B67_MMIO_SHM_DATA, value & ~clear);
	b67_write_initvals(wl, &iv[2], b67_fw_size(fw) - 2);
}

/* A file of initvals, as it is */
void b67_write_iv_file(struct b67_wl *wl, const struct firmware *fw)
{
	b67_write_initvals(wl, b67_fw_data(fw), b67_fw_size(fw));
}

/* A 16-bit word of the second PSM's shared memory, by its byte offset */
void b67_shmx_write16(struct b67_wl *wl, u16 offset, u16 value)
{
	if (wl->shmx) {
		writew(value, wl->shmx + offset);
		return;
	}
	b67_shm_control_word(wl, B67_SHM_SHARED_X, offset >> 2);
	b67_write16(wl, offset & 2 ? B67_MMIO_SHM_DATA_UNALIGNED :
				      B67_MMIO_SHM_DATA, value);
}

u16 b67_shmx_read16(struct b67_wl *wl, u16 offset)
{
	if (wl->shmx)
		return readw(wl->shmx + offset);
	b67_shm_control_word(wl, B67_SHM_SHARED_X, offset >> 2);
	return b67_read16(wl, offset & 2 ? B67_MMIO_SHM_DATA_UNALIGNED :
					    B67_MMIO_SHM_DATA);
}

static void b67_qt_entry(struct b67_wl *wl, u16 sel, u16 unk_9d4,
			 u16 unk_9d6, u16 unk_9d8, u16 unk_a12)
{
	b67_write16(wl, B67_MMIO_QT_SEL, sel);
	b67_write16(wl, B67_MMIO_QT_UNK_9D4, unk_9d4);
	b67_write16(wl, B67_MMIO_QT_UNK_9D6, unk_9d6);
	b67_write16(wl, B67_MMIO_QT_UNK_9E0, 1);
	b67_write16(wl, B67_MMIO_QT_UNK_9D8, unk_9d8);
	b67_write16(wl, B67_MMIO_QT_UNK_A12, unk_a12);
	b67_write16(wl, B67_MMIO_QT_UNK_CD6, 8);
}

/* Until the value is reached, then once more, as the stock driver polls */
static int b67_qt_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val,
		       unsigned int *reads)
{
	unsigned int i;
	u16 tmp = 0;

	for (i = 1; i <= B67_QT_POLLS; i++) {
		tmp = b67_read16(wl, reg);
		if ((tmp & mask) == val) {
			b67_read16(wl, reg);
			*reads = max(*reads, i);
			return 0;
		}
		udelay(1);
	}
	dev_err(&wl->core->dev, "queue tables: 0x%03x still reads 0x%04x\n",
		reg, tmp);
	return -ETIMEDOUT;
}

/* The same in every up, whatever the band, channel or previous state */
int b67_queue_tables(struct b67_wl *wl)
{
	const struct b67_qt *qt = wl->chip->qt;
	static const u16 unk_b9e[] = {
		0x0800, 0x0a00, 0x0c00, 0x1800, 0x0880, 0x0a80, 0x0c80, 0x1880,
		0x0881, 0x0a81, 0x0c81, 0x1881,
	};
	unsigned int i, ready = 0, cmd = 0;
	u16 unk_9f2;
	int err;

	b67_write16(wl, B67_MMIO_QT_UNK_B60, 0);
	b67_write16(wl, B67_MMIO_QT_UNK_9EE, qt->unk_9ee);
	b67_write16(wl, B67_MMIO_QT_READY, B67_QT_READY_START);
	err = b67_qt_poll(wl, B67_MMIO_QT_READY, 0xFFFF,
			  B67_QT_READY_DONE, &ready);
	if (err)
		return err;
	if (qt->unk_9da)
		b67_write16(wl, B67_MMIO_QT_UNK_9DA, qt->unk_9da);

	b67_qt_entry(wl, 0x0200, qt->entries, qt->entries, qt->entries,
		     qt->unk_a12);
	b67_write16(wl, B67_MMIO_QT_SEL, 0x0200 | B67_QT_SEL_COMMIT);
	b67_read16(wl, B67_MMIO_QT_UNK_9F2);
	unk_9f2 = b67_read16(wl, B67_MMIO_QT_UNK_9F2);
	for (i = 0; i < qt->queues; i++) {
		b67_qt_entry(wl, i, qt->queue_9d4, qt->queue_9d6, 2, 2);
		b67_write16(wl, B67_MMIO_QT_SEL, i | B67_QT_SEL_COMMIT);
	}
	b67_qt_entry(wl, 0x0100, qt->unk_100, qt->unk_100, 2, 2);
	b67_write16(wl, B67_MMIO_QT_SEL, 0x0100 | B67_QT_SEL_COMMIT);
	b67_qt_entry(wl, 0x0101, qt->unk_101, qt->unk_101, 2, 2);
	b67_write16(wl, B67_MMIO_QT_SEL,
		    0x0101 | (qt->unk_101 ? B67_QT_SEL_COMMIT : 0));

	for (i = 0; i < ARRAY_SIZE(unk_b9e); i++)
		b67_write16(wl, B67_MMIO_QT_UNK_B9E, unk_b9e[i]);

	for (i = 0; i < qt->entries; i++) {
		b67_write16(wl, B67_MMIO_QT_CMD_FIRST, i);
		b67_write16(wl, B67_MMIO_QT_CMD_LAST,
			    min(i + qt->span - 1, qt->entries - 1U));
		b67_write16(wl, B67_MMIO_QT_CMD_COUNT,
			    min_t(unsigned int, qt->span, qt->entries - i));
		b67_write16(wl, B67_MMIO_QT_CMD, B67_QT_CMD_BUSY |
			    FIELD_PREP(B67_QT_CMD_ENTRY, i));
		err = b67_qt_poll(wl, B67_MMIO_QT_CMD,
				  B67_QT_CMD_BUSY, 0, &cmd);
		if (err)
			return err;
	}

	dev_info(&wl->core->dev, "queue tables: 0x%03x ready after %u reads, 0x%03x 0x%04x; 0x%03x command loop done, at most %u reads a command\n",
		 B67_MMIO_QT_READY, ready, B67_MMIO_QT_UNK_9F2, unk_9f2,
		 B67_MMIO_QT_CMD, cmd);
	return 0;
}

/* The meaning of the parameters is not known */
static const u16 b67_shm_params[] = {
	0x0bb8, 0x3a98, 0x0000, 0x005f, 0x0000, 0x01f4, 0x0005, 0x0000,
	0x61a8, 0x2710, 0x7530, 0x0032, 0x0000, 0x0002, 0x0000, 0x0000,
	0xc350, 0x0000, 0x0000, 0x0000, 0x0000, 0x0514, 0x04e2, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x4e20, 0x0000, 0x0000, 0x000f,
	0x01f4, 0x0004, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0001, 0x0013, 0x0000, 0x0003, 0x0001, 0x0007, 0xafc8, 0x0000,
	0x1388, 0x0000, 0x172c, 0x000f, 0x0000, 0x0000, 0x0000, 0x012c,
	0x0000, 0x0fa0, 0x0000, 0x0000, 0x0000, 0x0003, 0x0000, 0x012c,
	0x00c0, 0x0040, 0x1388, 0x0000, 0x0064, 0x0000, 0x05dc, 0x0000,
	0x0000, 0x0046, 0x0050, 0x0000, 0x0002, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x9c40, 0x4e20, 0x0000, 0x0bb8, 0x0000,
	0x0000, 0x0000, 0x0000, 0x4e20, 0x0000, 0x0000, 0x05dc, 0x0050,
	0x0000, 0x0000, 0x6b6c, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x09c4, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x05dc, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0020, 0x4080, 0x0000, 0x00fa, 0x0000, 0x0000,
	0x5208, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0096, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0002, 0x0294, 0x0000, 0x0000,
	0x00e1, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x4e20, 0x0898,
	0x0000, 0x0000, 0x0000, 0x0000, 0x012c, 0x0000, 0x1b58, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x02bc, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0ea6, 0x00c8, 0x0005, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000,
};

/* The interface address, then the parameter block */
static void b67_shm_table(struct b67_wl *wl)
{
	unsigned int i;

	b67_write_addr(wl, B67_SHM_SH_MACADDR, wl->addr);
	for (i = 0; i < ARRAY_SIZE(b67_shm_params); i++)
		b67_shm_write16(wl, B67_SHM_SHARED,
				B67_SHM_SH_PARAMS + i * sizeof(u16),
				b67_shm_params[i]);
	dev_info(&wl->core->dev, "SHM table: %zu writes: address %pM at 0x%03x, %zu parameters from 0x%04x\n",
		 ETH_ALEN / sizeof(u16) + ARRAY_SIZE(b67_shm_params),
		 wl->addr, B67_SHM_SH_MACADDR,
		 ARRAY_SIZE(b67_shm_params), B67_SHM_SH_PARAMS);
}

/* What the up does between initvals and bsinitvals */
static int b67_coreinit(struct b67_wl *wl, u32 keep)
{
	static const u8 res[] = { 6, 3, 2 };
	const struct b67_regs *regs = wl->chip->regs;
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;
	u16 rev = wl->chip->core_rev | wl->chip->core_minor << 12;
	u32 updn[ARRAY_SIZE(res)];
	unsigned int i;
	int err;

	b67_write32(wl, B67_MMIO_MACCTL, b67_read32(wl, B67_MMIO_MACCTL));
	err = b67_queue_tables(wl);
	if (err)
		return err;
	for (i = 0; i < B67_SRCHM_ENTRIES; i++)
		b67_shm_write32(wl, B67_SHM_SRCHM,
				i * B67_SRCHM_STRIDE, 0);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXBFRAMES, 8);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_ANTSWAP, 10);
	b67_write32(wl, B67_MMIO_INTRCVLAZY, B67_INTRCVLAZY_FC1);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AP,
		      B67_MACCTL_INFRA | B67_MACCTL_DISCPMQ);
	b67_write32(wl, B67_MMIO_TSF_CFP_REP, B67_TSF_CFP_REP);
	b67_write32(wl, B67_MMIO_TSF_CFP_START, B67_TSF_CFP_START);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_TIMER1);
	for (i = 0; i < B67_FIFOS; i++) {
		b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK + i * 8, 0);
		b67_write32(wl, B67_MMIO_FIFO_UNK_060 + i * 4, 0);
		b67_write32(wl, B67_MMIO_INDQSEL,
			    B67_INDQSEL_FIFO0 + i);
		b67_write32(wl, B67_MMIO_INDQ_UNK_0BC, 0);
	}
	b67_write32(wl, B67_MMIO_DMA0_IRQ_MASK, B67_DMAIRQ_RX_DONE);
	b67_ioctl_maskset(wl->core, ~0, B67_BCMA_IOCTL_MACPHYCLKEN);

	/* The delay is not derived from the timers yet */
	for (i = 0; i < ARRAY_SIZE(res); i++) {
		bcmn_pmu_write32(cc, BCMN_CC_PMU_RES_TABSEL, res[i]);
		updn[i] = bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_UPDNTM);
	}
	b67_write16(wl, regs->pwrup_dly, B67_PWRUP_DLY);
	dev_info(&wl->core->dev, "resource up/down timers: %u 0x%08x, %u 0x%08x, %u 0x%08x\n",
		 res[0], updn[0], res[1], updn[1], res[2], updn[2]);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_WLCOREREV, rev);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODESTAT,
			B67_SHM_SH_UCODESTAT_SUSP);
	b67_shm_write16(wl, B67_SHM_SHARED_X, B67_SHM_SH_X_WLCOREREV >> 2,
			rev);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0C0, 0x1000);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0C2, 0x8000);
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_SRLIMIT, 7);
	b67_shm_write16(wl, B67_SHM_SCRATCH, B67_SHM_SC_LRLIMIT, 6);
	b67_shm_write_halves(wl, B67_SHM_SCRATCH, B67_SHM_SC_KEEP,
			     keep);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SFFBLIM, 3);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_LFFBLIM, 2);
	b67_write16(wl, regs->ifsctl, b67_read16(wl, regs->ifsctl));
	b67_write16(wl, regs->unk_69c, 1);
	b67_tx_init(wl->tx);
	err = b67_rx_init(wl->rx);
	if (err)
		return err;
	b67_rx_keep_bad(wl->rx, wl->filter & B67_MACCTL_KEEP_BAD);
	/* Also written again below */
	b67_write16(wl, B67_MMIO_UNK_72E, 0x4412);
	b67_write16(wl, B67_MMIO_UNK_730, 0x0004);
	b67_shm_table(wl);

	b67_write16(wl, regs->unk_878, B67_UNK_878_IDLE);
	b67_write16(wl, regs->unk_87e, 0x0010);
	b67_rx_status_init(wl->rx);
	b67_write16(wl, B67_MMIO_STS, 0x1500);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_MASK, B67_PSMX_IRQ_MASK);
	b67_write16(wl, B67_MMIO_UNK_72E, 0x4412);
	b67_write16(wl, B67_MMIO_UNK_730, 0x0004);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1, 0x0100);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF2, 0x00a1);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF3, 0x0020);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF4, 0x0060);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5, 0x0088);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_186, 0);
	b67_shmx_write16(wl, B67_SHM_SH_X_UNK_016, 0x0164);
	b67_shmx_write16(wl, B67_SHM_SH_X_UNK_018, 0x0313);
	return 0;
}

static int b67_firmware(struct b67_wl *wl)
{
	u32 keep;
	int err;

	if (wl->bfgap)
		b67_bfgap_probe(wl);
	err = b67_shm_test(wl);
	if (!err)
		err = b67_upload_ucode(wl, B67_SHM_UCODE, wl->fw[B67_FW_UCODE]);
	if (!err)
		err = b67_upload_ucode(wl, B67_SHM_UCODE_X,
				       wl->fw[B67_FW_UCODEX]);
	if (!err)
		err = b67_load_phy_fw(wl);
	if (!err)
		err = b67_psm_start(wl);
	if (err)
		return err;
	dev_info(&wl->core->dev, "microcode %u.%u running on both PSMs (SHM 0x%03x: 0x%04x)\n",
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH),
		 wl->chip->regs->shm_ready,
		 b67_shm_read16(wl, B67_SHM_SHARED,
				wl->chip->regs->shm_ready));

	b67_clear_tables(wl);
	keep = b67_shm_read_halves(wl, B67_SHM_SCRATCH,
				   B67_SHM_SC_KEEP);

	b67_write_initvals_rev(wl, wl->fw[B67_FW_INITVALS], B67_SHM_SH_WLCOREREV);
	b67_write_initvals_rev(wl, wl->fw[B67_FW_INITVALSX],
			       B67_SHM_SH_X_WLCOREREV);

	err = b67_coreinit(wl, keep);
	if (err)
		return err;
	b67_write_iv_file(wl, wl->fw[B67_FW_BSINITVALS]);
	if (wl->bfgap)
		b67_bfgap_bsinit(wl);
	dev_info(&wl->core->dev, "initvals written: maccontrol 0x%08x, PSM-X maccontrol 0x%08x, microcode %u.%u\n",
		 b67_read32(wl, B67_MMIO_MACCTL),
		 b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEREV),
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UCODEPATCH));
	return 0;
}

/*
 * The radio's PLL, which the PHY init calibrates: 0x087c is set to 1, reads
 * 0xdb on the 5 GHz core and 0xd7 on the 2.4 GHz one when it is done, and has
 * bit 0 cleared again.
 */
static void b67_pll_status(struct b67_wl *wl, const char *when)
{
	dev_info(&wl->core->dev, "%s: radio PLL 0x%03x 0x%04x, 0x%03x 0x%04x, 0x%03x 0x%04x\n",
		 when, B67_RADIO_AX_PLL_087C,
		 b67_radio_read(wl, B67_RADIO_AX_PLL_087C),
		 B67_RADIO_AX_PLL_0882,
		 b67_radio_read(wl, B67_RADIO_AX_PLL_0882),
		 B67_RADIO_AX_PLL_087A,
		 b67_radio_read(wl, B67_RADIO_AX_PLL_087A));
}

/*
 * Whether the calibration of an init or a switch to stay gave its results,
 * where ax_cal has all of it: without them TX stays closed on the chanspec
 * (b67_tx_open()), and a channel set again would not calibrate
 */
static int b67_calibrated(struct b67_wl *wl)
{
	if (wl->ax.cal_level < B67_PHY_AX_CAL_MAX ||
	    wl->phy->cal_done(wl, wl->chanspec))
		return 0;
	dev_err(&wl->core->dev, "no calibration of chanspec 0x%04x\n",
		wl->chanspec);
	return -ETIMEDOUT;
}

static int b67_phy_init(struct b67_wl *wl)
{
	u16 cs = wl->chanspec;
	ktime_t start;
	int err;

	dev_info(&wl->core->dev, "PHY init at chanspec 0x%04x (%s channel %u)\n",
		 cs, b67_band_2g(wl) ? "2.4 GHz" : "5 GHz", cs & 0xff);
	start = ktime_get();
	err = wl->phy->init_chanspec(wl, cs);
	if (!wl->chip->be)
		b67_pll_status(wl, "after the PHY init");
	if (!err)
		err = b67_calibrated(wl);
	if (err)
		return err;
	dev_info(&wl->core->dev, "PHY init done in %lld us: maccontrol 0x%08x, PSM-X maccontrol 0x%08x, analog 0x%04x\n",
		 ktime_us_delta(ktime_get(), start),
		 b67_read32(wl, B67_MMIO_MACCTL),
		 b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		 b67_read16(wl, B67_MMIO_PHY0));
	return 0;
}

static void b67_amt_self(struct b67_wl *wl)
{
	u16 i = B67_AMT_SELF * 2;
	u32 lo, hi;

	b67_amt_write(wl, B67_AMT_SELF, wl->addr, B67_AMT_F_SELF);
	lo = b67_shm_read32(wl, B67_SHM_RCMTA, i);
	hi = b67_shm_read32(wl, B67_SHM_RCMTA, i + 1);
	dev_info(&wl->core->dev, "address match entry 0x%02x: %pM, flags 0x%04x (0x%08x 0x%08x)\n",
		 B67_AMT_SELF, wl->addr, B67_AMT_F_SELF, lo, hi);
}

static void b67_enable_tail(struct b67_wl *wl)
{
	u32 clk = bcmn_read32(wl->core, BCMN_CLKCTLST);

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_056, 0);
	bcmn_core_set_clockmode(wl->core, BCMN_CLKMODE_DYNAMIC);
	wl->ht_dynamic = true;
	dev_info(&wl->core->dev, "enable tail: SHM 0x%03x 0; clk_ctl_st 0x%08x (was 0x%08x), HT no longer forced; interrupt mask 0x%08x\n",
		 B67_SHM_SH_UNK_056, bcmn_read32(wl->core, BCMN_CLKCTLST),
		 clk, b67_read32(wl, B67_MMIO_GEN_IRQ_MASK));
}

/* The HT clock is no longer forced at the end */
static int b67_mac_enable(struct b67_wl *wl)
{
	unsigned int reads = 0;
	ktime_t timeout;
	u32 macctl;
	u16 stat;
	int err;

	b67_maskset16(wl, wl->chip->regs->ifsctl, ~0,
		      B67_MMIO_IFSCTL_USE_EDCF);
	if (wl->chip->be)
		b67_be_enable_words(wl);

	if (wl->filter)
		b67_maskset32(wl, B67_MMIO_MACCTL, ~0, wl->filter);
	macctl = b67_read32(wl, B67_MMIO_MACCTL) | B67_MACCTL_ENABLED;
	b67_write32(wl, B67_MMIO_MACCTL, macctl);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
	timeout = ktime_add_us(ktime_get(), B67_UCODE_ACTIVE_US);
	for (;;) {
		stat = b67_shm_read16(wl, B67_SHM_SHARED,
				      B67_SHM_SH_UCODESTAT);
		reads++;
		if (stat == B67_SHM_SH_UCODESTAT_ACTIVE)
			break;
		if (ktime_after(ktime_get(), timeout)) {
			dev_err(&wl->core->dev, "microcode not active: status %u after %u reads, maccontrol 0x%08x, status 0x%08x\n",
				stat, reads, b67_read32(wl, B67_MMIO_MACCTL),
				b67_read32(wl, B67_MMIO_GEN_IRQ_REASON));
			return -ETIMEDOUT;
		}
		udelay(10);
	}

	if (wl->chip->be) {
		err = b67_be_cm7_enable(wl);
		if (err)
			return err;
	} else {
		b67_maskset32(wl, B67_MMIO_PSMX_MACCTL, ~0,
			      B67_MACCTL_ENABLED);
		b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON,
			    B67_IRQ_MAC_SUSPENDED);
		b67_write32(wl, B67_MMIO_MACCTL, macctl & ~B67_MACCTL_AWAKE);
	}
	b67_write32(wl, B67_MMIO_UNK_3DC, 10000000);

	dev_info(&wl->core->dev, "MAC enabled (microcode active after %u reads): maccontrol 0x%08x, status 0x%08x, PSM-X maccontrol 0x%08x, status 0x%08x, FIFO 0 status 0x%08x\n",
		 reads, b67_read32(wl, B67_MMIO_MACCTL),
		 b67_read32(wl, B67_MMIO_GEN_IRQ_REASON),
		 b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		 b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON),
		 b67_read32(wl, B67_MMIO_DMA0_REASON));
	b67_enable_tail(wl);
	return 0;
}

/*
 * The M2M line, which the RX-status engine raises: acknowledged and masked
 * here, for the RX NAPI, whose poll unmasks it
 */
static irqreturn_t b67_m2m_irq(int irq, void *data)
{
	struct b67_wl *wl = data;
	bool rxs = false, txs = false;

	spin_lock(&wl->irq_lock);
	if (wl->irq_on) {
		rxs = b67_rx_irq_ack(wl->rx);
		txs = wl->chip->be && b67_txs_irq_ack(wl);
	}
	if (rxs) {
		b67_rx_irq_mask(wl->rx, true);
		wl->irq_rx++;
	}
	if (txs) {
		b67_txs_irq_mask(wl, true);
		wl->tx_irq_at = ktime_get_mono_fast_ns();
		wl->tx_irq_new = true;
		wl->irq_tx++;
	}
	if (rxs || txs)
		wl->irq_handled++;
	else
		wl->irq_none++;
	spin_unlock(&wl->irq_lock);
	if (rxs)
		napi_schedule(&wl->rx_napi);
	if (txs)
		napi_schedule(&wl->tx_napi);
	return IRQ_RETVAL(rxs || txs);
}

/* All but TX_OK: what the thread holds masked while it runs */
#define B67_IRQ_CTL			(~(B67_IRQ_TX_OK | B67_IRQ_DMA))

/*
 * The 802.11 line: what it raised is acknowledged, and masked until its
 * handling ends. TX_OK is the TX NAPI's, whose poll unmasks it. The others
 * are the thread's: all of them stay masked to the end of its pass, which
 * looks at each.
 */
static irqreturn_t b67_irq_handler(int irq, void *data)
{
	struct b67_wl *wl = data;
	u32 reason, ctl;
	u64 now;

	spin_lock(&wl->irq_lock);
	if (!wl->irq_on)
		goto none;
	/*
	 * Not one that is held masked, as it latched meanwhile: acknowledged
	 * here, it would not raise the line at the unmask
	 */
	reason = b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) & wl->irq_mask &
		 ~wl->irq_held;
	if (!reason)
		goto none;

	ctl = reason & B67_IRQ_CTL;
	wl->irq_held |= (reason & (B67_IRQ_TX_OK | B67_IRQ_DMA)) |
			(ctl ? B67_IRQ_CTL : 0);
	if (reason & B67_IRQ_TIMEOUT) {
		/* The timer reloads itself until it is stopped */
		b67_write32(wl, B67_MMIO_GPTIMER, 0);
		wl->irq_mask &= ~B67_IRQ_TIMEOUT;
	}
	b67_irq_write_mask(wl);
	b67_read32(wl, B67_MMIO_GEN_IRQ_MASK);
	/* The FIFOs' own status before the bit that sums them up */
	if (reason & B67_IRQ_DMA) {
		b67_rx_dma_irq_ack(wl->rx);
		wl->irq_rx++;
	}
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, reason);
	now = ktime_get_mono_fast_ns();
	if (reason & (B67_IRQ_TBTT_INDI | B67_IRQ_DTIM_TBTT))
		b67_tsf_read(wl, &wl->pretbtt);
	if (reason & B67_IRQ_TX_OK) {
		wl->tx_irq_at = now;
		wl->tx_irq_new = true;
		wl->irq_tx++;
	}
	/* Its bits are the pass's, which a kick may have begun */
	if (ctl && !wl->irq_reason)
		wl->irq_at = now;
	wl->irq_reason |= ctl;
	wl->irq_handled++;
	spin_unlock(&wl->irq_lock);
	if (reason & B67_IRQ_TX_OK)
		napi_schedule(&wl->tx_napi);
	if (reason & B67_IRQ_DMA)
		napi_schedule(&wl->rx_napi);
	return ctl ? IRQ_WAKE_THREAD : IRQ_HANDLED;

none:
	wl->irq_none++;
	spin_unlock(&wl->irq_lock);
	return IRQ_NONE;
}

/* Of the lines of the fatal errors: 10 a minute (policy) */
static DEFINE_RATELIMIT_STATE(b67_fatal_rs, 60 * HZ, 10);

/*
 * In the thread, of a pass at @at with a fatal error's bits (ax_fatal),
 * which the hard handler acknowledged as stock does (rates-vht-he.md 8.5.4
 * [M]). Stock's short log, read only, as stock reads it with the MAC enabled
 * (8.5.3, 8.5.5, 8.5.7): 0x128 and 0x1C0; 0x1D0 twice if 0x1C0 has TIMER0;
 * 0x154 twice, which differ if the PSM loops; 0x158. TIMER0 is the main PSM's
 * watchdog; PHY_G_CHANGED, with TIMER0 in 0x1C0, the PSM-X's fatal error, as
 * in every stock event with both. Alone it is not known as one: s5-h shows it
 * set for minutes without a reinit of its own. Both are masked to the next
 * up, PHY_G_CHANGED alone if it came alone, so that neither storms; a fatal
 * error restarts the core (b67_fatal_work()).
 */
static void b67_fatal_irq(struct b67_wl *wl, u32 reason, u64 at)
{
	struct b67_fatal *f = &wl->watch.fatal;
	char x[sizeof("0x00000000 0x00000000")];
	struct b67_fatal_regs r = {};
	bool fatal, xfatal;
	unsigned int n;

	r.status = b67_read32(wl, B67_MMIO_GEN_IRQ_REASON) | reason;
	r.psmx_status = b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON);
	xfatal = r.psmx_status & B67_IRQ_TIMER0;
	if (xfatal) {
		r.psmx_pos[0] = b67_read32(wl, B67_MMIO_PSMX_DEBUG);
		r.psmx_pos[1] = b67_read32(wl, B67_MMIO_PSMX_DEBUG);
	}
	r.psm_pos[0] = b67_read32(wl, B67_MMIO_PSM_DEBUG);
	r.psm_pos[1] = b67_read32(wl, B67_MMIO_PSM_DEBUG);
	r.phy_debug = b67_read32(wl, B67_MMIO_PHY_DEBUG);
	fatal = reason & B67_IRQ_TIMER0 ||
		(reason & B67_IRQ_PHY_G_CHANGED && xfatal);

	spin_lock_irq(&wl->irq_lock);
	if (fatal) {
		wl->irq_mask &= ~B67_IRQ_FATAL;
		n = ++f->seen;
		f->at = at;
		f->regs = r;
	} else {
		wl->irq_mask &= ~B67_IRQ_PHY_G_CHANGED;
		n = ++f->alone;
	}
	spin_unlock_irq(&wl->irq_lock);
	if (fatal)
		wiphy_work_queue(wl->hw->wiphy, &f->work);

	if (!__ratelimit(&b67_fatal_rs))
		return;
	if (fatal)
		dev_err(&wl->core->dev, "microcode fatal error %u: status 0x%08x, PSM-X status 0x%08x; PSM debug 0x%08x 0x%08x, PSM-X debug %s, PHY debug 0x%08x\n",
			n, r.status, r.psmx_status, r.psm_pos[0], r.psm_pos[1],
			b67_fatal_xpos(x, sizeof(x), &r), r.phy_debug);
	else
		dev_warn(&wl->core->dev, "PHY changed %u without the PSM-X's fatal error: status 0x%08x, PSM-X status 0x%08x; PSM debug 0x%08x 0x%08x, PHY debug 0x%08x; masked until the next up\n",
			 n, r.status, r.psmx_status, r.psm_pos[0], r.psm_pos[1],
			 r.phy_debug);
}

/* Of an interrupt of the 802.11 line but TX_OK, or of a kick */
static irqreturn_t b67_irq_thread(int irq, void *data)
{
	struct b67_wl *wl = data;
	u64 start = ktime_get_mono_fast_ns(), at;
	u32 reason, soft, wait, run;
	u64 ap_at = 0, ap_wait = 0;
	struct sk_buff_head frames;
	bool held;

	spin_lock_irq(&wl->irq_lock);
	reason = wl->irq_reason;
	soft = wl->irq_soft;
	at = wl->irq_at;
	wl->irq_reason = 0;
	wl->irq_soft = 0;
	spin_unlock_irq(&wl->irq_lock);

	/* First: stock reads 0x1C0 12-26 us after the acknowledgment */
	if (reason & B67_IRQ_FATAL)
		b67_fatal_irq(wl, reason & B67_IRQ_FATAL, at);
	if (reason & B67_IRQ_PMQ)
		b67_ap_pmq(wl);
	/*
	 * The station interface's TBTTs, with ax_staps while no BSS is on, whose
	 * wake comes before the TBTT's beacon (b67_mgd_ps_tick())
	 */
	if (b67_modparam_ax_staps && reason & B67_IRQ_STA_TBTT &&
	    !READ_ONCE(wl->ap.on)) {
		b67_mgd_ps_tick(wl, reason & B67_IRQ_STA_TBTT);
		reason &= ~B67_IRQ_STA_TBTT;
	}
	/*
	 * The beacons before the frames that came back, which take the mutex
	 * too: a count or a template that waits could come milliseconds late
	 * (FULL.md 7.63). After the power save states, whose TIM mac80211
	 * takes into the beacon. While a write waits (due), at each pass, and
	 * at the timer's.
	 */
	if (reason & B67_IRQ_AP || READ_ONCE(wl->ap.due) ||
	    (reason & B67_IRQ_TIMEOUT && READ_ONCE(wl->ap.on))) {
		if (reason & (B67_IRQ_AP | B67_IRQ_TIMEOUT))
			ap_at = ktime_get_mono_fast_ns();
		ap_wait = b67_ap_irq(wl, reason);
	}
	/* After the beacons', which set the timer too; from the first TWT Setup */
	if (READ_ONCE(wl->twt) &&
	    (reason & (B67_IRQ_TIMEOUT | B67_IRQ_TWT | B67_IRQ_PMQ) ||
	     soft & B67_CTL_TWT))
		b67_twt_irq(wl, reason);
	/* The frames that came back, which the TX poll kicks for */
	held = b67_tx_held(wl->tx);
	__skb_queue_head_init(&frames);
	/* A pull for those that left them: the TX poll's was before */
	if (b67_ap_held(wl, &frames) || !skb_queue_empty(&frames))
		b67_tx_deliver(wl, &frames, 0);
	b67_agg_held(wl);
	if (held || soft & B67_CTL_HELD) {
		b67_ap_suppress(wl);
		/* Kept slots are freed as their frames finish */
		b67_ap_jobs(wl);
	}
	/* After the TX statuses, as the frames of the users drain; else a TBTT */
	b67_ap_ofdma(wl);
	if (reason & B67_IRQ_TIMEOUT)
		wl->irq_timer++;

	wait = start > at ? div_u64(start - at, NSEC_PER_USEC) : 0;
	run = div_u64(ktime_get_mono_fast_ns() - start, NSEC_PER_USEC);
	spin_lock_irq(&wl->irq_lock);
	wl->irq_threads++;
	wl->irq_wait_us += wait;
	wl->irq_run_us += run;
	wl->irq_wait_max = max(wl->irq_wait_max, wait);
	wl->irq_run_max = max(wl->irq_run_max, run);
	if (ap_at)
		b67_lat_add(&wl->ap_lat, at, ap_at);
	if (ap_wait)
		b67_lat_add(&wl->ap_mutex, 0, ap_wait);
	/* Unless one came meanwhile, for the pass that follows */
	if (!wl->irq_reason)
		wl->irq_held &= ~B67_IRQ_CTL;
	b67_irq_write_mask(wl);
	spin_unlock_irq(&wl->irq_lock);
	return IRQ_HANDLED;
}

/* What there was of them before they are set is forgotten */
void b67_irq_set(struct b67_wl *wl, u32 mask, bool on)
{
	spin_lock_irq(&wl->irq_lock);
	if (on) {
		b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, mask);
		wl->irq_mask |= mask;
	} else {
		wl->irq_mask &= ~mask;
	}
	b67_irq_write_mask(wl);
	spin_unlock_irq(&wl->irq_lock);
}

/*
 * With the wiphy lock, in the up. The RX NAPI's id is given at each
 * napi_enable(), and its kthread, napi/<wiphy>-<id>, is made when it becomes
 * threaded: so after the first enable. The TX one, added for TX only, has no
 * id (napi/<wiphy>-0). Later ups keep dev->threaded, which napi_enable()
 * takes.
 */
static void b67_napi_on(struct b67_wl *wl)
{
	int err;

	napi_enable(&wl->rx_napi);
	napi_enable(&wl->tx_napi);
	wl->napi_on = true;
	if (wl->napi_set)
		return;
	wl->napi_set = true;
	err = dev_set_threaded(wl->napi_dev, NETDEV_NAPI_THREADED_ENABLED);
	if (err)
		dev_warn(&wl->core->dev, "NAPIs not threaded (%d)\n", err);
}

/* With the wiphy lock, in the down: the polls that run are waited for */
static void b67_napi_off(struct b67_wl *wl)
{
	if (!wl->napi_on)
		return;
	napi_disable(&wl->rx_napi);
	napi_disable(&wl->tx_napi);
	wl->napi_on = false;
}

/*
 * debugfs napi_threaded: only while the NAPIs are enabled, under the wiphy
 * lock that the up and the down hold around their enable and disable. To 0
 * on a disabled NAPI, 6.18's napi_stop_kthread() would wait for good with the
 * netdev lock held, and the next up's napi_enable() for that lock. What is
 * set stays across a down and an up.
 */
int b67_napi_threaded(struct b67_wl *wl, bool on)
{
	int err = -EBUSY;

	wiphy_lock(wl->hw->wiphy);
	if (wl->napi_on)
		err = dev_set_threaded(wl->napi_dev,
				       on ? NETDEV_NAPI_THREADED_ENABLED :
					    NETDEV_NAPI_THREADED_DISABLED);
	wiphy_unlock(wl->hw->wiphy);
	return err;
}

static void b67_irq_off(struct b67_wl *wl)
{
	unsigned int i;

	spin_lock_irq(&wl->irq_lock);
	if (wl->irq_on) {
		wl->irq_on = false;
		b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
		b67_rx_irq_mask(wl->rx, true);
		if (wl->chip->be)
			b67_txs_irq_mask(wl, true);
		b67_write32(wl, B67_MMIO_GPTIMER, 0);
	}
	spin_unlock_irq(&wl->irq_lock);

	for (i = 0; i < B67_IRQS; i++) {
		if (wl->irqs[i])
			free_irq(wl->irqs[i], wl);
		wl->irqs[i] = 0;
	}
	/*
	 * After the hard handlers, the repoll, which no poll starts again with
	 * the interrupts off; then the polls that run are waited for
	 */
	hrtimer_cancel(&wl->rx_repoll);
	b67_napi_off(wl);
}

static int b67_irq_request(struct b67_wl *wl, unsigned int i,
			   unsigned int irq, const char *line,
			   irq_handler_t handler, irq_handler_t thread)
{
	struct bcmn_device *core = wl->core;
	int err;

	if (!irq) {
		dev_err(&core->dev, "no %s interrupt\n", line);
		return -ENXIO;
	}
	snprintf(wl->irq_name[i], sizeof(wl->irq_name[i]), "%s-%s",
		 dev_name(core->bus->dev), line);
	err = request_threaded_irq(irq, handler, thread, IRQF_NO_AUTOEN,
				   wl->irq_name[i], wl);
	if (err) {
		dev_err(&core->dev, "%s interrupt %u: %d\n", line, irq, err);
		return err;
	}
	wl->irqs[i] = irq;
	enable_irq(irq);
	return 0;
}

/*
 * Received frames raise the M2M line alone, whose hard handler schedules the
 * RX NAPI. The 802.11 line is tested with the core's timer; it also tells TX
 * status, if that is enabled, for the TX NAPI. In mac80211's replay the M2M
 * line stays masked, from before its handler is there, and so the RX NAPI
 * idle: b67_replay_work() takes the frames and starts it.
 */
static int b67_irq_on(struct b67_wl *wl)
{
	int err;

	spin_lock_irq(&wl->irq_lock);
	wl->irq_mask = B67_IRQ_TIMEOUT | B67_IRQ_PMQ;
	/* The 802.11be cores: a line for what came, TX statuses with the M2M's */
	if (wl->chip->be)
		wl->irq_mask |= B67_IRQ_DMA;
	else if (b67_tx_enabled())
		wl->irq_mask |= B67_IRQ_TX_OK;
	/* Each up again: b67_fatal_irq() masks them */
	if (modparam_ax_fatal)
		wl->irq_mask |= B67_IRQ_FATAL;
	memset(&wl->irq_run, 0, sizeof(wl->irq_run));
	/* That line too, to the end of the RX NAPI's first poll */
	if (wl->chip->be && wl->watch.replay)
		wl->irq_held = B67_IRQ_DMA;
	memset(&wl->rx_poll_stats, 0, sizeof(wl->rx_poll_stats));
	memset(&wl->tx_poll_stats, 0, sizeof(wl->tx_poll_stats));
	b67_rx_irq_mask(wl->rx, true);
	wl->irq_on = true;
	spin_unlock_irq(&wl->irq_lock);

	b67_napi_on(wl);
	err = b67_irq_request(wl, B67_IRQ_D11, wl->core->irq, "d11",
			      b67_irq_handler, b67_irq_thread);
	if (!err)
		err = b67_irq_request(wl, B67_IRQ_M2M,
				      b67_rx_m2m(wl->rx)->irq, "m2m",
				      b67_m2m_irq, NULL);
	if (err) {
		b67_irq_off(wl);
		return err;
	}

	spin_lock_irq(&wl->irq_lock);
	b67_irq_write_mask(wl);
	b67_rx_irq_mask(wl->rx, wl->watch.replay);
	if (wl->chip->be)
		b67_txs_irq_mask(wl, false);
	b67_write32(wl, B67_MMIO_GPTIMER, B67_IRQ_TEST_US);
	spin_unlock_irq(&wl->irq_lock);
	dev_info(&wl->core->dev, "interrupts %u (802.11) and %u (M2M DMA)\n",
		 wl->irqs[B67_IRQ_D11], wl->irqs[B67_IRQ_M2M]);
	return 0;
}

void b67_summary(struct b67_wl *wl)
{
	const struct b67_fatal *f = &wl->watch.fatal;
	u16 status, gate;

	/* The works that read the PHY still run */
	mutex_lock(&wl->mutex);
	if (wl->up) {
		status = b67_phy_read(wl, B67_PHY_AX_RFSEQ_STATUS);
		gate = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
		dev_info(&wl->core->dev, "RF sequencer status PHY 0x%03x 0x%04x, gate PHY 0x%03x 0x%04x, last frame %lu s ago\n",
			 B67_PHY_AX_RFSEQ_STATUS, status,
			 B67_PHY_AX_TBL_GATE, gate,
			 b67_rx_idle(wl) / HZ);
	}
	mutex_unlock(&wl->mutex);
	b67_rx_summary(wl->rx);
	b67_tx_summary(wl->tx);
	dev_info(&wl->core->dev, "interrupts: %u handled, %u with RX status, %u with TX status, %u not ours; 802.11 line: %s (%u timer interrupts)\n",
		 wl->irq_handled, wl->irq_rx, wl->irq_tx, wl->irq_none,
		 wl->irq_timer ? "works" : "not seen", wl->irq_timer);
	dev_info(&wl->core->dev, "chanspec 0x%04x; %u switches of at most %u us, %u failed; %u intervals of the survey not taken; noise: %u valid samples, %u aborted, %u of 0, %u torn, %u without their interrupt, %u given up at a switch\n",
		 wl->chanspec, wl->switches, wl->switch_us_max,
		 wl->switch_errs, wl->survey_drops,
		 wl->noise_samples, wl->noise_aborted, wl->noise_empty,
		 wl->noise_torn, wl->noise_missed, wl->noise_given_up);
	dev_info(&wl->core->dev, "%u visits of a scan, %u not made; their TX power and record set in at most %u us, %llu us in all, %u at a limit, %u failed; %d probe requests sent on them, %d not sent, %d other frames dropped; %u ways back before the TX status of a visit\n",
		 wl->visits, wl->visit_errs, wl->visit_tx_us_max,
		 wl->visit_tx_us, wl->visit_limited, wl->visit_tx_errs,
		 atomic_read(&wl->visit_probes), atomic_read(&wl->visit_unsent),
		 atomic_read(&wl->visit_drops), wl->visit_late);
	dev_info(&wl->core->dev, "TX watchdog: %u stalls, %u restarts, %u replayed, %u held, %u wedged\n",
		 wl->watch.stalls, wl->watch.restarts, wl->watch.replayed,
		 wl->watch.holds, wl->watch.wedged);
	if (modparam_ax_fatal)
		dev_info(&wl->core->dev, "microcode fatal errors: %u, %u restarts at once, %u fallbacks, %u ignored; %u PHY changed alone\n",
			 READ_ONCE(f->seen), f->fast, f->fallbacks, f->ignored,
			 READ_ONCE(f->alone));
}

/* The GPIOs of the slice's ChipCommon, as an up starts */
static void b67_gpio_up(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	bcmn_cc_write32(cc, BCMN_CC_GPIOCTL, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUTEN, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUT, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOCTL, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOTOUTM, 1);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUT, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUTEN, 1);
}

/* Taken back from the chip control the PHY init handed them to */
static void b67_gpio_down(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	bcmn_cc_maskset32(cc, BCMN_CC_GPIOCTL, ~B67_GPIO_PHY, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUTEN, 0);
	bcmn_cc_write32(cc, BCMN_CC_GPIOOUT, 0);
	b67_maskset16(wl, B67_MMIO_UNK_884, ~B67_UNK_884_GPIO,
		      0);
}

/*
 * Suspend the PSMs that run and leave the core in reset with the analog part
 * off, as down does.
 */
static int b67_core_down(struct b67_wl *wl, enum b67_down_how how)
{
	/* The PSMs have stopped: as stock's reinit, no wait */
	bool fast = how == B67_DOWN_FATAL;
	int err = 0, susp = 0;
	bool crypt;
	u32 tmp;

	/* That of the 802.11be cores once the MAC is suspended, as stock's */
	if (!wl->chip->be)
		b67_rx_status_stop(wl->rx);
	if (wl->ht_dynamic) {
		bcmn_core_set_clockmode(wl->core, BCMN_CLKMODE_FAST);
		wl->ht_dynamic = false;
		dev_info(&wl->core->dev, "down: HT forced again: clk_ctl_st 0x%08x\n",
			 bcmn_read32(wl->core, BCMN_CLKCTLST));
	}
	if (!wl->chip->be)
		b67_gpio_down(wl);
	crypt = b67_tx_keys_off(wl->tx);
	if (!crypt)
		b67_keys_clear(wl);

	tmp = b67_read32(wl, B67_MMIO_MACCTL);
	if (tmp & B67_MACCTL_ENABLED) {
		tmp = (tmp | B67_MACCTL_AWAKE) & ~B67_MACCTL_FILTER;
		b67_write32(wl, B67_MMIO_MACCTL, tmp);
		if (!fast)
			err = b67_wait_awake(wl);
		b67_write32(wl, B67_MMIO_MACCTL, tmp & ~B67_MACCTL_ENABLED);
	}
	if (tmp & B67_MACCTL_PSM_RUN && !fast)
		susp = b67_wait_suspended(wl, B67_MMIO_GEN_IRQ_REASON,
					  "PSM");
	if (wl->chip->be) {
		/* While its ring has their PHY statuses: see below */
		if (how != B67_DOWN)
			b67_rx_last(wl);
		b67_rx_status_stop(wl->rx);
	}

	tmp = b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	if (tmp & B67_MACCTL_ENABLED)
		b67_write32(wl, B67_MMIO_PSMX_MACCTL,
			    tmp & ~B67_MACCTL_ENABLED);
	if (tmp & B67_MACCTL_PSM_RUN && !fast)
		susp = b67_wait_suspended(wl, B67_MMIO_PSMX_IRQ_REASON,
					  "PSM-X") ?: susp;
	if (fast)
		dev_info(&wl->core->dev, "down: of a fatal error, the PSMs' suspend not waited for\n");
	else if (!susp)
		dev_info(&wl->core->dev, "down: both PSMs suspended\n");
	err = susp ?: err;

	/* Acknowledged, and mac80211 takes them still: see b67_restart() */
	if (how != B67_DOWN && !wl->chip->be)
		b67_rx_last(wl);
	b67_write32(wl, B67_MMIO_GEN_IRQ_MASK, 0);
	b67_tx_stop(wl->tx);
	/* Not with the MAC on, as frames in flight went out with the keys */
	if (crypt)
		b67_keys_clear(wl);
	b67_rx_stop(wl->rx);
	/* The PHY still powered and clocked */
	if (wl->bfgap)
		b67_bfgap_down(wl, !fast && !susp);
	wl->phy->switch_analog(wl, false);
	bcmn_core_pll_ctl(wl->core, B67_CLKCTLST_PLL_REQ, 0, false);
	bcmn_core_disable(wl->core, 0);
	return err;
}

/* The down of a core that was clocked, or of one an up left in reset */
static void b67_off(struct b67_wl *wl, bool clocked, enum b67_down_how how)
{
	struct bcmn_device *core = wl->core;
	int err;

	b67_irq_off(wl);
	if (clocked) {
		err = b67_core_down(wl, how);
		if (err) {
			dev_err(&core->dev, "down failed (%d)\n", err);
			b67_dump(wl, false);
		}
	}
	bcmn_core_disable(core, 0);
	if (wl->chip->be)
		b67_be_m2m_off(wl);
	/* In reset, RCV0 writes them no more */
	b67_rx_release(wl->rx);
	dev_info(&core->dev, "down: wrapper ioctl 0x%08x, resetctrl 0x%08x\n",
		 bcmn_aread32(core, BCMN_IOCTL),
		 bcmn_aread32(core, BCMN_RESET_CTL));
}

/* The stock access point's EDCF parameters, in the order it writes them */
static const struct {
	u8 ac;
	u16 shm_offset;
	struct ieee80211_tx_queue_params p;
} b67_qos_params[] = {
	{ IEEE80211_AC_BE, B67_QOS_BESTEFFORT,
	  { .txop = 0, .cw_min = 0x000F, .cw_max = 0x003F, .aifs = 3 } },
	{ IEEE80211_AC_BK, B67_QOS_BACKGROUND,
	  { .txop = 0, .cw_min = 0x000F, .cw_max = 0x03FF, .aifs = 7 } },
	{ IEEE80211_AC_VI, B67_QOS_VIDEO,
	  { .txop = 94, .cw_min = 0x0007, .cw_max = 0x000F, .aifs = 1 } },
	{ IEEE80211_AC_VO, B67_QOS_VOICE,
	  { .txop = 47, .cw_min = 0x0003, .cw_max = 0x0007, .aifs = 1 } },
};

/*
 * The B67_NR_QOSPARAMS words of an AC's EDCF parameters at @shm_offset, in
 * order: the backoff slots are the RNG's bits within CWmin, and the status
 * word is read and written back with B67_QOSPARAM_STATUS_UPDATED set
 */
static void b67_qos_ac_upload(struct b67_wl *wl,
			      const struct ieee80211_tx_queue_params *p,
			      u16 shm_offset)
{
	u16 params[B67_NR_QOSPARAMS] = {};
	u16 bslots, offset;
	unsigned int i;

	bslots = b67_read16(wl, B67_MMIO_RNG) & p->cw_min;
	params[B67_QOSPARAM_TXOP] = p->txop * 32;
	params[B67_QOSPARAM_CWMIN] = p->cw_min;
	params[B67_QOSPARAM_CWMAX] = p->cw_max;
	params[B67_QOSPARAM_CWCUR] = p->cw_min;
	params[B67_QOSPARAM_AIFS] = p->aifs;
	params[B67_QOSPARAM_BSLOTS] = bslots;
	params[B67_QOSPARAM_REGGAP] = bslots + p->aifs;

	for (i = 0; i < ARRAY_SIZE(params); i++) {
		offset = shm_offset + 2 * i;
		if (i == B67_QOSPARAM_STATUS)
			b67_shm_maskset16(wl, B67_SHM_SHARED, offset, 0xFFFF,
					  B67_QOSPARAM_STATUS_UPDATED);
		else
			b67_shm_write16(wl, B67_SHM_SHARED, offset, params[i]);
	}
}

/*
 * The EDCF parameters of the ACs in @acs, in that order: mac80211's where it
 * gave them, else the stock ones, when the MAC transmits. With the mutex held
 * or before the up's end, and the MAC suspended.
 */
static void b67_qos_upload(struct b67_wl *wl, u8 acs)
{
	const struct ieee80211_tx_queue_params *p;
	unsigned int i;
	u8 ac;

	for (i = 0; i < ARRAY_SIZE(b67_qos_params); i++) {
		ac = b67_qos_params[i].ac;
		if (!(acs & BIT(ac)))
			continue;
		p = wl->qos_given & BIT(ac) ? &wl->qos[ac] :
					      &b67_qos_params[i].p;
		if (b67_tx_enabled())
			b67_qos_ac_upload(wl, p,
					  b67_qos_params[i].shm_offset);
		/* After each AC's, with TX or without: the TX cores' mask */
		b67_shm_txcores(wl);
	}
	wl->qos_due &= ~acs;
}

/*
 * The two IFS words of the chanspec's bandwidth: 0x0303 at 40 MHz in every
 * capture of it, 0x0F0F at 20 and 80 MHz. What the bits are is unknown.
 */
static void b67_tx_ifs(struct b67_wl *wl, u16 chanspec)
{
	u16 ifs = FIELD_GET(B67_CHANSPEC_BW, chanspec) ==
		  B67_CHANSPEC_BW_40 ? 0x0303 : 0x0F0F;

	/*
	 * Its halves in a word each, and no register [T wl1 #394456-394461]; at
	 * 40 MHz 3 and 3 [1223-1829 wl1 #2025310-2025315, wl0 #4000060-4000065],
	 * at 160 MHz 0xff and 0xff [1224-1154 wl0 #492598-492603,
	 * #882232-882237]
	 */
	if (wl->chip->be) {
		if (b67_chanspec_bw(chanspec) == 3)
			ifs = 0xFFFF;
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_IFSCTL1,
				ifs & 0xff);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BE_IFSCTL2,
				ifs >> 8);
		return;
	}
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_IFSCTL1, ifs);
	b67_write16(wl, B67_MMIO_UNK_6A2, ifs);
}

/*
 * Three SHM words of unknown meaning, after a channel switch (step 8 of
 * mac-bringup.md 12.1) and at a BSS's start
 */
void b67_switch_words(struct b67_wl *wl)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0A4, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0B4, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0D6, 0xFFFF);
}

/*
 * What the stock driver writes between the MAC enable and the first frame of
 * an access point, less the beacons' part. With an aging threshold of 0 up to
 * 30 % of the frames come back suppressed. Open questions: whether frames need
 * the two IFS words and a MAC that is kept awake. SHM 0x0D0 has the TX cores'
 * mask, of the beacons at least (phy/chains.md 2 and 4).
 */
static int b67_tx_up(struct b67_wl *wl)
{
	int err;

	b67_tx_ifs(wl, wl->chanspec);

	err = b67_txrec_load(wl->txrec);
	if (!err)
		err = b67_mac_suspend(wl);
	if (err)
		return err;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_AGING_THRSH, 0x0320);
	/* mac80211's RTS threshold, or stock's at the up */
	if (modparam_ax_rtsth)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_RTSTHRESH,
				wl->rts_thresh);
	/* With those that mac80211 gave before, if any (b67_conf_tx()) */
	b67_qos_upload(wl, GENMASK(IEEE80211_NUM_ACS - 1, 0));
	b67_mac_resume(wl);
	return 0;
}

/*
 * mac80211's EDCF parameters of an AC, kept: at once on a core that is
 * tuned, else at the next switch that succeeds (b67_set_chanspec()), which a
 * core that is not tuned waits for. mac80211 does not give them again: if
 * they were not kept, its own or hostapd's would be lost until the next
 * conf_tx of that AC.
 */
int b67_conf_tx(struct b67_wl *wl, u16 ac,
		const struct ieee80211_tx_queue_params *params)
{
	int err = 0;

	if (ac >= IEEE80211_NUM_ACS)
		return -EINVAL;
	mutex_lock(&wl->mutex);
	wl->qos[ac] = *params;
	wl->qos_given |= BIT(ac);
	wl->qos_due |= BIT(ac);
	if (wl->tuned) {
		err = b67_mac_suspend(wl);
		if (!err) {
			b67_qos_upload(wl, wl->qos_due);
			b67_mac_resume(wl);
		}
	}
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * Whether the core is tuned to the chanspec. Once it is, the station jobs that
 * waited for it are kicked.
 */
static void b67_tuned(struct b67_wl *wl, bool tuned)
{
	WRITE_ONCE(wl->tuned, tuned);
	if (tuned)
		b67_ap_jobs(wl);
}

/*
 * Let frames out on the chanspec, if it is calibrated and not held for radar:
 * first those that came back while none could go (b67_tx_again())
 */
void b67_tx_open(struct b67_wl *wl)
{
	if (!wl->phy->cal_done(wl, wl->chanspec) || b67_radar_hold(wl))
		return;
	b67_tx_allow(wl->tx, wl->chanspec);
	if (b67_tx_held(wl->tx))
		b67_ctl_kick(wl, B67_CTL_HELD);
}

/*
 * From reset to a MAC that receives and, if transmission is on, that
 * transmits. After an error the core is back in reset, with the state it
 * failed in logged.
 */
static int __b67_up(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	bool be = wl->chip->be;
	bool clocked = false;
	int err;

	WRITE_ONCE(wl->watch.unstopped, false);
	/* The reset opens the gate; the calibration's memory stays */
	wl->ax.tbl_gate_depth = 0;
	if (wl->bfgap)
		b67_bfgap_up_start(wl);
	err = b67_pmu_check(wl);
	if (err)
		return err;

	if (be)
		b67_be_gpio_up(wl);
	else
		b67_gpio_up(wl);
	err = be ? b67_be_core_up(wl) : b67_core_up(wl);
	if (!err) {
		clocked = true;
		err = be ? b67_be_identify(wl) : b67_identify(wl);
	}
	if (!err)
		err = be ? b67_be_firmware(wl) : b67_firmware(wl);
	if (!err)
		err = b67_phy_init(wl);
	if (!err && wl->bfgap)
		b67_bfgap_up(wl);
	wl->power_polls = 0;
	if (!err && be) {
		b67_be_mac_words(wl);
		b67_be_mu_words(wl, b67_dlofdma(wl));
	} else if (!err) {
		b67_rx_limit(wl->rx);
	}
	if (!err)
		err = wl->phy->power_set(wl, wl->chanspec, wl->power);
	if (!err) {
		b67_amt_self(wl);
		b67_up_words(wl);
	}
	if (!err)
		err = b67_irq_on(wl);
	if (!err && b67_tx_enabled())
		err = b67_txrec_load_early(wl->txrec);
	if (!err)
		err = b67_mac_enable(wl);
	if (!err && b67_tx_enabled())
		err = b67_tx_up(wl);
	if (!err) {
		wl->up = true;
		b67_tuned(wl, true);
		WRITE_ONCE(wl->visit, 0);
		memset(&wl->switch_stats, 0, sizeof(wl->switch_stats));
		atomic_set(&wl->visit_probes, 0);
		atomic_set(&wl->visit_unsent, 0);
		atomic_set(&wl->visit_drops, 0);
		wl->last_rx = jiffies;
		mutex_lock(&wl->mutex);
		b67_survey_reset(wl);
		b67_survey_begin(wl, wl->chanspec);
		mutex_unlock(&wl->mutex);
		ieee80211_queue_delayed_work(wl->hw, &wl->survey_work,
					     B67_SURVEY_PERIOD);
		wl->phy->watch_start(wl);
		b67_radar_update(wl);
		b67_tx_open(wl);
		return 0;
	}

	dev_err(&core->dev, "bring-up failed (%d)\n", err);
	b67_dump(wl, clocked);
	b67_off(wl, clocked, B67_DOWN);
	return err;
}

/*
 * The PHY's RF sequencer is sometimes found busy at 2.4 GHz, for a reason that
 * is not known. The next up has always worked.
 */
int b67_up(struct b67_wl *wl)
{
	int err = __b67_up(wl);

	if (err != -ETIMEDOUT)
		return err;
	dev_warn(&wl->core->dev, "bring-up timed out: once again\n");
	return __b67_up(wl);
}

void b67_down(struct b67_wl *wl, enum b67_down_how how)
{
	cancel_delayed_work_sync(&wl->survey_work);
	cancel_delayed_work_sync(&wl->noise_work);
	wl->phy->watch_stop(wl);
	mutex_lock(&wl->mutex);
	b67_survey_end(wl, false);
	b67_sr_down(wl);
	/* With the mutex: b67_stop() cancels the works that take it after this */
	wl->up = false;
	b67_tuned(wl, false);
	WRITE_ONCE(wl->visit, 0);
	mutex_unlock(&wl->mutex);
	b67_radar_down(wl);
	b67_off(wl, true, how);
}

/*
 * mac80211's receive filter bits, with the beacons of all BSSes for an AP that
 * is on, and those of the station interface; with the mutex held
 */
void b67_filter_update(struct b67_wl *wl)
{
	u32 filter = wl->filter | b67_mgd_filter(wl);

	if (wl->ap.on)
		filter |= B67_MACCTL_BEACPROMISC;
	if (wl->up)
		b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_FILTER,
			      filter);
}

/* The bits of b67_op_configure_filter(), and those that a BSS needs */
void b67_set_filter(struct b67_wl *wl, u32 filter)
{
	mutex_lock(&wl->mutex);
	wl->filter = filter;
	/* Cleared at the next up only (b67_rx_keep_bad()) */
	if (filter & B67_MACCTL_KEEP_BAD)
		b67_rx_keep_bad(wl->rx, true);
	b67_filter_update(wl);
	mutex_unlock(&wl->mutex);
	if (!wl->up)
		return;
	/* At each scan's start and end: noise at info level */
	dev_dbg(&wl->core->dev, "receive filter: maccontrol 0x%08x\n",
		b67_read32(wl, B67_MMIO_MACCTL));
}

/*
 * One that times out leaves the MAC disabled, and its caller gives up what it
 * was for: seen only of a microcode that had stopped. The watch restarts the
 * core (b67_watch_fault()).
 */
int b67_mac_suspend(struct b67_wl *wl)
{
	int err;

	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_AWAKE);
	err = b67_wait_awake(wl);
	if (!err) {
		b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_ENABLED, 0);
		err = b67_wait_suspended(wl, B67_MMIO_GEN_IRQ_REASON, "PSM");
	}
	if (err)
		WRITE_ONCE(wl->watch.unstopped, true);
	return err;
}

void b67_mac_resume(struct b67_wl *wl)
{
	b67_maskset32(wl, B67_MMIO_MACCTL, ~0, B67_MACCTL_ENABLED);
	b67_write32(wl, B67_MMIO_GEN_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
	if (!b67_tx_enabled() || b67_mgd_ps_doze(wl))
		b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_AWAKE, 0);
}

/*
 * Another limit of the power, on the same channel. The PHY's tables and the
 * TX records change only if the limit's tables are others (mac/tx.md 11.1.7
 * rule 1). One below the least target may wait for the loop
 * (b67_power_work()).
 */
int b67_set_power(struct b67_wl *wl, int power)
{
	int err = 0, ret, was;

	mutex_lock(&wl->mutex);
	was = b67_power_now(wl);
	wl->power = power;
	/* Else the next switch or up has it: also the way back from a visit */
	if (!b67_home(wl))
		goto out;
	/* Another one below it: the wait goes on, for this one */
	if (wl->power_polls &&
	    wl->phy->power_staged(wl, wl->chanspec, power))
		goto out;
	wl->power_polls = 0;
	if (!wl->phy->power_changes(wl, wl->chanspec, power))
		goto out;
	err = b67_mac_suspend(wl);
	if (err)
		goto out;
	ret = wl->phy->power_cut(wl, wl->chanspec, power);
	if (ret > 0)
		wl->power_polls = B67_POWER_POLLS;
	err = ret < 0 ? ret : b67_power_records(wl, b67_power_now(wl) > was);
	b67_mac_resume(wl);
	if (err)
		wl->power_polls = 0;
	else if (wl->power_polls)
		ieee80211_queue_delayed_work(wl->hw, &wl->power_work,
					     msecs_to_jiffies(B67_POWER_POLL_MS));
out:
	mutex_unlock(&wl->mutex);
	if (err)
		dev_err(&wl->core->dev, "power not limited to %d dBm (%d)\n",
			power, err);
	return err;
}

/*
 * Bit 27 of both PSMs' maccontrol, set for each visit of another channel and
 * cleared on the way back, with the MAC suspended (mac-bringup.md 12.1).
 */
static void b67_off_home(struct b67_wl *wl, bool off)
{
	u32 set = off ? B67_MACCTL_CLOSEDNET : 0;

	b67_maskset32(wl, B67_MMIO_PSMX_MACCTL, ~B67_MACCTL_CLOSEDNET, set);
	b67_maskset32(wl, B67_MMIO_MACCTL, ~B67_MACCTL_CLOSEDNET, set);
}

/*
 * After the switch of a visit, with the MAC suspended: the TX power at the
 * limit, as at a channel set, and the fixed-rate slot's record of the
 * visited chanspec (phy/channels.md E4). Whether its probe requests may go
 * out on it.
 */
static bool b67_visit_ready(struct b67_wl *wl, u16 chanspec, int power)
{
	ktime_t start = ktime_get();
	u32 us;
	int err;

	err = wl->phy->power_set(wl, chanspec, power);
	if (!err)
		err = b67_txrec_load_rate_at(wl->txrec, chanspec, power);
	us = ktime_us_delta(ktime_get(), start);
	wl->visit_tx_us_max = max(wl->visit_tx_us_max, us);
	wl->visit_tx_us += us;
	if (wl->ax.power_limited)
		wl->visit_limited++;
	if (err) {
		dev_err(&wl->core->dev, "no TX on the visit of chanspec 0x%04x (%d)\n",
			chanspec, err);
		wl->visit_tx_errs++;
	}
	return !err;
}

/*
 * The PHY's switch, with the MAC suspended: at the fast clock if dynamic, and
 * on the 802.11be cores with the CM7 suspended too, from before the chanspec to
 * the end [1220-2355 wl0 #425249-449064], [1223-1803 wl0 #382993-406784]
 */
static int b67_switch(struct b67_wl *wl, u16 chanspec,
		      enum b67_phy_ax_switch how)
{
	int err = 0;

	b67_radar_switch(wl);
	if (wl->ht_dynamic)
		bcmn_core_set_clockmode(wl->core, BCMN_CLKMODE_FAST);
	if (wl->chip->be)
		err = b67_be_cm7_suspend(wl);
	if (!err)
		err = wl->phy->switch_chanspec(wl, chanspec, how);
	if (wl->chip->be)
		b67_be_cm7_resume(wl);
	if (!err)
		wl->phy->watch_switch(wl, how == B67_PHY_AX_SWITCH_VISIT);
	if (wl->ht_dynamic)
		bcmn_core_set_clockmode(wl->core, BCMN_CLKMODE_DYNAMIC);
	return err;
}

/*
 * Before the beacons stop for a visit or a move, without the mutex: the group
 * frames that go after the last beacons leave (b67_ap_releases()). The switch
 * of a CSA begins as its last beacon does, before them. Left on 0x24, they
 * came back unsent (suppress reason 4), and where that beacon was a DTIM's
 * with the group bit, the next one, of DTIM count 1, had the bit too, though
 * SHM 0x322 was 0, and a bad MIC (BCNPROT.md 15 [hw]): the microcode keeps
 * the bit as long as it has them to send (MBSSID.md 7.1 [I]).
 */
static void b67_groups_out(struct b67_wl *wl)
{
	bool wait;

	mutex_lock(&wl->mutex);
	wait = wl->up && b67_ap_releases(wl);
	mutex_unlock(&wl->mutex);
	if (wait)
		b67_tx_wait(wl->tx, B67_TX_WAIT_GROUP, -1,
			    usecs_to_jiffies(B67_VISIT_DRAIN_US));
}

/*
 * The core stops to send, also beacons, for a visit or to come back as from
 * one: with the mutex held, but for the wait for the frames that are posted.
 * If they do not leave in time, it goes on where it was.
 */
static int b67_visit_leave(struct b67_wl *wl)
{
	unsigned int pending;

	/* Those of the visit before have left by the end of the wait */
	b67_tx_visit(wl->tx, 0);
	if (!wl->visit) {
		b67_ul_shut(wl);
		b67_tx_allow(wl->tx, 0);
		if (wl->ap.on)
			b67_ap_hold(wl, true);
	}
	mutex_unlock(&wl->mutex);

	/* Without the mutex, which the held frames' pass may wait for */
	pending = b67_tx_wait(wl->tx, B67_TX_WAIT_ALL, -1,
			      usecs_to_jiffies(B67_VISIT_DRAIN_US));
	mutex_lock(&wl->mutex);
	if (!pending)
		return 0;
	if (!wl->visit) {
		if (wl->ap.on)
			b67_ap_hold(wl, false);
		b67_tx_open(wl);
		b67_ap_returned(wl);
	}
	return -EBUSY;
}

/*
 * A visit of another channel for a scan of mac80211's (mac-bringup.md 12.1):
 * no frame leaves but the probe requests of an active scan (b67_visit_tx()),
 * and the beacons stop, from the first visit to the way back, which is
 * b67_set_chanspec() to the chanspec; the frames of the PHY's chanspec leave
 * first. The PHY gets neither a calibration nor the stored results: stock's
 * visits run on the calibration of the chanspec before
 * (phy/calibration.md 8), and transmit on it (phy/channels.md E5). With
 * ax_active_scan, the TX power is mac80211's limit of the visited channel.
 * If the frames do not leave in time, the core stays where it was, with no
 * TX; after a failed switch, it receives nothing until the way back.
 */
int b67_visit(struct b67_wl *wl, u16 chanspec, int power)
{
	bool ready = false, home;
	int err;

	if (!wl->phy->known(chanspec))
		return -EINVAL;
	b67_groups_out(wl);
	mutex_lock(&wl->mutex);
	err = 0;
	if (!wl->up || chanspec == b67_phy_chanspec(wl))
		goto out;
	err = -ENETDOWN;
	if (!wl->tuned)
		goto out;
	err = b67_visit_leave(wl);
	if (err)
		goto out;
	/* From here on, the way back is needed: it sets the power's level */
	b67_survey_end(wl, false);
	home = !wl->visit;
	b67_tuned(wl, false);
	/* A change of the power in the visit is for the way back */
	if (home)
		wl->visit_power = b67_power_now(wl);
	WRITE_ONCE(wl->visit, chanspec);
	wl->power_polls = 0;
	err = b67_mac_suspend(wl);
	if (!err) {
		/* The home's loop, for the way back */
		if (home)
			wl->phy->power_home(wl, wl->chanspec);
		err = b67_switch(wl, chanspec, B67_PHY_AX_SWITCH_VISIT);
	}
	if (err) {
		dev_err(&wl->core->dev, "visit of chanspec 0x%04x failed (%d)\n",
			chanspec, err);
		goto out;
	}
	/* mac-bringup.md 12.1 steps 8 to 10 */
	b67_switch_words(wl);
	b67_off_home(wl, true);
	if (b67_tx_enabled()) {
		b67_tx_ifs(wl, chanspec);
		if (modparam_ax_active_scan)
			ready = b67_visit_ready(wl, chanspec, power);
	}
	b67_mac_resume(wl);
	b67_survey_begin(wl, chanspec);
	/* The probe requests of an active scan, from bit 27 on (6.1 row 11) */
	if (ready)
		b67_tx_visit(wl->tx, chanspec);
	wl->visits++;
	b67_tuned(wl, true);
	mutex_unlock(&wl->mutex);
	return 0;

out:
	if (err)
		wl->visit_errs++;
	mutex_unlock(&wl->mutex);
	return err;
}

/*
 * Another channel of the core's band: a core that is up gets no new init.
 * After an error it receives nothing until a switch or an up succeeds. From
 * a visit to the chanspec, it is the way back: the stored results, then the
 * beacons and frames again. A running BSS that goes to another one moves, as
 * at mac80211's channel switch (CSA): the results of an earlier move or a
 * calibration (b67_phy_ax_cal_move()), the beacons stopped until those of
 * the new channel, and the stations' link records anew.
 * Frames that come in the switch wait for its end: from before the chanspec
 * changes, so that none is for the new one while the old one is allowed.
 * The TX power and the fixed-rate slot's record of a visit are replaced by
 * the chanspec's.
 */
int b67_set_chanspec(struct b67_wl *wl, u16 chanspec, int power)
{
	u16 old = wl->chanspec;
	enum b67_phy_ax_switch how = B67_PHY_AX_SWITCH_STORE;
	bool visit, move, relink, kept;
	ktime_t start;
	u32 us;
	int err, was;

	if (chanspec == old && (!wl->up || b67_home(wl)))
		return b67_set_power(wl, power);
	if (!wl->phy->known(chanspec))
		return -EINVAL;
	/*
	 * The probe requests of a visit leave on its channel, as the frames
	 * of the chanspec before a visit (b67_visit()); after the wait, what
	 * is left is as the frames of an old channel, below, and the way back
	 * is counted late
	 */
	if (READ_ONCE(wl->visit)) {
		b67_tx_visit(wl->tx, 0);
		if (b67_tx_wait(wl->tx, B67_TX_WAIT_ALL, -1,
				usecs_to_jiffies(B67_VISIT_DRAIN_US)))
			wl->visit_late++;
	}
	/* The frames of DL OFDMA's users, before the switch of a move */
	b67_ofdma_move(wl, chanspec);
	b67_groups_out(wl);
	start = ktime_get();
	mutex_lock(&wl->mutex);
	/* With the MAC on the chanspec before */
	b67_ul_shut(wl);
	b67_tuned(wl, false);
	move = wl->ap.on && (chanspec != wl->chanspec || wl->ap.moved);
	if (move)
		b67_ofdma_shut(wl);
	/* The station interface follows its AP: the link record of the AP */
	relink = !move && wl->mgd.vif && chanspec != wl->chanspec;
	old = b67_phy_chanspec(wl);
	visit = wl->visit;
	/*
	 * The way back from a visit to the chanspec: the stations' rates stay,
	 * as at a change of the TX power (b67_stas_power()). The stock driver
	 * begins them anew only at a change of the chains or a new association
	 * (rates-vht-he.md 10.7); the rate control's inputs are those of
	 * before the visit.
	 */
	kept = visit && !move && chanspec == wl->chanspec;
	/* Of the records there: from before a visit, whose changes wait */
	was = visit ? wl->visit_power : b67_power_now(wl);
	if (wl->up)
		b67_tx_pause(wl->tx);
	wl->chanspec = chanspec;
	wl->power = power;
	wl->power_polls = 0;
	if (!wl->up) {
		mutex_unlock(&wl->mutex);
		return 0;
	}

	b67_survey_end(wl, false);
	if (move)
		b67_ap_move(wl);
	if (move)
		how = B67_PHY_AX_SWITCH_MOVE;
	else if (kept)
		how = B67_PHY_AX_SWITCH_BACK;
	err = b67_mac_suspend(wl);
	if (!err)
		err = b67_switch(wl, chanspec, how);
	if (!err)
		err = b67_calibrated(wl);
	if (!err) {
		/* The way back starts the loop from the home's index */
		wl->phy->power_resume(wl, chanspec, visit && !move);
		err = wl->phy->power_set(wl, chanspec, power);
	}
	if (!err && b67_tx_enabled()) {
		b67_tx_ifs(wl, chanspec);
		err = b67_txrec_load_rate(wl->txrec);
	}
	if (!err)
		err = kept ? b67_stas_power(wl, b67_power_now(wl) > was) :
			     b67_stas_rates(wl);
	if (err) {
		wl->ap.ofdma.next = 0;
		mutex_unlock(&wl->mutex);
		dev_err(&wl->core->dev, "switch from chanspec 0x%04x to 0x%04x failed (%d)\n",
			old, chanspec, err);
		wl->switch_errs++;
		b67_tx_resume(wl);
		return err;
	}
	b67_switch_words(wl);
	/* mac80211's EDCF parameters given while the core was not tuned */
	if (wl->qos_due)
		b67_qos_upload(wl, wl->qos_due);
	if (visit)
		b67_off_home(wl, false);
	if (move)
		b67_ap_moved(wl);
	b67_ap_power(wl);
	b67_mac_resume(wl);
	b67_survey_begin(wl, chanspec);
	WRITE_ONCE(wl->visit, 0);
	if (move || relink)
		b67_stas_relink(wl, true);
	else if (visit && wl->ap.on)
		b67_ap_hold(wl, false);
	/* Their rates began anew: those that the move kept, at their relink */
	if (move)
		b67_stas_readmit(wl);
	/*
	 * The users of DL OFDMA may change with the band or the bandwidth;
	 * those that the move kept are relinked once mac80211 has their
	 * bandwidths at the BSS's, which they wait for from now on
	 */
	if (move) {
		wl->ap.ofdma.next = 0;
		wl->ap.ofdma.since = jiffies;
		b67_ofdma_step(wl);
	}
	mutex_unlock(&wl->mutex);

	us = ktime_us_delta(ktime_get(), start);
	dev_dbg(&wl->core->dev, "chanspec 0x%04x to 0x%04x in %u us\n",
		old, chanspec, us);
	b67_tuned(wl, true);
	b67_radar_update(wl);
	b67_tx_open(wl);
	b67_tx_resume(wl);
	if (visit && !move) {
		mutex_lock(&wl->mutex);
		b67_ap_returned(wl);
		mutex_unlock(&wl->mutex);
	}
	wl->switches++;
	wl->switch_us_max = max(wl->switch_us_max, us);
	return 0;
}

/*
 * The PHY's calibration anew where that is due, on the way back from a visit
 * that did not go anywhere. With the wiphy's lock, and not while mac80211 scans
 * or moves the BSS. If the frames do not leave in time, it is tried again after
 * the next reading of the temperature; a switch that fails is a fault for the
 * watch, which has called this.
 */
void b67_recalibrate(struct b67_wl *wl)
{
	bool due;
	int err;

	if (!wl->phy->recal || wl->scan)
		return;
	mutex_lock(&wl->mutex);
	due = wl->up && b67_home(wl) && !wl->ap.moved && !wl->ap.ofdma.next &&
	      wl->phy->recal(wl);
	mutex_unlock(&wl->mutex);
	if (!due)
		return;
	/*
	 * mac80211, which knows of no visit, goes on to send: its frames wait.
	 * Those posted leave with the beacons still on, which the group frames
	 * need.
	 */
	b67_tx_pause(wl->tx);
	b67_tx_wait(wl->tx, B67_TX_WAIT_ALL, -1,
		    msecs_to_jiffies(B67_FLUSH_MS));
	b67_groups_out(wl);
	mutex_lock(&wl->mutex);
	err = b67_visit_leave(wl);
	if (!err) {
		wl->visit_power = b67_power_now(wl);
		WRITE_ONCE(wl->visit, wl->chanspec);
	}
	mutex_unlock(&wl->mutex);
	if (err)
		b67_tx_resume(wl);
	else
		b67_set_chanspec(wl, wl->chanspec, wl->power);
}

void b67_unprepare(struct b67_wl *wl)
{
	b67_rx_free(wl->rx);
	b67_tx_free(wl->tx);
	b67_txrec_free(wl->txrec);
	wl->rx = NULL;
	wl->tx = NULL;
	wl->txrec = NULL;
	b67_release_all_fw(wl);
}

/* The chanspec, the firmware and the DMA memory an up needs */
int b67_prepare(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	int err;

	err = b67_chanspec(wl);
	if (!err)
		err = b67_request_all_fw(wl);
	if (err)
		goto out;
	wl->rx = b67_rx_alloc(wl, b67_band_2g(wl) ?
					   NL80211_BAND_2GHZ :
					   NL80211_BAND_5GHZ);
	if (IS_ERR(wl->rx)) {
		err = PTR_ERR(wl->rx);
		wl->rx = NULL;
		dev_err(&core->dev, "no receive set-up (%d)\n", err);
		goto out;
	}
	wl->tx = b67_tx_alloc(wl, wl->hw);
	if (IS_ERR(wl->tx)) {
		err = PTR_ERR(wl->tx);
		wl->tx = NULL;
		dev_err(&core->dev, "no TX DMA set-up (%d)\n", err);
		goto out;
	}
	if (!b67_tx_enabled())
		return 0;
	wl->txrec = b67_txrec_alloc(wl);
	if (IS_ERR(wl->txrec)) {
		err = PTR_ERR(wl->txrec);
		wl->txrec = NULL;
	}
out:
	if (err)
		b67_unprepare(wl);
	return err;
}
