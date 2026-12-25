// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The 802.11ax cores of the BCA SoCs: receive
 *
 * RCV0 gets a ring of RX buffers, the data of skbs, mapped for streaming DMA:
 * the CPU reads what it synced, and a long frame goes up in its buffer, which
 * a new one replaces. The M2M DMA core's RX-status engine copies
 * the PHY status of received frames into a second ring, through its channel
 * 3, and raises the M2M core's interrupt for each. OpenWrt leaves the M2M
 * core in reset; it is taken out for receive and put back afterwards.
 *
 * The 802.11be cores (chip->be) receive data frames in FIFO 0 and the others,
 * management and beacons, in FIFO 2, each of which gets such a ring. Their
 * buffers begin with the same RX header. In those of FIFO 2 the PHY status of
 * the PPDU follows it; that of FIFO 0's is in the ring of be_hwa.c, where it is
 * found by the number of the PPDU. Read from the running stock driver's
 * buffers of both FIFOs of both radios: 346 frames of FIFO 2 so laid out were
 * good by their FCS [L].
 *
 * An MPDU is in one buffer, or, if it is an A-MSDU, in one buffer for each
 * subframe, which mac80211 gets as subframes of their own (dma.md 12). One
 * that the core did not decrypt, of a key in software, may come in several
 * buffers that are not a subframe each, and a buffer of it may go on in
 * those of further descriptors: mac80211 gets it whole.
 */

#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/dma-mapping.h>
#include <linux/dma-map-ops.h>
#include <linux/etherdevice.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/timekeeping.h>
#include <linux/u64_stats_sync.h>
#include <linux/unaligned.h>
#include <net/ieee80211_radiotap.h>
#include <net/mac80211.h>

#include "b67.h"
#include "bfgap.h"
#include "main.h"
#include "plcp.h"
#include "rx.h"
#include "dma.h"
#include "m2m.h"
#include "xmit.h"

static bool modparam_ax_rx_signal = true;
module_param_named(ax_rx_signal, modparam_ax_rx_signal, bool, 0444);
MODULE_PARM_DESC(ax_rx_signal,
		 "Report the RX-status bytes that are inferred to be the signal of each chain in dBm (default on)");

bool b67_modparam_ax_rx_times;
module_param_named(ax_rx_times, b67_modparam_ax_rx_times, bool, 0644);
MODULE_PARM_DESC(ax_rx_times,
		 "Time the parts of receive, for the rx file in debugfs (default off)");

static unsigned int modparam_ax_rx_crc_sample;
module_param_named(ax_rx_crc_sample, modparam_ax_rx_crc_sample, uint, 0644);
MODULE_PARM_DESC(ax_rx_crc_sample,
		 "Without KEEP_BAD, check the FCS of 1 MPDU in N by the CRC, to count, never to drop (default 0, none)");

/* The registers of each FIFO's RX DMA, and of its interrupts */
#define B67_RX_FIFO_REGS		0x40
#define B67_RX_FIFO_IRQ			8

/* RCV0 */
#define B67_RX_SLOTS			2048
#define B67_RX_POSTED			500
/*
 * Buffers taken between giving them back, in an interrupt's deferred part: a
 * PPDU took up to 124, and the stock driver's 500 came within 55 of running
 * out (dma.md 12.10.8)
 */
#define B67_RX_REFILL			32
/*
 * Stock's is 1824 (dma.md 6.1), a room of 1784 from +40. Of a key in the
 * core no frame is longer, as the core splits an A-MSDU at its subframes
 * after it decrypts it (dma.md 12.1). Of a key in software it does not, and
 * [M] an A-MSDU comes in either of two ways: in buffers that are split at its
 * subframes, as F and L, whatever the buffer's size (b67_rx_chain_start()),
 * of which one of 2048 holds a subframe of a 1500-byte MSDU; or as one frame,
 * a client's of more than 1992 bytes, which goes on in further descriptors'
 * buffers (b67_rx_descs_ok()). The page fragment of one is 2432 bytes, and
 * at 3768 it would be a page (RXMULTI.md 12).
 */
#define B67_RX_BUF_SIZE			2048
#define B67_RX_HDR			40	/* Frame status and RX header */
/* Twice the ring, to keep it in one 64 KiB block: CD is 16 bits */
#define B67_RX_RING_ALLOC		SZ_64K
/*
 * Up to this many bytes, from the 802.11 header on, are copied out of their
 * buffer, which is given back; more go up in it
 */
#define B67_RX_COPYBREAK		256
#define B67_RCV0_CTL			(B67_DMA64_RXENABLE | \
					 FIELD_PREP_CONST(B67_DMA64_RXFROFF_MASK, \
							  B67_RX_HDR) | \
					 B67_DMA64_RXPARITYDISABLE | \
					 B67_DMA64_RXBURST_128 | \
					 B67_DMA64_PREFETCH_16 | \
					 B67_DMA64_PREFETCH_THRESH_8)
#define  B67_RXSTAT_CD			0x0000FFFF	/* Low 16 address bits */
#define B67_RX_LOGGED			4	/* First frames and entries */
#define B67_RX_STOP_US			1000

/*
 * The rings of the 802.11be cores [T wl1 #259821-259835, L]. Buffers are of
 * stock's size: its limits of a frame's length are of the buffers, and what the
 * core does with a longer one than its buffer is not known. FIFO 2 has more of
 * them posted than stock's 16.
 */
#define B67_RX_BE_SLOTS			2048
#define B67_RX_BE_POSTED		1024
/* Its status outside the ring for this long: a FIFO that is dead (policy) */
#define B67_RX_DEAD_MS			1000
#define B67_RX_BE_BUF_SIZE		1824
#define B67_RX_BE_CTL			(B67_DMA64_RXENABLE | \
					 FIELD_PREP_CONST(B67_DMA64_RXFROFF_BE_MASK, \
							  B67_RX_HDR) | \
					 B67_DMA64_RXPARITYDISABLE | \
					 B67_DMA64_RXBURST_128 | \
					 B67_DMA64_PREFETCH_16 | \
					 B67_DMA64_PREFETCH_THRESH_8)
#define B67_RX_BE_LIMIT			(B67_RX_BE_BUF_SIZE - B67_RX_HDR - 16)
#define B67_RX_BE_MGMT_FIFO		2
#define B67_RX_BE_MGMT_SLOTS		64
#define B67_RX_BE_MGMT_POSTED		48
#define B67_RX_BE_PHYS			140	/* The PHY status after the header */
#define B67_RX_BE_MGMT_OFFSET		(B67_RX_HDR + B67_RX_BE_PHYS)
#define B67_RX_BE_MGMT_CTL		(B67_DMA64_RXENABLE | \
					 FIELD_PREP_CONST(B67_DMA64_RXFROFF_BE_MASK, \
							  B67_RX_BE_MGMT_OFFSET) | \
					 B67_DMA64_RXFROFF_EXT | \
					 B67_DMA64_RXPARITYDISABLE | \
					 B67_DMA64_RXBURST_128 | \
					 B67_DMA64_PREFETCH_16 | \
					 B67_DMA64_PREFETCH_THRESH_8)
/* The limit of FIFO 2's frames, in shared memory [T wl1 #259827] */
#define B67_SHM_SH_RX_MGMT_LIMIT	0x0032
#define B67_RX_BE_MGMT_LIMIT		(B67_RX_BE_BUF_SIZE - \
					 B67_RX_BE_MGMT_OFFSET - 8)
/* INDQSEL, before FIFO @nr's registers [T wl1 #259821, #259830] */
#define B67_INDQSEL_BE(nr)		((nr) << 8)

/* An RX buffer */
#define B67_RXB_STATUS			0	/* Written by the engine */
#define  B67_RXB_STATUS_LEN		0x0000FFFF	/* From the PHY area on */
#define  B67_RXB_STATUS_MORE		0x00010000	/* Buffers of the MPDU follow */
#define  B67_RXB_STATUS_PHYS		0x00020000	/* FIFO 2: with a PHY status */
#define  B67_RXB_STATUS_OVFL		0x00800000	/* Overflow */
#define  B67_RXB_STATUS_DESCS		0x0F000000	/* Descriptors, less one */
#define B67_RXB_STATUS_US		100	/* Until it is taken as not written */
#define B67_RXB_FLAGS			4
#define  B67_RXB_FLAGS_AMSDU		0x0001	/* Of an A-MSDU */
#define  B67_RXB_FLAGS_FIRST		0x0002	/* The MPDU's first buffer */
#define  B67_RXB_FLAGS_LAST		0x0004	/* Its last */
#define  B67_RXB_FLAGS_PAD		0x0008
#define  B67_RXB_FLAGS_INDEX		0xFF00	/* Of the A-MSDU's subframe */
#define B67_RXB_LEN			6	/* As that of the status; FIFO 2: 0 */
/* 802.11be: the sender's address match entry, which is a station's slot [L] */
#define B67_RXB_BE_TA			16
#define  B67_RXB_BE_TA_NONE		0xFFFF
#define  B67_RXB_BE_TA_ENTRY		0x00FF
#define B67_RXB_MAC_STATUS		20	/* Inferred: B43_RX_MAC_* */
/*
 * The entry of the key: of 64 and 70 bit 11 was seen set, as of 62 and below
 * clear [M]. Bits 14:12 were 0 then and stay out of it.
 */
#define  B67_RX_MAC_KEYIDX		0x00000FE0
#define  B67_RX_MAC_DECERR		0x00000010	/* Decrypt error */
#define  B67_RX_MAC_DEC			0x00000008	/* Decryption attempted */
#define  B67_RX_MAC_FCSERR		0x00000001	/* FCS error */
#define B67_RXB_CHANSPEC		24
#define B67_RXB_BE_SIGNAL		27	/* 802.11be: in dBm, signed [L] */
#define B67_RXB_TSF			30	/* Low 32 bits, 2-byte aligned */
#define B67_RXB_REF			34	/* 802.11be: the number of the PPDU */
#define B67_RXB_RXS			34	/* Its entry, and the entry's lap */
#define  B67_RXB_RXS_ENTRY		0x07FF
#define  B67_RXB_RXS_LAP		0x0800
#define B67_RXB_MARK			36	/* Never written by the engine */
#define B67_RXB_PAD			2	/* Before the PHY area, if any */

/* A buffer's frame status, as b67_rx_frame() reads it once */
struct b67_rxb {
	u32 status;			/* B67_RXB_STATUS */
	u16 flags;			/* B67_RXB_FLAGS */
	u16 len;			/* B67_RXB_LEN */
};
#define B67_MPDU_MIN			14	/* An ACK with its FCS */
/*
 * An MPDU of several buffers taken whole: as long as the longest that b67
 * announces it receives (b67_ht_cap() and b67_vht_cap() in main.c), an HT
 * A-MSDU of 7935 bytes with the longest header, a 256-bit cipher's header and
 * MIC and the FCS, which is longer than VHT's 7991. Full buffers hold it in
 * 4; of 8 at most, the MSDUs that its A-MSDUs have at most (b67_ext_capa), if
 * the core put each in a buffer. Those of further descriptors are not
 * counted: in one buffer and those, it takes 4 too (b67_rx_descs_ok()).
 */
#define B67_RX_MPDU_MAX			(IEEE80211_MAX_MPDU_LEN_HT_7935 + \
					 sizeof(struct ieee80211_qos_hdr_4addr) + \
					 IEEE80211_HT_CTL_LEN + \
					 IEEE80211_CCMP_256_HDR_LEN + \
					 IEEE80211_CCMP_256_MIC_LEN + FCS_LEN)
#define B67_RX_CHAIN_BUFS		8
/* What is before an A-MSDU's first subframe at most (b67_rx_amsdu_hdr()) */
#define B67_RX_AMSDU_HDR		(sizeof(struct ieee80211_qos_hdr_4addr) + \
					 IEEE80211_HT_CTL_LEN + \
					 IEEE80211_CCMP_HDR_LEN)
/*
 * The RX frame length limit, of SHM 0x20 and D11 0x41c: B67_RX_MPDU_MAX's
 * length from +40, with the pad and the PHY area. [M] The MAC acknowledges an
 * MPDU over the limit in an A-MPDU and cuts it there, of a length of the
 * limit and 8 from +40, and does not acknowledge one alone; [I] what it
 * counts is the MPDU and up to 10 bytes. So whatever it counts of those 16,
 * the longest MPDU that b67 takes is within it. Stock writes 1784, and never
 * more: this one rests on the hardware result alone.
 */
#define B67_MAXRXFRMLEN			((unsigned int)(B67_RXB_PAD + \
							B67_PHY_LEN + \
							B67_RX_MPDU_MAX))
#define B67_MMIO_RX_MAXLEN		0x041C	/* With SHM 0x20 */
/* What is logged from +40 of a frame of DSCRCNT not 0: pad, PHY area, header */
#define B67_RX_DESCS_LOG		(B67_RXB_PAD + B67_PHY_LEN + 32)

/* The RX-status engine of the M2M DMA core */
#define B67_RXS_CTL			0x900
#define  B67_RXS_CTL_EN			0x00000001
#define B67_RXS_CONFIG			0x904
#define  B67_RXS_CONFIG_STOCK		0x28000001	/* Bits 31:24: stride in words */
#define B67_RXS_RING_LO			0x910
#define B67_RXS_RING_HI			0x914
#define B67_RXS_RING_SIZE		0x918		/* Entries */
#define B67_RXS_WRITE			0x91C
#define B67_RXS_READ			0x920
#define B67_RXS_UNK_924			0x924
#define  B67_RXS_UNK_924_STOCK		0x00000012
#define B67_RXS_SRC_LO			0x928
#define B67_RXS_SRC_HI			0x92C
#define  B67_RXS_SRC			(B67_M2M_D11_SP1 + 0xD9000)
#define B67_RXS_ENTRIES			2048
#define B67_RXS_ENTRY_SIZE		160
/* An entry, where its use is known */
#define B67_RXSE_TAG			2
#define B67_RXSE_PHYS			8	/* The PHY status, as FIFO 2's */
#define  B67_RXSE_TAG_LAP		0x8000
#define  B67_RXSE_TAG_HIGH		0x7F00	/* Index bits 10:4 */
#define  B67_RXSE_TAG_LOW		0x00FF	/* Index bits 7:0 */
/* Of a PHY status */
#define B67_PHYS_PPDU			2	/* Inferred: the PPDU format */
#define  B67_PHYS_PPDU_FORMAT		0x0007
#define B67_PHYS_SIGNAL			6	/* Inferred: a signed byte a chain */
#define  B67_PHYS_NO_CHAIN		(-128)	/* At +8 and +9 */
#define B67_RX_CHAINS			2
/* 320 KiB, in a block aligned to its size */
#define B67_RXS_ALLOC			SZ_512K

/*
 * Of b67_rx_crc_mode(): how an MPDU that the MAC did not decrypt is checked.
 * [M, spec side] Without KEEP_BAD the MAC drops a frame of a bad FCS itself:
 * 0 reached the host, against 49 with it. Stock never sets KEEP_BAD, nor
 * does b67 but for the monitor's runs.
 */
enum b67_rx_crc {
	B67_RXC_NONE,			/* Not hashed: good */
	B67_RXC_SAMPLE,			/* Of ax_rx_crc_sample: counted, kept */
	B67_RXC_ALL,			/* Of KEEP_BAD, or a chain: the CRC decides */
};

/* What is logged of frames of several buffers */
enum b67_rx_multi_log {
	B67_RXM_TAKEN,			/* Taken whole */
	B67_RXM_DROP,			/* Received as a chain, not taken */
	B67_RXM_DESCS,			/* Of DSCRCNT not 0, not taken */
	B67_RXM_MARKS,			/* Of marks not known */
	B67_RXM_DESCS_TAKEN,		/* With further descriptors, taken */
	B67_RXM_DESCS_FCS,		/* With them, bad by the CRC */
	B67_RXM_LOGS
};

/* Of the protected frames */
struct b67_rx_dec {
	unsigned int ok;
	unsigned int algos[B67_KEYW_ALGOS];	/* Of those, by the key's */
	unsigned int no_key;
	unsigned int no_key_entry;	/* The last one's */
	unsigned int errs;
	unsigned int none;		/* Not decrypted */
};

/* Since the set-up */
struct b67_rx_stats {
	unsigned int episodes;
	unsigned int frames;
	unsigned int types[4];		/* By 802.11 frame type */
	unsigned int ppdus[B67_PPDUS];
	/* Of HE SU: by NL80211_RATE_INFO_HE_GI_*, with STBC, with DCM */
	unsigned int he_gi[NL80211_RATE_INFO_HE_GI_3_2 + 1];
	unsigned int he_stbc;
	unsigned int he_dcm;
	unsigned int bad_fcs;
	unsigned int fcs_diff[2];	/* By the CRC, MAC disagrees */
	/* Of B67_RXC_NONE and B67_RXC_SAMPLE */
	unsigned int fcs_unchecked;	/* Taken with the MAC's FCS bit set */
	unsigned int crc_sampled;
	unsigned int crc_sample_bad;	/* Of those, bad by the CRC: kept */
	struct b67_rx_dec dec;
	struct b67_rx_dec dec_mgmt;
	unsigned int no_entry;		/* Its RX-status entry not there */
	unsigned int entry_waits;	/* Left in the ring for it (episodes) */
	unsigned int same_entry;	/* As the frame before */
	unsigned int empty;		/* Consumed with no frame status */
	unsigned int overflow;
	unsigned int multi;		/* Of more than one buffer */
	unsigned int bad_len;
	unsigned int bad_chan;
	unsigned int no_skb;
	unsigned int taken;		/* Buffers handed up, and replaced */
	unsigned int copied;		/* Frames and subframes copied out */
	/* A-MSDUs of a buffer a subframe; not taken, by why */
	unsigned int amsdus;
	unsigned int subframes;		/* Of those */
	unsigned int amsdus_plain;	/* As an MPDU a subframe */
	unsigned int amsdu_cut;		/* Ended before the last buffer */
	unsigned int amsdu_order;	/* A buffer not the next of one */
	unsigned int amsdu_layout;	/* Not as known */
	unsigned int amsdu_errs;	/* For the MAC, or by the CRC */
	/*
	 * MPDUs of several buffers taken whole; not taken, by why, which multi
	 * or, for an A-MSDU's buffers, amsdu_layout counts too
	 */
	unsigned int chains;
	unsigned int chain_bufs;	/* Of those */
	unsigned int chain_cut;		/* Ended before the last buffer */
	unsigned int chain_marks;	/* Buffers not as F, M and L, or short */
	unsigned int chain_long;	/* Over B67_RX_MPDU_MAX or the buffers */
	unsigned int chain_fcs;		/* Bad by the CRC */
	unsigned int chain_dec;		/* Decrypted by the core */
	/* Of those, with a buffer of DSCRCNT not 0: taken; bad by the CRC */
	unsigned int descs_taken;
	unsigned int descs_fcs;
	unsigned int multi_descs;	/* Not taken, of DSCRCNT not 0 */
	/*
	 * Frame status words found 0 at first: the buffers that waited, the
	 * waits in all and the longest, in microseconds, and those still 0
	 * after B67_RXB_STATUS_US; the polls that stopped at one
	 */
	unsigned int status_waits;
	unsigned int status_us;
	unsigned int status_us_max;
	unsigned int status_unwritten;
	unsigned int status_stops;
	unsigned int over;		/* Over B67_MAXRXFRMLEN from +40: lost */
	unsigned int entries;
	unsigned int episode_max;	/* Frames of one */
	unsigned int filled_max;	/* Buffers, of those posted, at one */
	/* PPDUs by their MPDUs: the frames of one entry, one a PPDU (inferred) */
	unsigned int sizes[B67_SIZES];
	u32 fifo0_seen;
	u32 m2m_seen;
	unsigned int underflows;	/* RX interrupts with FIFO 0's I_RU */
};

/* Of ax_rx_times, since the set-up: written by the one context that receives */
struct b67_rx_times {
	struct u64_stats_sync sync;
	u64_stats_t ns[B67_RXT_PARTS];
	u64_stats_t n[B67_RXT_PARTS];
};

/*
 * A posted buffer, an skb's data, which the engine writes with the frame
 * status word last. Of it the CPU reads the first @synced bytes only, which
 * it has synced, and owns until they are given back.
 */
struct b67_rx_buf {
	struct sk_buff *skb;
	dma_addr_t dma;
	unsigned int synced;
	bool fresh;			/* Mapped, its status word 0 */
};

/* A receive FIFO: how its ring and its buffers are */
struct b67_rx_fifo {
	u8 nr;
	u16 slots;
	u16 posted;
	u16 buf_size;
	u16 offset;			/* Of the pad and the PHY area */
	u32 ring_alloc;			/* Of the ring, with its alignment */
	u32 ctl;
	u16 limit;			/* Of a frame's length from there on */
	bool phys;			/* The PHY status follows the header */
};

static const struct b67_rx_fifo b67_rx_ax = {
	.slots		= B67_RX_SLOTS,
	.posted		= B67_RX_POSTED,
	.buf_size	= B67_RX_BUF_SIZE,
	.offset		= B67_RX_HDR,
	.ring_alloc	= B67_RX_RING_ALLOC,
	.ctl		= B67_RCV0_CTL,
	.limit		= B67_MAXRXFRMLEN,
};

static const struct b67_rx_fifo b67_rx_be = {
	.slots		= B67_RX_BE_SLOTS,
	.posted		= B67_RX_BE_POSTED,
	.buf_size	= B67_RX_BE_BUF_SIZE,
	.offset		= B67_RX_HDR,
	.ring_alloc	= SZ_64K,
	.ctl		= B67_RX_BE_CTL,
	.limit		= B67_RX_BE_LIMIT,
};

static const struct b67_rx_fifo b67_rx_be_mgmt = {
	.nr		= B67_RX_BE_MGMT_FIFO,
	.slots		= B67_RX_BE_MGMT_SLOTS,
	.posted		= B67_RX_BE_MGMT_POSTED,
	.buf_size	= B67_RX_BE_BUF_SIZE,
	.offset		= B67_RX_BE_MGMT_OFFSET,
	.ring_alloc	= SZ_4K,
	.ctl		= B67_RX_BE_MGMT_CTL,
	.limit		= B67_RX_BE_MGMT_LIMIT,
	.phys		= true,
};

struct b67_rx {
	struct b67_wl *wl;
	struct device *cdev;
	struct device *dma_dev;
	struct bcmn_device *m2m;	/* That raises the RX status interrupt */
	enum nl80211_band band;
	const struct b67_rx_fifo *fifo;
	struct b67_rx *mgmt;		/* FIFO 2's, of FIFO 0's; else NULL */

	struct b67_dmadesc64 *ring;
	dma_addr_t ring_dma;
	struct b67_rx_buf *bufs;
	void *rxs;
	dma_addr_t rxs_dma;

	bool m2m_up;
	bool rcv0_on;
	bool rxs_on;

	u16 *slot_buf;			/* Buffer posted in each slot */
	unsigned int cd;		/* Next slot the engine fills */
	/*
	 * For b67_rx_passed(), in jiffies: a look at the ring, the buffers of
	 * then that are still to be taken, and the last look of which mac80211
	 * has all frames
	 */
	unsigned long look_at;
	unsigned int look_left;
	unsigned long handed_at;
	bool status_wait;		/* For the status word of cd's buffer */
	u64 status_at;			/* Since, in ns */
	unsigned int rxs_read;		/* Next RX-status entry */
	unsigned int rxs_wr;		/* Next one the engine writes */
	unsigned int skip;		/* Slots left of a frame not taken */
	unsigned int lost;		/* Those that may be, of how many not known */
	u32 mark;			/* In a posted buffer: b67_rx_begins() */
	int last_entry;			/* Of the frame before */
	const u8 *phys;			/* Its, or NULL: it was not there */
	s8 signal[B67_RX_CHAINS];	/* Its, as b67_rx_signal() has it */
	unsigned int run;		/* Frames of it so far */
	u32 ampdu_ref;			/* Radiotap's, one an entry */
	/*
	 * The A-MSDU being received: its subframes so far, each with the
	 * header of its first buffer before it
	 */
	struct sk_buff_head amsdu;
	u8 amsdu_phy[B67_PHY_LEN];	/* Of the first buffer, also of a chain */
	unsigned int amsdu_hdr;		/* 802.11 and CCMP header */
	unsigned int amsdu_len;		/* On the air so far */
	u32 amsdu_crc;			/* Of those bytes, if checked */
	u32 amsdu_fcs;
	enum b67_rx_crc amsdu_check;	/* If not protected */
	bool rest;			/* Buffers of an MPDU not taken follow */
	/*
	 * An MPDU of several buffers being received whole, a chain: its bytes
	 * so far from the 802.11 header on, in B67_RX_MPDU_MAX; its buffers so
	 * far, 0 if none; whether they are of an A-MSDU; for the log the RX
	 * header of its first buffer
	 */
	u8 *chain;
	unsigned int chain_len;
	unsigned int chain_n;
	bool chain_amsdu;
	u8 chain_first[B67_RX_HDR];
	/*
	 * Of its buffers of DSCRCNT not 0: the further descriptors so far; the
	 * bytes and buffers of those still to come, after its own at @cont_at;
	 * whether it ends with them, and its RX header
	 */
	unsigned int chain_descs;
	unsigned int cont;
	unsigned int cont_bufs;
	unsigned int cont_at;
	bool cont_last;
	u8 cont_hdr[B67_RX_HDR];
	unsigned int descs_left;	/* Buffers of a DSCRCNT frame to log */
	u8 multi_logged[B67_RXM_LOGS];	/* Of several buffers, by kind */
	/* PHY areas logged, by the entry's PPDU format, and with no entry */
	u8 logged[B67_PHYS_PPDU_FORMAT + 2];
	/*
	 * Whether bad frames may reach the host (b67_rx_keep_bad()); the MPDUs
	 * since the last sampled CRC; the check of the MPDU last decided
	 */
	bool keep_bad;
	unsigned int crc_count;
	enum b67_rx_crc crc_last;
	struct b67_rx_stats stats;
	struct b67_rx_times times;
	/* The RX-status write index was outside its ring, since the up */
	bool rxs_bad;
	/* The status was outside the ring at the last look; since when */
	bool bad;
	unsigned long bad_since;
	unsigned int bad_looks;		/* Since the up */
	/*
	 * Of the 802.11be cores' data FIFO: the mean signal of the data MPDUs
	 * of each station's slot, in 1/16 dBm, 0 without one
	 */
	s16 sta_signal[B67_STAS];
};

static u16 b67_rx_reg(const struct b67_rx *rx, u16 reg)
{
	return B67_MMIO_DMA64_BASE0 + rx->fifo->nr * B67_RX_FIFO_REGS + reg;
}

static u16 b67_rx_irq_reg(const struct b67_rx *rx, u16 reg)
{
	return reg + rx->fifo->nr * B67_RX_FIFO_IRQ;
}

/*
 * A slot as the engine has it, in its index and its status: the low 16 bits of
 * the descriptor's address, or on the 802.11be cores of that by 16 [T wl1
 * #259826, wl0 #1975779]. The ring is not over the end of those.
 */
static u32 b67_rx_index(const struct b67_rx *rx, unsigned int slot)
{
	u32 base = lower_32_bits(rx->ring_dma);

	if (rx->wl->chip->be)
		return (u16)(base / sizeof(*rx->ring) + slot);
	return base + slot * sizeof(*rx->ring);
}

/* The slot of a status, for the check that it is in the ring */
static unsigned int b67_rx_status_slot(const struct b67_rx *rx, u32 status)
{
	u16 cd = FIELD_GET(B67_RXSTAT_CD, status);

	if (rx->wl->chip->be)
		return (u16)(cd - b67_rx_index(rx, 0));
	return cd / sizeof(*rx->ring);
}

/* What a buffer holds from its pad or PHY area on */
static unsigned int b67_rx_room(const struct b67_rx *rx)
{
	return rx->fifo->buf_size - rx->fifo->offset;
}

/* The first @len bytes of @b, for the CPU */
static void b67_rx_read(struct b67_rx *rx, struct b67_rx_buf *b,
			unsigned int len)
{
	if (len <= b->synced)
		return;
	dma_sync_single_range_for_cpu(rx->dma_dev, b->dma, b->synced,
				      len - b->synced, DMA_BIDIRECTIONAL);
	b->synced = len;
}

/* What the CPU synced of @b back to the engine, with what it wrote */
static void b67_rx_give(struct b67_rx *rx, struct b67_rx_buf *b)
{
	if (!b->synced)
		return;
	dma_sync_single_for_device(rx->dma_dev, b->dma, b->synced,
				   DMA_BIDIRECTIONAL);
	b->synced = 0;
}

/*
 * What a buffer has when it is posted: the frame status word 0, as the engine
 * writes it last, and the mark of b67_rx_begins() at +36 and +40
 */
static void b67_rx_mark(const struct b67_rx *rx, u8 *buf)
{
	put_unaligned_le32(0, buf + B67_RXB_STATUS);
	put_unaligned_le32(rx->mark, buf + B67_RXB_MARK);
	put_unaligned_le32(rx->mark, buf + B67_RX_HDR);
}

/*
 * A new buffer, marked before the map, which for both directions writes that
 * back from the cache; one for the device alone may drop it. The room after
 * the buffer is for an A-MSDU subframe's FCS. Leaves @b as it was on an error.
 */
static int b67_rx_map(struct b67_rx *rx, struct b67_rx_buf *b,
		      gfp_t gfp)
{
	struct sk_buff *skb;
	dma_addr_t dma;

	skb = __netdev_alloc_skb(NULL, rx->fifo->buf_size + FCS_LEN, gfp);
	if (!skb)
		return -ENOMEM;
	b67_rx_mark(rx, skb->data);
	dma = dma_map_single(rx->dma_dev, skb->data, rx->fifo->buf_size,
			     DMA_BIDIRECTIONAL);
	if (dma_mapping_error(rx->dma_dev, dma)) {
		kfree_skb(skb);
		return -ENOMEM;
	}
	b->skb = skb;
	b->dma = dma;
	b->synced = 0;
	b->fresh = true;
	return 0;
}

/* What was synced is what the CPU reads of it */
static void b67_rx_unmap(struct b67_rx *rx, struct b67_rx_buf *b)
{
	dma_unmap_single_attrs(rx->dma_dev, b->dma, rx->fifo->buf_size,
			       DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
	b->skb = NULL;
}

/*
 * With the engine stopped, or the core in reset: the buffers, and the A-MSDU
 * being received, back to memory; and a chain being received is no more
 */
void b67_rx_release(struct b67_rx *rx)
{
	struct sk_buff *skb;
	unsigned int i;

	if (!rx)
		return;
	b67_rx_release(rx->mgmt);
	__skb_queue_purge(&rx->amsdu);
	rx->chain_n = 0;
	rx->cont_bufs = 0;
	for (i = 0; i < rx->fifo->posted; i++) {
		skb = rx->bufs[i].skb;
		if (!skb)
			continue;
		b67_rx_unmap(rx, &rx->bufs[i]);
		kfree_skb(skb);
	}
}

/*
 * A new buffer is marked; one that comes back is now, and written back with
 * all that was synced. The rest of its RX header is of the frame before.
 */
static void b67_rx_post(struct b67_rx *rx, unsigned int slot,
			unsigned int buf)
{
	struct b67_dmadesc64 *desc = &rx->ring[slot];
	struct b67_rx_buf *b = &rx->bufs[buf];
	u32 ctl0 = B67_DMA64_DCTL0_FRAMESTART;

	if (!b->fresh) {
		b67_rx_read(rx, b, B67_RX_HDR + sizeof(__le32));
		b67_rx_mark(rx, b->skb->data);
		b67_rx_give(rx, b);
	}
	b->fresh = false;
	rx->slot_buf[slot] = buf;
	if (slot == rx->fifo->slots - 1)
		ctl0 |= B67_DMA64_DCTL0_DTABLEEND;
	b67_dma_desc_fill(desc, ctl0,
			  FIELD_PREP(B67_DMA64_DCTL1_BYTECNT,
				     rx->fifo->buf_size),
			  lower_32_bits(b->dma));
}

/*
 * An skb of the @len bytes at @off of @b, with @head bytes of room before
 * them: a copy, or for more than B67_RX_COPYBREAK bytes the buffer itself,
 * which a new one replaces. NULL without memory, with @b as it was.
 */
static struct sk_buff *b67_rx_take(struct b67_rx *rx,
				   struct b67_rx_buf *b,
				   unsigned int off, unsigned int len,
				   unsigned int head)
{
	struct b67_rx_buf old = *b;
	struct sk_buff *skb;

	if (len <= B67_RX_COPYBREAK) {
		skb = dev_alloc_skb(head + len + FCS_LEN);
		if (!skb)
			return NULL;
		skb_reserve(skb, head);
		skb_put_data(skb, b->skb->data + off, len);
		rx->stats.copied++;
		return skb;
	}
	/* The skb's room before the buffer and the RX header are @head's */
	BUILD_BUG_ON(NET_SKB_PAD + B67_RX_HDR <
		     sizeof(struct b67_rtap) + B67_RX_AMSDU_HDR);
	if (b67_rx_map(rx, b, GFP_ATOMIC))
		return NULL;
	skb = old.skb;
	b67_rx_unmap(rx, &old);
	skb_reserve(skb, off);
	skb_put(skb, len);
	rx->stats.taken++;
	return skb;
}

/* A FIFO's part, with the memory of its ring */
static struct b67_rx *b67_rx_fifo_alloc(struct b67_wl *wl,
					enum nl80211_band band,
					const struct b67_rx_fifo *fifo)
{
	struct b67_rx *rx;

	rx = kzalloc(sizeof(*rx), GFP_KERNEL);
	if (!rx)
		return ERR_PTR(-ENOMEM);
	__skb_queue_head_init(&rx->amsdu);
	u64_stats_init(&rx->times.sync);
	rx->wl = wl;
	rx->cdev = &wl->core->dev;
	rx->dma_dev = wl->core->dma_dev;
	rx->band = band;
	rx->fifo = fifo;
	rx->mark = get_random_u32();
	rx->chain = kmalloc(B67_RX_MPDU_MAX, GFP_KERNEL);
	rx->bufs = kcalloc(fifo->posted, sizeof(*rx->bufs), GFP_KERNEL);
	rx->slot_buf = kcalloc(fifo->slots, sizeof(*rx->slot_buf), GFP_KERNEL);
	if (rx->chain && rx->bufs && rx->slot_buf)
		return rx;
	b67_rx_free(rx);
	return ERR_PTR(-ENOMEM);
}

static int b67_rx_ring_alloc(struct b67_rx *rx)
{
	u32 size = rx->fifo->ring_alloc;

	rx->ring = dma_alloc_coherent(rx->dma_dev, size, &rx->ring_dma,
				      GFP_KERNEL);
	if (!rx->ring)
		return -ENOMEM;
	if (IS_ALIGNED(rx->ring_dma, size))
		return 0;
	dev_err(rx->cdev, "RX ring at %pad: not aligned\n", &rx->ring_dma);
	return -EINVAL;
}

/* The 802.11be cores': FIFO 0's and FIFO 2's, and the status rings */
static struct b67_rx *b67_rx_be_alloc(struct b67_wl *wl,
				      enum nl80211_band band)
{
	struct bcmn_device *m2m;
	struct b67_rx *rx, *mgmt;
	int err;

	rx = b67_rx_fifo_alloc(wl, band, &b67_rx_be);
	if (IS_ERR(rx))
		return rx;
	err = dma_set_mask_and_coherent(rx->dma_dev, DMA_BIT_MASK(32));
	if (err) {
		dev_err(rx->cdev, "no 32-bit DMA\n");
		goto err_free;
	}
	mgmt = b67_rx_fifo_alloc(wl, band, &b67_rx_be_mgmt);
	if (IS_ERR(mgmt)) {
		err = PTR_ERR(mgmt);
		goto err_free;
	}
	rx->mgmt = mgmt;
	m2m = b67_hwa_alloc(wl);
	if (IS_ERR(m2m)) {
		err = PTR_ERR(m2m);
		goto err_free;
	}
	rx->m2m = m2m;
	err = b67_rx_ring_alloc(rx) ?: b67_rx_ring_alloc(mgmt);
	if (err)
		goto err_free;
	return rx;

err_free:
	b67_rx_free(rx);
	return ERR_PTR(err);
}

struct b67_rx *b67_rx_alloc(struct b67_wl *wl,
			    enum nl80211_band band)
{
	struct bcmn_device *core = wl->core;
	struct device *cdev = &wl->core->dev;
	struct b67_rx *rx;
	int err;

	if (wl->chip->be)
		return b67_rx_be_alloc(wl, band);
	rx = b67_rx_fifo_alloc(wl, band, &b67_rx_ax);
	if (IS_ERR(rx))
		return rx;
	rx->m2m = bcmn_find_core(core->bus, BCMN_CORE_M2MDMA);
	if (!rx->m2m) {
		dev_err(cdev, "no M2M DMA core\n");
		err = -ENODEV;
		goto err_free;
	}
	err = dma_set_mask_and_coherent(rx->dma_dev, DMA_BIT_MASK(32));
	if (err) {
		dev_err(cdev, "no 32-bit DMA\n");
		goto err_free;
	}

	err = b67_rx_ring_alloc(rx);
	if (err)
		goto err_free;
	rx->rxs = dma_alloc_coherent(rx->dma_dev, B67_RXS_ALLOC,
				     &rx->rxs_dma, GFP_KERNEL);
	if (!rx->rxs) {
		err = -ENOMEM;
		goto err_free;
	}
	if (!IS_ALIGNED(rx->rxs_dma, B67_RXS_ALLOC)) {
		dev_err(cdev, "RX status ring at %pad: not aligned\n",
			&rx->rxs_dma);
		err = -EINVAL;
		goto err_free;
	}
	return rx;

err_free:
	b67_rx_free(rx);
	return ERR_PTR(err);
}

/*
 * Puts the M2M core back in reset first, so nothing writes the memory. RCV0's
 * buffers are kept if it was not stopped.
 */
void b67_rx_free(struct b67_rx *rx)
{
	if (!rx)
		return;
	b67_rx_status_stop(rx);
	if (rx->rcv0_on)
		dev_err(rx->cdev, "RCV%u was not stopped\n", rx->fifo->nr);
	else if (rx->bufs)
		b67_rx_release(rx);
	if (rx->m2m_up) {
		bcmn_core_disable(rx->m2m, 0);
		dev_info(rx->cdev, "M2M DMA back in reset: ioctl 0x%08x, resetctrl 0x%08x\n",
			 bcmn_aread32(rx->m2m, BCMN_IOCTL),
			 bcmn_aread32(rx->m2m, BCMN_RESET_CTL));
	}

	if (rx->mgmt) {
		b67_rx_free(rx->mgmt);
		b67_hwa_free(rx->wl);
	}
	if (rx->rxs)
		dma_free_coherent(rx->dma_dev, B67_RXS_ALLOC, rx->rxs,
				  rx->rxs_dma);
	if (rx->ring)
		dma_free_coherent(rx->dma_dev, rx->fifo->ring_alloc, rx->ring,
				  rx->ring_dma);
	__skb_queue_purge(&rx->amsdu);
	kfree(rx->slot_buf);
	kfree(rx->bufs);
	kfree(rx->chain);
	kfree(rx);
}

static int b67_rx_m2m_up(struct b67_rx *rx)
{
	struct bcmn_device *m2m = rx->m2m;
	u32 ioctl, resetctrl, caps, ch3;
	int err;

	ioctl = bcmn_aread32(m2m, BCMN_IOCTL);
	resetctrl = bcmn_aread32(m2m, BCMN_RESET_CTL);
	if (rx->wl->bfgap)
		b67_bfgap_m2m(rx->wl, m2m, false);
	err = bcmn_core_reset(m2m, 0, 0);
	if (rx->wl->bfgap)
		b67_bfgap_m2m(rx->wl, m2m, true);
	rx->m2m_up = true;
	if (err)
		return err;
	if (!bcmn_core_is_enabled(m2m)) {
		dev_err(rx->cdev, "M2M DMA not clocked: ioctl 0x%08x, resetctrl 0x%08x\n",
			bcmn_aread32(m2m, BCMN_IOCTL),
			bcmn_aread32(m2m, BCMN_RESET_CTL));
		return -EIO;
	}
	caps = bcmn_read32(m2m, B67_M2M_CAPS);
	dev_info(rx->cdev, "M2M DMA out of reset (was ioctl 0x%08x, resetctrl 0x%08x): caps 0x%08x\n",
		 ioctl, resetctrl, caps);
	if (caps != B67_M2M_CAPS_BCM6755) {
		dev_err(rx->cdev, "M2M DMA caps: not 0x%08x\n",
			B67_M2M_CAPS_BCM6755);
		return -ENODEV;
	}

	/*
	 * Under the stock driver channels 2 and 3 have 64-byte bursts, which
	 * the reset clears, and channel 2 is on from the attach.
	 */
	ch3 = bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL);
	bcmn_write32(m2m, B67_M2M_CH2_INTMASK, 0);
	bcmn_set32(m2m, B67_M2M_CH2 + B67_DMA64_TXCTL,
		   B67_M2M_BURST_64 | B67_DMA64_TXENABLE);
	bcmn_set32(m2m, B67_M2M_CH2 + B67_DMA64_RXCTL,
		   B67_M2M_BURST_64 | B67_DMA64_RXENABLE);
	bcmn_set32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL,
		   B67_M2M_BURST_64);
	bcmn_set32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL,
		   B67_M2M_BURST_64);
	dev_info(rx->cdev, "M2M channels with 64-byte bursts (channel 3 control was 0x%08x): channel 2 control 0x%08x / 0x%08x, channel 3 0x%08x / 0x%08x\n",
		 ch3, bcmn_read32(m2m, B67_M2M_CH2 + B67_DMA64_TXCTL),
		 bcmn_read32(m2m, B67_M2M_CH2 + B67_DMA64_RXCTL),
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL),
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL));
	return 0;
}

/* A FIFO's buffers, its state and its ring in memory, all posted ones in it */
static int b67_rx_fifo_fill(struct b67_rx *rx)
{
	const struct b67_rx_fifo *fifo = rx->fifo;
	unsigned int i;
	int err;

	for (i = 0; i < fifo->posted; i++) {
		err = b67_rx_map(rx, &rx->bufs[i], GFP_KERNEL);
		if (err) {
			dev_err(rx->cdev, "%u of %u RX buffers\n", i,
				fifo->posted);
			return err;
		}
	}

	memset(rx->ring, 0, fifo->slots * sizeof(*rx->ring));
	memset(&rx->stats, 0, sizeof(rx->stats));
	u64_stats_update_begin(&rx->times.sync);
	for (i = 0; i < B67_RXT_PARTS; i++) {
		u64_stats_set(&rx->times.ns[i], 0);
		u64_stats_set(&rx->times.n[i], 0);
	}
	u64_stats_update_end(&rx->times.sync);
	memset(rx->logged, 0, sizeof(rx->logged));
	memset(rx->multi_logged, 0, sizeof(rx->multi_logged));
	rx->cd = 0;
	rx->look_left = 0;
	rx->look_at = jiffies;
	WRITE_ONCE(rx->handed_at, rx->look_at);
	rx->status_wait = false;
	rx->skip = 0;
	rx->lost = 0;
	rx->descs_left = 0;
	rx->last_entry = -1;
	rx->run = 0;
	rx->rest = false;
	rx->rxs_bad = false;
	rx->bad = false;
	rx->bad_looks = 0;
	for (i = 0; i < fifo->posted; i++)
		b67_rx_post(rx, i, i);
	return 0;
}

static void b67_rx_fifo_start(struct b67_rx *rx)
{
	const struct b67_rx_fifo *fifo = rx->fifo;
	struct b67_wl *wl = rx->wl;
	u32 ctl = fifo->ctl, old;

	if (wl->chip->be && dev_is_dma_coherent(rx->dma_dev))
		ctl |= B67_DMA64_COHERENT;
	b67_write32(wl, B67_MMIO_INDQSEL, wl->chip->be ?
					  B67_INDQSEL_BE(fifo->nr) :
					  B67_INDQSEL_FIFO0);
	b67_write32(wl, b67_rx_reg(rx, B67_DMA64_RXRINGLO),
		    lower_32_bits(rx->ring_dma));
	b67_write32(wl, b67_rx_reg(rx, B67_DMA64_RXRINGHI), 0);
	old = b67_read32(wl, b67_rx_reg(rx, B67_DMA64_RXCTL));
	b67_write32(wl, b67_rx_reg(rx, B67_DMA64_RXCTL), ctl);
	rx->rcv0_on = true;
	b67_write32(wl, b67_rx_reg(rx, B67_DMA64_RXINDEX),
		    b67_rx_index(rx, fifo->posted));
	dev_info(rx->cdev, "RCV%u ring at %pad, %u of %u buffers posted: control 0x%08x (was 0x%08x), status 0x%08x\n",
		 fifo->nr, &rx->ring_dma, fifo->posted, fifo->slots,
		 b67_read32(wl, b67_rx_reg(rx, B67_DMA64_RXCTL)), old,
		 b67_read32(wl, b67_rx_reg(rx, B67_DMA64_RXSTATUS)));
}

/*
 * Before the queue tables' consumers: the M2M core out of reset, then RCV0
 * with new buffers posted. The core was reset, so the buffers of an earlier
 * set-up are not the engine's. The 802.11be cores' M2M cores come out of reset
 * with them (b67_be_core_up()); RCV2 follows RCV0, the limit of its frames
 * between them.
 */
int b67_rx_init(struct b67_rx *rx)
{
	int err = 0;

	if (!rx->wl->chip->be)
		err = b67_rx_m2m_up(rx);
	if (err)
		return err;
	b67_rx_release(rx);
	err = b67_rx_fifo_fill(rx);
	if (!err && rx->mgmt)
		err = b67_rx_fifo_fill(rx->mgmt);
	if (err) {
		b67_rx_release(rx);
		return err;
	}
	b67_rx_fifo_start(rx);
	if (rx->mgmt) {
		b67_shm_write16(rx->wl, B67_SHM_SHARED,
				B67_SHM_SH_RX_MGMT_LIMIT,
				rx->mgmt->fifo->limit);
		b67_rx_fifo_start(rx->mgmt);
	}
	return 0;
}

static void b67_rx_ch3(struct b67_rx *rx, bool on)
{
	u16 tx = B67_M2M_CH3 + B67_DMA64_TXCTL;
	u16 rcv = B67_M2M_CH3 + B67_DMA64_RXCTL;

	if (on) {
		bcmn_set32(rx->m2m, tx, B67_DMA64_TXENABLE);
		bcmn_set32(rx->m2m, rcv, B67_DMA64_RXENABLE);
	} else {
		bcmn_mask32(rx->m2m, tx, ~B67_DMA64_TXENABLE);
		bcmn_mask32(rx->m2m, rcv, ~B67_DMA64_RXENABLE);
	}
}

/*
 * Whether bad frames may reach the host: of KEEP_BAD, which the caller keeps
 * set from its first write on to the next up, as what the bit changes lasts
 * that long [M impl]. Read at each MPDU.
 */
void b67_rx_keep_bad(struct b67_rx *rx, bool on)
{
	WRITE_ONCE(rx->keep_bad, on);
	if (rx->mgmt)
		WRITE_ONCE(rx->mgmt->keep_bad, on);
}

/*
 * After the PHY's init, which writes stock's limit of 1784 at its place
 * (b67_phy_ax_mac_regs()), and before the MAC is enabled: B67_MAXRXFRMLEN.
 * A channel switch does not write it. Both are read back, to tell. That of the
 * 802.11be cores is stock's [T wl1 #330361-330364].
 */
void b67_rx_limit(struct b67_rx *rx)
{
	struct b67_wl *wl = rx->wl;

	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXRXFRMLEN,
			rx->fifo->limit);
	b67_write16(wl, B67_MMIO_RX_MAXLEN, rx->fifo->limit);
	dev_info(rx->cdev, "RX frame length limit %u, stock's %u: SHM 0x20 reads %u, D11 0x41c %u\n",
		 rx->fifo->limit, wl->chip->be ? B67_RX_BE_LIMIT : 1784,
		 b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXRXFRMLEN),
		 b67_read16(wl, B67_MMIO_RX_MAXLEN));
}

/*
 * After RCV0 and before the interrupts: the RX-status engine, with its
 * channel off while it is set up. On the 802.11be cores both status engines,
 * after the PHY's init (be_hwa.c).
 */
void b67_rx_status_init(struct b67_rx *rx)
{
	struct bcmn_device *m2m = rx->m2m;
	u32 ctl, config;

	if (!rx->rcv0_on)
		return;
	if (rx->wl->chip->be) {
		b67_hwa_init(rx->wl);
		rx->rxs_on = true;
		return;
	}

	/* Entries of an earlier set-up must not pass for new ones */
	memset(rx->rxs, 0, B67_RXS_ENTRIES * B67_RXS_ENTRY_SIZE);
	rx->rxs_read = 0;

	b67_rx_ch3(rx, false);
	ctl = bcmn_read32(m2m, B67_RXS_CTL);
	bcmn_write32(m2m, B67_RXS_CTL, ctl & ~B67_RXS_CTL_EN);
	bcmn_write32(m2m, B67_RXS_SRC_LO, B67_RXS_SRC);
	bcmn_write32(m2m, B67_RXS_SRC_HI, 0);
	bcmn_write32(m2m, B67_RXS_RING_LO, lower_32_bits(rx->rxs_dma));
	bcmn_write32(m2m, B67_RXS_RING_HI, 0);
	bcmn_write32(m2m, B67_RXS_UNK_924, B67_RXS_UNK_924_STOCK);
	bcmn_write32(m2m, B67_RXS_RING_SIZE, B67_RXS_ENTRIES);
	bcmn_write32(m2m, B67_RXS_READ, 0);
	bcmn_write32(m2m, B67_RXS_WRITE, 0);
	config = bcmn_read32(m2m, B67_RXS_CONFIG);
	bcmn_write32(m2m, B67_RXS_CONFIG, B67_RXS_CONFIG_STOCK);
	bcmn_set32(m2m, B67_RXS_CTL, B67_RXS_CTL_EN);
	bcmn_write32(m2m, B67_M2M_INTMASK, B67_M2M_INT_RXS);
	b67_rx_ch3(rx, true);
	rx->rxs_on = true;

	dev_info(rx->cdev, "RX-status engine on, ring at %pad: control 0x%08x (was 0x%08x), config 0x%08x (was 0x%08x), channel 3 control 0x%08x / 0x%08x\n",
		 &rx->rxs_dma, bcmn_read32(m2m, B67_RXS_CTL), ctl,
		 bcmn_read32(m2m, B67_RXS_CONFIG), config,
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL),
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL));
}

/* The time since @since, if it was taken, and @n of what it was for */
void b67_rx_time(struct b67_rx *rx, enum b67_rx_part part, u64 since,
		 unsigned int n)
{
	struct b67_rx_times *t = &rx->times;

	if (!since)
		return;
	u64_stats_update_begin(&t->sync);
	u64_stats_add(&t->ns[part], ktime_get_mono_fast_ns() - since);
	u64_stats_add(&t->n[part], n);
	u64_stats_update_end(&t->sync);
}

/* The RX-status entry @ref of a frame, or NULL if it is not there yet */
static const u8 *b67_rx_status_entry(struct b67_rx *rx, u16 ref)
{
	unsigned int i = FIELD_GET(B67_RXB_RXS_ENTRY, ref);
	const u8 *e = rx->rxs + i * B67_RXS_ENTRY_SIZE;
	u16 tag;

	tag = FIELD_PREP(B67_RXSE_TAG_LOW, i & B67_RXSE_TAG_LOW) |
	      FIELD_PREP(B67_RXSE_TAG_HIGH, i >> 4) |
	      (ref & B67_RXB_RXS_LAP ? B67_RXSE_TAG_LAP : 0);
	if (get_unaligned_le16(e + B67_RXSE_TAG) != tag)
		return NULL;
	dma_rmb();
	return e;
}

/*
 * The signal of each chain in dBm, a signed byte at +6 and +7 of the PHY
 * status: inferred, as is the order of the chains (monitor.md 4.5 [I], m2m.md
 * 4). Of an HE TB PPDU it is one value for all its users, the stronger one's
 * [I] (ofdma-ul.md 10.4). -128 marks the chains that are not there at +8 and
 * +9 ([M] value, [I] meaning): a chain of it here is not given either. The
 * signal of the PPDU itself is not known [U]; it is the strongest chain's, as
 * mac80211 takes one for the station.
 *
 * On the 802.11be cores the RX header @buf has the PPDU's: within 1 dB of the
 * strongest chain's in 1927 of 1930 frames [L]. So it has a signal without the
 * PHY status too.
 */
static void b67_rx_signal(const struct b67_rx *rx, const u8 *buf,
			  struct ieee80211_rx_status *st)
{
	bool be = rx->wl->chip->be;
	unsigned int i;
	s8 signal;

	if (!modparam_ax_rx_signal || (!rx->phys && !be)) {
		st->flag |= RX_FLAG_NO_SIGNAL_VAL;
		return;
	}
	st->signal = S8_MIN;
	for (i = 0; rx->phys && i < B67_RX_CHAINS; i++) {
		signal = rx->signal[i];
		if (signal == B67_PHYS_NO_CHAIN)
			continue;
		st->chain_signal[i] = signal;
		st->signal = max(st->signal, st->chain_signal[i]);
		st->chains |= BIT(i);
	}
	if (be)
		st->signal = (s8)buf[B67_RXB_BE_SIGNAL];
	else if (!st->chains)
		st->flag |= RX_FLAG_NO_SIGNAL_VAL;
}

/*
 * The signal of a data MPDU into its station's mean, 1/8 of each. A read and a
 * write that b67_rx_sta_forget() comes between leave a mean of the station
 * before, which the new one's frames soon move.
 */
static void b67_rx_sta_mean(struct b67_rx *rx, const u8 *buf, __le16 fc)
{
	int signal = (s8)buf[B67_RXB_BE_SIGNAL] * 16, mean;
	u16 ta = get_unaligned_le16(buf + B67_RXB_BE_TA);
	unsigned int slot = ta & B67_RXB_BE_TA_ENTRY;

	if (ta == B67_RXB_BE_TA_NONE || slot >= B67_STAS || signal >= 0 ||
	    !ieee80211_is_data(fc))
		return;
	mean = READ_ONCE(rx->sta_signal[slot]);
	WRITE_ONCE(rx->sta_signal[slot],
		   mean ? mean + (signal - mean) / 8 : signal);
}

/* The mean signal of the station of @slot in dBm; 0 if it has none yet */
int b67_rx_sta_signal(const struct b67_rx *rx, unsigned int slot)
{
	return READ_ONCE(rx->sta_signal[slot]) / 16;
}

/* Another station has @slot */
void b67_rx_sta_forget(struct b67_rx *rx, unsigned int slot)
{
	WRITE_ONCE(rx->sta_signal[slot], 0);
}

/*
 * The frequency of the chanspec of the RX header @buf; 0, counted, for one
 * that is not of the band or not valid
 */
static int b67_rx_freq(struct b67_rx *rx, const u8 *buf)
{
	u16 chanspec = get_unaligned_le16(buf + B67_RXB_CHANSPEC);
	unsigned int bw = FIELD_GET(B67_CHANSPEC_BW, chanspec);
	unsigned int sb = FIELD_GET(B67_CHANSPEC_SB, chanspec);
	unsigned int n;

	if ((chanspec & B67_CHANSPEC_BAND) !=
	    (rx->band == NL80211_BAND_2GHZ ? B67_CHANSPEC_BAND_2G :
					     B67_CHANSPEC_BAND_5G) ||
	    bw < B67_CHANSPEC_BW_20 || bw > B67_CHANSPEC_BW_160)
		goto bad;
	n = 1 << (bw - B67_CHANSPEC_BW_20);
	if (sb >= n)
		goto bad;
	return ieee80211_channel_to_frequency(FIELD_GET(B67_CHANSPEC_CHAN,
							chanspec) -
					      2 * (n - 1) + 4 * sb, rx->band);

bad:
	rx->stats.bad_chan++;
	return 0;
}

static bool b67_rx_crc_ok(const u8 *mpdu, unsigned int len)
{
	len -= FCS_LEN;
	return (crc32_le(~0, mpdu, len) ^ ~0) ==
	       get_unaligned_le32(mpdu + len);
}

/*
 * Whether an MPDU that the MAC did not decrypt is hashed, but a chain, which
 * always is (b67_rx_chain_end()): every one while bad frames may reach the
 * host, else 1 in ax_rx_crc_sample
 */
static enum b67_rx_crc b67_rx_crc_mode(struct b67_rx *rx)
{
	unsigned int n;

	if (READ_ONCE(rx->keep_bad))
		return B67_RXC_ALL;
	n = READ_ONCE(modparam_ax_rx_crc_sample);
	if (!n || ++rx->crc_count < n)
		return B67_RXC_NONE;
	rx->crc_count = 0;
	return B67_RXC_SAMPLE;
}

/*
 * The FCS of an MPDU that the MAC did not decrypt, of @crc_ok where @mode had
 * it hashed. Of B67_RXC_ALL the CRC decides, and where the MAC's bit, which
 * is inferred, differs from it is counted. Otherwise the frame is taken: the
 * MAC dropped it if it was bad. A sampled one bad by the CRC is counted and
 * the first are told, to find host-side reads of a wrong length or of a
 * buffer not yet written (WIDE.md 7.1).
 */
static bool b67_rx_crc_verdict(struct b67_rx *rx, enum b67_rx_crc mode,
			       bool crc_ok, unsigned int len, u32 mac_status)
{
	bool mac_ok = !(mac_status & B67_RX_MAC_FCSERR);

	rx->crc_last = mode;
	if (mode == B67_RXC_ALL) {
		if (crc_ok != mac_ok)
			rx->stats.fcs_diff[crc_ok]++;
		return crc_ok;
	}
	if (mode == B67_RXC_SAMPLE) {
		rx->stats.crc_sampled++;
		if (!crc_ok &&
		    ++rx->stats.crc_sample_bad <= B67_RX_LOGGED)
			dev_info(rx->cdev, "RX MPDU of %u bytes, sampled, bad by the CRC, MAC status 0x%08x: taken\n",
				 len, mac_status);
	}
	if (!mac_ok)
		rx->stats.fcs_unchecked++;
	return true;
}

/*
 * A decrypted frame has the plaintext in the buffer and the FCS of what was on
 * the air, so that only the MAC tells. For the others it is
 * b67_rx_crc_verdict().
 */
static bool b67_rx_fcs_ok(struct b67_rx *rx, const u8 *mpdu,
			  unsigned int len, u32 mac_status)
{
	const struct ieee80211_hdr *hdr = (const struct ieee80211_hdr *)mpdu;
	enum b67_rx_crc mode;
	bool crc_ok = true;
	u64 t;

	if (mac_status & B67_RX_MAC_DEC &&
	    ieee80211_has_protected(hdr->frame_control))
		return !(mac_status & B67_RX_MAC_FCSERR);
	mode = b67_rx_crc_mode(rx);
	if (mode != B67_RXC_NONE) {
		t = b67_rx_clock();
		crc_ok = b67_rx_crc_ok(mpdu, len);
		b67_rx_time(rx, B67_RXT_CRC, t, 1);
	}
	return b67_rx_crc_verdict(rx, mode, crc_ok, len, mac_status);
}

static void b67_rx_log(struct b67_rx *rx, const u8 *buf,
		       const u8 *phy, enum b67_ppdu ppdu, bool fcs_ok,
		       const struct ieee80211_rx_status *st)
{
	u32 mac_status = get_unaligned_le32(buf + B67_RXB_MAC_STATUS);
	unsigned int format = B67_PHYS_PPDU_FORMAT + 1;
	bool crc = rx->crc_last == B67_RXC_ALL;

	/* Of a frame not decrypted; one taken unchecked counts its own */
	if (fcs_ok == !!(mac_status & B67_RX_MAC_FCSERR) &&
	    (crc ? rx->stats.fcs_diff[fcs_ok] : rx->stats.fcs_unchecked) <=
	    B67_RX_LOGGED)
		dev_info(rx->cdev, "FCS: %s, %s for the MAC: length %u, MAC status 0x%08x, PPDU %d, rate %u, NSS %u, header %*phN\n",
			 !crc ? "taken without KEEP_BAD" :
			 fcs_ok ? "good by the CRC" : "bad by the CRC",
			 fcs_ok ? "bad" : "good",
			 get_unaligned_le32(buf) & B67_RXB_STATUS_LEN,
			 mac_status, ppdu, st->rate_idx, st->nss,
			 B67_RX_HDR, buf);

	if (rx->stats.frames <= B67_RX_LOGGED ||
	    (!fcs_ok && rx->stats.bad_fcs <= B67_RX_LOGGED))
		dev_info(rx->cdev, "RX frame %u, FCS %s: %*ph\n",
			 rx->stats.frames, fcs_ok ? "good" : "bad",
			 B67_RX_HDR, buf);

	if (ppdu != B67_PPDU_OTHER || !fcs_ok)
		return;
	if (rx->phys)
		format = get_unaligned_le16(rx->phys + B67_PHYS_PPDU) &
			 B67_PHYS_PPDU_FORMAT;
	if (rx->logged[format] >= B67_RX_LOGGED)
		return;
	rx->logged[format]++;
	dev_info(rx->cdev, "PHY area not decoded, format %d, %u bytes: %*ph\n",
		 rx->phys ? (int)format : -1,
		 get_unaligned_le32(buf) & B67_RXB_STATUS_LEN,
		 B67_PHY_LEN, phy);
}

/*
 * The frame status word of a buffer, of what was synced for it; one not
 * written leaves the buffer the engine's. b67_rx_status_due() waited for it.
 */
static u32 b67_rx_frame_status(struct b67_rx *rx,
			       struct b67_rx_buf *b)
{
	u32 status;

	b67_rx_read(rx, b, B67_RX_HDR);
	status = get_unaligned_le32(b->skb->data);
	if (!status)
		b67_rx_give(rx, b);
	dma_rmb();
	return status;
}

/*
 * CD may be ahead of the status word of its buffer. One not yet written is
 * not waited for: the poll stops at it, and polls again (IRQ.md 7), until
 * B67_RXB_STATUS_US have gone since it was found 0; then it is taken as not
 * written. Only a buffer with a frame status word has one: not those of the
 * further descriptors of a frame. Returns whether the poll stops; @status is
 * the word, or 0.
 */
static bool b67_rx_status_due(struct b67_rx *rx, u32 *status)
{
	struct b67_rx_buf *b = &rx->bufs[rx->slot_buf[rx->cd]];
	struct b67_rx_stats *stats = &rx->stats;
	u64 now;
	u32 us;

	*status = 0;
	if (rx->skip || rx->cont_bufs)
		return false;
	*status = b67_rx_frame_status(rx, b);
	if (*status && !rx->status_wait)
		return false;

	now = ktime_get_mono_fast_ns();
	if (!rx->status_wait) {
		rx->status_wait = true;
		rx->status_at = now;
		stats->status_stops++;
		return true;
	}
	us = min_t(u64, div_u64(now - rx->status_at, NSEC_PER_USEC), U32_MAX);
	if (!*status && us < B67_RXB_STATUS_US) {
		stats->status_stops++;
		return true;
	}
	rx->status_wait = false;
	stats->status_waits++;
	stats->status_us += us;
	stats->status_us_max = max(stats->status_us_max, us);
	stats->status_unwritten += !*status;
	return false;
}

/*
 * Whether @b, of a frame status word not 0, begins a frame of the engine's:
 * it has a frame status and an RX header then, and not bytes of an MPDU from
 * +0 on, which a sender chooses, as a further descriptor's buffer has. The
 * engine never writes +36 to +39 of the RX header (dma.md 12.10.3 [M]), and
 * writes what is at +40 after it; of a further descriptor's buffer it writes
 * all up to the last byte. So of the two marks of a posted buffer only the
 * first is left where a frame begins, and as they are random, no sender can
 * have it so elsewhere.
 */
static bool b67_rx_begins(struct b67_rx *rx, struct b67_rx_buf *b)
{
	const u8 *buf = b->skb->data;

	b67_rx_read(rx, b, B67_RX_HDR + sizeof(__le32));
	return get_unaligned_le32(buf + B67_RXB_MARK) == rx->mark &&
	       get_unaligned_le32(buf + B67_RX_HDR) != rx->mark;
}

/*
 * How many buffers the frame at @rx->cd takes after its own is not known: its
 * status word did not come, or its DSCRCNT is not as its length has it. So
 * those that follow are left, as far as a DSCRCNT goes, to the next one that
 * begins a frame. On the 802.11be cores it is not known whether the engine
 * leaves the mark at +36: there each buffer is taken as one that does.
 */
static void b67_rx_lose(struct b67_rx *rx)
{
	if (!rx->wl->chip->be)
		rx->lost = FIELD_MAX(B67_RXB_STATUS_DESCS);
}

/* The poll stopped at a frame status word not yet written */
bool b67_rx_status_waits(const struct b67_rx *rx)
{
	return rx->status_wait || (rx->mgmt && rx->mgmt->status_wait);
}

/*
 * For mac80211, of an MPDU that the core decrypted. The CCMP header and the
 * MIC are still there (dma.md 12.1 [M]), and so are those of the other ciphers
 * [I], which mac80211 takes off as the key's.
 */
static void b67_rx_decrypted(struct b67_rx *rx, const u8 *mpdu,
			     u32 mac_status, struct ieee80211_rx_status *st)
{
	const struct ieee80211_hdr *hdr = (const struct ieee80211_hdr *)mpdu;
	unsigned int key = FIELD_GET(B67_RX_MAC_KEYIDX, mac_status);
	struct b67_rx_dec *dec = ieee80211_is_mgmt(hdr->frame_control) ?
				    &rx->stats.dec_mgmt : &rx->stats.dec;

	BUILD_BUG_ON(FIELD_MAX(B67_RX_MAC_KEYIDX) + 1 != B67_RX_KEYS);
	BUILD_BUG_ON(FIELD_MAX(B67_KEYW_ALGO) + 1 != B67_KEYW_ALGOS);
	if (!ieee80211_has_protected(hdr->frame_control))
		return;
	if (!(mac_status & B67_RX_MAC_DEC)) {
		dec->none++;
	} else if (mac_status & B67_RX_MAC_DECERR) {
		dec->errs++;
	} else if (!test_bit(key, rx->wl->rx_keys)) {
		dec->no_key++;
		dec->no_key_entry = key;
	} else {
		/* After the bit: b67_key_sta_set() */
		smp_rmb();
		dec->ok++;
		dec->algos[FIELD_GET(B67_KEYW_ALGO,
				     READ_ONCE(rx->wl->rx_algo[key]))]++;
		st->flag |= RX_FLAG_DECRYPTED;
	}
}

/*
 * The MIC at the end of a protected A-MSDU, of the key that the MAC status of
 * its last buffer @buf names; CCMP's if it names none of ours, as then the
 * A-MSDU is not taken (b67_rx_amsdu_end())
 */
static unsigned int b67_rx_amsdu_mic(const struct b67_rx *rx, const u8 *buf)
{
	u32 mac_status = get_unaligned_le32(buf + B67_RXB_MAC_STATUS);
	unsigned int key = FIELD_GET(B67_RX_MAC_KEYIDX, mac_status);

	if (!(mac_status & B67_RX_MAC_DEC) || !test_bit(key, rx->wl->rx_keys))
		return IEEE80211_CCMP_MIC_LEN;
	/* After the bit: b67_key_sta_set() */
	smp_rmb();
	return READ_ONCE(rx->wl->rx_mic[key]);
}

/* The PHY status of the frame of the RX header @buf, or NULL */
static const u8 *b67_rx_phys(struct b67_rx *rx, const u8 *buf)
{
	const u8 *entry;

	if (rx->fifo->phys)
		return get_unaligned_le32(buf) & B67_RXB_STATUS_PHYS ?
		       buf + B67_RX_HDR : NULL;
	if (rx->wl->chip->be)
		return b67_hwa_rxs_find(rx->wl,
					get_unaligned_le16(buf + B67_RXB_REF));
	entry = b67_rx_status_entry(rx, get_unaligned_le16(buf + B67_RXB_RXS));
	return entry ? entry + B67_RXSE_PHYS : NULL;
}

/*
 * The frame's PHY status as @rx->phys, if it is there, counted with those
 * before: looked at, with its signal, for the first frame of it alone, but
 * where each frame has its own
 */
static void b67_rx_frame_phys(struct b67_rx *rx, const u8 *buf)
{
	struct b67_rx_stats *stats = &rx->stats;
	u16 ref = get_unaligned_le16(buf + B67_RXB_RXS);

	if (!rx->wl->chip->be)
		ref &= B67_RXB_RXS_ENTRY | B67_RXB_RXS_LAP;
	if (ref == rx->last_entry) {
		stats->same_entry++;
		rx->run++;
	} else {
		if (rx->run)
			stats->sizes[b67_size(rx->run)]++;
		rx->run = 1;
		rx->ampdu_ref++;
		rx->last_entry = ref;
		rx->phys = NULL;
	}
	if (!rx->phys || rx->fifo->phys) {
		rx->phys = b67_rx_phys(rx, buf);
		if (rx->phys)
			memcpy(rx->signal, rx->phys + B67_PHYS_SIGNAL,
			       sizeof(rx->signal));
		else
			stats->no_entry++;
	}
}

/* Whether to log one more frame of several buffers of @kind */
static bool b67_rx_multi_log(struct b67_rx *rx, enum b67_rx_multi_log kind)
{
	if (rx->multi_logged[kind] >= B67_RX_LOGGED)
		return false;
	rx->multi_logged[kind]++;
	return true;
}

/*
 * The chain being received is not taken: counted by @why, and as a frame of
 * several buffers or, of an A-MSDU's buffers, as one of a layout not known;
 * and if a buffer of it had further descriptors. @buf is the buffer that ends
 * it, if its RX header is to be logged.
 */
static void b67_rx_chain_drop(struct b67_rx *rx, unsigned int *why,
			      const u8 *buf)
{
	(*why)++;
	if (rx->chain_amsdu)
		rx->stats.amsdu_layout++;
	else
		rx->stats.multi++;
	if (rx->chain_descs)
		rx->stats.multi_descs++;
	if (b67_rx_multi_log(rx, B67_RXM_DROP)) {
		dev_info(rx->cdev, "MPDU of several buffers not taken after %u, %u bytes: RX header of the first %*ph\n",
			 rx->chain_n, rx->chain_len, B67_RX_HDR,
			 rx->chain_first);
		if (buf)
			dev_info(rx->cdev, "MPDU of several buffers not taken: RX header of the buffer then %*ph\n",
				 B67_RX_HDR, buf);
	}
	rx->chain_n = 0;
}

/*
 * After a buffer of the chain, of DSCRCNT not 0, of which @cont bytes are in
 * further descriptors' buffers: those, the next DSCRCNT ones, which
 * @rx->chain_descs counts already, are of the chain, unless it is too long;
 * then they are not looked at, nor the buffers left of its MPDU
 */
static void b67_rx_chain_descs(struct b67_rx *rx, const u8 *buf,
			       const struct b67_rxb *rxb, unsigned int cont)
{
	unsigned int descs = FIELD_GET(B67_RXB_STATUS_DESCS, rxb->status);

	if (cont > B67_RX_MPDU_MAX - rx->chain_len) {
		b67_rx_chain_drop(rx, &rx->stats.chain_long, buf);
		rx->skip = descs;
		rx->rest = rxb->status & B67_RXB_STATUS_MORE;
		return;
	}
	rx->cont = cont;
	rx->cont_bufs = descs;
	rx->cont_at = rx->chain_len;
	rx->cont_last = rxb->flags & B67_RXB_FLAGS_LAST;
	memcpy(rx->cont_hdr, buf, B67_RX_HDR);
}

/* The pad before the PHY area at +40, which +4 bit 3 says is there */
static unsigned int b67_rx_pad(u16 flags)
{
	return flags & B67_RXB_FLAGS_PAD ? B67_RXB_PAD : 0;
}

/* Whether more buffers of the MPDU are to come, by either mark */
static bool b67_rx_more(const struct b67_rxb *rxb)
{
	return rxb->status & B67_RXB_STATUS_MORE ||
	       !(rxb->flags & B67_RXB_FLAGS_LAST);
}

/*
 * Of a chain's buffer: how many bytes of the MPDU are after its pad, and how
 * many of these the buffer itself holds; the rest are in the buffers of its
 * further descriptors. Returns false if its length cannot be so.
 */
static bool b67_rx_chain_len(const struct b67_rx *rx,
			     const struct b67_rxb *rxb, unsigned int *len,
			     unsigned int *in)
{
	unsigned int room = b67_rx_room(rx), pad = b67_rx_pad(rxb->flags);

	*len = rxb->status & B67_RXB_STATUS_LEN;
	if (*len != rxb->len || *len < pad ||
	    (!(rxb->status & B67_RXB_STATUS_DESCS) && *len > room))
		return false;
	*in = min(*len, room) - pad;
	*len -= pad;
	return true;
}

/*
 * The first buffer of a chain, of +4 bit 1 and status bit 16, the marks that
 * a buffer of an A-MSDU has first (F, dma.md 12.2), or of DSCRCNT not 0, of
 * b67_rx_descs_ok(): after the pad, if +4 bit 3 says it is there, its PHY
 * area and the MPDU's first bytes, as far as the buffer holds them. Returns
 * false for one that is not so.
 */
static bool b67_rx_chain_start(struct b67_rx *rx, const u8 *buf,
			       const struct b67_rxb *rxb)
{
	unsigned int descs = FIELD_GET(B67_RXB_STATUS_DESCS, rxb->status);
	const u8 *p = buf + rx->fifo->offset + b67_rx_pad(rxb->flags);
	unsigned int len, in;

	if (!b67_rx_chain_len(rx, rxb, &len, &in) || in < B67_PHY_LEN)
		return false;
	memcpy(rx->amsdu_phy, p, B67_PHY_LEN);
	memcpy(rx->chain_first, buf, B67_RX_HDR);
	len -= B67_PHY_LEN;
	in -= B67_PHY_LEN;
	memcpy(rx->chain, p + B67_PHY_LEN, in);
	rx->chain_len = in;
	rx->chain_n = 1;
	rx->chain_descs = descs;
	rx->chain_amsdu = rxb->flags & B67_RXB_FLAGS_AMSDU;
	if (descs)
		b67_rx_chain_descs(rx, buf, rxb, len - in);
	return true;
}

/*
 * A chain with further descriptors' buffers, bad by the CRC: where those
 * began in it, and the bytes before and after, for the layout. Those are
 * shown of a protected frame alone, where they are not in the clear; in one
 * that is not, they could be of an address, as an A-MSDU subframe's header.
 */
static void b67_rx_descs_fcs_log(struct b67_rx *rx, unsigned int len)
{
	const struct ieee80211_hdr *hdr = (const void *)rx->chain;
	bool shown = ieee80211_has_protected(hdr->frame_control);
	unsigned int at = rx->cont_at, before = shown ? min(at, 16U) : 0;
	unsigned int after = shown ? min(len - at, 16U) : 0;

	dev_info(rx->cdev, "MPDU of several descriptors bad by the CRC: %u bytes, CRC 0x%08x, FCS 0x%08x; %u descriptors more, of the bytes from %u: %u before %*ph, %u from %*ph; RX header of the buffer %*ph\n",
		 len, crc32_le(~0, rx->chain, len - FCS_LEN) ^ ~0,
		 get_unaligned_le32(rx->chain + len - FCS_LEN),
		 rx->chain_descs, at, before, before, rx->chain + at - before,
		 after, after, rx->chain + at, B67_RX_HDR, rx->cont_hdr);
}

/* Before the frame: the HE field, then the L-SIG, as mac80211 takes them */
static void b67_rx_rtap(struct sk_buff *skb,
			const struct ieee80211_rx_status *st,
			const struct b67_rtap *rtap)
{
	if (st->flag & RX_FLAG_RADIOTAP_LSIG)
		memcpy(skb_push(skb, sizeof(rtap->lsig)), &rtap->lsig,
		       sizeof(rtap->lsig));
	if (st->flag & RX_FLAG_RADIOTAP_HE)
		memcpy(skb_push(skb, sizeof(rtap->he)), &rtap->he,
		       sizeof(rtap->he));
}

/*
 * A VHT, HE SU, HE ER SU or EHT SU PPDU is an A-MPDU [std], all of whose MPDUs
 * have the RX-status entry of the PPDU (monitor.md 4.5, dma.md 12.4): radiotap's
 * A-MPDU reference goes up by one at each new entry. Which MPDU is the last
 * is not known (4.5). An HE TB PPDU has the MPDUs of several users in one
 * entry (ofdma-ul.md 10.2), and the aggregation bit of HT is inferred: those
 * get none.
 */
static void b67_rx_ampdu(const struct b67_rx *rx, enum b67_ppdu ppdu,
			 struct ieee80211_rx_status *st)
{
	if (ppdu != B67_PPDU_VHT_SU && ppdu != B67_PPDU_HE_SU &&
	    ppdu != B67_PPDU_HE_ER_SU && ppdu != B67_PPDU_EHT_SU)
		return;
	st->flag |= RX_FLAG_AMPDU_DETAILS;
	st->ampdu_reference = rx->ampdu_ref;
}

/*
 * What all frames take of the RX header @buf into their RX status @st, which
 * is zeroed or has the flags of the decryption only, and of the SIG fields at
 * @phy into @rtap: returns the PPDU.
 */
static enum b67_ppdu b67_rx_status_fill(struct b67_rx *rx, const u8 *buf,
					const struct sk_buff *skb, int freq,
					const u8 *phy, unsigned int len,
					struct ieee80211_rx_status *st,
					struct b67_rtap *rtap)
{
	struct b67_rx_stats *stats = &rx->stats;
	enum b67_ppdu ppdu;

	b67_rx_frame_phys(rx, buf);
	stats->types[(skb->data[0] >> 2) & 3]++;
	st->band = rx->band;
	st->freq = freq;
	st->device_timestamp = get_unaligned_le32(buf + B67_RXB_TSF);
	b67_rx_signal(rx, buf, st);
	if (rx->mgmt)
		b67_rx_sta_mean(rx, buf, *(const __le16 *)skb->data);
	ppdu = b67_plcp_parse(phy, len, st, rtap);
	stats->ppdus[ppdu]++;
	if (ppdu == B67_PPDU_HE_SU) {
		stats->he_gi[st->he_gi]++;
		stats->he_stbc += !!(st->enc_flags & RX_ENC_FLAG_STBC_MASK);
		stats->he_dcm += st->he_dcm;
	}
	/* Its type and U-SIG's CRC are not known (B67_PHY_KIND_EHT) */
	if (ppdu == B67_PPDU_EHT_SU && stats->ppdus[ppdu] == 1)
		dev_info(rx->cdev, "first EHT PPDU, its PHY area: %*ph\n",
			 B67_PHY_LEN, phy);
	b67_rx_ampdu(rx, ppdu, st);
	return ppdu;
}

/*
 * The last buffer of a chain has the MAC status, the chanspec, the TSF and
 * the RX-status entry of the MPDU, as an A-MSDU's (dma.md 12.10.3); @buf is
 * its RX header. Only one that the core did not decrypt is taken: by the CRC
 * of its bytes against its FCS, which is of the MPDU on the air, so a chain
 * that was not put together right is not taken. That is looked at without
 * KEEP_BAD too, as the MAC's own check says nothing of the buffers. mac80211
 * decrypts it, if it is protected, and takes the subframes out of an A-MSDU.
 * One that the core decrypted is not taken: its FCS cannot tell whether the
 * bytes were put together right, and no such MPDU was seen (dma.md 12.10.1).
 */
static void b67_rx_chain_end(struct b67_rx *rx, const u8 *buf,
			     struct sk_buff_head *frames)
{
	struct b67_rx_stats *stats = &rx->stats;
	u32 mac_status = get_unaligned_le32(buf + B67_RXB_MAC_STATUS);
	const struct ieee80211_hdr *hdr = (const void *)rx->chain;
	unsigned int len = rx->chain_len;
	struct ieee80211_rx_status *st;
	struct b67_rtap rtap = {};
	enum b67_ppdu ppdu;
	struct sk_buff *skb;
	bool crc_ok;
	int freq;
	u64 t;

	if (len < B67_MPDU_MIN) {
		b67_rx_chain_drop(rx, &stats->chain_marks, buf);
		return;
	}
	if (mac_status & B67_RX_MAC_DEC &&
	    ieee80211_has_protected(hdr->frame_control)) {
		b67_rx_chain_drop(rx, &stats->chain_dec, buf);
		return;
	}
	freq = b67_rx_freq(rx, buf);
	if (!freq) {
		rx->chain_n = 0;
		return;
	}
	t = b67_rx_clock();
	crc_ok = b67_rx_crc_ok(rx->chain, len);
	b67_rx_time(rx, B67_RXT_CRC, t, 1);
	if (!b67_rx_crc_verdict(rx, B67_RXC_ALL, crc_ok, len, mac_status)) {
		if (rx->chain_descs) {
			stats->descs_fcs++;
			if (b67_rx_multi_log(rx, B67_RXM_DESCS_FCS))
				b67_rx_descs_fcs_log(rx, len);
		}
		b67_rx_chain_drop(rx, &stats->chain_fcs, buf);
		return;
	}
	t = b67_rx_clock();
	skb = dev_alloc_skb(sizeof(rtap) + len);
	if (!skb) {
		stats->no_skb++;
		rx->chain_n = 0;
		return;
	}
	skb_reserve(skb, sizeof(rtap));
	skb_put_data(skb, rx->chain, len);
	stats->copied++;
	b67_rx_time(rx, B67_RXT_COPY, t, 1);

	stats->chains++;
	stats->chain_bufs += rx->chain_n + rx->chain_descs;
	if (rx->chain_descs)
		stats->descs_taken++;
	st = IEEE80211_SKB_RXCB(skb);
	memset(st, 0, sizeof(*st));
	ppdu = b67_rx_status_fill(rx, buf, skb, freq, rx->amsdu_phy, len, st,
				  &rtap);
	b67_rx_decrypted(rx, skb->data, mac_status, st);
	b67_rx_log(rx, buf, rx->amsdu_phy, ppdu, true, st);
	if (b67_rx_multi_log(rx, B67_RXM_TAKEN))
		dev_info(rx->cdev, "MPDU of %u buffers taken whole, %u bytes: RX header of the first %*ph, of the last %*ph\n",
			 rx->chain_n, len, B67_RX_HDR, rx->chain_first,
			 B67_RX_HDR, buf);
	if (rx->chain_descs && b67_rx_multi_log(rx, B67_RXM_DESCS_TAKEN))
		dev_info(rx->cdev, "MPDU of %u buffers and %u descriptors more taken whole, %u bytes, theirs from %u: RX header of the buffer %*ph\n",
			 rx->chain_n, rx->chain_descs, len, rx->cont_at,
			 B67_RX_HDR, rx->cont_hdr);
	rx->chain_n = 0;
	b67_rx_rtap(skb, st, &rtap);
	__skb_queue_tail(frames, skb);
}

/*
 * A buffer after the first of a chain: as an A-MSDU's after F (dma.md 12.2),
 * the MPDU's next bytes at +40, after the pad if +4 bit 3 says it is there,
 * as far as the buffer holds them, status bit 16 on each but the last (L, +4
 * bit 2), and +4 bit 0 as the first's. Their index is not looked at: the
 * MPDU's FCS tells whether they came in order. Of B67_RX_CHAIN_BUFS and
 * B67_RX_MPDU_MAX bytes at most. What is not taken is not looked at further,
 * the buffers of its further descriptors nor those left of its MPDU.
 */
static void b67_rx_chain_add(struct b67_rx *rx, struct b67_rx_buf *b,
			     const struct b67_rxb *rxb,
			     struct sk_buff_head *frames)
{
	unsigned int descs = FIELD_GET(B67_RXB_STATUS_DESCS, rxb->status);
	struct b67_rx_stats *stats = &rx->stats;
	bool last = rxb->flags & B67_RXB_FLAGS_LAST;
	const u8 *buf = b->skb->data;
	const u8 *p = buf + rx->fifo->offset + b67_rx_pad(rxb->flags);
	unsigned int len, in;

	rx->chain_descs += descs;
	if (!(rxb->flags & B67_RXB_FLAGS_AMSDU) != !rx->chain_amsdu ||
	    !(rxb->status & B67_RXB_STATUS_MORE) != last ||
	    !b67_rx_chain_len(rx, rxb, &len, &in)) {
		b67_rx_chain_drop(rx, &stats->chain_marks, buf);
		goto rest;
	}
	if (rx->chain_n == B67_RX_CHAIN_BUFS ||
	    len > B67_RX_MPDU_MAX - rx->chain_len) {
		b67_rx_chain_drop(rx, &stats->chain_long, buf);
		goto rest;
	}
	memcpy(rx->chain + rx->chain_len, p, in);
	rx->chain_len += in;
	rx->chain_n++;
	if (descs)
		b67_rx_chain_descs(rx, buf, rxb, len - in);
	else if (last)
		b67_rx_chain_end(rx, buf, frames);
	return;

rest:
	rx->rest = b67_rx_more(rxb);
	rx->skip = descs;
}

/*
 * A frame longer than its buffer, of DSCRCNT more descriptors: its length,
 * as +6 has it too, from +40 of its buffer as far as the buffer holds it, then
 * from +0 of the buffers of the next DSCRCNT descriptors, each full but the
 * last, without an RX header. Measured of a key in software, with the RX
 * frame length limit over the buffer: 38 frames of DSCRCNT 1, each of a CRC
 * that is its FCS so (RXMULTI.md 12); more than one further buffer is
 * inferred. It is taken as a buffer of a chain, by its CRC: if it is of the
 * marks of an MPDU's first buffer, which a single one has too, or goes on
 * with the chain being received, or with one that b67_rx_amsdu_chain() makes.
 */
static bool b67_rx_descs_ok(const struct b67_rx *rx,
			    const struct b67_rxb *rxb)
{
	unsigned int descs = FIELD_GET(B67_RXB_STATUS_DESCS, rxb->status);
	unsigned int len = rxb->status & B67_RXB_STATUS_LEN;
	unsigned int room = b67_rx_room(rx), size = rx->fifo->buf_size;

	if (len != rxb->len ||
	    len <= room + (descs - 1) * size || len > room + descs * size)
		return false;
	if (rxb->flags & B67_RXB_FLAGS_FIRST)
		return !(rxb->status & B67_RXB_STATUS_MORE) ==
		       !!(rxb->flags & B67_RXB_FLAGS_LAST);
	return rx->chain_n || skb_queue_len(&rx->amsdu) == 1;
}

/*
 * The buffer of a further descriptor of the chain: its bytes, from +0. They
 * are a sender's, so whatever they look like they are never read as a frame
 * status: that they are the chain's is of DSCRCNT alone, which was right in
 * every frame seen (dma.md 6.3 [M]). The chain ends with the last, if the
 * buffer of DSCRCNT not 0 was its last. It is not waited for, as a frame
 * status word is: if CD is ahead of it, the CRC does not take the chain.
 */
static void b67_rx_cont(struct b67_rx *rx, struct b67_rx_buf *b,
			struct sk_buff_head *frames)
{
	unsigned int n = min_t(unsigned int, rx->cont, rx->fifo->buf_size);

	b67_rx_read(rx, b, n);
	memcpy(rx->chain + rx->chain_len, b->skb->data, n);
	rx->chain_len += n;
	rx->cont -= n;
	if (!--rx->cont_bufs && rx->cont_last)
		b67_rx_chain_end(rx, rx->cont_hdr, frames);
}

/*
 * A frame with DSCRCNT not 0: its RX header, which was read, and what is at
 * +40 as far as an 802.11 header, as long as its length says it is; the
 * buffers it takes after its own are logged too
 */
static void b67_rx_descs_first(struct b67_rx *rx, struct b67_rx_buf *b,
			       u32 status)
{
	unsigned int len = min(status & B67_RXB_STATUS_LEN, B67_RX_DESCS_LOG);
	unsigned int descs = FIELD_GET(B67_RXB_STATUS_DESCS, status);
	unsigned int off = rx->fifo->offset;

	b67_rx_read(rx, b, off + len);
	dev_info(rx->cdev, "frame of %u descriptors more: %*ph\n",
		 descs, B67_RX_HDR, b->skb->data);
	dev_info(rx->cdev, "frame of several descriptors, from +%u: %*ph\n",
		 off, len, b->skb->data + off);
	rx->descs_left = descs;
}

/*
 * The buffers that a frame with DSCRCNT not 0 says it takes after its own:
 * what they are is not known (dma.md 12.10.1, 12.10.9), so the first ones are
 * logged, those that are not left 0, as the engine writes the status word
 * last
 */
static void b67_rx_descs_log(struct b67_rx *rx, struct b67_rx_buf *b)
{
	b67_rx_read(rx, b, sizeof(__le32));
	if (!get_unaligned_le32(b->skb->data))
		return;
	b67_rx_read(rx, b, B67_RX_HDR);
	dev_info(rx->cdev, "frame of several descriptors: the next %*ph\n",
		 B67_RX_HDR, b->skb->data);
}

/*
 * Before a buffer that does not go on with the A-MSDU or the chain being
 * received, or, with @rest, one of which buffers of its MPDU may follow, which
 * are not taken
 */
static void b67_rx_cut(struct b67_rx *rx, bool rest)
{
	if (!skb_queue_empty(&rx->amsdu)) {
		rx->stats.amsdu_cut++;
		__skb_queue_purge(&rx->amsdu);
	}
	if (rx->chain_n)
		b67_rx_chain_drop(rx, &rx->stats.chain_cut, NULL);
	rx->rest = rest;
}

/*
 * The frame at @rx->cd is not taken, nor the buffers of the @descs further
 * descriptors that its DSCRCNT names, and what follows those may be of no
 * frame's begin
 */
static void b67_rx_give_up(struct b67_rx *rx, unsigned int descs)
{
	rx->skip = descs;
	b67_rx_lose(rx);
	b67_rx_cut(rx, true);
}

/*
 * A buffer of an A-MSDU of more than one buffer; and a buffer that is not the
 * first of an MPDU, after one of an A-MSDU
 */
static bool b67_rx_is_part(const struct b67_rx *rx, u16 flags)
{
	if (flags & B67_RXB_FLAGS_FIRST)
		return flags & B67_RXB_FLAGS_AMSDU &&
		       !(flags & B67_RXB_FLAGS_LAST);
	return flags & B67_RXB_FLAGS_AMSDU || !skb_queue_empty(&rx->amsdu);
}

/*
 * The length of the 802.11 header and the CCMP header in front of an
 * A-MSDU's first subframe, or 0 if it is not a QoS data frame with the
 * A-MSDU Present bit. Only CCMP-128 is offloaded (b67_key_set()).
 */
static unsigned int b67_rx_amsdu_hdr(const u8 *mpdu, unsigned int len)
{
	const struct ieee80211_hdr *hdr = (const struct ieee80211_hdr *)mpdu;
	unsigned int n, qos;

	if (len < sizeof(hdr->frame_control) ||
	    !ieee80211_is_data_qos(hdr->frame_control))
		return 0;
	n = ieee80211_hdrlen(hdr->frame_control);
	qos = ieee80211_has_a4(hdr->frame_control) ?
	      sizeof(struct ieee80211_hdr) :
	      sizeof(struct ieee80211_hdr_3addr);
	if (len < n || !(mpdu[qos] & IEEE80211_QOS_CTL_A_MSDU_PRESENT))
		return 0;
	if (ieee80211_has_protected(hdr->frame_control))
		n += IEEE80211_CCMP_HDR_LEN;
	return n;
}

/*
 * Adds the subframe of a buffer of an A-MSDU (dma.md 12.2, 12.10.5): after the
 * pad, which +4 says is there, the first buffer has the PHY area, the MPDU's
 * header with the A-MSDU Present bit, of the length its frame control gives,
 * and the CCMP header before its subframe; each but the last has its
 * subframe's padding to 4 bytes after it, which the hardware leaves there,
 * and more buffers to follow; the last has the MIC and the FCS. Their
 * index is of the subframe. A subframe goes to mac80211 with the header of
 * the first buffer before it: the first one's skb has it, the others' get it
 * at the end, as the last buffer's RX header is where it goes.
 */
static int b67_rx_amsdu_add(struct b67_rx *rx, struct b67_rx_buf *b,
			    const struct b67_rxb *rxb)
{
	bool first = rxb->flags & B67_RXB_FLAGS_FIRST;
	bool last = rxb->flags & B67_RXB_FLAGS_LAST;
	unsigned int len = rxb->status & B67_RXB_STATUS_LEN;
	unsigned int pad = b67_rx_pad(rxb->flags);
	const u8 *buf = b->skb->data;
	const u8 *p = buf + rx->fifo->offset + pad;
	unsigned int sub = 0, tail = 0, fill, n;
	const struct ieee80211_hdr *hdr;
	struct sk_buff *skb;
	bool prot;
	u64 t;

	if (!(rxb->flags & B67_RXB_FLAGS_AMSDU) ||
	    FIELD_GET(B67_RXB_FLAGS_INDEX, rxb->flags) !=
	    skb_queue_len(&rx->amsdu) ||
	    !(rxb->status & B67_RXB_STATUS_MORE) != last ||
	    len != rxb->len || len > b67_rx_room(rx) || len < pad)
		return -EINVAL;
	len -= pad;
	if (first) {
		if (len < B67_PHY_LEN)
			return -EINVAL;
		memcpy(rx->amsdu_phy, p, B67_PHY_LEN);
		p += B67_PHY_LEN;
		len -= B67_PHY_LEN;
		rx->amsdu_hdr = b67_rx_amsdu_hdr(p, len);
		if (!rx->amsdu_hdr)
			return -EINVAL;
		rx->amsdu_len = 0;
		rx->amsdu_crc = ~0;
		hdr = (const struct ieee80211_hdr *)p;
		sub = rx->amsdu_hdr;
	} else {
		hdr = (const struct ieee80211_hdr *)skb_peek(&rx->amsdu)->data;
	}
	prot = ieee80211_has_protected(hdr->frame_control);
	if (first)
		rx->amsdu_check = prot ? B67_RXC_NONE : b67_rx_crc_mode(rx);
	if (last)
		tail = (prot ? b67_rx_amsdu_mic(rx, buf) : 0) + FCS_LEN;
	if (len < sub + ETH_HLEN + tail)
		return prot && !first ? -EBADMSG : -EINVAL;
	n = ETH_HLEN + get_unaligned_be16(p + sub +
					  offsetof(struct ethhdr, h_proto));
	fill = last ? 0 : -n & 3;
	/*
	 * Of a protected MPDU, the subframe header may be ciphertext: of a key
	 * in software, which the core did not decrypt, nor split at subframes.
	 * It is received whole, as a chain.
	 */
	if (sub + n + fill + tail != len)
		return prot ? -EBADMSG : -EINVAL;
	/*
	 * An LLC/SNAP header as the first DA: an MSDU made an A-MSDU, which
	 * cfg80211 drops whole. It gets these subframes one at a time.
	 */
	if (first && ether_addr_equal_unaligned(p + sub, rfc1042_header))
		return -EINVAL;

	t = b67_rx_clock();
	skb = b67_rx_take(rx, b, p - buf, sub + n + fill,
			  sizeof(struct b67_rtap) +
			  (first ? 0 : rx->amsdu_hdr));
	if (!skb)
		return -ENOMEM;
	/* The padding stays after it, for b67_rx_amsdu_chain() */
	__skb_trim(skb, sub + n);
	b67_rx_time(rx, B67_RXT_COPY, t, 1);
	__skb_queue_tail(&rx->amsdu, skb);
	if (last) {
		len -= FCS_LEN;
		rx->amsdu_fcs = get_unaligned_le32(p + len);
	}
	if (rx->amsdu_check != B67_RXC_NONE) {
		t = b67_rx_clock();
		rx->amsdu_crc = crc32_le(rx->amsdu_crc, p, len);
		b67_rx_time(rx, B67_RXT_CRC, t, 1);
	}
	rx->amsdu_len += len + (last ? FCS_LEN : 0);
	return 0;
}

/*
 * Whether each subframe of the A-MSDU, whose header @hdr is in the first one's
 * skb, goes to mac80211 as an MPDU of one MSDU and not as an A-MSDU of one:
 * mac80211 then makes it an 802.3 frame in place, where cfg80211 copies the
 * MSDU to a new skb. What cfg80211 looks at in an A-MSDU is looked at here, in
 * every subframe: the DA is not an LLC/SNAP header, which it is if the A-MSDU
 * Present bit of an MSDU's MPDU was set on the way; a client's has its own
 * address as the SA, an AP's has ours as the DA. If one is not so, all go as
 * A-MSDUs, and cfg80211 drops what it drops. So do those of other rules, which
 * are not between an AP and its client by 3 addresses (a mesh's and ax_wds's
 * of 4, TDLS), and all while there is a monitor, which shows the header.
 */
static bool b67_rx_amsdu_plain(const struct b67_rx *rx,
			       struct ieee80211_hdr *hdr)
{
	bool tods = ieee80211_has_tods(hdr->frame_control);
	unsigned int off = rx->amsdu_hdr;
	const struct sk_buff *skb;
	const struct ethhdr *eth;

	if (READ_ONCE(rx->wl->hw->conf.flags) & IEEE80211_CONF_MONITOR ||
	    tods == ieee80211_has_fromds(hdr->frame_control) ||
	    is_multicast_ether_addr(hdr->addr1) || ieee80211_is_frag(hdr))
		return false;
	skb_queue_walk(&rx->amsdu, skb) {
		eth = (const struct ethhdr *)(skb->data + off);
		off = 0;
		if (ether_addr_equal(eth->h_dest, rfc1042_header) ||
		    !ether_addr_equal(tods ? eth->h_source : eth->h_dest,
				      tods ? hdr->addr2 : hdr->addr1))
			return false;
	}
	return true;
}

/*
 * The @len bytes of the subframe headers that mac80211 does not get, of the
 * A-MSDU of @hdr, to its station's RX bytes (b67_op_sta_statistics())
 */
static void b67_rx_sub_hdrs(struct b67_rx *rx, const struct ieee80211_hdr *hdr,
			    unsigned int len)
{
	struct ieee80211_sta *sta;
	struct b67_sta *s;

	rcu_read_lock();
	sta = ieee80211_find_sta_by_ifaddr(rx->wl->hw, hdr->addr2, hdr->addr1);
	if (sta) {
		s = b67_sta_priv(sta);
		u64_stats_update_begin(&s->rx_syncp);
		u64_stats_add(&s->rx_sub_hdrs, len);
		u64_stats_update_end(&s->rx_syncp);
	}
	rcu_read_unlock();
}

/*
 * The last buffer of an A-MSDU has the MAC status, the chanspec, the TSF and
 * the RX-status entry of the MPDU, which those before have stale (dma.md
 * 12.10.3). The MAC status is read as for a frame of one buffer, by bits that
 * are inferred: a protected A-MSDU is taken only if it says that it was
 * decrypted with a key, and one that is not protected by
 * b67_rx_crc_verdict(), its CRC of the MPDU on the air.
 */
static void b67_rx_amsdu_end(struct b67_rx *rx, const u8 *buf,
			     struct sk_buff_head *frames)
{
	struct b67_rx_stats *stats = &rx->stats;
	u32 mac_status = get_unaligned_le32(buf + B67_RXB_MAC_STATUS);
	struct sk_buff *skb = skb_peek(&rx->amsdu);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	unsigned int n = skb_queue_len(&rx->amsdu), i;
	struct ieee80211_rx_status st = {};
	u8 head[B67_RX_AMSDU_HDR] __aligned(2);
	struct b67_rtap rtap = {};
	const struct ethhdr *eth;
	enum b67_ppdu ppdu;
	bool plain;
	int freq;

	freq = b67_rx_freq(rx, buf);
	if (!freq)
		goto drop;
	if (ieee80211_has_protected(hdr->frame_control)) {
		if (mac_status & B67_RX_MAC_FCSERR) {
			stats->amsdu_errs++;
			goto drop;
		}
		b67_rx_decrypted(rx, skb->data, mac_status, &st);
		if (!(st.flag & RX_FLAG_DECRYPTED)) {
			stats->amsdu_errs++;
			goto drop;
		}
		st.flag |= RX_FLAG_MIC_STRIPPED;
	} else if (!b67_rx_crc_verdict(rx, rx->amsdu_check,
				       (rx->amsdu_crc ^ ~0) == rx->amsdu_fcs,
				       rx->amsdu_len, mac_status)) {
		stats->amsdu_errs++;
		goto drop;
	}

	stats->amsdus++;
	stats->subframes += n;
	ppdu = b67_rx_status_fill(rx, buf, skb, freq, rx->amsdu_phy,
				  rx->amsdu_len, &st, &rtap);
	b67_rx_log(rx, buf, rx->amsdu_phy, ppdu, true, &st);

	plain = b67_rx_amsdu_plain(rx, hdr);
	stats->amsdus_plain += plain;
	memcpy(head, hdr, rx->amsdu_hdr);
	hdr = (struct ieee80211_hdr *)head;
	if (plain) {
		*ieee80211_get_qos_ctl(hdr) &= ~IEEE80211_QOS_CTL_A_MSDU_PRESENT;
		b67_rx_sub_hdrs(rx, hdr, n * ETH_HLEN);
	}
	skb_pull(skb, rx->amsdu_hdr);

	/*
	 * The same PN in all; mac80211 waits for the last of the MPDU. The
	 * header goes over what is before the subframe in its buffer, the RX
	 * header of the last one too, which was read; or over the subframe's
	 * own, with the address of it that the MPDU's does not have.
	 */
	for (i = 0; (skb = __skb_dequeue(&rx->amsdu)); i++) {
		memcpy(IEEE80211_SKB_RXCB(skb), &st, sizeof(st));
		if (i)
			IEEE80211_SKB_RXCB(skb)->flag |= RX_FLAG_ALLOW_SAME_PN;
		if (i < n - 1)
			IEEE80211_SKB_RXCB(skb)->flag |= RX_FLAG_AMSDU_MORE;
		if (plain) {
			eth = (const struct ethhdr *)skb->data;
			ether_addr_copy(hdr->addr3,
					ieee80211_has_tods(hdr->frame_control) ?
					eth->h_dest : eth->h_source);
			skb_pull(skb, ETH_HLEN);
		}
		memcpy(skb_push(skb, rx->amsdu_hdr), head, rx->amsdu_hdr);
		put_unaligned_le32(rx->amsdu_fcs, skb_put(skb, FCS_LEN));
		b67_rx_rtap(skb, &st, &rtap);
		__skb_queue_tail(frames, skb);
	}
	return;

drop:
	__skb_queue_purge(&rx->amsdu);
}

/*
 * The second buffer of an A-MSDU is not of a subframe: so F may be ciphertext
 * whose bytes in the place of its subframe's length fit its buffer by chance,
 * as 4 of their 65536 values do. Only L says whether the core decrypted it, so
 * F begins a chain, of which L and the CRC decide. Returns false for an
 * A-MSDU further on: that two fit by chance is one in 2^28.
 */
static bool b67_rx_amsdu_chain(struct b67_rx *rx)
{
	struct sk_buff *skb = skb_peek(&rx->amsdu);

	if (skb_queue_len(&rx->amsdu) != 1)
		return false;
	memcpy(rx->chain, skb->data, rx->amsdu_len);
	memset(rx->chain_first, 0, sizeof(rx->chain_first));
	rx->chain_len = rx->amsdu_len;
	rx->chain_n = 1;
	rx->chain_descs = 0;
	rx->chain_amsdu = true;
	__skb_queue_purge(&rx->amsdu);
	return true;
}

/*
 * A buffer of an A-MSDU: the first one (F), then one for each subframe after,
 * in order, to the last (L) (dma.md 12.1). What does not end so is not taken,
 * with the buffers left of its MPDU; but those that may be of an A-MSDU that
 * the core did not decrypt are of a chain.
 */
static void b67_rx_part(struct b67_rx *rx, struct b67_rx_buf *b,
			const struct b67_rxb *rxb, struct sk_buff_head *frames)
{
	struct b67_rx_stats *stats = &rx->stats;
	unsigned int *count = &stats->amsdu_order;
	const u8 *buf = b->skb->data;	/* Also if it is taken */
	int err;

	if (!(rxb->flags & B67_RXB_FLAGS_FIRST) &&
	    (skb_queue_empty(&rx->amsdu) ||
	     FIELD_GET(B67_RXB_FLAGS_INDEX, rxb->flags) !=
	     skb_queue_len(&rx->amsdu)))
		goto drop;
	err = b67_rx_amsdu_add(rx, b, rxb);
	if (err == -EBADMSG) {
		if (skb_queue_empty(&rx->amsdu)) {
			if (b67_rx_chain_start(rx, buf, rxb))
				return;
		} else if (b67_rx_amsdu_chain(rx)) {
			b67_rx_chain_add(rx, b, rxb, frames);
			return;
		}
	}
	if (err) {
		count = err == -ENOMEM ? &stats->no_skb : &stats->amsdu_layout;
		goto drop;
	}
	if (rxb->flags & B67_RXB_FLAGS_LAST)
		b67_rx_amsdu_end(rx, buf, frames);
	return;

drop:
	(*count)++;
	__skb_queue_purge(&rx->amsdu);
	rx->rest = b67_rx_more(rxb);
}

/*
 * A frame of a length from +40, as the frame status gives it, over the
 * limit. [M] The MAC acknowledges an MPDU over the limit in an
 * A-MPDU and cuts it there: its length is the limit and 8, and it is bad by
 * the CRC. Or it is longer than B67_RX_MPDU_MAX, which no chain takes. So it
 * is lost either way; it comes of a client that sends more than b67
 * announces. Counted, and told.
 */
static void b67_rx_over(struct b67_rx *rx, unsigned int len)
{
	rx->stats.over++;
	dev_warn_ratelimited(rx->cdev, "RX frame of %u bytes from +%u, over the RX frame length limit of %u: lost\n",
			     len, rx->fifo->offset, rx->fifo->limit);
}

static void b67_rx_frame(struct b67_rx *rx, unsigned int slot,
			 struct sk_buff_head *frames)
{
	struct b67_rx_buf *b = &rx->bufs[rx->slot_buf[slot]];
	struct b67_rx_stats *stats = &rx->stats;
	struct ieee80211_rx_status *st;
	unsigned int len, off, descs;
	struct b67_rtap rtap = {};
	enum b67_ppdu ppdu;
	struct sk_buff *skb;
	const u8 *buf, *phy;
	struct b67_rxb rxb;
	u32 mac_status;
	bool fcs_ok;
	int freq;
	u64 t;

	if (rx->cont_bufs) {
		b67_rx_cont(rx, b, frames);
		return;
	}
	if (rx->skip) {
		rx->skip--;
		if (rx->descs_left) {
			rx->descs_left--;
			b67_rx_descs_log(rx, b);
		}
		return;
	}
	buf = b->skb->data;
	t = b67_rx_clock();
	rxb.status = b67_rx_frame_status(rx, b);
	b67_rx_time(rx, B67_RXT_STATUS, t, 1);
	if (!rxb.status) {
		stats->empty++;
		b67_rx_give_up(rx, 0);
		return;
	}
	if (rx->lost) {
		if (!b67_rx_begins(rx, b)) {
			rx->lost--;
			return;
		}
		rx->lost = 0;
	}
	stats->frames++;

	descs = FIELD_GET(B67_RXB_STATUS_DESCS, rxb.status);
	if (rxb.status & B67_RXB_STATUS_OVFL) {
		stats->overflow++;
		b67_rx_give_up(rx, descs);
		return;
	}
	len = rxb.status & B67_RXB_STATUS_LEN;
	if (len > rx->fifo->limit)
		b67_rx_over(rx, len);
	/*
	 * Not seen with stock (dma.md 12.10.1). One that is not as
	 * b67_rx_descs_ok() has it is not taken: how its further buffers are is
	 * not known. The first ones are logged, with it. The rest of the frame
	 * status was synced with its word, which b67_rx_frame_status() read
	 * first.
	 */
	rxb.flags = get_unaligned_le16(buf + B67_RXB_FLAGS);
	rxb.len = rx->fifo->phys ? len : get_unaligned_le16(buf + B67_RXB_LEN);
	if (descs && !b67_rx_descs_ok(rx, &rxb)) {
		stats->multi++;
		stats->multi_descs++;
		if (b67_rx_multi_log(rx, B67_RXM_DESCS))
			b67_rx_descs_first(rx, b, rxb.status);
		b67_rx_give_up(rx, descs);
		return;
	}
	/* Not as one descriptor holds it: none of the below takes it */
	if (!descs && len > b67_rx_room(rx))
		b67_rx_lose(rx);
	if (rxb.flags & B67_RXB_FLAGS_FIRST) {
		b67_rx_cut(rx, false);
	} else if (rx->rest) {
		rx->rest = b67_rx_more(&rxb);
		return;
	}
	/* What the engine wrote, as far as it fits */
	b67_rx_read(rx, b, rx->fifo->offset + min(len, b67_rx_room(rx)));
	/* Of no A-MSDU split at its subframes, which are of one descriptor */
	if (descs && !(rxb.flags & B67_RXB_FLAGS_FIRST))
		b67_rx_amsdu_chain(rx);
	if (rx->chain_n) {
		b67_rx_chain_add(rx, b, &rxb, frames);
		return;
	}
	/*
	 * Of b67_rx_descs_ok(), an MPDU's first buffer, which is long enough
	 * for b67_rx_chain_start() to take
	 */
	if (descs) {
		b67_rx_chain_start(rx, buf, &rxb);
		return;
	}
	if (b67_rx_is_part(rx, rxb.flags)) {
		b67_rx_part(rx, b, &rxb, frames);
		return;
	}
	/*
	 * Not an MPDU's only buffer, which has both marks and none to follow
	 * (dma.md 12.2). Of a frame that is not an A-MSDU that was never seen:
	 * by the marks of an MPDU's first buffer, a chain; not taken otherwise,
	 * as the end of an MPDU whose first buffer was not.
	 */
	if (!(rxb.flags & B67_RXB_FLAGS_FIRST) || b67_rx_more(&rxb)) {
		if ((rxb.flags & (B67_RXB_FLAGS_FIRST | B67_RXB_FLAGS_LAST)) ==
		    B67_RXB_FLAGS_FIRST &&
		    rxb.status & B67_RXB_STATUS_MORE &&
		    b67_rx_chain_start(rx, buf, &rxb))
			return;
		stats->multi++;
		if (b67_rx_multi_log(rx, B67_RXM_MARKS))
			dev_info(rx->cdev, "frame of several buffers, of marks not known: %*ph\n",
				 B67_RX_HDR, buf);
		rx->rest = b67_rx_more(&rxb);
		return;
	}
	off = B67_PHY_LEN + b67_rx_pad(rxb.flags);
	if (len < off + B67_MPDU_MIN || len > b67_rx_room(rx)) {
		stats->bad_len++;
		return;
	}
	len -= off;
	off += rx->fifo->offset;
	freq = b67_rx_freq(rx, buf);
	if (!freq)
		return;
	t = b67_rx_clock();
	skb = b67_rx_take(rx, b, off, len, sizeof(rtap));
	if (!skb) {
		stats->no_skb++;
		return;
	}
	b67_rx_time(rx, B67_RXT_COPY, t, 1);

	st = IEEE80211_SKB_RXCB(skb);
	memset(st, 0, sizeof(*st));
	phy = buf + off - B67_PHY_LEN;
	ppdu = b67_rx_status_fill(rx, buf, skb, freq, phy, len, st, &rtap);
	mac_status = get_unaligned_le32(buf + B67_RXB_MAC_STATUS);
	fcs_ok = b67_rx_fcs_ok(rx, skb->data, len, mac_status);
	if (!fcs_ok) {
		stats->bad_fcs++;
		st->flag |= RX_FLAG_FAILED_FCS_CRC;
	} else {
		b67_rx_decrypted(rx, skb->data, mac_status, st);
	}
	/* Before the radiotap fields go over the PHY area */
	b67_rx_log(rx, buf, phy, ppdu, fcs_ok, st);
	b67_rx_rtap(skb, st, &rtap);
	__skb_queue_tail(frames, skb);
}

static void b67_rx_entry(struct b67_rx *rx, unsigned int i)
{
	const u8 *e = rx->rxs + i * B67_RXS_ENTRY_SIZE;

	rx->stats.entries++;
	if (rx->stats.entries <= B67_RX_LOGGED)
		dev_info(rx->cdev, "RX-status entry %u: %*ph\n", i, 16, e);
}

/*
 * In the hard handler: acknowledge what the RX-status engine raised, and
 * FIFO 0's RX interrupt, which shares the episode. Returns whether the
 * engine had raised one.
 *
 * FIFO 0's I_RU, "receive descriptor underflow" in b43 and brcmsmac, was seen
 * only where RCV0 had run out of posted buffers (interrupts.md 2). It is not
 * in the mask and stays set until acknowledged, which the stock driver never
 * does; that the W1C here has no other effect is not known. It is counted for
 * debugfs, once in each interrupt that finds it set.
 *
 * The 802.11be cores raise the FIFOs' RX interrupts by the 802.11 line, whose
 * handler has b67_rx_dma_irq_ack() for them.
 */
bool b67_rx_irq_ack(struct b67_rx *rx)
{
	u32 status;

	if (!rx->rxs_on)
		return false;
	if (rx->wl->chip->be)
		return b67_hwa_rxs_irq_ack(rx->wl);
	status = bcmn_read32(rx->m2m, B67_M2M_INTSTATUS);
	rx->stats.m2m_seen |= status;
	if (!(status & B67_M2M_INT_RXS))
		return false;
	bcmn_write32(rx->m2m, B67_M2M_INTSTATUS, B67_M2M_INT_RXS);

	status = b67_read32(rx->wl, B67_MMIO_DMA0_REASON);
	rx->stats.fifo0_seen |= status;
	if (status & B67_DMAIRQ_RDESC_UFLOW)
		rx->stats.underflows++;
	status &= B67_DMAIRQ_RX_DONE | B67_DMAIRQ_RDESC_UFLOW;
	if (status)
		b67_write32(rx->wl, B67_MMIO_DMA0_REASON, status);
	return true;
}

static bool b67_rx_fifo_irq_ack(struct b67_rx *rx)
{
	u16 reg = b67_rx_irq_reg(rx, B67_MMIO_DMA0_REASON);
	u32 status = b67_read32(rx->wl, reg);

	rx->stats.fifo0_seen |= status;
	if (status & B67_DMAIRQ_RDESC_UFLOW)
		rx->stats.underflows++;
	status &= B67_DMAIRQ_RX_DONE | B67_DMAIRQ_RDESC_UFLOW;
	if (status)
		b67_write32(rx->wl, reg, status);
	return status & B67_DMAIRQ_RX_DONE;
}

/*
 * In the 802.11 line's hard handler, of the 802.11be cores: acknowledge what
 * the FIFOs raised, before the interrupt status of the core that stands for
 * them [T wl0 #1975768-1975777]. Returns whether one received.
 */
bool b67_rx_dma_irq_ack(struct b67_rx *rx)
{
	bool rcv0 = b67_rx_fifo_irq_ack(rx);

	return b67_rx_fifo_irq_ack(rx->mgmt) || rcv0;
}

/* The M2M line's */
void b67_rx_irq_mask(struct b67_rx *rx, bool mask)
{
	if (!rx->rxs_on)
		return;
	if (rx->wl->chip->be)
		b67_hwa_rxs_irq_mask(rx->wl, mask);
	else
		bcmn_write32(rx->m2m, B67_M2M_INTMASK,
			     mask ? 0 : B67_M2M_INT_RXS);
}

/* The M2M core, whose line the RX-status engine raises */
struct bcmn_device *b67_rx_m2m(const struct b67_rx *rx)
{
	return rx->m2m;
}

/* Gives the engine the buffers posted before @rx->cd's slot */
static void b67_rx_refill(struct b67_rx *rx)
{
	unsigned int slot = (rx->cd + rx->fifo->posted) % rx->fifo->slots;

	b67_write32(rx->wl, b67_rx_reg(rx, B67_DMA64_RXINDEX),
		    b67_rx_index(rx, slot));
}

/*
 * Whether the frame at @rx->cd waits for its RX-status entry, which the
 * engine is still to write at its write index @wr.
 *
 * RX DMA runs while the PPDU is on the air, and the entry is written at its
 * end (dma.md 12.10.6), with the M2M interrupt that runs the next episode.
 * The first MPDUs of a long A-MPDU are in the ring before it. Without the
 * entry they would have no chains, and for those mac80211 gives radiotap an
 * Antenna field of status->antenna: antenna 0, with no signal. The signal of
 * the frame before is of another PPDU. So the frame, and those after it, stay
 * in the ring until the entry is there. One whose entry is not at @wr is not
 * waited for: it is not to come, and the frame has no signal.
 *
 * Only the last buffer of an MPDU has its entry at +34 (dma.md 12.3), and
 * only a buffer with a frame status word has a header: not those of the
 * further descriptors of a frame, taken (@rx->cont_bufs) or not (@rx->skip,
 * @rx->lost).
 *
 * On the 802.11be cores nothing is waited for: their RX header has a signal.
 */
static bool b67_rx_entry_due(struct b67_rx *rx, u32 status)
{
	struct b67_rx_buf *b = &rx->bufs[rx->slot_buf[rx->cd]];
	const u8 *buf = b->skb->data;
	u16 flags, ref;

	/* @status: of b67_rx_status_due(), with the header read */
	if (!rx->rxs_on || !status || rx->wl->chip->be ||
	    (rx->lost && !b67_rx_begins(rx, b)))
		return false;
	flags = get_unaligned_le16(buf + B67_RXB_FLAGS);
	if (!(flags & B67_RXB_FLAGS_LAST))
		return false;
	ref = get_unaligned_le16(buf + B67_RXB_RXS);
	return FIELD_GET(B67_RXB_RXS_ENTRY, ref) == rx->rxs_wr &&
	       !b67_rx_status_entry(rx, ref);
}

/*
 * The slot of @status that the engine fills next, if below the ring's slots.
 * On the 802.11be cores the field is 0, whatever the ring's address, until the
 * engine takes its first descriptor [L]. After that it is so only at the start
 * of a ring whose address has these bits 0; else the engine was reset.
 */
static unsigned int b67_rx_next_slot(const struct b67_rx *rx, u32 status)
{
	if (rx->wl->chip->be && !rx->cd && !FIELD_GET(B67_RXSTAT_CD, status))
		return 0;
	return b67_rx_status_slot(rx, status);
}

/*
 * The slot that the engine fills next; false if its status has none. The next
 * look reads it again: only b67_rx_dead() gives the FIFO up.
 */
static bool b67_rx_cd(struct b67_rx *rx, unsigned int *cd)
{
	u32 status = b67_read32(rx->wl, b67_rx_reg(rx, B67_DMA64_RXSTATUS));

	*cd = b67_rx_next_slot(rx, status);
	if (*cd < rx->fifo->slots) {
		WRITE_ONCE(rx->bad, false);
		return true;
	}
	if (!rx->bad_looks++)
		dev_err(rx->cdev, "RCV%u status 0x%08x: outside the ring\n",
			rx->fifo->nr, status);
	if (!rx->bad) {
		WRITE_ONCE(rx->bad_since, jiffies);
		WRITE_ONCE(rx->bad, true);
	}
	return false;
}

static bool b67_rx_fifo_dead(const struct b67_rx *rx)
{
	u32 status;

	if (!READ_ONCE(rx->bad) ||
	    time_before(jiffies, READ_ONCE(rx->bad_since) +
				 msecs_to_jiffies(B67_RX_DEAD_MS)))
		return false;
	status = b67_read32(rx->wl, b67_rx_reg(rx, B67_DMA64_RXSTATUS));
	return b67_rx_next_slot(rx, status) >= rx->fifo->slots;
}

/*
 * Whether a FIFO of the 802.11be cores has had no place in its ring for
 * B67_RX_DEAD_MS and has none now: only a restart of the core brings it back.
 * With the core up; for the watch, beside the NAPI.
 */
bool b67_rx_dead(const struct b67_rx *rx)
{
	return rx->wl->chip->be &&
	       (b67_rx_fifo_dead(rx) || b67_rx_fifo_dead(rx->mgmt));
}

/* The new entries of the RX status; false if the write index is not one */
static bool b67_rx_entries(struct b67_rx *rx)
{
	unsigned int wr;

	if (rx->wl->chip->be) {
		rx->stats.entries += b67_hwa_rxs_look(rx->wl);
		return true;
	}
	/* Read twice, as the stock driver does */
	bcmn_read32(rx->m2m, B67_RXS_WRITE);
	wr = bcmn_read32(rx->m2m, B67_RXS_WRITE);
	if (wr >= B67_RXS_ENTRIES) {
		if (!rx->rxs_bad)
			dev_err(rx->cdev, "RX-status write index 0x%08x: outside the ring\n",
				wr);
		rx->rxs_bad = true;
		return false;
	}
	rx->rxs_wr = wr;
	while (rx->rxs_read != wr) {
		b67_rx_entry(rx, rx->rxs_read);
		rx->rxs_read = (rx->rxs_read + 1) % B67_RXS_ENTRIES;
		bcmn_write32(rx->m2m, B67_RXS_READ, rx->rxs_read);
	}
	return true;
}

/*
 * At most @budget buffers of a FIFO, up to slot @cd, which was read after
 * @now, and the refill
 */
static unsigned int b67_rx_ring(struct b67_rx *rx, unsigned int cd,
				struct sk_buff_head *frames,
				unsigned int budget, unsigned long now)
{
	unsigned int slot, n, before = rx->stats.frames;
	unsigned int slots = rx->fifo->slots;
	u32 status;
	u64 t;

	n = (cd + slots - rx->cd) % slots;
	if (!rx->look_left) {
		rx->look_at = now;
		rx->look_left = n;
	}
	if (!n || !budget)
		return 0;
	rx->stats.filled_max = max(rx->stats.filled_max, n);
	for (n = 0; rx->cd != cd && n < budget; ) {
		if (b67_rx_status_due(rx, &status))
			break;
		if (b67_rx_entry_due(rx, status)) {
			rx->stats.entry_waits++;
			break;
		}
		t = b67_rx_clock();
		b67_rx_frame(rx, rx->cd, frames);
		b67_rx_time(rx, B67_RXT_FRAME, t, 1);
		slot = (rx->cd + rx->fifo->posted) % slots;
		b67_rx_post(rx, slot, rx->slot_buf[rx->cd]);
		rx->cd = (rx->cd + 1) % slots;
		if (!(++n % B67_RX_REFILL) && rx->cd != cd)
			b67_rx_refill(rx);
	}
	rx->stats.episode_max = max(rx->stats.episode_max,
				    rx->stats.frames - before);
	rx->look_left -= min(rx->look_left, n);
	b67_rx_refill(rx);
	return n;
}

/*
 * A look of the RX NAPI's poll: the entries, then at most @budget buffers'
 * frames, and the refill. The frames are added to @frames, for mac80211.
 * Returns the buffers taken; those past the budget wait for the next look.
 * FIFO 2's go first: a station's data come after the frames that let it in.
 * A FIFO whose status is outside its ring does not stop the other.
 */
unsigned int b67_rx_episode(struct b67_rx *rx, struct sk_buff_head *frames,
			    unsigned int budget)
{
	unsigned int cd, mgmt_cd, n = 0;
	unsigned long now = jiffies;
	bool data, mgmt;

	rx->stats.episodes++;
	data = b67_rx_cd(rx, &cd);
	mgmt = rx->mgmt && b67_rx_cd(rx->mgmt, &mgmt_cd);
	if (!data && !mgmt)
		return 0;
	if (rx->rxs_on && !b67_rx_entries(rx))
		return 0;
	if (mgmt)
		n = b67_rx_ring(rx->mgmt, mgmt_cd, frames, budget, now);
	if (data)
		n += b67_rx_ring(rx, cd, frames, budget - n, now);
	return n;
}

/* mac80211 has the frames of the looks so far. The barrier is once a jiffy. */
void b67_rx_handed(struct b67_rx *rx)
{
	if (rx->mgmt)
		b67_rx_handed(rx->mgmt);
	if (rx->look_left || rx->handed_at == rx->look_at)
		return;
	/* After the tests of rx_keys for them; pairs with b67_rx_passed() */
	smp_store_release(&rx->handed_at, rx->look_at);
}

/*
 * Whether mac80211 has all frames that were on the air at @at, in jiffies, or
 * before: those that were in the ring B67_RX_AIR_MS after it. As a look that
 * finds the ring empty tells it too, and any frame brings one, only a radio
 * that hears nothing says no for long. Any context.
 */
bool b67_rx_passed(const struct b67_rx *rx, unsigned long at)
{
	/* Before another key's bit in rx_keys; pairs with b67_rx_handed() */
	unsigned long handed_at = smp_load_acquire(&rx->handed_at);

	return time_after(handed_at, at + msecs_to_jiffies(B67_RX_AIR_MS)) &&
	       (!rx->mgmt || b67_rx_passed(rx->mgmt, at));
}

static void b67_rx_dec_summary(struct b67_rx *rx, const char *what,
			       const struct b67_rx_dec *dec)
{
	dev_info(rx->cdev, "%s: %u frames with a key, %u without one, %u with an error; %u protected frames not decrypted\n",
		 what, dec->ok, dec->no_key, dec->errs, dec->none);
}

/* The protected frames by what the MAC did, and by the algorithm of the key */
static void b67_rx_dec_dump(struct seq_file *s, const char *what,
			    const struct b67_rx_dec *dec)
{
	unsigned int i, n;

	seq_printf(s, "decrypted, %s: %u frames with a key, %u without one (the last with entry %u), %u with an error; %u protected frames not decrypted; with a key by its algorithm:",
		   what, READ_ONCE(dec->ok), READ_ONCE(dec->no_key),
		   READ_ONCE(dec->no_key_entry), READ_ONCE(dec->errs),
		   READ_ONCE(dec->none));
	for (i = 0; i < B67_KEYW_ALGOS; i++) {
		n = READ_ONCE(dec->algos[i]);
		if (n)
			seq_printf(s, " %u: %u", i, n);
	}
	seq_putc(s, '\n');
}

static u64 b67_rx_us(u64 ns)
{
	return div_u64(ns, NSEC_PER_USEC);
}

/* The sums of ax_rx_times, raw: the parts that are of others are in them */
static void b67_rx_times_dump(struct b67_rx *rx, struct seq_file *s)
{
	const struct b67_rx_times *t = &rx->times;
	u64 ns[B67_RXT_PARTS], n[B67_RXT_PARTS];
	unsigned int start, i;

	do {
		start = u64_stats_fetch_begin(&t->sync);
		for (i = 0; i < B67_RXT_PARTS; i++) {
			ns[i] = u64_stats_read(&t->ns[i]);
			n[i] = u64_stats_read(&t->n[i]);
		}
	} while (u64_stats_fetch_retry(&t->sync, start));
	seq_printf(s, "times with ax_rx_times, in us: %llu runs %llu; their rings %llu; %llu buffers %llu, their status words %llu, %llu skbs made %llu, %llu CRCs %llu; %llu skbs to mac80211 %llu, then the network stack %llu; before it %llu skbs to the Ethernet driver's flows %llu\n",
		   n[B67_RXT_RUN], b67_rx_us(ns[B67_RXT_RUN]),
		   b67_rx_us(ns[B67_RXT_EPISODE]),
		   n[B67_RXT_FRAME], b67_rx_us(ns[B67_RXT_FRAME]),
		   b67_rx_us(ns[B67_RXT_STATUS]),
		   n[B67_RXT_COPY], b67_rx_us(ns[B67_RXT_COPY]),
		   n[B67_RXT_CRC], b67_rx_us(ns[B67_RXT_CRC]),
		   n[B67_RXT_MAC80211],
		   b67_rx_us(ns[B67_RXT_MAC80211]),
		   b67_rx_us(ns[B67_RXT_STACK]),
		   n[B67_RXT_FORWARD], b67_rx_us(ns[B67_RXT_FORWARD]));
}

static void b67_rx_fifo_dump(struct b67_rx *rx, struct seq_file *s)
{
	const struct b67_rx_stats *stats = &rx->stats;

	seq_printf(s, "received: %u frames in %u interrupts with RX status, at most %u in one; %u RX-status entries, %u frames with that of the frame before; %u interrupts left a frame for its entry, %u frames without one\n",
		   READ_ONCE(stats->frames), READ_ONCE(stats->episodes),
		   READ_ONCE(stats->episode_max), READ_ONCE(stats->entries),
		   READ_ONCE(stats->same_entry), READ_ONCE(stats->entry_waits),
		   READ_ONCE(stats->no_entry));
	if (rx->wl->chip->be)
		seq_printf(s, "status outside the ring: at %u looks, %s\n",
			   READ_ONCE(rx->bad_looks),
			   READ_ONCE(rx->bad) ? "at the last too" :
						"not at the last");
	seq_printf(s, "PPDUs by MPDUs, as the frames of an RX-status entry: %u of 1, %u of 2-7, %u of 8-15, %u of 16-31, %u of 32-63, %u of more\n",
		   READ_ONCE(stats->sizes[0]), READ_ONCE(stats->sizes[1]),
		   READ_ONCE(stats->sizes[2]), READ_ONCE(stats->sizes[3]),
		   READ_ONCE(stats->sizes[4]), READ_ONCE(stats->sizes[5]));
	seq_printf(s, "HE SU frames: %u of the GI 0.8 us, %u of 1.6 us, %u of 3.2 us; %u with STBC, %u with DCM; HE ER SU frames: %u\n",
		   READ_ONCE(stats->he_gi[NL80211_RATE_INFO_HE_GI_0_8]),
		   READ_ONCE(stats->he_gi[NL80211_RATE_INFO_HE_GI_1_6]),
		   READ_ONCE(stats->he_gi[NL80211_RATE_INFO_HE_GI_3_2]),
		   READ_ONCE(stats->he_stbc), READ_ONCE(stats->he_dcm),
		   READ_ONCE(stats->ppdus[B67_PPDU_HE_ER_SU]));
	seq_printf(s, "A-MSDUs of a buffer a subframe: %u taken, %u of them as an MPDU a subframe, of %u subframes; not taken: %u cut short, %u with a buffer out of order, %u of a layout not known, %u with an error\n",
		   READ_ONCE(stats->amsdus), READ_ONCE(stats->amsdus_plain),
		   READ_ONCE(stats->subframes),
		   READ_ONCE(stats->amsdu_cut), READ_ONCE(stats->amsdu_order),
		   READ_ONCE(stats->amsdu_layout),
		   READ_ONCE(stats->amsdu_errs));
	seq_printf(s, "MPDUs of several buffers: %u taken whole (%u with further descriptors), of %u buffers; not taken: %u cut short, %u of buffers not known, %u too long, %u bad by the CRC (%u with further descriptors), %u decrypted; frames of several buffers not taken: %u; not taken with further descriptors: %u\n",
		   READ_ONCE(stats->chains), READ_ONCE(stats->descs_taken),
		   READ_ONCE(stats->chain_bufs), READ_ONCE(stats->chain_cut),
		   READ_ONCE(stats->chain_marks),
		   READ_ONCE(stats->chain_long), READ_ONCE(stats->chain_fcs),
		   READ_ONCE(stats->descs_fcs), READ_ONCE(stats->chain_dec),
		   READ_ONCE(stats->multi), READ_ONCE(stats->multi_descs));
	b67_rx_dec_dump(s, "data", &stats->dec);
	b67_rx_dec_dump(s, "management", &stats->dec_mgmt);
	seq_printf(s, "RX frame length limit: %u bytes from +%u; frames over it, lost: %u\n",
		   rx->fifo->limit, rx->fifo->offset, READ_ONCE(stats->over));
	seq_printf(s, "FCS by the CRC: %s; without KEEP_BAD %u frames taken with the MAC's bit set, %u checked as a sample (ax_rx_crc_sample %u), %u of them bad, taken\n",
		   READ_ONCE(rx->keep_bad) ? "every frame not decrypted (KEEP_BAD)" :
		   "those of several buffers",
		   READ_ONCE(stats->fcs_unchecked), READ_ONCE(stats->crc_sampled),
		   READ_ONCE(modparam_ax_rx_crc_sample),
		   READ_ONCE(stats->crc_sample_bad));
	seq_printf(s, "ring: at most %u of the %u buffers posted were filled at an interrupt; given back every %u taken; %u interrupts found it run out (I_RU)\n",
		   READ_ONCE(stats->filled_max), rx->fifo->posted,
		   B67_RX_REFILL, READ_ONCE(stats->underflows));
	seq_printf(s, "buffers: %u handed up with their frames, %u frames copied out of theirs\n",
		   READ_ONCE(stats->taken), READ_ONCE(stats->copied));
	seq_printf(s, "frame status words: %u reads waited for one, %u us in all, at most %u us; %u found none after %u us\n",
		   READ_ONCE(stats->status_waits), READ_ONCE(stats->status_us),
		   READ_ONCE(stats->status_us_max),
		   READ_ONCE(stats->status_unwritten), B67_RXB_STATUS_US);
	seq_printf(s, "polls stopped at a frame status word not written: %u, each polled again after %u us\n",
		   READ_ONCE(stats->status_stops), B67_RXB_REPOLL_US);
	b67_rx_times_dump(rx, s);
}

/* How many frames come at once, with the time, for rates */
void b67_rx_dump(struct b67_rx *rx, struct seq_file *s)
{
	seq_printf(s, "read at %llu ms\n",
		   div_u64(ktime_get_mono_fast_ns(), NSEC_PER_MSEC));
	b67_rx_fifo_dump(rx, s);
	if (!rx->mgmt)
		return;
	seq_printf(s, "FIFO %u:\n", rx->mgmt->fifo->nr);
	b67_rx_fifo_dump(rx->mgmt, s);
	b67_hwa_dump(rx->wl, s);
}

/* What was received since the set-up, with the core still clocked */
void b67_rx_summary(struct b67_rx *rx)
{
	const struct b67_rx_stats *stats = &rx->stats;

	dev_info(rx->cdev, "received in %u interrupts: %u frames (%u management, %u control, %u data, %u extension), %u RX-status entries; RCV%u status 0x%08x, FIFO status seen 0x%08x\n",
		 stats->episodes, stats->frames, stats->types[0],
		 stats->types[1], stats->types[2], stats->types[3],
		 stats->entries, rx->fifo->nr,
		 b67_read32(rx->wl, b67_rx_reg(rx, B67_DMA64_RXSTATUS)),
		 stats->fifo0_seen);
	dev_info(rx->cdev, "PPDUs: %u CCK, %u legacy OFDM, %u HT, %u VHT SU, %u HE SU, %u HE TB, %u EHT SU, %u not decoded; %u with a bad FCS, %u without their RX-status entry (%u interrupts left one for it), %u with that of the frame before; HE SU: %u of the GI 0.8 us, %u of 1.6 us, %u of 3.2 us, %u with STBC, %u with DCM; HE ER SU: %u\n",
		 stats->ppdus[B67_PPDU_CCK],
		 stats->ppdus[B67_PPDU_LEGACY],
		 stats->ppdus[B67_PPDU_HT],
		 stats->ppdus[B67_PPDU_VHT_SU],
		 stats->ppdus[B67_PPDU_HE_SU],
		 stats->ppdus[B67_PPDU_HE_TB],
		 stats->ppdus[B67_PPDU_EHT_SU],
		 stats->ppdus[B67_PPDU_OTHER], stats->bad_fcs,
		 stats->no_entry, stats->entry_waits, stats->same_entry,
		 stats->he_gi[NL80211_RATE_INFO_HE_GI_0_8],
		 stats->he_gi[NL80211_RATE_INFO_HE_GI_1_6],
		 stats->he_gi[NL80211_RATE_INFO_HE_GI_3_2],
		 stats->he_stbc, stats->he_dcm,
		 stats->ppdus[B67_PPDU_HE_ER_SU]);
	dev_info(rx->cdev, "FCS: of the frames not decrypted %u are bad by the CRC and good for the MAC, %u the other way round; over the RX frame length limit of %u from +%u, lost: %u\n",
		 stats->fcs_diff[0], stats->fcs_diff[1], rx->fifo->limit,
		 rx->fifo->offset, stats->over);
	dev_info(rx->cdev, "FCS without KEEP_BAD: %u frames taken with the MAC's bit set; %u checked by the CRC as a sample, %u of them bad, taken\n",
		 stats->fcs_unchecked, stats->crc_sampled,
		 stats->crc_sample_bad);
	b67_rx_dec_summary(rx, "decrypted", &stats->dec);
	b67_rx_dec_summary(rx, "decrypted, management", &stats->dec_mgmt);
	dev_info(rx->cdev, "A-MSDUs of a buffer a subframe: %u, of %u subframes; MPDUs of several buffers taken whole: %u (%u with further descriptors), of %u buffers\n",
		 stats->amsdus, stats->subframes, stats->chains,
		 stats->descs_taken, stats->chain_bufs);
	dev_info(rx->cdev, "not taken: %u buffers without status, %u frames with an overflow, %u of several buffers, %u of a bad length, %u of a bad chanspec, %u without memory; A-MSDUs: %u cut short, %u with a buffer out of order, %u of a layout not known, %u with an error; of those of several buffers and of a layout not known, MPDUs received as one: %u cut short, %u of buffers not known, %u too long, %u bad by the CRC (%u with further descriptors), %u decrypted; not taken with further descriptors: %u\n",
		 stats->empty, stats->overflow, stats->multi, stats->bad_len,
		 stats->bad_chan, stats->no_skb, stats->amsdu_cut,
		 stats->amsdu_order, stats->amsdu_layout, stats->amsdu_errs,
		 stats->chain_cut, stats->chain_marks,
		 stats->chain_long, stats->chain_fcs, stats->descs_fcs,
		 stats->chain_dec, stats->multi_descs);
	if (rx->rxs_on)
		dev_info(rx->cdev, "M2M DMA: status seen 0x%08x, RX-status write index %u, read index %u\n",
			 stats->m2m_seen,
			 bcmn_read32(rx->m2m, B67_RXS_WRITE),
			 bcmn_read32(rx->m2m, B67_RXS_READ));
	if (rx->mgmt)
		b67_rx_summary(rx->mgmt);
}

/*
 * The first step of a down, before the MAC is suspended; on the 802.11be cores
 * after it is [T wl1 #454661-454678 of the capture with multi-link]
 */
void b67_rx_status_stop(struct b67_rx *rx)
{
	if (!rx->rxs_on)
		return;
	if (rx->wl->chip->be) {
		b67_hwa_stop(rx->wl);
		rx->rxs_on = false;
		return;
	}
	b67_rx_ch3(rx, false);
	bcmn_write32(rx->m2m, B67_M2M_INTMASK, 0);
	bcmn_mask32(rx->m2m, B67_RXS_CTL, ~B67_RXS_CTL_EN);
	rx->rxs_on = false;
}

/*
 * With the MAC suspended. The buffers are the engine's until it is disabled, or
 * the core is in reset (b67_rx_release()).
 */
void b67_rx_stop(struct b67_rx *rx)
{
	struct b67_wl *wl = rx->wl;
	u32 status;

	if (!rx->rcv0_on)
		return;
	b67_write32(wl, b67_rx_reg(rx, B67_DMA64_RXCTL), 0);
	if (read_poll_timeout_atomic(b67_read32, status,
				     !(status & B67_DMA64_RXSTAT), 1,
				     B67_RX_STOP_US, false, wl,
				     b67_rx_reg(rx, B67_DMA64_RXSTATUS)))
		dev_err(rx->cdev, "RCV%u not stopped: status 0x%08x\n",
			rx->fifo->nr, status);
	else
		dev_info(rx->cdev, "RCV%u stopped: status 0x%08x\n",
			 rx->fifo->nr, status);
	rx->rcv0_on = false;
	if (rx->mgmt)
		b67_rx_stop(rx->mgmt);
}
