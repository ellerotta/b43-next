// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's status rings: TX status, and the PHY's of received PPDUs
 *
 * Each radio has two M2M DMA cores. The second one, unit 1 at +0x7000 of the
 * window, has an engine for the TX statuses and one for the PHY statuses, which
 * copy them out of the 802.11 core, through the DMA core's channel 3, into a
 * ring of their own in system memory. The driver reads how far an engine wrote
 * from its write index, and gives records back by its read index. Each write
 * index that moves raises the core's interrupt, by a bit of its own [T wl1
 * #1442083-1442093].
 *
 * The PHY status is that of the PPDUs whose frames are in RX FIFO 0. Frames in
 * FIFO 2 have theirs in their buffer (rx.c).
 *
 * The BCM6764 also has a block that takes the indexes of all the rings of the
 * 802.11 core, and their interrupts, in its MLC core (HWA-lite). The stock
 * driver uses it only where its multi-link is on: 4744 accesses in the capture
 * of 1220-2355, none in the four of 1223 without. b67 has the indexes in the
 * 802.11 core, as on the other cores.
 *
 * [pmap]: the stock driver run on a model of the registers with one reply
 * changed, and what it did then.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "b67.h"
#include "dma.h"
#include "m2m.h"
#include "main.h"
#include "rx.h"

#define B67_STS_M2M_UNIT		1

/* The registers of an engine, from B67_STS_TXS or B67_STS_RXS */
#define B67_STS_TXS			0x800
#define B67_STS_RXS			0x900
#define B67_STS_CFG			0x00
#define  B67_STS_CFG_EN			0x00000001
#define  B67_STS_CFG_UNK_40		0x00000040	/* Set by the reset */
#define B67_STS_CTL			0x04
#define  B67_STS_CTL_SIZE		0x3FC00000	/* Of a record, in bytes */
#define  B67_STS_CTL_UNK_3F		0x0000003F
#define  B67_STS_CTL_UNK_STOCK		0x00000001
#define B67_STS_DEBUG			0x0C
/* The stop of the ring waits while one of them is set, for no other [pmap] */
#define  B67_STS_DEBUG_BUSY		0x00003FFE
#define B67_STS_RING_LO			0x10
#define B67_STS_RING_HI			0x14
#define B67_STS_ENTRIES			0x18
#define B67_STS_WRITE			0x1C
#define B67_STS_READ			0x20
#define B67_STS_TEMPLATE		0x24
#define  B67_STS_TEMPLATE_STOCK		0x00000093
#define B67_STS_SRC_LO			0x28
#define B67_STS_SRC_HI			0x2C
#define B67_STS_UNK_44			0x44
#define  B67_STS_UNK_44_STOCK		0x00000002

/* Where the 802.11 core has them, in the addresses of its engines */
#define B67_STS_TXS_SRC			0x940F8000
#define B67_STS_RXS_SRC			0x940F1000

/* The bits of the core's interrupt status and mask */
#define B67_STS_INT_TXS			0x40000000
#define B67_STS_INT_RXS			B67_M2M_INT_RXS

/* Of channel 3 */
#define B67_STS_CH_BURST		0x001C0000
#define B67_STS_CH_WCPD			0x10000000	/* Of its RX control */

/*
 * Whether the 802.11 core hands its statuses to the engines: three bits for
 * each in B67_MMIO_STS [T2 wl1 #330394-330425]. The masks are the bits that do
 * not follow what the register read [pmap: it read 0 and all ones].
 */
#define  B67_STS_ON_TXS			0x0015
#define  B67_STS_ON_TXS_MASK		0x0075
#define  B67_STS_ON_RXS			0x1500
#define  B67_STS_ON_RXS_MASK		0x7500

#define B67_TXS_ENTRIES			1024
#define B67_TXS_SIZE			(B67_TXS_WORDS * sizeof(__le32))
#define  B67_TXS_W0_WRITTEN		BIT(0)	/* Set in every one [L] */
#define B67_TXS_ALLOC			SZ_128K
/* An index is ahead of its record for this long at most, then it is lost */
#define B67_TXS_WRITTEN_US		100

/*
 * A record of the PHY status ring: the words of the RX header from +16 on, with
 * the number of the PPDU, its first MPDU's header, and at +100 what the PHY
 * says. That begins with a length, 40 in every one seen [L].
 */
#define B67_RXS_ENTRIES			2048
#define B67_RXS_SIZE			240
#define B67_RXS_REF			18
#define B67_RXS_PHYS			100
/*
 * In place of that length: there is none. With these two and with 0 the stock
 * driver takes no signal from the record, with 11 others it does [pmap].
 */
#define  B67_RXS_PHYS_NONE		0xFFFF
#define  B67_RXS_PHYS_BAD		0xDEAD
#define B67_RXS_ALLOC			SZ_512K

#define B67_STS_IDLE_US			1000

struct b67_hwa {
	struct bcmn_device *m2m;
	struct device *dma_dev;
	bool on;
	bool bad;
	u32 mask;			/* Of the interrupts, as written */

	__le32 *txs;
	dma_addr_t txs_dma;
	unsigned int txs_wr;		/* The write index, as last read */
	unsigned int txs_rd;		/* Next record */
	unsigned int txs_given;		/* The read index */

	u8 *rxs;
	dma_addr_t rxs_dma;
	unsigned int rxs_wr;
	/* Free running: the records written, and the next to be looked at */
	u32 rxs_seen;
	u32 rxs_at;
	/* That of the PPDU before, of which more MPDUs may come; -1: none */
	int phys_ref;
	bool phys_ok;
	u8 phys[B67_PHYS_LEN];

	unsigned int txs_n;
	unsigned int txs_waits;		/* Records found behind their index */
	unsigned int txs_lost;
	bool txs_waited;		/* For a lost one, at this look */
	unsigned int txs_max;		/* Records at one look */
	unsigned int rxs_n;
	unsigned int rxs_other;		/* Passed over, of no frame */
	unsigned int rxs_dropped;	/* Passed over, as too many waited */
	unsigned int rxs_late;		/* Found behind their index */
};

struct bcmn_device *b67_hwa_alloc(struct b67_wl *wl)
{
	struct bcmn_device *core = wl->core;
	struct b67_hwa *hwa;
	int err = -ENOMEM;

	hwa = kzalloc(sizeof(*hwa), GFP_KERNEL);
	if (!hwa)
		return ERR_PTR(-ENOMEM);
	wl->hwa = hwa;
	hwa->dma_dev = core->dma_dev;
	hwa->m2m = bcmn_find_core_unit(core->bus, BCMN_CORE_M2MDMA,
				       B67_STS_M2M_UNIT);
	if (!hwa->m2m) {
		dev_err(&core->dev, "no second M2M DMA core\n");
		err = -ENODEV;
		goto err_free;
	}
	hwa->txs = dma_alloc_coherent(hwa->dma_dev, B67_TXS_ALLOC,
				      &hwa->txs_dma, GFP_KERNEL);
	if (!hwa->txs)
		goto err_free;
	hwa->rxs = dma_alloc_coherent(hwa->dma_dev, B67_RXS_ALLOC,
				      &hwa->rxs_dma, GFP_KERNEL);
	if (!hwa->rxs)
		goto err_free;
	return hwa->m2m;

err_free:
	b67_hwa_free(wl);
	return ERR_PTR(err);
}

/* With the engines stopped, or their core in reset */
void b67_hwa_free(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;

	if (!hwa)
		return;
	if (hwa->rxs)
		dma_free_coherent(hwa->dma_dev, B67_RXS_ALLOC, hwa->rxs,
				  hwa->rxs_dma);
	if (hwa->txs)
		dma_free_coherent(hwa->dma_dev, B67_TXS_ALLOC, hwa->txs,
				  hwa->txs_dma);
	kfree(hwa);
	wl->hwa = NULL;
}

/* An engine on, with an empty ring [T wl1 #370930-370946, #370960-370976] */
static void b67_sts_start(struct b67_hwa *hwa, u16 regs, u32 src,
			  dma_addr_t ring, unsigned int entries,
			  unsigned int size)
{
	struct bcmn_device *m2m = hwa->m2m;

	bcmn_mask32(m2m, regs + B67_STS_CFG,
		    ~(B67_STS_CFG_EN | B67_STS_CFG_UNK_40));
	bcmn_write32(m2m, regs + B67_STS_SRC_LO, src);
	bcmn_write32(m2m, regs + B67_STS_SRC_HI, 0);
	bcmn_write32(m2m, regs + B67_STS_RING_LO, lower_32_bits(ring));
	bcmn_write32(m2m, regs + B67_STS_RING_HI, 0);
	bcmn_write32(m2m, regs + B67_STS_TEMPLATE, B67_STS_TEMPLATE_STOCK);
	bcmn_set32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL, B67_STS_CH_WCPD);
	bcmn_write32(m2m, regs + B67_STS_WRITE, 0);
	bcmn_write32(m2m, regs + B67_STS_READ, 0);
	bcmn_write32(m2m, regs + B67_STS_ENTRIES, entries);
	bcmn_maskset32(m2m, regs + B67_STS_CTL,
		       ~(B67_STS_CTL_SIZE | B67_STS_CTL_UNK_3F),
		       FIELD_PREP(B67_STS_CTL_SIZE, size) |
		       B67_STS_CTL_UNK_STOCK);
	bcmn_set32(m2m, regs + B67_STS_CFG, B67_STS_CFG_EN);
	bcmn_write32(m2m, regs + B67_STS_UNK_44, B67_STS_UNK_44_STOCK);
}

/*
 * After the PHY's init and before the MAC is enabled, with the core out of
 * reset: both engines, with their channel off while its bursts are set. The
 * interrupts are left masked.
 */
void b67_hwa_init(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;
	struct bcmn_device *m2m = hwa->m2m;

	/* Records of an earlier set-up must not pass for new ones */
	hwa->txs_waited = false;
	memset(hwa->txs, 0, B67_TXS_ENTRIES * B67_TXS_SIZE);
	memset(hwa->rxs, 0, B67_RXS_ENTRIES * B67_RXS_SIZE);
	hwa->txs_wr = 0;
	hwa->txs_rd = 0;
	hwa->txs_given = 0;
	hwa->rxs_wr = 0;
	hwa->rxs_seen = 0;
	hwa->rxs_at = 0;
	hwa->phys_ref = -1;
	hwa->bad = false;
	hwa->mask = 0;

	bcmn_mask32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL, ~B67_DMA64_TXENABLE);
	bcmn_mask32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL, ~B67_DMA64_RXENABLE);
	bcmn_maskset32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL, ~B67_STS_CH_BURST,
		       B67_DMA64_RXBURST_256 | B67_DMA64_RXENABLE);
	bcmn_maskset32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL, ~B67_STS_CH_BURST,
		       B67_DMA64_RXBURST_256 | B67_DMA64_TXENABLE);

	b67_sts_start(hwa, B67_STS_TXS, B67_STS_TXS_SRC, hwa->txs_dma,
		      B67_TXS_ENTRIES, B67_TXS_SIZE);
	b67_maskset16(wl, B67_MMIO_STS, (u16)~B67_STS_ON_TXS_MASK,
		      B67_STS_ON_TXS);
	b67_sts_start(hwa, B67_STS_RXS, B67_STS_RXS_SRC, hwa->rxs_dma,
		      B67_RXS_ENTRIES, B67_RXS_SIZE);
	b67_maskset16(wl, B67_MMIO_STS, (u16)~B67_STS_ON_RXS_MASK,
		      B67_STS_ON_RXS);
	hwa->on = true;

	dev_info(&wl->core->dev, "status engines on: TX status ring at %pad, control 0x%08x; PHY status ring at %pad, control 0x%08x; channel 3 control 0x%08x / 0x%08x, D11 0x7b2 0x%04x\n",
		 &hwa->txs_dma, bcmn_read32(m2m, B67_STS_TXS + B67_STS_CTL),
		 &hwa->rxs_dma, bcmn_read32(m2m, B67_STS_RXS + B67_STS_CTL),
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL),
		 bcmn_read32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL),
		 b67_read16(wl, B67_MMIO_STS));
}

/*
 * An engine off once it is idle, which it is not while its ring is full: what
 * it writes meanwhile is given back unread
 */
static void b67_sts_end(struct b67_wl *wl, u16 regs, const char *name)
{
	struct bcmn_device *m2m = wl->hwa->m2m;
	unsigned int i;
	u32 debug;

	for (i = 0; ; i++) {
		debug = bcmn_read32(m2m, regs + B67_STS_DEBUG);
		bcmn_write32(m2m, regs + B67_STS_READ,
			     bcmn_read32(m2m, regs + B67_STS_WRITE));
		if (!(debug & B67_STS_DEBUG_BUSY))
			break;
		if (i == B67_STS_IDLE_US) {
			dev_err(&wl->core->dev, "%s engine not idle: 0x%08x\n",
				name, debug);
			break;
		}
		udelay(1);
	}
	bcmn_mask32(m2m, regs + B67_STS_CFG, ~B67_STS_CFG_EN);
}

/* With the MAC suspended, before the RX FIFOs [T wl1 #454666-454678] */
void b67_hwa_stop(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;
	struct bcmn_device *m2m = hwa->m2m;

	if (!hwa->on)
		return;
	hwa->on = false;
	hwa->mask = 0;
	bcmn_write32(m2m, B67_M2M_INTMASK, 0);
	b67_sts_end(wl, B67_STS_TXS, "TX status");
	b67_sts_end(wl, B67_STS_RXS, "PHY status");
	bcmn_mask32(m2m, B67_M2M_CH3 + B67_DMA64_TXCTL, ~B67_DMA64_TXENABLE);
	bcmn_mask32(m2m, B67_M2M_CH3 + B67_DMA64_RXCTL, ~B67_DMA64_RXENABLE);
}

static bool b67_sts_irq_ack(struct b67_hwa *hwa, u32 bit)
{
	if (!hwa->on ||
	    !(bcmn_read32(hwa->m2m, B67_M2M_INTSTATUS) & bit))
		return false;
	bcmn_write32(hwa->m2m, B67_M2M_INTSTATUS, bit);
	return true;
}

static void b67_sts_irq_mask(struct b67_hwa *hwa, u32 bit, bool mask)
{
	if (!hwa->on)
		return;
	if (mask)
		hwa->mask &= ~bit;
	else
		hwa->mask |= bit;
	bcmn_write32(hwa->m2m, B67_M2M_INTMASK, hwa->mask);
}

/* In the hard handler of the M2M line: whether a PHY status came */
bool b67_hwa_rxs_irq_ack(struct b67_wl *wl)
{
	return b67_sts_irq_ack(wl->hwa, B67_STS_INT_RXS);
}

void b67_hwa_rxs_irq_mask(struct b67_wl *wl, bool mask)
{
	b67_sts_irq_mask(wl->hwa, B67_STS_INT_RXS, mask);
}

/* In the hard handler of the M2M line: whether a TX status came */
bool b67_txs_irq_ack(struct b67_wl *wl)
{
	return b67_sts_irq_ack(wl->hwa, B67_STS_INT_TXS);
}

void b67_txs_irq_mask(struct b67_wl *wl, bool mask)
{
	b67_sts_irq_mask(wl->hwa, B67_STS_INT_TXS, mask);
}

/*
 * The write index of an engine; that of @entries records before, @old, if it
 * cannot be one, as that of a core that is gone
 */
static unsigned int b67_sts_write(struct b67_wl *wl, u16 regs,
				  unsigned int entries, unsigned int old)
{
	struct b67_hwa *hwa = wl->hwa;
	u32 wr = bcmn_read32(hwa->m2m, regs + B67_STS_WRITE);

	if (wr < entries)
		return wr;
	if (!hwa->bad)
		dev_err(&wl->core->dev, "status engine 0x%x: write index 0x%08x outside the ring\n",
			regs, wr);
	hwa->bad = true;
	return old;
}

/*
 * The next TX status, or NULL. The index is read once all those before it were
 * taken. It may be ahead of the record in memory, whose word 0 is 0 until it
 * is written; that is waited for, as nothing would raise it again. One that
 * does not come is lost, and the look to b67_txs_done() waits for no other: it
 * ends at the next that is not written, which the look after it takes up.
 */
const __le32 *b67_txs_next(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;
	unsigned int i, n;
	const __le32 *e;
	bool lost;

	if (!hwa->on)
		return NULL;
	for (;;) {
		if (hwa->txs_rd == hwa->txs_wr) {
			hwa->txs_wr = b67_sts_write(wl, B67_STS_TXS,
						    B67_TXS_ENTRIES,
						    hwa->txs_wr);
			if (hwa->txs_rd == hwa->txs_wr)
				return NULL;
			n = (hwa->txs_wr - hwa->txs_rd) % B67_TXS_ENTRIES;
			hwa->txs_max = max(hwa->txs_max, n);
		}
		e = hwa->txs + hwa->txs_rd * B67_TXS_WORDS;
		lost = false;
		for (i = 0; !(READ_ONCE(*e) & cpu_to_le32(B67_TXS_W0_WRITTEN));
		     i++) {
			if (hwa->txs_waited)
				return NULL;
			if (i == B67_TXS_WRITTEN_US) {
				hwa->txs_waited = true;
				lost = true;
				break;
			}
			udelay(1);
		}
		hwa->txs_rd = (hwa->txs_rd + 1) % B67_TXS_ENTRIES;
		hwa->txs_n++;
		if (!lost) {
			dma_rmb();
			hwa->txs_waits += !!i;
			return e;
		}
		hwa->txs_lost++;
	}
}

/*
 * Gives back the TX statuses that were taken, their word 0 cleared before.
 * Returns whether the look ended before the index, after a lost one: nothing
 * raises the rest again.
 */
bool b67_txs_done(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;
	bool left = hwa->txs_waited && hwa->txs_rd != hwa->txs_wr;

	hwa->txs_waited = false;
	if (!hwa->on)
		return false;
	if (hwa->txs_given == hwa->txs_rd)
		return left;
	while (hwa->txs_given != hwa->txs_rd) {
		hwa->txs[hwa->txs_given * B67_TXS_WORDS] = 0;
		hwa->txs_given = (hwa->txs_given + 1) % B67_TXS_ENTRIES;
	}
	bcmn_write32(hwa->m2m, B67_STS_TXS + B67_STS_READ, hwa->txs_given);
	return left;
}

/*
 * The new PHY statuses, which are given back at once: the engine comes to where
 * they are after B67_RXS_ENTRIES more, and those that no frame asked for are
 * passed over before. Returns how many are new.
 */
unsigned int b67_hwa_rxs_look(struct b67_wl *wl)
{
	struct b67_hwa *hwa = wl->hwa;
	unsigned int wr, n, waiting;

	if (!hwa->on)
		return 0;
	wr = b67_sts_write(wl, B67_STS_RXS, B67_RXS_ENTRIES, hwa->rxs_wr);
	n = (wr - hwa->rxs_wr) % B67_RXS_ENTRIES;
	if (!n)
		return 0;
	hwa->rxs_wr = wr;
	hwa->rxs_n += n;
	hwa->rxs_seen += n;
	bcmn_write32(hwa->m2m, B67_STS_RXS + B67_STS_READ, wr);
	waiting = hwa->rxs_seen - hwa->rxs_at;
	if (waiting > B67_RXS_ENTRIES / 2) {
		waiting -= B67_RXS_ENTRIES / 2;
		hwa->rxs_at += waiting;
		hwa->rxs_dropped += waiting;
	}
	return n;
}

/*
 * The PHY status of the PPDU @ref, the number that the RX header of its last
 * MPDU has: B67_PHYS_LEN bytes of it, or NULL, as it may come after the first
 * MPDUs of a long PPDU. The core numbers all the PPDUs that it receives, and
 * the ring has those of FIFO 0's frames in that order [L]. A record is cleared
 * once it was looked at, so that one of an earlier lap is not taken for one
 * that is not written yet.
 */
const u8 *b67_hwa_rxs_find(struct b67_wl *wl, u16 ref)
{
	struct b67_hwa *hwa = wl->hwa;
	s16 diff;
	u16 len;
	u8 *e;

	if (hwa->phys_ref == ref)
		return hwa->phys_ok ? hwa->phys : NULL;
	while (hwa->rxs_at != hwa->rxs_seen) {
		e = hwa->rxs + hwa->rxs_at % B67_RXS_ENTRIES * B67_RXS_SIZE;
		if (!READ_ONCE(*(__le32 *)(e + B67_RXS_PHYS))) {
			hwa->rxs_late++;
			break;
		}
		dma_rmb();
		diff = le16_to_cpup((__le16 *)(e + B67_RXS_REF)) - ref;
		if (diff > 0)
			return NULL;
		if (!diff) {
			memcpy(hwa->phys, e + B67_RXS_PHYS, B67_PHYS_LEN);
			len = get_unaligned_le16(hwa->phys);
			hwa->phys_ok = len && len != B67_RXS_PHYS_NONE &&
				       len != B67_RXS_PHYS_BAD;
			hwa->phys_ref = ref;
		} else {
			hwa->rxs_other++;
		}
		WRITE_ONCE(*(__le32 *)(e + B67_RXS_PHYS), 0);
		hwa->rxs_at++;
		if (!diff)
			return hwa->phys_ok ? hwa->phys : NULL;
	}
	return NULL;
}

void b67_hwa_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_hwa *hwa = wl->hwa;

	seq_printf(s, "TX status ring: %u taken, at most %u at one look; %u waited for behind their index, %u lost; index %u, given back to %u\n",
		   READ_ONCE(hwa->txs_n), READ_ONCE(hwa->txs_max),
		   READ_ONCE(hwa->txs_waits), READ_ONCE(hwa->txs_lost),
		   READ_ONCE(hwa->txs_wr), READ_ONCE(hwa->txs_given));
	seq_printf(s, "PHY status ring: %u written, %u of them not of a frame, %u passed over as too many waited; %u times one was behind its index; %u waiting\n",
		   READ_ONCE(hwa->rxs_n), READ_ONCE(hwa->rxs_other),
		   READ_ONCE(hwa->rxs_dropped), READ_ONCE(hwa->rxs_late),
		   READ_ONCE(hwa->rxs_seen) - READ_ONCE(hwa->rxs_at));
	if (!hwa->on)
		return;
	seq_printf(s, "status engines: interrupt status 0x%08x, mask 0x%08x; TX %u/%u, state 0x%08x; PHY %u/%u, state 0x%08x\n",
		   bcmn_read32(hwa->m2m, B67_M2M_INTSTATUS),
		   bcmn_read32(hwa->m2m, B67_M2M_INTMASK),
		   bcmn_read32(hwa->m2m, B67_STS_TXS + B67_STS_WRITE),
		   bcmn_read32(hwa->m2m, B67_STS_TXS + B67_STS_READ),
		   bcmn_read32(hwa->m2m, B67_STS_TXS + B67_STS_DEBUG),
		   bcmn_read32(hwa->m2m, B67_STS_RXS + B67_STS_WRITE),
		   bcmn_read32(hwa->m2m, B67_STS_RXS + B67_STS_READ),
		   bcmn_read32(hwa->m2m, B67_STS_RXS + B67_STS_DEBUG));
}
