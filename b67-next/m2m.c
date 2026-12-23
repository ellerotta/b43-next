// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The M2M DMA core of the 802.11ax SoCs
 *
 * Its channel 2 copies from system memory into the second slave port of the
 * 802.11 core it belongs to. It is a dma64 engine of which no ring is used: the
 * driver writes both addresses and starts each copy by hand.
 *
 * The BCM6764 has two of these cores for each radio. Unit 0 copies the records,
 * by the same registers; unit 1 has the status rings (rx.c).
 */

#include <linux/iopoll.h>
#include <linux/kernel.h>

#include "b67.h"
#include "dma.h"
#include "m2m.h"

/* In the transmit index of channel 2, with the length */
#define B67_M2M_COPY_BUSY		0x80000000
#define B67_M2M_COPY_UNK_4000		0x00004000	/* Set for every copy */

#define B67_M2M_COPY_TIMEOUT_US		1000

/* Channels 2 and 3 of unit 0 of the 802.11be cores */
#define B67_M2M_BURST_512		0x00140000	/* Inferred */
#define B67_M2M_RX_UNK_10000000		0x10000000
#define B67_M2M_CH3_INTMASK		0x04C

static int b67_m2m_wait(struct bcmn_device *m2m)
{
	u32 val;
	int err;

	err = read_poll_timeout_atomic(bcmn_read32, val,
				       !(val & B67_M2M_COPY_BUSY), 1,
				       B67_M2M_COPY_TIMEOUT_US, false, m2m,
				       B67_M2M_CH2 + B67_DMA64_TXINDEX);
	if (err)
		dev_err(&m2m->dev, "M2M copy not done: 0x%08x\n", val);
	return err;
}

static void b67_m2m_be_channel(struct bcmn_device *m2m, u16 intmask, u16 ch)
{
	bcmn_write32(m2m, intmask, 0);
	bcmn_set32(m2m, ch + B67_DMA64_TXCTL,
		   B67_M2M_BURST_512 | B67_DMA64_TXENABLE);
	bcmn_set32(m2m, ch + B67_DMA64_RXCTL,
		   B67_M2M_RX_UNK_10000000 | B67_M2M_BURST_512 |
		   B67_DMA64_RXENABLE);
}

/*
 * The channels that copy, of unit 0 after its reset [T wl1 #10315-10324]. The
 * stock driver writes the upper halves of the addresses and the receive index
 * once, before the first copy, 0 each [T wl1 #394692-394694].
 */
void b67_m2m_be_init(struct bcmn_device *m2m)
{
	b67_m2m_be_channel(m2m, B67_M2M_CH2_INTMASK, B67_M2M_CH2);
	b67_m2m_be_channel(m2m, B67_M2M_CH3_INTMASK, B67_M2M_CH3);
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_TXRINGHI, 0);
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_RXRINGHI, 0);
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_RXINDEX, 0);
}

/* To @dst in the addresses of the engine; has ended on return */
int b67_m2m_copy(struct bcmn_device *m2m, u32 dst, dma_addr_t src, u32 len)
{
	int err;

	err = b67_m2m_wait(m2m);
	if (err)
		return err;
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_RXRINGLO, dst);
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_TXRINGLO,
		     lower_32_bits(src));
	bcmn_write32(m2m, B67_M2M_CH2 + B67_DMA64_TXINDEX,
		     B67_M2M_COPY_BUSY | B67_M2M_COPY_UNK_4000 | len);
	return b67_m2m_wait(m2m);
}
