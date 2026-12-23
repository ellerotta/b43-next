/* SPDX-License-Identifier: GPL-2.0 */
#ifndef B67_DMA_H_
#define B67_DMA_H_

#include <linux/err.h>

#include "b67.h"

#define B67_DMAIRQ_RDESC_UFLOW		(1 << 13)
#define B67_DMAIRQ_RX_DONE		(1 << 16)

/*** 64-bit DMA Engine. ***/

/* 64-bit DMA controller registers. */
#define B67_DMA64_TXCTL				0x00
#define		B67_DMA64_TXENABLE			0x00000001

#define		B67_DMA64_TXPARITYDISABLE		0x00000800

#define		B67_DMA64_TXMR_2			0x00000040	/* 2 outstanding reads */

/* In TX and RX control: prefetch 16 descriptors, with a threshold of 8 */
#define		B67_DMA64_PREFETCH_16			0x00600000
#define		B67_DMA64_PREFETCH_THRESH_8		0x03000000
/* In both: descriptors fetched coherently, only if the core is so */
#define		B67_DMA64_COHERENT			0x04000000
#define B67_DMA64_TXINDEX				0x04
#define B67_DMA64_TXRINGLO				0x08
#define B67_DMA64_TXRINGHI				0x0C
#define B67_DMA64_TXSTATUS				0x10

#define		B67_DMA64_TXSTAT			0xF0000000

#define B67_DMA64_TXERROR				0x14

#define B67_DMA64_RXCTL				0x20
#define		B67_DMA64_RXENABLE			0x00000001
#define		B67_DMA64_RXFROFF_MASK		0x000000FE

#define		B67_DMA64_RXPARITYDISABLE		0x00000800

#define		B67_DMA64_RXBURST_128			0x000C0000	/* 128-byte bursts */
#define		B67_DMA64_RXBURST_256			0x00100000
/* The BCM6764's: 8 bits, and one more for an offset over 127 */
#define		B67_DMA64_RXFROFF_BE_MASK		0x000001FE
#define		B67_DMA64_RXFROFF_EXT			0x08000000

#define B67_DMA64_RXINDEX				0x24
#define B67_DMA64_RXRINGLO				0x28
#define B67_DMA64_RXRINGHI				0x2C
#define B67_DMA64_RXSTATUS				0x30
#define		B67_DMA64_RXSTAT			0xF0000000	/* 0: disabled */

/* 64-bit DMA descriptor. */
struct b67_dmadesc64 {
	__le32 control0;
	__le32 control1;
	__le32 address_low;
	__le32 address_high;
} __packed;
#define B67_DMA64_DCTL0_DTABLEEND		0x10000000
#define B67_DMA64_DCTL0_IRQ			0x20000000
#define B67_DMA64_DCTL0_FRAMEEND		0x40000000
#define B67_DMA64_DCTL0_FRAMESTART		0x80000000
#define B67_DMA64_DCTL1_BYTECNT			0x00007FFF	/* dma.md 6.1 */
#define B67_DMA64_DCTL1_COHERENT		0x00020000

/* A descriptor of a buffer below 4 GiB, in the order of its words */
static inline void b67_dma_desc_fill(struct b67_dmadesc64 *d, u32 ctl0,
				     u32 ctl1, u32 addr)
{
	d->control0 = cpu_to_le32(ctl0);
	d->control1 = cpu_to_le32(ctl1);
	d->address_low = cpu_to_le32(addr);
	d->address_high = 0;
}

#endif /* B67_DMA_H_ */
