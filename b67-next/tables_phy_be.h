/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_TABLES_PHY_BE_H_
#define B67_TABLES_PHY_BE_H_

#include <linux/kernel.h>
#include <linux/types.h>

/*
 * A program of register writes, for b67_be_run(): 16-bit words, steps of a
 * header with the operation in bits 15:12 and a count n in bits 11:0, then
 *  PW, RW	n times register, value: the PHY's, the radio's
 *  PM, RM	n times register, mask, value: only the bits of the mask change
 *  TAB		id and (words of a cell - 1) << 12, offset, the words of n cells
 *  TABZ	the same without the words: n cells of 0
 *  TABR	the same, the words from b67_be_tabs[] of the third word
 *  DELAY	n microseconds
 *  CALL	the function n of enum b67_be_fn, its argument
 *  SHM, IHR	n times offset, value: shared memory, the PSM's registers by
 *		the object window
 *  D11M	n times offset, mask, value: registers of the 802.11 core
 *  POLL	at most n times: a pause of the fourth word's microseconds, then
 *		until the bits of the second word are those of the third in the
 *		register of the first, with B67_BE_RADIO one of the radio
 *  MEM		the memory of enum b67_be_mem, offset, n values from there on
 *  COPY	n times radio register, mask, another whose bits it takes
 */
enum b67_be_op {
	B67_BE_OP_END,
	B67_BE_OP_PW,
	B67_BE_OP_PM,
	B67_BE_OP_RW,
	B67_BE_OP_RM,
	B67_BE_OP_TAB,
	B67_BE_OP_TABZ,
	B67_BE_OP_DELAY,
	B67_BE_OP_CALL,
	B67_BE_OP_SHM,
	B67_BE_OP_IHR,
	B67_BE_OP_D11M,
	B67_BE_OP_POLL,
	B67_BE_OP_TABR,
	B67_BE_OP_MEM,
	B67_BE_OP_COPY,
};

#define B67_BE_HDR(op, n)	(B67_BE_OP_##op << 12 | (n))
#define B67_BE_PW(n)		B67_BE_HDR(PW, n)
#define B67_BE_PM(n)		B67_BE_HDR(PM, n)
#define B67_BE_RW(n)		B67_BE_HDR(RW, n)
#define B67_BE_RM(n)		B67_BE_HDR(RM, n)
#define B67_BE_TAB(n)		B67_BE_HDR(TAB, n)
#define B67_BE_TABZ(n)		B67_BE_HDR(TABZ, n)
#define B67_BE_TABR(n)		B67_BE_HDR(TABR, n)
#define B67_BE_DELAY(n)		B67_BE_HDR(DELAY, n)
#define B67_BE_CALL(fn)		B67_BE_HDR(CALL, fn)
#define B67_BE_SHM(n)		B67_BE_HDR(SHM, n)
#define B67_BE_IHR(n)		B67_BE_HDR(IHR, n)
#define B67_BE_D11M(n)		B67_BE_HDR(D11M, n)
#define B67_BE_POLL(n)		B67_BE_HDR(POLL, n)
#define B67_BE_MEM(n)		B67_BE_HDR(MEM, n)
#define B67_BE_COPY(n)		B67_BE_HDR(COPY, n)
#define B67_BE_END		B67_BE_HDR(END, 0)

/* In the register of a POLL: the radio's */
#define B67_BE_RADIO		0x8000

/* The functions of phy_be.c that the programs call */
enum b67_be_fn {
	B67_BE_FN_FGC,			/* The forced clock, on or off */
	B67_BE_FN_RESET_CCA,
	B67_BE_FN_RFSEQ,		/* The RF sequencer: enum b67_be_seq */
	B67_BE_FN_RFSEQ_QUIET,		/* The same with the radio kept quiet */
	B67_BE_FN_CLASSIFIER,		/* The PHY's classifier: bits 2:0 */
	B67_BE_FN_CARRIER_SEARCH,	/* Off (1) and on again (0) */
	B67_BE_FN_RCAL,
	B67_BE_FN_RCCAL,
	B67_BE_FN_VCOCAL_DONE,
	B67_BE_FN_AFECAL,
	B67_BE_FN_DCCAL_RUN,		/* The wait in microseconds */
	B67_BE_FN_DCCAL_DCOE,
	B67_BE_FN_TSSI_SAMPLE,		/* The RF core */
	B67_BE_FN_TSSI_SET,		/* The RF core */
	B67_BE_FN_PAIR_CAL,		/* At 160 MHz: the pairs of ADCs */
};

/* The sequences of B67_BE_FN_RFSEQ */
enum b67_be_seq {
	B67_BE_SEQ_RX2TX,
	B67_BE_SEQ_TX2RX,
	B67_BE_SEQ_RESET2RX,
};

/* The memories of MEM */
enum b67_be_mem {
	B67_BE_MEM_PPR,		/* The object window's 0xf, 32-bit words */
	B67_BE_MEM_DSP,		/* The PHY DSP's data, 32-bit words, in bytes */
	B67_BE_MEM_SHMX,	/* 16-bit words, in bytes */
};

/* What there is for a chanspec: programs, each list up to a NULL */
struct b67_be_chanspec {
	u16 chanspec;
	/* The PHY's init, for the chanspec */
	const u16 * const *init;
	/*
	 * A switch to it, from one of the same width and from another width; at
	 * 160 MHz there are none
	 */
	const u16 * const *channel;
	const u16 * const *width;
	/*
	 * What the stock's calibration left on the captured WR3600E: results
	 * of a unit, and registers that it sets up. Of this chanspec or of the
	 * nearest captured one
	 */
	const u16 * const *cal;
	/* After a switch: what other chanspecs' calibrations change beside */
	const u16 * const *rest;
	/* The TX power tables, those of b67_be_power_level() */
	const u16 * const *power;
};

extern const struct b67_be_chanspec b67_be_chanspecs[];
extern const unsigned int b67_be_n_chanspecs;
extern const u16 * const b67_be_tabs[];
/* The ADC's calibration, of RF core 0: up to 80 MHz, and at 160 */
extern const u16 * const b67_be_afe[];
extern const u16 * const b67_be_afe_160[];
/*
 * The parts of B67_BE_FN_PAIR_CAL: before its tries; of a try before the engine
 * and after it, and once the radio is as before; at the end
 */
extern const u16 * const b67_be_pair_begin[];
extern const u16 * const b67_be_pair_try[];
extern const u16 * const b67_be_pair_stop[];
extern const u16 * const b67_be_pair_back[];
extern const u16 * const b67_be_pair_end[];

#endif /* B67_TABLES_PHY_BE_H_ */
