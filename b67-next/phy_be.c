// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The PHY of the BCM6764: rev 138 with the 20715 radio at 5 GHz, rev 136 with
 * the 20713 one at 2.4 GHz
 *
 * What the stock driver writes is known register by register, with the masks
 * of its code (docs/bcm6764.md); what most registers are is not. So an init is
 * a program of tables_phy_be.c, and only the parts whose working is understood
 * are functions here. [T n]: record n of the capture of 2026-12-23 18:03, wl1
 * if not named; [D f]: the stock's function f.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_ax.h"
#include "tables_phy_be.h"

/* The PHY DSP's data memory, from the radio's window on */
#define B67_BE_DSP_DATA			0x6080000
#define B67_BE_DSP_DATA_LEN		0x4000

/* The object window's memory of the TX power by rate [D wlc_phy_set_hwppr_*] */
#define B67_BE_OBJ_PPR			0xf
#define B67_BE_OBJ_IHR			3

/* The chanspec, for the microcode and for the CM7 [T 266264-266275] */
#define B67_BE_SHM_CHANSPEC		0x00a0
#define B67_BE_SHMX_CHANSPEC		0x0062

/*
 * The power of the responses, a byte in 0.25 dB below the target, in the
 * blocks of the 8 OFDM rates and of the 4 CCK ones: a word for each bandwidth
 * from 20 MHz on [T 343501-343569], [T wl0 #655660]
 */
#define B67_BE_SHM_RSP_OFDM(n, bw)	(0x054a + 0x20 * (n) + 2 * (bw))
#define B67_BE_SHM_RSP_CCK(n, bw)	(0x064a + 0x22 * (n) + 2 * (bw))
#define B67_BE_RSP_NO_CCK		0x7e	/* At 5 GHz */

/* The PHY's and the radio's registers of an RF core */
static u16 b67_be_co(unsigned int core)
{
	return core * B67_PHY_AX_CORE_STRIDE;
}

static const struct b67_be_chanspec *b67_be_find(u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < b67_be_n_chanspecs; i++)
		if (b67_be_chanspecs[i].chanspec == chanspec)
			return &b67_be_chanspecs[i];
	return NULL;
}

/* A pause of a sequence: an init has thousands, some of milliseconds */
static void b67_be_pause(unsigned int us)
{
	if (us > 10)
		usleep_range(us, us + us / 4 + 20);
	else if (us)
		udelay(us);
}

/**************************************************
 * The sequences
 **************************************************/

/* [D wlc_bmac_phyclk_fgc] */
static void b67_be_fgc(struct b67_wl *wl, bool on)
{
	struct bcmn_device *core = wl->core;
	u32 v = bcmn_aread32(core, BCMN_IOCTL) & ~BCMN_IOCTL_FGC;

	bcmn_awrite32(core, BCMN_IOCTL, v | (on ? BCMN_IOCTL_FGC : 0));
}

/* The forced clock and bit 2 of WEPCTL, around what needs both */
static u16 b67_be_fgc_begin(struct b67_wl *wl)
{
	u16 wepctl = b67_read16(wl, B67_MMIO_WEPCTL);

	b67_be_fgc(wl, true);
	udelay(1);
	b67_write16(wl, B67_MMIO_WEPCTL, wepctl | B67_WEPCTL_UNK_0004);
	return wepctl;
}

static void b67_be_fgc_end(struct b67_wl *wl, u16 wepctl)
{
	b67_write16(wl, B67_MMIO_WEPCTL, wepctl & ~B67_WEPCTL_UNK_0004);
	b67_be_fgc(wl, false);
}

/* [D wlc_phy_resetcca_acphy], [T 804236-804254] */
static void b67_be_reset_cca(struct b67_wl *wl)
{
	u16 wepctl = b67_be_fgc_begin(wl);

	udelay(1);
	b67_phy_set(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	udelay(1);
	b67_phy_clear(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	udelay(10);
	b67_be_fgc_end(wl, wepctl);
	udelay(2);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_TROVER);
}

/*
 * Until the bits of @mask are @val, at most @tries looks, each @us after the
 * one before. One that does not end is counted and logged; the stock driver
 * goes on then, and so do the programs.
 */
static int b67_be_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val,
		       unsigned int us, unsigned int tries)
{
	bool radio = reg & B67_BE_RADIO;
	u16 v = 0;

	reg &= ~B67_BE_RADIO;
	while (tries--) {
		v = radio ? b67_radio_read(wl, reg) : b67_phy_read(wl, reg);
		if ((v & mask) == val)
			return 0;
		b67_be_pause(us);
	}
	wl->phy_be->timeouts++;
	dev_warn(&wl->core->dev, "PHY: %s register 0x%04x stays 0x%04x, not 0x%04x of 0x%04x\n",
		 radio ? "radio" : "PHY", reg, v, val, mask);
	return -ETIMEDOUT;
}

/* The sequences, bits of P 0x402 [T 759638], [T 818773], [T 824731] */
#define B67_BE_RFSEQ_RX2TX		0x0001
#define B67_BE_RFSEQ_TX2RX		0x0002
#define B67_BE_RFSEQ_RESET2RX		0x0020

/*
 * One sequence of the RF sequencer under the forced clock, with bits 1:0 of
 * the table gate's register set around it. Stock waits up to 200 ms
 * [D wlc_phy_force_rfseq_acphy], [T 759628-759655].
 */
static int b67_be_rfseq(struct b67_wl *wl, u16 trigger)
{
	const u16 gate = B67_PHY_AX_TBL_GATE_LOCK | B67_PHY_AX_TBL_GATE_BIT0;
	u16 mode, was, wepctl;
	int err;

	b67_phy_read(wl, 0x0480);
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	was = b67_phy_read(wl, B67_PHY_AX_TBL_GATE) & gate;
	wepctl = b67_be_fgc_begin(wl);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	udelay(10);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE,
		    B67_PHY_AX_RFSEQ_MODE_CORES | B67_PHY_AX_RFSEQ_MODE_TROVER);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_TRIGGER, trigger);
	err = b67_be_poll(wl, B67_PHY_AX_RFSEQ_STATUS, trigger, 0, 10, 20000);
	b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE, gate, was);
	udelay(1);
	b67_be_fgc_end(wl, wepctl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	return err;
}

/*
 * The sequences to TX and back to RX with the TX path of both cores
 * held in reset by overrides [D wlc_phy_force_rfseq_noLoleakage_acphy],
 * [T 824970-825090]
 */
static void b67_be_rfseq_quiet(struct b67_wl *wl)
{
	bool is_2g = b67_band_2g(wl);
	u16 saved[B67_PHY_AX_CORES];
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		saved[core] = b67_phy_read(wl, 0x073e + b67_be_co(core));
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_rmw(wl, 0x073e + b67_be_co(core), 0x14e0, 0x1480);
	for (core = 0; is_2g && core < B67_PHY_AX_CORES; core++) {
		b67_phy_set(wl, 0x0720 + b67_be_co(core), 0x0002);
		b67_phy_clear(wl, 0x0728 + b67_be_co(core), 0x0002);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x073e + b67_be_co(core), 0x1c00);
	b67_phy_set(wl, 0x0406, 0x0008);
	b67_phy_clear(wl, 0x0406, 0xf000);
	b67_be_rfseq(wl, B67_BE_RFSEQ_RX2TX);
	b67_be_rfseq(wl, B67_BE_RFSEQ_TX2RX);
	for (core = 0; is_2g && core < B67_PHY_AX_CORES; core++)
		b67_phy_clear(wl, 0x0720 + b67_be_co(core), 0x0002);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x073e + b67_be_co(core), 0);
	b67_phy_clear(wl, 0x0406, 0x0008);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x073e + b67_be_co(core), saved[core]);
}

/* What the receiver looks for: CCK, OFDM, ... [D phy_ac_rxgcrs_sel_classifier] */
static void b67_be_classifier(struct b67_wl *wl, u16 classes)
{
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL,
		      (b67_phy_read(wl, B67_PHY_AX_CLASSCTL) & ~0x0007) |
		      classes);
}

/*
 * The receiver kept in the search for a carrier, or let go: with no class but
 * bit 2, then all of the band. The registers from 0x167e and 0x33a on are of
 * the wider 5 GHz PHY's subbands [I]
 * [D phy_ac_rxgcrs_stay_in_carriersearch], [T 825492], [T wl0 #549388].
 */
static void b67_be_carrier_search(struct b67_wl *wl, bool stay)
{
	static const u16 regs[] = {
		0x167d, 0x167c, 0x167f, 0x167e, 0x17e1, 0x17e2, 0x17e3, 0x17e4,
	};
	bool is_2g = b67_band_2g(wl);
	unsigned int core, i, n = is_2g ? 2 : ARRAY_SIZE(regs);
	u16 cca = stay ? 0 : 0xffff;

	b67_be_classifier(wl, stay ? 0x0004 : is_2g ? 0x0007 : 0x0006);
	b67_phy_rmw(wl, 0x1140, 0x0003, stay ? 0 : 0x0003);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < n; i++)
			b67_phy_rmw(wl, regs[i] + b67_be_co(core), 0x0010,
				    stay ? 0 : 0x0010);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_rmw(wl, 0x06d4 + b67_be_co(core), 0x4000,
			    stay ? 0x4000 : 0);
	for (i = 1; !is_2g && i < 4; i++)
		b67_phy_write(wl, B67_PHY_AX_CCA_OFF + i, cca);
	b67_phy_write(wl, B67_PHY_AX_CCA_OFF, cca);
}

/* The cells of a table: 32-bit ones high half first, the wider in one register */
static void b67_be_table(struct b67_wl *wl, u16 id, u16 offset, unsigned int n,
			 const u16 *words)
{
	unsigned int per = (id >> 12) + 1, i, w;
	u16 gate = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);

	/* A program may hold the gate around it */
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	b67_phy_write(wl, B67_PHY_AX_TABLE_ID, id & 0x0fff);
	b67_phy_write(wl, B67_PHY_AX_TABLE_OFFSET, offset);
	for (i = 0; i < n; i++) {
		if (per == 2)
			b67_phy_write(wl, B67_PHY_AX_TABLE_DATA_HI,
				      words ? words[1] : 0);
		b67_phy_write(wl, per > 2 ? B67_PHY_AX_TABLE_DATA_WIDE :
					    B67_PHY_AX_TABLE_DATA_LO,
			      words ? words[0] : 0);
		for (w = 1; per > 2 && w < per; w++)
			b67_write16(wl, B67_MMIO_PHY_DATA, words ? words[w] : 0);
		if (words)
			words += per;
	}
	b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK,
		    gate & B67_PHY_AX_TBL_GATE_LOCK);
}

/**************************************************
 * The measurements of an init
 **************************************************/

/*
 * The radio's reference resistor: the code of bits 7:2 when bit 1 says that it
 * is there, within 100 ms, else 0x2d, as for one out of its range
 * [D sub_11f968], [T 760404-760463]
 */
static void b67_be_rcal(struct b67_wl *wl)
{
	u16 code = 0x2d, v = 0;
	unsigned int i;

	b67_radio_set(wl, 0x0890, 0x0100);
	b67_radio_set(wl, 0x091e, 0x8000);
	b67_radio_set(wl, 0x03e9, 0x0001);
	b67_radio_set(wl, 0x0813, 0x0080);
	b67_radio_set(wl, 0x087c, 0x0001);
	for (i = 0; i < 100; i++) {
		b67_be_pause(1000);
		v = b67_radio_read(wl, 0x087c);
		if (v & 0x0002)
			break;
	}
	v = v >> 2 & 0x3f;
	if (i < 100 && v >= 0x2a && v <= 0x3a)
		code = v;
	else
		dev_warn(&wl->core->dev, "radio: no resistor calibration\n");
	wl->phy_be->rcal = code;
	b67_radio_rmw(wl, 0x083d, 0x007f, code);
	b67_radio_clear(wl, 0x0815, 0x0008);
	b67_radio_set(wl, 0x0815, 0x0010);
	b67_radio_rmw(wl, 0x083c, 0x003f, code);
	b67_radio_clear(wl, 0x03e9, 0x0001);
	b67_radio_clear(wl, 0x087c, 0x0001);
	b67_radio_clear(wl, 0x0813, 0x0080);
	b67_radio_clear(wl, 0x091e, 0x8000);
	b67_radio_clear(wl, 0x0890, 0x0100);
}

/*
 * The radio's RC time constant, for the filters of both cores: two counters
 * at the crystal's 80 MHz give their code, 0x1360 if they do not come. They
 * came within 0.6 ms each time; stock waits up to 1 s, this up to 0.1 s
 * [D sub_122538], [T 760464-760659]
 */
#define B67_BE_RCCAL_TRIES		1000
static void b67_be_rccal(struct b67_wl *wl)
{
	static const u16 regs[] = { 0x0086, 0x007e, 0x004c, 0x0042 };
	static const u16 codes[] = { 0x0085, 0x0049, 0x004a };
	u16 saved[B67_PHY_AX_CORES][ARRAY_SIZE(regs)];
	unsigned int core, i;
	u32 code = 0x1360;
	u16 from, to;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			saved[core][i] = b67_radio_read(wl, regs[i] +
							b67_be_co(core));
	b67_radio_clear(wl, 0x03fe, 0x0001);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_radio_set(wl, 0x0086 + co, 0x0001);
		b67_radio_clear(wl, 0x007e + co, 0x0002);
		b67_radio_set(wl, 0x0086 + co, 0x0002);
		b67_radio_clear(wl, 0x007e + co, 0x0001);
		b67_radio_set(wl, 0x004c + co, 0x0004);
		b67_radio_clear(wl, 0x0042 + co, 0x0001);
		b67_radio_set(wl, 0x004c + co, 0x0002);
		b67_radio_clear(wl, 0x0042 + co, 0x0002);
	}
	b67_radio_set(wl, 0x0890, 0x0100);
	b67_radio_rmw(wl, 0x02ee, 0x00fc, 0x0054);
	b67_radio_rmw(wl, 0x02f0, 0x00b0, 0x0080);
	b67_radio_rmw(wl, 0x02ee, 0xff00, 0x1c00);
	b67_radio_write(wl, 0x02ef, 0x022d);
	b67_radio_clear(wl, 0x02f0, 0x0001);
	udelay(1);
	b67_radio_set(wl, 0x02f0, 0x0001);
	b67_be_pause(200);
	b67_radio_clear(wl, 0x02ee, 0x0001);
	b67_be_pause(100);
	b67_radio_set(wl, 0x02ee, 0x0001);
	for (i = 0; i < B67_BE_RCCAL_TRIES; i++) {
		b67_be_pause(100);
		if (b67_radio_read(wl, 0x02f3) & 0x0001)
			break;
	}
	from = b67_radio_read(wl, 0x02f4);
	to = b67_radio_read(wl, 0x02f2);
	if (i < B67_BE_RCCAL_TRIES) {
		code = ((to - from) & 0x1fff) * 0x153af / (80000000 >> 12);
		code += code / 4;
	} else {
		dev_warn(&wl->core->dev, "radio: no RC calibration\n");
	}
	wl->phy_be->rccal = code;
	b67_radio_clear(wl, 0x02f0, 0x0001);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			b67_radio_write(wl, regs[i] + b67_be_co(core),
					saved[core][i]);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(codes); i++)
			b67_radio_write(wl, codes[i] + b67_be_co(core), code);
	b67_radio_clear(wl, 0x0890, 0x0100);
}

/* The PLL's lock [D wlc_phy_radio2071x_vcocal_isdone], [T 818170] */
static int b67_be_vcocal_done(struct b67_wl *wl)
{
	int err;

	udelay(10);
	err = b67_be_poll(wl, B67_BE_RADIO | 0x0840, 0x0001, 0x0001, 10, 10);
	b67_radio_set(wl, 0x083e, 0x0040);
	b67_radio_clear(wl, 0x082a, 0x0001);
	b67_radio_set(wl, 0x082a, 0x0001);
	b67_radio_clear(wl, 0x0890, 0x0200);
	return err;
}

static void b67_be_run(struct b67_wl *wl, const u16 *p, u16 co, int *err);

/*
 * The calibration of the ADCs, both of each core: the program runs it with
 * the radio's registers of the list put aside, then its results go from three
 * registers, the first ADC's in bits 5:0 and the second's in 13:8, to where
 * they are used [D wlc_phy_radio2071x_afe_cal_main], [T 818658-819767]
 */
static void b67_be_afecal(struct b67_wl *wl, int *err)
{
	static const u16 regs[] = {
		0x00fc, 0x0118, 0x008d, 0x011b, 0x00d0, 0x00c1, 0x00c2, 0x00a2,
		0x001c, 0x00b0, 0x0068, 0x00bf, 0x0069, 0x009f, 0x00a0, 0x01fb,
		0x0005, 0x01df, 0x002d, 0x0018, 0x0043, 0x004c, 0x004d, 0x00a3,
		0x00a4, 0x00a5, 0x00a7,
	};
	static const u16 bbmult[] = { 0x0063, 0x0073, 0x0067, 0x0077 };
	u16 saved[B67_PHY_AX_CORES][ARRAY_SIZE(regs)];
	unsigned int core, i;

	b67_be_rfseq(wl, B67_BE_RFSEQ_RX2TX);
	/* Nothing transmitted: the baseband multipliers, which come back after */
	for (i = 0; i < ARRAY_SIZE(bbmult); i++)
		b67_be_table(wl, 0x32, bbmult[i], 1, NULL);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			saved[core][i] = b67_radio_read(wl, regs[i] +
							b67_be_co(core));
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_afe[0], b67_be_co(core), err);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			b67_radio_write(wl, regs[i] + b67_be_co(core),
					saved[core][i]);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);
		u16 a, b, c;

		b67_radio_set(wl, 0x00a5 + co, 0x0180);
		b67_radio_set(wl, 0x00c1 + co, 0x00fc);
		a = b67_radio_read(wl, 0x0065 + co);
		b = b67_radio_read(wl, 0x0088 + co);
		c = b67_radio_read(wl, 0x0096 + co);
		b67_radio_rmw(wl, 0x00a8 + co, 0x003f, a & 0x3f);
		b67_radio_rmw(wl, 0x00a7 + co, 0x0fff,
			      (b & 0x3f) << 6 | (c & 0x3f));
		b67_radio_rmw(wl, 0x00ab + co, 0x003f, a >> 8 & 0x3f);
		b67_radio_rmw(wl, 0x00aa + co, 0x0fff,
			      (b >> 8 & 0x3f) << 6 | (c >> 8 & 0x3f));
		b67_radio_set(wl, 0x00a3 + co, 0x0100);
	}
}

/*
 * The engine that measures the DC offsets, once: whether the @n registers of
 * each core, which have a bit for a gain, are all ones after it
 */
static bool b67_be_dccal_once(struct b67_wl *wl, const u16 *done,
			      unsigned int n, unsigned int us)
{
	unsigned int core, i;
	bool ok = true;

	b67_phy_set(wl, 0x0164, 0x8000);
	udelay(10);
	b67_phy_clear(wl, 0x0164, 0x8000);
	b67_be_pause(us);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < n; i++)
			ok &= b67_phy_read(wl, done[i] + b67_be_co(core)) ==
			      0xffff;
	return ok;
}

/* Stock tries it 7 times [D phy_ac_dccal], and goes on without a result */
#define B67_BE_DCCAL_TRIES		7

static void b67_be_dccal_failed(struct b67_wl *wl, const char *what)
{
	wl->phy_be->timeouts++;
	dev_warn(&wl->core->dev, "PHY: no DC offsets of the %s\n", what);
}

/* Of the ADCs [T 823192-823240] */
static void b67_be_dccal_run(struct b67_wl *wl, unsigned int us)
{
	static const u16 done[] = { 0x0759, 0x075a, 0x35a0, 0x35a1 };
	unsigned int i, core;

	for (i = 0; i < B67_BE_DCCAL_TRIES; i++) {
		if (b67_be_dccal_once(wl, done, ARRAY_SIZE(done), us))
			return;
		for (core = 0; core < B67_PHY_AX_CORES; core++) {
			b67_phy_set(wl, 0x0754 + b67_be_co(core), 0x0001);
			b67_phy_clear(wl, 0x0754 + b67_be_co(core), 0x0001);
		}
	}
	b67_be_dccal_failed(wl, "ADCs");
}

/*
 * The digital rest of it [D phy_ax_dccal_digcorr_dcoe], [T 823241-823430]:
 * 0.7 ms at 80 MHz, 0.3 ms below
 */
static void b67_be_dccal_dcoe(struct b67_wl *wl, u16 chanspec)
{
	static const u16 done[] = { 0x1760, 0x1761, 0x1762, 0x176e };
	unsigned int us = b67_chanspec_bw(chanspec) >= 2 ? 700 : 300;
	unsigned int core, i;
	bool ok = false;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_phy_clear(wl, 0x0754 + co, 0x0010);
		b67_phy_clear(wl, 0x07ce + co, 0x0001);
		b67_phy_set(wl, 0x07cf + co, 0x2000);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_radio_set(wl, 0x01f6 + co, 0x0002);
		b67_radio_set(wl, 0x001a + co, 0x0002);
		b67_phy_set(wl, 0x0745 + co, 0x0004);
		b67_phy_set(wl, 0x0745 + co, 0x0001);
		b67_phy_clear(wl, 0x07c7 + co, 0x8000);
	}
	for (i = 0; i < B67_BE_DCCAL_TRIES && !ok; i++) {
		for (core = 0; core < B67_PHY_AX_CORES; core++) {
			b67_phy_set(wl, 0x07cd + b67_be_co(core), 0x8000);
			b67_phy_clear(wl, 0x07cd + b67_be_co(core), 0x8000);
		}
		ok = b67_be_dccal_once(wl, done, ARRAY_SIZE(done), us);
	}
	if (!ok)
		b67_be_dccal_failed(wl, "gains");
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_set(wl, 0x0754 + b67_be_co(core), 0x0010);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_radio_set(wl, 0x01f6 + co, 0x0002);
		b67_radio_set(wl, 0x001a + co, 0x0002);
		b67_phy_clear(wl, 0x0745 + co, 0x0001);
		b67_phy_set(wl, 0x07c7 + co, 0x8000);
	}
}

/*
 * The transmitter's power detector without a signal: the mean of 8 samples of
 * 10 bits, signed [D wlc_phy_poll_samps_acphy], [T 825604-825788]
 */
static void b67_be_tssi_sample(struct b67_wl *wl, unsigned int core)
{
	unsigned int i, c;
	int sum = 0;

	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_write(wl, 0x0739 + b67_be_co(c), 0x0080);
		b67_phy_write(wl, 0x073a + b67_be_co(c), 0x0080);
		b67_phy_write(wl, 0x0725 + b67_be_co(c), 0x0204);
	}
	udelay(1);
	for (c = B67_PHY_AX_CORES; c--; ) {
		b67_phy_write(wl, 0x0725 + b67_be_co(c), 0);
		b67_phy_write(wl, 0x073a + b67_be_co(c), 0x0080);
		b67_phy_write(wl, 0x0739 + b67_be_co(c), 0);
	}
	udelay(1);
	b67_be_pause(100);
	for (i = 0; i < 8; i++) {
		b67_phy_set(wl, 0x0395, 0x0004);
		b67_phy_write(wl, 0x0394, 0x0110 + core);
		b67_phy_write(wl, 0x0393, 0x8000);
		b67_phy_set(wl, 0x06b4 + b67_be_co(core), 0x0001);
		b67_be_pause(50);
		b67_phy_clear(wl, 0x06b4 + b67_be_co(core), 0x0001);
		sum += sign_extend32(b67_phy_read(wl, 0x0648 + b67_be_co(core)),
				     9);
		b67_phy_clear(wl, 0x0395, 0x0004);
	}
	wl->phy_be->tssi[core] = sum >> 3;
}

static void b67_be_tssi_set(struct b67_wl *wl, unsigned int core)
{
	static const u16 regs[] = {
		0x0645, 0x1ea9, 0x064c, 0x06b6, 0x1eaa, 0x1eab, 0x06bf, 0x1eac,
		0x26cb, 0x26cc,
	};
	u16 v = wl->phy_be->tssi[core] & 0x03ff;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		b67_phy_rmw(wl, regs[i] + b67_be_co(core), 0x03ff, v);
}

/**************************************************
 * The programs
 **************************************************/

/* n values of a memory from @offset on; how many words they take */
static unsigned int b67_be_mem(struct b67_wl *wl, u16 mem, u16 offset,
			       unsigned int n, const u16 *v)
{
	unsigned int i;

	switch (mem) {
	case B67_BE_MEM_PPR:
		for (i = 0; i < n; i++)
			b67_shm_write32(wl, B67_BE_OBJ_PPR, offset + i,
					v[2 * i] | (u32)v[2 * i + 1] << 16);
		return 2 * n;
	case B67_BE_MEM_DSP:
		for (i = 0; i < n; i++)
			writel(v[2 * i] | (u32)v[2 * i + 1] << 16,
			       wl->phy_be->dsp + offset + 4 * i);
		return 2 * n;
	case B67_BE_MEM_SHMX:
		for (i = 0; i < n; i++)
			b67_shmx_write16(wl, offset + 2 * i, v[i]);
		return n;
	}
	return 0;
}

static void b67_be_call(struct b67_wl *wl, unsigned int fn, u16 arg, int *err)
{
	switch (fn) {
	case B67_BE_FN_FGC:
		b67_be_fgc(wl, arg);
		break;
	case B67_BE_FN_RESET_CCA:
		b67_be_reset_cca(wl);
		break;
	case B67_BE_FN_RFSEQ:
		b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX);
		break;
	case B67_BE_FN_RFSEQ_QUIET:
		b67_be_rfseq_quiet(wl);
		break;
	case B67_BE_FN_CLASSIFIER:
		b67_be_classifier(wl, arg);
		break;
	case B67_BE_FN_CARRIER_SEARCH:
		b67_be_carrier_search(wl, arg);
		break;
	case B67_BE_FN_RCAL:
		b67_be_rcal(wl);
		break;
	case B67_BE_FN_RCCAL:
		b67_be_rccal(wl);
		break;
	case B67_BE_FN_VCOCAL_DONE:
		if (b67_be_vcocal_done(wl))
			*err = -EIO;
		break;
	case B67_BE_FN_AFECAL:
		b67_be_afecal(wl, err);
		break;
	case B67_BE_FN_DCCAL_RUN:
		b67_be_dccal_run(wl, arg);
		break;
	case B67_BE_FN_DCCAL_DCOE:
		b67_be_dccal_dcoe(wl, wl->phy_be->chanspec);
		break;
	case B67_BE_FN_TSSI_SAMPLE:
		b67_be_tssi_sample(wl, arg);
		break;
	case B67_BE_FN_TSSI_SET:
		b67_be_tssi_set(wl, arg);
		break;
	}
}

/*
 * A program (tables_phy_be.h), its PHY and radio registers from @co on. *err
 * is set if the radio's PLL does not lock; it goes on to the end all the same,
 * so that what it began is ended.
 */
static void b67_be_run(struct b67_wl *wl, const u16 *p, u16 co, int *err)
{
	unsigned int n;
	u16 op;

	for (;;) {
		op = *p >> 12;
		n = *p++ & 0x0fff;
		switch (op) {
		case B67_BE_OP_END:
			return;
		case B67_BE_OP_PW:
			for (; n--; p += 2)
				b67_phy_write(wl, p[0] + co, p[1]);
			break;
		case B67_BE_OP_PM:
			for (; n--; p += 3)
				b67_phy_rmw(wl, p[0] + co, p[1], p[2]);
			break;
		case B67_BE_OP_RW:
			for (; n--; p += 2)
				b67_radio_write(wl, p[0] + co, p[1]);
			break;
		case B67_BE_OP_RM:
			for (; n--; p += 3)
				b67_radio_rmw(wl, p[0] + co, p[1], p[2]);
			break;
		case B67_BE_OP_COPY:
			for (; n--; p += 3)
				b67_radio_rmw(wl, p[0] + co, p[1],
					      b67_radio_read(wl, p[2] + co) &
					      p[1]);
			break;
		case B67_BE_OP_TAB:
			b67_be_table(wl, p[0], p[1], n, p + 2);
			p += 2 + n * ((p[0] >> 12) + 1);
			break;
		case B67_BE_OP_TABZ:
			b67_be_table(wl, p[0], p[1], n, NULL);
			p += 2;
			break;
		case B67_BE_OP_TABR:
			b67_be_table(wl, p[0], p[1], n, b67_be_tabs[p[2]]);
			p += 3;
			break;
		case B67_BE_OP_DELAY:
			b67_be_pause(n);
			break;
		case B67_BE_OP_CALL:
			b67_be_call(wl, n, *p++, err);
			break;
		case B67_BE_OP_SHM:
			for (; n--; p += 2)
				b67_shm_write16(wl, B67_SHM_SHARED, p[0], p[1]);
			break;
		case B67_BE_OP_IHR:
			for (; n--; p += 2)
				b67_shm_write16(wl, B67_BE_OBJ_IHR, p[0], p[1]);
			break;
		case B67_BE_OP_D11M:
			for (; n--; p += 3) {
				if (p[1] == 0xffff)
					b67_write16(wl, p[0], p[2]);
				else
					b67_maskset16(wl, p[0], (u16)~p[1],
						      p[2]);
			}
			break;
		case B67_BE_OP_POLL:
			b67_be_poll(wl, p[0] + co, p[1], p[2], p[3], n);
			p += 4;
			break;
		case B67_BE_OP_MEM:
			p += 2 + b67_be_mem(wl, p[0], p[1], n, p + 2);
			break;
		}
	}
}

static int b67_be_run_list(struct b67_wl *wl, const u16 * const *list)
{
	int err = 0;

	for (; *list; list++) {
		b67_be_run(wl, *list, 0, &err);
		if (err)
			return err;
		cond_resched();
	}
	return 0;
}

/**************************************************
 * TX power
 **************************************************/

/*
 * The programs are those of the user's level at the captures: a target of
 * 11.5 dBm (P 0x646, 0x2e in 0.25 dBm) and all rates 1.5 dB below it. Nothing
 * here goes above; a level below it is a larger distance of each rate from the
 * target, in 0.25 dB as the records and the responses have it.
 */
#define B67_BE_POWER_DBM		10
#define B67_BE_POWER_TARGET		0x2e
#define B67_BE_POWER_BACKOFF		6
#define B67_BE_POWER_BACKOFF_MAX	0x3e

static u16 b67_be_backoff(int limit)
{
	int level = clamp(limit, 0, B67_BE_POWER_DBM);

	return min(B67_BE_POWER_BACKOFF + 4 * (B67_BE_POWER_DBM - level),
		   B67_BE_POWER_BACKOFF_MAX);
}

/* Of the responses, and of the beacons, which take theirs from them */
static void b67_be_power_words(struct b67_wl *wl, int limit)
{
	u16 chanspec = wl->phy_be->chanspec;
	u16 backoff = b67_be_backoff(limit);
	u16 cck = b67_chanspec_2g(chanspec) ? backoff : B67_BE_RSP_NO_CCK;
	unsigned int i, bw;

	for (bw = 0; bw <= b67_chanspec_bw(chanspec); bw++) {
		for (i = 0; i < 8; i++)
			b67_shm_write16(wl, B67_SHM_SHARED,
					B67_BE_SHM_RSP_OFDM(i, bw), backoff);
		for (i = 0; i < 4; i++)
			b67_shm_write16(wl, B67_SHM_SHARED,
					B67_BE_SHM_RSP_CCK(i, bw), cck);
	}
}

static int b67_phy_be_power_cck(u16 chanspec, int limit)
{
	if (!b67_chanspec_2g(chanspec) || !b67_be_find(chanspec))
		return -EINVAL;
	return b67_be_backoff(limit);
}

static int b67_phy_be_power_mcs(u16 chanspec, unsigned int bw,
				unsigned int mcs, int limit, unsigned int cores)
{
	if (!b67_be_find(chanspec) || bw > b67_chanspec_bw(chanspec))
		return -EINVAL;
	return b67_be_backoff(limit);
}

static int b67_phy_be_power_dbm(u16 chanspec, int limit, int *dbm)
{
	if (!b67_be_find(chanspec))
		return -EINVAL;
	*dbm = (B67_BE_POWER_TARGET - b67_be_backoff(limit)) / 4;
	return 0;
}

static int b67_phy_be_power_target(u16 chanspec, int limit, int *qdbm)
{
	if (!b67_be_find(chanspec))
		return -EINVAL;
	*qdbm = B67_BE_POWER_TARGET;
	return 0;
}

static bool b67_phy_be_power_changes(struct b67_wl *wl, u16 chanspec, int limit)
{
	return b67_be_find(chanspec) &&
	       b67_shm_read16(wl, B67_SHM_SHARED, B67_BE_SHM_RSP_OFDM(0, 0)) !=
	       b67_be_backoff(limit);
}

static int b67_phy_be_power_set(struct b67_wl *wl, u16 chanspec, int limit)
{
	if (!b67_be_find(chanspec))
		return -EINVAL;
	b67_be_power_words(wl, limit);
	return 0;
}

/* The target stays, so nothing waits for the loop */
static bool b67_phy_be_power_staged(struct b67_wl *wl, u16 chanspec, int limit)
{
	return false;
}

static bool b67_phy_be_power_settled(struct b67_wl *wl, u16 *loop)
{
	b67_phy_ax_power_loop(wl, loop);
	return true;
}

static void b67_phy_be_power_home(struct b67_wl *wl, u16 chanspec)
{
}

static void b67_phy_be_power_resume(struct b67_wl *wl, u16 chanspec, bool home)
{
}

/**************************************************
 * The init
 **************************************************/

static void b67_phy_be_defaults(struct b67_wl *wl)
{
	wl->ax.txchain = B67_PHY_AX_CORE_MASK;
	wl->ax.rxchain = B67_PHY_AX_CORE_MASK;
}

/* Those of 20 MHz first, then the wider ones: so is the table */
static bool b67_phy_be_chandata(unsigned int i, u16 *chanspec, u32 *flags)
{
	if (i >= b67_be_n_chanspecs)
		return false;
	*chanspec = b67_be_chanspecs[i].chanspec;
	*flags = b67_chanspec_bw(*chanspec) ? B67_CHANDATA_WIDE : 0;
	return true;
}

static bool b67_phy_be_known(u16 chanspec)
{
	return b67_be_find(chanspec);
}

/* 0 is on [D phy_ac_ana_switch] */
static void b67_phy_be_switch_analog(struct b67_wl *wl, bool on)
{
	b67_write16(wl, B67_MMIO_PHY0, on ? 0 : 0x00f4);
}

/*
 * The whole init for a chanspec, with the MAC suspended or not yet enabled:
 * the radio's power-up, the tables, the channel; then what the calibration
 * leaves, as measured on this router's own unit, and the TX power.
 */
static int b67_be_tune(struct b67_wl *wl, u16 chanspec)
{
	const struct b67_be_chanspec *cs = b67_be_find(chanspec);
	static const u32 bw[] = {
		B67_BCMA_IOCTL_PHY_BW_20MHZ, B67_BCMA_IOCTL_PHY_BW_40MHZ,
		B67_BCMA_IOCTL_PHY_BW_80MHZ,
	};
	struct b67_phy_be *be = wl->phy_be;
	struct bcmn_device *core = wl->core;
	ktime_t start = ktime_get();
	u16 tpc;
	int err;

	if (!cs || b67_chanspec_bw(chanspec) >= ARRAY_SIZE(bw))
		return -EINVAL;
	be->chanspec = chanspec;
	be->timeouts = 0;
	be->crs = 0;
	memset(be->ring, 0, sizeof(be->ring));
	wl->ax.tbl_gate_depth = 0;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_BE_SHM_CHANSPEC, chanspec);
	b67_shmx_write16(wl, B67_BE_SHMX_CHANSPEC, chanspec);
	b67_phy_be_switch_analog(wl, true);
	bcmn_awrite32(core, BCMN_IOCTL,
		      (bcmn_aread32(core, BCMN_IOCTL) &
		       ~B67_BCMA_IOCTL_PHY_BW) | bw[b67_chanspec_bw(chanspec)]);

	err = b67_be_run_list(wl, cs->init);
	if (err) {
		dev_err(&core->dev, "PHY init of chanspec 0x%04x: the PLL does not lock\n",
			chanspec);
		be->chanspec = 0;
		return err;
	}

	/* The loop of the TX power off while its tables change */
	b67_be_carrier_search(wl, true);
	tpc = b67_phy_read(wl, B67_PHY_AX_TPC) & B67_PHY_AX_TPC_ON;
	b67_phy_clear(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	b67_be_run_list(wl, cs->cal);
	b67_be_run_list(wl, cs->power);
	b67_be_power_words(wl, wl->power);
	b67_phy_set(wl, B67_PHY_AX_TPC, tpc);
	b67_be_carrier_search(wl, false);
	b67_be_reset_cca(wl);

	dev_info(&core->dev, "PHY init of chanspec 0x%04x: %lld us, R 0x%02x, RC 0x%04x, idle TSSI %d %d, %u without an end\n",
		 chanspec, ktime_us_delta(ktime_get(), start), be->rcal,
		 be->rccal, be->tssi[0], be->tssi[1], be->timeouts);
	return 0;
}

static int b67_phy_be_init_chanspec(struct b67_wl *wl, u16 chanspec)
{
	wl->ax.color = B67_PHY_AX_BSS_COLOR_RESET;
	wl->ax.sta_color_on = false;
	return b67_be_tune(wl, chanspec);
}

/*
 * No move of a running radio is known from a capture, so a switch is an init:
 * tens of ms longer than stock's [I], with the MAC suspended by the caller.
 */
static int b67_phy_be_switch_chanspec(struct b67_wl *wl, u16 chanspec,
				      enum b67_phy_ax_switch how)
{
	int err = b67_be_tune(wl, chanspec);

	if (!err)
		b67_phy_ax_bss_color_write(wl);
	return err;
}

static bool b67_phy_be_cal_done(struct b67_wl *wl, u16 chanspec)
{
	return wl->phy_be && wl->phy_be->chanspec == chanspec;
}

static int b67_phy_be_umsched(struct b67_wl *wl, u16 chanspec, const u16 *list)
{
	return -EOPNOTSUPP;
}

/**************************************************
 * The periodic job
 **************************************************/

static int b67_phy_be_watch_alloc(struct b67_wl *wl)
{
	struct b67_phy_be *be = kzalloc(sizeof(*be), GFP_KERNEL);

	if (!be)
		return -ENOMEM;
	be->wl = wl;
	be->dsp = bcmn_window_map(wl->core->bus, B67_BE_DSP_DATA,
				  B67_BE_DSP_DATA_LEN);
	if (!be->dsp) {
		kfree(be);
		return -ENOMEM;
	}
	wl->phy_be = be;
	return 0;
}

static void b67_phy_be_watch_free(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;

	if (!be)
		return;
	wl->phy_be = NULL;
	iounmap(be->dsp);
	kfree(be);
}

static void b67_phy_be_watch_start(struct b67_wl *wl)
{
}

static void b67_phy_be_watch_stop(struct b67_wl *wl)
{
}

static void b67_phy_be_watch_switch(struct b67_wl *wl, bool visit)
{
}

static void b67_phy_be_watch_dump(struct b67_wl *wl, struct seq_file *s)
{
}

/**************************************************
 * The rest
 **************************************************/

/* As stock at a BSS's start: the colour, then bit 5 of the control [T 1113410] */
static void b67_phy_be_bss_color(struct b67_wl *wl, u8 color)
{
	b67_phy_ax_bss_color(wl, color);
	if (!wl->ax.sta_color_on)
		b67_phy_set(wl, B67_PHY_AX_COLOR_CTL, B67_PHY_AX_COLOR_CTL_OWN);
}

static void b67_phy_be_radar_fields(struct b67_wl *wl, u16 chanspec)
{
}

static bool b67_phy_be_radar_extra(struct b67_wl *wl, u16 chanspec)
{
	return false;
}

static void b67_phy_be_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_phy_be *be = wl->phy_be;
	u16 est[B67_PHY_AX_CORES];

	b67_phy_ax_power_loop(wl, est);
	seq_printf(s, "PHY chanspec 0x%04x, R 0x%02x, RC 0x%04x, idle TSSI %d %d, %u without an end\n",
		   be->chanspec, be->rcal, be->rccal, be->tssi[0], be->tssi[1],
		   be->timeouts);
	seq_printf(s, "TX power loop 0x%04x 0x%04x, target 0x%04x, class 0x%04x\n",
		   est[0], est[1], b67_phy_read(wl, B67_PHY_AX_TPC_TARGET),
		   b67_phy_read(wl, B67_PHY_AX_CLASSCTL));
}

const struct b67_phy_ops b67_phy_be_ops = {
	.defaults		= b67_phy_be_defaults,
	.chandata		= b67_phy_be_chandata,
	.known			= b67_phy_be_known,
	.init_chanspec		= b67_phy_be_init_chanspec,
	.switch_chanspec	= b67_phy_be_switch_chanspec,
	.switch_analog		= b67_phy_be_switch_analog,
	.cal_done		= b67_phy_be_cal_done,
	.umsched		= b67_phy_be_umsched,
	.power_cck		= b67_phy_be_power_cck,
	.power_mcs		= b67_phy_be_power_mcs,
	.power_dbm		= b67_phy_be_power_dbm,
	.power_target		= b67_phy_be_power_target,
	.power_changes		= b67_phy_be_power_changes,
	.power_set		= b67_phy_be_power_set,
	.power_staged		= b67_phy_be_power_staged,
	.power_cut		= b67_phy_be_power_set,
	.power_settled		= b67_phy_be_power_settled,
	.power_loop		= b67_phy_ax_power_loop,
	.power_home		= b67_phy_be_power_home,
	.power_resume		= b67_phy_be_power_resume,
	.watch_alloc		= b67_phy_be_watch_alloc,
	.watch_free		= b67_phy_be_watch_free,
	.watch_start		= b67_phy_be_watch_start,
	.watch_stop		= b67_phy_be_watch_stop,
	.watch_switch		= b67_phy_be_watch_switch,
	.watch_dump		= b67_phy_be_watch_dump,
	.bss_color		= b67_phy_be_bss_color,
	.bss_color_write	= b67_phy_ax_bss_color_write,
	.bss_color_change	= b67_phy_ax_bss_color_change,
	.sta_color		= b67_phy_ax_sta_color,
	.radar_fields		= b67_phy_be_radar_fields,
	.radar_extra		= b67_phy_be_radar_extra,
	.dump			= b67_phy_be_dump,
	.cores_regs		= b67_phy_ax_cores_regs,
};
