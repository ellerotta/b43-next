// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The PHY of the BCM6764: rev 138 with the 20715 radio at 5 GHz, rev 136 with
 * the 20713 one at 2.4 GHz
 *
 * What the stock driver writes is known register by register, with its masks
 * (docs/bcm6764.md); what most registers are is not. So an init is a program of
 * tables_phy_be.c, and only the parts whose working is understood are functions
 * here. [T n]: record n of the capture of 2026-12-23 18:03, wl1 if not named.
 * [pmap]: the stock driver run on a model of the registers, which starts as in
 * that capture, with the named replies changed, and what it wrote then.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "b67.h"
#include "be.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_ax.h"
#include "tables_phy_be.h"

static bool b67_modparam_be_switch;
module_param_named(be_switch, b67_modparam_be_switch, bool, 0444);
MODULE_PARM_DESC(be_switch,
		 "BCM6764 PHY: change the channel without a whole init of the PHY; needs be_watch=0 (default 0)");

static bool b67_modparam_be_160;
module_param_named(be_160, b67_modparam_be_160, bool, 0444);
MODULE_PARM_DESC(be_160,
		 "BCM6764: 160 MHz at 5 GHz on the channels 36 to 64, where no radar detection is asked for (default 0)");

/*
 * The level from which any energy at 5 GHz makes the medium busy, whatever is
 * on it. The tables have the captured router's, whose NVM says -75 dBm
 * (ed_thresh5g): beside a computer at work, with a noise of -68 dBm, neither
 * b67 nor the stock driver sent a beacon with that, and the stock driver all
 * of them with -50 [hw]. 802.11 itself asks for -62 dBm on 20 MHz.
 */
#define B67_BE_ED_DBM			(-75)
#define B67_BE_ED_DBM_MAX		(-62)

static int b67_modparam_be_ed = B67_BE_ED_DBM;
module_param_named(be_ed, b67_modparam_be_ed, int, 0444);
MODULE_PARM_DESC(be_ed,
		 "BCM6764 PHY: the energy in dBm from which the medium at 5 GHz is busy, -75 to -62 (default -75, as the stock driver)");

/* The PHY DSP's data memory, from the radio's window on */
#define B67_BE_DSP_DATA			0x6080000
#define B67_BE_DSP_DATA_LEN		0x4000

/* The object window's memory of the TX power by rate [T 342483-343102] */
#define B67_BE_OBJ_PPR			0xf
#define B67_BE_PPR_OFF			0x80	/* Of a rate that is off */
#define B67_BE_PPR_OFF_10		0xae	/* In the programs, at 10 dBm */

/* The chanspec, for the microcode and for the CM7 [T 266264-266275] */

/*
 * The power of the responses, a byte in 0.25 dB below the target, in the
 * blocks of the 8 OFDM rates and of the 4 CCK ones: a word for each bandwidth
 * from 20 MHz on [T 343501-343569], [T wl0 #655660]
 */
#define B67_BE_SHM_RSP_OFDM(wl, n, bw)					\
	((wl)->chip->regs->shm_pwr_ofdm6 + 0x20 * (n) + 2 * (bw))
#define B67_BE_SHM_RSP_CCK(wl, n, bw)					\
	((wl)->chip->regs->shm_pwr_cck1 + 0x22 * (n) + 2 * (bw))
#define B67_BE_RSP_NO_CCK		0x7e	/* At 5 GHz */

static bool b67_be_is_160(u16 chanspec)
{
	return b67_chanspec_bw(chanspec) == 3;
}

static const struct b67_be_chanspec *b67_be_find(u16 chanspec)
{
	unsigned int i;

	if (b67_be_is_160(chanspec) && !b67_modparam_be_160)
		return NULL;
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

/* The clock forced on for the PHY [T 818712-818723]; no other bit [pmap] */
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

/* A reset of the CCA [T 824871-824889], with the pauses of [pmap] */
void b67_be_reset_cca(struct b67_wl *wl)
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
 * Until the bits of @mask are @val, for @tries times @us in all. A wait ends
 * within the first looks in all captures, so those are close and the rest
 * sleeps in between. The stock driver goes on after one that does not end; an
 * init here does not (b67_be_tune()).
 */
#define B67_BE_POLL_CLOSE		20
#define B67_BE_POLL_SLEEP_US		200
int b67_be_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val,
		unsigned int us, unsigned int tries)
{
	bool radio = reg & B67_BE_RADIO;
	unsigned int left = us * tries, looks, step;
	u16 v;

	reg &= ~B67_BE_RADIO;
	for (looks = 0; ; looks++) {
		v = radio ? b67_radio_read(wl, reg) : b67_phy_read(wl, reg);
		if ((v & mask) == val)
			return 0;
		if (!left)
			break;
		step = looks < B67_BE_POLL_CLOSE ? us :
		       max(us, B67_BE_POLL_SLEEP_US);
		step = min(step, left);
		b67_be_pause(step);
		left -= step;
	}
	wl->phy_be->timeouts++;
	dev_warn(&wl->core->dev, "PHY: %s register 0x%04x stays 0x%04x, not 0x%04x of 0x%04x\n",
		 radio ? "radio" : "PHY", reg, v, val, mask);
	return -ETIMEDOUT;
}

/*
 * One sequence of the RF sequencer under the forced clock, with bits 1:0 of
 * the table gate's register set around it [T 759624-759657]. Stock looks for
 * 200 ms, 10 us apart, while the trigger's bit of the status stays set, no
 * other one, and goes on then [pmap].
 */
int b67_be_rfseq(struct b67_wl *wl, u16 trigger)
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
	if (trigger == B67_BE_RFSEQ_RESET2RX)
		wl->phy_be->seq_stuck = err;
	b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE, gate, was);
	udelay(1);
	b67_be_fgc_end(wl, wepctl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	return err;
}

/*
 * The sequences to TX and back to RX with the TX path of both cores
 * held in reset by overrides [T 824625-824771], the masks and what comes back
 * by [pmap: each register read 0 and all ones]
 */
static int b67_be_rfseq_quiet(struct b67_wl *wl)
{
	bool is_2g = b67_band_2g(wl);
	u16 saved[B67_PHY_AX_CORES];
	unsigned int core;
	int err;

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
	err = b67_be_rfseq(wl, B67_BE_RFSEQ_RX2TX);
	if (!err)
		err = b67_be_rfseq(wl, B67_BE_RFSEQ_TX2RX);
	for (core = 0; is_2g && core < B67_PHY_AX_CORES; core++)
		b67_phy_clear(wl, 0x0720 + b67_be_co(core), 0x0002);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x073e + b67_be_co(core), 0);
	b67_phy_clear(wl, 0x0406, 0x0008);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x073e + b67_be_co(core), saved[core]);
	return err;
}

/*
 * What the receiver looks for: CCK, OFDM. Bits 2:0 are the argument, the others
 * follow the register [pmap: arguments 0 and 5, it read 0 and all ones]
 */
static void b67_be_classifier(struct b67_wl *wl, u16 classes)
{
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL,
		      (b67_phy_read(wl, B67_PHY_AX_CLASSCTL) & ~0x0007) |
		      classes);
}

/*
 * The receiver kept in the search for a carrier, or let go: with no class but
 * bit 2, then all of the band. The registers from 0x167e and 0x33a on are of
 * the wider 5 GHz PHY's subbands [I]. [T 806576-806601], [T 813531-813556],
 * [T wl0 #144932-144996]; the masks by [pmap].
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

/*
 * The corrections of the power amplifiers, tables 0x47 and 0x155 and those of
 * the second core 0x20 on: their memory takes these three bits around each
 * access, and no other table does [T 917493-917780, and all 29 accesses]. A
 * write without them is lost. The memory then keeps what the stock driver left
 * there, which a reboot does not clear, or what it holds after a power-on, and
 * with that nothing above QPSK gets through at 2.4 GHz [hw].
 */
static bool b67_be_is_pa_table(u16 id)
{
	id &= 0x0fdf;
	return id == 0x0047 || id == 0x0155;
}

static const struct {
	u16 reg;
	u16 open;
} b67_be_pa_bits[] = {
	{ 0x16f1, 0x0000 }, { 0x1630, 0x0000 }, { 0x1631, 0x0001 },
};

/* The bits as they were: a program may hold the memory open around it */
u16 b67_be_pa_open(struct b67_wl *wl, u16 co)
{
	unsigned int i;
	u16 was = 0;

	for (i = 0; i < ARRAY_SIZE(b67_be_pa_bits); i++) {
		was |= (b67_phy_read(wl, b67_be_pa_bits[i].reg + co) & 1) << i;
		b67_phy_rmw(wl, b67_be_pa_bits[i].reg + co, 0x0001,
			    b67_be_pa_bits[i].open);
	}
	return was;
}

void b67_be_pa_close(struct b67_wl *wl, u16 co, u16 was)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(b67_be_pa_bits); i++)
		b67_phy_rmw(wl, b67_be_pa_bits[i].reg + co, 0x0001,
			    (was >> i) & 1);
}

/* A table's cells: 32-bit ones high half first, the wider in one register */
void b67_phy_be_table(struct b67_wl *wl, u16 id, u16 offset, unsigned int n,
		      const u16 *words)
{
	unsigned int per = (id >> 12) + 1, i, w;
	u16 co = id & 0x0020 ? b67_be_co(1) : 0;
	bool pa = b67_be_is_pa_table(id);
	u16 gate, was = 0;

	if (pa)
		was = b67_be_pa_open(wl, co);
	gate = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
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
			b67_write16(wl, B67_MMIO_PHY_DATA,
				    words ? words[w] : 0);
		if (words)
			words += per;
	}
	b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK,
		    gate & B67_PHY_AX_TBL_GATE_LOCK);
	if (pa)
		b67_be_pa_close(wl, co, was);
}

/**************************************************
 * The measurements of an init
 **************************************************/

/*
 * The radio's reference resistor [T 760362-760421]: the code of bits 7:2 when
 * bit 1 says that it is there, within 101 looks 1 ms apart, else 0x2d, as for
 * one out of 0x2a to 0x3a [pmap: R 0x87c with all 64 codes and with bit 1 from
 * one of nine looks on moved R 0x83d 6:0 and 0x83c 5:0]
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
 * came within 0.6 ms each time; stock waits up to 1 s, this up to 0.1 s.
 * [T 760422-760617]; the code fits all of 285 pairs of R 0x2f4 and 0x2f2
 * [pmap], a pair with another code would disprove it.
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

#define B67_BE_R_PLL			0x0840	/* Radio; bit 0: it locks */
#define B67_BE_R_VCO			0x0841
#define B67_BE_R_VCO_OUT		0x083f	/* What 0x0843 selects */

/* The VCO's cycles with its voltage held at @level, in some 100 us */
static u32 b67_be_vco_count(struct b67_wl *wl, u16 level)
{
	u16 low;

	b67_radio_rmw(wl, 0x0820, 0x000f, level);
	b67_radio_set(wl, B67_BE_R_VCO, 0x0020);
	b67_be_pause(101);
	b67_radio_clear(wl, B67_BE_R_VCO, 0x0020);
	b67_radio_rmw(wl, 0x0843, 0xf800, 0x1000);
	b67_be_pause(110);
	low = b67_radio_read(wl, B67_BE_R_VCO_OUT);
	b67_radio_rmw(wl, 0x0843, 0xf800, 0x1800);
	b67_be_pause(110);
	return (u32)b67_radio_read(wl, B67_BE_R_VCO_OUT) << 16 | low;
}

/*
 * How far the counts at the two levels are apart: 103 to 111 at 2.4 GHz and 120
 * to 152 at 5 GHz in the captures, and what stock's code has sane codes for
 */
#define B67_BE_VCO_GAIN_2G		108
#define B67_BE_VCO_GAIN_5G		144
#define B67_BE_VCO_GAIN_MIN		85
#define B67_BE_VCO_GAIN_MAX		200

/*
 * The PLL's currents for the VCO's gain, so that the loop is as wide with any:
 * the codes of the registers 0x0826, 0x0823 and 0x0824, both halves of 0x0821,
 * and 0x0822. The factors are a fit, @freq being 20/9 of that of a channel at
 * 2.4 GHz. All 37 runs in the captures have these codes, and of stock's for
 * the gains of 85 to 200 at seven channels [pmap] 16 of 4025 are 1 off.
 */
static void b67_be_vco_codes(unsigned int gain, unsigned int freq, u8 *codes)
{
	codes[0] = (14122 * freq / gain - 50000) / 100000;
	codes[1] = (11288 * freq / gain - 50000) / 100000;
	codes[2] = min((1895660 * gain / freq - 980) / 1000, 63U);
	codes[3] = (929080 * gain / freq - 960) / 1000;
	codes[4] = (965780 * gain / freq - 1930) / 1000;
}

/* The clocks of both cores' DACs in step again */
void b67_be_dac_sync(struct b67_wl *wl)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_radio_clear(wl, 0x00ce + b67_be_co(core), 0x0003);
		b67_radio_set(wl, 0x00fc + b67_be_co(core), 0x0200);
		b67_radio_set(wl, 0x0118 + b67_be_co(core), 0x0400);
	}
	udelay(1);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_radio_clear(wl, 0x0118 + b67_be_co(core), 0x0400);
}

/*
 * The VCO [T 801807-802030]: the radio looks for its band, and the driver then
 * holds that and counts at two voltages for the gain between them.
 */
static void b67_be_vcocal(struct b67_wl *wl)
{
	u16 chanspec = wl->phy_be->chanspec;
	bool is_2g = b67_chanspec_2g(chanspec);
	unsigned int freq = 5 * (chanspec & 0x00ff);
	u8 codes[5];
	int gain;

	b67_radio_set(wl, 0x0890, 0x0200);
	b67_radio_clear(wl, 0x0842, 0x1fff);
	b67_radio_clear(wl, B67_BE_R_VCO, 0x001e);
	b67_radio_write(wl, 0x0847, is_2g ? 0x03c0 : 0x0400);
	b67_radio_rmw(wl, B67_BE_R_VCO, 0x0081, 0x0001);
	b67_be_pause(11);
	b67_radio_set(wl, B67_BE_R_VCO, 0x0080);
	/* b67_be_vcocal_done() looks again after it, and that one counts */
	b67_be_poll(wl, B67_BE_RADIO | B67_BE_R_PLL, 0x0001, 0x0001, 100, 10);
	b67_be_pause(120);
	b67_radio_rmw(wl, 0x0843, 0xf800, 0x0800);
	b67_be_pause(100);

	b67_radio_rmw(wl, B67_BE_R_VCO, 0x0007, 0x0006);
	b67_radio_rmw(wl, 0x0842, 0x1fff, 0x1000 |
		      (b67_radio_read(wl, B67_BE_R_VCO_OUT) & 0x0fff));
	b67_radio_write(wl, 0x0847, 0x1f40);
	gain = b67_be_vco_count(wl, 3);
	gain = b67_be_vco_count(wl, 5) - gain;
	b67_radio_rmw(wl, 0x0820, 0x000f, 0x0004);
	b67_radio_clear(wl, 0x0842, 0x1000);
	b67_radio_rmw(wl, B67_BE_R_VCO, 0x0018, 0x0010);
	b67_be_pause(10);
	b67_radio_clear(wl, 0x0890, 0x0200);

	wl->phy_be->vco_gain = gain;
	if (gain < B67_BE_VCO_GAIN_MIN || gain > B67_BE_VCO_GAIN_MAX) {
		dev_warn(&wl->core->dev, "radio: the VCO's gain is %d, not %d to %d\n",
			 gain, B67_BE_VCO_GAIN_MIN, B67_BE_VCO_GAIN_MAX);
		gain = is_2g ? B67_BE_VCO_GAIN_2G : B67_BE_VCO_GAIN_5G;
	}
	freq = is_2g ? (2407 + freq) * 20 / 9 : 5000 + freq;
	b67_be_vco_codes(gain, freq, codes);
	b67_radio_write(wl, 0x0826, codes[0] << 8 | codes[0]);
	b67_radio_rmw(wl, 0x0823, 0x00ff, codes[1]);
	b67_radio_rmw(wl, 0x0824, 0x00ff, codes[1]);
	b67_radio_write(wl, 0x0821, codes[2] << 8 | codes[3]);
	b67_radio_write(wl, 0x0822, codes[4] << 8 | codes[4]);
	b67_radio_set(wl, 0x083e, 0x0040);
	b67_radio_clear(wl, 0x082a, 0x0001);
	b67_radio_set(wl, 0x082a, 0x0001);
	b67_radio_clear(wl, B67_BE_R_VCO, 0x0002);
	b67_be_pause(120);
	b67_be_dac_sync(wl);
}

/* The PLL's lock [T 818263-818280]; stock looks 10 times, 10 us apart [pmap] */
static int b67_be_vcocal_done(struct b67_wl *wl)
{
	int err;

	udelay(10);
	err = b67_be_poll(wl, B67_BE_RADIO | B67_BE_R_PLL, 0x0001, 0x0001, 10,
			  10);
	b67_radio_set(wl, 0x083e, 0x0040);
	b67_radio_clear(wl, 0x082a, 0x0001);
	b67_radio_set(wl, 0x082a, 0x0001);
	b67_radio_clear(wl, 0x0890, 0x0200);
	return err;
}

/* The radio's registers that a calibration of the ADCs changes, of a core */
static const u16 b67_be_adc_regs[] = {
	0x00fc, 0x0118, 0x008d, 0x011b, 0x00d0, 0x00c1, 0x00c2, 0x00a2,
	0x001c, 0x00b0, 0x0068, 0x00bf, 0x0069, 0x009f, 0x00a0, 0x01fb,
	0x0005, 0x01df, 0x002d, 0x0018, 0x0043, 0x004c, 0x004d, 0x00a3,
	0x00a4, 0x00a5, 0x00a7,
};

struct b67_be_adc_saved {
	u16 regs[B67_PHY_AX_CORES][ARRAY_SIZE(b67_be_adc_regs)];
};

static void b67_be_adc_save(struct b67_wl *wl, struct b67_be_adc_saved *old)
{
	unsigned int core, i;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(b67_be_adc_regs); i++)
			old->regs[core][i] =
				b67_radio_read(wl, b67_be_adc_regs[i] +
						   b67_be_co(core));
}

static void b67_be_adc_restore(struct b67_wl *wl,
			       const struct b67_be_adc_saved *old)
{
	unsigned int core, i;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(b67_be_adc_regs); i++)
			b67_radio_write(wl, b67_be_adc_regs[i] +
					b67_be_co(core), old->regs[core][i]);
}

/*
 * The results of the second pair of ADCs, which is in use at 160 MHz alone,
 * as those of the first [pmap: 12 sets of values of the three registers]
 */
static void b67_be_afecal_second(struct b67_wl *wl, u16 co)
{
	u16 a, b, c;

	b67_radio_set(wl, 0x00a5 + co, 0x0180);
	b67_radio_set(wl, 0x00c1 + co, 0x0f03);
	a = b67_radio_read(wl, 0x003b + co);
	b = b67_radio_read(wl, 0x003c + co);
	c = b67_radio_read(wl, 0x0041 + co);
	b67_radio_rmw(wl, 0x00a8 + co, 0x0fc0, (a & 0x3f) << 6);
	b67_radio_rmw(wl, 0x00ab + co, 0x0fc0, (a >> 8 & 0x3f) << 6);
	b67_radio_rmw(wl, 0x01bb + co, 0x7ff8,
		      (b & 0x3f) << 9 | (b >> 8 & 0x3f) << 3);
	b67_radio_rmw(wl, 0x01ba + co, 0x0fff,
		      (c >> 8 & 0x3f) << 6 | (c & 0x3f));
}

/*
 * The calibration of the ADCs, both of each core: the program runs it with
 * the radio's registers of the list put aside, then its results go from three
 * registers, the first ADC's in bits 5:0 and the second's in 13:8, to where
 * they are used [T 818794-819854], [pmap: 120 sets of values of the three].
 * At 160 MHz each core has two more [pmap].
 */
int b67_be_afecal(struct b67_wl *wl)
{
	static const u16 bbmult[] = { 0x0063, 0x0073, 0x0067, 0x0077 };
	bool four = b67_be_is_160(wl->phy_be->chanspec);
	struct b67_be_adc_saved saved;
	unsigned int core, i;
	int err;

	err = b67_be_rfseq(wl, B67_BE_RFSEQ_RX2TX);
	if (err)
		return err;
	/* Nothing transmitted: the multipliers, which come back after */
	for (i = 0; i < ARRAY_SIZE(bbmult); i++)
		b67_phy_be_table(wl, 0x32, bbmult[i], 1, NULL);
	b67_be_adc_save(wl, &saved);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_be_run(wl, four ? b67_be_afe_160[0] : b67_be_afe[0],
				 b67_be_co(core));
		if (err) {
			b67_radio_clear(wl, 0x0095 + b67_be_co(core), 0x0003);
			break;
		}
	}
	b67_be_adc_restore(wl, &saved);
	if (err)
		return err;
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
		if (four)
			b67_be_afecal_second(wl, co);
		b67_radio_set(wl, 0x00a3 + co, 0x0100);
	}
	return 0;
}

/*
 * A frame on the air ends a run of the engine that measures the DC offsets.
 * Stock tries it 7 times in 2 ms and goes on without a result [pmap]; with that
 * 14 of 202 inits at 2.4 GHz had none, where up to 30 ms went by without a run
 * that came to its end [hw]. A visit of a scan has stock's time.
 */
#define B67_BE_DCCAL_US			50000
#define B67_BE_DCCAL_VISIT_US		2000
#define B67_BE_DCCAL_POLL_US		20

/*
 * The engine that measures the DC offsets, once: whether the @n registers of
 * each core, which have a bit for a gain, are all ones within @us, the time
 * that stock gives it. It takes 80 to 220 us [hw].
 */
static bool b67_be_dccal_once(struct b67_wl *wl, const u16 *done,
			      unsigned int n, unsigned int us)
{
	unsigned int core, i, waited;
	bool ok = false;

	b67_phy_set(wl, 0x0164, 0x8000);
	udelay(10);
	b67_phy_clear(wl, 0x0164, 0x8000);
	for (waited = 0; !ok && waited < us; waited += B67_BE_DCCAL_POLL_US) {
		b67_be_pause(B67_BE_DCCAL_POLL_US);
		ok = true;
		for (core = 0; core < B67_PHY_AX_CORES; core++)
			for (i = 0; i < n; i++)
				ok &= b67_phy_read(wl, done[i] +
						   b67_be_co(core)) == 0xffff;
	}
	return ok;
}

/* Whether to try it once more, until @end; in the kernel's log if not */
static bool b67_be_dccal_again(struct b67_wl *wl, ktime_t end,
			       const char *what)
{
	if (ktime_before(ktime_get(), end))
		return true;
	wl->phy_be->timeouts++;
	dev_warn(&wl->core->dev, "PHY: no DC offsets of the %s\n", what);
	return false;
}

/* Of the ADCs [T 823192-823240] */
static void b67_be_dccal_run(struct b67_wl *wl, unsigned int us)
{
	static const u16 done[] = { 0x0759, 0x075a, 0x35a0, 0x35a1 };
	ktime_t end = ktime_add_us(ktime_get(), wl->phy_be->dccal_us);
	unsigned int core;

	while (!b67_be_dccal_once(wl, done, ARRAY_SIZE(done), us) &&
	       b67_be_dccal_again(wl, end, "ADCs"))
		for (core = 0; core < B67_PHY_AX_CORES; core++) {
			b67_phy_set(wl, 0x0754 + b67_be_co(core), 0x0001);
			b67_phy_clear(wl, 0x0754 + b67_be_co(core), 0x0001);
		}
}

/*
 * The digital rest of it [T 823295-823484]: 0.7 ms at 80 MHz, 0.3 ms below
 * [pmap: the pause at 0x1006, 0x1808, 0xd024, 0xd826 and 0xe02a]
 */
static void b67_be_dccal_dcoe(struct b67_wl *wl, u16 chanspec)
{
	static const u16 done[] = { 0x1760, 0x1761, 0x1762, 0x176e };
	unsigned int us = b67_chanspec_bw(chanspec) >= 2 ? 700 : 300;
	unsigned int core;
	ktime_t end;

	/*
	 * Stock leaves the front end on, and its measurement fails at times.
	 * At 80 MHz the noise of the LNA kept it from its end in 13 of 17 ups,
	 * all tries of an up alike; with the front end off it was good in 32 of
	 * 32 in the same boot.
	 */
	b67_be_front_end(wl, false);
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
	end = ktime_add_us(ktime_get(), wl->phy_be->dccal_us);
	do {
		for (core = 0; core < B67_PHY_AX_CORES; core++) {
			b67_phy_set(wl, 0x07cd + b67_be_co(core), 0x8000);
			b67_phy_clear(wl, 0x07cd + b67_be_co(core), 0x8000);
		}
	} while (!b67_be_dccal_once(wl, done, ARRAY_SIZE(done), us) &&
		 b67_be_dccal_again(wl, end, "gains"));
	b67_be_front_end(wl, true);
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

/* A reset of both cores' ADCs [T 825589-825611], with the pauses of [pmap] */
void b67_phy_be_adc_pulse(struct b67_wl *wl)
{
	unsigned int c;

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
}

/*
 * The idle TSSI that the power loop is right with: 64 around those of all ups
 * of the captured board, -267 to -241 at 2.4 GHz and -497 to -475 at 5 GHz,
 * but not the end of the converter [I]
 */
#define B67_BE_TSSI_2G_LOW		(-331)
#define B67_BE_TSSI_2G_HIGH		(-177)
#define B67_BE_TSSI_5G_LOW		(-511)
#define B67_BE_TSSI_5G_HIGH		(-411)

/*
 * The transmitter's power detector without a signal: the mean of 8 samples of
 * 10 bits, signed [T 825611-825793]. The sum is shifted, not divided: so for
 * 150 sets of 8 reads of P 0x648 [pmap]; one that is not would disprove it.
 */
static int b67_be_tssi_sample(struct b67_wl *wl, unsigned int core)
{
	bool is_2g = b67_band_2g(wl);
	int low = is_2g ? B67_BE_TSSI_2G_LOW : B67_BE_TSSI_5G_LOW;
	int high = is_2g ? B67_BE_TSSI_2G_HIGH : B67_BE_TSSI_5G_HIGH;
	unsigned int i;
	int sum = 0;

	b67_phy_be_adc_pulse(wl);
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
	sum >>= 3;
	wl->phy_be->tssi[core] = sum;
	if (sum >= low && sum <= high)
		return 0;
	dev_err(&wl->core->dev, "PHY: idle TSSI %d of core %u, not %d to %d: the TX power would be wrong\n",
		sum, core, low, high);
	return -EIO;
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

/* How far a rate is below the strongest one, in 0.25 dB */
static u8 b67_be_below(const struct b67_wl *wl, int cap)
{
	return max(wl->phy_be->power - cap, 0);
}

/*
 * A word of the memory of the power by rate, of that of 10 dBm: the rates that
 * are off have the target in it, and each other one its distance. No rate is
 * below another at 10 dBm, so all of those are 0 there.
 */
static u32 b67_be_ppr(const struct b67_wl *wl, unsigned int word, u32 v)
{
	const struct b67_phy_be *be = wl->phy_be;
	const struct b67_be_caps *caps = b67_phy_be_caps(wl, be->chanspec);
	unsigned int bw = b67_chanspec_bw(be->chanspec), i;
	u32 out = 0;
	u8 b;

	for (i = 0; i < 4; i++) {
		b = v >> 8 * i;
		if (b == B67_BE_PPR_OFF_10)
			b = B67_BE_PPR_OFF + be->power + B67_BE_POWER_BACKOFF;
		else if (!b)
			b = b67_be_below(wl, b67_phy_be_ppr_cap(caps, bw, word,
								i));
		out |= (u32)b << 8 * i;
	}
	return out;
}

/**************************************************
 * The two pairs of ADCs at 160 MHz
 **************************************************/

/*
 * At 160 MHz each RF core has two pairs of ADCs at work, and stock compares
 * them [I]: a tone goes round inside the radio, an engine measures four levels
 * and four numbers of each core, and those are what the PHY corrects the pairs
 * by from then on [pmap], [1224-1154 wl0 #445821-472645]. In that capture both
 * ups have one try, done at its first poll, with levels of 0x7f88 to 0x8000.
 */
#define B67_BE_PAIR_CTL			0x16a7
#define  B67_BE_PAIR_CTL_START		0x0001
#define  B67_BE_PAIR_CTL_ON		0x0002
#define  B67_BE_PAIR_CTL_FIRST		0x4000	/* The first of two runs */
#define B67_BE_PAIR_STATUS		0x16b0
#define  B67_BE_PAIR_STATUS_DONE	0x2000
#define  B67_BE_PAIR_STATUS_VAL		0x1fff
#define B67_BE_PAIR_LEVEL_A		0x16a8
#define B67_BE_PAIR_VAL			0x16a9
#define B67_BE_PAIR_LEVEL_B		0x16aa
/* What corrects them: bits that turn it on, levels in 1/32768, numbers */
#define B67_BE_PAIR_ON			0x16a0
#define  B67_BE_PAIR_ON_ALL		0x3330
#define  B67_BE_PAIR_ON_MODE		0x000c
#define B67_BE_PAIR_GAIN_A(first)	((first) ? 0x16a2 : 0x16a1)
#define B67_BE_PAIR_GAIN_B(first)	((first) ? 0x2722 : 0x2721)
#define B67_BE_PAIR_NUM_A(first)	((first) ? 0x16a4 : 0x16a3)
#define B67_BE_PAIR_NUM_B(first)	((first) ? 0x16a6 : 0x16a5)
#define B67_BE_PAIR_UNK_2720		0x2720

/* Stock takes a level from 0.95 to 1 [pmap: the edges], else tries again */
#define B67_BE_PAIR_LEVEL_LOW		0x799a
#define B67_BE_PAIR_LEVEL_HIGH		0x8001
#define B67_BE_PAIR_TRIES		3
#define B67_BE_PAIR_US			200
#define B67_BE_PAIR_POLLS		400

/* What one run of the engine finds of a core */
struct b67_be_pair {
	u16 level[2];
	u16 num[2];
};

/*
 * The calibration's tone is in the first cells of two tables of each core,
 * 0x47 and 0x155 of core 0: what was in the first goes further back in it, and
 * from there to both [pmap]
 */
#define B67_BE_PAIR_CELLS		256
#define B67_BE_PAIR_KEPT		0x0200

static int b67_be_pair_tables(struct b67_wl *wl, bool save)
{
	static const u16 ids[B67_PHY_AX_CORES][2] = {
		{ 0x0047, 0x0155 }, { 0x0067, 0x0175 },
	};
	u32 *cells = kmalloc_array(B67_BE_PAIR_CELLS, sizeof(*cells),
				   GFP_KERNEL);
	unsigned int core, t;

	if (!cells)
		return -ENOMEM;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_phy_clear(wl, 0x16f1 + co, 0x0001);
		b67_phy_clear(wl, 0x1630 + co, 0x0001);
		b67_phy_set(wl, 0x1631 + co, 0x0001);
		b67_phy_ax_tbl_lock(wl);
		b67_axtab_read_bulk_locked(wl, ids[core][0],
					   save ? 0 : B67_BE_PAIR_KEPT, 32,
					   B67_BE_PAIR_CELLS, cells);
		b67_phy_ax_tbl_unlock(wl);
		for (t = 0; t < (save ? 1 : 2); t++)
			b67_axtab_write_bulk(wl, ids[core][t],
					     save ? B67_BE_PAIR_KEPT : 0, 32,
					     B67_BE_PAIR_CELLS, cells);
		b67_phy_set(wl, 0x16f1 + co, 0x0001);
		b67_phy_set(wl, 0x1630 + co, 0x0001);
		b67_phy_clear(wl, 0x1631 + co, 0x0001);
	}
	kfree(cells);
	return 0;
}

/* One run of the engine on the cores of @cores; whether each came to its end */
static bool b67_be_pair_run(struct b67_wl *wl, u8 cores, bool first,
			    struct b67_be_pair *res)
{
	unsigned int core, i;
	bool ok = true;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		if (!(cores & BIT(core)))
			continue;
		b67_phy_rmw(wl, B67_BE_PAIR_CTL + co, B67_BE_PAIR_CTL_FIRST,
			    first ? B67_BE_PAIR_CTL_FIRST : 0);
		if (first) {
			b67_phy_rmw(wl, B67_BE_PAIR_CTL + co, 0x3fe0, 0x01e0);
			b67_phy_rmw(wl, B67_BE_PAIR_CTL + co, 0x001c, 0x0018);
		}
		b67_phy_set(wl, B67_BE_PAIR_CTL + co, 0x8000);
		b67_phy_clear(wl, B67_BE_PAIR_CTL + co, 0x8000);
		b67_phy_set(wl, B67_BE_PAIR_ON + co, B67_BE_PAIR_ON_ALL);
		b67_phy_clear(wl, B67_BE_PAIR_ON + co, B67_BE_PAIR_ON_MODE);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_phy_clear(wl, B67_BE_PAIR_CTL + co, B67_BE_PAIR_CTL_ON);
		b67_phy_set(wl, B67_BE_PAIR_CTL + co, B67_BE_PAIR_CTL_ON);
		b67_phy_set(wl, B67_BE_PAIR_CTL + co, B67_BE_PAIR_CTL_START);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);
		u16 status = 0;

		if (!(cores & BIT(core)))
			continue;
		for (i = 0; i < B67_BE_PAIR_POLLS; i++) {
			b67_be_pause(B67_BE_PAIR_US);
			status = b67_phy_read(wl, B67_BE_PAIR_STATUS + co);
			if (status & B67_BE_PAIR_STATUS_DONE)
				break;
		}
		ok &= !!(status & B67_BE_PAIR_STATUS_DONE);
		res[core].num[0] = b67_phy_read(wl, B67_BE_PAIR_VAL + co);
		res[core].num[1] = b67_phy_read(wl, B67_BE_PAIR_STATUS + co) &
				   B67_BE_PAIR_STATUS_VAL;
		res[core].level[0] = b67_phy_read(wl, B67_BE_PAIR_LEVEL_A + co);
		res[core].level[1] = b67_phy_read(wl, B67_BE_PAIR_LEVEL_B + co);
	}
	return ok;
}

static bool b67_be_pair_good(const struct b67_be_pair *p)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(p->level); i++)
		if (p->level[i] < B67_BE_PAIR_LEVEL_LOW ||
		    p->level[i] > B67_BE_PAIR_LEVEL_HIGH)
			return false;
	return true;
}

/* Both runs; the cores of @cores that have no result */
static u8 b67_be_pair_measure(struct b67_wl *wl, u8 cores)
{
	struct b67_be_pair res[2][B67_PHY_AX_CORES] = {};
	unsigned int core, first;
	bool ended;
	u8 left = 0;

	ended = b67_be_pair_run(wl, cores, true, res[1]);
	ended &= b67_be_pair_run(wl, cores, false, res[0]);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		u16 co = b67_be_co(core);

		b67_phy_clear(wl, B67_BE_PAIR_UNK_2720 + co, 0x03ff);
		if (!(cores & BIT(core)))
			continue;
		if (!ended || !b67_be_pair_good(&res[0][core]) ||
		    !b67_be_pair_good(&res[1][core])) {
			left |= BIT(core);
		} else {
			for (first = 0; first < 2; first++) {
				const struct b67_be_pair *p = &res[first][core];

				b67_phy_write(wl, B67_BE_PAIR_NUM_A(first) + co,
					      p->num[0]);
				b67_phy_write(wl, B67_BE_PAIR_NUM_B(first) + co,
					      p->num[1]);
				b67_phy_write(wl, B67_BE_PAIR_GAIN_A(first) + co,
					      p->level[0]);
				b67_phy_write(wl, B67_BE_PAIR_GAIN_B(first) + co,
					      p->level[1]);
			}
			b67_phy_set(wl, B67_BE_PAIR_ON + co,
				    B67_BE_PAIR_ON_ALL);
		}
		b67_phy_clear(wl, B67_BE_PAIR_CTL + co, B67_BE_PAIR_CTL_ON);
	}
	return left;
}

/* The pairs of a core taken as equal, as stock does after its last try */
static void b67_be_pair_equal(struct b67_wl *wl, unsigned int core)
{
	static const u16 one[] = {
		0x16a1, 0x16a2, 0x2721, 0x2722, 0x2723, 0x2724, 0x2725, 0x2726,
	};
	static const u16 none[] = {
		0x16a3, 0x16a5, 0x2727, 0x2729, 0x16a4, 0x16a6, 0x2728, 0x272a,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(one); i++)
		b67_phy_write(wl, one[i] + b67_be_co(core), 0x8000);
	for (i = 0; i < ARRAY_SIZE(none); i++)
		b67_phy_write(wl, none[i] + b67_be_co(core), 0);
}

static int b67_be_run_list(struct b67_wl *wl, const u16 * const *list);

static int b67_be_pair_cal(struct b67_wl *wl)
{
	u8 left = B67_PHY_AX_CORE_MASK;
	struct b67_be_adc_saved saved;
	unsigned int i, core;
	int err;

	err = b67_be_pair_tables(wl, true);
	if (!err)
		err = b67_be_run_list(wl, b67_be_pair_begin);
	for (i = 0; !err && left && i < B67_BE_PAIR_TRIES; i++) {
		b67_be_adc_save(wl, &saved);
		err = b67_be_run_list(wl, b67_be_pair_try);
		if (err)
			break;
		left = b67_be_pair_measure(wl, left);
		err = b67_be_run_list(wl, b67_be_pair_stop);
		b67_be_adc_restore(wl, &saved);
		if (!err)
			err = b67_be_run_list(wl, b67_be_pair_back);
	}
	if (err)
		return err;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		if (left & BIT(core))
			b67_be_pair_equal(wl, core);
	if (left) {
		wl->phy_be->timeouts++;
		dev_warn(&wl->core->dev, "PHY: no comparison of the ADCs of the RF cores 0x%x\n",
			 left);
	}
	err = b67_be_run_list(wl, b67_be_pair_end);
	if (!err)
		err = b67_be_pair_tables(wl, false);
	/*
	 * With its first sum of samples stock sets these for good; up to
	 * 80 MHz they are 0x2e, as the init has them [pmap], [T160 54.017071]
	 */
	b67_phy_rmw(wl, 0x06f7, 0x00ff, 0x002d);
	b67_phy_rmw(wl, 0x08f7, 0x00ff, 0x002c);
	return err;
}

static int b67_be_call(struct b67_wl *wl, unsigned int fn, u16 arg)
{
	switch (fn) {
	case B67_BE_FN_FGC:
		b67_be_fgc(wl, arg);
		break;
	case B67_BE_FN_RESET_CCA:
		b67_be_reset_cca(wl);
		break;
	case B67_BE_FN_RFSEQ:
		return b67_be_rfseq(wl, arg == B67_BE_SEQ_RX2TX ?
					B67_BE_RFSEQ_RX2TX :
					arg == B67_BE_SEQ_TX2RX ?
					B67_BE_RFSEQ_TX2RX :
					B67_BE_RFSEQ_RESET2RX);
	case B67_BE_FN_RFSEQ_QUIET:
		return b67_be_rfseq_quiet(wl);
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
	case B67_BE_FN_VCOCAL:
		b67_be_vcocal(wl);
		break;
	case B67_BE_FN_VCOCAL_DONE:
		return b67_be_vcocal_done(wl);
	case B67_BE_FN_AFECAL:
		return b67_be_afecal(wl);
	case B67_BE_FN_DCCAL_RUN:
		b67_be_dccal_run(wl, arg);
		break;
	case B67_BE_FN_DCCAL_DCOE:
		b67_be_dccal_dcoe(wl, wl->phy_be->chanspec);
		break;
	case B67_BE_FN_TSSI_SAMPLE:
		return b67_be_tssi_sample(wl, arg);
	case B67_BE_FN_TSSI_SET:
		b67_be_tssi_set(wl, arg);
		break;
	case B67_BE_FN_PAIR_CAL:
		return b67_be_pair_cal(wl);
	}
	return 0;
}

/*
 * A program (tables_phy_be.h), its PHY and radio registers from @co on, to its
 * end or the first wait that fails.
 */
int b67_be_run(struct b67_wl *wl, const u16 *p, u16 co)
{
	unsigned int n, word;
	u16 op;
	int err;

	for (;;) {
		op = *p >> 12;
		n = *p++ & 0x0fff;
		switch (op) {
		case B67_BE_OP_END:
			return 0;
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
		case B67_BE_OP_TAB:
			b67_phy_be_table(wl, p[0], p[1], n, p + 2);
			p += 2 + n * ((p[0] >> 12) + 1);
			break;
		case B67_BE_OP_TABZ:
			b67_phy_be_table(wl, p[0], p[1], n, NULL);
			p += 2;
			break;
		case B67_BE_OP_TABR:
			b67_phy_be_table(wl, p[0], p[1], n, b67_be_tabs[p[2]]);
			p += 3;
			break;
		case B67_BE_OP_DELAY:
			b67_be_pause(n);
			break;
		case B67_BE_OP_CALL:
			err = b67_be_call(wl, n, *p++);
			if (err)
				return err;
			break;
		case B67_BE_OP_SHM:
			for (; n--; p += 2)
				b67_shm_write16(wl, B67_SHM_SHARED, p[0], p[1]);
			break;
		case B67_BE_OP_IHR:
			for (; n--; p += 2)
				b67_shm_write16(wl, B67_SHM_HW, p[0], p[1]);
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
			err = b67_be_poll(wl, p[0] + co, p[1], p[2], p[3], n);
			if (err)
				return err;
			p += 4;
			break;
		case B67_BE_OP_PPR:
			for (word = *p++; n--; word++, p += 2)
				b67_shm_write32(wl, B67_BE_OBJ_PPR, word,
						b67_be_ppr(wl, word, p[0] |
							   (u32)p[1] << 16));
			break;
		}
	}
}

static int b67_be_run_list(struct b67_wl *wl, const u16 * const *list)
{
	int err;

	for (; *list; list++) {
		err = b67_be_run(wl, *list, 0);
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
 * The level is the power of the strongest rate, of each RF core; the others
 * have it, too, up to their caps (b67_be_cap()). The loop's target is 1.5 dB
 * above it, from 10 dBm on. Below that stock keeps the target at 10 dBm, the
 * least that the detector is used for [I], and has all rates the rest below it:
 * bit 15 of IHR 0x6c0 with the distance, and the same in the records and the
 * responses. The bytes of the memory by rate are from the strongest rate, all
 * others from the target. From capture 2026-12-24 13:08: 0, 4, 7, 10, 13, 16,
 * 18 and 20 dBm of both radios at 6/20 and 36/80, 23 dBm at 36/80, and ups at
 * 20 and 23 dBm on 9 chanspecs [1224-power].
 */
#define B67_BE_LEVEL_TARGET_MIN		40
#define B67_BE_POWER_DBM_MIN		(-20)

#define B67_BE_IHR_DISTANCE		0x06c0
#define  B67_BE_IHR_DISTANCE_ON		0x8000
#define B67_BE_IHR_TARGET		0x06c1
#define B67_BE_IHR_TARGET_HIGH		0x6600
#define B67_BE_IHR_UNK_08D3		0x08d3

/* The second pair of the loop's estimate and its start [1224-power] */
#define B67_BE_TPC_EST_2		0x1ead
#define B67_BE_TPC_START_2		0x1eaf

/* The level of a limit in dBm, in 0.25 dBm */
static int b67_be_level(const struct b67_wl *wl, u16 chanspec, int limit)
{
	const int most = b67_phy_be_caps(wl, chanspec)->max;

	limit = 4 * clamp(limit, B67_BE_POWER_DBM_MIN, U8_MAX / 4);
	if (!wl->phy_be->pa_known)
		limit -= B67_BE_UNKNOWN_CUT;
	return clamp(limit, 4 * B67_BE_POWER_DBM_MIN, most);
}

static int b67_be_target(int level)
{
	return level < B67_BE_LEVEL_TARGET_MIN ? B67_BE_LEVEL_TARGET_MIN :
						 level + B67_BE_POWER_BACKOFF;
}

/* The distance of a rate from the target at a limit, in 0.25 dB */
static int b67_be_backoff(const struct b67_wl *wl, u16 chanspec, int limit,
			  int cap)
{
	int level = b67_be_level(wl, chanspec, limit);

	return b67_be_target(level) - min(level, cap);
}

/* The memories of the PHY's DSP and the CM7 with the power by rate */
#define B67_BE_DSP_POWER		0x1800
#define B67_BE_SHMX_POWER		0x1290
/* In shared memory, that of the parts of an OFDMA frame's width */
#define B67_BE_SHM_RU_POWER		0x3650

/*
 * The copy for beamformed frames and those of several users, by the PHY's DSP
 * and the CM7 [D wlapi_get_phydsp_addr_txbf_ppr_tbl], [1224-power], [pmap]: for
 * each width five blocks of twice MCS 0 to 11 and MCS 12 and 13, and as the last
 * word the least distance that MCS 8 and up have in the block, or MCS 0's
 * distance in the first one. Then MCS 0 to 11 of the chanspec's width, and 0 to
 * 13. The CM7 is suspended or does not run.
 */
static void b67_be_power_multi(struct b67_wl *wl, u8 base)
{
	static const u8 least[] = { 0, 0, 4, 6, 0 };
	struct b67_phy_be *be = wl->phy_be;
	const struct b67_be_caps *caps = b67_phy_be_caps(wl, be->chanspec);
	unsigned int bw = b67_chanspec_bw(be->chanspec), b, i, n;
	u16 gate = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
	void __iomem *to = be->dsp + B67_BE_DSP_POWER;
	u8 at[B67_BE_MCS], v[B67_BE_MCS];

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK);
	for (n = 0; n <= bw; n++) {
		for (i = 0; i < B67_BE_MCS; i++)
			at[i] = base + b67_be_below(wl, caps->mcs[n][i]);
		for (b = 0; b < ARRAY_SIZE(least); b++, to += 32) {
			for (i = 0; i < B67_BE_MCS; i++)
				v[i] = i < 8 ? at[i] : max(at[i], least[b]);
			for (i = 0; i < 6; i++)
				writel(v[2 * i] * 0x0101 |
				       v[2 * i + 1] * 0x01010000, to + 4 * i);
			writel(v[12] << 8 | v[13] << 24, to + 24);
			writel((b ? least[b] : v[0]) * 0x01000100, to + 28);
		}
	}
	/* Those of the chanspec's width */
	for (i = 0; i < 6; i++)
		b67_shmx_write16(wl, B67_BE_SHMX_POWER + 2 * i,
				 at[2 * i] | at[2 * i + 1] << 8);
	for (i = 0; i < 7; i++)
		b67_shmx_write16(wl, B67_BE_SHMX_POWER + 12 + 2 * i,
				 at[2 * i] | at[2 * i + 1] << 8);
	b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_LOCK,
		    gate & B67_PHY_AX_TBL_GATE_LOCK);
}

/*
 * MCS 2 to 11 of the parts of the width, six bytes each from 26 tones on, and
 * words that stay 0, whose number goes with the width
 */
static void b67_be_power_ru(struct b67_wl *wl)
{
	u16 chanspec = wl->phy_be->chanspec;
	const struct b67_be_caps *caps = b67_phy_be_caps(wl, chanspec);
	unsigned int bw = b67_chanspec_bw(chanspec), i, k, ru;
	unsigned int n = 46 + 4 * min(bw, 2U);
	u16 v;

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0186, 0);
	for (i = 0; i < n; i++) {
		v = 0;
		for (k = 0; k < 2 && i < 30; k++) {
			ru = i % 3 * 2 + k;
			if (ru <= bw + 3)
				v |= b67_be_below(wl, b67_phy_be_ru_caps(caps,
							bw, ru)[2 + i / 3]) <<
				     8 * k;
		}
		b67_shm_write16(wl, B67_SHM_SHARED,
				B67_BE_SHM_RU_POWER + 2 * i, v);
	}
}

/* Of the responses, and of the beacons, which take theirs from them */
static void b67_be_power_words(struct b67_wl *wl, u8 base)
{
	u16 chanspec = wl->phy_be->chanspec;
	const struct b67_be_caps *caps = b67_phy_be_caps(wl, chanspec);
	unsigned int i, bw, width = b67_chanspec_bw(chanspec);
	u16 v;

	for (bw = 0; bw <= width; bw++) {
		for (i = 0; i < 8; i++)
			b67_shm_write16(wl, B67_SHM_SHARED,
					B67_BE_SHM_RSP_OFDM(wl, i, bw),
					base +
					b67_be_below(wl, caps->ofdm[bw][i]));
		for (i = 0; i < 4; i++) {
			v = B67_BE_RSP_NO_CCK;
			if (b67_chanspec_2g(chanspec))
				v = base + b67_be_below(wl,
							caps->cck[!!width][i]);
			b67_shm_write16(wl, B67_SHM_SHARED,
					B67_BE_SHM_RSP_CCK(wl, i, bw), v);
		}
	}
}

/*
 * The level of a limit in stock's order, with the MAC and the CM7 suspended
 * [1224-power wl0 #513091-514623]: the loop off, all that is relative to the
 * target and the target, then the loop on again. It goes on from the index
 * that it had, so the power moves from the old level to the new one and not
 * from the init's index, and is never above both.
 */
static void b67_be_power_level(struct b67_wl *wl, int limit)
{
	static const u16 targets[] = { 0x0646, 0x1ea1, 0x0846, 0x20a1 };
	/* What reads the index, and what the loop starts from */
	static const u16 index[][2] = {
		{ B67_PHY_AX_TPC_EST, B67_PHY_AX_TPC_START },
		{ B67_BE_TPC_EST_2, B67_BE_TPC_START_2 },
	};
	const struct b67_be_chanspec *cs = b67_be_find(wl->phy_be->chanspec);
	struct b67_phy_be *be = wl->phy_be;
	u16 at[ARRAY_SIZE(index)][B67_PHY_AX_CORES] = {}, on;
	unsigned int i, core;
	u8 base, target;

	be->power = b67_be_level(wl, be->chanspec, limit);
	target = b67_be_target(be->power);
	base = target - be->power;

	on = b67_phy_read(wl, B67_PHY_AX_TPC) & B67_PHY_AX_TPC_ON;
	for (i = 0; on && i < ARRAY_SIZE(index); i++)
		for (core = 0; core < B67_PHY_AX_CORES; core++)
			at[i][core] = FIELD_GET(B67_PHY_AX_TPC_EST_INDEX,
						b67_phy_read(wl, index[i][0] +
							     b67_be_co(core)));
	b67_phy_clear(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	for (core = 0; on && core < B67_PHY_AX_CORES; core++)
		b67_phy_set(wl, 0x0678 + b67_be_co(core), 0x0004);

	b67_shm_write16(wl, B67_SHM_HW, B67_BE_IHR_DISTANCE,
			B67_BE_POWER_BACKOFF << 8 |
			(base == B67_BE_POWER_BACKOFF ? 0 :
			 B67_BE_IHR_DISTANCE_ON | base));
	b67_be_run_list(wl, cs->power);
	b67_be_power_ru(wl);
	for (i = 0; i < ARRAY_SIZE(targets); i++)
		b67_phy_write(wl, targets[i], target);
	b67_shm_write16(wl, B67_SHM_HW, B67_BE_IHR_TARGET,
			B67_BE_IHR_TARGET_HIGH | target);
	b67_shm_write16(wl, B67_SHM_HW, B67_BE_IHR_UNK_08D3, 0x00ff);
	b67_be_power_multi(wl, base);
	b67_be_power_words(wl, base);

	if (!on)
		return;
	b67_phy_set(wl, B67_PHY_AX_TPC, on);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (i = 0; i < ARRAY_SIZE(index); i++)
			b67_phy_rmw(wl, index[i][1] + b67_be_co(core),
				    B67_PHY_AX_TPC_START_INDEX, at[i][core]);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_clear(wl, 0x0678 + b67_be_co(core), 0x0004);
}

/* One for the four rates: of the weakest */
static int b67_phy_be_power_cck(const struct b67_wl *wl, u16 chanspec,
				int limit)
{
	const u8 *cap;

	if (!b67_chanspec_2g(chanspec) || !b67_be_find(chanspec))
		return -EINVAL;
	cap = b67_phy_be_caps(wl, chanspec)->cck[!!b67_chanspec_bw(chanspec)];
	return b67_be_backoff(wl, chanspec, limit,
			      min(min(cap[0], cap[1]), min(cap[2], cap[3])));
}

static int b67_phy_be_power_ofdm(const struct b67_wl *wl, u16 chanspec,
				 unsigned int bw, unsigned int rate, int limit)
{
	if (!b67_be_find(chanspec) || bw > b67_chanspec_bw(chanspec))
		return -EINVAL;
	return b67_be_backoff(wl, chanspec, limit,
			      b67_phy_be_caps(wl, chanspec)->ofdm[bw][rate]);
}

static int b67_phy_be_power_mcs(const struct b67_wl *wl, u16 chanspec,
				unsigned int bw, unsigned int mcs, int limit,
				unsigned int cores)
{
	if (!b67_be_find(chanspec) || bw > b67_chanspec_bw(chanspec) ||
	    mcs >= B67_BE_MCS)
		return -EINVAL;
	return b67_be_backoff(wl, chanspec, limit,
			      b67_phy_be_caps(wl, chanspec)->mcs[bw][mcs]);
}

/* The most that a frame has, of one RF core, rounded down */
static int b67_phy_be_power_dbm(const struct b67_wl *wl, u16 chanspec,
				int limit, int *dbm)
{
	if (!b67_be_find(chanspec))
		return -EINVAL;
	*dbm = b67_be_level(wl, chanspec, limit) >> 2;
	return 0;
}

static int b67_phy_be_power_target(const struct b67_wl *wl, u16 chanspec,
				   int limit, int *qdbm)
{
	if (!b67_be_find(chanspec))
		return -EINVAL;
	*qdbm = b67_be_target(b67_be_level(wl, chanspec, limit));
	return 0;
}

static bool b67_phy_be_power_changes(struct b67_wl *wl, u16 chanspec, int limit)
{
	return b67_be_find(chanspec) &&
	       wl->phy_be->power != b67_be_level(wl, chanspec, limit);
}

/* With the MAC suspended; the CM7 is, too, while its memory changes */
static int b67_phy_be_power_set(struct b67_wl *wl, u16 chanspec, int limit)
{
	bool cm7;
	int err;

	if (!b67_be_find(chanspec) || chanspec != wl->phy_be->chanspec)
		return -EINVAL;
	if (!b67_phy_be_power_changes(wl, chanspec, limit))
		return 0;
	cm7 = b67_read32(wl, B67_MMIO_PSMX_MACCTL) & B67_MACCTL_ENABLED;
	err = cm7 ? b67_be_cm7_suspend(wl) : 0;
	if (!err)
		b67_be_power_level(wl, limit);
	if (cm7)
		b67_be_cm7_resume(wl);
	return err;
}

/* The records' distances are of the new target at once: no wait for the loop */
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

/* Those of 20 MHz first, then the wider ones, 160 MHz last: so is the table */
static bool b67_phy_be_chandata(unsigned int i, u16 *chanspec, u32 *flags)
{
	if (i >= b67_be_n_chanspecs ||
	    !b67_be_find(b67_be_chanspecs[i].chanspec))
		return false;
	*chanspec = b67_be_chanspecs[i].chanspec;
	*flags = b67_chanspec_bw(*chanspec) ? B67_CHANDATA_WIDE : 0;
	return true;
}

static bool b67_phy_be_known(u16 chanspec)
{
	return b67_be_find(chanspec);
}

/* 0 before all that uses the PHY [T 266277], 0xf4 at a detach [T 11049] */
static void b67_phy_be_switch_analog(struct b67_wl *wl, bool on)
{
	b67_write16(wl, B67_MMIO_PHY0, on ? 0 : 0x00f4);
}

/* What a program may have been in the middle of: a tone, the forced clock */
static void b67_be_abort(struct b67_wl *wl)
{
	b67_phy_set(wl, B67_BE_TONE_CTL, B67_BE_TONE_CTL_STOP);
	b67_be_fgc(wl, false);
	b67_phy_be_switch_analog(wl, false);
}

/*
 * What takes the PHY to a chanspec from the one before without an init: what
 * the stock driver writes for a switch when it runs on a model of the
 * registers [I]. It depends on the width before, not on the channel. NULL if
 * the PHY is not as an init and its calibration left it, or at 160 MHz.
 */
static const u16 * const *b67_be_switch_list(const struct b67_phy_be *be,
					     const struct b67_be_chanspec *cs)
{
	if (!b67_modparam_be_switch || !be->chanspec || be->crs ||
	    be->desense.level || be->txcal.chanspec ||
	    b67_be_is_160(be->chanspec))
		return NULL;
	return b67_chanspec_bw(be->chanspec) == b67_chanspec_bw(cs->chanspec) ?
	       cs->channel : cs->width;
}

/*
 * be_ed: the words of the energy detector, of each subband and core, for busy
 * and 6 dB lower for free again. The tables' go up alike, 64 for a factor of
 * 2, which is within 1 of the stock driver's words from -80 to -40 dBm [pmap].
 * Those of the subbands at the edges of 80 and 160 MHz are 2 and 5 dB lower,
 * wherever the primary channel is; B67_BE_ED_REF is of one inside, the same at
 * every width, and tells what the words have already.
 */
#define B67_BE_ED_REF			0x568c
#define B67_BE_ED_REF_WORD		0x037f

static void b67_be_ed(struct b67_wl *wl, u16 chanspec)
{
	static const struct {
		u16 first, n;
	} regs[] = {
		{ 0x5688, 16 }, { 0x57ed, 16 }, { 0x6660, 8 }, { 0x6670, 8 },
		{ 0x6680, 8 }, { 0x6690, 8 },
	};
	unsigned int i, j;
	u16 add, reg;
	int db;

	if (b67_chanspec_2g(chanspec))
		return;
	db = clamp(b67_modparam_be_ed, B67_BE_ED_DBM, B67_BE_ED_DBM_MAX) -
	     B67_BE_ED_DBM;
	add = B67_BE_ED_REF_WORD + DIV_ROUND_CLOSEST(db * 6400, 301) -
	      b67_phy_read(wl, B67_BE_ED_REF);
	if (!add)
		return;
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		for (j = 0; j < regs[i].n; j++) {
			reg = regs[i].first + j;
			b67_phy_write(wl, reg, b67_phy_read(wl, reg) + add);
		}
}

/*
 * The whole init for a chanspec, with the MAC suspended or not yet enabled:
 * the radio's power-up, the tables, the channel; then what the calibration
 * leaves, as the stock driver measured it on the captured WR3600E at this
 * chanspec or, where no capture has it, at the nearest one that does (cal of
 * the table), and the TX power. It ends at the first wait that fails, but for
 * those that stock has a value for or does without: the reference resistor,
 * the RC constant and the DC offsets. The core is not to transmit then.
 *
 * With @running, from another chanspec of the band: only the channel's part of
 * it where that is enough (b67_be_switch_list()). @how is for the calibration.
 */
/*
 * The bit that the host's reads of the tables of the DC offsets and of the
 * amplifiers need: without it one never ended, and the CPU with it, and so did
 * one of some 150 that came 10 us after it was set [hw]. Stock has it set for
 * all of its calibrations, 200 ms before the first such read
 * [1223-1829 wl1 #167884, #250166]. At 5 GHz there is none.
 */
static void b67_be_host_reads(struct b67_wl *wl, bool on)
{
	unsigned int core;

	if (!b67_band_2g(wl))
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_rmw(wl, 0x0754 + b67_be_co(core), 0x0008,
			    on ? 0x0008 : 0);
	wl->phy_be->host_reads = ktime_get();
}

static int b67_be_tune(struct b67_wl *wl, u16 chanspec, bool running,
		       enum b67_phy_ax_switch how)
{
	const struct b67_be_chanspec *cs = b67_be_find(chanspec);
	static const u32 bw[] = {
		B67_BCMA_IOCTL_PHY_BW_20MHZ, B67_BCMA_IOCTL_PHY_BW_40MHZ,
		B67_BCMA_IOCTL_PHY_BW_80MHZ, B67_BCMA_IOCTL_BE_PHY_BW_160MHZ,
	};
	struct b67_phy_be *be = wl->phy_be;
	struct bcmn_device *core = wl->core;
	const u16 * const *list = NULL;
	ktime_t start = ktime_get();
	u16 loop;
	int err;

	if (!cs || b67_chanspec_bw(chanspec) >= ARRAY_SIZE(bw))
		return -EINVAL;
	if (running)
		list = b67_be_switch_list(be, cs);
	be->chanspec = chanspec;
	be->timeouts = 0;
	be->seq_stuck = false;
	be->tone_stuck = false;
	be->dccal_us = how == B67_PHY_AX_SWITCH_VISIT ? B67_BE_DCCAL_VISIT_US :
							B67_BE_DCCAL_US;
	be->run = 0;
	be->ring_n = 0;
	be->crs = 0;
	wl->ax.tbl_gate_depth = 0;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, chanspec);
	b67_shmx_write16(wl, B67_SHMX_CHANSPEC, chanspec);
	b67_be_ul_chanspec(wl, chanspec);
	b67_phy_be_switch_analog(wl, true);
	bcmn_awrite32(core, BCMN_IOCTL,
		      (bcmn_aread32(core, BCMN_IOCTL) &
		       ~B67_BCMA_IOCTL_BE_PHY_BW) |
		      bw[b67_chanspec_bw(chanspec)]);

	err = b67_be_run_list(wl, list ?: cs->init);
	if (err)
		goto fail;
	/* 160 MHz has others of its own (b67_be_pair_cal()) */
	if (!b67_be_is_160(chanspec)) {
		b67_phy_rmw(wl, 0x06f7, 0x00ff, 0x002e);
		b67_phy_rmw(wl, 0x08f7, 0x00ff, 0x002e);
	}

	if (be->recal && how == B67_PHY_AX_SWITCH_BACK) {
		how = B67_PHY_AX_SWITCH_STORE;
		dev_info(&core->dev, "PHY: calibrated at %d degrees C, now at %d: again\n",
			 be->temp_cal / 1000, be->temp / 1000);
		be->recals++;
	}
	be->recal = false;
	/* The loop of the TX power off while its tables change */
	b67_be_carrier_search(wl, true);
	loop = b67_phy_read(wl, B67_PHY_AX_TPC) & B67_PHY_AX_TPC_ON;
	b67_phy_clear(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	b67_phy_be_txcal(wl, how);
	b67_be_run_list(wl, cs->cal);
	if (list && cs->rest)
		b67_be_run_list(wl, cs->rest);
	b67_phy_be_txcal_load(wl);
	b67_be_host_reads(wl, true);
	b67_phy_be_rxcal(wl, how);
	if (b67_phy_be_papd(wl, how)) {
		b67_be_run_list(wl, cs->cal);
		b67_phy_be_txcal_load(wl);
		b67_phy_be_rxcal_load(wl);
	}
	b67_be_host_reads(wl, false);
	/* The calibrations did not get the radio back to receive */
	if (be->seq_stuck || be->tone_stuck) {
		err = -ETIMEDOUT;
		goto fail;
	}
	/* Those of this board's PAs in place of the captured board's */
	if (be->pa_known)
		b67_phy_be_power_tables(wl);
	b67_be_power_level(wl, wl->power);
	b67_phy_set(wl, B67_PHY_AX_TPC, loop);
	b67_be_ed(wl, chanspec);
	b67_be_carrier_search(wl, false);
	b67_be_reset_cca(wl);
	b67_phy_be_desense_reset(wl);

	dev_info(&core->dev, "PHY %s chanspec 0x%04x: %lld us, R 0x%02x, RC 0x%04x, VCO %d, idle TSSI %d %d, %u without an end\n",
		 list ? "switch to" : "init of", chanspec, ktime_us_delta(ktime_get(), start), be->rcal,
		 be->rccal, be->vco_gain, be->tssi[0], be->tssi[1],
		 be->timeouts);
	return 0;

fail:
	dev_err(&core->dev, "PHY %s chanspec 0x%04x failed (%d): no TX\n",
		list ? "switch to" : "init of", chanspec, err);
	b67_be_abort(wl);
	be->chanspec = 0;
	return err;
}

static int b67_phy_be_init_chanspec(struct b67_wl *wl, u16 chanspec)
{
	wl->ax.color = B67_PHY_AX_BSS_COLOR_RESET;
	wl->ax.sta_color_on = false;
	return b67_be_tune(wl, chanspec, false, B67_PHY_AX_SWITCH_STORE);
}

/*
 * The colour of the station interface's AP and the own AID, as stock writes
 * them at a join [T of 2026-12-24 wl1 #5599797-5599835], of an AP with a
 * disabled colour: that is not written then, and the two bits of the control
 * register are 0. The rest is from stock's code
 * (phy_ac_hecap_write_bsscolor()). The bits are 0 here also next to a BSS, so
 * that its clients and the AP are heard whatever their colours [I].
 */
static void b67_phy_be_sta_color_write(struct b67_wl *wl)
{
	const struct ieee80211_vif *vif = wl->mgd.vif;
	bool color = vif->bss_conf.he_bss_color.enabled;
	const struct b67_phy_ax *ax = &wl->ax;
	const u16 ids[] = {
		0, B67_PHY_AX_STA_ID_MASK, 0,
		vif->cfg.aid & B67_PHY_AX_STA_ID_MASK
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ids); i++)
		b67_phy_rmw(wl, B67_PHY_AX_STA_ID(i), B67_PHY_AX_STA_ID_MASK,
			    ids[i]);
	b67_phy_rmw(wl, B67_PHY_AX_STA_COLOR, B67_PHY_AX_STA_COLOR_UNK, 0x4000);
	if (color)
		b67_phy_rmw(wl, B67_PHY_AX_STA_COLOR, B67_PHY_AX_BSS_COLOR_MASK,
			    ax->color_off ? B67_PHY_AX_STA_COLOR_RESET :
					    ax->sta_color);
	b67_phy_rmw(wl, B67_PHY_AX_COLOR_CTL, B67_PHY_AX_COLOR_CTL_BITS,
		    color && !wl->ap.on ? B67_PHY_AX_COLOR_CTL_STA : 0);
}

/* Without the colour the AID is gone too, and the control bits are as before */
static void b67_phy_be_sta_color(struct b67_wl *wl, int color)
{
	struct b67_phy_ax *ax = &wl->ax;

	if (color < 0) {
		if (ax->sta_color_on) {
			b67_phy_clear(wl, B67_PHY_AX_STA_ID(3),
				      B67_PHY_AX_STA_ID_MASK);
			b67_phy_rmw(wl, B67_PHY_AX_COLOR_CTL,
				    B67_PHY_AX_COLOR_CTL_BITS, ax->color_ctl);
		}
		ax->sta_color_on = false;
		return;
	}
	if (!ax->sta_color_on)
		ax->color_ctl = b67_phy_read(wl, B67_PHY_AX_COLOR_CTL) &
				B67_PHY_AX_COLOR_CTL_BITS;
	ax->sta_color_on = true;
	ax->sta_color = color & B67_PHY_AX_BSS_COLOR_MASK;
	b67_phy_be_sta_color_write(wl);
}

/*
 * No move of a running radio is known from a capture, so a switch is an init
 * unless be_switch is set. The caller has suspended the MAC.
 */
static int b67_phy_be_switch_chanspec(struct b67_wl *wl, u16 chanspec,
				      enum b67_phy_ax_switch how)
{
	int err = b67_be_tune(wl, chanspec, true, how);

	if (!err) {
		b67_phy_ax_bss_color_write(wl);
		/* An interface that went while the PHY was not tuned left it */
		if (wl->ax.sta_color_on && wl->mgd.vif)
			b67_phy_be_sta_color_write(wl);
	}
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
 * The state (the periodic jobs are in phy_be_watch.c)
 **************************************************/

static int b67_phy_be_watch_alloc(struct b67_wl *wl)
{
	struct b67_phy_be *be = kzalloc(sizeof(*be), GFP_KERNEL);

	if (!be)
		return -ENOMEM;
	be->wl = wl;
	b67_phy_be_watch_init(be);
	be->dsp = bcmn_window_map(wl->core->bus, B67_BE_DSP_DATA,
				  B67_BE_DSP_DATA_LEN);
	if (!be->dsp) {
		kfree(be);
		return -ENOMEM;
	}
	wl->phy_be = be;
	b67_phy_be_power_init(wl);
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

/**************************************************
 * The rest
 **************************************************/

/* As stock at a BSS's start: the colour, then control bit 5 [T 1113410] */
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
	seq_printf(s, "PHY chanspec 0x%04x, R 0x%02x, RC 0x%04x, VCO %d, idle TSSI %d %d, %u without an end\n",
		   be->chanspec, be->rcal, be->rccal, be->vco_gain,
		   be->tssi[0], be->tssi[1], be->timeouts);
	seq_printf(s, "PA parameters %s\n", be->pa_known ? "of the board's NVM" :
		   "not known, TX power held lower");
	b67_phy_be_txcal_dump(wl, s);
	b67_phy_be_rxcal_dump(wl, s);
	b67_phy_be_papd_dump(wl, s);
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
	.power_ofdm		= b67_phy_be_power_ofdm,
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
	.recal			= b67_phy_be_recal,
	.watch_dump		= b67_phy_be_watch_dump,
	.bss_color		= b67_phy_be_bss_color,
	.bss_color_write	= b67_phy_ax_bss_color_write,
	.bss_color_change	= b67_phy_ax_bss_color_change,
	.sta_color		= b67_phy_be_sta_color,
	.radar_fields		= b67_phy_be_radar_fields,
	.radar_extra		= b67_phy_be_radar_extra,
	.dump			= b67_phy_be_dump,
	.cores_regs		= b67_phy_ax_cores_regs,
};
