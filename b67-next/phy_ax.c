// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * IEEE 802.11ax AX-PHY support
 *
 * The init and the channel switch follow the stock driver's accesses one by
 * one, in their order:
 *
 * - where the meaning of a register or of a value is not known, it stays a
 *   number;
 * - a read whose value nothing uses is one the stock driver makes;
 * - the mask of a read-modify-write has the bits that the captures show
 *   changing at 20 MHz, and with 40 or 80 MHz, now or before, also those in
 *   which the values of the bandwidths differ; a rewrite is one that changes
 *   none, of which only the write back is known;
 * - a per-channel value (of the radio's rows, P 0x1278) is written in all
 *   the bits in which the band's channels differ, 5260-5720 MHz among them
 *   (the ups of phy/channels.md "Addendum 2026-12-05"), and an init's also
 *   in those that differ from the radio's init table or its reset.
 *
 * The phases A1 to A14 are the parts of the stock driver's init.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/seq_file.h>

#include "b67.h"
#include "bfgap.h"
#include "main.h"
#include "ofdma.h"
#include "phy_ax.h"
#include "radio_20704.h"
#include "tables_phy_ax.h"

#define B67_PHY_AX_POLL_LIMIT	1000
/* Tries for the end of the radio's filter calibration: ours, about 1 ms */
#define B67_RADIO_AX_CAL_TRIES	100

/* The channel an init or a channel switch is for */
struct b67_phy_ax_tune {
	const struct b67_phy_ax_chanspec *cs;
	const struct b67_radio_20704_chan *e;
	u16 freq;	/* MHz */
	bool is_5g;
	bool hi;	/* b67_phy_ax_5g_hi() */
	bool sw;	/* a channel switch: no reset went before */
	bool bw_set;	/* an init, or a switch to another bandwidth */
	bool afe;	/* with the AFE step: not a scan's switch */
	unsigned int bw;	/* 0, 1 and 2: 20, 40 and 80 MHz */
	unsigned int sb;	/* The sideband: the primary 20 MHz */
	u16 up;		/* ~0 in an init: bits that only an init changes */
	u16 wide;	/* ~0 with 40 or 80 MHz, or a switch from them */
};

/* The value of a bandwidth of b67_chanspec_bw() */
static u16 b67_phy_ax_bw_of(unsigned int bw, u16 v20, u16 v40, u16 v80)
{
	return bw == 2 ? v80 : bw ? v40 : v20;
}

/* The value of the bandwidth */
static u16 b67_phy_ax_bw(const struct b67_phy_ax_tune *t, u16 v20, u16 v40,
			 u16 v80)
{
	return b67_phy_ax_bw_of(t->bw, v20, v40, v80);
}

/* The bits that the bandwidth changes, if it is or was over 20 MHz */
static u16 b67_phy_ax_bw_mask(const struct b67_phy_ax_tune *t, u16 v20,
			      u16 v40, u16 v80)
{
	return t->wide & ((v20 ^ v40) | (v20 ^ v80));
}

/* The value of the init or the channel switch of the band */
static u16 b67_phy_ax_sel(const struct b67_phy_ax_tune *t, u16 init_5g,
			  u16 init_2g, u16 switch_5g, u16 switch_2g)
{
	if (t->sw)
		return t->is_5g ? switch_5g : switch_2g;
	return t->is_5g ? init_5g : init_2g;
}

/*
 * A pause that the captures show between two accesses, in microseconds.
 * Which of the pauses the hardware needs is unknown.
 */
static void b67_phy_ax_pause(unsigned int us)
{
	if (us)
		fsleep(us);
}

static void b67_phy_ax_gap(const struct b67_phy_ax_tune *t, u16 init_5g,
			   u16 init_2g, u16 switch_5g, u16 switch_2g)
{
	b67_phy_ax_pause(b67_phy_ax_sel(t, init_5g, init_2g, switch_5g,
					switch_2g));
}

/* Every register of the list in turn, of the RF core at offset co */
static void __b67_radio_ax_rewrite_list(struct b67_wl *wl, u16 co,
					const u16 *regs, unsigned int n,
					const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_radio_ax_rewrite(wl, regs[i] + co);
	}
}

static void b67_radio_ax_rewrite_list(struct b67_wl *wl, u16 co,
				      const u16 *regs, unsigned int n)
{
	__b67_radio_ax_rewrite_list(wl, co, regs, n, NULL);
}

static void b67_radio_ax_mod(struct b67_wl *wl, u16 reg, u16 mask, u16 val)
{
	b67_radio_rmw(wl, reg, mask, val & mask);
}

static void __b67_phy_ax_rewrite_list(struct b67_wl *wl, u16 co,
				      const u16 *regs, unsigned int n,
				      const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_phy_ax_rewrite(wl, regs[i] + co);
	}
}

static void b67_phy_ax_rewrite_list(struct b67_wl *wl, u16 co,
				    const u16 *regs, unsigned int n)
{
	__b67_phy_ax_rewrite_list(wl, co, regs, n, NULL);
}

/* The writes of @list in turn, each {register, value}, of the cores @cores */
static void b67_phy_ax_write_list(struct b67_wl *wl, u16 cores,
				  const u16 (*list)[2], unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		b67_phy_write(wl, cores | list[i][0], list[i][1]);
}

static void b67_phy_ax_mod(struct b67_wl *wl, u16 reg, u16 mask, u16 val)
{
	b67_phy_rmw(wl, reg, mask, val & mask);
}

/* mask: the bits that change at 20 MHz */
static void b67_phy_ax_bw_mod(struct b67_wl *wl,
			      const struct b67_phy_ax_tune *t, u16 reg,
			      u16 mask, u16 v20, u16 v40, u16 v80)
{
	b67_phy_ax_mod(wl, reg, mask | b67_phy_ax_bw_mask(t, v20, v40, v80),
		       b67_phy_ax_bw(t, v20, v40, v80));
}

static void b67_phy_ax_block(struct b67_wl *wl, const char *block)
{
	wl->ax.block = block;
}

/*
 * Until the bits of mask read as val, read every us microseconds; space
 * names the registers for the error
 */
static int __b67_phy_ax_poll(struct b67_wl *wl, const char *space,
			     u32 (*read)(struct b67_wl *wl, u16 reg),
			     u16 reg, u32 mask, u32 val, unsigned int us)
{
	unsigned int n;
	u32 v = 0;

	for (n = 0; n < B67_PHY_AX_POLL_LIMIT; n++) {
		v = read(wl, reg);
		if ((v & mask) == val)
			return 0;
		fsleep(us);
	}
	dev_err(&wl->core->dev, "%s: %s 0x%04x still 0x%04x after %u reads (until 0x%04x under 0x%04x); maccontrol 0x%08x, PHY 0x%03x 0x%04x, RF sequencer 0x%04x, mode 0x%04x, trigger 0x%04x\n",
		wl->ax.block, space, reg, v, B67_PHY_AX_POLL_LIMIT, val,
		mask, b67_read32(wl, B67_MMIO_MACCTL), B67_PHY_AX_TBL_GATE,
		b67_phy_read(wl, B67_PHY_AX_TBL_GATE),
		b67_phy_read(wl, B67_PHY_AX_RFSEQ_STATUS),
		b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE),
		b67_phy_read(wl, B67_PHY_AX_RFSEQ_TRIGGER));
	return -ETIMEDOUT;
}

static u32 b67_radio_ax_poll_read(struct b67_wl *wl, u16 reg)
{
	return b67_radio_read(wl, reg);
}

static u32 b67_phy_ax_poll_read(struct b67_wl *wl, u16 reg)
{
	return b67_phy_read(wl, reg);
}

static int b67_phy_ax_poll(struct b67_wl *wl, u16 reg, u16 val,
			   unsigned int us)
{
	return __b67_phy_ax_poll(wl, "PHY", b67_phy_ax_poll_read, reg, 0xffff,
				 val, us);
}

/**************************************************
 * Radio 20704.
 **************************************************/

/* Inference: radio 0x087a takes a measured value */
static void b67_radio_20704_pll_087a(struct b67_wl *wl)
{
	u16 v;

	v = b67_radio_read(wl, B67_RADIO_AX_PLL_0882);
	v &= B67_RADIO_AX_PLL_0882_MASK;
	b67_radio_rmw(wl, B67_RADIO_AX_PLL_087A,
		      B67_RADIO_AX_PLL_087A_MASK, v);
}

/* Inference: the bring-up and calibration of the PLL */
static void b67_radio_20704_pll_init(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t)
{
	static const u16 radio_080d[] = {
		0x080d, 0x080d, 0x080d, 0x080d, 0x080d, 0x080d, 0x080f,
	};
	unsigned int core;
	u16 co;

	b67_radio_set(wl, 0x0884, 0x0008);
	b67_radio_set(wl, 0x09fa, 0x0100);
	b67_radio_set(wl, 0x09fa, 0x1000);
	b67_radio_ax_rewrite(wl, 0x080e);
	b67_radio_set(wl, 0x080e, 0x0001);
	b67_radio_ax_rewrite_list(wl, 0, radio_080d, ARRAY_SIZE(radio_080d));
	b67_radio_set(wl, 0x080f, 0x0100);
	b67_radio_set(wl, 0x09f9, 0x2000);
	b67_radio_set(wl, 0x09f9, 0x4000);
	b67_radio_set(wl, 0x083c, 0x0032);
	b67_radio_ax_rewrite(wl, 0x0815);
	b67_radio_ax_rewrite(wl, 0x083d);
	b67_radio_set(wl, 0x0815, 0x0010);
	b67_radio_clear(wl, 0x09f9, 0x4000);
	b67_radio_clear(wl, 0x09f9, 0x2000);
	b67_radio_ax_rewrite(wl, 0x088b);
	b67_radio_set(wl, 0x09f9, 0x2000);
	b67_radio_ax_rewrite(wl, 0x087b);
	b67_radio_clear(wl, 0x087b, 0x0008);
	b67_radio_ax_rewrite(wl, 0x087b);
	b67_radio_set(wl, 0x087b, 0x0020);
	b67_radio_set(wl, 0x0815, 0x0040);
	fsleep(34);
	b67_radio_ax_rewrite(wl, 0x0812);
	b67_radio_clear(wl, 0x0812, 0x4000);
	fsleep(35);
	b67_radio_set(wl, 0x087b, 0x0001);
	fsleep(t->is_5g ? 30 : 29);
	b67_radio_read(wl, B67_RADIO_AX_PLL_0882);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_set(wl, 0x0056 + co, 0x0001);
		b67_radio_ax_rewrite(wl, 0x006a + co);
	}
	b67_radio_20704_pll_087a(wl);
	b67_radio_set(wl, 0x087b, 0x0040);
	b67_radio_set(wl, 0x087b, 0x0008);
	b67_radio_clear(wl, 0x087b, 0x0002);
	b67_radio_clear(wl, 0x087b, 0x0001);
	b67_radio_clear(wl, 0x09f9, 0x2000);
	b67_radio_set(wl, 0x09f9, 0x2000);
	b67_radio_set(wl, 0x09f9, 0x4000);
	b67_radio_set(wl, 0x0231, 0x0100);
	b67_radio_set(wl, 0x03e9, 0x0001);
	b67_radio_ax_rewrite(wl, 0x0813);
	b67_radio_set(wl, B67_RADIO_AX_PLL_087C, 0x0001);
	fsleep(t->is_5g ? 1013 : 1005);
	b67_radio_read(wl, B67_RADIO_AX_PLL_087C);
	b67_radio_read(wl, B67_RADIO_AX_PLL_087C);
	b67_radio_ax_mod(wl, 0x083d, t->is_5g ? 0x0004 : 0x0007, 0x0005);
	b67_radio_ax_rewrite(wl, 0x0815);
	b67_radio_ax_mod(wl, 0x083c, t->is_5g ? 0x0004 : 0x0007, 0x0005);
	b67_radio_ax_rewrite(wl, 0x0815);
	b67_radio_clear(wl, 0x0231, 0x0100);
	b67_radio_clear(wl, 0x03e9, 0x0001);
	b67_radio_clear(wl, 0x0813, 0x0080);
	b67_radio_clear(wl, B67_RADIO_AX_PLL_087C, 0x0001);
	b67_radio_clear(wl, 0x09f9, 0x4000);
	b67_radio_clear(wl, 0x09f9, 0x2000);
	b67_radio_set(wl, 0x09f9, 0x2000);
}

/* The result is the difference of the engine's two. */
static int b67_radio_20704_rccal_pass(struct b67_wl *wl,
				      const struct b67_phy_ax_tune *t,
				      const struct b67_radio_20704_rccal *p,
				      int *result)
{
	unsigned int band = t->is_5g ? 0 : 1;
	u16 res_2f4;
	int err;

	b67_radio_ax_rewrite(wl, B67_RADIO_AX_RCCAL_CTL);
	b67_radio_ax_mod(wl, B67_RADIO_AX_RCCAL_2F0, p->mod_2f0[0].mask,
			 p->mod_2f0[0].set);
	b67_radio_ax_mod(wl, B67_RADIO_AX_RCCAL_2F0, p->mod_2f0[1].mask,
			 p->mod_2f0[1].set);
	b67_radio_ax_mod(wl, B67_RADIO_AX_RCCAL_CTL, p->mod_2ee.mask,
			 p->mod_2ee.set);
	b67_radio_ax_mod(wl, B67_RADIO_AX_RCCAL_2EF, p->mod_2ef.mask,
			 p->mod_2ef.set);
	b67_radio_ax_rewrite(wl, B67_RADIO_AX_RCCAL_2F0);
	b67_radio_set(wl, B67_RADIO_AX_RCCAL_2F0, 0x0001);
	fsleep(39);
	b67_radio_ax_rewrite(wl, B67_RADIO_AX_RCCAL_CTL);
	b67_radio_set(wl, B67_RADIO_AX_RCCAL_CTL, B67_RADIO_AX_RCCAL_CTL_START);
	fsleep(p->start_us[band]);
	err = __b67_phy_ax_poll(wl, "radio", b67_radio_ax_poll_read,
				B67_RADIO_AX_RCCAL_STAT, B67_RADIO_AX_RCCAL_STAT_DONE,
				B67_RADIO_AX_RCCAL_STAT_DONE, p->poll_us[band]);
	if (err)
		return err;
	fsleep(p->done_us[band]);
	b67_radio_clear(wl, B67_RADIO_AX_RCCAL_CTL, B67_RADIO_AX_RCCAL_CTL_START);
	res_2f4 = b67_radio_read(wl, B67_RADIO_AX_RCCAL_RES_2F4);
	*result = b67_radio_read(wl, B67_RADIO_AX_RCCAL_RES_2F2) - res_2f4;
	b67_radio_clear(wl, B67_RADIO_AX_RCCAL_2F0, 0x0001);

	return 0;
}

/*
 * What the registers do is unknown. The factor is a fit: it gives every
 * captured value of the stock driver, and these are well within the bounds.
 */
static void b67_radio_20704_rccal_apply(struct b67_wl *wl, int result)
{
	int val = (result * 3137 + 256) >> 9;
	unsigned int core;
	u16 co;

	if (val < 0x1000 || val > 0x1400) {
		dev_warn(&wl->core->dev, "radio 20704: rccal result %d not used\n",
			 result);
		return;
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_rmw(wl, 0x0085 + co, 0xffff, val);
		b67_radio_rmw(wl, 0x0049 + co, 0xffff, val);
		b67_radio_rmw(wl, 0x004a + co, 0xffff, val);
	}
}

/*
 * Inference: an RC calibration. What uses the second pass's result is
 * unknown.
 */
static int b67_radio_20704_rccal(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	int results[ARRAY_SIZE(b67_radio_20704_rccal_passes)];
	unsigned int i;
	int err;

	for (i = 0; i < ARRAY_SIZE(b67_radio_20704_rccal_passes); i++) {
		err = b67_radio_20704_rccal_pass(wl, t,
						 &b67_radio_20704_rccal_passes[i],
						 &results[i]);
		if (err)
			return err;
	}
	b67_radio_20704_rccal_apply(wl, results[0]);

	return 0;
}

static int b67_radio_20704_init(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	u16 co;
	int err;

	b67_radio_20704_upload_inittabs(wl, t->is_5g);

	b67_radio_set(wl, 0x088b, 0x0001);
	b67_radio_set(wl, 0x088c, 0x0004);
	b67_radio_set(wl, 0x09f6, 0x4000);
	b67_radio_set(wl, B67_RADIO_AX_PLL_088A, 0x0001);
	b67_radio_set(wl, B67_RADIO_AX_PLL_088A, 0x0100);
	b67_radio_set(wl, B67_RADIO_AX_PLL_088A, 0x0002);
	b67_radio_ax_rewrite(wl, B67_RADIO_AX_PLL_088A);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_set(wl, 0x01f1 + co, 0x4000);
		b67_radio_set(wl, 0x01f1 + co, 0x8000);
		b67_radio_set(wl, 0x01f1 + co, 0x0002);
		b67_radio_set(wl, 0x01f1 + co, 0x2000);
		b67_radio_set(wl, 0x01f2 + co, 0x0001);
		b67_radio_set(wl, 0x01f2 + co, 0x0040);
		b67_radio_set(wl, 0x01f2 + co, 0x0800);
		b67_radio_set(wl, 0x01f2 + co, 0x1000);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_set(wl, 0x01f2 + co, 0x0020);
		b67_radio_set(wl, 0x01f2 + co, 0x0200);
		b67_radio_set(wl, 0x00a3 + co, 0x8000);
	}

	b67_phy_write(wl, 0x0417, 0x000d);
	b67_phy_write(wl, 0x0408, 0x0002);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0728, 0x0180);
	fsleep(t->is_5g ? 1033 : 1002);
	b67_phy_write(wl, 0x0417, 0x0004);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0728, 0x0080);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0720, 0x0180);

	b67_radio_20704_pll_init(wl, t);
	err = b67_radio_20704_rccal(wl, t);
	if (err)
		return err;

	b67_radio_clear(wl, 0x09f9, 0x2000);
	b67_radio_set(wl, 0x083e, 0x0020);
	b67_radio_set(wl, 0x083e, 0x0010);
	b67_radio_set(wl, 0x0837, 0x0020);
	b67_radio_set(wl, 0x0837, 0x0010);
	b67_radio_set(wl, 0x083e, 0x0400);
	b67_radio_set(wl, 0x083e, 0x0100);
	b67_radio_set(wl, 0x083e, 0x0200);
	b67_radio_set(wl, 0x083e, 0x0080);
	b67_radio_set(wl, 0x0818, 0x2000);
	b67_radio_set(wl, 0x0829, 0x0008);
	b67_radio_set(wl, 0x0829, 0x0002);
	b67_radio_set(wl, 0x0829, 0x0010);
	b67_radio_ax_rewrite(wl, 0x0827);
	b67_radio_set(wl, 0x0829, 0x1a00);
	b67_radio_ax_rewrite(wl, 0x0831);
	b67_radio_ax_rewrite(wl, 0x0825);
	b67_radio_ax_rewrite(wl, 0x0833);
	b67_radio_set(wl, 0x09f6, 0x8000);

	return 0;
}

static void b67_radio_20704_channel_setup_5g(struct b67_wl *wl,
					     const struct b67_phy_ax_tune *t)
{
	static const u16 radio_01c6[] = {
		0x01c6, 0x002d, 0x01c6, 0x01c9, 0x01c9, 0x01c9, 0x01f3,
	};
	static const u16 radio_09f6[] = {
		0x09f6, 0x088a, 0x088a, 0x09f6, 0x09f5,
	};
	unsigned int core;
	u16 co;

	b67_radio_ax_mod(wl, 0x09f5, 0x000f, t->e->radio_9f5);
	b67_radio_ax_mod(wl, 0x01f4, 0x000f, t->e->radio_1f4);
	b67_radio_ax_mod(wl, 0x03f4, 0x000f, t->e->radio_1f4);
	b67_radio_ax_mod(wl, 0x006e, 0xf000, t->e->radio_06e);
	b67_radio_ax_mod(wl, 0x026e, 0xf000, t->e->radio_06e);
	b67_radio_ax_rewrite(wl, 0x0073);
	b67_radio_ax_rewrite(wl, 0x0273);
	b67_radio_ax_mod(wl, 0x002d, t->sw ? 0x0001 : 0x0007, t->e->radio_02d);
	b67_radio_ax_mod(wl, 0x022d, t->sw ? 0x0001 : 0x0007, t->e->radio_02d);
	b67_radio_ax_mod(wl, 0x01c6, t->sw ? 0x0008 : 0x0038, t->e->radio_1c6);
	b67_radio_ax_mod(wl, 0x03c6, t->sw ? 0x0008 : 0x0038, t->e->radio_1c6);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_rewrite(wl, 0x01f1 + co);
		b67_radio_ax_rewrite(wl, 0x01f1 + co);
		b67_radio_ax_mod(wl, 0x01f6 + co, t->up & 0x0400, 0x0400);
		b67_radio_ax_rewrite(wl, 0x01f1 + co);
		b67_radio_ax_mod(wl, 0x01f6 + co, t->up & 0x0800, 0x0800);
		b67_radio_ax_mod(wl, 0x01f2 + co, t->up & 0x0100, 0x0100);
		b67_radio_ax_mod(wl, 0x01f2 + co, t->up & 0x0400, 0x0400);
		b67_radio_ax_mod(wl, 0x01f1 + co, t->up & 0x0400, 0x0000);
		b67_radio_ax_rewrite(wl, 0x0074 + co);
		b67_radio_ax_mod(wl, 0x0074 + co, t->up & 0x4000, 0x4000);
		b67_radio_ax_mod(wl, 0x0073 + co, t->up & 0x0001, 0x0001);
		b67_radio_ax_mod(wl, 0x002e + co, t->up & 0x0003, 0x0000);
		b67_radio_ax_rewrite(wl, 0x002e + co);
		if (!t->sw && !core)
			fsleep(27);
		b67_radio_ax_mod(wl, 0x0029 + co, t->up & 0x0001, 0x0001);
		b67_radio_ax_rewrite(wl, 0x01df + co);
		b67_radio_ax_mod(wl, 0x0018 + co, t->up & 0x0008, 0x0008);
		b67_radio_ax_mod(wl, 0x01c6 + co, t->up & 0x0004, 0x0004);
		b67_radio_ax_mod(wl, 0x0029 + co, t->up & 0x0004, 0x0004);
		b67_radio_ax_rewrite_list(wl, co, radio_01c6,
					  ARRAY_SIZE(radio_01c6));
		b67_radio_ax_mod(wl, 0x002d + co, t->up & 0x0010, 0x0010);
	}
	b67_radio_ax_mod(wl, B67_RADIO_AX_PLL_088A, t->up & 0x0080, 0x0080);
	b67_radio_ax_rewrite_list(wl, 0, radio_09f6, ARRAY_SIZE(radio_09f6));
}

static void b67_radio_20704_channel_setup_2g(struct b67_wl *wl,
					     const struct b67_phy_ax_tune *t)
{
	static const u16 radio_01f2[] = { 0x01f2, 0x01f2, 0x01f1, 0x01c9 };
	static const struct b67_phy_ax_gap gaps_01f2_i2[] = { { 2, 46 }, { } };
	static const u16 radio_01c6[] = {
		0x01c6, 0x002d, 0x002d, 0x01c9, 0x01c9, 0x01c9, 0x01f3,
	};
	unsigned int core;
	u16 co;

	if (!t->sw)
		fsleep(79);
	b67_radio_ax_mod(wl, 0x09f5, t->sw ? 0x0001 : 0x0007, t->e->radio_9f5);
	b67_radio_ax_rewrite(wl, 0x006e);
	b67_radio_ax_rewrite(wl, 0x026e);
	b67_radio_ax_mod(wl, 0x01f4, 0x0007, t->e->radio_1f4);
	b67_radio_ax_mod(wl, 0x03f4, 0x0007, t->e->radio_1f4);
	b67_radio_ax_mod(wl, 0x002d, t->sw ? 0x0003 : 0x000b, t->e->radio_02d);
	b67_radio_ax_mod(wl, 0x022d, t->sw ? 0x0003 : 0x000b, t->e->radio_02d);
	b67_radio_ax_mod(wl, 0x01c6, t->sw ? 0x0078 : 0x0048, t->e->radio_1c6);
	b67_radio_ax_mod(wl, 0x03c6, t->sw ? 0x0078 : 0x0048, t->e->radio_1c6);
	b67_radio_ax_mod(wl, 0x0073, t->up & 0x0004, 0x0000);
	b67_radio_ax_mod(wl, 0x0273, t->up & 0x0004, 0x0000);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_mod(wl, 0x01f1 + co, t->up & 0x0100, 0x0100);
		b67_radio_ax_mod(wl, 0x01f6 + co, t->up & 0x0800, 0x0800);
		b67_radio_ax_rewrite(wl, 0x01f1 + co);
		b67_radio_ax_mod(wl, 0x01f6 + co, t->up & 0x0400, 0x0400);
		b67_radio_ax_mod(wl, 0x01f1 + co, t->up & 0x0001, 0x0001);
		__b67_radio_ax_rewrite_list(wl, co, radio_01f2,
					    ARRAY_SIZE(radio_01f2),
					    !t->sw && !core ? gaps_01f2_i2 :
					    NULL);
		b67_radio_ax_mod(wl, 0x0074 + co, t->up & 0x0100, 0x0100);
		b67_radio_ax_rewrite(wl, 0x0074 + co);
		b67_radio_ax_rewrite(wl, 0x0073 + co);
		b67_radio_ax_rewrite(wl, 0x002e + co);
		b67_radio_set(wl, 0x01c6 + co, 0x0001);
		b67_radio_ax_mod(wl, 0x002d + co, t->up & 0x0010, 0x0010);
		b67_radio_ax_mod(wl, 0x002d + co, t->up & 0x0020, 0x0020);
		b67_radio_ax_rewrite(wl, 0x0018 + co);
		b67_radio_ax_rewrite(wl, 0x0029 + co);
		b67_radio_ax_mod(wl, 0x01c6 + co, t->up & 0x0004, 0x0000);
		b67_radio_ax_mod(wl, 0x0029 + co, t->up & 0x0004, 0x0004);
		b67_radio_ax_mod(wl, 0x01c6 + co, t->up & 0x0002, 0x0002);
		b67_radio_ax_rewrite_list(wl, co, radio_01c6,
					  ARRAY_SIZE(radio_01c6));
		b67_radio_ax_mod(wl, 0x01df + co, t->up & 0x2000, 0x2000);
		b67_radio_ax_mod(wl, B67_RADIO_AX_PLL_088A,
				 core ? 0 : t->up & B67_RADIO_AX_PLL_088A_TUNED,
				 B67_RADIO_AX_PLL_088A_TUNED);
		b67_radio_ax_rewrite(wl, 0x09f6);
		b67_radio_ax_rewrite(wl, 0x088a);
		b67_radio_ax_rewrite(wl, 0x088a);
		b67_radio_ax_rewrite(wl, 0x09f6);
		b67_radio_ax_rewrite(wl, 0x09f5);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_mod(wl, 0x002f + co, t->up & 0x0300, 0x0200);
		b67_radio_ax_mod(wl, 0x0030 + co, t->up & 0x0008, 0x0000);
		b67_radio_ax_rewrite(wl, 0x002e + co);
		b67_radio_clear(wl, 0x01c6 + co, 0x0001);
		b67_radio_clear(wl, 0x01c6 + co, 0x0078);
	}
}

static void b67_radio_20704_pll_setup(struct b67_wl *wl,
				      const struct b67_phy_ax_tune *t)
{
	u32 scaled = t->e->freq * t->e->pll_mult;
	static const u16 radio_0841[] = {
		0x0841, 0x0841, 0x0841, 0x0841, 0x0841, 0x0841, 0x0841, 0x0846,
	};
	static const u16 radio_0851[] = {
		0x0851, 0x084f, 0x0841, 0x0841, 0x0841, 0x082e,
	};
	static const struct b67_phy_ax_gap gaps_0851_i2[] = { { 5, 21 }, { } };
	static const u16 radio_0858[] = {
		0x0858, 0x0858, 0x0858, 0x0858, 0x0858, 0x085a,
	};
	static const u16 radio_0857[] = { 0x0857, 0x0857, 0x09f6, 0x09f6 };
	static const u16 radio_0841_2[] = {
		0x0841, 0x084f, 0x085c, 0x0841, 0x0841, 0x0841,
	};
	u16 pll_int, pll_frac;

	pll_int = scaled / B67_RADIO_AX_PLL_DIV;
	pll_frac = DIV_ROUND_CLOSEST((scaled % B67_RADIO_AX_PLL_DIV) << 16,
				     B67_RADIO_AX_PLL_DIV);

	b67_radio_ax_rewrite(wl, 0x09fa);
	b67_radio_ax_rewrite(wl, 0x082a);
	b67_radio_ax_mod(wl, 0x09f6, 0x2000, t->e->radio_9f6);
	b67_phy_ax_gap(t, 89, 30, 27, 28);
	b67_radio_set(wl, 0x085c, 0x0001);
	b67_radio_ax_mod(wl, 0x085c, t->up & 0x0002, 0x0002);
	b67_radio_ax_mod(wl, 0x085c, t->up & 0x0004, 0x0004);
	b67_radio_ax_mod(wl, 0x085c, t->up & 0x0008, 0x0008);
	b67_radio_ax_mod(wl, 0x085c, t->up & 0x0010, 0x0010);
	b67_radio_ax_mod(wl, 0x085c, t->up & 0x0020, 0x0020);
	b67_radio_ax_mod(wl, 0x083e, t->up & 0x0800, 0x0800);
	b67_radio_ax_mod(wl, 0x0879, t->up & 0x0003, 0x0003);
	b67_radio_ax_mod(wl, 0x0852, t->up & 0x0008, 0x0000);
	b67_radio_ax_mod(wl, 0x0843, t->up & 0x03e8, 0x01e0);
	b67_radio_ax_mod(wl, 0x0844, t->up & 0x0002, 0x0000);
	b67_radio_ax_mod(wl, 0x0847,
			 b67_phy_ax_sel(t, 0x00de, 0x000b, 0x0010, 0x0008),
			 t->e->radio_847);
	b67_phy_ax_gap(t, 0, 31, 0, 0);
	b67_radio_ax_rewrite(wl, 0x0847);
	b67_radio_ax_mod(wl, 0x0848, 0x0029, t->e->radio_848);
	b67_radio_ax_mod(wl, 0x0854,
			 b67_phy_ax_sel(t, 0x000f, 0x0000, 0x000d, 0x0000),
			 t->e->radio_854);
	b67_radio_ax_mod(wl, 0x084c,
			 b67_phy_ax_sel(t, 0x07fe, 0x0ff4, 0x07fe, 0x0fe4),
			 t->e->radio_84c);
	b67_radio_ax_mod(wl, 0x084d,
			 b67_phy_ax_sel(t, 0x0ffe, 0x0df4, 0x0ffe, 0x0de4),
			 t->e->radio_84d);
	b67_radio_ax_mod(wl, 0x084a, t->up & (t->is_5g ? 0x0017 : 0x0000),
			 0x0006);
	b67_radio_ax_mod(wl, 0x084b, t->up & (t->is_5g ? 0x0015 : 0x0000),
			 0x0010);
	b67_radio_ax_mod(wl, 0x0853, t->up & 0x0004, 0x0000);
	b67_radio_ax_rewrite_list(wl, 0, radio_0841, ARRAY_SIZE(radio_0841));
	b67_radio_ax_mod(wl, 0x0849,
			 b67_phy_ax_sel(t, 0x1fff, 0x001c, 0x07ff, 0x001c),
			 t->e->radio_849);
	__b67_radio_ax_rewrite_list(wl, 0, radio_0851, ARRAY_SIZE(radio_0851),
				    !t->is_5g && !t->sw ? gaps_0851_i2 : NULL);
	b67_radio_ax_mod(wl, B67_RADIO_AX_FREQ,
			 b67_phy_ax_sel(t, 0x1fff, 0x00ff, 0x03fd, 0x00ff) |
			 (t->wide & 0x1fff), t->e->freq);
	b67_radio_ax_rewrite(wl, 0x0842);
	b67_radio_ax_rewrite(wl, 0x0842);
	b67_radio_ax_mod(wl, B67_RADIO_AX_PLL_INT,
			 b67_phy_ax_sel(t, 0x07ff, 0x06bf, 0x01ff, 0x009f),
			 pll_int);
	b67_radio_ax_mod(wl, B67_RADIO_AX_PLL_FRAC, 0xffff, pll_frac);
	b67_radio_ax_rewrite(wl, 0x082e);
	b67_radio_ax_mod(wl, 0x0832, t->up & 0x0180, 0x0100);
	b67_radio_ax_rewrite(wl, 0x0832);
	b67_radio_ax_rewrite(wl, 0x0831);
	b67_radio_ax_rewrite(wl, 0x0830);
	b67_radio_ax_mod(wl, 0x0823,
			 b67_phy_ax_sel(t, 0x000a, 0x000f, 0x0000, 0x000f),
			 t->e->radio_823);
	b67_radio_ax_mod(wl, 0x0824,
			 b67_phy_ax_sel(t, 0x000a, 0x000f, 0x0000, 0x000f),
			 t->e->radio_824);
	b67_radio_ax_mod(wl, 0x0826,
			 b67_phy_ax_sel(t, 0x00c7, 0x00df, 0x0000, 0x001f),
			 t->e->radio_826);
	b67_radio_ax_mod(wl, 0x0826,
			 b67_phy_ax_sel(t, 0x0700, 0x0700, 0x0000, 0x0100),
			 t->e->radio_826);
	b67_radio_ax_mod(wl, 0x0821,
			 b67_phy_ax_sel(t, 0xe800, 0xff00, 0x0000, 0xff00) |
			 (t->wide & 0xff00), t->e->radio_821);
	b67_radio_ax_mod(wl, 0x0821,
			 b67_phy_ax_sel(t, 0x0019, 0x001f, 0x0000, 0x001f) |
			 (t->wide & 0x001f), t->e->radio_821);
	b67_radio_ax_mod(wl, 0x0822,
			 b67_phy_ax_sel(t, 0x2f00, 0x3f00, 0x0f00, 0x1f00) |
			 (t->wide & 0x3f00), t->e->radio_822);
	b67_radio_ax_mod(wl, 0x0822,
			 b67_phy_ax_sel(t, 0x0019, 0x001f, 0x0001, 0x001f) |
			 (t->wide & 0x001f), t->e->radio_822);
	b67_radio_ax_mod(wl, 0x081b, t->up & 0x1700, 0x0000);
	b67_radio_ax_mod(wl, 0x081b, 0x00fe, t->e->radio_81b);
	b67_radio_ax_rewrite(wl, 0x0833);
	b67_radio_ax_rewrite(wl, 0x0833);
	b67_radio_ax_mod(wl, 0x0833, t->up & 0x0008, 0x0000);
	b67_radio_ax_mod(wl, 0x0858, t->up & 0x0100, 0x0000);
	b67_radio_ax_rewrite_list(wl, 0, radio_0858, ARRAY_SIZE(radio_0858));
	b67_radio_ax_mod(wl, 0x085a,
			 b67_phy_ax_sel(t, 0x0c40, 0x0c40, 0x0000, 0x0c40),
			 t->e->radio_85a);
	b67_radio_ax_rewrite(wl, 0x0859);
	b67_radio_ax_mod(wl, 0x0855, t->up & 0x1000, 0x1000);
	b67_radio_ax_mod(wl, 0x0855, t->up & 0x0fff, 0x0fff);
	b67_radio_ax_mod(wl, 0x0856, t->up & 0x1000, 0x1000);
	b67_radio_ax_mod(wl, 0x0856, t->up & 0x007f, 0x007f);
	b67_radio_ax_rewrite_list(wl, 0, radio_0857, ARRAY_SIZE(radio_0857));
	b67_radio_set(wl, 0x09f9, 0x8000);
	b67_radio_ax_rewrite_list(wl, 0, radio_0841_2,
				  ARRAY_SIZE(radio_0841_2));
	b67_radio_ax_mod(wl, 0x0841, t->sw ? 0x0080 : 0x0000, 0x0000);
	b67_radio_set(wl, 0x0841, 0x0080);
	b67_radio_clear(wl, 0x082a, 0x0001);
	b67_radio_ax_mod(wl, 0x082a, t->sw ? 0x0001 : 0x0000, 0x0001);
	b67_phy_set(wl, 0x0070, 0x1000);
	b67_phy_clear(wl, 0x0070, 0x1000);
}

static void b67_radio_20704_channel_setup(struct b67_wl *wl,
					  const struct b67_phy_ax_tune *t)
{
	if (t->is_5g)
		b67_radio_20704_channel_setup_5g(wl, t);
	else
		b67_radio_20704_channel_setup_2g(wl, t);
	b67_radio_20704_pll_setup(wl, t);
}

/**************************************************
 * RF
 **************************************************/

static void b67_phy_ax_force_clock(struct b67_wl *wl, bool force)
{
	struct bcmn_device *core = wl->core;

	bcmn_awrite32(core, BCMN_IOCTL,
		      (bcmn_aread32(core, BCMN_IOCTL) & ~BCMN_IOCTL_FGC) |
		      (force ? BCMN_IOCTL_FGC : 0));
}

static void __b67_phy_ax_fgc_on(struct b67_wl *wl, unsigned int us1,
				unsigned int us2)
{
	b67_read16(wl, B67_MMIO_WEPCTL);
	b67_phy_ax_pause(us1);
	b67_phy_ax_force_clock(wl, true);
	b67_phy_ax_pause(us2);
	b67_maskset16(wl, B67_MMIO_WEPCTL,
		      (u16)~(B67_WEPCTL_UNK_8000 | B67_WEPCTL_UNK_0004),
		      B67_WEPCTL_UNK_0004);
}

static void b67_phy_ax_fgc_on(struct b67_wl *wl)
{
	__b67_phy_ax_fgc_on(wl, 0, 0);
}

/* After an RF sequence; a CCA reset ends with other bits */
static void b67_phy_ax_fgc_off(struct b67_wl *wl)
{
	b67_write16(wl, B67_MMIO_WEPCTL,
		    B67_WEPCTL_UNK_8000 | B67_WEPCTL_UNK_0002);
	b67_phy_ax_force_clock(wl, false);
}

static void __b67_phy_ax_reset_cca(struct b67_wl *wl, unsigned int us1,
				   unsigned int us2, unsigned int us4,
				   unsigned int us5)
{
	__b67_phy_ax_fgc_on(wl, us1, us2);
	b67_phy_set(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	b67_phy_ax_pause(us4);
	b67_phy_clear(wl, B67_PHY_AX_BBCFG, B67_PHY_AX_BBCFG_RSTCCA);
	b67_phy_ax_pause(us5);
	b67_write16(wl, B67_MMIO_WEPCTL, B67_WEPCTL_UNK_0002);
	b67_phy_ax_force_clock(wl, false);
	b67_write16(wl, B67_MMIO_WEPCTL,
		    B67_WEPCTL_UNK_8000 | B67_WEPCTL_UNK_0002);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_RFSEQ_MODE);
}

static void b67_phy_ax_reset_cca(struct b67_wl *wl)
{
	__b67_phy_ax_reset_cca(wl, 0, 0, 0, 0);
}

/*
 * The carrier search's registers of each RF core, then the CCA; the callers
 * write CLASSCTL first. @us5: the pause before core 0's fourth register.
 */
void b67_phy_ax_carrier_regs(struct b67_wl *wl, bool on, unsigned int us5)
{
	static const u16 regs[] = { 0x167d, 0x167c, 0x167f, 0x167e };
	unsigned int core, i;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			if (!core && i == 3)
				b67_phy_ax_pause(us5);
			b67_phy_rmw(wl, regs[i] +
				    core * B67_PHY_AX_CORE_STRIDE,
				    0x0010, on ? 0x0010 : 0);
		}
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_rmw(wl, 0x06d4 + core * B67_PHY_AX_CORE_STRIDE,
			    0x4000, on ? 0 : 0x4000);
	b67_phy_write(wl, B67_PHY_AX_CCA_OFF, on ? 0xffff : 0);
}

/* Inference: CLASSCTL has the carrier search of the PHY's classifier off. */
static void __b67_phy_ax_carrier_search(struct b67_wl *wl,
					const struct b67_phy_ax_tune *t,
					bool on, u16 classctl,
					unsigned int us5)
{
	b67_phy_read(wl, B67_PHY_AX_CLASSCTL);
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL,
		      t->bw ? classctl & ~0x0800 : classctl);
	b67_phy_ax_carrier_regs(wl, on, us5);
}

static void b67_phy_ax_carrier_search(struct b67_wl *wl,
				      const struct b67_phy_ax_tune *t, bool on,
				      u16 classctl)
{
	__b67_phy_ax_carrier_search(wl, t, on, classctl, 0);
}

/* Per core overrides; what they are of is unknown. */
static void b67_phy_ax_override_set(struct b67_wl *wl, unsigned int us4,
				    unsigned int us15)
{
	b67_phy_set(wl, 0x0601, 0x0100);
	b67_phy_set(wl, 0x0601, 0x0400);
	b67_phy_set(wl, 0x0601, 0x0800);
	b67_phy_set(wl, 0x0801, 0x0100);
	b67_phy_ax_pause(us4);
	b67_phy_set(wl, 0x0801, 0x0400);
	b67_phy_set(wl, 0x0801, 0x0800);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0010);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0020);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0080);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0400);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0200);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_UNK_173);
	b67_phy_clear(wl, 0x0601, 0x1000);
	b67_phy_clear(wl, 0x0601, 0x0080);
	b67_phy_clear(wl, 0x0801, 0x1000);
	b67_phy_ax_pause(us15);
	b67_phy_clear(wl, 0x0801, 0x0080);
	b67_phy_set(wl, B67_PHY_AX_UNK_173, 0x0040);
	b67_phy_ax_rewrite(wl, 0x046a);
}

static void b67_phy_ax_override_clear(struct b67_wl *wl,
				      unsigned int us10)
{
	b67_phy_clear(wl, 0x0601, 0x0100);
	b67_phy_clear(wl, 0x0601, 0x0400);
	b67_phy_clear(wl, 0x0601, 0x0800);
	b67_phy_clear(wl, 0x0801, 0x0100);
	b67_phy_clear(wl, 0x0801, 0x0400);
	b67_phy_clear(wl, 0x0801, 0x0800);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0010);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0020);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0080);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0400);
	b67_phy_ax_pause(us10);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0200);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_UNK_173);
	b67_phy_set(wl, 0x0601, 0x1000);
	b67_phy_set(wl, 0x0601, 0x0080);
	b67_phy_set(wl, 0x0801, 0x1000);
	b67_phy_set(wl, 0x0801, 0x0080);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0040);
	b67_phy_ax_rewrite(wl, 0x046a);
}

static int b67_phy_ax_rfseq_run(struct b67_wl *wl, u16 trigger,
				unsigned int poll_us)
{
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE,
		    B67_PHY_AX_RFSEQ_MODE_CORES | B67_PHY_AX_RFSEQ_MODE_TROVER);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_TRIGGER, trigger);
	return b67_phy_ax_poll(wl, B67_PHY_AX_RFSEQ_STATUS, 0, poll_us);
}

/*
 * An RF sequence under the forced clock, with bit 0 of the table gate set
 * around it if @gate. One that does not end in time is left with the same
 * end: the gate, WEPCTL, the clock and the sequencer's mode as after one
 * that ended, for the next switch or up.
 */
static int __b67_phy_ax_rfseq(struct b67_wl *wl, u16 trigger,
			      unsigned int poll_us, unsigned int us10,
			      unsigned int us2, unsigned int us6,
			      unsigned int us12, bool gate)
{
	int err;

	b67_phy_read(wl, 0x0480);
	b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_ax_pause(us2);
	b67_phy_ax_fgc_on(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_pause(us6);
	if (gate)
		b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	err = b67_phy_ax_rfseq_run(wl, trigger, poll_us);
	b67_phy_ax_pause(us10);
	if (gate)
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_pause(us12);
	b67_phy_ax_fgc_off(wl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, 0x0200);

	return err;
}

static int b67_phy_ax_rfseq(struct b67_wl *wl, u16 trigger,
			    unsigned int poll_us, unsigned int us10)
{
	return __b67_phy_ax_rfseq(wl, trigger, poll_us, us10, 0, 0, 0, true);
}

/* The TX pulse, with the pauses @us1 and @us2 around the rewrite of 0x01a5 */
static void __b67_phy_ax_tx_pulse(struct b67_wl *wl, u16 co, u16 set_0072,
				  u16 set_01a5, unsigned int us1,
				  unsigned int us2)
{
	b67_phy_set(wl, 0x0072, set_0072);
	b67_phy_clear(wl, 0x0072, 0x0004);
	b67_phy_ax_rewrite(wl, 0x0168);
	b67_phy_ax_pause(us1);
	b67_phy_ax_rewrite(wl, 0x01a5);
	b67_phy_ax_pause(us2);
	b67_phy_set(wl, 0x01a5, set_01a5);
	b67_phy_set(wl, 0x0727 + co, 0x0004);
	b67_phy_ax_rewrite(wl, 0x073c + co);
	b67_phy_clear(wl, 0x0727 + co, 0x0004);
}

static void b67_phy_ax_tx_pulse(struct b67_wl *wl, u16 co)
{
	__b67_phy_ax_tx_pulse(wl, co, 0x0004, 0, 0, 0);
}

static void __b67_phy_ax_tab32_write(struct b67_wl *wl, u16 v0, u16 v1,
				     const struct b67_phy_ax_gap *gaps)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		gaps = b67_phy_ax_gap_at(gaps, 4 * core);
		b67_phy_ax_tbl_lock(wl);
		gaps = b67_phy_ax_gap_at(gaps, 4 * core + 1);
		b67_axtab_write_locked(wl, 0x32, 0x063 + 4 * core, 16,
				       core ? v1 : v0);
		gaps = b67_phy_ax_gap_at(gaps, 4 * core + 2);
		b67_axtab_write_locked(wl, 0x32, 0x073 + 4 * core, 16,
				       core ? v1 : v0);
		gaps = b67_phy_ax_gap_at(gaps, 4 * core + 3);
		b67_phy_ax_tbl_unlock(wl);
	}
}

static void b67_phy_ax_tab32_write(struct b67_wl *wl, u16 v0, u16 v1)
{
	__b67_phy_ax_tab32_write(wl, v0, v1, NULL);
}

/**************************************************
 * MAC, shared memory, chip common
 **************************************************/

static void b67_phy_ax_pmu_mod(struct bcmn_drv_cc *cc, u16 reg, u32 mask,
			       u32 set)
{
	bcmn_pmu_read32(cc, reg);
	bcmn_pmu_maskset32(cc, reg, mask, set);
	bcmn_pmu_read32(cc, reg);
}

static void b67_phy_ax_cc_mod(struct bcmn_drv_cc *cc, u16 reg, u32 mask,
			      u32 set)
{
	bcmn_cc_read32(cc, reg);
	bcmn_cc_maskset32(cc, reg, mask, set);
	bcmn_cc_read32(cc, reg);
}

/* The dependencies of these PMU resources; what they are for is unknown. */
static void b67_phy_ax_pmu_peek_res(struct bcmn_drv_cc *cc, const u8 *res,
				    unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		bcmn_pmu_write32(cc, BCMN_CC_PMU_RES_TABSEL, res[i]);
		bcmn_pmu_read32(cc, BCMN_CC_PMU_RES_DEPMSK);
	}
}

static void b67_phy_ax_d11_peek(struct b67_wl *wl, u16 reg, unsigned int n,
				const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_read16(wl, reg);
	}
}

struct b67_phy_ax_shm {
	u16 offset;
	u16 value;
};

static void b67_phy_ax_shm_upload(struct b67_wl *wl,
				  const struct b67_phy_ax_shm *list,
				  unsigned int n)
{
	for (; n; n--, list++)
		b67_shm_write16(wl, B67_SHM_SHARED, list->offset,
				list->value);
}

static void __b67_phy_ax_shm_zero(struct b67_wl *wl, u16 offset,
				  unsigned int n,
				  const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_shm_write16(wl, B67_SHM_SHARED, offset + 2 * i, 0);
	}
}

static void __b67_phy_ax_shm_peek(struct b67_wl *wl, u16 offset,
				  unsigned int n,
				  const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_shm_read16(wl, B67_SHM_SHARED, offset + 2 * i);
	}
}

static void b67_phy_ax_shmx_upload(struct b67_wl *wl,
				   const struct b67_phy_ax_shm *list,
				   unsigned int n,
				   const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_shmx_write16(wl, list[i].offset, list[i].value);
	}
}

static void b67_phy_ax_obj_zero(struct b67_wl *wl, u16 routing, u16 index,
				unsigned int n)
{
	b67_shm_control_word(wl, routing, index);
	for (; n; n--)
		b67_write32(wl, B67_MMIO_SHM_DATA, 0);
}

/* Each entry is two words. */
static void b67_phy_ax_rcmta_clear(struct b67_wl *wl, unsigned int first,
				   unsigned int n,
				   const struct b67_phy_ax_gap *gaps)
{
	unsigned int i, step;
	u16 word;

	for (i = 0; i < 4 * n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		step = i % 4;
		word = first + i / 4 * 2 + step % 2;
		if (step < 2)
			b67_shm_read32(wl, B67_SHM_RCMTA, word);
		else
			b67_shm_write32(wl, B67_SHM_RCMTA, word, 0);
	}
}

/* Bit 31 reads 1 at 2.4 GHz. */
static void b67_phy_ax_psmx_mod(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t, u32 set)
{
	b67_maskset32(wl, B67_MMIO_PSMX_MACCTL,
		      t->is_5g ? ~B67_MACCTL_ENABLED :
				 ~(B67_MACCTL_GMODE | B67_MACCTL_ENABLED), set);
}

static int b67_phy_ax_psmx_suspend(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   unsigned int us)
{
	b67_phy_ax_psmx_mod(wl, t, 0);
	return __b67_phy_ax_poll(wl, "D11", b67_read32,
				 B67_MMIO_PSMX_IRQ_REASON, B67_IRQ_MAC_SUSPENDED,
				 B67_IRQ_MAC_SUSPENDED, us);
}

static void b67_phy_ax_psmx_enable(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_psmx_mod(wl, t, B67_MACCTL_ENABLED);
	b67_write32(wl, B67_MMIO_PSMX_IRQ_REASON, B67_IRQ_MAC_SUSPENDED);
}

/**************************************************
 * PHY setup: bands, bandwidth, gains, radio and AFE calibrations
 **************************************************/

/* Unknown: D11 0x69a selects one of two banks of D11 0x680 and 0x682. */
static void b67_phy_ax_d11_0680(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	b67_write16(wl, 0x69a, 0x14e4);
	b67_write16(wl, 0x680, b67_phy_ax_bw(t, 0x0101, 0x0a0a, 0x0d0d));
	b67_write16(wl, 0x682, b67_phy_ax_bw(t, 0x0201, 0x020a, 0x020d));
	b67_write16(wl, 0x69a, 0x04e4);
	b67_write16(wl, 0x680, b67_phy_ax_bw(t, 0x2929, 0x3131, 0x3434));
	b67_write16(wl, 0x682, b67_phy_ax_bw(t, 0x0229, 0x0231, 0x0234));
}

/* A1: the chanspec for the microcode, and the AFE */
static void b67_phy_ax_afe_up(struct b67_wl *wl,
			      const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_d11_0680(wl, t);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN, t->cs->chanspec);
	b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	b67_shmx_write16(wl, 0x005a, t->cs->chanspec);
	b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	fsleep(t->is_5g ? 29 : 22);
	b67_write16(wl, 0x3e6, 0x0000);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0728, 0x0000);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0720, 0x03ff);
	b67_phy_write(wl, 0x0415, 0x0000);
	b67_phy_write(wl, 0x040e, 0x0000);
	b67_phy_write(wl, 0x040c, 0x2000);
	b67_phy_write(wl, 0x0408, 0x0000);
	b67_phy_write(wl, 0x0417, 0x0000);
	b67_phy_write(wl, 0x0416, 0x000d);
	b67_phy_write(wl, 0x0408, 0x0007);
	fsleep(t->is_5g ? 1010 : 1083);
	b67_phy_write(wl, 0x0408, 0x0006);
}

/* A3: the overrides off, before the static tables */
static void b67_phy_ax_override_init(struct b67_wl *wl)
{
	static const u16 regs[][2] = {
		{ 0x073e, 0x0000 }, { 0x0725, 0x0000 }, { 0x0722, 0x0000 },
		{ 0x0723, 0x0000 }, { 0x0724, 0x0000 }, { 0x0725, 0x0000 },
		{ 0x0726, 0x0000 }, { 0x0727, 0x0000 }, { 0x0750, 0x0000 },
		{ 0x0728, 0x0080 }, { 0x0720, 0x0180 }, { 0x074d, 0x0000 },
		{ 0x074e, 0x0000 }, { 0x074f, 0x0000 }, { 0x0746, 0x0000 },
		{ 0x0689, 0x0000 }, { 0x1700, 0x0000 }, { 0x1702, 0x0000 },
		{ 0x1704, 0x0000 }, { 0x170a, 0x0000 }, { 0x170b, 0x0000 },
	};

	b67_phy_write(wl, 0x0410, 0x0077);
	b67_phy_ax_write_list(wl, B67_PHY_AX_BOTH_CORES, regs, ARRAY_SIZE(regs));
	b67_phy_ax_rewrite(wl, 0x0408);
	b67_phy_ax_rewrite(wl, 0x0747);
	b67_phy_ax_rewrite(wl, 0x0947);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0729, 0x0000);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0721, 0x5000);
}

/* Runs twice; the second time the modifies change nothing. */
static void b67_phy_ax_07d0_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t, bool again)
{
	static const u16 regs[][2] = {
		{ 0x07d0, 0xae00 }, { 0x07d1, 0x4d00 }, { 0x07d2, 0x001e },
		{ 0x07d3, 0x0010 }, { 0x07d6, 0x001a }, { 0x07d7, 0x001c },
		{ 0x07d8, 0x001e }, { 0x07d9, 0x000a }, { 0x173a, 0x2f00 },
		{ 0x1738, 0xffff }, { 0x1739, 0xffff }, { 0x07d0, 0x6d60 },
		{ 0x07d1, 0x9c40 }, { 0x07d8, 0x0012 }, { 0x07d9, 0x000e },
		{ 0x07dc, 0x001f },
	};

	if (again) {
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);
	}
	b67_phy_ax_rewrite(wl, 0x05a1);
	if (t->is_5g && !again)
		fsleep(21);
	b67_phy_ax_rewrite(wl, 0x05a0);
	b67_phy_ax_mod(wl, 0x05ab, again ? 0 : 0x0004, 0);
	b67_phy_write(wl, 0x1040, 0xf041);
	b67_phy_ax_mod(wl, 0x06f8, again ? 0 : 0x0020, 0);
	b67_phy_ax_mod(wl, 0x08f8, again ? 0 : 0x0020, 0);
	b67_phy_write(wl, 0x0141, 0x0a00);
	b67_phy_write(wl, 0x1041, 0x2fff);
	b67_phy_write(wl, 0x015e, 0x3840);
	b67_phy_write(wl, 0x1043, 0x0018);
	b67_phy_ax_tbl_lock(wl);
	if (!again) {
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
		b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);
	}
	b67_phy_ax_write_list(wl, B67_PHY_AX_BOTH_CORES, regs, ARRAY_SIZE(regs));
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0188, 0x001f);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_read(wl, 0x1040);
	b67_phy_ax_frontend(wl, t->bw, again && !t->wide ? 0 : 0x0324);
}

/*
 * The front end of the interference mode in force (phy/periodic.md 5a.7,
 * 5a.12 [M]): off at 20 MHz and on at 40 and 80 MHz, as the init and each
 * switch leave it, which the tempsense also ends with (5a.2 [M]). @clear:
 * the bits of P 0x035a that the off form clears before it sets 0x0024.
 */
void b67_phy_ax_frontend(struct b67_wl *wl, bool on, u16 clear)
{
	if (!on) {
		b67_phy_write(wl, 0x1100, 0x7000);
		b67_phy_write(wl, 0x013a, 0x003f);
		b67_phy_write(wl, 0x0358, 0xc07f);
		b67_phy_write(wl, 0x0359, 0x0064);
		b67_phy_ax_mod(wl, 0x035a, clear, 0x0024);
		b67_phy_read(wl, 0x013a);
		return;
	}
	b67_phy_write(wl, 0x1100, 0x7800);
	b67_phy_write(wl, 0x0358, 0x80c4);
	b67_phy_write(wl, 0x0359, 0x037f);
	b67_phy_write(wl, 0x035a, 0x3340);
	b67_phy_write(wl, 0x013a, 0x0048);
	b67_phy_clear(wl, B67_PHY_AX_UNK_16C, 0x8000);
	b67_phy_write(wl, 0x1101, 0x0200);
	b67_phy_write(wl, 0x110f, 0x0280);
	b67_phy_read(wl, 0x013a);
}

/*
 * The radar block's fields of the chanspec's bandwidth, P 0x250 to 0x264, as
 * a 5 GHz init writes them, with P 0x25a = 1 (phy/dfs.md 3.1 burst A, 14
 * [M]). P 0x25c, the detector's enable, and the thresholds before it are the
 * caller's; so is the channel's extra after it (b67_phy_ax_radar_extra()).
 */
void b67_phy_ax_radar_fields(struct b67_wl *wl, u16 chanspec)
{
	unsigned int bw = b67_chanspec_bw(chanspec);

	b67_phy_write(wl, 0x0250, b67_phy_ax_bw_of(bw, 0xa419, 0xac32, 0xac64));
	b67_phy_write(wl, 0x025a, 0x0001);
	b67_phy_write(wl, 0x025b, b67_phy_ax_bw_of(bw, 0x0008, 0x0010, 0x001f));
	b67_phy_write(wl, 0x025d, 0x0000);
	b67_phy_write(wl, 0x025e, 0x34a3);
	b67_phy_write(wl, 0x025f, 0x5f88);
	b67_phy_write(wl, 0x0260, 0x3237);
	b67_phy_write(wl, 0x0261, 0x0014);
	b67_phy_write(wl, 0x0262, b67_phy_ax_bw_of(bw, 0x0258, 0x04b0, 0x0960));
	b67_phy_write(wl, 0x0263, b67_phy_ax_bw_of(bw, 0x0019, 0x0032, 0x0064));
	b67_phy_write(wl, 0x0264, b67_phy_ax_bw_of(bw, 0x0141, 0x0341, 0x0541));
}

/*
 * The 5 GHz channel's extra, right after the radar block's fields, from
 * channel 100 on (the centre channel): P 0x25e = 0xb4a3 (bit 15 set) at
 * 20 MHz, P 0x25f = 0x5e88 (bit 8 cleared) at 80 MHz, none at 40 MHz.
 * phy/channels.md 9 (P 0x25e, 149-165/20) and G1 (P 0x25f: the 80 MHz ups at
 * 149-161, 5f88 alone at every 40 MHz up, 149l-161u included), phy/dfs.md 14
 * (100-144/20 and /80, not 100/40) [M]. With radar and without (dfs.md 11.7).
 * Returns whether it wrote one.
 */
bool b67_phy_ax_radar_extra(struct b67_wl *wl, u16 chanspec)
{
	unsigned int bw = b67_chanspec_bw(chanspec);

	if (!b67_chanspec_5g(chanspec) ||
	    FIELD_GET(B67_CHANSPEC_CHAN, chanspec) < 100 || bw == 1)
		return false;
	if (bw)
		b67_phy_write(wl, 0x025f, 0x5e88);
	else
		b67_phy_write(wl, 0x025e, 0xb4a3);
	return true;
}

/* The radar block of an init, with the detector off */
static void b67_phy_ax_025c_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	u16 chanspec = t->cs->chanspec;

	b67_phy_write(wl, 0x025c, 0x0000);
	b67_phy_ax_radar_fields(wl, chanspec);
	/* Without the extra, P 0x025e once more */
	if (!b67_phy_ax_radar_extra(wl, chanspec))
		b67_phy_write(wl, 0x025e, 0x34a3);
}

/* Table 0x14 of A5, of 48-bit cells; the band's tables write some again */
static const u16 b67_phy_ax_t14[] = {
	0x703c, 0x001c, 0x0000,
	0x7014, 0x001c, 0x0000,
	0x700e, 0x002c, 0x0000,
	0x702c, 0x002c, 0x0000,
	0x6020, 0x0020, 0x0000,
	0x0400, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000,
};

/* A5 */
static void b67_phy_ax_phy_setup(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_gap gaps_3f_5g[] = {
		{ 71, 53 }, { 75, 87 }, { 113, 24 }, { 114, 191 }, { 129, 54 },
		{ 170, 26 }, { 180, 47 }, { },
	};
	static const struct b67_phy_ax_gap gaps_3f_2g[] = {
		{ 13, 22 }, { 25, 81 }, { 30, 22 }, { 32, 80 }, { 49, 37 },
		{ 53, 24 }, { 58, 59 }, { 93, 56 }, { 100, 49 }, { 110, 90 },
		{ 118, 67 }, { 125, 32 }, { 159, 93 }, { 172, 79 }, { 186, 34 },
		{ 196, 47 }, { },
	};
	static const u32 t10_1000[] = {
		0x11141000, 0x133c1228, 0x15641450, 0x178c1678,
		0x19b418a0, 0x1bdc1ac8, 0x1e041cf0, 0x00001f18,
	};
	static const u16 overrides[][2] = {
		{ 0x0749, 0x0000 }, { 0x073e, 0x0000 }, { 0x0725, 0x0000 },
		{ 0x0720, 0x0000 }, { 0x0721, 0x0000 }, { 0x0722, 0x0000 },
		{ 0x0723, 0x0000 }, { 0x0724, 0x0000 }, { 0x1704, 0x0000 },
		{ 0x074d, 0x0000 }, { 0x0726, 0x0000 }, { 0x0727, 0x0000 },
		{ 0x1702, 0x0000 }, { 0x1700, 0x0000 }, { 0x0750, 0x0000 },
	};
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0645, 0x025c);
	b67_phy_write(wl, 0x0416, 0x0000);
	b67_phy_write(wl, 0x0408, 0x0306);
	b67_phy_write(wl, 0x0410, 0x0001);
	b67_phy_ax_write_list(wl, B67_PHY_AX_BOTH_CORES, overrides,
			      ARRAY_SIZE(overrides));
	b67_phy_write(wl, 0x0417, 0x0004);
	b67_phy_write(wl, 0x0416, 0x000d);
	if (t->is_5g)
		fsleep(23);
	b67_phy_ax_rewrite(wl, 0x0408);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x074c, 0x0000);
	b67_phy_set(wl, 0x129f, 0x0001);

	b67_axtab_zerofill(wl, 0x3f, 0x000, 32, 228,
			   t->is_5g ? gaps_3f_5g : gaps_3f_2g);
	if (t->is_5g) {
		fsleep(25);
		b67_axtab_write_cells(wl, 0x14, 0x000, 48, 7, b67_phy_ax_t14);
	} else {
		b67_axtab_write_cells(wl, 0x14, 0x000, 48, 5, b67_phy_ax_t14);
		b67_phy_ax_tbl_lock(wl);
		fsleep(58);
		b67_axtab_write_bulk_locked(wl, 0x14, 0x005, 48, 1,
					    &b67_phy_ax_t14[5 * 3]);
		b67_phy_ax_tbl_unlock(wl);
		b67_axtab_write_bulk(wl, 0x14, 0x006, 48, 1,
				     &b67_phy_ax_t14[6 * 3]);
	}

	b67_phy_ax_rewrite(wl, 0x01b0);
	b67_phy_read(wl, B67_PHY_AX_VERSION);
	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_REGCTL_ADDR, ~0, 0);
	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_REGCTL_DATA, ~0, 0);
	b67_phy_ax_cc_mod(cc, BCMN_CC_GPIOCTL, ~0, 0);
	b67_phy_set(wl, 0x016e, 0x0002);
	b67_phy_set(wl, 0x016e, 0x0001);
	b67_phy_set(wl, 0x016e, 0x0010);
	b67_phy_write(wl, 0x016f, 0x07d0);
	b67_phy_write(wl, 0x0170, 0x07d0);

	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_rewrite(wl, 0x10f7);
	b67_phy_ax_rewrite(wl, 0x1120);
	if (!t->is_5g)
		fsleep(42);
	b67_axtab_write_bulk_locked(wl, 0x10, 0x1000, 32, 8, t10_1000);
	fsleep(t->is_5g ? 27 : 24);
	b67_axtab_write_bulk_locked(wl, 0x10, 0x1040, 32, 64,
				    b67_axtab_0x10_0x1040);
	fsleep(t->is_5g ? 219 : 178);
	b67_axtab_write_locked(wl, 0x10, 0x1020, 32, 0x0e000c00);
	b67_phy_ax_tbl_unlock(wl);

	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_MODE,
		      B67_PHY_AX_RFSEQ_MODE_TROVER);
	if (t->is_5g)
		b67_phy_ax_025c_setup(wl, t);
	b67_phy_ax_07d0_setup(wl, t, false);
}

static void b67_radio_ax_0075(struct b67_wl *wl,
			      const struct b67_phy_ax_tune *t)
{
	static const u16 regs[] = { 0x0075, 0x0075, 0x0075 };
	unsigned int core;
	u16 co;

	/* As P 0x13a */
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01ba, t->bw ? 0x0048 : 0x003f);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_rewrite_list(wl, co, regs, ARRAY_SIZE(regs));
		b67_radio_clear(wl, 0x0070 + co, 0x0040);
		b67_radio_ax_rewrite(wl, 0x0076 + co);
	}
}

/* Cells 8 to 13 of the tables 0x144 and 0x164 on 5 GHz */
static const u16 b67_phy_ax_t144_5g[] = {
	0x0000, 0x0000, 0x0000, 0x0000, 0x0064, 0x0064,
};

static void b67_phy_ax_tab144_init(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	unsigned int core;

	b67_phy_ax_tbl_lock(wl);
	if (!t->is_5g)
		fsleep(23);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_axtab_peek_locked(wl, 0x144 + core * 0x20, 0x008, 16, 6);
		fsleep(core ? 22 : (t->is_5g ? 25 : 52));
		b67_axtab_write_bulk_locked(wl, 0x144 + core * 0x20, 0x008,
					    16, 6,
					    t->is_5g ? b67_phy_ax_t144_5g :
					    (const u16 *)b67_axtab_zero);
	}
	b67_phy_ax_tbl_unlock(wl);
}

/* The chanspec for the microcode of a channel switch */
static int b67_phy_ax_switch_start(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	int err;

	/*
	 * 0x025e as an init of a lower channel has it: A3 to A5. PHY 0x250 bits
	 * 15:8, 0x25f and 0x264 keep the last init's, whatever the bandwidth
	 * now, as with stock (channels.md, addendum specG G1: none of 76
	 * switches changes them).
	 */
	if (t->is_5g)
		b67_phy_write(wl, 0x025e, 0x34a3);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_CHAN,
			t->cs->chanspec);
	err = b67_phy_ax_psmx_suspend(wl, t, t->is_5g ? 11 : 30);
	if (err)
		return err;
	b67_shmx_write16(wl, 0x005a, t->cs->chanspec);
	b67_phy_ax_psmx_enable(wl, t);

	return 0;
}

static void b67_phy_ax_override_clear_init(struct b67_wl *wl)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_clear(wl, 0x0601 + co, 0x0100);
		b67_phy_clear(wl, 0x0601 + co, 0x0400);
		b67_phy_ax_rewrite(wl, 0x0601 + co);
	}
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0010);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0020);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0080);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0400);
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0200);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_UNK_173);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_rewrite(wl, 0x0601 + co);
		b67_phy_ax_rewrite(wl, 0x0601 + co);
	}
	b67_phy_clear(wl, B67_PHY_AX_UNK_173, 0x0040);
	b67_phy_set(wl, 0x046a, 0x001e);
}

static void b67_phy_ax_first_reset_cca(struct b67_wl *wl,
				       const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_tbl_lock(wl);
	__b67_phy_ax_reset_cca(wl, 0, 0, b67_phy_ax_sel(t, 0, 34, 0, 0),
			       b67_phy_ax_sel(t, 0, 39, 0, 0));
	b67_phy_ax_tbl_unlock(wl);
}

static void b67_phy_ax_0725_clear(struct b67_wl *wl, u16 mask)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x0725 + co, mask & 0x0001, 0);
		b67_phy_ax_mod(wl, 0x0725 + co, mask & 0x0200, 0);
		b67_phy_ax_mod(wl, 0x0725 + co, mask & 0x0040, 0);
	}
}

static void b67_radio_ax_0088_clear(struct b67_wl *wl, u16 mask,
				    unsigned int us)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_read(wl, 0x073e + co);
		b67_phy_read(wl, 0x073e + co);
		b67_phy_set(wl, 0x073e + co, 0x1000);
		b67_phy_ax_rewrite(wl, 0x073e + co);
		b67_phy_ax_rewrite(wl, 0x073e + co);
		b67_phy_set(wl, 0x073e + co, 0x0080);
		b67_phy_set(wl, 0x073e + co, 0x0400);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_mod(wl, 0x0088 + co, mask & 0x0002, 0);
		b67_radio_ax_rewrite(wl, 0x01f5 + co);
		b67_radio_ax_mod(wl, 0x0088 + co, mask & 0x0100, 0);
		b67_radio_ax_rewrite(wl, 0x01f5 + co);
		b67_radio_ax_mod(wl, 0x0088 + co, mask & 0x0400, 0);
		if (core)
			b67_phy_ax_pause(us);
		b67_radio_ax_rewrite(wl, 0x01f5 + co);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_rewrite(wl, 0x073e + co);
		b67_phy_clear(wl, 0x073e + co, 0x1000);
		b67_phy_ax_rewrite(wl, 0x073e + co);
		b67_phy_clear(wl, 0x073e + co, 0x0080);
		b67_phy_clear(wl, 0x073e + co, 0x0400);
	}
}

/* Only an init: what it changes keeps through the channel switches. */
static void b67_phy_ax_chan_tune_init(struct b67_wl *wl,
				      const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	u16 co;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0040);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0080);
	b67_phy_set(wl, 0x0600, 0x0008);
	b67_phy_set(wl, 0x0800, 0x0008);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0200);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0010);
	b67_phy_set(wl, 0x01ce, 0x0800);
	b67_phy_ax_rewrite(wl, 0x01ce);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_write(wl, 0x01f2, 0x00c8);
	b67_phy_write(wl, 0x0025, 0x0030);
	b67_phy_ax_force_clock(wl, false);
	b67_phy_ax_rewrite(wl, 0x040f);
	b67_phy_set(wl, 0x0298, 0x1400);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_clear(wl, 0x167c + co, 0x0020);
		b67_phy_clear(wl, 0x167d + co, 0x0020);
		b67_phy_clear(wl, 0x167e + co, 0x0020);
		b67_phy_clear(wl, 0x167f + co, 0x0020);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_rmw(wl, 0x1668 + co, 0x0018, 0x0010);
		b67_phy_ax_mod(wl, 0x1669 + co,
			       (t->is_5g ? 0x0018 : 0) | (t->wide & 0x0018),
			       0x0010);
		b67_phy_rmw(wl, 0x166a + co, 0x0018, 0x0010);
		b67_phy_rmw(wl, 0x166b + co, 0x0018, 0x0010);
	}
	if (t->is_5g)
		fsleep(172);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_rmw(wl, 0x1674 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1675 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1676 + co, 0x0d00, 0x0500);
		b67_phy_rmw(wl, 0x1677 + co, 0x0d00, 0x0500);
		b67_phy_ax_rewrite(wl, 0x0690 + co);
		b67_phy_ax_rewrite(wl, 0x0690 + co);
		b67_phy_rmw(wl, 0x06e8 + co, 0x5a00, 0x4000);
		b67_phy_rmw(wl, 0x06fe + co, 0x5b00, 0x4000);
		b67_phy_set(wl, 0x06f7 + co, 0x0100);
	}
	b67_phy_set(wl, 0x1030, 0x0100);
	b67_phy_clear(wl, 0x02e3, 0x0c00);
	b67_phy_clear(wl, 0x02e3, 0x0006);
	b67_phy_set(wl, 0x01ce, 0x0200);
	b67_phy_ax_rewrite(wl, 0x0176);
	b67_phy_clear(wl, 0x0176, 0x0002);
	b67_phy_clear(wl, 0x0364, 0x00ff);
	b67_phy_ax_rewrite(wl, 0x0176);
}

/* The bandwidth in the core's I/O control */
u32 b67_phy_ax_ioctl_bw(u16 chanspec)
{
	switch (FIELD_GET(B67_CHANSPEC_BW, chanspec)) {
	case B67_CHANSPEC_BW_40:
		return B67_BCMA_IOCTL_PHY_BW_40MHZ;
	case B67_CHANSPEC_BW_80:
		return B67_BCMA_IOCTL_PHY_BW_80MHZ;
	default:
		return B67_BCMA_IOCTL_PHY_BW_20MHZ;
	}
}

static void b67_phy_ax_ioctl_bw_set(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t)
{
	b67_ioctl_maskset(wl->core, ~B67_BCMA_IOCTL_PHY_BW,
			  b67_phy_ax_ioctl_bw(t->cs->chanspec));
}

/* A6 */
static int b67_phy_ax_chan_tune(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	int err;

	if (t->sw) {
		err = b67_phy_ax_switch_start(wl, t);
		if (err)
			return err;
	} else {
		b67_radio_ax_0075(wl, t);
		b67_phy_ax_tab144_init(wl, t);
	}
	b67_phy_ax_0725_clear(wl, t->sw ? 0xffff : 0);
	if (t->sw)
		b67_phy_ax_override_clear(wl, 0);
	else
		b67_phy_ax_override_clear_init(wl);
	b67_phy_ax_first_reset_cca(wl, t);
	b67_radio_ax_0088_clear(wl, t->sw ? 0xffff : 0,
				b67_phy_ax_sel(t, 158, 0, 0, 0));

	b67_phy_clear(wl, 0x016b, 0x0020);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_read(wl, B67_PHY_AX_CORECAP);
	if (!t->sw)
		b67_phy_ax_force_clock(wl, false);
	else if (t->bw_set)
		b67_phy_ax_ioctl_bw_set(wl, t);
	b67_phy_ax_mod(wl, 0x0003, t->is_5g ? t->up & 0x0100 : 0, 0x0100);
	__b67_phy_ax_reset_cca(wl, b67_phy_ax_sel(t, 222, 0, 0, 0), 0, 0, 0);
	if (t->bw_set) {
		b67_phy_set(wl, 0x0728, 0x0100);
		b67_phy_clear(wl, 0x0728, 0x0100);
	}

	b67_radio_20704_channel_setup(wl, t);
	b67_phy_write(wl, 0x107d, t->cs->chanspec & B67_CHANSPEC_CHAN);
	if (!t->sw)
		b67_phy_ax_chan_tune_init(wl, t);

	return 0;
}

static void b67_phy_ax_band_regs(struct b67_wl *wl)
{
	static const u16 phy_0160[] = { 0x0160, 0x0160, 0x01b0, 0x0402 };
	unsigned int core;
	u16 co;

	b67_axtab_write(wl, 0x07, 0x0e8, 16, 0x000a);
	b67_axtab_write(wl, 0x07, 0x0e7, 16, 0x002c);
	b67_axtab_write(wl, 0x07, 0x36e, 16, 0x0004);
	b67_axtab_write(wl, 0x07, 0x37e, 16, 0x0004);
	b67_phy_write(wl, 0x01f7, 0x1020);
	b67_phy_write(wl, 0x02e0, 0x07aa);
	b67_phy_clear(wl, 0x02f8, 0x0080);
	b67_phy_clear(wl, 0x02f8, 0x4000);
	b67_phy_set(wl, 0x1302, 0x0001);
	b67_phy_ax_rewrite(wl, 0x1302);
	b67_phy_ax_rewrite(wl, 0x1302);
	b67_phy_ax_rewrite(wl, 0x1302);
	b67_phy_set(wl, 0x1307, 0x03ca);
	b67_phy_set(wl, 0x1308, 0x069a);
	b67_phy_set(wl, 0x1309, 0x087a);
	b67_phy_set(wl, 0x130a, 0x035c);
	b67_phy_set(wl, 0x130b, 0x0442);
	b67_phy_set(wl, 0x130c, 0x04ec);
	b67_phy_ax_rewrite(wl, 0x0177);
	b67_phy_ax_rewrite(wl, 0x01a9);
	b67_phy_ax_rewrite(wl, 0x01a9);
	b67_phy_set(wl, 0x037c, 0x0001);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_set(wl, 0x1632 + co, 0x0001);
		b67_phy_set(wl, 0x1653 + co, 0x0001);
	}
	b67_phy_ax_rewrite(wl, 0x0175);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_write(wl, 0x0443, 0x001f);
	b67_phy_set(wl, 0x10f7, 0x0002);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0x0c00);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0xc000);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0x000c);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0x00c0);
	b67_phy_ax_rewrite_list(wl, 0, phy_0160, ARRAY_SIZE(phy_0160));
	b67_phy_write(wl, 0x001e, 0x0000);
	b67_phy_ax_rewrite(wl, 0x001c);
	b67_phy_set(wl, 0x029e, 0x0002);
	b67_phy_write(wl, 0x03be, 0x0107);
	b67_phy_rmw(wl, 0x11c0, 0x00d0, 0x0050);
	b67_phy_clear(wl, 0x11c3, 0x00e0);
	b67_phy_set(wl, 0x0046, 0x4000);
	b67_phy_set(wl, 0x0046, 0x2000);
	b67_phy_set(wl, 0x0046, 0x1000);
	b67_phy_set(wl, 0x0046, 0x0800);
	b67_phy_clear(wl, 0x0413, 0x0080);
	b67_phy_clear(wl, 0x0413, 0x0100);
	b67_phy_write(wl, 0x12a8, 0x0380);
	b67_phy_write(wl, 0x12a9, 0x060a);
	b67_phy_ax_rewrite(wl, 0x0164);
	b67_phy_rmw(wl, 0x11c0, 0x02d0, 0x0280);
	b67_phy_set(wl, 0x113b, 0x8000);
	b67_phy_clear(wl, 0x1310, 0x0004);
	b67_phy_set(wl, 0x1330, 0x0004);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, 0x0000);
	b67_phy_ax_rewrite(wl, 0x01ca);
	b67_phy_ax_reset_cca(wl);
}

static void b67_phy_ax_band_regs_2(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	static const u16 phy_02d1[] = {
		0x02d1, 0x02d1, 0x02d1, 0x02d1, 0x02d2, 0x02d2, 0x02d2, 0x02d2,
		0x03a9,
	};
	static const u16 phy_040d[] = {
		0x040d, 0x02dc, 0x02dc, 0x01ce, 0x01ce,
	};
	static const struct b67_phy_ax_gap gaps_040d_i2[] = { { 1, 47 }, { } };
	unsigned int core;
	u16 co;

	b67_phy_ax_rewrite(wl, 0x0072);
	b67_phy_clear(wl, 0x01b0, 0x0020);
	b67_phy_ax_rewrite(wl, 0x01b1);
	b67_phy_clear(wl, 0x01b6, 0x8000);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_set(wl, 0x0690 + co, 0x0200);
		if (t->is_5g && !core)
			fsleep(144);
		b67_phy_set(wl, 0x0690 + co, 0x0400);
		b67_phy_ax_rewrite(wl, 0x06f7 + co);
	}
	b67_phy_write(wl, 0x01e6, 0x0040);
	b67_phy_write(wl, 0x0020, 0x0011);
	b67_phy_write(wl, 0x0027, 0x02a8);
	b67_phy_ax_rewrite_list(wl, 0, phy_02d1, ARRAY_SIZE(phy_02d1));
	b67_phy_write(wl, 0x0358, 0xc07f);
	b67_phy_write(wl, 0x0359, 0x0064);
	b67_phy_ax_mod(wl, 0x035a, t->wide & 0x0324, 0x0024);
	b67_phy_ax_rewrite(wl, 0x0160);
	b67_phy_ax_rewrite(wl, 0x0160);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, 0x0200);
	b67_phy_write(wl, 0x01eb, 0x0208);
	__b67_phy_ax_rewrite_list(wl, 0, phy_040d, ARRAY_SIZE(phy_040d),
				  !t->is_5g ? gaps_040d_i2 : NULL);
	b67_phy_write(wl, 0x104c, 0x1808);
	b67_phy_write(wl, 0x104d, 0x1810);
	b67_phy_write(wl, 0x1293, 0x1000);
	b67_phy_write(wl, 0x1294, 0x0e80);
	b67_phy_write(wl, 0x12a0, 0x1828);
	b67_phy_write(wl, 0x12a2, 0x1868);
	b67_phy_write(wl, 0x10ef, 0x0040);
	b67_phy_set(wl, 0x1260, 0x0001);
	b67_phy_set(wl, 0x12a3, 0x0800);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_UNK_173);
	b67_phy_write(wl, 0x1303, 0x0003);
	b67_phy_write(wl, 0x12d7, 0x00c0);
	b67_phy_write(wl, 0x12d8, 0x0141);
	b67_phy_write(wl, 0x12d9, 0x00c0);
	b67_phy_write(wl, 0x12da, 0x0141);
	b67_phy_write(wl, 0x0316, 0x0369);
	b67_phy_write(wl, 0x0317, 0x00bb);
}

/* Table 0x148 of the gain copies; cells 1 to 6 are tables 0x7f's and 0x9f's */
static const u32 b67_phy_ax_t148[] = {
	0x0a984321, 0x0aaa6433, 0x0aaa7544, 0x0aaa9766, 0x0aaaa876,
	0x0aaaa997, 0x0aaaa877, 0x0aaaaaaa, 0x0aaaaaaa,
};

static void b67_phy_ax_band_tables(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	const u16 *t0a = t->is_5g ? b67_axtab_0x0a_5g : b67_axtab_0x0a_2g;

	if (t->is_5g)
		fsleep(45);
	b67_axtab_write_bulk_locked(wl, 0x0a, 0x000, 16, 32, t0a);
	fsleep(t->is_5g ? 46 : 41);
	b67_axtab_write_bulk_locked(wl, 0x0a, 0x100, 16, 32, t0a);
	fsleep(t->is_5g ? 51 : 46);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x020, 16, 16,
				    b67_axtab_0x07_0x020);
	fsleep(24);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x090, 16, 16,
				    b67_axtab_0x07_0x090);
	fsleep(23);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x000, 16, 16,
				    b67_axtab_0x07_0x000);
	fsleep(t->is_5g ? 23 : 24);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x070, 16, 16,
				    b67_axtab_0x07_0x070);
	b67_phy_set(wl, 0x0408, 0x2000);
	b67_axtab_write_bulk_locked(wl, 0x14, 0x000, 48, 1,
				    &b67_phy_ax_t14[0 * 3]);
	b67_axtab_write_bulk_locked(wl, 0x14, 0x001, 48, 1,
				    &b67_phy_ax_t14[1 * 3]);
	b67_axtab_zerofill_locked(wl, 0x14, 0x002, 48, 3, NULL);
	b67_axtab_write_bulk_locked(wl, 0x14, 0x005, 48, 1,
				    &b67_phy_ax_t14[5 * 3]);
	if (t->is_5g)
		fsleep(28);
	b67_axtab_write_bulk_locked(wl, 0x14, 0x006, 48, 1,
				    &b67_phy_ax_t14[6 * 3]);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x010, 16, 16,
				    b67_axtab_0x07_0x010);
	fsleep(23);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x080, 16, 16,
				    b67_axtab_0x07_0x080);
	fsleep(24);
	b67_axtab_write_bulk_locked(wl, 0x7f, 0x001, 32, 6,
				    &b67_phy_ax_t148[1]);
	b67_axtab_write_bulk_locked(wl, 0x9f, 0x001, 32, 6,
				    &b67_phy_ax_t148[1]);
	b67_axtab_write_locked(wl, 0x07, 0x14d, 16, 0x500e);
	b67_axtab_write_locked(wl, 0x07, 0x3cb, 16, 0x0049);
	b67_axtab_write_locked(wl, 0x07, 0x15d, 16, 0x500e);
	if (t->is_5g)
		fsleep(147);
	b67_axtab_write_locked(wl, 0x07, 0x3db, 16, 0x0049);
	b67_axtab_write_locked(wl, 0x07, 0x16d, 16, 0x500e);
	b67_axtab_write_locked(wl, 0x07, 0x3eb, 16, 0x0049);
	b67_axtab_write_locked(wl, 0x07, 0x48d, 16, 0x500e);
	b67_axtab_write_locked(wl, 0x07, 0x56b, 16, 0x0049);
}

static void b67_phy_ax_band_tables_2(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t)
{
	static const u8 gaps_2e_5g[] = { 27, 26, 26, 26, 25, 24, 24, 23, 23 };
	static const u8 gaps_2e_2g[] = { 24, 24, 24, 24, 24, 30, 24, 23, 24 };
	static const struct b67_phy_ax_gap gaps_3f_5g[] = {
		{ 6, 27 }, { 18, 123 }, { },
	};
	static const struct b67_phy_ax_gap gaps_3f_2g[] = { { 19, 23 }, { } };
	static const u32 t3f_80[] = { 0x092008a0, 0x0a2009a0 };
	static const u32 t3f_e0[] = {
		0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	};
	static const u16 te7[] = { 0x1710, 0x1730 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gaps_2e_5g); i++) {
		b67_axtab_write_bulk_locked(wl, 0x2e, 0x8a0 + 8 * i, 32, 8,
					    &b67_axtab_0x2e_0x8a0[8 * i]);
		fsleep(t->is_5g ? gaps_2e_5g[i] : gaps_2e_2g[i]);
	}
	for (i = 0; i < 3; i++)
		b67_axtab_write_bulk_locked(wl, 0x2e, 0x980 + 8 * i, 32, 6,
					    &b67_axtab_0x2e_0x980[6 * i]);
	b67_axtab_write_bulk_locked(wl, 0x2e, 0x000, 32, 18, b67_axtab_0x2e);
	fsleep(t->is_5g ? 42 : 44);
	b67_phy_write(wl, 0x140b, 0x0000);
	b67_phy_set(wl, 0x1409, 0x8000);
	b67_phy_ax_rewrite(wl, 0x1410);
	b67_phy_set(wl, 0x140b, 0x0001);
	b67_phy_set(wl, 0x140b, 0x0002);
	b67_phy_set(wl, 0x1400, 0x0001);
	b67_axtab_write_locked(wl, 0x3f, 0x082, 32, 0x0af00aa0);
	b67_axtab_write_cells_locked(wl, 0x3f, 0x0a0, 32, 64,
				     b67_axtab_0x3f_0x0a0,
				     t->is_5g ? gaps_3f_5g : gaps_3f_2g);
	b67_axtab_write_locked(wl, 0x3f, 0x09f, 32, 0x0fc00fc0);
	b67_axtab_write_locked(wl, 0xe7, 0x03f, 16, 0x0fc0);
	b67_axtab_write_bulk_locked(wl, 0x3f, 0x080, 32, 2, t3f_80);
	b67_axtab_write_bulk_locked(wl, 0xe7, 0x000, 16, 2, te7);
	b67_axtab_write_bulk_locked(wl, 0x3f, 0x0e0, 32, 4, t3f_e0);
}

static void b67_phy_ax_band_gain_tables(struct b67_wl *wl,
					const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_gap gaps_08_5g[] = {
		{ 12, 109 }, { 19, 27 }, { },
	};
	static const u16 t32[] = { 0x0000, 0x0000 };
	unsigned int core;
	u16 co;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_mod(wl, 0x02e4, t->is_5g ? 0x0c00 : 0x0b00, 0x0b00);
	b67_phy_write(wl, 0x01ec, t->is_5g ? 0x9c40 : 0x0002);
	if (!t->is_5g) {
		b67_phy_write(wl, 0x03c4, 0x0668);
		b67_phy_write(wl, 0x03f3, 0x0060);
	}
	b67_axtab_write_cells_locked(wl, 0x08, 0x000, 64, 22,
				     t->is_5g ? b67_axtab_0x08_5g :
				     b67_axtab_0x08_2g,
				     t->is_5g ? gaps_08_5g : NULL);
	b67_phy_set(wl, 0x029e, 0x0001);
	b67_axtab_write_bulk_locked(wl, 0x70, 0x000, 48, 128,
				    t->is_5g ? b67_axtab_0x70_5g :
				    b67_axtab_0x70_2g);
	if (t->is_5g) {
		fsleep(428);
	} else {
		fsleep(447);
		b67_phy_ax_rewrite(wl, 0x0419);
	}
	b67_phy_ax_rewrite(wl, 0x0419);
	b67_phy_set(wl, 0x0600, 0x0200);
	b67_phy_set(wl, 0x0800, 0x0200);
	b67_axtab_write_bulk_locked(wl, 0x32, 0x060, 16, 2, t32);
	b67_axtab_write_locked(wl, 0x32, 0x062, 16, 0x0000);
	b67_axtab_write_bulk_locked(wl, 0x32, 0x064, 16, 2, t32);
	b67_axtab_write_locked(wl, 0x32, 0x066, 16, 0x0000);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_write(wl, 0x06a0 + co, 0x0000);
		b67_phy_write(wl, 0x06a1 + co, 0x0000);
	}
	b67_phy_ax_tbl_unlock(wl);
}

static void b67_phy_ax_band_regs_5g(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t)
{
	static const u16 phy_026d[] = {
		0x026d, 0x117d, 0x0256, 0x1166, 0x0267, 0x11df,
	};

	/* An init has written the 025x and 026x: P 0x250 to 0x264 */
	b67_phy_ax_mod(wl, 0x0250, t->wide & 0x007f,
		       b67_phy_ax_bw(t, 0x0019, 0x0032, 0x0032));
	b67_phy_ax_bw_mod(wl, t, 0x1160, 0x002b, 0x0019, 0x0032, 0x0032);
	b67_phy_ax_mod(wl, 0x025b, t->wide & 0x003f,
		       b67_phy_ax_bw(t, 0x0008, 0x0010, 0x0020));
	b67_phy_ax_bw_mod(wl, t, 0x116b, 0x0028, 0x0008, 0x0010, 0x0020);
	b67_phy_ax_bw_mod(wl, t, 0x0261, 0x0000, 0x0014, 0x0028, 0x0028);
	b67_phy_ax_bw_mod(wl, t, 0x1171, 0x003c, 0x0014, 0x0028, 0x0028);
	b67_phy_ax_mod(wl, 0x0262, 0x0290 | (t->wide & 0x0ff8),
		       b67_phy_ax_bw(t, 0x00c8, 0x0190, 0x0190));
	fsleep(94);
	b67_phy_ax_bw_mod(wl, t, 0x1172, 0x0158, 0x00c8, 0x0190, 0x0190);
	b67_phy_ax_mod(wl, 0x0263, t->wide & 0x007f,
		       b67_phy_ax_bw(t, 0x0019, 0x0032, 0x0032));
	b67_phy_ax_bw_mod(wl, t, 0x1173, 0x002b, 0x0019, 0x0032, 0x0032);
	b67_phy_ax_bw_mod(wl, t, 0x0269, 0x0600, 0x0a00, 0x0f00, 0x0c00);
	b67_phy_ax_bw_mod(wl, t, 0x1179, 0x0600, 0x0a00, 0x0f00, 0x0c00);
	b67_phy_ax_bw_mod(wl, t, 0x026a, 0x01e0, 0x0144, 0x0204, 0x00a4);
	b67_phy_ax_bw_mod(wl, t, 0x117a, 0x01e0, 0x0144, 0x0204, 0x00a4);
	b67_phy_ax_bw_mod(wl, t, 0x026a, 0x5000, 0x4000, 0x4000, 0x1000);
	b67_phy_ax_bw_mod(wl, t, 0x117a, 0x5000, 0x4000, 0x4000, 0x1000);
	b67_phy_ax_bw_mod(wl, t, 0x026d, 0x000a, 0x0002, 0x0004, 0x0008);
	b67_phy_ax_bw_mod(wl, t, 0x117d, 0x000a, 0x0002, 0x0004, 0x0008);
	b67_phy_ax_rewrite_list(wl, 0, phy_026d, ARRAY_SIZE(phy_026d));
}

/* Leaves the table gate held. */
static void b67_phy_ax_band_regs_3(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	/* Register, and the 2.4 GHz values with 20 and 40 MHz */
	static const u16 phy_034d[][3] = {
		{ 0x034d, 0x001e, 0x012c }, { 0x034e, 0x0055, 0x0145 },
		{ 0x034f, 0x0080, 0x015e }, { 0x0350, 0x00aa, 0x0177 },
		{ 0x0351, 0x02bc, 0x0320 }, { 0x0352, 0x0320, 0x0384 },
		{ 0x0353, 0x0384, 0x03b6 }, { 0x0362, 0x0080, 0x0200 },
	};
	u16 m5 = t->is_5g ? 0xffff : 0;	/* Bits that change at 5 GHz */
	unsigned int core, i;
	u16 co;

	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AX_UNK_076, 0x0010);
	b67_phy_ax_bw_mod(wl, t, B67_PHY_AX_UNK_076, m5 & 0x0002,
			  0x0001, 0x0002, 0x0003);
	b67_phy_ax_bw_mod(wl, t, B67_PHY_AX_CLASSCTL, m5 & 0x0800,
			  0x0800, 0x0000, 0x0000);
	b67_phy_ax_bw_mod(wl, t, 0x0164, m5 & 0x0010, 0x0010, 0x0000, 0x0000);
	b67_phy_ax_bw_mod(wl, t, 0x0180, m5 & 0x0010, 0x0015, 0x000b, 0x0005);
	b67_phy_ax_bw_mod(wl, t, 0x0271, (m5 & 0x003c) | (t->wide & 0x0002),
			  0x0014, 0x0028, 0x0028);
	b67_phy_ax_bw_mod(wl, t, 0x01b5, 0x0000, 0x0097, 0x008b, 0x0097);
	b67_phy_ax_bw_mod(wl, t, 0x01ad, m5 & 0x0037, 0x000c, 0x001d, 0x003b);
	b67_phy_ax_bw_mod(wl, t, 0x01ad, m5 & 0x7800, 0x1600, 0x3600, 0x6e00);
	b67_phy_write(wl, 0x0200, b67_phy_ax_bw(t, 0xdc31, 0xc32b, 0xba28));
	b67_phy_write(wl, 0x0201, b67_phy_ax_bw(t, 0x0000, 0x0000, 0x00f7));
	b67_phy_write(wl, 0x0202, b67_phy_ax_bw(t, 0x008d, 0xee80, 0xe179));
	if (t->is_5g)
		b67_phy_ax_band_regs_5g(wl, t);
	/* The calibration sets it */
	b67_phy_ax_mod(wl, 0x021f, t->sw ? 0x0010 : 0, 0);
	b67_phy_ax_rewrite(wl, 0x1300);
	b67_phy_ax_bw_mod(wl, t, 0x0313, m5 & 0x1a00, 0x1300, 0x1300, 0x0900);
	b67_phy_ax_bw_mod(wl, t, 0x0312, m5 & 0x001a, 0x0013, 0x0013, 0x0009);
	b67_phy_write(wl, 0x021a, b67_phy_ax_bw(t, 0x1800, 0x3000, 0x6000));
	b67_phy_write(wl, 0x021b, b67_phy_ax_bw(t, 0x1f10, 0x3f20, 0x7f40));
	b67_phy_ax_rewrite(wl, 0x021c);
	b67_phy_ax_bw_mod(wl, t, 0x028d, m5 & 0x0400, 0x0000, 0x0400, 0x0400);
	b67_phy_ax_bw_mod(wl, t, 0x028d, m5 & 0x001c, 0x000c, 0x0010, 0x0010);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07b3,
		      b67_phy_ax_bw(t, 0x037e, 0x03bc, 0x03dd));
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07b4,
		      b67_phy_ax_bw(t, 0x03a7, 0x03d2, 0x03e8));
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07b7,
		      b67_phy_ax_bw(t, 0x03b4, 0x03d8, 0x03ed));
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07b8,
		      b67_phy_ax_bw(t, 0x0048, 0x0024, 0x0012));
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07bf,
		      b67_phy_ax_bw(t, 0x0048, 0x0024, 0x0012));
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x07df,
		      b67_phy_ax_bw(t, 0x0048, 0x0024, 0x0012));
	b67_phy_write(wl, 0x01f8, b67_phy_ax_bw(t, 0x0002, 0x0004, 0x0002));
	b67_phy_ax_bw_mod(wl, t, 0x0592, m5 & 0x1400, 0x0800, 0x1100, 0x1c00);
	b67_phy_ax_bw_mod(wl, t, 0x10a2, m5 & 0x0044, 0x0014, 0x0028, 0x0050);
	b67_phy_write(wl, 0x0272, b67_phy_ax_bw(t, 0x0030, 0x0140, 0x0140));
	b67_phy_write(wl, 0x0273, b67_phy_ax_bw(t, 0x0050, 0x00a0, 0x0140));
	b67_phy_write(wl, 0x0274, b67_phy_ax_bw(t, 0x0010, 0x0020, 0x0040));
	b67_phy_ax_bw_mod(wl, t, 0x02fb, 0x0000, 0x0180, 0x01f8, 0x0180);
	b67_phy_ax_bw_mod(wl, t, 0x02fc, 0x0000, 0x0180, 0x01f0, 0x0180);
	b67_phy_ax_bw_mod(wl, t, 0x02fd, 0x0000, 0x0180, 0x01d0, 0x0180);
	b67_phy_ax_bw_mod(wl, t, 0x1263, m5 & 0x21c0, 0x0151, 0x0e31, 0x2091);
	b67_phy_ax_bw_mod(wl, t, 0x1300, m5 & 0x0c30, 0x03f2, 0x07e2, 0x0fc2);
	for (i = 0; !t->is_5g && i < ARRAY_SIZE(phy_034d); i++)
		b67_phy_ax_bw_mod(wl, t, phy_034d[i][0], 0x0000,
				  phy_034d[i][1], phy_034d[i][2],
				  phy_034d[i][2]);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_bw_mod(wl, t, 0x06ee + co, m5 & 0x3000,
				  0x0000, 0x1000, 0x3000);
		b67_phy_ax_bw_mod(wl, t, 0x1669 + co, 0x0000,
				  0x2055, 0x204d, 0x204d);
		b67_phy_ax_bw_mod(wl, t, 0x07d4 + co, m5 & 0x0050,
				  0x0010, 0x0020, 0x0040);
		if (!t->is_5g)
			b67_phy_ax_bw_mod(wl, t, 0x07d5 + co, 0x0000,
					  0x0018, 0x0030, 0x0030);
		b67_phy_ax_rewrite(wl, 0x16a0 + co);
		b67_phy_ax_rewrite(wl, 0x16a0 + co);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_bw_mod(wl, t, 0x06ed + co, m5 & 0x001e,
				  0x000a, 0x0014, 0x0014);
		b67_phy_write(wl, 0x06ef + co,
			      b67_phy_ax_bw(t, 0x0e17, 0x162a, 0x2c54));
		b67_phy_write(wl, 0x1721 + co,
			      b67_phy_ax_bw(t, 0x0e17, 0x162a, 0x2c54));
	}
	b67_phy_ax_mod(wl, 0x1306,
		       (t->is_5g ? 0x0048 : 0x004f) | (t->wide & 0x007f),
		       b67_phy_ax_bw(t, t->is_5g ? 0x0048 : 0x004f, 0x0024,
				     0x0014));
	b67_phy_ax_bw_mod(wl, t, 0x0176, m5 & 0x0020, 0x0000, 0x0020, 0x0020);
	b67_phy_ax_for_each_core(core, co)
		b67_phy_ax_mod(wl, 0x06ef + co,
			       0x0018 | (t->wide & 0x007f),
			       b67_phy_ax_bw(t, 0x000f, 0x001e, 0x003c));
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_set(wl, 0x004c + co, 0x8000);
		b67_radio_ax_mod(wl, 0x002c + co, t->wide & 0x0003, t->bw);
		b67_radio_set(wl, 0x004d + co, 0x0010);
		b67_radio_ax_mod(wl, 0x002c + co, t->is_5g ? 0x0040 : 0x00c0,
				 0x0040);
	}
}

static void b67_phy_ax_band_regs_4(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	static const u16 t07_b0[] = {
		0x0001, 0x0002, 0x0002, 0x0002, 0x0002, 0x0001, 0x0001, 0x0001,
	};
	u16 t07_142[] = {
		0x0010, 0x0010, 0x0010, 0x0154, 0x0154, 0x0154, 0x0298, 0x0298,
		b67_phy_ax_bw(t, 0x0010, 0x0154, 0x0298),
	};

	b67_axtab_write_bulk_locked(wl, 0x07, 0x0b0, 16, 8, t07_b0);
	b67_phy_write(wl, 0x016f, b67_phy_ax_bw(t, 0x00f0, 0x01e0, 0x03c0));
	b67_phy_write(wl, 0x0170, b67_phy_ax_bw(t, 0x0578, 0x0af0, 0x0af0));
	b67_phy_write(wl, 0x0171, 0x0020);
	b67_phy_clear(wl, 0x016e, 0x0010);
	b67_phy_set(wl, 0x016e, 0x0008);
	b67_phy_ax_rewrite(wl, 0x016e);
	b67_phy_ax_rewrite(wl, 0x016e);
	b67_phy_ax_rewrite(wl, 0x016e);
	b67_phy_write(wl, 0x0198, 0x0010);
	b67_phy_ax_rewrite(wl, 0x0176);
	if (!t->bw) {
		b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x1669, 0x2055);
		b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x1668, 0x2055);
	}
	b67_axtab_write_bulk_locked(wl, 0x07, 0x142, 16, 9, t07_142);
	b67_axtab_write_bulk_locked(wl, 0x07, 0x152, 16, 9, t07_142);
	if (!t->is_5g)
		fsleep(21);
	b67_axtab_write_locked(wl, 0x07, 0x5c0, 16, 0x03dc);
	b67_axtab_write_locked(wl, 0x07, 0x5c1, 16, 0x03dc);
	b67_phy_ax_bw_mod(wl, t, 0x129f, 0x0000, 0x0320, 0x0324, 0x0328);
	b67_axtab_write_locked(wl, 0x30, 0x8000, 32, 0x00000003);
	b67_axtab_write_locked(wl, 0x30, 0x3091, 32, t->sb << 16 | t->bw);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_UNK_076);
	b67_phy_ax_rewrite(wl, 0x0271);
	b67_phy_write(wl, 0x0313, 0x090a);
	b67_phy_rmw(wl, 0x0312, 0x001a, 0x0008);
	b67_phy_clear(wl, 0x01a5, 0x0004);
	b67_phy_set(wl, 0x01a5, 0x0001);
	b67_phy_ax_mod(wl, 0x1669, t->wide & 0x0018, 0x0010);
	b67_phy_ax_mod(wl, 0x1869, t->wide & 0x0018, 0x0010);
}

/* A7. Leaves the table gate held. */
static void b67_phy_ax_band_bw(struct b67_wl *wl,
			       const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_band_regs(wl);
	b67_phy_ax_band_regs_2(wl, t);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_band_tables(wl, t);
	b67_phy_ax_band_tables_2(wl, t);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_band_gain_tables(wl, t);
	b67_phy_ax_band_regs_3(wl, t);
	b67_phy_ax_band_regs_4(wl, t);
}

static void b67_phy_ax_tab_e4_init(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	static const u8 gaps_5g[] = { 143, 143, 142, 143 };
	static const u8 gaps_2g[] = { 149, 150, 155, 150 };
	unsigned int end = t->bw ? 11 : 10;
	unsigned int core, i;
	u16 co;

	for (i = 0; i < ARRAY_SIZE(gaps_5g); i++) {
		b67_axtab_write_bulk_locked(wl, 0xe4, 64 * i, 32, 64,
					    b67_axtab_zero);
		fsleep(t->is_5g ? gaps_5g[i] : gaps_2g[i]);
	}
	for (i = 8; i; i--) {
		b67_axtab_write_locked(wl, 0xe4, end - i, 32, 0x41 * i);
		b67_axtab_write_locked(wl, 0xe4, 0x100 - end + i, 32,
				       0x41 * i);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_bw_mod(wl, t, 0x07c1 + co, 0x002b,
				  0x0032, 0x0032, 0x0096);
		b67_phy_set(wl, 0x07c8 + co, 0x0730);
		b67_phy_ax_rewrite(wl, 0x07c8 + co);
	}
	b67_phy_write(wl, 0x02fe, 0x0000);
	b67_phy_write(wl, 0x02ff, 0x0000);
	b67_phy_write(wl, 0x06db, b67_phy_ax_bw(t, 0x3108, 0x2018, 0x2018));
	b67_phy_write(wl, 0x08db, b67_phy_ax_bw(t, 0x3108, 0x2018, 0x2018));
	b67_phy_write(wl, 0x0026, 0x00e2);
	b67_phy_ax_d11_0680(wl, t);
}

/* 256 times the frequency that the resampler's ratio is of */
static u16 b67_phy_ax_farrow_div(const struct b67_phy_ax_tune *t)
{
	if (!t->is_5g)
		return 0x0780;

	return t->bw == 2 ? 0x1400 : 0x0f00;
}

/* 26 bits, the lower 16 of them fractional */
static u32 b67_phy_ax_farrow_ratio(const struct b67_phy_ax_tune *t)
{
	return DIV_ROUND_CLOSEST_ULL((u64)t->freq << 24,
				     b67_phy_ax_farrow_div(t));
}

static void b67_phy_ax_farrow_setup(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t)
{
	u16 div = b67_phy_ax_farrow_div(t);
	u32 ratio = b67_phy_ax_farrow_ratio(t);
	u16 top = (ratio >> 24) << 7 | 0x0033;

	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x019a, ratio & 0xffff);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x019b,
		      (ratio >> 16) & 0xff);
	b67_phy_write(wl, 0x019c, div);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0199, top);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x01a1, ratio & 0xffff);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x01a2,
		      (ratio >> 16) & 0xff);
	b67_phy_write(wl, 0x01a3, div);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x01a0, top);
}

static void b67_phy_ax_deltaphase_setup(struct b67_wl *wl,
					const struct b67_phy_ax_tune *t)
{
	u16 num = t->is_5g ? b67_phy_ax_bw(t, 60, 60, 80) :
			     b67_phy_ax_bw(t, 25, 30, 0);
	u32 delta = DIV_ROUND_CLOSEST_ULL((u64)num << 32, t->freq);
	u16 lo = (delta >> 3) & 0xffff;
	u16 hi = (delta & 7) << 8 | ((delta >> 19) & 0xff);

	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0603, lo);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0602, hi);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0607, lo);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0606, hi);
}

static void b67_phy_ax_0601_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_rewrite(wl, 0x0175);
	b67_phy_read(wl, 0x0601);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0601, 0x10c9);
	b67_radio_ax_rewrite(wl, 0x0088);
	b67_radio_ax_rewrite(wl, 0x0288);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_peek_locked(wl, 0x07, 0x3cd, 16, 1);
	b67_axtab_write_locked(wl, 0x07, 0x3cd, 16, 0x0284);
	b67_axtab_peek_locked(wl, 0x07, 0x3dd, 16, 1);
	b67_phy_ax_gap(t, 33, 0, 0, 0);
	b67_axtab_write_locked(wl, 0x07, 0x3dd, 16, 0x0284);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_tbl_lock(wl);
	if (!t->sw)
		b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x073a + co, t->up & 0x0080, 0x0080);
		b67_phy_set(wl, 0x0725 + co, 0x0200);
	}
	b67_phy_ax_tbl_unlock(wl);
	if (!t->sw)
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
}

/* The band edges and the centre in 2.5 MHz, and the reciprocals */
static void b67_phy_ax_bw_setup(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	u32 freq = t->freq;

	b67_phy_write(wl, 0x0371, DIV_ROUND_CLOSEST(4 * (freq + 10), 10));
	b67_phy_write(wl, 0x0373, DIV_ROUND_CLOSEST(4 * (freq - 10), 10));
	b67_phy_write(wl, 0x0372, DIV_ROUND_CLOSEST(4 * freq, 10));
	b67_phy_write(wl, 0x0374, DIV_ROUND_CLOSEST(10 << 18, freq + 10));
	b67_phy_write(wl, 0x0376, DIV_ROUND_CLOSEST(10 << 18, freq - 10));
	b67_phy_write(wl, 0x0375, DIV_ROUND_CLOSEST(10 << 18, freq));
}

static void b67_phy_ax_00ec_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	static const u16 t07_30[] = {
		0x0007, 0x000a, 0x0000, 0x0008, 0x002a, 0x002b, 0x001f, 0x001f,
	};
	static const u16 t07_a0[] = {
		0x0002, 0x0002, 0x0002, 0x0001, 0x0004, 0x0001, 0x0001, 0x0001,
	};
	static const u16 regs[][2] = {
		{ 0x00ec, 0x0edb }, { 0x00ed, 0x01ab }, { 0x00ee, 0x0003 },
		{ 0x00ef, 0x0d1d }, { 0x00f0, 0x0172 }, { 0x00f1, 0x0003 },
		{ 0x00f2, 0x0c77 }, { 0x00f3, 0x00a9 }, { 0x00f4, 0x0003 },
		{ 0x00f5, 0x0082 },
	};
	u16 inv80 = b67_phy_ax_bw(t, 0, 0, 0x8000);
	u32 inv;

	if (t->bw < 2)
		b67_phy_ax_mod(wl, 0x0164, (t->up | t->wide) & 0x0010,
			       t->sb << 4);
	b67_phy_ax_mod(wl, 0x030f, t->wide & 0xc000, t->sb << 14);
	b67_phy_read(wl, 0x03a9);
	b67_phy_ax_mod(wl, 0x03a9, t->up & 0x0040, 0x0040);
	b67_phy_ax_rewrite(wl, 0x03a9);
	b67_phy_ax_write_list(wl, 0, regs, ARRAY_SIZE(regs));
	b67_phy_ax_mod(wl, 0x1278, t->wide & 0x8000, inv80);
	b67_phy_ax_mod(wl, 0x1279, t->wide & 0x0001, inv80 >> 15);
	b67_phy_ax_mod(wl, 0x0370, t->up & 0x0400, 0x0400);
	b67_phy_ax_rewrite(wl, 0x1279);
	b67_phy_read(wl, 0x019b);
	b67_phy_read(wl, 0x019a);
	inv = DIV_ROUND_CLOSEST_ULL(1ULL << 38, b67_phy_ax_farrow_ratio(t));
	b67_phy_ax_mod(wl, 0x1278,
		       b67_phy_ax_sel(t, 0x07ff, 0x1fff, 0x07ff, 0x03ff) |
		       (t->wide & 0x3fff), inv & 0x3fff);
	if (t->bw == 2)
		b67_phy_read(wl, 0x1278);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0192,
			inv80 ? inv80 | (inv & 0x3fff) : 0);
	b67_axtab_write_bulk(wl, 0x07, 0x030, 16, 8, t07_30);
	b67_axtab_write_bulk(wl, 0x07, 0x0a0, 16, 8, t07_a0);
	b67_phy_ax_mod(wl, 0x1279, t->wide & 0x0002, inv80 >> 14);
	b67_phy_read(wl, 0x1138);
	b67_phy_ax_mod(wl, 0x1138, t->up & 0x0004, 0x0004);
}

static void b67_phy_ax_read_list(struct b67_wl *wl, const u16 *regs,
				 unsigned int n)
{
	for (; n; n--)
		b67_phy_read(wl, *regs++);
}

static const u16 b67_phy_ax_regs_0324[] = {
	0x0324, 0x0330, 0x0321, 0x032d, 0x0327, 0x0333, 0x032a, 0x0336,
};

static const u16 b67_phy_ax_regs_0710[] = {
	0x0710, 0x0712, 0x0710, 0x0712, 0x0711, 0x0713, 0x0711, 0x0713,
};

static const u16 b67_phy_ax_regs_0910[] = {
	0x0910, 0x0912, 0x0910, 0x0912, 0x0911, 0x0913, 0x0911, 0x0913,
};

/* Clears the fields of a band, and reads those of the other. */
static void b67_phy_ax_0710_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	b67_phy_read(wl, 0x06dd);
	b67_phy_read(wl, 0x08dd);
	if (!t->sw) {
		b67_phy_ax_read_list(wl, b67_phy_ax_regs_0324,
				     ARRAY_SIZE(b67_phy_ax_regs_0324));
	} else if (!t->is_5g) {
		b67_phy_ax_rewrite_list(wl, 0, b67_phy_ax_regs_0324,
					ARRAY_SIZE(b67_phy_ax_regs_0324));
		b67_phy_ax_rewrite_list(wl, 0, b67_phy_ax_regs_0710,
					ARRAY_SIZE(b67_phy_ax_regs_0710));
	}
	if (!t->is_5g) {
		if (!t->sw)
			b67_phy_ax_read_list(wl, b67_phy_ax_regs_0710,
					     ARRAY_SIZE(b67_phy_ax_regs_0710));
		b67_phy_ax_mod(wl, 0x0910, t->up & 0x0500, 0);
		b67_phy_ax_mod(wl, 0x0912, t->up & 0x0500, 0);
		b67_phy_ax_mod(wl, 0x0910, t->up & 0x0005, 0);
		b67_phy_ax_mod(wl, 0x0912, t->up & 0x0005, 0);
		b67_phy_ax_mod(wl, 0x0911, t->up & 0x0005, 0);
		b67_phy_ax_mod(wl, 0x0913, t->up & 0x0005, 0);
		b67_phy_ax_mod(wl, 0x0911, t->up & 0x0500, 0);
		b67_phy_ax_mod(wl, 0x0913, t->up & 0x0500, 0);
	} else if (!t->sw) {
		b67_phy_clear(wl, 0x0710, 0x0700);
		b67_phy_clear(wl, 0x0712, 0x0700);
		b67_phy_clear(wl, 0x0710, 0x0007);
		b67_phy_clear(wl, 0x0712, 0x0007);
		b67_phy_clear(wl, 0x0711, 0x0007);
		b67_phy_clear(wl, 0x0713, 0x0007);
		b67_phy_clear(wl, 0x0711, 0x0700);
		b67_phy_clear(wl, 0x0713, 0x0700);
		b67_phy_ax_read_list(wl, b67_phy_ax_regs_0910,
				     ARRAY_SIZE(b67_phy_ax_regs_0910));
	}
	b67_phy_ax_gap(t, 0, 0, 110, 0);
}

/*
 * The rows of table 0x39 of each band. Table 0x15 takes the first six words
 * of one row of each: row 0 on 2.4 GHz and row 1 on 5 GHz.
 */
static const u16 b67_phy_ax_t39_5g[3][7] = {
	{ 0x004a, 0x004b, 0x004c, 0x004d, 0x0035, 0x0005, 0x0000 },
	{ 0x0052, 0x0054, 0x0055, 0x0056, 0x0006, 0x0006, 0x005e },
	{ 0x0003, 0x0003, 0x0003, 0x0003, 0x0004, 0x0004, 0x0003 },
};

static const u16 b67_phy_ax_t39_2g[3][7] = {
	{ 0x0054, 0x0055, 0x0056, 0x0057, 0x003f, 0x0007, 0x0056 },
	{ 0x004a, 0x004b, 0x004c, 0x004d, 0x0035, 0x0005, 0x0000 },
	{ 0x0003, 0x0003, 0x0003, 0x0003, 0x0004, 0x0004, 0x0003 },
};

/* Inference: the limits of the receive gain tables */
static void b67_phy_ax_gainlimits(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	static const u16 t44_5g[] = {
		0x00fa, 0x0000, 0x0006, 0x000c, 0x0012, 0x0012,
	};
	static const u16 t44_2g[] = {
		0x00f9, 0x00ff, 0x0005, 0x000b, 0x0011, 0x0011,
	};
	static const u16 t45_8[] = {
		0x0000, 0x0001, 0x0002, 0x0003, 0x0004, 0x0004,
	};
	static const u16 t45_10[] = { 0x0003, 0x0003, 0x0003, 0x0003 };
	const u16 *zero = (const u16 *)b67_axtab_zero;
	unsigned int core, co;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		co = core * 0x20;
		if (t->is_5g)
			b67_axtab_write_bulk_locked(wl, 0x15,
						    0x008 + core * 0x18, 16, 6,
						    b67_phy_ax_t39_5g[1]);
		else
			b67_axtab_write_bulk_locked(wl, 0x15,
						    0x000 + core * 0x18, 16, 6,
						    b67_phy_ax_t39_2g[0]);
		b67_axtab_write_bulk_locked(wl, 0x5e + co, 0x008, 16, 6,
					    zero);
		b67_axtab_write_bulk_locked(wl, 0x5e + co, 0x048, 16, 6,
					    zero);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		co = core * 0x20;
		b67_axtab_write_bulk_locked(wl, 0x5e + co, 0x010, 16, 4,
					    zero);
		b67_axtab_write_bulk_locked(wl, 0x5e + co, 0x050, 16, 4,
					    zero);
	}
	b67_phy_ax_gap(t, 0, 21, 0, 0);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		co = core * 0x20;
		b67_axtab_write_bulk_locked(wl, 0x44 + co, 0x008, 16, 6,
					    t->is_5g ? t44_5g : t44_2g);
		b67_phy_ax_gap(t, core ? 52 : 0, 0, 0, 0);
		b67_axtab_write_bulk_locked(wl, 0x45 + co, 0x008, 16, 6,
					    t45_8);
		b67_axtab_write_bulk_locked(wl, 0x15, 0x010 + core * 0x18, 16,
					    6, t45_8);
	}
	b67_phy_ax_gap(t, 24, 25, 22, 22);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		co = core * 0x20;
		b67_axtab_write_bulk_locked(wl, 0x44 + co, 0x010, 16, 4,
					    zero);
		b67_axtab_write_bulk_locked(wl, 0x45 + co, 0x010, 16, 4,
					    t45_10);
		b67_axtab_write_bulk_locked(wl, 0x15, 0x010 + core * 0x18, 16,
					    4, t45_10);
	}
}

static void b67_phy_ax_gaintbl_core_init(struct b67_wl *wl,
					 const struct b67_phy_ax_tune *t,
					 unsigned int core)
{
	/* A pause after each upload and peek, by core and band */
	static const u8 gaps[2][2][8] = {
		{ { 24, 24, 24, 33, 31, 26, 26, 26 },
		  { 31, 22, 22, 35, 30, 24, 25, 25 } },
		{ { 23, 23, 23, 24, 31, 26, 26, 40 },
		  { 23, 22, 22, 22, 30, 25, 25, 25 } },
	};
	static const u16 t44_60[] = {
		0x0000, 0x0003, 0x0006, 0x0009, 0x0009, 0x0009,
	};
	static const u16 t45_60[] = {
		0x0000, 0x0001, 0x0002, 0x0003, 0x0003, 0x0003,
	};
	const u16 *zero = (const u16 *)b67_axtab_zero;
	const u8 *us = gaps[core][t->is_5g];
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	u16 to = core * 0x20;

	b67_axtab_write_bulk_locked(wl, 0x45 + to, 0x000, 16, 2, zero);
	b67_axtab_write_bulk_locked(wl, 0x5e + to, 0x000, 16, 2, zero);
	b67_axtab_write_locked(wl, 0x45 + to, 0x00e, 16, 0x0006);
	b67_phy_write(wl, 0x06fa + co, t->is_5g ? 0x0f8d : 0x0efd);
	if (t->is_5g)
		b67_axtab_write_locked(wl, 0x15, 0x00e + core * 0x18, 16,
				       0x005e);
	else
		b67_axtab_write_locked(wl, 0x15, 0x006 + core * 0x18, 16,
				       0x0056);
	b67_phy_ax_rewrite(wl, 0x040f);
	b67_phy_ax_mod(wl, 0x1030, core ? 0 : 0x0006, 0x0006);
	b67_axtab_write_bulk_locked(wl, 0x44 + to, 0x020, 16, 16,
				    b67_axtab_0x44_0x020);
	fsleep(us[0]);
	b67_axtab_write_bulk_locked(wl, 0x45 + to, 0x020, 16, 16,
				    b67_axtab_0x45_0x020);
	fsleep(us[1]);
	b67_axtab_write_bulk_locked(wl, 0x5e + to, 0x020, 16, 16,
				    b67_axtab_0x5e_0x020);
	fsleep(us[2]);
	b67_axtab_write_bulk_locked(wl, 0x5e + to, 0x060, 16, 16,
				    b67_axtab_0x5e_0x020);
	fsleep(us[3]);
	b67_axtab_write_bulk_locked(wl, 0x44 + to, 0x060, 16, 6, t44_60);
	b67_axtab_write_bulk_locked(wl, 0x45 + to, 0x060, 16, 6, t45_60);
	b67_axtab_write_bulk_locked(wl, 0x44 + to, 0x070, 16, 3, zero);
	b67_axtab_write_bulk_locked(wl, 0x45 + to, 0x070, 16, 3, zero);
	b67_axtab_peek_locked(wl, 0x45 + to, 0x000, 16, 1);
	b67_axtab_peek_locked(wl, 0x45 + to, 0x020, 16, 10);
	fsleep(us[4]);
	b67_axtab_peek_locked(wl, 0x44 + to, 0x060, 16, 8);
	fsleep(us[5]);
	b67_axtab_peek_locked(wl, 0x44 + to, 0x070, 16, 8);
	fsleep(us[6]);
	b67_axtab_peek_locked(wl, 0x45 + to, 0x060, 16, 8);
	fsleep(us[7]);
	b67_axtab_peek_locked(wl, 0x45 + to, 0x070, 16, 8);
}

static void b67_phy_ax_gaintbl_setup(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t)
{
	static const u16 t44_5g[] = { 0x000c, 0x000c };
	static const u16 t44_2g[] = { 0x000a, 0x000a };
	unsigned int core;
	u16 saved, co;

	b67_phy_ax_tbl_lock(wl);
	saved = b67_phy_read(wl, B67_PHY_AX_UNK_16C);
	b67_phy_set(wl, B67_PHY_AX_UNK_16C, 0x0040);
	b67_phy_ax_gainlimits(wl, t);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x06f9 + co, t->up & 0x0d00, 0x0400);
		b67_phy_ax_rewrite(wl, 0x06f9 + co);
		b67_axtab_write_bulk_locked(wl, 0x44 + core * 0x20, 0x000, 16,
					    2, t->is_5g ? t44_5g : t44_2g);
		if (!t->sw)
			b67_phy_ax_gaintbl_core_init(wl, t, core);
		if (core)
			b67_phy_ax_gap(t, 21, 22, 0, 0);
		else
			b67_phy_ax_gap(t, 24, 25, 0, 0);
	}
	b67_phy_write(wl, B67_PHY_AX_UNK_16C, saved);
	b67_phy_ax_tbl_unlock(wl);
}

/* A8 */
static void b67_phy_ax_gain_tables(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	if (t->bw_set) {
		/* Still in the gate of b67_phy_ax_band_regs_3() */
		b67_phy_ax_tab_e4_init(wl, t);
		b67_phy_ax_tbl_unlock(wl);
	}
	b67_phy_ax_farrow_setup(wl, t);
	b67_phy_ax_deltaphase_setup(wl, t);
	b67_phy_ax_0601_setup(wl, t);
	b67_phy_ax_bw_setup(wl, t);
	b67_phy_ax_00ec_setup(wl, t);
	if (t->bw_set) {
		b67_phy_ax_07d0_setup(wl, t, true);
		b67_radio_ax_0075(wl, t);
		b67_phy_ax_tbl_lock(wl);
		b67_axtab_peek_locked(wl, 0x144, 0x008, 16, 6);
		fsleep(t->is_5g ? 21 : 22);
		b67_axtab_peek_locked(wl, 0x164, 0x008, 16, 6);
		b67_phy_ax_tbl_unlock(wl);
	}
	b67_phy_ax_carrier_search(wl, t, false, 0x0df4);
	b67_phy_ax_0710_setup(wl, t);
	b67_phy_ax_gaintbl_setup(wl, t);
	if (!t->sw) {
		b67_phy_ax_rewrite(wl, 0x05a1);
		b67_phy_ax_rewrite(wl, 0x05a0);
		b67_phy_ax_rewrite(wl, 0x05ab);
	}
	b67_phy_ax_rewrite(wl, 0x029e);
	b67_phy_ax_mod(wl, 0x029e, t->up & 0x0008, 0x0008);
	b67_phy_ax_mod(wl, 0x029e, t->up & 0x0020, 0x0020);
	if (!t->sw)
		b67_phy_ax_rewrite(wl, 0x0167);
}

/* Which fields of PHY table 0x15 the band has */
static u16 b67_phy_ax_tab15_offset(const struct b67_phy_ax_tune *t,
				   unsigned int core)
{
	return (t->is_5g ? 0x00c : 0x004) + core * 0x18;
}

static void b67_phy_ax_tab15_peek(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	b67_axtab_peek(wl, 0x15, b67_phy_ax_tab15_offset(t, 0), 16, 1);
}

static int b67_phy_ax_06dc_core(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_write(wl, 0x06dc + co, 0x07b8);
	b67_phy_write(wl, 0x06dd + co, t->is_5g ? 0x1014 : 0x1024);
	b67_axtab_write_locked(wl, 0x07, 0x0f9 + core, 16,
			       t->is_5g ? 0x07dc : 0x0bdc);
	b67_axtab_peek_locked(wl, 0x15, b67_phy_ax_tab15_offset(t, core), 16,
			      1);
	b67_axtab_write_locked(wl, 0x07, 0x0f6 + core, 16, 0x0001);
	b67_phy_ax_rewrite(wl, 0x06e3 + co);
	b67_phy_write(wl, 0x06de + co, t->is_5g ? 0x0136 : 0x01b6);
	b67_phy_write(wl, 0x06df + co, 0x0004);
	b67_phy_ax_rewrite(wl, 0x06e3 + co);
	b67_phy_write(wl, 0x06e0 + co, t->is_5g ? 0x01b0 : 0x0132);
	b67_phy_write(wl, 0x06e1 + co, 0x0004);
	b67_phy_ax_rewrite(wl, 0x06e3 + co);
	b67_phy_write(wl, 0x06e4 + co, t->is_5g ? 0x0130 : 0x01b0);
	b67_phy_write(wl, 0x06e5 + co, 0x0004);
	b67_phy_ax_rewrite(wl, 0x06e3 + co);
	b67_phy_write(wl, 0x06e2 + co, t->is_5g ? 0x0136 : 0x01b6);
	b67_phy_write(wl, 0x06e3 + co, 0x0008);
	b67_phy_ax_rewrite(wl, 0x06e3 + co);
	return b67_phy_ax_poll(wl, 0x06dc + co, 0x07b8, 3);
}

static int b67_phy_ax_06d0_core(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core, bool again)
{
	u16 up = again ? 0 : 0xffff;
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	u16 wide = up & t->wide & 0x7f7f;
	u16 wide_2g = t->is_5g ? 0 : t->wide;
	u16 m, v;
	int err;

	b67_radio_ax_mod(wl, 0x0071 + co, up & (t->is_5g ? 0x0500 : 0x0480),
			 0x0400);
	b67_radio_ax_mod(wl, 0x0071 + co, up & (t->is_5g ? 0x0014 : 0x0012),
			 0x0010);
	m = up & ((t->is_5g ? 0x0049 : 0x016d) | wide_2g);
	v = 0x0049 * (t->is_5g ? 7 : t->bw ? 6 : 3);
	b67_radio_ax_mod(wl, 0x0082 + co, m & 0x01c0, v);
	b67_radio_ax_mod(wl, 0x0082 + co, m & 0x0038, v);
	b67_radio_ax_mod(wl, 0x0082 + co, m & 0x0007, v);
	m = up & ((t->is_5g ? 0x016d : 0x0124) | wide_2g);
	v = 0x0049 * (t->is_5g ? 3 : t->bw ? 7 : 2);
	b67_radio_ax_mod(wl, 0x0083 + co, m & 0x01c0, v);
	b67_radio_ax_mod(wl, 0x0083 + co, m & 0x0038, v);
	b67_radio_ax_mod(wl, 0x0083 + co, m & 0x0007, v);
	m = (up & (t->is_5g ? 0x3e3e : 0x1a1a)) | wide;
	v = b67_phy_ax_bw(t, 0x1414, 0x2828, 0x5050);
	b67_phy_ax_mod(wl, 0x06d0 + co, m & 0xff00, v);
	b67_phy_ax_mod(wl, 0x06ea + co, m & 0x00ff, v);
	b67_phy_ax_mod(wl, 0x06d0 + co, m & 0x00ff, v);
	m = (up & (t->is_5g ? 0x4b4b : 0x0909)) | wide;
	if (!t->bw)
		v = t->is_5g ? 0x1414 : 0x1e1e;
	b67_phy_ax_mod(wl, 0x06d1 + co, m & 0xff00, v);
	b67_phy_ax_mod(wl, 0x06d7 + co, m & 0xff00, v);
	b67_phy_ax_mod(wl, 0x06d1 + co, m & 0x00ff, v);
	b67_phy_ax_mod(wl, 0x06d3 + co, m & 0xff00, v);
	b67_phy_ax_mod(wl, 0x06d7 + co, m & 0x00ff, v);
	b67_phy_ax_mod(wl, 0x06d3 + co, m & 0x00ff, v);
	if (again)
		err = b67_phy_ax_poll(wl, 0x06dc + co, 0x07b8,
				      t->is_5g || core ? 3 : 14);
	else
		err = b67_phy_ax_poll(wl, 0x06dc + co, 0x07b8,
				      t->is_5g && !core ? 4 : 3);
	if (err)
		return err;
	b67_phy_read(wl, 0x06dd + co);
	b67_phy_read(wl, 0x06dd + co);

	return 0;
}

#define B67_PHY_AX_TAB46	11

static const u32 b67_phy_ax_tab46_2g[][B67_PHY_AX_TAB46] = {
	{
		0x00403f70, 0x00400570, 0x00400370, 0x0044026c,
		0x00400368, 0x00400268, 0x00400371, 0x00400271,
		0x0040036d, 0x00440269, 0x00440265,
	}, {
		0x00400f70, 0x00400470, 0x0040036c, 0x00400368,
		0x00400268, 0x00400268, 0x00400364, 0x00400471,
		0x00400271, 0x00400369, 0x00400365,
	},
};

static const u32 b67_phy_ax_tab46_5g[][B67_PHY_AX_TAB46] = {
	{
		0x00402f70, 0x00440570, 0x00400470, 0x0044036c,
		0x0040026c, 0x00400368, 0x00400268, 0x00440360,
		0x0044026d, 0x00440269, 0x00400365,
	}, {
		0x00402f70, 0x00400670, 0x00440470, 0x00400270,
		0x0044026c, 0x0040026c, 0x00440268, 0x00400264,
		0x0040036d, 0x00400369, 0x00400269,
	}, {
		0x00402f70, 0x00440670, 0x00400570, 0x00400370,
		0x0040036c, 0x0044026c, 0x00400368, 0x00440264,
		0x0044036d, 0x0040026d, 0x00440269,
	},
};

static const u32 *b67_phy_ax_tab46(const struct b67_phy_ax_tune *t)
{
	return t->is_5g ? b67_phy_ax_tab46_5g[t->bw] :
			  b67_phy_ax_tab46_2g[t->bw];
}

/* At 40 MHz of 2.4 GHz what b67_phy_ax_06dc_core() wrote stays. */
static bool b67_phy_ax_06dc_stays(const struct b67_phy_ax_tune *t)
{
	return !t->is_5g && t->bw;
}

static int b67_phy_ax_tab46_upload(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   unsigned int core, bool again)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	unsigned int us;
	int err;

	if (!core)
		us = 4;
	else if (again)
		us = t->is_5g ? 7 : 10;
	else
		us = t->is_5g ? 4 : 3;
	err = b67_phy_ax_poll(wl, 0x06dc + co, 0x07b8, us);
	if (err)
		return err;
	if (!b67_phy_ax_06dc_stays(t)) {
		b67_phy_write(wl, 0x06dc + co, 0x07b8);
		b67_phy_write(wl, 0x06dd + co, t->is_5g ? 0x0024 : 0x0034);
		b67_axtab_write(wl, 0x07, 0x0f9 + core, 16,
				t->is_5g ? 0x0bdc : 0x0fdc);
		b67_axtab_peek(wl, 0x15, b67_phy_ax_tab15_offset(t, core), 16,
			       1);
		b67_axtab_write(wl, 0x07, 0x0f6 + core, 16, 0x0000);
		b67_phy_ax_rewrite(wl, 0x06e3 + co);
	}
	if (t->is_5g && !core && !again)
		fsleep(30);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x46 + core * 0x20, 0x000, 32,
				    B67_PHY_AX_TAB46, b67_phy_ax_tab46(t));
	fsleep(t->is_5g ? (again ? 26 : 25) : 27);
	b67_phy_ax_tbl_unlock(wl);

	return 0;
}

/* Runs twice in an init; the second time the modifies change nothing. */
static int b67_phy_ax_06dc_setup(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t, bool again)
{
	u16 up = again ? 0 : 0xffff;
	unsigned int core;
	u16 co;
	int err;

	b67_phy_ax_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_06dc_core(wl, t, core);
		if (err)
			return err;
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_06d0_core(wl, t, core, again);
		if (err)
			return err;
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x06ee + co, up & 0x0010, 0x0010);
		b67_phy_ax_mod(wl, 0x06ee + co,
			       t->is_5g ? up & 0x0003 : 0, 0x0002);
		b67_phy_ax_mod(wl, 0x06ee + co,
			       t->is_5g ? up & 0x0004 : 0, 0x0004);
	}
	b67_phy_ax_tbl_unlock(wl);
	err = b67_phy_ax_poll(wl, 0x06dc, 0x07b8, 1);
	if (err)
		return err;
	b67_phy_read(wl, 0x06dd);
	b67_phy_ax_mod(wl, 0x05bc, up & 0x0001, 0x0001);
	b67_phy_ax_mod(wl, 0x05cb, up & 0x8000, 0x8000);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x173e + co, up & 0x0030, 0x0010);
		b67_phy_ax_mod(wl, 0x173e + co, up & 0x0001, 0x0000);
	}
	b67_phy_read(wl, 0x06e8);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_tab46_upload(wl, t, core, again);
		if (err)
			return err;
	}

	return 0;
}

static void b67_phy_ax_0324_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t, bool again)
{
	u16 up = again ? 0 : t->up;
	u16 m, i;

	b67_phy_ax_tab15_peek(wl, t);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f2,
			t->is_5g ? 0x03de : t->bw ? 0x07df : 0x03df);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f0,
			t->is_5g ? 0x0000 : 0x0007);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f6,
			t->is_5g || t->bw ? 0x0002 : 0x0003);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f4,
			t->is_5g ? 0x009e : 0x009f);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x02f8, 0x0000);
	if (!t->is_5g || !t->sw) {
		for (i = 0; i < ARRAY_SIZE(b67_phy_ax_regs_0324); i++) {
			if (i % 2)
				m = t->is_5g ? 0x1700 : 0x1100;
			else
				m = t->is_5g ? 0x1e00 : 0x0c00;
			b67_phy_ax_mod(wl, b67_phy_ax_regs_0324[i], up & m,
				       0);
		}
	}
	b67_phy_ax_gap(t, 0, 0, again ? 34 : 37, 0);
}

/* The gain-init words of both cores, with the MAC suspended */
void b67_phy_ax_gain_init(struct b67_wl *wl, u16 word)
{
	unsigned int c, i;
	u16 co;

	b67_phy_ax_for_each_core(c, co)
		for (i = 0; i < B67_PHY_AX_GAIN_INIT_N; i++)
			b67_phy_write(wl, B67_PHY_AX_GAIN_INIT + i + co, word);
}

static void b67_phy_ax_1674_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_gain_init(wl, B67_PHY_AX_GAIN_INIT_OUT);
	if (!t->is_5g) {
		b67_phy_write(wl, 0x0299, 0xc477);
		b67_phy_write(wl, 0x03c1, 0x0010);
	}
}

/* Copies what the registers read in the captures */
static int b67_phy_ax_1720_copy(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core)
{
	/* From, to, and the value at 5 GHz and at 2.4 GHz with 20 MHz */
	static const u16 copies[][4] = {
		{ 0x06dd, 0x1724, 0x0024, 0x0034 },
		{ 0x06de, 0x1725, 0x0136, 0x01b6 },
		{ 0x06df, 0x1726, 0x0004, 0x0004 },
		{ 0x06e0, 0x1727, 0x01b0, 0x0132 },
		{ 0x06e1, 0x1728, 0x0004, 0x0004 },
		{ 0x06e2, 0x1729, 0x0136, 0x01b6 },
		{ 0x06e3, 0x172a, 0x0008, 0x0008 },
		{ 0x06e4, 0x172b, 0x0130, 0x01b0 },
		{ 0x06e5, 0x172c, 0x0004, 0x0004 },
		{ 0x16b2, 0x172d, 0x0004, 0x0004 },
		{ 0x06fe, 0x172e, 0x6400, 0x6400 },
		{ 0x06e8, 0x172f, 0x649f, 0x649f },
		{ 0x06d0, 0x1730, 0x1414, 0x1414 },
		{ 0x06d1, 0x1731, 0x1414, 0x1e1e },
		{ 0x06d3, 0x1732, 0x1414, 0x1e1e },
		{ 0x06d7, 0x1733, 0x1414, 0x1e1e },
		{ 0x06ea, 0x1734, 0xa314, 0xa314 },
		{ 0x06f2, 0x1735, 0x0000, 0x0000 },
		{ 0x06f0, 0x1736, 0x0000, 0x0000 },
		{ 0x06e6, 0x1737, 0x0318, 0x0318 },
	};
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	unsigned int i;
	u16 v;
	int err;

	b67_phy_read(wl, 0x06ed + co);
	b67_phy_write(wl, 0x1720 + co, b67_phy_ax_bw(t, 0x0a, 0x14, 0x14));
	b67_phy_read(wl, 0x06ef + co);
	b67_phy_write(wl, 0x1721 + co,
		      b67_phy_ax_bw(t, 0x0e0f, 0x161e, 0x2c3c));
	b67_phy_read(wl, 0x06ee + co);
	b67_phy_write(wl, 0x1722 + co, (t->is_5g ? 0x0f16 : 0x0f11) |
		      b67_phy_ax_bw(t, 0x0000, 0x1000, 0x3000));
	err = b67_phy_ax_poll(wl, 0x06dc + co, 0x07b8, 1);
	if (err)
		return err;
	b67_phy_write(wl, 0x1723 + co, 0x07b8);
	for (i = 0; i < ARRAY_SIZE(copies); i++) {
		b67_phy_read(wl, copies[i][0] + co);
		v = copies[i][t->is_5g ? 2 : 3];
		if (copies[i][0] == 0x06dd && b67_phy_ax_06dc_stays(t))
			v = 0x1024;
		else if (copies[i][0] == 0x06ea)
			v = b67_phy_ax_bw(t, v, 0xa328, 0xa350);
		else if (copies[i][0] >= 0x06d0 && copies[i][0] <= 0x06d7)
			v = b67_phy_ax_bw(t, v, 0x2828, 0x5050);
		b67_phy_write(wl, copies[i][1] + co, v);
	}

	return 0;
}

static void b67_phy_ax_tab39_copy(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	unsigned int i;

	for (i = 0; i < 6; i++) {
		b67_axtab_peek_locked(wl, 0x15, 8 * i, 16, 7);
		b67_phy_ax_gap(t, i % 3 == 1 ? 22 : 23, 24, 21, 21);
		b67_axtab_write_bulk_locked(wl, 0x39, 8 * i, 16, 7,
					    t->is_5g ?
					    b67_phy_ax_t39_5g[i % 3] :
					    b67_phy_ax_t39_2g[i % 3]);
	}
}

/* Copies of the gain tables that A8 and the initial tables leave */
static void b67_phy_ax_gaintbl_copy(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t)
{
	u32 t147[ARRAY_SIZE(b67_axtab_0x147_5g)];
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (core)
			b67_phy_ax_gap(t, 174, 140, 121, 122);
		b67_axtab_peek_locked(wl, 0x44 + core * 0x20, 0x000, 16, 119);
		b67_phy_ax_gap(t, core ? 297 : 303, core ? 310 : 315, 275,
			       core ? 279 : 275);
		b67_axtab_write_bulk_locked(wl, 0x145 + core * 0x20, 0x000, 16,
					    119,
					    t->is_5g ? b67_axtab_0x145_5g :
					    b67_axtab_0x145_2g);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_phy_ax_gap(t, core ? 137 : 134, core ? 138 : 148,
			       core ? 121 : 125, core ? 123 : 122);
		b67_axtab_peek_locked(wl, 0x45 + core * 0x20, 0x000, 16, 119);
		b67_phy_ax_gap(t, core ? 296 : 297, core ? 307 : 314,
			       core ? 276 : 277, core ? 280 : 278);
		b67_axtab_write_bulk_locked(wl, 0x146 + core * 0x20, 0x000, 16,
					    119, b67_axtab_0x146);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_phy_ax_gap(t, core ? 118 : 133, core ? 129 : 140,
			       core ? 107 : 121, core ? 108 : 122);
		b67_axtab_peek_locked(wl, 0x5e + core * 0x20, 0x000, 16, 105);
		b67_phy_ax_gap(t, core ? 280 : 263, core ? 271 : 274,
			       core ? 245 : 243, 247);
		b67_axtab_write_bulk_locked(wl, 0x144 + core * 0x20, 0x000, 16,
					    105, b67_axtab_0x144);
	}
	b67_phy_ax_gap(t, 119, 124, 107, 108);
	b67_axtab_peek_locked(wl, 0x46, 0x000, 32, 22);
	b67_phy_ax_gap(t, 110, 117, 103, 105);
	memcpy(t147, t->is_5g ? b67_axtab_0x147_5g : b67_axtab_0x147_2g,
	       sizeof(t147));
	memcpy(t147, b67_phy_ax_tab46(t), B67_PHY_AX_TAB46 * sizeof(t147[0]));
	b67_axtab_write_bulk_locked(wl, 0x147, 0x000, 32, ARRAY_SIZE(t147),
				    t147);
	b67_phy_ax_gap(t, 52, 56, 48, 49);
	b67_axtab_peek_locked(wl, 0x66, 0x000, 32, 22);
	b67_phy_ax_gap(t, 112, 121, 103, 104);
	memcpy(t147, t->is_5g ? b67_axtab_0x167_5g : b67_axtab_0x167_2g,
	       sizeof(t147));
	memcpy(t147, b67_phy_ax_tab46(t), B67_PHY_AX_TAB46 * sizeof(t147[0]));
	b67_axtab_write_bulk_locked(wl, 0x167, 0x000, 32, ARRAY_SIZE(t147),
				    t147);
	b67_phy_ax_gap(t, 54, 56, 49, 49);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_axtab_peek_locked(wl, 0x7f + core * 0x20, 0x000, 32, 9);
		b67_phy_ax_gap(t, 49, 51, core ? 45 : 46, 45);
		b67_axtab_write_bulk_locked(wl, 0x148 + core * 0x20, 0x000, 32,
					    9, b67_phy_ax_t148);
		b67_phy_ax_gap(t, 25, 26, 23, 23);
	}
}

static void b67_phy_ax_tab144_copy(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	bool stays = b67_phy_ax_06dc_stays(t);
	u16 v = t->is_5g || stays ? 0x0bdc : 0x0fdc;
	unsigned int core;

	b67_axtab_peek_locked(wl, 0x07, 0x0f6, 16, 1);
	b67_axtab_peek_locked(wl, 0x07, 0x0f7, 16, 1);
	b67_axtab_peek_locked(wl, 0x07, 0x0f9, 16, 1);
	b67_axtab_peek_locked(wl, 0x07, 0x0fa, 16, 1);
	b67_axtab_write_locked(wl, 0x07, 0x5d0, 16, stays);
	b67_axtab_write_locked(wl, 0x07, 0x5d2, 16, stays);
	b67_axtab_write_locked(wl, 0x07, 0x5d1, 16, v);
	b67_axtab_write_locked(wl, 0x07, 0x5d3, 16, v);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_phy_ax_gap(t, 0, core ? 25 : 0, 0, 0);
		b67_axtab_peek_locked(wl, 0x144 + core * 0x20, 0x008, 16, 6);
		if (t->is_5g)
			b67_axtab_write_bulk_locked(wl, 0x144 + core * 0x20,
						    0x008, 16, 6,
						    b67_phy_ax_t144_5g);
	}
	b67_phy_ax_gap(t, 0, 22, 0, 0);
}

/* A9 */
static int b67_phy_ax_gain_copies(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	int err;

	if (t->bw_set) {
		err = b67_phy_ax_06dc_setup(wl, t, false);
		if (err)
			return err;
	}
	b67_phy_ax_0324_setup(wl, t, false);
	b67_phy_ax_1674_setup(wl, t);
	b67_phy_ax_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_1720_copy(wl, t, core);
		if (err)
			return err;
	}
	b67_phy_ax_tab39_copy(wl, t);
	b67_phy_ax_gaintbl_copy(wl, t);
	b67_phy_ax_tab144_copy(wl, t);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_rewrite(wl, 0x029e);
	b67_phy_ax_rewrite(wl, 0x029e);
	b67_phy_ax_rewrite(wl, 0x029e);

	return 0;
}

/*
 * Until a core's filter calibration is done: bits 1 and 2 of 0x00c0. As
 * stock, 10 us, then a read for each bit, and both again after a pause until
 * both are set (phy-init.md 6a [M]): one to three times in the captures, 46
 * us at most. Stock's limit is not known [U]; after ours the caller goes on.
 */
static void b67_radio_ax_cal_wait(struct b67_wl *wl, u16 co)
{
	unsigned int i;
	bool done;

	fsleep(10);
	for (i = 0; i < B67_RADIO_AX_CAL_TRIES; i++) {
		done = b67_radio_read(wl, 0x00c0 + co) & 0x0002;
		if (b67_radio_read(wl, 0x00c0 + co) & 0x0004 && done)
			return;
		fsleep(5);
	}
	wl->ax.radio_cal_timeouts++;
}

/* The filter calibration of a core: the radio's block from 0x09f to 0x0c2 */
static void b67_radio_ax_00a2_cal(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t,
				  unsigned int core)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_radio_ax_rewrite(wl, 0x009f + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0080);
	b67_radio_ax_rewrite(wl, 0x009f + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0040);
	b67_radio_ax_rewrite(wl, 0x009f + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0020);
	b67_radio_ax_rewrite(wl, 0x009f + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0010);
	b67_radio_set(wl, 0x009f + co, 0x0010);
	b67_radio_set(wl, 0x00c2 + co, 0x0100);
	b67_radio_ax_rewrite(wl, 0x00a2 + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0008);
	b67_radio_ax_rewrite(wl, 0x00a2 + co);
	b67_radio_set(wl, 0x00c2 + co, 0x0004);
	b67_radio_ax_rewrite(wl, 0x00a2 + co);
	b67_radio_set(wl, 0x00a2 + co, 0x0060);
	b67_radio_set(wl, 0x00c2 + co, 0x0002);
	b67_radio_set(wl, 0x00a2 + co, 0x0002);
	b67_radio_set(wl, 0x009f + co, 0x0400);
	b67_radio_ax_rewrite(wl, 0x0043 + co);
	b67_radio_set(wl, 0x004c + co, 0x0400);
	b67_radio_clear(wl, 0x0043 + co, 0x0040);
	b67_radio_set(wl, 0x004c + co, 0x0800);
	b67_radio_clear(wl, 0x0043 + co, 0x0020);
	b67_radio_set(wl, 0x004c + co, 0x1000);
	b67_radio_ax_rewrite(wl, 0x0043 + co);
	b67_radio_set(wl, 0x004c + co, 0x2000);
	b67_radio_ax_rewrite(wl, 0x0043 + co);
	b67_radio_set(wl, 0x004d + co, 0x0001);
	b67_radio_ax_rewrite(wl, 0x0043 + co);
	b67_radio_set(wl, 0x004d + co, 0x0002);
	b67_radio_clear(wl, 0x0043 + co, 0x0002);
	b67_radio_set(wl, 0x004d + co, 0x0004);
	b67_radio_ax_rewrite(wl, 0x00a3 + co);
	b67_radio_ax_mod(wl, 0x00a3 + co, t->sw ? 0x0100 : 0, 0);
	b67_radio_ax_rewrite(wl, 0x00a2 + co);
	b67_radio_ax_rewrite(wl, 0x00a2 + co);
	b67_radio_ax_mod(wl, 0x00a2 + co, t->sw ? 0x0200 : 0, 0);
	b67_radio_ax_mod(wl, 0x00a2 + co, t->sw ? 0x0080 : 0, 0);
	fsleep(t->is_5g || core ? 104 : 111);
	b67_radio_set(wl, 0x00a2 + co, 0x0200);
	b67_radio_set(wl, 0x00a2 + co, 0x0080);
	fsleep(t->is_5g || core ? 104 : 105);
	b67_radio_set(wl, 0x00a5 + co, 0x0180);
	b67_radio_set(wl, 0x00a5 + co, 0x0018);
	b67_radio_set(wl, 0x00a2 + co, 0x0008);
	b67_radio_set(wl, 0x00a2 + co, 0x0004);
	b67_radio_ax_cal_wait(wl, co);
	b67_radio_ax_rewrite(wl, 0x00a3 + co);
	b67_radio_set(wl, 0x00a3 + co, 0x0100);
	b67_radio_clear(wl, 0x00a2 + co, 0x0002);
	b67_radio_clear(wl, 0x00a2 + co, 0x0008);
	b67_radio_clear(wl, 0x00a2 + co, 0x0004);
}

static void __b67_phy_ax_1632_setup(struct b67_wl *wl, u16 mask, bool on,
				    unsigned int us)
{
	u16 val = on ? 0xffff : 0;
	unsigned int core;
	u16 co;

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x1632 + co, mask & 0x0001, val);
		b67_phy_ax_mod(wl, 0x1653 + co, mask & 0x0001, val);
	}
	b67_phy_ax_mod(wl, 0x0175, mask & 0x1000, val);
	b67_phy_ax_pause(us);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
}

static void b67_phy_ax_1632_setup(struct b67_wl *wl, u16 mask, bool on)
{
	__b67_phy_ax_1632_setup(wl, mask, on, 0);
}

static void b67_radio_ax_0002_setup(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t,
				    unsigned int core, u16 up)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_radio_read(wl, 0x0088 + co);
	b67_radio_read(wl, 0x0002 + co);
	b67_radio_clear(wl, 0x0002 + co, 0x0001);
	b67_radio_ax_mod(wl, 0x0094 + co, up & 0x0018, 0x0010);
	b67_radio_ax_mod(wl, 0x0094 + co,
			 up & ((t->is_5g ? 0x2c00 : 0x3400) |
			       (t->wide & 0x3c00)),
			 b67_phy_ax_bw(t, t->is_5g ? 0x3000 : 0x2800, 0x1800,
				       0x1000));
	b67_radio_ax_mod(wl, 0x0093 + co, up & 0x0018, 0x0010);
	b67_radio_ax_mod(wl, 0x0093 + co, up & 0x7c00,
			 b67_phy_ax_bw(t, 0x6000, 0x3000, 0x2000));
	b67_radio_write(wl, 0x0088 + co, 0x0078);
	b67_radio_write(wl, 0x0002 + co, 0x0001);
}

/* old: what the cells of the RF cores had */
static void b67_phy_ax_tab32_clear(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t, u16 *old)
{
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, 0x32, 0x063, 16, 1, &old[0]);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_locked(wl, 0x32, 0x063, 16, 0x0000);
	b67_axtab_write_locked(wl, 0x32, 0x073, 16, 0x0000);
	b67_phy_ax_tbl_unlock(wl);
	if (!t->is_5g)
		fsleep(26);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, 0x32, 0x067, 16, 1, &old[1]);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_locked(wl, 0x32, 0x067, 16, 0x0000);
	b67_axtab_write_locked(wl, 0x32, 0x077, 16, 0x0000);
	b67_phy_ax_tbl_unlock(wl);
}

/*
 * Inference: a calibration inside the radio; an init and a switch to another
 * bandwidth run it.
 */
static int b67_radio_ax_cal_init(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	u16 tab32[B67_PHY_AX_CORES];
	unsigned int core;
	u16 co;
	int err;

	b67_phy_ax_tab32_clear(wl, t, tab32);
	b67_phy_ax_reset_cca(wl);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_read(wl, 0x073e + co);
		b67_phy_ax_rewrite(wl, 0x073e + co);
		b67_phy_set(wl, 0x073e + co, 0x1000);
	}
	b67_radio_set(wl, 0x09f9, 0x2000);
	b67_phy_ax_1632_setup(wl, 0xffff, false);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_radio_ax_0002_setup(wl, t, core, 0xffff);
	b67_phy_ax_block(wl, "A10, radio cal begin");
	err = b67_phy_ax_rfseq(wl, 0x0001, t->is_5g ? 15 : 24,
			       t->is_5g ? 29 : 30);
	if (err)
		return err;
	b67_phy_ax_tab32_write(wl, 0x0000, 0x0000);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_read(wl, 0x00c2 + co);
		b67_radio_read(wl, 0x009f + co);
		b67_radio_read(wl, 0x004c + co);
		b67_radio_read(wl, 0x004d + co);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_radio_ax_00a2_cal(wl, t, core);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_write(wl, 0x00c2 + co, 0x0000);
		b67_radio_write(wl, 0x009f + co, 0x180f);
		b67_radio_write(wl, 0x004c + co, 0x8000);
		b67_radio_write(wl, 0x004d + co, 0x0010);
	}
	b67_phy_ax_block(wl, "A10, radio cal end");
	err = b67_phy_ax_rfseq(wl, 0x0002, 3, 0);
	if (err)
		return err;
	b67_phy_ax_1632_setup(wl, 0xffff, true);
	b67_radio_clear(wl, 0x0088, 0x0078);
	b67_radio_clear(wl, 0x0288, 0x0078);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_rewrite(wl, 0x009f + co);
		b67_radio_set(wl, 0x00a0 + co, 0x002f);
	}
	b67_radio_clear(wl, 0x09f9, 0x2000);
	b67_phy_clear(wl, 0x073e, 0x1000);
	b67_phy_clear(wl, 0x093e, 0x1000);
	if (t->sw)
		b67_phy_ax_tab32_write(wl, tab32[0], tab32[1]);
	else
		b67_phy_ax_tab32_write(wl, 0x0044, 0x0044);

	return 0;
}

/* A10 */
static int b67_phy_ax_radio_cal(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	unsigned int core, i;
	u16 co;
	int err;

	if (t->bw_set) {
		if (!t->sw)
			b67_phy_ax_rewrite(wl, 0x0167);
		err = b67_phy_ax_06dc_setup(wl, t, true);
		if (err)
			return err;
	}
	b67_phy_ax_0324_setup(wl, t, true);
	b67_phy_ax_1674_setup(wl, t);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_peek_locked(wl, 0x144, 0x008, 16, 6);
	b67_phy_ax_gap(t, 0, 22, 0, 0);
	b67_axtab_peek_locked(wl, 0x164, 0x008, 16, 6);
	b67_phy_ax_gap(t, 21, 22, 0, 0);
	b67_phy_ax_tbl_unlock(wl);
	for (i = 0; i < 16; i++)
		b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | (0x1688 + i),
			      i < 8 ? 0x0454 : 0x03d4);

	if (t->sw)
		err = __b67_phy_ax_rfseq(wl, 0x0020, t->is_5g ? 8 : 6, 0, 0,
					 0, 0, false);
	else
		err = b67_phy_ax_rfseq(wl, 0x0020, 3, 0);
	if (err)
		return err;

	b67_radio_read(wl, 0x0840);
	b67_radio_clear(wl, 0x085c, 0x0001);
	b67_radio_ax_mod(wl, 0x083e, t->up & 0x0040, 0x0040);
	b67_radio_clear(wl, 0x082a, 0x0001);
	b67_radio_set(wl, 0x082a, 0x0001);
	b67_radio_clear(wl, 0x09f9, 0x8000);
	if (t->bw_set) {
		err = b67_radio_ax_cal_init(wl, t);
		if (err)
			return err;
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_rewrite(wl, 0x009f + co);
		b67_radio_ax_rewrite(wl, 0x00a0 + co);
	}

	return 0;
}

/* The six 2-bit fields of 0x07c1 and 0x07c2 of the RF core at @co, to @val */
static void b67_phy_ax_afe_fields(struct b67_wl *wl, u16 co, u16 val)
{
	b67_phy_rmw(wl, 0x07c1 + co, 0x0300, val << 8);
	b67_phy_rmw(wl, 0x07c1 + co, 0x3000, val << 12);
	b67_phy_rmw(wl, 0x07c2 + co, 0x0003, val);
	b67_phy_rmw(wl, 0x07c2 + co, 0x0030, val << 4);
	b67_phy_rmw(wl, 0x07c2 + co, 0x0300, val << 8);
	b67_phy_rmw(wl, 0x07c2 + co, 0x3000, val << 12);
}

/* The most attempts of the AFE calibration's third run */
#define B67_PHY_AX_AFE_ATTEMPTS		7

static void b67_phy_ax_afe_cal_setup(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t,
				     unsigned int core)
{
	static const u16 phy_1705[] = {
		0x1705, 0x1705, 0x07cd, 0x1765, 0x1764, 0x1763, 0x07c7,
	};
	static const u16 phy_1712[] = {
		0x1712, 0x170d, 0x170d, 0x170d, 0x170d, 0x170e, 0x170e, 0x170e,
		0x170e,
	};
	static const u16 phy_1707[] = {
		0x1707, 0x1707, 0x1707, 0x1707, 0x1708, 0x1708, 0x1708, 0x1708,
	};
	static const struct b67_phy_ax_gap gaps_1707_i5[] = { { 5, 36 }, { } };
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_clear(wl, 0x0755 + co, 0x002e);
	b67_phy_ax_rewrite(wl, 0x07c0 + co);
	b67_phy_ax_rewrite(wl, 0x07c0 + co);
	b67_phy_ax_rewrite(wl, 0x07c0 + co);
	b67_phy_set(wl, 0x07c0 + co, 0x2000);
	b67_phy_ax_rewrite(wl, 0x0754 + co);
	b67_phy_ax_mod(wl, 0x07c1 + co, t->wide & 0x00a4, 0x0032);
	b67_phy_set(wl, 0x07c8 + co, 0x2000);
	b67_phy_clear(wl, 0x1712 + co, 0x0100);
	b67_phy_ax_rewrite_list(wl, co, phy_1705, ARRAY_SIZE(phy_1705));
	b67_phy_set(wl, 0x07c8 + co, 0x0001);
	b67_phy_ax_rewrite(wl, 0x07c8 + co);
	b67_phy_clear(wl, 0x07c9 + co, 0x0005);
	b67_phy_ax_rewrite(wl, 0x07c9 + co);
	b67_phy_clear(wl, 0x07c8 + co, 0x0668);
	b67_phy_ax_rewrite(wl, 0x07fb + co);
	b67_phy_ax_rewrite(wl, 0x07fc + co);
	b67_phy_ax_afe_fields(wl, co, 1);
	b67_phy_set(wl, 0x07cf + co, 0x0400);
	b67_phy_set(wl, 0x0754 + co, 0x0010);
	b67_phy_set(wl, 0x0754 + co, 0x0008);
	b67_phy_set(wl, 0x07ce + co, 0x0001);
	b67_phy_ax_rewrite(wl, 0x1705 + co);
	b67_phy_rmw(wl, 0x1705 + co, 0x0c00, 0x0400);
	b67_phy_clear(wl, 0x1705 + co, 0x2000);
	b67_phy_rmw(wl, 0x1706 + co, 0x0006, 0x0002);
	b67_phy_clear(wl, 0x1706 + co, 0x0020);
	b67_phy_clear(wl, 0x1706 + co, 0x0140);
	b67_phy_ax_rewrite(wl, 0x1711 + co);
	b67_phy_ax_rewrite(wl, 0x1711 + co);
	b67_phy_rmw(wl, 0x1711 + co, 0x00c0, 0x0080);
	b67_phy_set(wl, 0x1711 + co, 0x0200);
	b67_phy_rmw(wl, 0x1712 + co, 0x0007, 0x0003);
	b67_phy_ax_rewrite_list(wl, co, phy_1712, ARRAY_SIZE(phy_1712));
	b67_phy_rmw(wl, 0x170f + co, 0x000f, 0x0007);
	b67_phy_rmw(wl, 0x170f + co, 0x00e0, 0x0060);
	b67_phy_rmw(wl, 0x170f + co, 0x0d00, 0x0500);
	b67_phy_rmw(wl, 0x170f + co, 0xc000, 0x4000);
	b67_phy_rmw(wl, 0x1710 + co, 0x000b, 0x0003);
	b67_phy_rmw(wl, 0x1710 + co, 0x00a0, 0x0020);
	b67_phy_rmw(wl, 0x1710 + co, 0x0900, 0x0100);
	__b67_phy_ax_rewrite_list(wl, co, phy_1707, ARRAY_SIZE(phy_1707),
				  t->is_5g && core ? gaps_1707_i5 : NULL);
	b67_phy_clear(wl, 0x1709 + co, 0x0008);
	if (t->is_5g && !core)
		fsleep(56);
	b67_phy_clear(wl, 0x1709 + co, 0x0090);
	b67_phy_clear(wl, 0x1709 + co, 0x0a00);
	b67_phy_clear(wl, 0x1709 + co, 0xb000);
	b67_phy_rmw(wl, 0x07c8 + co, 0x0003, 0x0002);
	b67_phy_rmw(wl, 0x07c8 + co, 0x6000, 0x4000);
}

static void b67_phy_ax_afe_cal_reset(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t,
				     unsigned int core)
{
	static const u16 phy_07cd[] = { 0x07cd, 0x1765, 0x1764, 0x1763 };
	static const u16 phy_0754[] = { 0x0754, 0x0754, 0x07cf, 0x0756 };
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_clear(wl, 0x07c7 + co, 0x8000);
	b67_phy_ax_rewrite_list(wl, co, phy_07cd, ARRAY_SIZE(phy_07cd));
	b67_phy_clear(wl, 0x07fb + co, t->sw ? 0x1fc1 : 0x1fc0);
	b67_phy_ax_rewrite(wl, 0x07fc + co);
	b67_phy_rmw(wl, 0x075b + co, t->sw ? 0x0001 : 0x0000,
		    0xe000);
	b67_phy_set(wl, 0x075a + co, 0xff00);
	b67_phy_set(wl, 0x0754 + co, 0x0001);
	b67_phy_clear(wl, 0x0754 + co, 0x0001);
	b67_phy_set(wl, 0x07cd + co, 0x8000);
	b67_phy_clear(wl, 0x07cd + co, 0x8000);
	b67_phy_ax_rewrite_list(wl, co, phy_0754, ARRAY_SIZE(phy_0754));
}

static void b67_phy_ax_afe_cal_config(struct b67_wl *wl,
				      const struct b67_phy_ax_tune *t,
				      unsigned int core)
{
	static const u16 phy_07cf[] = { 0x07cf, 0x0754, 0x0754, 0x0754 };
	static const u16 phy_0756[] = {
		0x0756, 0x0756, 0x0756, 0x1712, 0x1705, 0x1705, 0x1705, 0x1705,
		0x1705, 0x1706, 0x1706, 0x1706, 0x1711, 0x1711, 0x1711, 0x1711,
		0x1712, 0x1712, 0x1707, 0x1707, 0x1707, 0x1707, 0x1708, 0x1708,
		0x1708, 0x1708, 0x1709, 0x1709, 0x1709, 0x1709, 0x170d, 0x170d,
		0x170d, 0x170d, 0x170e, 0x170e, 0x170e, 0x170e, 0x170f, 0x170f,
		0x170f, 0x170f, 0x1710, 0x1710, 0x1710, 0x07c0, 0x07c0, 0x07c0,
		0x07c0, 0x0754,
	};
	static const u16 phy_07fb[] = { 0x07fb, 0x07fc, 0x075b, 0x075a };
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_ax_rewrite(wl, 0x07c7 + co);
	b67_phy_ax_rewrite(wl, 0x07c9 + co);
	b67_phy_ax_rewrite(wl, 0x07ce + co);
	b67_phy_set(wl, 0x07cf + co, 0x4000);
	b67_phy_clear(wl, 0x07cf + co, 0x2000);
	b67_phy_ax_rewrite_list(wl, co, phy_07cf, ARRAY_SIZE(phy_07cf));
	b67_phy_ax_mod(wl, 0x0754 + co, t->sw ? 0x0002 : 0, 0x0002);
	b67_phy_ax_rewrite(wl, 0x07ce + co);
	b67_phy_rmw(wl, 0x0755 + co, 0x005c, 0x001c);
	b67_phy_ax_rewrite_list(wl, co, phy_0756, ARRAY_SIZE(phy_0756));
	b67_phy_clear(wl, 0x07c8 + co, 0x4000);
	b67_phy_ax_rewrite(wl, 0x1765 + co);
	b67_phy_ax_rewrite(wl, 0x1764 + co);
	if (t->is_5g && !core)
		fsleep(26);
	b67_phy_ax_rewrite(wl, 0x1763 + co);
	b67_phy_set(wl, 0x07cd + co, 0x8000);
	b67_phy_clear(wl, 0x07cd + co, 0x8000);
	b67_phy_ax_rewrite(wl, 0x07c7 + co);
	b67_phy_ax_rewrite(wl, 0x07c8 + co);
	b67_phy_ax_afe_fields(wl, co, 2);
	b67_phy_ax_rewrite(wl, 0x07c3 + co);
	b67_phy_clear(wl, 0x07c3 + co, 0x0010);
	b67_phy_clear(wl, 0x07c3 + co, 0x0100);
	b67_phy_clear(wl, 0x07c3 + co, 0x1000);
	b67_phy_clear(wl, 0x07c4 + co, 0x0001);
	b67_phy_clear(wl, 0x07c4 + co, 0x0010);
	b67_phy_clear(wl, 0x07c4 + co, 0x0100);
	b67_phy_clear(wl, 0x07c4 + co, 0x1000);
	b67_phy_ax_rewrite(wl, 0x1766 + co);
	b67_phy_ax_rewrite(wl, 0x1766 + co);
	b67_phy_ax_mod(wl, 0x1766 + co, t->sw ? 0x1000 : 0, 0);
	b67_phy_clear(wl, 0x07ce + co, 0x0038);
	b67_phy_ax_rewrite_list(wl, co, phy_07fb, ARRAY_SIZE(phy_07fb));
	b67_phy_set(wl, 0x0754 + co, 0x0001);
	b67_phy_clear(wl, 0x0754 + co, 0x0001);
	b67_phy_clear(wl, 0x07cf + co, 0x1000);
	b67_phy_ax_rewrite(wl, 0x07cf + co);
	b67_axtab_write_bulk_locked(wl, 0x141 + core * 0x20, 0x000, 32, 36,
				    b67_axtab_zero);
	fsleep(t->is_5g ? (core ? 83 : 82) : (core ? 85 : 86));
	b67_axtab_write_bulk_locked(wl, 0x142 + core * 0x20, 0x000, 32, 24,
				    b67_axtab_zero);
	fsleep(t->is_5g ? 57 : (core ? 58 : 59));
	b67_axtab_write_bulk_locked(wl, 0x149 + core * 0x20, 0x000, 32, 24,
				    b67_axtab_zero);
	fsleep(t->is_5g ? 53 : 56);
	b67_phy_set(wl, 0x07cf + co, 0x1000);
}

static void b67_phy_ax_afe_cal_clear(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t,
				     unsigned int core)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_clear(wl, 0x07cf + co, 0x1000);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x141 + core * 0x20, 0x000, 32, 36,
				    b67_axtab_zero);
	fsleep(t->is_5g ? (core ? 79 : 77) : 83);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x142 + core * 0x20, 0x000, 32, 24,
				    b67_axtab_zero);
	fsleep(t->is_5g ? (core ? 89 : 53) : 56);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_set(wl, 0x07cf + co, 0x1000);
}

static void b67_phy_ax_afe_cal_0745(struct b67_wl *wl, bool on)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		if (on) {
			b67_phy_ax_rewrite(wl, 0x0745 + co);
			b67_phy_set(wl, 0x0745 + co, 0x0001);
			b67_phy_ax_rewrite(wl, 0x07c7 + co);
		} else {
			b67_phy_ax_rewrite(wl, 0x0754 + co);
			b67_phy_clear(wl, 0x07ce + co, 0x0001);
		}
	}
}

/* Inference: a measurement; bit of PHY register reg + 0x200 a core starts it */
static void b67_phy_ax_afe_cal_run(struct b67_wl *wl, u16 reg, u16 bit,
				   unsigned int us)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_set(wl, reg + co, bit);
		b67_phy_clear(wl, reg + co, bit);
	}
	b67_phy_set(wl, 0x0164, 0x8000);
	b67_phy_clear(wl, 0x0164, 0x8000);
	fsleep(us);
}

/*
 * A result of the AFE step, read (calibration.md 5.5): of @run 1, 2 or 3,
 * and of run 3 the @attempt from 1 (0 in runs 1 and 2). Only run 3's
 * attempts use the value; ax_dbg_gapdump keeps it (D7).
 */
static u16 b67_phy_ax_afe_result(struct b67_wl *wl, unsigned int run,
				 unsigned int attempt, u16 reg)
{
	u16 val = b67_phy_read(wl, reg);

	if (wl->bfgap)
		b67_bfgap_afe(wl, run, attempt, reg, val);
	return val;
}

/*
 * Run 3: until 0x0759 of both cores reads 0xffff, at most 7 times
 * (calibration.md 5.5 [M]). 5 GHz mostly has it at the first attempt; 2.4 GHz
 * never, and goes on without. A core without it at the last attempt clears
 * bit 14 of 0x0180. What the captures do not have, one core alone with
 * 0xffff, is as each core's reads by themselves [I].
 */
static void b67_phy_ax_afe_cal_run3(struct b67_wl *wl, unsigned int us)
{
	unsigned int core, i;
	bool ok = false;
	u16 co;

	for (i = 1; i <= B67_PHY_AX_AFE_ATTEMPTS && !ok; i++) {
		b67_phy_ax_afe_cal_run(wl, 0x0754, 0x0001, us);
		ok = true;
		b67_phy_ax_for_each_core(core, co) {
			if (b67_phy_ax_afe_result(wl, 3, i, 0x0759 + co) ==
			    0xffff) {
				b67_phy_ax_afe_result(wl, 3, i, 0x075a + co);
				continue;
			}
			ok = false;
			if (i == B67_PHY_AX_AFE_ATTEMPTS)
				b67_phy_clear(wl, 0x0180, 0x4000);
		}
	}
}

/*
 * The 0x0001 of 0x07ce of both cores set and that of 0x0745 cleared, with the
 * pause @us before the clear of core 1's
 */
static void b67_phy_ax_afe_cal_off(struct b67_wl *wl, unsigned int us)
{
	b67_phy_set(wl, 0x07ce, 0x0001);
	b67_phy_set(wl, 0x09ce, 0x0001);
	b67_phy_clear(wl, 0x0745, 0x0001);
	b67_phy_ax_pause(us);
	b67_phy_clear(wl, 0x0945, 0x0001);
}

static void b67_phy_ax_afe_cal_begin(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t)
{
	static const u16 t143_5g[] = {
		0x1000, 0x10ab, 0x112b, 0x116b, 0x11ab, 0x1183, 0x1183,
		0x00ab, 0x012b, 0x016b, 0x01ab, 0x0183, 0x0183,
	};
	static const u16 t143_2g[] = {
		0x1000, 0x112b, 0x116b, 0x11ab, 0x11eb, 0x11df, 0x11c3,
		0x012b, 0x016b, 0x01ab, 0x01eb, 0x01df, 0x01c3,
	};
	unsigned int core;
	u16 co;

	b67_phy_write(wl, 0x059b, 0x0fa0);
	b67_phy_ax_rewrite(wl, 0x059c);
	b67_phy_ax_rewrite(wl, 0x041b);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_afe_cal_setup(wl, t, core);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_afe_cal_clear(wl, t, core);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_clear(wl, 0x07cf + co, 0x0400);
		b67_radio_set(wl, 0x0081 + co, 0x1000);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_axtab_write_bulk(wl, 0x143 + core * 0x20, 0x000, 16, 13,
				     t->is_5g ? t143_5g : t143_2g);
}

/* The AFE step, the same in A11 and in the calibration's B6 and B8 */
static void b67_phy_ax_afe_step(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	/* calibration.md 5.5 [M]: the waits of the runs, by the bandwidth */
	const unsigned int us = b67_phy_ax_bw(t, 304, 304, 504);
	unsigned int core;
	u16 co;

	if (wl->bfgap)
		b67_bfgap_afe_start(wl, t->cs->chanspec, t->sw);
	b67_phy_set(wl, 0x059c, 0x0001);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_afe_cal_reset(wl, t, core);

	b67_phy_ax_tbl_lock(wl);
	b67_phy_write(wl, 0x059b, 0xfa00);
	b67_phy_ax_rewrite(wl, 0x059c);
	b67_phy_ax_rewrite(wl, 0x041b);
	b67_phy_ax_rewrite(wl, 0x059c);
	b67_phy_set(wl, 0x0180, 0x4000);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_afe_cal_config(wl, t, core);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_bw_mod(wl, t, 0x07c1 + co, 0x0000,
				  0x0032, 0x0032, 0x0096);
		b67_phy_set(wl, 0x07c8 + co, 0x0668);
		b67_phy_clear(wl, 0x07c8 + co, 0x0002);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_rewrite(wl, 0x07cf + co);
		b67_radio_ax_rewrite(wl, 0x0081 + co);
	}
	b67_phy_ax_tbl_unlock(wl);

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_clear(wl, 0x0754 + co, 0x0002);
		b67_phy_write(wl, 0x07fb + co, 0xfffe);
		b67_phy_write(wl, 0x075b + co, 0xfffe);
		b67_phy_set(wl, 0x1766 + co, 0x1000);
		b67_radio_clear(wl, 0x01f2 + co, 0x0800);
	}
	b67_phy_ax_afe_cal_0745(wl, false);
	b67_phy_ax_afe_cal_0745(wl, true);
	b67_phy_ax_afe_cal_run(wl, 0x0754, 0x0001, us);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_afe_result(wl, 1, 0, 0x0759 + co);
		b67_phy_ax_afe_result(wl, 1, 0, 0x075a + co);
	}

	b67_phy_ax_afe_cal_off(wl, 0);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_clear(wl, 0x0754 + co, 0x0010);
		b67_phy_ax_rewrite(wl, 0x07ce + co);
	}
	b67_phy_ax_for_each_core(core, co) {
		if (t->is_5g) {
			b67_radio_clear(wl, 0x01f1 + co, 0x0800);
			b67_radio_set(wl, 0x01f6 + co, 0x1000);
		}
		b67_radio_ax_rewrite(wl, 0x01f2 + co);
		b67_phy_ax_rewrite(wl, 0x0745 + co);
		b67_phy_set(wl, 0x0745 + co, 0x0001);
		b67_phy_ax_rewrite(wl, 0x07c7 + co);
	}
	b67_phy_ax_afe_cal_run(wl, 0x07cd, 0x8000,
			       b67_phy_ax_bw(t, 304, 304, 704));
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_afe_result(wl, 2, 0, 0x1760 + co);
		b67_phy_ax_afe_result(wl, 2, 0, 0x1761 + co);
		b67_phy_ax_afe_result(wl, 2, 0, 0x1762 + co);
	}

	b67_phy_set(wl, 0x0754, 0x0010);
	b67_phy_set(wl, 0x0954, 0x0010);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_mod(wl, 0x01f6 + co, t->is_5g ? 0x1000 : 0, 0);
		b67_radio_set(wl, 0x01f2 + co, 0x0800);
		b67_phy_clear(wl, 0x0745 + co, 0x0001);
	}
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_write(wl, 0x07fb + co, 0xe001);
		b67_phy_write(wl, 0x075b + co, 0xe001);
		b67_phy_ax_rewrite(wl, 0x1766 + co);
		b67_radio_ax_rewrite(wl, 0x01f2 + co);
	}
	b67_phy_ax_afe_cal_0745(wl, false);
	b67_phy_ax_afe_cal_0745(wl, true);
	b67_phy_ax_afe_cal_run3(wl, us);

	b67_phy_ax_afe_cal_off(wl, t->is_5g ? 0 : 23);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_set(wl, 0x07c7 + co, 0x8000);
		b67_phy_ax_rewrite(wl, 0x0754 + co);
		b67_phy_ax_rewrite(wl, 0x07ce + co);
	}
}

/*
 * A11. The AFE step is in each init and in each switch, whatever the
 * bandwidths, but in none of a scan's, away or back (channels.md E2a [M]: in
 * 148 of 150 switches, in 8 of 2496 of a scan's): on a visit, the converters
 * stay as the step on the home channel left them.
 */
static void b67_phy_ax_afe_cal(struct b67_wl *wl,
			       const struct b67_phy_ax_tune *t)
{
	static const u16 phy_0700[] = {
		0x0700, 0x0704, 0x0707, 0x0690, 0x0690,
	};
	static const struct b67_phy_ax_gap gaps_0700[] = { { 1, 21 }, { } };
	static const u16 phy_02d8[] = {
		0x02d8, 0x02d8, 0x02d7, 0x02d7, 0x02d7, 0x02d7, 0x02d6, 0x02d6,
		0x02d6, 0x02d6,
	};
	unsigned int core;
	u16 co;

	if (!t->sw)
		b67_phy_ax_afe_cal_begin(wl, t);
	b67_phy_ax_reset_cca(wl);
	if (t->afe)
		b67_phy_ax_afe_step(wl, t);
	if (!t->bw_set)
		return;
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_rewrite(wl, 0x10a0);
		__b67_phy_ax_rewrite_list(wl, co, phy_0700,
					  ARRAY_SIZE(phy_0700),
					  !t->is_5g && core ? gaps_0700 :
					  NULL);
	}
	b67_phy_ax_rewrite_list(wl, 0, phy_02d8, ARRAY_SIZE(phy_02d8));
	b67_phy_read(wl, 0x02a0);
	b67_phy_read(wl, 0x02a1);
	b67_phy_write(wl, 0x02a0, 0x0376);
	b67_phy_write(wl, 0x02a1, 0x1ec0);
	b67_phy_set(wl, 0x01b5, 0x0200);
}

/**************************************************
 * Tx/Rx
 **************************************************/

/*
 * Unknown: the radio's transmit set-up. But for one step, only the first one
 * after a reset (up) changes anything.
 */
static void __b67_radio_ax_txset(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t, u16 co,
				 u16 up, const struct b67_phy_ax_gap *gaps)
{
	static const struct {
		u16 reg;
		u16 mask;
		u16 val;
	} steps[] = {
		{ 0x0063, 0x0001, 0x0001 }, { 0x005a, 0x0090, 0x0010 },
		{ 0x005a, 0x0004, 0x0004 }, { 0x005a, 0x0000, 0x0000 },
		{ 0x0060, 0x0000, 0x0000 }, { 0x005a, 0x0000, 0x0000 },
		{ 0x0060, 0x0002, 0x0000 }, { 0x0060, 0x0001, 0x0001 },
		{ 0x0052, 0x0002, 0x0002 }, { 0x0051, 0x0020, 0x0020 },
		{ 0x0052, 0x0001, 0x0001 }, { 0x0051, 0x0001, 0x0001 },
		{ 0x0050, 0x0002, 0x0002 }, { 0x004e, 0x0001, 0x0001 },
		{ 0x0050, 0x0000, 0x0000 }, { 0x004e, 0x0300, 0x0300 },
		{ 0x0050, 0x0000, 0x0000 }, { 0x004f, 0xffff, 0x0000 },
		{ 0x0050, 0x0008, 0x0008 }, { 0x004e, 0x0004, 0x0004 },
		{ 0x005a, 0x0000, 0x0000 }, { 0x005b, 0x0002, 0x0002 },
		{ 0x005d, 0x0007, 0x0007 }, { 0x0061, 0x0000, 0x0000 },
		{ 0x0063, 0x0002, 0x0002 }, { 0x0061, 0x0004, 0x0004 },
		{ 0x0061, 0x0000, 0x0000 }, { 0x0061, 0x0000, 0x0000 },
		{ 0x0062, 0x0d00, 0x0500 }, { 0x0062, 0x0000, 0x0000 },
		{ 0x0044, 0x0000, 0x0000 },
	};
	unsigned int i;
	u16 mask;

	for (i = 0; i < ARRAY_SIZE(steps); i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		mask = steps[i].mask;
		if (i == 1 && !t->is_5g)
			mask |= 0x0020;
		if (mask == 0xffff)
			b67_radio_write(wl, steps[i].reg + co, steps[i].val);
		else
			b67_radio_ax_mod(wl, steps[i].reg + co,
					 i == 15 ? mask : up & mask,
					 steps[i].val);
	}
}

static void b67_radio_ax_txset(struct b67_wl *wl,
			       const struct b67_phy_ax_tune *t, u16 co)
{
	__b67_radio_ax_txset(wl, t, co, 0, NULL);
}

/* Unknown */
static u16 b67_phy_ax_tab32(const struct b67_phy_ax_tune *t)
{
	return t->is_5g && !t->hi ? 0x005b : 0x005f;
}

static void b67_phy_ax_txgain_core(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   unsigned int core)
{
	b67_phy_ax_tbl_lock(wl);
	if (!t->is_5g || t->bw_set) {
		b67_phy_ax_gap(t, 0, core ? 21 : 0, 0, 0);
		b67_axtab_peek_locked(wl, 0x70, 0x030, 48, 1);
	}
	b67_axtab_write_locked(wl, 0x07, 0x100 + core, 16,
			       t->is_5g ? 0x0000 : 0xff00);
	b67_axtab_write_locked(wl, 0x07, 0x103 + core, 16,
			       t->is_5g ? (t->hi ? 0xc308 : 0xc30c) : 0x910c);
	b67_axtab_write_locked(wl, 0x07, 0x106 + core, 16,
			       t->is_5g ? (t->hi ? 0x000c : 0x0016) : 0x0015);
	b67_axtab_write_locked(wl, 0x07, 0x17e + 0x10 * core, 16, 0x0000);
	b67_axtab_write_locked(wl, 0x32, 0x063 + 4 * core, 16,
			       b67_phy_ax_tab32(t));
	b67_axtab_write_locked(wl, 0x32, 0x073 + 4 * core, 16,
			       b67_phy_ax_tab32(t));
	b67_phy_ax_tbl_unlock(wl);
	/* The stock driver's: the gate held once more, with nothing in it */
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_tbl_unlock(wl);
}

static void b67_phy_ax_txgain_pmu(struct b67_wl *wl)
{
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_PLLCTL_ADDR, ~0x00000001, 0);
	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_PLLCTL_DATA, ~0, 0);
	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_PLLCTL_ADDR, ~0x00000001,
			   0x00000001);
	b67_phy_ax_pmu_mod(cc, BCMN_CC_PMU_PLLCTL_DATA, ~0, 0);
	bcmn_pmu_read32(cc, BCMN_CC_PMU_CTL);
	bcmn_pmu_maskset32(cc, BCMN_CC_PMU_CTL, ~0x00000400, 0x00000400);
	b67_write16(wl, 0x72e, 0x4412);
	b67_write16(wl, 0x730, 0x0004);
}

/* Before the TX RF sequences of the core at @co */
static void b67_radio_ax_txseq_begin(struct b67_wl *wl, u16 co)
{
	b67_radio_set(wl, 0x01f5 + co, 0x0800);
	b67_radio_set(wl, 0x0088 + co, 0x0100);
}

/* After them, with the pause @us before the last write */
static void b67_radio_ax_txseq_end(struct b67_wl *wl, u16 co,
				   unsigned int us)
{
	b67_radio_ax_rewrite(wl, 0x01f5 + co);
	b67_radio_set(wl, 0x0088 + co, 0x0400);
	b67_radio_set(wl, 0x01f5 + co, 0x2000);
	b67_phy_ax_pause(us);
	b67_radio_set(wl, 0x0088 + co, 0x0002);
}

static int b67_phy_ax_txgain_rfseq(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   unsigned int core)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	int err;

	b67_radio_ax_txseq_begin(wl, co);
	err = b67_phy_ax_rfseq(wl, 0x0001,
			       core ? b67_phy_ax_sel(t, 19, 10, 12, 13) :
				      b67_phy_ax_sel(t, 23, 10, 23, 164),
			       b67_phy_ax_sel(t, 29, 30, 0, 0));
	if (err)
		return err;
	err = b67_phy_ax_rfseq(wl, 0x0002,
			       b67_phy_ax_sel(t, 3, 3, 3, core ? 65 : 4), 0);
	if (err)
		return err;
	b67_radio_ax_txseq_end(wl, co,
			       b67_phy_ax_sel(t, 0, core ? 0 : 25, 0, 0));

	return 0;
}

static void b67_phy_ax_0725_set(struct b67_wl *wl, u16 up, u16 bit)
{
	unsigned int core;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x0739 + co, up & 0x0001, 0x0001);
		b67_phy_ax_rewrite(wl, 0x073a + co);
		b67_phy_ax_mod(wl, 0x073a + co, up & 0x0008, 0x0008);
		b67_phy_set(wl, 0x0725 + co, 0x0001);
		b67_phy_ax_mod(wl, 0x0725 + co, bit, 0x0200);
		b67_phy_set(wl, 0x0725 + co, 0x0040);
	}
}

static void b67_phy_ax_073e_set(struct b67_wl *wl, unsigned int core,
				unsigned int us)
{
	u16 co = core * B67_PHY_AX_CORE_STRIDE;

	b67_phy_read(wl, 0x073e + co);
	b67_phy_read(wl, 0x073e + co);
	b67_phy_ax_rewrite(wl, 0x073e + co);
	b67_phy_ax_rewrite(wl, 0x073e + co);
	b67_phy_ax_rewrite(wl, 0x073e + co);
	b67_phy_set(wl, 0x073e + co, 0x0080);
	b67_phy_ax_pause(us);
	b67_phy_ax_rewrite(wl, 0x073e + co);
}

/*
 * Before the TX RF sequences of both cores, with the pause @us0 in core 0's
 * 0x073e set and @us1 before core 1's
 */
static void b67_phy_ax_rfseq_lead(struct b67_wl *wl, u16 up, u16 bit,
				  unsigned int us0, unsigned int us1)
{
	b67_phy_ax_0725_set(wl, up, bit);
	b67_phy_write(wl, 0x073e, 0x1c00);
	b67_phy_write(wl, 0x093e, 0x1c00);
	b67_phy_ax_073e_set(wl, 0, us0);
	b67_phy_ax_pause(us1);
	b67_phy_ax_073e_set(wl, 1, 0);
}

/* A12 */
static int b67_phy_ax_txgain(struct b67_wl *wl,
			     const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	int err;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_txgain_core(wl, t, core);
	b67_phy_read(wl, 0x0070);
	if (t->sw) {
		b67_phy_read(wl, 0x0640);
		b67_phy_read(wl, 0x0840);
	}
	b67_phy_ax_mod(wl, 0x0070, t->sw ? 0xe000 : 0, 0);
	b67_phy_read(wl, 0x0070);
	b67_phy_set(wl, 0x0678, 0x0004);
	b67_phy_set(wl, 0x0878, 0x0004);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0641, 0x7f28);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_tx_pulse(wl, core * B67_PHY_AX_CORE_STRIDE);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		__b67_radio_ax_txset(wl, t, core * B67_PHY_AX_CORE_STRIDE,
				     t->up, NULL);
	b67_phy_set(wl, 0x0070, 0xe000);
	b67_phy_clear(wl, 0x0678, 0x0004);
	b67_phy_clear(wl, 0x0878, 0x0004);
	b67_phy_read(wl, 0x0070);
	b67_phy_ax_rewrite(wl, 0x0678);
	b67_phy_ax_rewrite(wl, 0x0878);
	b67_phy_ax_rewrite(wl, 0x0080);
	if (t->sw) {
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	} else {
		fsleep(t->is_5g ? 22 : 27);
		b67_phy_ax_txgain_pmu(wl);
	}
	b67_phy_ax_rfseq_lead(wl, t->up, 0, 0, b67_phy_ax_sel(t, 0, 75, 0, 0));
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_txgain_rfseq(wl, t, core);
		if (err)
			return err;
	}
	if (t->sw) {
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_ax_rewrite(wl, 0x073e);
		if (!t->is_5g) {
			b67_phy_ax_rewrite(wl, 0x073e);
			b67_phy_clear(wl, 0x073e, 0x0080);
		}
	}

	return 0;
}

/*
 * The end of the clear of 0x073e, after core 0's three rewrites and its 0x0080
 * cleared: its 0x0400 cleared, the same to core 1's, both written 0 then
 */
static void b67_phy_ax_073e_clear(struct b67_wl *wl)
{
	b67_phy_clear(wl, 0x073e, 0x0400);
	b67_phy_ax_rewrite(wl, 0x093e);
	b67_phy_ax_rewrite(wl, 0x093e);
	b67_phy_ax_rewrite(wl, 0x093e);
	b67_phy_clear(wl, 0x093e, 0x0080);
	b67_phy_clear(wl, 0x093e, 0x0400);
	b67_phy_write(wl, 0x073e, 0x0000);
	b67_phy_write(wl, 0x093e, 0x0000);
	b67_phy_set(wl, 0x016b, 0x0020);
}

static void b67_phy_ax_tssi_0072(struct b67_wl *wl)
{
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, 0x0072, 0x0001);
	b67_phy_clear(wl, 0x0070, 0x8000);
	b67_phy_ax_rewrite(wl, 0x0072);
	b67_phy_set(wl, 0x0072, 0x4000);
	b67_phy_clear(wl, 0x0078, 0x4000);
	b67_phy_clear(wl, 0x0072, 0x0008);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_set(wl, 0x0077, 0x00c8);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_set(wl, 0x0079, 0x00c8);
	b67_phy_ax_rewrite(wl, 0x0079);
	b67_phy_set(wl, 0x0071, 0x00c8);
	b67_phy_ax_tbl_unlock(wl);
}

static void b67_phy_ax_tssi_start(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_gap gaps_2g[][2] = {
		{ { 10, 76 }, { } },
		{ { 20, 110 }, { } },
	};
	unsigned int core;

	b67_phy_ax_0725_clear(wl, 0xffff);
	b67_phy_ax_override_clear(wl, t->is_5g ? 27 : 0);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_reset_cca(wl);
	b67_phy_ax_tbl_unlock(wl);
	b67_radio_ax_0088_clear(wl, 0xffff, 0);
	b67_phy_clear(wl, 0x016b, 0x0020);
	__b67_phy_ax_1632_setup(wl, 0xffff, false, t->is_5g ? 0 : 66);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_radio_ax_0002_setup(wl, t, core, 0);
	b67_phy_ax_tssi_0072(wl);
	b67_phy_ax_carrier_search(wl, t, false, 0x0df4);
	b67_phy_set(wl, 0x07ce, 0x0080);
	b67_phy_set(wl, 0x09ce, 0x0080);
	b67_phy_read(wl, 0x05ab);
	b67_phy_set(wl, 0x05ab, 0x4000);
	b67_phy_set(wl, 0x05ab, 0x8000);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_ax_tx_pulse(wl, core * B67_PHY_AX_CORE_STRIDE);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		__b67_radio_ax_txset(wl, t, core * B67_PHY_AX_CORE_STRIDE, 0,
				     t->is_5g ? NULL : gaps_2g[core]);
	b67_phy_ax_rewrite(wl, 0x01a5);
	b67_phy_read(wl, 0x01aa);
	b67_phy_read(wl, 0x01a5);
	b67_phy_ax_rewrite(wl, 0x01aa);
	b67_phy_write(wl, 0x05ab, 0x0000);
	b67_phy_read(wl, B67_PHY_AX_RFSEQ_CORES);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_RFSEQ_CORES);
	b67_phy_ax_rewrite(wl, B67_PHY_AX_RFSEQ_CORES);
}

/* What the stock driver reads of each core's TSSI state; nothing uses it */
static void b67_phy_ax_tssi_peek(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t,
				 unsigned int core)
{
	static const u16 regs[] = {
		0x0747, 0x0732, 0x0733, 0x0734, 0x0722, 0x0727, 0x073c,
	};
	unsigned int c, i;

	b67_phy_ax_rewrite(wl, 0x040f);
	b67_phy_read(wl, 0x0394);
	b67_phy_read(wl, 0x0393);
	b67_phy_ax_tbl_lock(wl);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_axtab_peek_locked(wl, 0x32, 0x063 + 4 * c, 16, 1);
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			if (!t->is_5g && c == core && i == 2)
				fsleep(core ? 37 : 34);
			b67_phy_read(wl, regs[i] +
				     c * B67_PHY_AX_CORE_STRIDE);
		}
	}
}

/* The gate is held before this and not after. */
static void b67_phy_ax_tssi_prepare(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t,
				    unsigned int core)
{
	static const u16 regs[] = { 0x0088, 0x0094, 0x0093 };
	unsigned int c, i;
	u16 co;

	b67_phy_ax_1632_setup(wl, core ? 0xffff : 0, false);
	if (!t->is_5g && !core)
		fsleep(26);
	b67_phy_set(wl, 0x0072, 0x0004);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			if (!t->is_5g && !core && !c && i == 1)
				fsleep(39);
			b67_radio_read(wl, regs[i] +
				       c * B67_PHY_AX_CORE_STRIDE);
		}
	}
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		b67_radio_ax_0002_setup(wl, t, c, 0);
	__b67_phy_ax_reset_cca(wl, 0, !t->is_5g && core ? 23 : 0, 0,
			       !t->is_5g && core ? 43 : 0);
	b67_phy_ax_for_each_core(c, co) {
		b67_phy_write(wl, 0x0732 + co, 0x0000);
		b67_phy_write(wl, 0x0733 + co, 0x0000);
		b67_phy_write(wl, 0x0747 + co, 0x0000);
		if (t->is_5g && !core && !c)
			fsleep(22);
		b67_phy_ax_rewrite(wl, 0x0734 + co);
		b67_phy_set(wl, 0x0722 + co, 0x0001);
		b67_phy_set(wl, 0x0722 + co, 0x0008);
		b67_axtab_write_locked(wl, 0x32, 0x063 + 4 * c, 16, 0x0000);
		if (!t->is_5g && !core && !c)
			fsleep(58);
		b67_axtab_write_locked(wl, 0x32, 0x073 + 4 * c, 16, 0x0000);
	}
	b67_phy_ax_tbl_unlock(wl);
	fsleep(t->is_5g ? (core ? 108 : 107) : 112);
}

/*
 * Inference: plays a sample, and runs the RF sequencer for it. A sequence
 * that does not end in time is left as one that ended: the table lock
 * released, the sequencer's mode written.
 */
static int b67_phy_ax_tssi_play(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core)
{
	static const struct b67_phy_ax_gap gaps_tab32[] = { { 5, 52 }, { } };
	int err;

	b67_phy_read(wl, 0x0070);
	b67_phy_ax_mod(wl, 0x0070, core ? 0xe000 : 0x6000, 0);
	b67_phy_read(wl, 0x0070);
	b67_phy_set(wl, 0x0678, 0x0004);
	b67_phy_set(wl, 0x0878, 0x0004);
	if (!t->is_5g && !core)
		fsleep(92);
	b67_axtab_peek(wl, 0x32, 0x063, 16, 1);
	b67_axtab_peek(wl, 0x32, 0x067, 16, 1);
	__b67_phy_ax_tab32_write(wl, 0, 0,
				 !t->is_5g && core ? gaps_tab32 : NULL);
	if (!t->is_5g && !core)
		fsleep(33);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_read(wl, 0x0460);
	b67_phy_ax_mod(wl, 0x0460, core ? 0x0200 : 0x0002, 0x0202);
	if (!core)
		b67_phy_ax_rewrite(wl, 0x0460);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_rewrite(wl, 0x0471);
	b67_phy_write(wl, 0x0463, 0x0000);
	b67_phy_write(wl, 0x0461, 0xffff);
	b67_phy_write(wl, 0x0462, 0x003c);
	b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	b67_phy_read(wl, 0x0382);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, 0x0460, 0x0001);
	err = b67_phy_ax_poll(wl, B67_PHY_AX_RFSEQ_STATUS, 0,
			      core ? (t->is_5g ? 26 : 40) : 10);
	fsleep(t->is_5g ? (core ? 40 : 30) : (core ? 30 : 31));
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, 0x0200);
	fsleep(t->is_5g || core ? 102 : 104);

	return err;
}

static void b67_phy_ax_tssi_0725(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t,
				 unsigned int core)
{
	b67_phy_read(wl, 0x0739);
	b67_phy_write(wl, 0x0739, 0x0081);
	if (t->is_5g && core)
		fsleep(77);
	b67_phy_read(wl, 0x073a);
	b67_phy_write(wl, 0x073a, 0x0088);
	b67_phy_read(wl, 0x0725);
	if (!t->is_5g && core)
		fsleep(35);
	b67_phy_write(wl, 0x0725, 0x0204);
	b67_phy_read(wl, 0x0939);
	b67_phy_write(wl, 0x0939, 0x0081);
	b67_phy_read(wl, 0x093a);
	b67_phy_write(wl, 0x093a, 0x0088);
	b67_phy_read(wl, 0x0925);
	b67_phy_write(wl, 0x0925, 0x0204);
	b67_phy_write(wl, 0x0925, 0x0000);
	b67_phy_write(wl, 0x093a, 0x0088);
	b67_phy_write(wl, 0x0939, 0x0001);
	b67_phy_write(wl, 0x0725, 0x0000);
	b67_phy_write(wl, 0x073a, 0x0088);
	b67_phy_write(wl, 0x0739, 0x0001);
}

/* Inference: eight measurements, through PHY 0x393 to 0x395 */
static void b67_phy_ax_tssi_measure(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t,
				    unsigned int core)
{
	/* By core and band; the wait of step 6 is one the hardware needs. */
	static const struct b67_phy_ax_gap gaps[2][2][10] = {
		{
			{ { 6, 54 }, { 10, 32 }, { 15, 54 }, { 24, 54 },
			  { 33, 56 }, { 42, 54 }, { 51, 98 }, { 60, 54 },
			  { 69, 127 }, { } },
			{ { 6, 54 }, { 15, 54 }, { 24, 54 }, { 33, 54 },
			  { 42, 54 }, { 51, 54 }, { 60, 54 }, { 69, 54 },
			  { } },
		}, {
			{ { 6, 61 }, { 15, 55 }, { 24, 77 }, { 33, 54 },
			  { 42, 54 }, { 51, 56 }, { 60, 55 }, { 69, 54 },
			  { } },
			{ { 6, 55 }, { 15, 92 }, { 24, 54 }, { 33, 54 },
			  { 42, 54 }, { 51, 55 }, { 54, 58 }, { 60, 54 },
			  { 69, 54 }, { } },
		},
	};
	const struct b67_phy_ax_gap *gap = gaps[core][t->is_5g];
	u16 co = core * B67_PHY_AX_CORE_STRIDE;
	unsigned int i;

	for (i = 0; i < 8 * 9; i += 9) {
		gap = b67_phy_ax_gap_at(gap, i);
		b67_phy_read(wl, 0x0395);
		gap = b67_phy_ax_gap_at(gap, i + 1);
		b67_phy_set(wl, 0x0395, 0x0004);
		b67_phy_read(wl, 0x0393);
		b67_phy_write(wl, 0x0394, 0x0110 + core);
		b67_phy_write(wl, 0x0393, 0x8000);
		b67_phy_set(wl, 0x06b4 + co, 0x0001);
		gap = b67_phy_ax_gap_at(gap, i + 6);
		b67_phy_clear(wl, 0x06b4 + co, 0x0001);
		b67_phy_read(wl, 0x0648 + co);
		b67_phy_clear(wl, 0x0395, 0x0004);
	}
}

static int b67_phy_ax_tssi_stop(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core)
{
	static const struct b67_phy_ax_gap gaps_5g[] = { { 7, 36 }, { } };
	static const struct b67_phy_ax_gap gaps_2g[] = { { 1, 100 }, { } };
	int err;

	b67_read16(wl, 0xade);
	b67_phy_read(wl, 0x0464);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, 0x0460, 0x0002);
	b67_phy_ax_tbl_unlock(wl);
	__b67_phy_ax_tab32_write(wl, 0, 0, !core ? NULL :
				 t->is_5g ? gaps_5g : gaps_2g);
	err = b67_phy_ax_poll(wl, 0x0464, 0, t->is_5g && core ? 7 : 3);
	if (err)
		return err;
	b67_phy_ax_tbl_lock(wl);
	b67_phy_clear(wl, 0x0460, 0x0200);
	if (t->is_5g && core)
		fsleep(24);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_reset_cca(wl);
	if (!t->is_5g && core)
		fsleep(63);

	return 0;
}

static void b67_phy_ax_tssi_txset(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t,
				  unsigned int core)
{
	/* By the core that the measurement was of, the band and the core */
	static const struct b67_phy_ax_gap gaps[2][2][2][3] = {
		{
			{ { { 16, 38 }, { } }, { { 22, 31 }, { } } },
			{ { { } }, { { 1, 22 }, { } } },
		}, {
			{ { { 13, 54 }, { } }, { { 13, 26 }, { } } },
			{ { { 7, 38 }, { 8, 25 }, { } }, { { 6, 54 }, { } } },
		},
	};
	unsigned int c;

	__b67_phy_ax_tx_pulse(wl, 0, 0, 0, t->is_5g || core ? 0 : 21,
			      t->is_5g || core ? 0 : 41);
	b67_phy_ax_tx_pulse(wl, B67_PHY_AX_CORE_STRIDE);
	for (c = 0; c < B67_PHY_AX_CORES; c++)
		__b67_radio_ax_txset(wl, t, c * B67_PHY_AX_CORE_STRIDE, 0,
				     gaps[core][t->is_5g][c]);
}

static void b67_phy_ax_tssi_restore(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t,
				    unsigned int core)
{
	u16 tab32 = b67_phy_ax_tab32(t);
	unsigned int c;
	u16 co;

	b67_phy_set(wl, 0x0070, 0xe000);
	if (core) {
		b67_phy_ax_mod(wl, 0x0644, 0x0012,
			       t->bw ? 0x0032 : t->cs->data->phy_0644);
		b67_phy_ax_mod(wl, 0x0844, 0x0012,
			       t->bw ? 0x0032 : t->cs->data->phy_0844);
	}
	b67_phy_clear(wl, 0x0678, 0x0004);
	if (t->is_5g && core)
		fsleep(32);
	b67_phy_clear(wl, 0x0878, 0x0004);
	b67_phy_read(wl, 0x0070);
	b67_phy_ax_rewrite(wl, 0x0678);
	b67_phy_ax_rewrite(wl, 0x0878);
	b67_phy_ax_1632_setup(wl, 0xffff, true);
	b67_phy_ax_for_each_core(c, co) {
		b67_radio_write(wl, 0x0088 + co, 0x0078);
		b67_radio_write(wl, 0x0094 + co,
				b67_phy_ax_bw(t, t->is_5g ? 0x3014 : 0x2814,
					      0x1814, 0x1014));
		b67_radio_write(wl, 0x0093 + co,
				b67_phy_ax_bw(t, 0x6014, 0x3014, 0x2014));
	}
	b67_phy_ax_rewrite(wl, 0x0072);
	__b67_phy_ax_reset_cca(wl, !t->is_5g && !core ? 39 : 0, 0, 0, 0);
	b67_phy_ax_for_each_core(c, co) {
		b67_phy_write(wl, 0x0732 + co, 0x0000);
		b67_phy_write(wl, 0x0733 + co, 0x0000);
		b67_phy_write(wl, 0x0747 + co, 0xc67f);
		b67_phy_write(wl, 0x0722 + co, 0x0000);
		b67_phy_write(wl, 0x0734 + co, 0x0000);
		b67_phy_write(wl, 0x0727 + co, 0x0000);
		b67_phy_write(wl, 0x073c + co, 0x0000);
		b67_phy_ax_tbl_lock(wl);
		if (!t->is_5g && core && c)
			fsleep(102);
		b67_axtab_write_locked(wl, 0x32, 0x063 + 4 * c, 16, tab32);
		b67_axtab_write_locked(wl, 0x32, 0x073 + 4 * c, 16, tab32);
		b67_phy_ax_tbl_unlock(wl);
	}
	b67_phy_ax_tbl_lock(wl);
	b67_phy_write(wl, 0x0394, 0x000b);
	b67_phy_write(wl, 0x0393, 0x0000);
	b67_phy_ax_rewrite(wl, 0x040f);
	b67_phy_ax_tbl_unlock(wl);
	co = core * B67_PHY_AX_CORE_STRIDE;
	b67_phy_read(wl, 0x0645 + co);
	b67_phy_read(wl, 0x064c + co);
	b67_phy_read(wl, 0x06b6 + co);
}

/* Inference: what the transmit power detector of the core reads */
static int b67_phy_ax_tssi_core(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int core)
{
	int err;

	b67_phy_read(wl, 0x040f);
	b67_phy_ax_tssi_peek(wl, t, core);
	b67_phy_ax_tssi_prepare(wl, t, core);
	err = b67_phy_ax_tssi_play(wl, t, core);
	if (err)
		return err;
	b67_phy_ax_tssi_0725(wl, t, core);
	fsleep(core ? 103 : 104);
	b67_phy_ax_tssi_measure(wl, t, core);
	err = b67_phy_ax_tssi_stop(wl, t, core);
	if (err)
		return err;
	b67_phy_ax_tssi_txset(wl, t, core);
	b67_phy_ax_tssi_restore(wl, t, core);

	return 0;
}

static int b67_phy_ax_tssi_end(struct b67_wl *wl,
			       const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	u16 co;
	int err;

	b67_phy_write(wl, B67_PHY_AX_RFSEQ_CORES, 0x3333);
	b67_phy_clear(wl, 0x01a5, 0x0001);
	b67_phy_write(wl, 0x01aa, 0x0000);
	b67_phy_clear(wl, 0x07ce, 0x0080);
	b67_phy_clear(wl, 0x09ce, 0x0080);
	__b67_phy_ax_carrier_search(wl, t, true, t->is_5g ? 0x0df6 : 0x0df7,
				    t->is_5g ? 38 : 0);
	if (!t->is_5g)
		fsleep(63);
	b67_radio_clear(wl, 0x0088, 0x0078);
	b67_radio_clear(wl, 0x0288, 0x0078);
	b67_phy_ax_1632_setup(wl, 0, true);
	b67_phy_ax_rfseq_lead(wl, 0, 0x0200, t->is_5g ? 0 : 28, 0);
	b67_phy_ax_for_each_core(core, co) {
		b67_radio_ax_txseq_begin(wl, co);
		if (t->is_5g && !core)
			fsleep(80);
		if (t->is_5g && !core)
			err = __b67_phy_ax_rfseq(wl, 0x0001, 40, 42, 0, 0, 29,
						 true);
		else
			err = __b67_phy_ax_rfseq(wl, 0x0001, 10, 30,
						 t->is_5g || core ? 0 : 27, 0,
						 0, true);
		if (err)
			return err;
		if (!t->is_5g && !core)
			fsleep(37);
		if (t->is_5g)
			err = __b67_phy_ax_rfseq(wl, 0x0002, 3, 0,
						 core ? 0 : 62, 0,
						 core ? 34 : 0, true);
		else
			err = __b67_phy_ax_rfseq(wl, 0x0002, 3, 0, 0,
						 core ? 88 : 0, 0, true);
		if (err)
			return err;
		b67_radio_ax_txseq_end(wl, co, 0);
	}

	return 0;
}

/* A13 */
static int b67_phy_ax_tssi(struct b67_wl *wl,
			   const struct b67_phy_ax_tune *t)
{
	unsigned int core;
	int err;

	if (!t->sw) {
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_ax_rewrite(wl, 0x073e);
	}
	if (t->is_5g || !t->sw) {
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_clear(wl, 0x073e, 0x0080);
	}
	b67_phy_ax_073e_clear(wl);
	b67_phy_ax_override_set(wl, 0, b67_phy_ax_sel(t, 0, 129, 0, 0));
	b67_phy_ax_reset_cca(wl);
	b67_phy_ax_carrier_search(wl, t, true, t->is_5g ? 0x0df6 : 0x0df7);
	if (t->sw) {
		fsleep(t->is_5g ? 93 : 92);
		return 0;
	}

	b67_phy_ax_tssi_start(wl, t);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		err = b67_phy_ax_tssi_core(wl, t, core);
		if (err)
			return err;
	}

	return b67_phy_ax_tssi_end(wl, t);
}

/*
 * The rates, 1 Mbps first: where their entry is in the direct map of the
 * CCK or of the OFDM rates, and the entry
 */
static const struct {
	u16 map;
	u16 entry;
} b67_phy_ax_rates[] = {
	{ 0x0214, 0x0610 }, { 0x0208, 0x0632 }, { 0x020e, 0x0654 },
	{ 0x01d6, 0x0510 }, { 0x01de, 0x0530 }, { 0x021c, 0x0676 },
	{ 0x01d4, 0x0550 }, { 0x01dc, 0x0570 }, { 0x01d2, 0x0590 },
	{ 0x01da, 0x05b0 }, { 0x01d0, 0x05d0 }, { 0x01d8, 0x05f0 },
};

static bool b67_phy_ax_rate_is_cck(unsigned int rate)
{
	return b67_phy_ax_rates[rate].map >= B67_SHM_SH_CCKDIRECT;
}

/*
 * Unknown: the word of each OFDM rate that b67_phy_ax_shm_rates() sets at 80
 * MHz. Stock writes there what it has read.
 */
static void b67_phy_ax_shm_rates_clear(struct b67_wl *wl,
				       const struct b67_phy_ax_tune *t,
				       unsigned int us)
{
	unsigned int i;
	u16 value;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_rates); i++) {
		if (b67_phy_ax_rate_is_cck(i))
			continue;
		b67_shm_read16(wl, B67_SHM_SHARED, b67_phy_ax_rates[i].map);
		if (i == 7)
			b67_phy_ax_pause(us);
		value = b67_shm_read16(wl, B67_SHM_SHARED,
				       b67_phy_ax_rates[i].entry + 6);
		b67_shm_write16(wl, B67_SHM_SHARED,
				b67_phy_ax_rates[i].entry + 6,
				t->bw == 2 ? value : 0);
	}
}

/*
 * What a chanspec has instead at one TX core, or NULL. Where that is not
 * captured, and under a setting, those of both cores are taken: the rule at
 * one core is not known (mac/tx.md 11.1.9 Q10), and with them the power is
 * not more than at one core under "auto" (at 36/20 they are 1.5 dB less to
 * MCS 9).
 */
static const struct b67_phy_ax_onedata *
b67_phy_ax_one(const struct b67_phy_ax_chanspec *cs, u8 cores, bool limited)
{
	return hweight8(cores) == 1 && !limited ? cs->one : NULL;
}

/*
 * The power of control responses at a bandwidth, in the units of the TX
 * records. At one core, of the OFDM rates: at 36/20 0, of 48 and 54 Mbps too
 * (phy/chains.md 2); at 149/80 those of 80 MHz alone differ (6.1).
 */
static u16 b67_phy_ax_rate_power(const struct b67_phy_ax_chanspec *cs,
				 const struct b67_phy_ax_onedata *one,
				 bool is_5g, unsigned int bw, unsigned int rate)
{
	if (b67_phy_ax_rate_is_cck(rate))
		return is_5g ? 0x007e : 0x0008;
	if (one)
		return rate < 10 ? one->shm_0512[bw] : one->shm_05d2[bw];
	if (bw)
		return rate < 10 ? cs->wide->shm_0512[bw - 1] :
				   cs->wide->shm_05d2[bw - 1];
	return rate < 10 ? cs->data->shm_0512 : cs->data->shm_05d2;
}

/* What a setting makes of a chanspec's tables, in 0.25 dBm */
struct b67_phy_ax_power {
	bool limited;	/* Else the tables of the init or switch stay */
	int base;	/* The target of the init or switch */
	int setting;	/* Below it */
	int target;
};

/*
 * A byte of the per-rate power, in 0.25 dB below the target, at the setting.
 * The rate has the least of its power at the channel set (the target less
 * the byte), of the setting and of the target less its backoff (mac/tx.md
 * 11.1.3 rules 2 to 4 as corrected, 34 states at four chanspecs). A byte of
 * no power at the channel set stays.
 */
static u8 b67_phy_ax_power_byte(const struct b67_phy_ax_power *p, u8 byte,
				int backoff)
{
	if (!p->limited || byte >= p->base)
		return byte;
	return max(max(byte - (p->base - p->target), backoff),
		   p->target - p->setting);
}

/* The PSM-X words and the beacon's word: two bytes of the rule */
static u16 b67_phy_ax_power_word(const struct b67_phy_ax_power *p, u16 word)
{
	return b67_phy_ax_power_byte(p, word >> 8, 0) << 8 |
	       b67_phy_ax_power_byte(p, word & 0xff, 0);
}

/*
 * A control response's word: the rule on its low byte, of the channel set's
 * word of the bandwidth (rule 5; at 80 MHz that of the first group of the
 * bandwidth, 11.1.9 Q3). CCK's too at 2.4 GHz (Q4); at 5 GHz its byte is
 * above every target, and stays.
 */
static u16 b67_phy_ax_power_response(const struct b67_phy_ax_power *p,
				     const struct b67_phy_ax_chanspec *cs,
				     const struct b67_phy_ax_onedata *one,
				     bool is_5g, unsigned int bw,
				     unsigned int rate)
{
	u16 word = b67_phy_ax_rate_power(cs, one, is_5g, bw, rate);

	return (word & 0xff00) | b67_phy_ax_power_byte(p, word & 0xff, 0);
}

/*
 * A word of SHM 0x2958..: each byte less the target's drop, but at least 0,
 * at both bands: words 16 to 29 and those of the slots of words 42 to 53
 * (mac/tx.md 11.1.3 rule 5 as corrected, 11.1.9 Q4).
 */
static u16 b67_phy_ax_power_2958(const struct b67_phy_ax_power *p, u16 word)
{
	int drop = p->base - p->target;
	unsigned int i;
	u16 v = 0;

	if (!p->limited)
		return word;
	for (i = 0; i < 16; i += 8)
		v |= max((word >> i & 0xff) - drop, 0) << i;
	return v;
}

/* No setting: the tables of the init or switch */
static const struct b67_phy_ax_power b67_phy_ax_power_none;

/*
 * The words of the control responses of each rate, of each bandwidth, at @p.
 * The init and a switch read each rate's map word first (@read).
 */
static void __b67_phy_ax_shm_rates(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   const struct b67_phy_ax_power *p, bool read)
{
	const struct b67_phy_ax_onedata *one =
		b67_phy_ax_one(t->cs, wl->ax.txchain, p->limited);
	unsigned int bw, i;

	for (i = 0; i < ARRAY_SIZE(b67_phy_ax_rates); i++) {
		if (read)
			b67_shm_read16(wl, B67_SHM_SHARED,
				       b67_phy_ax_rates[i].map);
		for (bw = 0; bw <= t->bw; bw++)
			b67_shm_write16(wl, B67_SHM_SHARED,
					b67_phy_ax_rates[i].entry + 2 + 2 * bw,
					b67_phy_ax_power_response(p, t->cs, one,
								  t->is_5g, bw,
								  i));
	}
}

static void b67_phy_ax_shm_rates(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	__b67_phy_ax_shm_rates(wl, t, &b67_phy_ax_power_none, true);
}

/* That of the beacon, at @p: CCK's byte at 2.4 GHz (mac/tx.md 11.1.9 Q4) */
static void b67_phy_ax_shm_0190(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				const struct b67_phy_ax_power *p)
{
	const struct b67_phy_ax_onedata *one =
		b67_phy_ax_one(t->cs, wl->ax.txchain, p->limited);

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0190,
			b67_phy_ax_power_word(p, one ? one->shm_0190 :
						       t->cs->data->shm_0190));
}

/*
 * SHM 0x0D0: the TX cores' mask, of the beacons at least
 * (phy/chains.md 2 and 4)
 */
void b67_shm_txcores(struct b67_wl *wl)
{
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0D0,
			wl->ax.txchain);
}

/*
 * The beacons' PHY control word and power offset, each in two words, between
 * two writes of the TX cores' mask: at a channel switch, and as the AP's
 * beacons are set up. Both writes of the mask, of one value, are the stock
 * driver's at a switch.
 */
void b67_beacon_phyctl(struct b67_wl *wl, u16 phyctl, u16 subband)
{
	b67_shm_txcores(wl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC, phyctl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL2, phyctl);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPWROFF_AC, subband);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPWROFF2, subband);
	b67_shm_txcores(wl);
}

/*
 * The TX cores' mask in three words of which the use is not known
 * (phy/chains.md 2 and 4)
 */
static void b67_phy_ax_shm_0394(struct b67_wl *wl)
{
	u8 cores = wl->ax.txchain;

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0394, cores);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0396, cores);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x039c, cores);
}

/* Unknown, at @p */
static void __b67_phy_ax_shm_2958(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t,
				  const struct b67_phy_ax_power *p,
				  unsigned int us,
				  const struct b67_phy_ax_gap *gaps)
{
	const struct b67_phy_ax_widedata *w = t->cs->wide;
	const u16 *data = w ? w->shm_2958 : t->cs->data->shm_2958;
	unsigned int i;

	b67_shm_write16(wl, B67_SHM_SHARED, 0x0186, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0186, 0x0000);
	b67_phy_ax_pause(us);
	for (i = 0; i < ARRAY_SIZE(t->cs->data->shm_2958) + 4 * t->bw; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x2958 + 2 * i,
				b67_phy_ax_power_2958(p, data[i]));
	}
}

/* The init and a switch read SHM 0x186 first */
static void b67_phy_ax_shm_2958(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t,
				unsigned int us,
				const struct b67_phy_ax_gap *gaps)
{
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0186);
	__b67_phy_ax_shm_2958(wl, t, &b67_phy_ax_power_none, us, gaps);
}

/*
 * The MAC, shared memory, chip common and PMU part of the init. The stock
 * driver makes it between the two parts of the PHY's.
 */
static void b67_phy_ax_mac_regs(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	static const u8 pmu_res[] = {
		0x0a, 0x00, 0x01, 0x02, 0x03, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x00, 0x01, 0x02, 0x03, 0x05, 0x07,
		0x08, 0x00, 0x01, 0x02, 0x07, 0x00,
	};
	static const struct b67_phy_ax_gap gaps_01c0_5g[] = {
		{ 8, 30 }, { },
	};
	static const struct b67_phy_ax_gap gaps_01c0_2g[] = {
		{ 4, 26 }, { 10, 38 }, { },
	};
	static const struct b67_phy_ax_gap gaps_0200_5g[] = {
		{ 14, 21 }, { },
	};
	struct bcmn_drv_cc *cc = &wl->core->bus->drv_cc;

	b67_shm_read16(wl, B67_SHM_SHARED, 0x0092);
	if (t->is_5g)
		fsleep(28);
	b67_shm_write16(wl, B67_SHM_SCRATCH, 0x0003, 0x000f);
	b67_shm_write16(wl, B67_SHM_SCRATCH, 0x0004, 0x03ff);
	b67_set_slot_time(wl, t->is_5g ? 9 : 20);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PHYTYPE, 0x000b);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_PHYVER, 0x0033);
	b67_phy_ax_shm_rates_clear(wl, t, t->is_5g ? 0 : 32);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_SPUWKUP, 0x0400);
	if (t->is_5g)
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5, 0x0088);
	bcmn_pmu_write32(cc, 0x688, 0x1d000000);
	b67_phy_ax_pmu_peek_res(cc, pmu_res, ARRAY_SIZE(pmu_res));
	bcmn_pmu_write32(cc, 0x68c, 0x000007ef);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x002e);
	__b67_phy_ax_shm_peek(wl, B67_SHM_SH_OFDMDIRECT, 16,
			      t->is_5g ? gaps_01c0_5g : gaps_01c0_2g);
	__b67_phy_ax_shm_peek(wl, B67_SHM_SH_CCKDIRECT, 16,
			      t->is_5g ? gaps_0200_5g : NULL);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_BCN_LI, 0x0000);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_NOSLPZNATDTIM);
	fsleep(t->is_5g ? 58 : 84);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF1, 0x0100);
	if (t->is_5g)
		fsleep(22);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MAXRXFRMLEN, 0x06f8);
	b67_write16(wl, 0x41c, 0x06f8);
	fsleep(t->is_5g ? 67 : 64);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0082, 0x2ee0);
	fsleep(t->is_5g ? 40 : 39);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_ACKCTSPHYCTL, 0x1f37);
	fsleep(t->is_5g ? 56 : 24);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0092);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x1b62);
	if (!t->is_5g)
		fsleep(105);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0036, 0x00000004);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0037, 0x00000001);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0038, 0x00000002);
	b67_read16(wl, 0x884);
	b67_maskset16(wl, 0x884, (u16)~0x0002, 0x0002);
	b67_phy_ax_cc_mod(cc, BCMN_CC_GPIOOUTEN, ~0x00000001, 0);
	b67_phy_ax_cc_mod(cc, BCMN_CC_GPIOPULLUP, ~0, 0);
	b67_phy_ax_cc_mod(cc, BCMN_CC_GPIOPULLDOWN, ~0, 0);
	b67_phy_ax_cc_mod(cc, BCMN_CC_GPIOCTL, ~0x00000007, 0x00000007);
	fsleep(t->is_5g ? 77 : 29);
}

static void b67_phy_ax_mac_clear(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_gap gaps_1758_5g[] = {
		{ 25, 29 }, { 61, 26 }, { 137, 30 }, { 201, 28 }, { 253, 35 },
		{ },
	};
	static const struct b67_phy_ax_gap gaps_1758_2g[] = {
		{ 47, 27 }, { 101, 22 }, { 108, 21 }, { 128, 21 }, { 208, 25 },
		{ },
	};
	static const struct b67_phy_ax_gap gaps_rcmta_5g[] = {
		{ 29, 26 }, { 67, 48 }, { 109, 90 }, { 119, 41 }, { 120, 58 },
		{ 187, 70 }, { 217, 64 }, { 260, 40 }, { 331, 32 }, { 374, 78 },
		{ 402, 68 }, { 461, 33 }, { 506, 26 }, { 549, 27 }, { 600, 30 },
		{ 632, 103 }, { 692, 90 }, { 721, 31 }, { 755, 26 },
		{ 803, 108 }, { 836, 31 }, { 886, 35 }, { 923, 71 },
		{ 966, 39 }, { 968, 46 }, { 994, 89 }, { },
	};
	static const struct b67_phy_ax_gap gaps_rcmta_2g[] = {
		{ 5, 34 }, { 41, 86 }, { 139, 26 }, { },
	};
	static const struct b67_phy_ax_gap gaps_746_5g[] = {
		{ 1, 33 }, { 5, 37 }, { 29, 29 }, { },
	};
	static const struct b67_phy_ax_gap gaps_746_2g[] = { { 1, 53 }, { } };

	b67_shm_read16(wl, B67_SHM_SHARED, 0x0030);
	b67_shm_read16(wl, B67_SHM_SHARED, 0x0034);
	b67_phy_ax_obj_zero(wl, 0x30c, 0x000, 0x400);
	fsleep(t->is_5g ? 1575 : 1855);
	__b67_phy_ax_shm_zero(wl, 0x1758, 260,
			      t->is_5g ? gaps_1758_5g : gaps_1758_2g);
	b67_phy_ax_rcmta_clear(wl, 0x000, 256,
			       t->is_5g ? gaps_rcmta_5g : gaps_rcmta_2g);
	b67_phy_ax_d11_peek(wl, 0x746, 32,
			    t->is_5g ? gaps_746_5g : gaps_746_2g);
	fsleep(t->is_5g ? 41 : 42);
}

static void b67_phy_ax_shm_peek_1440(struct b67_wl *wl,
				     const struct b67_phy_ax_tune *t)
{
	/* Read as +2, 0, +2 each */
	static const u16 counters[] = {
		0x1440, 0x1444, 0x1448, 0x144c, 0x1450, 0x1454, 0x1458, 0x145c,
		0x1460, 0x1464, 0x1468, 0x146c, 0x14e8, 0x14ec, 0x14f0,
	};
	static const u16 words[] = {
		0x14ce, 0x14d0, 0x14d2, 0x015a, 0x14ca,
	};
	static const u16 words_2[] = {
		0x00e0, 0x0110, 0x010e, 0x0158, 0x010c, 0x015e, 0x010a,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(counters); i++) {
		if (counters[i] == 0x1464)
			b67_read16(wl, B67_MMIO_IFSSLOT);
		if (counters[i] == 0x1468)
			b67_shm_read16(wl, B67_SHM_SHARED, 0x1506);
		b67_shm_read16(wl, B67_SHM_SHARED, counters[i] + 2);
		if (t->is_5g && counters[i] == 0x1468)
			fsleep(59);
		b67_shm_read16(wl, B67_SHM_SHARED, counters[i]);
		if (t->is_5g && counters[i] == 0x1444)
			fsleep(31);
		b67_shm_read16(wl, B67_SHM_SHARED, counters[i] + 2);
	}
	for (i = 0; i < ARRAY_SIZE(words); i++)
		b67_shm_read16(wl, B67_SHM_SHARED, words[i]);
	b67_read32(wl, B67_MMIO_REV3PLUS_TSF_LOW);
	b67_read32(wl, B67_MMIO_REV3PLUS_TSF_HIGH);
	for (i = 0; i < ARRAY_SIZE(words_2); i++)
		b67_shm_read16(wl, B67_SHM_SHARED, words_2[i]);
}

/*
 * SHM 0x398 and 0x39a at the PHY init, of the TX cores (phy/chains.md 8.3.5,
 * 8.3.9, 8.3.10): 0x398 has the cores of one stream in its low byte and those
 * of two streams in its high byte, 0303, 0002 and 0001 at the TX cores 3, 2
 * and 1 [M; the bytes' meaning I, strong]; 0x39a is 0303 at every core and 0
 * at one [M], of a meaning not known. Neither follows the RX cores [M].
 */
static void b67_phy_ax_shm_0398(struct b67_wl *wl)
{
	u8 cores = wl->ax.txchain;
	u16 nsts = cores;

	if (hweight8(cores) >= 2)
		nsts |= cores << 8;
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0398, nsts);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x039a,
			cores == B67_PHY_AX_CORE_MASK ? nsts : 0);
}

static void b67_phy_ax_shm_0018(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_shm list_0018[] = {
		{ 0x0018, 0x0001 }, { 0x0018, 0x0003 }, { 0x0060, 0x00c8 },
		{ 0x0062, 0x0001 }, { 0x0064, 0x0001 }, { 0x0066, 0x0002 },
		{ 0x0068, 0x0004 }, { 0x006a, 0x0010 }, { 0x006c, 0x0000 },
		{ 0x006e, 0x0000 }, { 0x0070, 0x0014 }, { 0x0072, 0x0002 },
		{ 0x0074, 0x0000 }, { 0x0076, 0x0000 }, { 0x0078, 0x0000 },
		{ 0x007a, 0x0000 }, { 0x007c, 0x0000 },
	};
	static const struct b67_phy_ax_shm list_0454[] = {
		{ 0x0454, 0xc219 }, { 0x0452, 0xc419 }, { 0x0450, 0x0000 },
	};

	b67_shm_write16(wl, B67_SHM_SHARED, 0x044a, 0x0c35);
	b67_phy_ax_shmx_upload(wl, list_0018, ARRAY_SIZE(list_0018), NULL);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0058, 0x0000ffff);
	b67_shm_write32(wl, B67_SHM_SCRATCH, 0x0063, 0x00000005);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x044e, 0x0001);
	b67_phy_ax_shm_0398(wl);
	b67_phy_ax_shm_upload(wl, list_0454, ARRAY_SIZE(list_0454));
	b67_phy_ax_shm_peek_1440(wl, t);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x018a, 0xffce);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x018c, 0xffba);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0026, 0xffff);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x004e, 0xffff);
}

static void b67_phy_ax_d11_0878(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	unsigned int i;

	if (t->is_5g)
		fsleep(88);
	for (i = 0; i < 4; i++) {
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
		b67_write16(wl, 0x878, 0x0040);
		if (!i)
			fsleep(t->is_5g ? 22 : 21);
		b67_write16(wl, 0x878, 0x002a);
		b67_write16(wl, 0x878, 0x0040);
		b67_write16(wl, 0x878, 0x002a);
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	}
}

static int b67_phy_ax_power_tune(struct b67_phy_ax_tune *t, u16 chanspec);

/*
 * Words of `wl umsched`'s and `msched murts`'s, with the knobs of the file ul
 * (b67_ul_word())
 */
static void b67_phy_ax_ul_write(struct b67_wl *wl, u16 addr, u16 val)
{
	b67_shmx_write16(wl, addr, b67_ul_word(wl, addr, val));
}

static void b67_phy_ax_ul_upload(struct b67_wl *wl,
				 const struct b67_phy_ax_shm *list,
				 unsigned int n,
				 const struct b67_phy_ax_gap *gaps)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		gaps = b67_phy_ax_gap_at(gaps, i);
		b67_phy_ax_ul_write(wl, list[i].offset, list[i].value);
	}
}

/*
 * PSM-X's umsched block (ofdma-ul.md 9.1, 9.2 step 3 [M]): its 54 words in
 * stock's order, with @list, the users' h13 (9.2.1), at 0x17f6 to 0x1834.
 * Stock writes the same values at its up and at each event of UL OFDMA, with
 * or without it on; only the list changes. What the words do is inferred from
 * `wl umsched` (9.1 [I]), or not known (U-15). With @t, the up's, with its
 * reads and pauses; without, an event's.
 */
static void __b67_phy_ax_umsched(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t,
				 u16 chanspec, const u16 *list)
{
	static const struct b67_phy_ax_shm list_1778[] = {
		{ 0x1778, 0x0024 }, { 0x177a, 0x0003 }, { 0x177c, 0xffff },
		{ 0x177e, 0x1504 }, { 0x1780, 0x0005 }, { 0x1782, 0x0002 },
		{ 0x1784, 0x0005 }, { 0x1786, 0xffff }, { 0x1788, 0x0064 },
		{ 0x178a, 0x0000 }, { 0x178c, 0x0000 }, { 0x178e, 0x0003 },
		{ 0x1790, 0x001e }, { 0x1792, 0x0000 }, { 0x1794, 0x0000 },
		{ 0x1796, 0x0000 },
	};
	static const struct b67_phy_ax_gap gaps_5g[] = { { 6, 30 }, { } };
	bool up_5g = t && t->is_5g;
	unsigned int i;

	if (t) {
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	}
	b67_phy_ax_ul_upload(wl, list_1778, ARRAY_SIZE(list_1778),
			     up_5g ? gaps_5g : NULL);
	for (i = 0; i < B67_UL_LIST; i++) {
		if (up_5g && i == 9)
			fsleep(34);
		b67_shmx_write16(wl, B67_SHM_SH_X_UL_LIST + 2 * i, list[i]);
	}
	b67_phy_ax_ul_write(wl, 0x17aa, B67_UL_UNK_17AA);
	b67_shmx_write16(wl, 0x17b4, chanspec);
	b67_phy_ax_ul_write(wl, 0x17b0, 0x0002);
	b67_phy_ax_ul_write(wl, 0x18b0, 0x0003);
	if (up_5g)
		fsleep(49);
	b67_shmx_write16(wl, 0x0020, 0x0020);
	b67_phy_ax_ul_write(wl, 0x0108, 0x0206);
	if (t)
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
}

/* At the up the list is empty (ofdma-ul.md 9.2.1 [M]: S4b's up) */
static void b67_phy_ax_shmx_1778(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	static const u16 none[B67_UL_LIST];

	__b67_phy_ax_umsched(wl, t, t->cs->chanspec, none);
}

/*
 * Half of an event of UL OFDMA (ofdma-ul.md 9.2 steps 2 to 4 [M]): PSM-X
 * suspended, which is tx.md 11.1.1 step 6 with the poll of D11 0x1c0, the
 * block with the users' @list, then PSM-X enabled and its suspend's bit
 * cleared. With the mutex held and the MAC running on @chanspec.
 */
int b67_phy_ax_umsched(struct b67_wl *wl, u16 chanspec, const u16 *list)
{
	struct b67_phy_ax_tune t;
	unsigned int n;
	int err;

	err = b67_phy_ax_power_tune(&t, chanspec);
	if (err)
		return err;
	/*
	 * Polled as b67_phy_ax_psmx_suspend() polls at the power's setting at
	 * 5 GHz: stock's bit came 1.5-30 us after the write (tx.md 11.1.9 Q1
	 * [M]), the event's was not timed. Not with __b67_phy_ax_poll(),
	 * whose error reads the PHY: here the MAC runs, whose microcode has
	 * the PHY's registers.
	 */
	b67_phy_ax_psmx_mod(wl, &t, 0);
	err = -ETIMEDOUT;
	for (n = 0; n < B67_PHY_AX_POLL_LIMIT; n++) {
		if (b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON) &
		    B67_IRQ_MAC_SUSPENDED) {
			err = 0;
			break;
		}
		fsleep(11);
	}
	if (err)
		dev_err(&wl->core->dev, "PSM-X not suspended after %u reads: its maccontrol 0x%08x\n",
			B67_PHY_AX_POLL_LIMIT,
			b67_read32(wl, B67_MMIO_PSMX_MACCTL));
	else
		__b67_phy_ax_umsched(wl, NULL, chanspec, list);
	b67_phy_ax_psmx_enable(wl, &t);
	return err;
}

/*
 * The second PSM and its shared memory. With ax_ulofdma, the two bits of UL
 * OFDMA that stock's up adds to two of its words, the only writes of its up
 * that differ (ofdma-ul.md 9.1, 14.11 [M], at both bands; what each does is
 * U-15).
 */
static void b67_phy_ax_psmx_init(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_shm list_14c0[] = {
		{ 0x14c0, 0x0001 }, { 0x0018, 0x0213 }, { 0x0018, 0x0313 },
		{ 0x1890, 0x0004 }, { 0x1892, 0x0004 }, { 0x1894, 0x0004 },
		{ 0x1896, 0x0004 }, { 0x1898, 0x0000 }, { 0x189a, 0x0004 },
		{ 0x189c, 0x0004 }, { 0x189e, 0x0000 }, { 0x18a0, 0x0002 },
		{ 0x18a2, 0x0002 },
	};
	static const struct b67_phy_ax_shm list_18a8[] = {
		{ 0x18a8, 0x0001 }, { 0x18aa, 0x0004 }, { 0x18ac, 0x0004 },
		{ 0x18ae, 0x0001 },
	};
	bool ul = b67_modparam_ax_ulofdma;

	b67_shmx_write16(wl, 0x0018, 0x0203);
	fsleep(t->is_5g ? 22 : 21);
	b67_shmx_read16(wl, 0x14c0);
	b67_phy_ax_shmx_upload(wl, list_14c0, ARRAY_SIZE(list_14c0), NULL);
	b67_shmx_read16(wl, 0x001c);
	b67_shmx_write16(wl, 0x001c, 0x0000);
	b67_shmx_read16(wl, 0x14c0);
	b67_shmx_write16(wl, 0x14c0, 0x0005);
	b67_shmx_read16(wl, 0x14c0);
	/* MU-RTS as stock's, murts 2 (mu-mimo.md 1.1 [M]) */
	b67_phy_ax_ul_write(wl, 0x14c0, 0x0045);
	b67_phy_ax_d11_0878(wl, t);
	b67_shmx_write16(wl, 0x0016, 0x0164 | (ul ? B67_UL_X_016_ON : 0));
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5,
			(t->is_5g ? 0x0088 : 0x0080) |
			(ul ? B67_UL_HOSTF5_ON : 0));
	b67_phy_ax_shmx_1778(wl, t);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x270c, 0x004c);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x270e, 0x01a2);
	b67_phy_ax_ul_upload(wl, list_18a8, ARRAY_SIZE(list_18a8), NULL);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x2098, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x209a, 0x0000);
	b67_shm_read32(wl, B67_SHM_RCMTA, 0x07e);
	b67_shm_read32(wl, B67_SHM_RCMTA, 0x07f);
	fsleep(23);
	b67_shm_read32(wl, B67_SHM_RCMTA, 0x07c);
	b67_shm_read32(wl, B67_SHM_RCMTA, 0x07d);
	b67_shm_write32(wl, B67_SHM_RCMTA, 0x07c, 0x00000000);
	b67_shm_write32(wl, B67_SHM_RCMTA, 0x07d, 0x00000000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0456, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0458, 0x0000);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x045a, 0x0000);
}

static void b67_phy_ax_mac_init(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_mac_regs(wl, t);
	b67_phy_ax_mac_clear(wl, t);
	b67_phy_ax_shm_0018(wl, t);
	b67_phy_clear(wl, 0x1328, 0x07ff);
	b67_phy_ax_rewrite(wl, 0x1329);
	b67_phy_set(wl, 0x132a, 0x0034);
	b67_phy_clear(wl, 0x132b, 0x0001);
	b67_phy_ax_rewrite(wl, 0x1324);
	b67_phy_ax_rewrite(wl, 0x1320);
	b67_phy_ax_psmx_init(wl, t);
	fsleep(t->is_5g ? 416 : 372);
}

/* The cells of T 30 group i: five groups of each bandwidth, from 20 MHz */
static const u32 *b67_phy_ax_tab_30(const struct b67_phy_ax_chanspec *cs,
				    unsigned int i)
{
	if (i >= 5)
		return cs->wide->tab_30[i / 5 - 1];
	return i == 3 ? cs->data->tab_30_3f8 : cs->data->tab_30;
}

/* The PSM-X words of the per-rate power, at @p, twice */
static void b67_phy_ax_shmx_1878(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t,
				 const struct b67_phy_ax_power *p)
{
	const struct b67_phy_ax_chandata *d = t->cs->data;
	const struct b67_phy_ax_widedata *w = t->cs->wide;
	const u16 *shmx = w ? w->shmx_1878 : d->shmx_1878;
	const unsigned int n = ARRAY_SIZE(d->shmx_1878);
	unsigned int i;

	for (i = 0; i < 2 * n; i++)
		b67_shmx_write16(wl, 0x1878 + 2 * i,
				 b67_phy_ax_power_word(p, shmx[i % n]));
}

/* Inference: per rate power offsets */
static int b67_phy_ax_rate_offsets(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	const u32 *data;
	unsigned int i;
	int err;

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_locked(wl, 0x30, 0x8000, 32, 0x00000003);
	/* Five sets of each bandwidth */
	for (i = 0; i < 5 * (t->bw + 1); i++) {
		data = b67_phy_ax_tab_30(t->cs, i);
		if (i == 1)
			b67_phy_ax_gap(t, 25, 24, 21, 21);
		else if (i)
			b67_phy_ax_gap(t, i == 4 ? 23 : 24, 24, 21, 21);
		b67_axtab_write_bulk_locked(wl, 0x30, 0x3e0 + 8 * i, 32, 8,
					    data);
	}
	if (t->sw) {
		fsleep(t->is_5g ? 21 : 22);
		err = b67_phy_ax_psmx_suspend(wl, t, t->is_5g ? 11 : 13);
		if (err)
			return err;
	} else {
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	}
	b67_phy_ax_shmx_1878(wl, t, &b67_phy_ax_power_none);
	if (t->sw)
		b67_phy_ax_psmx_enable(wl, t);
	else
		b67_read32(wl, B67_MMIO_PSMX_MACCTL);
	b67_phy_ax_tbl_unlock(wl);

	return 0;
}

/* SHM 0x00d0: the TX cores of the beacons (phy/chains.md 2 and 4) */
static void b67_phy_ax_switch_shm(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	u16 phyctl = t->is_5g ? 0x0b41 : 0x0a40;
	/* As a rate entry's: which 20 MHz of the channel */
	u16 subband = t->sb << 2;

	fsleep(t->is_5g ? 64 : 61);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_UNK_0D0);
	b67_beacon_phyctl(wl, phyctl, subband);
	b67_phy_ax_shm_0190(wl, t, &b67_phy_ax_power_none);
	b67_shm_read16(wl, B67_SHM_SHARED, B67_SHM_SH_BEACPHYCTL_AC);
}

static void b67_phy_ax_0072_setup(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	b67_phy_ax_tbl_lock(wl);
	b67_phy_ax_rewrite(wl, 0x0072);
	b67_phy_clear(wl, 0x0070, 0x8000);
	b67_phy_clear(wl, 0x0072, 0x4000);
	b67_phy_set(wl, 0x0072, 0x4000);
	b67_phy_ax_mod(wl, 0x0078, t->sw ? 0x4000 : 0, 0);
	b67_phy_ax_rewrite(wl, 0x0072);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_ax_mod(wl, 0x0077, t->sw ? 0x00c8 : 0, 0x00c8);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_ax_mod(wl, 0x0079, t->sw ? 0x00c8 : 0, 0x00c8);
	b67_phy_ax_rewrite(wl, 0x0079);
	b67_phy_ax_mod(wl, 0x0071, t->sw ? 0x005e : 0, 0x0048);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_rewrite(wl, 0x0070);
}

static void b67_phy_ax_0651_setup(struct b67_wl *wl, u16 up)
{
	unsigned int core, i;
	u16 co;

	b67_phy_ax_for_each_core(core, co) {
		for (i = 0; i < 4; i++)
			b67_phy_ax_rewrite(wl, 0x0651 + co);
		b67_phy_ax_mod(wl, 0x0651 + co, up & 0x0100, 0x0100);
		b67_phy_ax_mod(wl, 0x0651 + co, up & 0x0800, 0x0800);
		b67_phy_ax_rewrite(wl, 0x0652 + co);
		b67_phy_ax_rewrite(wl, 0x0652 + co);
		b67_phy_ax_mod(wl, 0x0652 + co, up & 0x0004, 0x0004);
		b67_phy_ax_mod(wl, 0x0652 + co, up & 0x0020, 0x0020);
		b67_phy_ax_mod(wl, 0x0652 + co, up & 0x0200, 0x0200);
		b67_phy_ax_mod(wl, 0x0652 + co, up & 0x1000, 0x1000);
	}
	b67_phy_ax_mod(wl, 0x00a9, up & 0x000c, 0x000c);
	b67_phy_ax_mod(wl, 0x06b1, up & 0x0700, 0x0600);
	b67_phy_ax_mod(wl, 0x08b1, up & 0x0700, 0x0600);
	b67_phy_ax_for_each_core(core, co) {
		b67_phy_ax_mod(wl, 0x1654 + co, up & 0x0145, 0x0144);
		b67_phy_ax_mod(wl, 0x1655 + co, up & 0x0145, 0x0144);
		b67_phy_ax_mod(wl, 0x1656 + co, up & 0x0145, 0x0144);
		b67_phy_ax_mod(wl, 0x1632 + co, up & 0x0004, 0x0004);
	}
	b67_phy_ax_mod(wl, 0x0071, up & 0x0500, 0x0100);
}

/* Inference: the estimated power, by the transmit gain's index */
static void b67_phy_ax_est_power(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	const struct b67_phy_ax_chandata *d = t->cs->data;

	b67_phy_ax_gap(t, 34, 36, 30, 34);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x40, 0x000, 32, 128, d->tab_40);
	b67_phy_ax_gap(t, 278, 295, 259, 261);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_gap(t, 26, 31, 25, 28);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x60, 0x000, 32, 128, d->tab_60);
	b67_phy_ax_gap(t, 290, 286, 259, 259);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_write_bulk_locked(wl, 0x71, 0x000, 32, 64, d->tab_71);
	b67_phy_ax_gap(t, 159, 146, 129, 130);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_read(wl, 0x0646);
	b67_phy_read(wl, 0x0846);
}

static void b67_phy_ax_final_phy(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	const struct b67_phy_ax_chandata *d = t->cs->data;
	u16 mask = b67_phy_ax_sel(t, 0x0074, 0x0076, 0x0034, 0x0036) |
		   (t->wide & 0x007f);
	u16 up = t->is_5g ? 0 : t->up;

	b67_phy_ax_0072_setup(wl, t);
	if (!t->sw) {
		if (t->is_5g)
			fsleep(35);
		b67_phy_ax_mod(wl, 0x0644, up & 0x003f, 0x0032);
		b67_phy_ax_mod(wl, 0x0844, up & 0x003d, 0x0030);
	}
	b67_phy_ax_0651_setup(wl, t->up);
	b67_phy_ax_rewrite(wl, 0x0074);
	b67_phy_ax_rewrite(wl, 0x0077);
	b67_phy_rmw(wl, 0x0071, 0x005e, 0x0016);
	b67_phy_clear(wl, 0x0077, 0x00c8);
	b67_phy_clear(wl, 0x0079, 0x00c8);
	b67_phy_ax_rewrite(wl, 0x0079);
	b67_phy_set(wl, 0x0078, 0x4000);
	b67_phy_ax_rewrite(wl, 0x0072);
	b67_phy_ax_rewrite(wl, 0x0070);
	b67_phy_ax_rewrite(wl, 0x0070);
	b67_phy_ax_mod(wl, 0x0846, mask, d->phy_0646);
	b67_phy_ax_mod(wl, 0x0646, mask, d->phy_0646);
	b67_phy_ax_est_power(wl, t);
	__b67_phy_ax_tx_pulse(wl, 0, 0x0004, t->sw ? 0 : 0x0001, 0, 0);
	b67_phy_ax_tx_pulse(wl, B67_PHY_AX_CORE_STRIDE);
	b67_radio_ax_txset(wl, t, 0);
	b67_radio_ax_txset(wl, t, B67_PHY_AX_CORE_STRIDE);
	b67_phy_set(wl, 0x0070, 0x8000);
	if (!t->sw) {
		b67_phy_ax_mod(wl, 0x0644, up & 0x003f,
			       t->bw ? 0x0032 : d->phy_0644);
		b67_phy_ax_mod(wl, 0x0844, up & 0x003d,
			       t->bw ? 0x0032 : d->phy_0844);
	}
	b67_phy_ax_rewrite(wl, 0x0678);
	b67_phy_ax_rewrite(wl, 0x0878);
	b67_phy_read(wl, 0x0070);
	b67_phy_ax_rewrite(wl, 0x0678);
	b67_phy_ax_rewrite(wl, 0x0878);
}

static void b67_phy_ax_final_shm(struct b67_wl *wl,
				 const struct b67_phy_ax_tune *t)
{
	u16 map = t->is_5g && t->bw ? 0x02a2 : 0x0282;

	if (t->is_5g)
		fsleep(45);
	b67_phy_ax_shm_rates_clear(wl, t, 0);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0074, 0x0000);
	fsleep(t->is_5g ? 53 : 42);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x0082, 0x2ee0);
	fsleep(t->is_5g ? 140 : 104);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_MIMO_MAXSYM, 0xffff);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_WATCHDOG_8TU, 0x0004);
	b67_phy_ax_shm_0394(wl);
	b67_phy_ax_shm_rates(wl, t);
	/* The maps of the basic rates, as in b67_phy_ax_rates */
	if (!t->is_5g) {
		b67_shm_write16(wl, B67_SHM_SHARED, 0x0234, 0x0302);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x0228, 0x0313);
		b67_shm_write16(wl, B67_SHM_SHARED, 0x022e, 0x0324);
	}
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f6, 0x0282);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fe, 0x0282);
	if (!t->is_5g)
		b67_shm_write16(wl, B67_SHM_SHARED, 0x023c, 0x0335);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f4, map);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fc, map);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f2, 0x02c2);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01fa, 0x02c2);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f0, 0x02c2);
	b67_shm_write16(wl, B67_SHM_SHARED, 0x01f8, 0x02c2);
}

/* A14 */
static int b67_phy_ax_final_tables(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t)
{
	static const struct b67_phy_ax_gap gaps_2958[] = { { 32, 21 }, { } };
	int err;

	if (!t->sw) {
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_ax_rewrite(wl, 0x073e);
		b67_phy_clear(wl, 0x073e, 0x0080);
		b67_phy_ax_073e_clear(wl);
		b67_phy_ax_override_set(wl, t->is_5g ? 0 : 57, 0);
		b67_phy_ax_mac_init(wl, t);
	}
	b67_phy_ax_shm_2958(wl, t, b67_phy_ax_sel(t, 81, 41, 40, 39),
			    !t->is_5g && !t->sw ? gaps_2958 : NULL);
	b67_phy_ax_gap(t, 110, 72, 71, 71);
	b67_phy_ax_shm_2958(wl, t, b67_phy_ax_sel(t, 40, 36, 33, 33), NULL);
	b67_phy_ax_gap(t, 36, 41, 26, 26);
	err = b67_phy_ax_rate_offsets(wl, t);
	if (err)
		return err;
	if (t->sw)
		b67_phy_ax_switch_shm(wl, t);
	b67_phy_ax_gap(t, 69, 69, 0, 25);
	b67_phy_ax_shm_0394(wl);
	b67_phy_ax_shm_rates(wl, t);
	b67_phy_ax_gap(t, 0, 0, 53, 55);
	b67_phy_ax_shm_rates(wl, t);
	b67_phy_ax_final_phy(wl, t);
	if (!t->sw)
		b67_phy_ax_final_shm(wl, t);

	return 0;
}

/**************************************************
 * Channel switching ops.
 **************************************************/

/*
 * Bits the captures show the stock driver with, and that nothing here sets:
 * its modifies there change nothing in any capture, so it has probably set
 * them in a run before. Which bits a modify sets is inferred from the stock
 * and the power-on value, except the 0x0200 of 0x040f, which the AC-PHY code
 * of b43 clears at the same place. At the power-on values the receiver stops
 * on channel 149 at times, with the RF sequencer stuck; it did not at
 * stock's. Which of them that takes is not known.
 */
static void b67_phy_ax_stock_bits(struct b67_wl *wl)
{
	b67_phy_rmw(wl, 0x040f, 0x2200, 0x2000);
	b67_phy_rmw(wl, 0x040d, 0x0004, 0x0000);
	b67_phy_rmw(wl, B67_PHY_AX_UNK_173, 0x0004, 0x0004);
	b67_phy_rmw(wl, 0x0745, 0x0004, 0x0004);
	b67_phy_rmw(wl, 0x0945, 0x0004, 0x0004);
	b67_phy_rmw(wl, 0x019e, 0x1800, 0x1800);
}

static const struct b67_phy_ax_chanspec *
b67_phy_ax_find_in(const struct b67_phy_ax_chanspec *tab, unsigned int n,
		   u16 chanspec)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		if (tab[i].chanspec == chanspec)
			return tab[i].power_unknown ? NULL : &tab[i];
	return NULL;
}

/* The chanspec's data, if b67 can tune it */
const struct b67_phy_ax_chanspec *b67_phy_ax_find(u16 chanspec)
{
	return b67_phy_ax_find_in(b67_phy_ax_chanspecs, b67_phy_ax_n_chanspecs,
				  chanspec) ?:
	       b67_phy_ax_find_in(b67_phy_ax_wide_chanspecs,
				  b67_phy_ax_n_wide_chanspecs, chanspec);
}

/**************************************************
 * TX power (mac/tx.md 11.1).
 **************************************************/

/* The least target, in 0.25 dBm (mac/tx.md 11.1.3 rule 1, 11.1.9 Q2) */
#define B67_PHY_AX_POWER_TARGET_MIN	(4 * B67_PHY_AX_POWER_FLOOR)

/* The target of a chanspec's init or switch, in 0.25 dBm */
static int b67_phy_ax_power_base(const struct b67_phy_ax_chanspec *cs)
{
	return cs->data->phy_0646 & B67_PHY_AX_TPC_TARGET_POWER;
}

/*
 * Of mac80211's level in dBm, the least of the user's and the channel's
 * (mac/tx.md 11.1.7). At or above the chanspec's target, the tables of the
 * channel set stay: stock writes them again then, as at "auto", and its
 * power is never exceeded (rule 1, 11.1.9 Q6).
 */
static void b67_phy_ax_power_of(struct b67_phy_ax_power *p,
				const struct b67_phy_ax_chanspec *cs, int limit)
{
	p->base = b67_phy_ax_power_base(cs);
	p->setting = 4 * clamp(limit, 0, 64);
	p->limited = p->setting < p->base;
	p->target = p->base;
	if (p->limited)
		p->target = min(p->base, max(B67_PHY_AX_POWER_TARGET_MIN,
					     p->setting));
}

/* The same of @chanspec, which has no tables if -EINVAL */
static int b67_phy_ax_power_at(struct b67_phy_ax_power *p, u16 chanspec,
			       int limit)
{
	const struct b67_phy_ax_chanspec *cs = b67_phy_ax_find(chanspec);

	if (!cs)
		return -EINVAL;
	b67_phy_ax_power_of(p, cs, limit);
	return 0;
}

/*
 * Cell k of T 30 group g, of which each bandwidth has five: bytes 0 and 1 of
 * MCS 2k, 2 and 3 of MCS 2k + 1, each by the rule. Cells 4 and 5 of the third
 * and the fourth group of each bandwidth have a backoff, and cells 6 and 7
 * stay, 0 in every state captured (rules 3 and 4, 11.1.9 Q3 and Q7: at 20
 * and 80 MHz; at a 40 MHz chanspec not captured, the same).
 */
static u32 b67_phy_ax_power_cell(const struct b67_phy_ax_power *p, u32 cell,
				 unsigned int g, unsigned int k)
{
	static const u8 backoff[5] = { 0, 0, 4, 6, 0 };
	int m = k >= 4 ? backoff[g % 5] : 0;
	unsigned int i;
	u32 v = 0;

	if (k >= 6)
		return cell;
	for (i = 0; i < 32; i += 8)
		v |= (u32)b67_phy_ax_power_byte(p, cell >> i, m) << i;
	return v;
}

/*
 * The power of frames of a bandwidth up to the chanspec's, as the TX records
 * have it: in 0.25 dB below the target. That the records' bytes are those of
 * the chanspec's table here is shown by the captured records, of channels 6,
 * 36, 44 and 149 only, and of 40 and 80 MHz on 44/80 and 149/80. Under a
 * setting they are those of the first T 30 group of the bandwidth, as at
 * 36/20 (mac/tx.md 11.1.2, rate records). Of one of the TX cores, at 36/20
 * and 149/80 under "auto", those of the stock driver's records of one core,
 * of every bandwidth, where it has the MCS, while T 30 and the PSM-X words
 * have the bytes of both (11.1.5, phy/chains.md 6.1).
 */
int b67_phy_ax_power_mcs(const struct b67_wl *wl, u16 chanspec,
			 unsigned int bw, unsigned int mcs, int limit,
			 unsigned int cores)
{
	const struct b67_phy_ax_chanspec *cs = b67_phy_ax_find(chanspec);
	const struct b67_phy_ax_onedata *one;
	struct b67_phy_ax_power p;
	u8 power;

	if (!cs || mcs / 2 >= ARRAY_SIZE(cs->data->shmx_1878) ||
	    bw > b67_chanspec_bw(chanspec))
		return -EINVAL;
	b67_phy_ax_power_of(&p, cs, limit);
	one = b67_phy_ax_one(cs, cores, p.limited);
	if (one && one->rec_mcs & BIT(mcs))
		power = one->rec[mcs / 2] >> (mcs % 2 ? 8 : 0);
	else if (bw)
		power = cs->wide->tab_30[bw - 1][mcs / 2] >> (mcs % 2 ? 16 : 0);
	else
		power = cs->data->shmx_1878[mcs / 2] >> (mcs % 2 ? 8 : 0);
	return b67_phy_ax_power_byte(&p, power, 0);
}

/*
 * The power of CCK frames on 2.4 GHz, of the beacon's rate too: the rule on
 * the byte of CCK's response words (mac/tx.md 11.1.9 Q4). That the records
 * have it is inferred: they hold the bytes in force (Q9).
 */
int b67_phy_ax_power_cck(const struct b67_wl *wl, u16 chanspec, int limit)
{
	const struct b67_phy_ax_chanspec *cs = b67_phy_ax_find(chanspec);
	struct b67_phy_ax_power p;

	if (!cs || !b67_chanspec_2g(chanspec))
		return -EINVAL;
	b67_phy_ax_power_of(&p, cs, limit);
	return b67_phy_ax_power_byte(&p, cs->data->shm_0190 & 0xff, 0);
}

/* Of core 1 and 0: the target; of core 0 and 1: the loop's start */
static const u16 b67_phy_ax_power_regs[] = {
	B67_PHY_AX_TPC_TARGET + B67_PHY_AX_CORE_STRIDE, B67_PHY_AX_TPC_TARGET,
	B67_PHY_AX_TPC_START, B67_PHY_AX_TPC_START + B67_PHY_AX_CORE_STRIDE,
};

/*
 * At an init (restore false) and before a switch: the tables of the channel
 * set are in force next. A switch writes the target and the loop's start
 * only in part, as stock's from the values of a channel set: those that the
 * first change after the last channel set found go back first.
 */
static void b67_phy_ax_power_reset(struct b67_wl *wl, bool restore)
{
	struct b67_phy_ax *ax = &wl->ax;
	unsigned int i;

	if (restore && ax->power_saved)
		for (i = 0; i < ARRAY_SIZE(b67_phy_ax_power_regs); i++)
			b67_phy_write(wl, b67_phy_ax_power_regs[i],
				      ax->power_regs[i]);
	ax->power_saved = false;
	ax->power_limited = false;
	ax->power_stale = false;
	memset(ax->power_ref, 0, sizeof(ax->power_ref));
	ax->power_ref_target = 0;
	ax->power_floor = false;
	if (!restore)
		ax->power_home_target = 0;
}

static int b67_phy_ax_power_tune(struct b67_phy_ax_tune *t, u16 chanspec)
{
	*t = (struct b67_phy_ax_tune) {
		.cs = b67_phy_ax_find(chanspec),
		.is_5g = b67_chanspec_5g(chanspec),
		.bw = b67_chanspec_bw(chanspec),
	};
	return t->cs ? 0 : -EINVAL;
}

/* The target in force: the setting's, else @base of the init or switch */
static int b67_phy_ax_power_in_force(const struct b67_phy_ax *ax, int base)
{
	return ax->power_limited ? ax->power_target : base;
}

/*
 * At the start of a change, the loop's words est under the target in force:
 * the reference of b67_phy_ax_power_settled() if the loop had reached that
 * target, the estimate of each valid core within 1 of it (mac/tx.md 11.1.9,
 * rule 6). Not under the least target unless the index was seen moved
 * there: the estimate reaches it without the index (PW10). Of the TX cores
 * alone: a core that does not transmit has no loop to follow (inferred).
 */
static void b67_phy_ax_power_ref(struct b67_phy_ax *ax, const u16 *est,
				 int base)
{
	int target = b67_phy_ax_power_in_force(ax, base);
	unsigned int core, valid = 0;

	if (ax->power_stale ||
	    (target <= B67_PHY_AX_POWER_TARGET_MIN && !ax->power_floor))
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (!(ax->txchain & BIT(core)) ||
		    !(est[core] & B67_PHY_AX_TPC_EST_VALID))
			continue;
		if (abs((int)FIELD_GET(B67_PHY_AX_TPC_EST_POWER, est[core]) -
			target) > 1)
			return;
		valid++;
	}
	if (!valid)
		return;
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		ax->power_ref[core] = ax->txchain & BIT(core) ? est[core] : 0;
	ax->power_ref_target = target;
}

/*
 * Whether a level waits for the loop at the least target first: one below
 * it with a cut of the target, unless the index was seen moved there
 * (mac/tx.md 11.1.9 PW10)
 */
static bool b67_phy_ax_power_floor(const struct b67_phy_ax *ax,
				   const struct b67_phy_ax_power *p)
{
	return p->setting < B67_PHY_AX_POWER_TARGET_MIN &&
	       p->target < p->base && !ax->power_floor;
}

/* Whether the tables in force are not those of the setting */
static bool b67_phy_ax_power_new(const struct b67_phy_ax *ax,
				 const struct b67_phy_ax_power *p)
{
	return ax->power_stale || ax->power_limited != p->limited ||
	       (p->limited && ax->power_setting != p->setting);
}

/* Whether b67_phy_ax_power_set() would write, and the records change */
bool b67_phy_ax_power_changes(struct b67_wl *wl, u16 chanspec, int limit)
{
	struct b67_phy_ax_power p;

	if (b67_phy_ax_power_at(&p, chanspec, limit))
		return false;
	return b67_phy_ax_power_new(&wl->ax, &p);
}

/* mac/tx.md 11.1.1 steps 4 to 8 */
static int b67_phy_ax_power_tables(struct b67_wl *wl,
				   const struct b67_phy_ax_tune *t,
				   const struct b67_phy_ax_power *p)
{
	u32 cells[8];
	const u32 *data;
	unsigned int i, k;
	bool psmx;
	int err = 0;

	__b67_phy_ax_shm_2958(wl, t, p, 0, NULL);
	/* Each burst in the gate of its own */
	b67_axtab_write(wl, 0x30, 0x8000, 32, 0x00000003);
	for (i = 0; i < 5 * (t->bw + 1); i++) {
		data = b67_phy_ax_tab_30(t->cs, i);
		for (k = 0; k < ARRAY_SIZE(cells); k++)
			cells[k] = b67_phy_ax_power_cell(p, data[k], i, k);
		b67_axtab_write_bulk(wl, 0x30, 0x3e0 + 8 * i, 32,
				     ARRAY_SIZE(cells), cells);
	}
	/*
	 * Before the MAC is enabled, the second PSM does not run either. If it
	 * does not stop, its words stay, and it runs on.
	 */
	psmx = b67_read32(wl, B67_MMIO_PSMX_MACCTL) & B67_MACCTL_ENABLED;
	if (psmx)
		err = b67_phy_ax_psmx_suspend(wl, t, t->is_5g ? 11 : 13);
	/* Of the first group of the bandwidth (11.1.9 Q3) */
	if (!err)
		b67_phy_ax_shmx_1878(wl, t, p);
	if (psmx)
		b67_phy_ax_psmx_enable(wl, t);
	b67_phy_ax_shm_0190(wl, t, p);
	__b67_phy_ax_shm_rates(wl, t, p, false);
	return err;
}

/*
 * The start of a core's loop from the home's index (b67_phy_ax_power_home()):
 * on the home's chanspec at the target that it had then; 0 if none. Stock's
 * home restores end with the start at the index of the last read of the
 * loop, its "value X" (phy/calibration.md 8, correction 2026-11-24; mac/tx.md
 * 11.1.4); b67 reads it at the first visit.
 */
static u16 b67_phy_ax_power_home_start(const struct b67_phy_ax *ax,
				       u16 chanspec, unsigned int core,
				       int target)
{
	u16 word = ax->power_home[core];

	if (!READ_ONCE(ax->power_home_on) || !ax->power_home_target ||
	    chanspec != ax->power_home_cs ||
	    target != ax->power_home_target ||
	    !(word & B67_PHY_AX_TPC_EST_VALID))
		return 0;
	return B67_PHY_AX_TPC_START_SET |
	       FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, word);
}

/*
 * The tables of the setting: stock's sequence at a change of its own
 * (mac/tx.md 11.1.1, 11.1.7 rule 3), without what it writes again with no
 * change: steps 9 and 11 to 13, the second write of SHM 0x186 and 0x2958..
 * and of the response words, P 0x0641, and the second pass. With the MAC
 * suspended or before it is enabled, on the chanspec of the last init or
 * switch. Nothing is written if the tables in force are the setting's. The
 * TX records are the caller's.
 */
int b67_phy_ax_power_set(struct b67_wl *wl, u16 chanspec, int limit)
{
	struct b67_phy_ax *ax = &wl->ax;
	struct b67_phy_ax_power p;
	struct b67_phy_ax_tune t;
	unsigned int core, i;
	u16 tpc, co, est, home;
	bool homed = false;
	u8 target;
	int err;

	err = b67_phy_ax_power_tune(&t, chanspec);
	if (err)
		return err;
	b67_phy_ax_power_of(&p, t.cs, limit);
	if (!b67_phy_ax_power_new(ax, &p))
		return 0;
	if (!ax->power_saved) {
		for (i = 0; i < ARRAY_SIZE(b67_phy_ax_power_regs); i++)
			ax->power_regs[i] =
				b67_phy_read(wl, b67_phy_ax_power_regs[i]);
		ax->power_saved = true;
	}

	/* Steps 2 and 3: the loop off, and its gain's index */
	b67_phy_ax_block(wl, "TX power");
	tpc = b67_phy_read(wl, B67_PHY_AX_TPC);
	b67_phy_ax_power_loop(wl, ax->power_est);
	b67_phy_ax_power_ref(ax, ax->power_est, p.base);
	b67_phy_clear(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON);
	b67_phy_set(wl, 0x0678, 0x0004);
	b67_phy_set(wl, 0x0878, 0x0004);

	err = b67_phy_ax_power_tables(wl, &t, &p);

	/*
	 * Step 10: the target, of core 1 first. Without a setting, that of
	 * the init or switch: core 0's is last.
	 */
	for (i = 0; i < 2; i++) {
		target = ax->power_regs[i] & B67_PHY_AX_TPC_TARGET_POWER;
		if (p.limited)
			target = p.target;
		if (!err)
			b67_phy_rmw(wl, b67_phy_ax_power_regs[i],
				    B67_PHY_AX_TPC_TARGET_POWER,
				    target);
	}

	/*
	 * Step 14: the loop on again, from the index it had. Without an
	 * estimate, as after a switch, from the home's index at its target,
	 * else from that of a channel set (inferred).
	 */
	b67_phy_rmw(wl, B67_PHY_AX_TPC, B67_PHY_AX_TPC_ON,
		    tpc & B67_PHY_AX_TPC_ON);
	b67_phy_ax_for_each_core(core, co) {
		est = ax->power_est[core];
		home = err ? 0 : b67_phy_ax_power_home_start(ax, chanspec,
							     core, p.target);
		ax->power_start[core] = B67_PHY_AX_TPC_START_CHANNEL;
		if (est & B67_PHY_AX_TPC_EST_VALID) {
			ax->power_start[core] = B67_PHY_AX_TPC_START_SET |
				FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, est);
		} else if (home) {
			ax->power_start[core] = home;
			homed = true;
		}
		b67_phy_write(wl, B67_PHY_AX_TPC_START + co,
			      ax->power_start[core]);
	}
	if (homed)
		ax->power_home_sets++;
	/* Step 15 */
	b67_phy_clear(wl, 0x0678, 0x0004);
	b67_phy_clear(wl, 0x0878, 0x0004);

	ax->power_stale = !!err;
	if (err || target > B67_PHY_AX_POWER_TARGET_MIN)
		ax->power_floor = false;
	if (err) {
		dev_err(&wl->core->dev, "TX power of chanspec 0x%04x not set (%d)\n",
			chanspec, err);
		return err;
	}
	ax->power_limited = p.limited;
	ax->power_setting = p.limited ? p.setting : 0;
	ax->power_target = target;
	dev_dbg(&wl->core->dev, "TX power of chanspec 0x%04x at setting %d: target 0x%02x of 0x%02x (0.25 dBm), loop 0x%04x 0x%04x, start 0x%04x 0x%04x\n",
		chanspec, p.setting, target, p.base, ax->power_est[0],
		ax->power_est[1], ax->power_start[0], ax->power_start[1]);
	return 0;
}

/*
 * The loop's word of each core now, with the MAC suspended: valid, the
 * gain's index and the estimate (mac/tx.md 11.1.4). An estimate at the
 * target does not show that the power changed, the index does (11.1.9
 * PW10).
 */
void b67_phy_ax_power_loop(struct b67_wl *wl, u16 *est)
{
	unsigned int core;

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		est[core] = b67_phy_read(wl, B67_PHY_AX_TPC_EST +
					      core * B67_PHY_AX_CORE_STRIDE);
}

/*
 * At the first visit of a scan, with the MAC suspended on the home chanspec
 * before the switch: the loop's word of each TX core and the target in
 * force, for the way back. A core whose word is not valid keeps the one of
 * the same chanspec and target before: right after a start, the word has
 * the start's index (mac/tx.md 11.1.4: 0x3200 after 0x1032), which is the
 * one kept if the way back started there (inferred).
 */
void b67_phy_ax_power_home(struct b67_wl *wl, u16 chanspec)
{
	struct b67_phy_ax *ax = &wl->ax;
	const struct b67_phy_ax_chanspec *cs;
	u16 loop[B67_PHY_AX_CORES];
	unsigned int core;
	int target;

	cs = ax->power_stale ? NULL : b67_phy_ax_find(chanspec);
	if (!cs) {
		ax->power_home_target = 0;
		return;
	}
	target = b67_phy_ax_power_in_force(ax, b67_phy_ax_power_base(cs));
	if (chanspec != ax->power_home_cs || target != ax->power_home_target)
		memset(ax->power_home, 0, sizeof(ax->power_home));
	b67_phy_ax_power_loop(wl, loop);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		if ((ax->txchain & BIT(core)) &&
		    (loop[core] & B67_PHY_AX_TPC_EST_VALID))
			ax->power_home[core] = loop[core];
	ax->power_home_cs = chanspec;
	ax->power_home_target = target;
}

/*
 * After a switch other than a visit's, with the MAC suspended. At the way
 * back to the home, after the stored results, which start the loop at the
 * index of a channel set: from the home's where the channel set's target is
 * the home's; a limit's target has it at the change after
 * (b67_phy_ax_power_set()). Another switch drops the home's loop.
 */
void b67_phy_ax_power_resume(struct b67_wl *wl, u16 chanspec, bool home)
{
	struct b67_phy_ax *ax = &wl->ax;
	const struct b67_phy_ax_chanspec *cs;
	unsigned int core;
	bool homed = false;
	u16 start;

	cs = home ? b67_phy_ax_find(chanspec) : NULL;
	if (!cs) {
		ax->power_home_target = 0;
		return;
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		start = b67_phy_ax_power_home_start(ax, chanspec, core,
						    b67_phy_ax_power_base(cs));
		if (!start)
			continue;
		b67_phy_write(wl, B67_PHY_AX_TPC_START +
				   core * B67_PHY_AX_CORE_STRIDE, start);
		homed = true;
	}
	if (homed)
		ax->power_home_starts++;
}

/**************************************************
 * TX and RX cores (phy/chains.md).
 **************************************************/

/* An RF sequence under the forced clock, with the mode as it was after it */
static int b67_phy_ax_cores_rfseq(struct b67_wl *wl, u16 trigger)
{
	u16 mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	int err;

	b67_phy_ax_fgc_on(wl);
	err = b67_phy_ax_rfseq_run(wl, trigger, 10);
	b67_phy_ax_fgc_off(wl);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);

	return err;
}

/* The classifier's bit 1 cleared; its value before */
static u16 b67_phy_ax_cores_classctl(struct b67_wl *wl)
{
	u16 classctl = b67_phy_read(wl, B67_PHY_AX_CLASSCTL);

	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classctl & ~0x0002);
	return classctl;
}

/*
 * A core's 0x073e after the RF sequences of an RX change: five MODs, which
 * ramp a core outside the RX cores down from 0x1480 and change nothing of an
 * RX core (phy/chains.md 8.3.1 step 3.14 [M]). The spec has their values;
 * the order of the two that change nothing is that of the calibration's
 * brackets (b67_phy_ax_cal_rxtx()) [I].
 */
static void b67_phy_ax_cores_down(struct b67_wl *wl, u16 reg)
{
	b67_phy_ax_rewrite(wl, reg);
	b67_phy_clear(wl, reg, 0x1000);
	b67_phy_ax_rewrite(wl, reg);
	b67_phy_clear(wl, reg, 0x0080);
	b67_phy_clear(wl, reg, 0x0400);
}

/*
 * The TX cores @tx and the RX cores @rx of the RF sequencer, of P 0x160 and
 * of the table gate's register, which keep them until the next change: the
 * bracket of stock's change of its txchain (phy/chains.md 3 step 4) or, with
 * @rxset, of its rxchain (8.3.1 step 3), at 36/20. Both are one routine of
 * the two masks [I, strong]: 0x1c00 goes to the 0x073e of the RX cores alone
 * in each (8.3.1). With the MAC suspended or before it is enabled. The
 * comments number the steps as 8.3.1 step 3 does.
 *
 * A TX change rewrites P 0x160, keeps the RX nibble of P 0x401 and writes the
 * table gate's bits 12:11 = @tx last. An RX change [M] sets P 0x160 bits 2:0
 * and P 0x401 bits 7:4 = @rx, clears the classifier's bit 1 before the gate
 * is opened and closes the gate before the classifier and 0x06d8 are
 * restored, ramps the 0x073e of the cores outside @rx down after the RF
 * sequences, and keeps bits 12:11. No capture changes both masks at once:
 * here an RX change with @tx not of every core writes bits 12:11 = @tx last,
 * as a TX change does [U]. Then SHM 0x20a2 = @rx, as at each of stock's
 * changes (8.3.1 step 4; 8.3.2: 3 at a TX change at RX 3); its use is not
 * known.
 *
 * Not written: SHM 0x398 and 0x39a, TX words that stock writes at a change
 * to every TX core alone and never at an RX change (8.3.1, 8.3.2), and which
 * the PHY init sets (b67_phy_ax_shm_0398()); and the PSM-X mailbox (0, 1, 0,
 * 9) with the link copies of slots 0 and 63 that stock runs before its RX
 * change (8.3.4, G8): its meaning is not known, and here the RX cores change
 * at a start alone, before any station.
 */
static int __b67_phy_ax_cores(struct b67_wl *wl, u8 tx, u8 rx, bool rxset)
{
	u16 classctl, mode, rxgain[B67_PHY_AX_CORES], old[B67_PHY_AX_CORES];
	unsigned int core;
	int err;
	u16 co;

	b67_phy_ax_block(wl, "cores");
	/* 3.1 to 3.4: the classifier and the gate, in either order, F1 */
	if (rxset)
		classctl = b67_phy_ax_cores_classctl(wl);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	if (!rxset)
		classctl = b67_phy_ax_cores_classctl(wl);
	__b67_phy_ax_reset_cca(wl, 0, 0, 0, 10);
	/* 3.5 to 3.8: the RX gain of the cores wide open (inferred) */
	b67_phy_ax_for_each_core(core, co) {
		rxgain[core] = b67_phy_read(wl, 0x06d8 + co);
		b67_phy_write(wl, 0x06d8 + co, 0xffff);
	}
	if (rxset) {
		b67_phy_rmw(wl, B67_PHY_AX_RXCORES, B67_PHY_AX_RXCORES_MASK,
			    rx);
		b67_phy_rmw(wl, B67_PHY_AX_RFSEQ_CORES,
			    B67_PHY_AX_RFSEQ_CORES_RX,
			    FIELD_PREP(B67_PHY_AX_RFSEQ_CORES_RX, rx));
	} else {
		b67_phy_ax_rewrite(wl, B67_PHY_AX_RXCORES);
	}
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_CORES, 0xc000);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, B67_PHY_AX_RFSEQ_CORES_TX);
	mode = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_MODE, B67_PHY_AX_RFSEQ_MODE_CORES);
	/* 3.9 to 3.11: the ramp of every core, 0x1c00 of the RX cores */
	b67_phy_ax_for_each_core(core, co) {
		old[core] = b67_phy_read(wl, 0x073e + co);
		b67_phy_set(wl, 0x073e + co, 0x1000);
		b67_phy_set(wl, 0x073e + co, 0x0080);
		b67_phy_set(wl, 0x073e + co, 0x0400);
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		if (rx & BIT(core))
			b67_phy_write(wl,
				      0x073e + core * B67_PHY_AX_CORE_STRIDE,
				      0x1c00);
	b67_phy_set(wl, 0x0406, 0x0008);
	/* 3.12: to transmit, and back */
	err = b67_phy_ax_cores_rfseq(wl, 0x0001);
	if (!err)
		err = b67_phy_ax_cores_rfseq(wl, 0x0002);
	/* 3.13 and 3.14: the RX cores' 0x073e back; the others' ramp down */
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		if (rx & BIT(core))
			b67_phy_write(wl,
				      0x073e + core * B67_PHY_AX_CORE_STRIDE,
				      old[core]);
	b67_phy_write(wl, 0x0406, 0x0000);
	b67_phy_ax_for_each_core(core, co) {
		if (rxset)
			b67_phy_ax_cores_down(wl, 0x073e + co);
		else
			b67_phy_read(wl, 0x073e + co);
	}
	/* 3.15 to 3.17: the RF sequencer's TX cores */
	b67_phy_set(wl, B67_PHY_AX_RFSEQ_CORES, tx);
	b67_phy_clear(wl, B67_PHY_AX_RFSEQ_CORES, 0xc000);
	b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, mode);
	__b67_phy_ax_reset_cca(wl, 0, 0, 0, 10);
	/* 3.18 and 3.19: the gate and the classifier, in either order */
	if (rxset) {
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
		b67_phy_ax_tbl_unlock(wl);
	}
	b67_phy_write(wl, B67_PHY_AX_CLASSCTL, classctl);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_write(wl, 0x06d8 + core * B67_PHY_AX_CORE_STRIDE,
			      rxgain[core]);
	if (!rxset) {
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
		b67_phy_ax_tbl_unlock(wl);
	}
	if (tx != B67_PHY_AX_CORE_MASK)
		b67_phy_rmw(wl, B67_PHY_AX_TBL_GATE,
			    B67_PHY_AX_TBL_GATE_TXCORES,
			    FIELD_PREP(B67_PHY_AX_TBL_GATE_TXCORES, tx));
	if (err)
		return err;
	b67_shm_write16(wl, B67_SHM_SHARED, 0x20a2, rx);

	return 0;
}

/*
 * The cores of the settings, at the end of an init and of each switch, after
 * the calibration: of RX cores not all, an RX change, with the TX cores;
 * else of TX cores not all, a TX change; of every core, nothing. Stock's up
 * sets the RX cores in its first and last brackets, with every core in the
 * calibration's bracket between them, and the TX cores in SHM and the
 * records alone (phy/chains.md 8.3.5, 8.3.9 G7). Here one bracket of both,
 * after the calibration, which so measures with every core as stock's does.
 */
static int b67_phy_ax_cores(struct b67_wl *wl)
{
	const struct b67_phy_ax *ax = &wl->ax;

	if (ax->rxchain != B67_PHY_AX_CORE_MASK)
		return __b67_phy_ax_cores(wl, ax->txchain, ax->rxchain, true);
	if (ax->txchain != B67_PHY_AX_CORE_MASK)
		return __b67_phy_ax_cores(wl, ax->txchain, ax->rxchain, false);
	return 0;
}

/*
 * Before a switch, every RX core again: an RX change to all, as stock's
 * "rxchain 3" (phy/chains.md 8.3.1), so that the switch and its calibration
 * run with every core, as an init's do. b67_phy_ax_cores() sets the RX cores
 * again after them. What stock does at a switch under an RX mask is not
 * known [U].
 */
static int b67_phy_ax_cores_rx_all(struct b67_wl *wl)
{
	if (wl->ax.rxchain == B67_PHY_AX_CORE_MASK)
		return 0;
	return __b67_phy_ax_cores(wl, wl->ax.txchain, B67_PHY_AX_CORE_MASK,
				  true);
}

/*
 * Of the AP's dump in debugfs: the TX power, as its last changes left it, and
 * the filter calibration's timeouts
 */
void b67_phy_ax_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_phy_ax *ax = &wl->ax;

	if (ax->power_saved)
		seq_printf(s, "TX power: target 0x%02x (0.25 dBm), %s; at the last change loop 0x%04x 0x%04x, start 0x%04x 0x%04x%s\n",
			   ax->power_target,
			   ax->power_limited ? "of the limit" :
					       "of the channel",
			   ax->power_est[0], ax->power_est[1],
			   ax->power_start[0], ax->power_start[1],
			   ax->power_stale ? ", which failed" : "");
	if (ax->power_home_target)
		seq_printf(s, "TX power loop of the home at the first visit: 0x%04x 0x%04x, target 0x%02x, chanspec 0x%04x\n",
			   ax->power_home[0], ax->power_home[1],
			   ax->power_home_target, ax->power_home_cs);
	seq_printf(s, "TX power loop from the home's index: %s, at %u ways back and %u changes\n",
		   READ_ONCE(ax->power_home_on) ? "on" : "off",
		   ax->power_home_starts, ax->power_home_sets);
	seq_printf(s, "radio filter calibrations that did not end: %u\n",
		   ax->radio_cal_timeouts);
}

/*
 * The registers of the TX and RX cores now, with the MAC suspended: of the
 * RF sequencer, of the table gate and P 0x160 (phy/chains.md 4, 8.3.1)
 */
void b67_phy_ax_cores_regs(struct b67_wl *wl, u16 *regs)
{
	regs[0] = b67_phy_read(wl, B67_PHY_AX_RFSEQ_CORES);
	regs[1] = b67_phy_read(wl, B67_PHY_AX_TBL_GATE);
	regs[2] = b67_phy_read(wl, B67_PHY_AX_RXCORES);
}

/*
 * The least steps of the loop's index at a cut of the target, in 0.25 dB:
 * 8 a 5 dB, less one. About 9 a 5 dB is 0.55 dB a step (mac/tx.md 11.1.4,
 * 11.1.9). Of stock's cuts, 20 qdB moved the index 8 to 10; of its cuts and
 * b67's from the chanspec's target to the least one, 44 qdB 19 to 22, 56
 * qdB 26 and 27, 60 qdB 25 to 27 (PW10).
 */
static int b67_phy_ax_power_steps(int cut)
{
	return max(0, 2 * cut / 5 - 1);
}

/*
 * The level that b67_phy_ax_power_set() limits the power to, in dBm rounded
 * down: the least of the limit's and the chanspec's target, that of its
 * frames at the most (mac/tx.md 11.1.3)
 */
int b67_phy_ax_power_dbm(const struct b67_wl *wl, u16 chanspec, int limit,
			 int *dbm)
{
	struct b67_phy_ax_power p;

	if (b67_phy_ax_power_at(&p, chanspec, limit))
		return -EINVAL;
	*dbm = (p.limited ? p.setting : p.base) / 4;
	return 0;
}

/*
 * The target that b67_phy_ax_power_set() writes, P 0x646, in 0.25 dBm: the
 * chanspec's, or the level below it, but not below the floor (mac/tx.md
 * 11.1.3 rule 1)
 */
int b67_phy_ax_power_target(const struct b67_wl *wl, u16 chanspec, int limit,
			    int *qdbm)
{
	struct b67_phy_ax_power p;

	if (b67_phy_ax_power_at(&p, chanspec, limit))
		return -EINVAL;
	*qdbm = p.target;
	return 0;
}

/* Whether b67_phy_ax_power_cut() would wait for the loop at the level */
bool b67_phy_ax_power_staged(struct b67_wl *wl, u16 chanspec, int limit)
{
	struct b67_phy_ax_power p;

	if (b67_phy_ax_power_at(&p, chanspec, limit))
		return false;
	return b67_phy_ax_power_floor(&wl->ax, &p);
}

/*
 * With the MAC suspended, at the least target that b67_phy_ax_power_cut()
 * set: whether each TX core's index has moved from its reference as the cut
 * from the reference's target needs. The index tells it, not the estimate
 * (mac/tx.md 11.1.9 PW10). loop: the words read.
 */
bool b67_phy_ax_power_settled(struct b67_wl *wl, u16 *loop)
{
	struct b67_phy_ax *ax = &wl->ax;
	int need = b67_phy_ax_power_steps(ax->power_ref_target -
					  B67_PHY_AX_POWER_TARGET_MIN);
	unsigned int core, from, now;
	bool settled = true;

	b67_phy_ax_power_loop(wl, loop);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (!(ax->power_ref[core] & B67_PHY_AX_TPC_EST_VALID))
			continue;
		from = FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, ax->power_ref[core]);
		now = FIELD_GET(B67_PHY_AX_TPC_EST_INDEX, loop[core]);
		if (!(loop[core] & B67_PHY_AX_TPC_EST_VALID) ||
		    now < from + need)
			settled = false;
	}
	ax->power_floor = settled;
	return settled;
}

/*
 * Another level on the same chanspec, with the MAC suspended. From far above
 * the least target to below it, the loop may hold its index, and with it the
 * power: stock's did, and b67's. Under the least target with its own bytes,
 * of which some are 0, the index moved each time (mac/tx.md 11.1.9 PW10).
 * So those tables first, unless the index was seen moved there, or the loop
 * was not seen at a target since the init or switch. Returns 1 if the level
 * waits for the index (b67_phy_ax_power_settled()), 0 once its tables are
 * set, or < 0.
 */
int b67_phy_ax_power_cut(struct b67_wl *wl, u16 chanspec, int limit)
{
	struct b67_phy_ax *ax = &wl->ax;
	u16 loop[B67_PHY_AX_CORES];
	struct b67_phy_ax_power p;
	int err;

	err = b67_phy_ax_power_at(&p, chanspec, limit);
	if (err)
		return err;
	if (!b67_phy_ax_power_floor(ax, &p))
		return b67_phy_ax_power_set(wl, chanspec, limit);
	b67_phy_ax_power_loop(wl, loop);
	b67_phy_ax_power_ref(ax, loop, p.base);
	if (!ax->power_ref_target)
		return b67_phy_ax_power_set(wl, chanspec, limit);
	err = b67_phy_ax_power_set(wl, chanspec, B67_PHY_AX_POWER_FLOOR);
	if (err)
		return err;
	if (!b67_phy_ax_power_settled(wl, loop))
		return 1;
	return b67_phy_ax_power_set(wl, chanspec, limit);
}

static int b67_phy_ax_tune_init(struct b67_wl *wl,
				struct b67_phy_ax_tune *t, u16 chanspec,
				bool sw)
{
	const struct b67_phy_ax *ax = &wl->ax;
	u8 chan = chanspec & B67_CHANSPEC_CHAN;

	t->cs = b67_phy_ax_find(chanspec);
	if (!t->cs)
		return -EINVAL;
	t->is_5g = b67_chanspec_5g(chanspec);
	t->freq = ieee80211_channel_to_frequency(chan, t->is_5g ?
						 NL80211_BAND_5GHZ :
						 NL80211_BAND_2GHZ);
	t->hi = b67_phy_ax_5g_hi(chanspec);
	t->sw = sw;
	t->up = sw ? 0 : 0xffff;
	t->bw = b67_chanspec_bw(chanspec);
	t->sb = FIELD_GET(B67_CHANSPEC_SB, chanspec);
	t->bw_set = !sw || t->bw != ax->bw;
	t->afe = true;
	/* The PHY reset before an init loads its bandwidth's values */
	t->wide = t->bw || (sw && ax->wide) ? 0xffff : 0;
	t->e = b67_radio_20704_find(t->freq);
	return t->e ? 0 : -EINVAL;
}

/*
 * The AFE step again, in the calibration of @chanspec, which the PHY is on:
 * stock has it before the receive IQ measurement and at the end of each
 * calibration (calibration.md 3 and 5.5 [M]: B6 and B8, 75 of 75).
 */
void b67_phy_ax_afe_recal(struct b67_wl *wl, u16 chanspec)
{
	struct b67_phy_ax_tune t;

	if (!b67_phy_ax_tune_init(wl, &t, chanspec, true))
		b67_phy_ax_afe_step(wl, &t);
}

/* What only an init has, up to the channel */
static int b67_phy_ax_phy_init(struct b67_wl *wl,
			       const struct b67_phy_ax_tune *t, bool first)
{
	u16 rfseq, cleared;
	int err;

	b67_phy_ax_block(wl, "A1");
	b67_phy_ax_afe_up(wl, t);
	if (first) {
		/*
		 * After CFE, a slice starts with the trigger override set,
		 * which a finished init clears and the core reset does not.
		 * With it set, the reset-CCA pulses do not take effect.
		 */
		rfseq = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
		b67_phy_clear(wl, B67_PHY_AX_RFSEQ_MODE,
			      B67_PHY_AX_RFSEQ_MODE_TROVER);
		cleared = b67_phy_read(wl, B67_PHY_AX_RFSEQ_MODE);
		b67_phy_ax_first_reset_cca(wl, t);
		b67_phy_write(wl, B67_PHY_AX_RFSEQ_MODE, rfseq);
		dev_info(&wl->core->dev, "first init since power-on: reset-CCA with PHY 0x%04x 0x%04x -> 0x%04x, put back\n",
			 B67_PHY_AX_RFSEQ_MODE, rfseq, cleared);
	}
	b67_phy_ax_block(wl, "A2");
	err = b67_radio_20704_init(wl, t);
	if (err)
		return err;
	b67_phy_ax_block(wl, "A3 to A5");
	b67_phy_ax_override_init(wl);
	b67_phy_ax_tables_init(wl, t->is_5g);
	b67_phy_ax_phy_setup(wl, t);

	return 0;
}

static int b67_phy_ax_channel_setup(struct b67_wl *wl,
				    const struct b67_phy_ax_tune *t)
{
	int err;

	b67_phy_ax_block(wl, "A6");
	err = b67_phy_ax_chan_tune(wl, t);
	if (err)
		return err;
	b67_phy_ax_block(wl, "A7 to A9");
	if (!t->sw) {
		b67_phy_ax_band_bw(wl, t);
	} else if (t->bw_set) {
		b67_phy_ax_band_regs_3(wl, t);
		b67_phy_ax_band_regs_4(wl, t);
	}
	b67_phy_ax_gain_tables(wl, t);
	err = b67_phy_ax_gain_copies(wl, t);
	if (err)
		return err;
	b67_phy_ax_block(wl, "A10");
	err = b67_phy_ax_radio_cal(wl, t);
	if (err)
		return err;
	b67_phy_ax_block(wl, "A11");
	if (t->bw_set || t->afe)
		b67_phy_ax_afe_cal(wl, t);
	b67_phy_ax_block(wl, "A12");
	err = b67_phy_ax_txgain(wl, t);
	if (err)
		return err;
	b67_phy_ax_block(wl, "A13");
	err = b67_phy_ax_tssi(wl, t);
	if (err)
		return err;

	b67_phy_ax_block(wl, "A14");
	return b67_phy_ax_final_tables(wl, t);
}

/* The bandwidth that the registers are for, before and after a sequence */
static void b67_phy_ax_bw_begin(struct b67_wl *wl,
				const struct b67_phy_ax_tune *t)
{
	if (t->bw)
		wl->ax.wide = true;
}

static void b67_phy_ax_bw_end(struct b67_wl *wl,
			      const struct b67_phy_ax_tune *t, bool ok)
{
	struct b67_phy_ax *ax = &wl->ax;

	if (ok) {
		ax->bw = t->bw;
		ax->wide = t->bw;
	} else if (t->wide) {
		ax->bw = B67_PHY_AX_BW_UNKNOWN;
	}
}

/* A sequence that stopped on an error can have left the gate held. */
static void b67_phy_ax_gate_release(struct b67_wl *wl)
{
	while (wl->ax.tbl_gate_depth)
		b67_phy_ax_tbl_unlock(wl);
}

/*
 * In a slice's first init since power-on, radio 0x882 reads other values than
 * in later ones, and so 0x87a, which takes one of them, and the results of the
 * calibration differ from the stock driver's. One pass up to the channel tune
 * before that init changes all three; which of its accesses do is unknown.
 */
static void b67_phy_ax_first_init(struct b67_wl *wl,
				  const struct b67_phy_ax_tune *t)
{
	int err;

	err = b67_phy_ax_phy_init(wl, t, false);
	if (!err)
		err = b67_phy_ax_chan_tune(wl, t);
	b67_phy_ax_gate_release(wl);
	if (err)
		dev_warn(&wl->core->dev, "AX-PHY: the pass before the first init failed (%d)\n",
			 err);
}

/*
 * The PHY and radio init of a chanspec of the table, with the PHY out of
 * reset, its firmware loaded and the MAC's microcode running. The MAC
 * enable that follows it is the caller's.
 */
int b67_phy_ax_init_chanspec(struct b67_wl *wl, u16 chanspec)
{
	struct b67_phy_ax_tune t;
	bool first;
	int err;

	/* An up has no BSS and no association yet: the colours of the reset */
	wl->ax.color = B67_PHY_AX_BSS_COLOR_RESET;
	wl->ax.sta_color_on = false;
	wl->ax.sta_aid = 0;
	b67_phy_ax_power_reset(wl, false);
	err = b67_phy_ax_tune_init(wl, &t, chanspec, false);
	if (err)
		return err;
	err = b67_phy_ax_cal_start(wl);
	if (err)
		return err;
	dev_info(&wl->core->dev, "PHY init of chanspec 0x%04x: PHY 0x%04x 0x%04x\n",
		 chanspec, B67_PHY_AX_UNK_16C,
		 b67_phy_read(wl, B67_PHY_AX_UNK_16C));
	first = !(b67_radio_read(wl, B67_RADIO_AX_PLL_088A) &
		  B67_RADIO_AX_PLL_088A_TUNED);
	b67_phy_ax_bw_begin(wl, &t);
	b67_phy_ax_stock_bits(wl);

	if (first)
		b67_phy_ax_first_init(wl, &t);
	err = b67_phy_ax_phy_init(wl, &t, first);
	if (!err)
		err = b67_phy_ax_channel_setup(wl, &t);
	b67_phy_ax_bw_end(wl, &t, !err);
	if (err) {
		b67_phy_ax_gate_release(wl);
		return err;
	}
	b67_phy_ax_cal_init(wl, t.cs);

	return b67_phy_ax_cores(wl);
}

/*
 * A failed one leaves the table gate as one that ended would: its core runs
 * on until the next switch or up, while that of a failed init is reset. Bit 0
 * is the switch's own, from the channel tune to b67_phy_ax_txgain().
 */
static int b67_phy_ax_switch(struct b67_wl *wl, struct b67_phy_ax_tune *t,
			     u16 chanspec, bool afe)
{
	int err;

	err = b67_phy_ax_tune_init(wl, t, chanspec, true);
	if (err)
		return err;
	t->afe = afe;
	b67_phy_ax_bw_begin(wl, t);
	err = b67_phy_ax_channel_setup(wl, t);
	b67_phy_ax_bw_end(wl, t, !err);
	if (err) {
		b67_phy_ax_gate_release(wl);
		b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, 0x0001);
	}

	return err;
}

/* The 20 MHz of a chanspec that its control frames are on */
u16 b67_phy_ax_primary(u16 chanspec)
{
	unsigned int bw = b67_chanspec_bw(chanspec);
	u8 chan = FIELD_GET(B67_CHANSPEC_CHAN, chanspec);

	chan += 4 * FIELD_GET(B67_CHANSPEC_SB, chanspec) -
		2 * ((1 << bw) - 1);

	return (chanspec & B67_CHANSPEC_BAND) |
	       FIELD_PREP(B67_CHANSPEC_BW, B67_CHANSPEC_BW_20) | chan;
}

/*
 * From the chanspec of the last init or switch to another one of the table's
 * band, with the MAC suspended and the HT clock forced. Stock switches
 * straight to the chanspec, with the bandwidth's registers only when the
 * bandwidth changes (channels.md, addendum specE E2: 55 of 55, among them
 * 40 to 80 MHz, 80 to 40 MHz, 80 to 80 MHz and 40 to 40 MHz). A visit of a
 * scan leaves the calibration registers with the values of the chanspec
 * before, as stock's visits do (calibration.md 8). A running BSS that moves
 * to the chanspec has the results of an earlier move, or a calibration
 * (b67_phy_ax_cal_move()).
 */
int b67_phy_ax_switch_chanspec(struct b67_wl *wl, u16 chanspec,
			       enum b67_phy_ax_switch how)
{
	struct b67_phy_ax_tune t;
	int err;

	if (!b67_phy_ax_find(chanspec))
		return -EINVAL;
	b67_phy_ax_power_reset(wl, true);
	err = b67_phy_ax_cores_rx_all(wl);
	if (err)
		return err;
	err = b67_phy_ax_switch(wl, &t, chanspec,
				how == B67_PHY_AX_SWITCH_STORE ||
				how == B67_PHY_AX_SWITCH_MOVE);
	if (err)
		return err;
	switch (how) {
	case B67_PHY_AX_SWITCH_STORE:
	case B67_PHY_AX_SWITCH_BACK:
		b67_phy_ax_cal_switch(wl, t.cs, t.bw_set);
		break;
	case B67_PHY_AX_SWITCH_VISIT:
		break;
	case B67_PHY_AX_SWITCH_MOVE:
		b67_phy_ax_cal_move(wl, t.cs, t.bw_set);
		break;
	}

	return b67_phy_ax_cores(wl);
}

/*
 * The colour of the station interface's AP in bits 5:0 of B67_PHY_AX_STA_COLOR,
 * with bit 4 of B67_PHY_AX_COLOR_CTL in place of bit 5, as stock's join wrote
 * them, after the AP's peer slot and before its BSSID (sta-mode.md 6.2 "Stock
 * session 6b" [M]: 0x401e for the AP's colour 30, then 0x0011); the reset's
 * colour with it off. Without it: the reset's colour, and the two bits as they
 * are, bit 5 after an up's calibration. What stock writes there at a leave is
 * not known [U]. Each register in one read-modify-write: whether stock wrote
 * 0x1324 back as read first, as it does 0x1325, is not known [U]. With the
 * mutex held and the MAC suspended.
 */
static void b67_phy_ax_sta_color_write(struct b67_wl *wl)
{
	const struct b67_phy_ax *ax = &wl->ax;
	u16 color = B67_PHY_AX_STA_COLOR_RESET;
	u16 ctl = ax->color_ctl;

	if (ax->sta_color_on) {
		ctl = B67_PHY_AX_COLOR_CTL_STA;
		if (!ax->color_off)
			color = ax->sta_color;
	}
	b67_phy_rmw(wl, B67_PHY_AX_STA_COLOR, B67_PHY_AX_BSS_COLOR_MASK, color);
	b67_phy_rmw(wl, B67_PHY_AX_COLOR_CTL, B67_PHY_AX_COLOR_CTL_BITS, ctl);
}

/*
 * The own BSS colour in bits 5:0 of B67_PHY_AX_BSS_COLOR, or the reset's with
 * it off. As stock's every write of it, at the start of a BSS and at a change
 * of the colour: the value read written back, then with the new bits 5:0; bit
 * 14 and the others kept (sta-mode.md 6.2 H1.1 [M]). Which bit has the PHY
 * filter on the colour, and whether it drops an HE PPDU of another, are [U].
 * Then the station interface's AP's, if it has one in force: so a
 * calibration's B9t (b67_phy_ax_cal_chanspec()), which sets bit 5 of
 * B67_PHY_AX_COLOR_CTL, leaves the state of the join. With the mutex held and
 * the MAC suspended.
 */
void b67_phy_ax_bss_color_write(struct b67_wl *wl)
{
	const struct b67_phy_ax *ax = &wl->ax;
	u16 val = b67_phy_read(wl, B67_PHY_AX_BSS_COLOR);

	b67_phy_write(wl, B67_PHY_AX_BSS_COLOR, val);
	val &= ~B67_PHY_AX_BSS_COLOR_MASK;
	val |= ax->color_off ? B67_PHY_AX_BSS_COLOR_RESET : ax->color;
	b67_phy_write(wl, B67_PHY_AX_BSS_COLOR, val);
	if (ax->sta_color_on)
		b67_phy_ax_sta_color_write(wl);
}

/* The colour of a BSS that starts or changes it */
void b67_phy_ax_bss_color(struct b67_wl *wl, u8 color)
{
	wl->ax.color = color & B67_PHY_AX_BSS_COLOR_MASK;
	b67_phy_ax_bss_color_write(wl);
}

/*
 * The colour of a BSS that changes it, as stock's count-1 handler wrote it
 * (sta-mode.md 6.2 H1.1 [M], the change of st4a1-su): 0x132c-0x132f 0, then
 * the colour in 0x1325 as at a BSS's start, then 0x1320 written again with
 * what it reads (0x0021 there). What 0x132c-0x132f are is not known [U]; the
 * next calibration of a channel writes 0x132c 0x013a again, as stock's channel
 * init after a CSA did (calibration.md 5.7). With the mutex held and the MAC
 * suspended.
 */
void b67_phy_ax_bss_color_change(struct b67_wl *wl, u8 color)
{
	u16 reg;

	for (reg = 0x132c; reg <= 0x132f; reg++)
		b67_phy_write(wl, reg, 0);
	b67_phy_ax_bss_color(wl, color);
	b67_phy_ax_rewrite(wl, 0x1320);
}

/*
 * COLOR, the colour of the station interface's AP, at its association and at a
 * change; negative for none, at its leave and when a BSS takes the PHY's
 * colour (AP+STA), which writes nothing if there was none. With the mutex held
 * and the MAC suspended.
 */
void b67_phy_ax_sta_color(struct b67_wl *wl, int color)
{
	struct b67_phy_ax *ax = &wl->ax;

	if (color < 0 && !ax->sta_color_on)
		return;
	if (!ax->sta_color_on)
		ax->color_ctl = b67_phy_read(wl, B67_PHY_AX_COLOR_CTL) &
				B67_PHY_AX_COLOR_CTL_BITS;
	ax->sta_color_on = color >= 0;
	if (color >= 0)
		ax->sta_color = color & B67_PHY_AX_BSS_COLOR_MASK;
	b67_phy_ax_sta_color_write(wl);
}

/*
 * AID, that of the station interface at its association, or 0 when a BSS takes
 * the PHY (AP+STA): the up's words again, if there was one. Stock wrote these
 * four together, each as a read-modify-write, 2.5 to 3.5 ms after the
 * association response and before the AP's first NDPA, of an HT AP too; its
 * leave left them (sta-mode.md 6.3.3 [M]). Whether the microcode takes the AID
 * of an NDPA from here or from the AP's link record is not known [U]. With the
 * mutex held and the MAC suspended. On the 802.11be cores it goes with the
 * colour (b67_phy_be_sta_color()).
 */
void b67_phy_ax_sta_aid(struct b67_wl *wl, u16 aid)
{
	const u16 joined[] = { 0, 0x07ff, 0, aid };
	static const u16 up[] = { 0, 0, 0x0036, 0 };
	unsigned int i;

	if (wl->chip->be || (!aid && !wl->ax.sta_aid))
		return;
	wl->ax.sta_aid = aid;
	for (i = 0; i < ARRAY_SIZE(up); i++)
		b67_phy_rmw(wl, B67_PHY_AX_STA_ID(i), B67_PHY_AX_STA_ID_MASK,
			    aid ? joined[i] : up[i]);
}

/* The defaults of the AX-PHY state at the probe */
void b67_phy_ax_defaults(struct b67_wl *wl)
{
	struct b67_phy_ax *ax = &wl->ax;

	ax->txchain = B67_PHY_AX_CORE_MASK;
	ax->rxchain = B67_PHY_AX_CORE_MASK;
	ax->color = B67_PHY_AX_BSS_COLOR_RESET;
	ax->power_home_on = true;
}

/* Analog on and off, as the up and the down write it */
void b67_phy_ax_switch_analog(struct b67_wl *wl, bool on)
{
	b67_write16(wl, B67_MMIO_PHY0, on ? 0 : 0x00f4);
}

static bool b67_phy_ax_chandata(unsigned int i, u16 *chanspec, u32 *flags)
{
	const struct b67_phy_ax_chanspec *cs;

	*flags = 0;
	if (i < b67_phy_ax_n_chanspecs) {
		cs = &b67_phy_ax_chanspecs[i];
	} else if (i - b67_phy_ax_n_chanspecs < b67_phy_ax_n_wide_chanspecs) {
		cs = &b67_phy_ax_wide_chanspecs[i - b67_phy_ax_n_chanspecs];
		*flags = B67_CHANDATA_WIDE;
	} else {
		return false;
	}
	*chanspec = cs->chanspec;
	if (cs->power_unknown)
		*flags |= B67_CHANDATA_NO_POWER;
	return true;
}

static bool b67_phy_ax_known(u16 chanspec)
{
	return b67_phy_ax_find(chanspec);
}

const struct b67_phy_ops b67_phy_ax_ops = {
	.defaults		= b67_phy_ax_defaults,
	.chandata		= b67_phy_ax_chandata,
	.known			= b67_phy_ax_known,
	.init_chanspec		= b67_phy_ax_init_chanspec,
	.switch_chanspec	= b67_phy_ax_switch_chanspec,
	.switch_analog		= b67_phy_ax_switch_analog,
	.cal_done		= b67_phy_ax_cal_done,
	.umsched		= b67_phy_ax_umsched,
	.power_cck		= b67_phy_ax_power_cck,
	.power_mcs		= b67_phy_ax_power_mcs,
	.power_dbm		= b67_phy_ax_power_dbm,
	.power_target		= b67_phy_ax_power_target,
	.power_changes		= b67_phy_ax_power_changes,
	.power_set		= b67_phy_ax_power_set,
	.power_staged		= b67_phy_ax_power_staged,
	.power_cut		= b67_phy_ax_power_cut,
	.power_settled		= b67_phy_ax_power_settled,
	.power_loop		= b67_phy_ax_power_loop,
	.power_home		= b67_phy_ax_power_home,
	.power_resume		= b67_phy_ax_power_resume,
	.watch_alloc		= b67_phy_ax_watch_alloc,
	.watch_free		= b67_phy_ax_watch_free,
	.watch_start		= b67_phy_ax_watch_start,
	.watch_stop		= b67_phy_ax_watch_stop,
	.watch_switch		= b67_phy_ax_watch_switch,
	.watch_dump		= b67_phy_ax_watch_dump,
	.bss_color		= b67_phy_ax_bss_color,
	.bss_color_write	= b67_phy_ax_bss_color_write,
	.bss_color_change	= b67_phy_ax_bss_color_change,
	.sta_color		= b67_phy_ax_sta_color,
	.radar_fields		= b67_phy_ax_radar_fields,
	.radar_extra		= b67_phy_ax_radar_extra,
	.dump			= b67_phy_ax_dump,
	.cores_regs		= b67_phy_ax_cores_regs,
};
