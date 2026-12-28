// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's PHY: the calibration of its power amplifiers at 2.4 GHz
 *
 * An amplifier gives a strong signal less gain than a weak one and turns its
 * phase, the more the stronger the signal is. The PHY undoes that before it: a
 * table of 64 levels for each RF core has what the signal is multiplied with
 * at each. An engine of the PHY trains the table while a noise of 20 MHz, whose
 * level rises by 27 dB, plays from the core's template RAM: it compares what
 * comes back through the receiver with what it sent.
 *
 * The sequence is of the captures [T wl1 909000-1101300], the same on four
 * channels but for what depends on the frequency and the width here. The
 * noise is not stock's: that is a frame of 802.11 of the same width, length
 * and levels.
 */

#include <linux/fixp-arith.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/slab.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"
#include "tables_phy_be.h"
#include "tables_phy_ax.h"

/* The engine, of each core */
#define B67_BE_PAPD_STATUS		0x16c7
#define  B67_BE_PAPD_STATUS_DONE	0x4000
#define B67_BE_PAPD_CTL			0x16d0
#define  B67_BE_PAPD_CTL_IDLE		0xa124
#define  B67_BE_PAPD_CTL_RUN		0x08c1
#define B67_BE_PAPD_ON			0x2700
#define  B67_BE_PAPD_ON_ALL		0x0007
#define B67_BE_PAPD_LAST		0x272b	/* The last level that is trained */
#define B67_BE_PAPD_WEIGHTS		0x2710	/* 14 of them, of both cores */

/* The tables of core 0, those of core 1 are 0x20 on, and the gain to play at */
#define B67_BE_TAB_PAPD			0x0047
#define B67_BE_TAB_PAPD_2		0x0155
#define B67_BE_TAB_TXINDEX		0x0043
#define B67_BE_PAPD_INDEX		0x1c
#define B67_BE_PAPD_BBMULT		0x3a

/* The player of the core, in words of the template RAM */
#define B67_BE_PLAY_START		0x0aaa
#define B67_BE_PLAY_STOP		0x0aac
#define B67_BE_PLAY_HIGH		0x0aa0	/* Their bits 16 */
#define  B67_BE_PLAY_HIGH_STOP		0x1000
#define B67_BE_PLAY_CTL			0x0ade
#define  B67_BE_PLAY_CTL_ON		0x0200
#define B67_BE_WAVE			0x10000	/* In bytes */

/* 240 us at 320 MHz, of a period with as many tones as an OFDM symbol has */
#define B67_BE_WAVE_SAMPLES		76800
#define B67_BE_WAVE_PERIOD		8192
#define B67_BE_WAVE_TONES		26	/* On both sides of the middle */
#define B67_BE_WAVE_SINE		1024
#define B67_BE_WAVE_STEP		256	/* Samples of one level */
#define B67_BE_WAVE_PEAK		7576

/*
 * The first level, by the channel's width, and by how much it rises, / 2^16.
 * The engine measures the beginning of the wave (0x16fa) and counts the levels
 * from that. So this has to read as that of stock's wave: 38 at 20 MHz and 35
 * at 40, where with the numbers for 20 it is 25 [hw].
 */
static const struct {
	u16 first;
	u16 rise;
} b67_be_waves[] = {
	{ 2140, 736 }, { 3000, 661 },
};

/* The bits of the wrapper that go with the rate of the DACs */
#define B67_BE_IOCTL_DAC		0x0300
#define  B67_BE_IOCTL_DAC_PAPD		0x0200

/* What the training may take; stock's took 5.9 ms */
#define B67_BE_PAPD_US			10
#define B67_BE_PAPD_TRIES		3000

/* From the bit for the host's reads to the first one (b67_be_host_reads()) */
#define B67_BE_PAPD_READS_US		10000

/* The gains that have a DC offset */
#define B67_BE_DC_GAINS			42

struct b67_be_papd_buf {
	u32 cells[2 * B67_BE_PAPD_LEVELS];	/* A table of levels */
	u32 dc[B67_PHY_AX_CORES][2][B67_BE_DC_GAINS];
	u16 dc_last[B67_PHY_AX_CORES][B67_BE_DC_GAINS];
};

static const u16 b67_be_papd_phy[] = {
	0x0228, 0x0270, 0x0175, 0x016b, 0x0401, 0x01a5, 0x01aa, 0x1632, 0x1653,
	0x1832, 0x1853, 0x0471,
};

static const u16 b67_be_papd_core[] = {
	0x073e, 0x0720, 0x0721, 0x0728, 0x0729, 0x0690, 0x0678, 0x0680, 0x16fc,
	0x16f1, B67_BE_PAPD_CTL,
};

static const u16 b67_be_papd_radio[] = {
	0x00fc, 0x0118, 0x0004, 0x0005, 0x0018, 0x001c, 0x002d, 0x0042, 0x0043,
	0x004c, 0x004d, 0x0068, 0x006a, 0x006c, 0x006d, 0x006e, 0x006f, 0x0072,
	0x0073, 0x0074, 0x0075, 0x0076, 0x007c, 0x007d, 0x007e, 0x0086, 0x008d,
	0x0094, 0x009f, 0x00a0, 0x00a2, 0x00a3, 0x00a5, 0x00a7, 0x00a8, 0x00aa,
	0x00ab, 0x00bc, 0x00bf, 0x00c1, 0x00c2, 0x00d0, 0x00d2, 0x011b, 0x01d1,
	0x01df, 0x01fb,
};

static const struct b67_be_cal_regs b67_be_papd_regs = {
	.phy = b67_be_papd_phy, .phys = ARRAY_SIZE(b67_be_papd_phy),
	.core = b67_be_papd_core, .cores = ARRAY_SIZE(b67_be_papd_core),
	.radio = b67_be_papd_radio, .radios = ARRAY_SIZE(b67_be_papd_radio),
};

/* The RF sequencer's signals of a core held by overrides, and more */
static const u16 b67_be_papd_overrides[] = {
	B67_BE_PM(8),
		0x073e, 0x1cf5, 0x1c50, 0x0729, 0xe80b, 0x000a,
		0x0721, 0x280d, 0x280d, 0x0728, 0x0002, 0x0002,
		0x0720, 0x0002, 0x0002, 0x0690, 0x0600, 0x0600,
		0x16fc, 0x0004, 0x0000, 0x16f1, 0xc000, 0x0000,
	B67_BE_END
};

/*
 * The radio's loopback from the amplifier's detector, step by step as stock: a
 * part of a register without its override reads as the hardware has it. Then
 * the converters: the DACs' clock, their width and the ADCs'
 */
static const u16 b67_be_papd_loopback[] = {
	B67_BE_RM(72),
		0x0043, 0x0008, 0x0008, 0x004d, 0x0001, 0x0001,
		0x0043, 0x0004, 0x0000, 0x004d, 0x0002, 0x0002,
		0x0043, 0x0080, 0x0000, 0x004c, 0x0400, 0x0400,
		0x0043, 0x0020, 0x0020, 0x004c, 0x1000, 0x1000,
		0x0043, 0x0040, 0x0040, 0x004c, 0x0800, 0x0800,
		0x0043, 0x0010, 0x0000, 0x004c, 0x2000, 0x2000,
		0x0005, 0x0080, 0x0000, 0x004c, 0x0001, 0x0001,
		0x0043, 0x0002, 0x0000, 0x004d, 0x0004, 0x0004,
		0x007e, 0x0002, 0x0002, 0x0086, 0x0001, 0x0001,
		0x007e, 0x0001, 0x0001, 0x0086, 0x0002, 0x0002,
		0x0042, 0x0002, 0x0002, 0x004c, 0x0002, 0x0002,
		0x0042, 0x0001, 0x0001, 0x004c, 0x0004, 0x0004,
		0x007c, 0x007f, 0x0014, 0x0086, 0x0080, 0x0080,
		0x007c, 0x3f80, 0x0a00, 0x0086, 0x0100, 0x0100,
		0x01d1, 0x000f, 0x0009, 0x0086, 0x4000, 0x4000,
		0x007d, 0x0020, 0x0000, 0x0086, 0x8000, 0x8000,
		0x006e, 0x0010, 0x0000, 0x0076, 0x0002, 0x0002,
		0x006e, 0x0020, 0x0000, 0x0076, 0x0001, 0x0001,
		0x006f, 0x0001, 0x0000, 0x006c, 0x0001, 0x0001,
		0x006e, 0x0001, 0x0000, 0x0076, 0x0010, 0x0010,
		0x006e, 0x0380, 0x0000, 0x0076, 0x0040, 0x0040,
		0x0074, 0x0100, 0x0000, 0x0076, 0x4000, 0x4000,
		0x0074, 0x4000, 0x0000, 0x0076, 0x8000, 0x8000,
		0x006a, 0x0020, 0x0000, 0x0076, 0x0004, 0x0004,
		0x006e, 0x0800, 0x0000, 0x0076, 0x2000, 0x2000,
		0x0073, 0x0008, 0x0008, 0x0076, 0x0020, 0x0020,
		0x0072, 0x000e, 0x0000, 0x0073, 0x0007, 0x0006,
		0x006a, 0x001c, 0x0010, 0x0072, 0x4000, 0x0000,
		0x0076, 0x1000, 0x1000, 0x0073, 0x2000, 0x0000,
		0x0072, 0x0001, 0x0000, 0x0076, 0x0100, 0x0100,
		0x0072, 0xb000, 0x2000, 0x006f, 0x0100, 0x0100,
		0x0072, 0x41f1, 0x00a1, 0x0073, 0x0c00, 0x0400,
		0x0076, 0x0200, 0x0000, 0x00bc, 0x0400, 0x0400,
		0x0074, 0x8000, 0x8000, 0x0072, 0x0008, 0x0008,
		0x00d2, 0x000e, 0x0000, 0x0072, 0x0006, 0x0000,
		0x01d1, 0x00f0, 0x0030, 0x0094, 0x0002, 0x0002,
	B67_BE_END
};

static const u16 b67_be_papd_converters[] = {
	B67_BE_RM(24),
		0x00fc, 0x0070, 0x0070, 0x00d0, 0x003f, 0x0008,
		0x011b, 0x1fc0, 0x0400, 0x008d, 0x0160, 0x0000,
		0x00bf, 0x003f, 0x0024, 0x01fb, 0x0008, 0x0000,
		0x0068, 0x8003, 0x0000, 0x00a0, 0x87fe, 0x0340,
		0x0005, 0x0080, 0x0000, 0x002d, 0x7e00, 0x0000,
		0x0018, 0x0020, 0x0000, 0x01df, 0x0080, 0x0000,
		0x00c2, 0x0080, 0x0000, 0x004c, 0x3801, 0x0001,
		0x0004, 0x00f0, 0x0000, 0x009f, 0x0308, 0x0308,
		0x009f, 0x0300, 0x0000, 0x004d, 0x0028, 0x0000,
		0x0075, 0x0030, 0x0000, 0x001c, 0x0020, 0x0000,
		0x006d, 0x0f04, 0x0100, 0x00a5, 0x0020, 0x0020,
		0x00a2, 0xffff, 0x7af5, 0x00c2, 0xffff, 0x0000,
	B67_BE_END
};

/*
 * The noise: tones of 8 MHz on both sides of the middle, with frequencies and
 * phases that look random and are the same each time
 */
static int b67_be_papd_wave(struct b67_wl *wl)
{
	static const int peak = B67_BE_WAVE_PEAK;
	u16 at[2 * B67_BE_WAVE_TONES], step[2 * B67_BE_WAVE_TONES];
	unsigned int width = min_t(unsigned int, ARRAY_SIZE(b67_be_waves) - 1,
				   b67_chanspec_bw(wl->phy_be->chanspec));
	u32 seed = 1, level = b67_be_waves[width].first << 8;
	unsigned int i, k;
	s16 (*wave)[2], *sine;
	int x, y, m;

	wave = kvmalloc_array(B67_BE_WAVE_PERIOD, sizeof(*wave), GFP_KERNEL);
	sine = kmalloc_array(B67_BE_WAVE_SINE, sizeof(*sine), GFP_KERNEL);
	if (!wave || !sine) {
		kvfree(wave);
		kfree(sine);
		return -ENOMEM;
	}
	for (i = 0; i < B67_BE_WAVE_SINE; i++)
		sine[i] = fixp_sin32_rad(i, B67_BE_WAVE_SINE) >> 22;
	for (k = 0; k < ARRAY_SIZE(at); k++) {
		/* One in each 312.5 kHz, and one of the period's frequencies */
		x = 8 * (k / 2 + 1) - 4;
		seed = seed * 1664525 + 1013904223;
		x += seed >> 29;
		step[k] = k & 1 ? -x : x;
		at[k] = seed >> 13;
	}
	for (i = 0; i < B67_BE_WAVE_PERIOD; i++) {
		x = 0;
		y = 0;
		for (k = 0; k < ARRAY_SIZE(at); k++) {
			m = at[k] / (B67_BE_WAVE_PERIOD / B67_BE_WAVE_SINE);
			x += sine[(m + B67_BE_WAVE_SINE / 4) %
				  B67_BE_WAVE_SINE];
			y += sine[m % B67_BE_WAVE_SINE];
			at[k] = (at[k] + step[k]) % B67_BE_WAVE_PERIOD;
		}
		wave[i][0] = x;
		wave[i][1] = y;
	}
	b67_write32(wl, B67_MMIO_RAM_CONTROL, B67_BE_WAVE);
	for (i = 0; i < B67_BE_WAVE_SAMPLES; i++) {
		x = (wave[i % B67_BE_WAVE_PERIOD][0] * (int)(level >> 8)) >> 16;
		y = (wave[i % B67_BE_WAVE_PERIOD][1] * (int)(level >> 8)) >> 16;
		if (x * x + y * y > peak * peak) {
			m = int_sqrt(x * x + y * y);
			x = x * peak / m;
			y = y * peak / m;
		}
		b67_write32(wl, B67_MMIO_RAM_DATA, (u16)x | (u32)(u16)y << 16);
		if (i % B67_BE_WAVE_STEP == B67_BE_WAVE_STEP - 1)
			level += (u64)level * b67_be_waves[width].rise >> 16;
	}
	kvfree(wave);
	kfree(sine);
	return 0;
}

/*
 * The rate of the DACs, bits of the wrapper: the PHY's clock changes with them,
 * so they are read back before its next register, as stock does
 */
static void b67_be_papd_rate(struct b67_wl *wl, u32 ioctl)
{
	u16 ctl = b67_phy_read(wl, 0x0175);

	b67_phy_set(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	b67_phy_ax_tbl_lock(wl);
	b67_phy_write(wl, 0x0175, 0x000e);
	b67_phy_set(wl, 0x016b, 0x0400);
	bcmn_awrite32(wl->core, BCMN_IOCTL, ioctl);
	bcmn_aread32(wl->core, BCMN_IOCTL);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_clear(wl, B67_PHY_AX_TBL_GATE, B67_PHY_AX_TBL_GATE_BIT0);
	b67_phy_write(wl, 0x0175, ctl);
	b67_phy_clear(wl, 0x016b, 0x0400);
}

/*
 * The step of the resamplers' phase: for both cores at once, as stock does it
 * each time
 */
static void b67_be_papd_step(struct b67_wl *wl, u16 low, u16 high)
{
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0603, low);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0602, high);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0607, low);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0606, high);
	b67_phy_set(wl, 0x0175, 0x1000);
	b67_phy_write(wl, B67_PHY_AX_BOTH_CORES | 0x0601,
		      b67_phy_read(wl, 0x0601));
}

/*
 * The DC offsets of the receiver's gains, which the hardware measured: their
 * tables do not outlive a change of the rate, all cells are 0 after it [hw].
 * Stock reads them before and writes them again after each, with a bit that
 * gives the host the memory.
 */
static void b67_be_papd_dc(struct b67_wl *wl, struct b67_be_papd_buf *buf,
			   bool save)
{
	static const u16 ids[] = { 0x0141, 0x0142, 0x0149 };
	unsigned int core, i;

	b67_phy_ax_tbl_lock(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_phy_clear(wl, 0x07cf + b67_be_co(core), 0x1000);
		for (i = 0; i < ARRAY_SIZE(ids); i++) {
			bool last = i == ARRAY_SIZE(ids) - 1;
			void *cells = last ? (void *)buf->dc_last[core] :
					     buf->dc[core][i];
			u16 id = ids[i] + 0x20 * core;
			u8 width = last ? 16 : 32;

			if (save)
				b67_axtab_read_bulk_locked(wl, id, 0, width,
							   B67_BE_DC_GAINS,
							   cells);
			else
				b67_axtab_write_bulk_locked(wl, id, 0, width,
							    B67_BE_DC_GAINS,
							    cells);
		}
		b67_phy_set(wl, 0x07cf + b67_be_co(core), 0x1000);
	}
	b67_phy_ax_tbl_unlock(wl);
}

static int b67_be_papd_begin(struct b67_wl *wl, struct b67_be_papd_buf *buf,
			     u32 ioctl)
{
	unsigned int bw = b67_chanspec_bw(wl->phy_be->chanspec), core;
	unsigned int freq = 2407 + 5 * (wl->phy_be->chanspec & 0x00ff);
	/* The DACs' samples in one of the signal's: the fraction of it */
	u32 ratio = div_u64(327680ULL << 32, freq);
	s64 since;

	/* No measurement of the noise, and no use of the levels */
	b67_phy_clear(wl, 0x0228, 0x0001);
	b67_phy_clear(wl, 0x0270, 0x0100);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_phy_rmw(wl, 0x0678 + b67_be_co(core), 0x0005, 0x0004);
		/* Off up to a core's own training, as in stock */
		b67_phy_clear(wl, B67_BE_PAPD_ON + b67_be_co(core),
			      B67_BE_PAPD_ON_ALL);
	}
	/* As long as the receiver's calibration takes, which may have failed */
	since = ktime_us_delta(ktime_get(), wl->phy_be->host_reads);
	if (since < B67_BE_PAPD_READS_US)
		usleep_range(B67_BE_PAPD_READS_US - since,
			     B67_BE_PAPD_READS_US - since + 500);
	b67_be_papd_dc(wl, buf, true);
	b67_be_papd_rate(wl, (ioctl & ~B67_BE_IOCTL_DAC) |
			     B67_BE_IOCTL_DAC_PAPD);
	b67_phy_set(wl, 0x0175, 0x0010);
	b67_phy_rmw(wl, 0x0175, 0x0060, (bw + 1) << 5);
	b67_be_papd_dc(wl, buf, false);
	/* The change empties the scale of the engine's levels, too */
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_phy_be_table(wl, 0x1048 + 0x20 * core, 0,
				 2 * B67_BE_PAPD_LEVELS,
				 b67_be_tabs[B67_BE_TABS_SCALE]);
	b67_phy_rmw(wl, 0x0401, 0xf00f, 0x000f);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_papd_overrides, b67_be_co(core));
	b67_be_papd_step(wl, ratio >> 16, ratio);
	for (core = 0; core < B67_PHY_AX_CORES; core++)
		b67_be_run(wl, b67_be_papd_loopback, b67_be_co(core));
	b67_phy_set(wl, 0x01a5, 0x0001);
	b67_phy_clear(wl, 0x01aa, 0x6000);
	b67_be_cal_clocks(wl);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		b67_be_run(wl, b67_be_papd_converters, b67_be_co(core));
		b67_radio_rmw(wl, 0x011b + b67_be_co(core), 0x003f,
			      bw ? 0x001f : 0x000f);
	}
	return b67_be_afecal(wl);
}

static int b67_be_papd_train(struct b67_wl *wl, unsigned int core)
{
	u16 co = b67_be_co(core), gain[B67_BE_GAINS], index;
	unsigned int c;
	int err = 0;

	b67_phy_rmw(wl, 0x0401, 0xf00f, core ? 0xd002 : 0xe001);
	for (c = 0; c < B67_PHY_AX_CORES; c++) {
		b67_phy_set(wl, 0x0720 + b67_be_co(c), 0x0001);
		b67_phy_rmw(wl, 0x0728 + b67_be_co(c), 0x0001, c == core);
		b67_phy_rmw(wl, 0x16f1 + b67_be_co(c), 0x2000,
			    c == core ? 0 : 0x2000);
	}
	/* The receiver's image, as it is corrected in what comes in */
	b67_phy_rmw(wl, 0x16c2 + co, 0x03ff,
		    b67_phy_read(wl, 0x06a0 + co) & 0x03ff);
	b67_phy_rmw(wl, 0x16c3 + co, 0x03ff,
		    b67_phy_read(wl, 0x06a1 + co) & 0x03ff);
	b67_be_cal_gain_cell(wl, B67_BE_PAPD_INDEX, gain);
	b67_be_cal_gain(wl, core, gain, B67_BE_PAPD_BBMULT);
	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, B67_BE_TAB_TXINDEX + 0x20 * core,
				   B67_BE_PAPD_INDEX, 16, 1, &index);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_rmw(wl, 0x0678 + co, 0x1ff4, (index << 4 & 0x1ff0) | 0x0004);
	b67_phy_clear(wl, 0x0680 + co, 0x00fd);

	b67_phy_be_table(wl, 0x005d + 0x20 * core, 0, 2 * B67_BE_PAPD_LEVELS,
			 NULL);
	b67_phy_be_table(wl, 0x005b + 0x20 * core, 0, 2 * B67_BE_PAPD_LEVELS,
			 NULL);
	b67_phy_be_table(wl, 0x102a, 0, 2 * B67_BE_PAPD_LEVELS,
			 b67_be_tabs[B67_BE_TABS_STEP]);
	b67_phy_be_table(wl, 0x1000 | (B67_BE_TAB_PAPD + 0x20 * core), 0,
			 4 * B67_BE_PAPD_LEVELS, NULL);
	b67_phy_be_table(wl, 0x1000 | (B67_BE_TAB_PAPD_2 + 0x20 * core), 0,
			 4 * B67_BE_PAPD_LEVELS, NULL);
	for (c = 0; c < 3; c++)
		b67_phy_set(wl, B67_BE_PAPD_ON + co, BIT(c));
	for (c = 0; c < 14; c++)
		b67_phy_clear(wl, B67_BE_PAPD_WEIGHTS + c, 0x7fff);
	b67_phy_write(wl, B67_BE_PAPD_CTL + co, B67_BE_PAPD_CTL_IDLE | 0x0800);
	b67_phy_set(wl, B67_BE_TONE_CTL, B67_BE_TONE_CTL_STOP);
	/*
	 * Not in stock. The reset alone left something of the transmission
	 * before in the resampler at times, and then no wave got through it: at
	 * 2437 MHz 35 of 80 trainings right after another one did not end, and
	 * with this none of 240 [hw].
	 */
	err = b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX);
	if (err)
		return err;
	b67_be_reset_cca(wl);
	b67_be_dac_sync(wl);
	b67_phy_set(wl, B67_BE_PAPD_CTL + co, 0x0001);
	b67_phy_set(wl, 0x0604 + co, 0x0001);
	b67_phy_set(wl, B67_BE_PAPD_CTL + co, 0x0080);
	b67_phy_set(wl, B67_BE_PAPD_CTL + co, 0x0040);

	/* The engine writes its tables, too: their clock stays on */
	b67_phy_ax_tbl_lock(wl);
	/* Here, as stock: so the first amplifier is on for as long before */
	if (!core)
		err = b67_be_papd_wave(wl);
	b67_phy_rmw(wl, 0x0471, 0x000e, 0x0006);
	b67_write16(wl, B67_BE_PLAY_START, B67_BE_WAVE / 4);
	b67_write16(wl, B67_BE_PLAY_STOP,
		    (u16)(B67_BE_WAVE / 4 + B67_BE_WAVE_SAMPLES - 2));
	b67_maskset16(wl, B67_BE_PLAY_HIGH, (u16)~B67_BE_PLAY_HIGH_STOP,
		      B67_BE_PLAY_HIGH_STOP);
	b67_phy_set(wl, B67_BE_TONE_CTL, 0x0200);
	b67_phy_set(wl, 0x0471, 0x0001);
	if (!err)
		err = b67_be_rfseq(wl, B67_BE_RFSEQ_RX2TX);
	if (!err) {
		b67_maskset16(wl, B67_BE_PLAY_CTL, (u16)~B67_BE_PLAY_CTL_ON,
			      B67_BE_PLAY_CTL_ON);
		usleep_range(750, 800);
		err = b67_be_poll(wl, B67_BE_PAPD_STATUS + co,
				  B67_BE_PAPD_STATUS_DONE,
				  B67_BE_PAPD_STATUS_DONE, B67_BE_PAPD_US,
				  B67_BE_PAPD_TRIES);
	}
	b67_maskset16(wl, B67_BE_PLAY_CTL, (u16)~B67_BE_PLAY_CTL_ON, 0);
	udelay(10);
	b67_phy_clear(wl, 0x0471, 0x0001);
	b67_phy_clear(wl, B67_BE_TONE_CTL, 0x0200);
	b67_phy_clear(wl, 0x0175, 0x1000);
	b67_phy_ax_tbl_unlock(wl);
	b67_phy_clear(wl, B67_BE_PAPD_CTL + co, B67_BE_PAPD_CTL_RUN);
	return err;
}

/*
 * What the engine left in the first table of a core, two cells for a level:
 * within b67_be_host_reads()
 */
static void b67_be_papd_read(struct b67_wl *wl, unsigned int core, u32 *cells)
{
	u16 was = b67_be_pa_open(wl, b67_be_co(core));

	b67_phy_ax_tbl_lock(wl);
	b67_axtab_read_bulk_locked(wl, B67_BE_TAB_PAPD + 0x20 * core, 0, 32,
				   2 * B67_BE_PAPD_LEVELS, cells);
	b67_phy_ax_tbl_unlock(wl);
	b67_be_pa_close(wl, b67_be_co(core), was);
}

static void b67_be_papd_write(struct b67_wl *wl, unsigned int core, u16 id,
			      const u32 *cells)
{
	u16 *words = wl->phy_be->est;
	unsigned int i;

	for (i = 0; i < 2 * B67_BE_PAPD_LEVELS; i++) {
		words[2 * i] = cells[i];
		words[2 * i + 1] = cells[i] >> 16;
	}
	b67_phy_be_table(wl, 0x1000 | (id + 0x20 * core), 0,
			 2 * B67_BE_PAPD_LEVELS, words);
}

/*
 * A level's word: the gain is 1 + (I + iQ) / 4096, I in bits 25:13 and Q in
 * 12:0
 */
static int b67_be_papd_i(u32 word)
{
	return sign_extend32(word >> 13, 12);
}

static int b67_be_papd_q(u32 word)
{
	return sign_extend32(word, 12);
}

/*
 * What stock makes of the trained levels, and this gives the same for all 14
 * tables of the captures: the phase of the 8 weakest ones goes from all of
 * them, and all from the strongest gain among the last 8 on have that one.
 */
static int b67_be_papd_levels(struct b67_wl *wl, unsigned int core, u32 *cells,
			      struct b67_be_papd *res)
{
	int i, n, a, b, was[2] = {}, phase = 0, err = 0;
	u32 gain, best = 0;

	b67_be_papd_read(wl, core, cells);
	/* The levels that the signal has not reached are empty */
	for (n = B67_BE_PAPD_LEVELS; n && !cells[2 * (n - 1)]; n--)
		;
	for (i = 0; i < 8; i++)
		phase += b67_be_papd_q(cells[2 * i]);
	phase = DIV_ROUND_CLOSEST(phase * 41, 640);
	res->phase[core] = phase;
	res->levels[core] = n;
	for (i = 0; i < n; i++) {
		a = b67_be_papd_i(cells[2 * i]);
		b = b67_be_papd_q(cells[2 * i]);
		a -= (a * phase + 511) >> 10;
		b -= 2 * phase + ((b * phase + 511) >> 10);
		res->level[core][i] = (a & 0x1fff) << 13 | (b & 0x1fff);
		a += 4096;
		gain = a * a + b * b;
		/*
		 * No such curve: 0.8 to 1.8, without a jump of a quarter. The
		 * captured ones have up to 1.48, and steps of up to 437.
		 */
		if (gain < 3277 * 3277 || gain > 7373 * 7373 ||
		    abs(b) > 4095 || (i && (abs(a - was[0]) > 1000 ||
					    abs(b - was[1]) > 1000)))
			err = -EIO;
		was[0] = a;
		was[1] = b;
		if (i >= n - 8 && gain > best) {
			best = gain;
			res->last[core] = i;
		}
	}
	/*
	 * The signal reaches the 60th to the 64th level of the engine's scale,
	 * whatever the amplifier does to it
	 */
	return n < B67_BE_PAPD_LEVELS_MIN ? -EIO : err;
}

static void b67_be_papd_run(struct b67_wl *wl, struct b67_be_papd *res)
{
	struct b67_be_papd_buf *buf = kmalloc(sizeof(*buf), GFP_KERNEL);
	u16 low = b67_phy_read(wl, 0x0603), high = b67_phy_read(wl, 0x0602);
	u32 ioctl = bcmn_aread32(wl->core, BCMN_IOCTL);
	ktime_t start = ktime_get();
	unsigned int core;
	u16 *old;
	int err;

	memset(res, 0, sizeof(*res));
	old = b67_be_cal_save(wl, &b67_be_papd_regs);
	if (!buf || !old) {
		kfree(buf);
		kfree(old);
		return;
	}
	err = b67_be_papd_begin(wl, buf, ioctl);
	for (core = 0; core < B67_PHY_AX_CORES && !err; core++) {
		err = b67_be_papd_train(wl, core);
		if (!err)
			err = b67_be_papd_levels(wl, core, buf->cells, res);
	}
	b67_be_papd_rate(wl, ioctl);
	b67_phy_clear(wl, 0x0175, 0x0010);
	b67_phy_clear(wl, 0x0175, 0x0060);
	b67_be_papd_dc(wl, buf, false);
	b67_be_cal_restore(wl, &b67_be_papd_regs, old);
	b67_be_papd_step(wl, low, high);
	b67_be_dac_sync(wl);
	if (b67_be_rfseq(wl, B67_BE_RFSEQ_RESET2RX) && !err)
		err = -EIO;
	b67_be_reset_cca(wl);
	kfree(buf);
	res->us = ktime_us_delta(ktime_get(), start);
	res->err = err;
	res->chanspec = wl->phy_be->chanspec;
	if (err)
		dev_warn(&wl->core->dev, "PHY: no calibration of the power amplifiers of its own (%d), %u and %u levels: the captured one stays\n",
			 err, res->levels[0], res->levels[1]);
}

/*
 * After the captured calibration and the I/Q ones of both directions are
 * loaded, as stock has it; at 2.4 GHz alone, as stock. As that of the
 * transmitter otherwise. Whether the tables have no use after a training: then
 * the captured ones are to be loaded again.
 */
bool b67_phy_be_papd(struct b67_wl *wl, enum b67_phy_ax_switch how)
{
	struct b67_be_papd *res = &wl->phy_be->papd;
	const unsigned int n = 2 * B67_BE_PAPD_LEVELS;
	unsigned int core, i;
	bool ran = false;
	u32 *cells;

	if (!(b67_modparam_be_cal & B67_BE_CAL_RUN) ||
	    how == B67_PHY_AX_SWITCH_VISIT || !b67_band_2g(wl))
		return false;
	if (how != B67_PHY_AX_SWITCH_BACK ||
	    res->chanspec != wl->phy_be->chanspec) {
		b67_be_papd_run(wl, res);
		ran = true;
	}
	cells = kmalloc_array(n, sizeof(*cells), GFP_KERNEL);
	res->used = cells && res->chanspec && !res->err &&
		    b67_modparam_be_cal & B67_BE_CAL_USE;
	if (!res->used) {
		kfree(cells);
		return ran;
	}
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		/* As trained, and with the last gain above that level, too */
		for (i = 0; i < n; i++)
			cells[i] = res->level[core][i / 2];
		b67_be_papd_write(wl, core, B67_BE_TAB_PAPD_2, cells);
		for (i = 2 * res->last[core] + 2; i < n; i++)
			cells[i] = res->level[core][res->last[core]];
		b67_be_papd_write(wl, core, B67_BE_TAB_PAPD, cells);
		b67_phy_rmw(wl, B67_BE_PAPD_LAST + b67_be_co(core), 0x007f,
			    res->levels[core] - 1);
	}
	kfree(cells);
	return false;
}

void b67_phy_be_papd_dump(struct b67_wl *wl, struct seq_file *s)
{
	const struct b67_be_papd *res = &wl->phy_be->papd;
	unsigned int core, i;

	if (!res->chanspec)
		return;
	seq_printf(s, "Power amplifiers' calibration of 0x%04x: %s, end %d, %u us\n",
		   res->chanspec, res->used ? "b67's own" : "the captured one",
		   res->err, res->us);
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		seq_printf(s, "  RF core %u: %u levels, the last %u, phase %d; I Q of each other one:",
			   core, res->levels[core], res->last[core],
			   res->phase[core]);
		for (i = 1; i < B67_BE_PAPD_LEVELS; i += 2)
			seq_printf(s, " %d %d",
				   b67_be_papd_i(res->level[core][i]),
				   b67_be_papd_q(res->level[core][i]));
		seq_puts(s, "\n");
	}
}
