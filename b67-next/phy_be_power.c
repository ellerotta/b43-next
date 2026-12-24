// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's TX power on this board: the tables that turn the reading of
 * the power detector into the power, and the most that each rate has
 *
 * The power loop holds the estimated power at the target, so a wrong table is
 * a wrong power. The tables come from four parameters of each PA, band and
 * width, which the board's NVM has (pa2g*, pa5g*), the most of the rates from
 * its maxp* and *po records. It is a file of the image: records name=value,
 * each with a NUL.
 */

#include <linux/firmware.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/string.h>

#include "b67.h"
#include "main.h"
#include "phy_be.h"

static char *b67_modparam_be_nvm = "cudy/board.nvm";
module_param_named(be_nvm, b67_modparam_be_nvm, charp, 0444);
MODULE_PARM_DESC(be_nvm,
		 "The board's NVM with the parameters of the BCM6764's power amplifiers, a firmware file (default cudy/board.nvm)");

/* The value of a record whose name ends in "/@name" or is it, or NULL */
static const char *b67_be_nvm_find(const u8 *data, size_t size,
				   const char *name, size_t *len)
{
	const char *p = data, *end = p + size, *is, *key;
	size_t n, want = strlen(name);

	for (; p < end; p += n + 1) {
		n = strnlen(p, end - p);
		is = memchr(p, '=', n);
		if (!is || is - p < want)
			continue;
		key = is - want;
		if (memcmp(key, name, want) || (key > p && key[-1] != '/'))
			continue;
		*len = p + n - is - 1;
		return is + 1;
	}
	return NULL;
}

static bool b67_be_nvm_number(const char *p, size_t len, u32 *v)
{
	char word[12];

	if (!len || len >= sizeof(word))
		return false;
	memcpy(word, p, len);
	word[len] = 0;
	return !kstrtou32(word, 0, v);
}

/* @n numbers with commas between them, no more and no fewer */
static bool b67_be_nvm_numbers(const u8 *data, size_t size, const char *name,
			       s16 *v, unsigned int n)
{
	const char *p, *comma;
	size_t left, len;
	u32 x;

	p = b67_be_nvm_find(data, size, name, &left);
	if (!p)
		return false;
	while (n--) {
		comma = memchr(p, ',', left);
		len = comma ? comma - p : left;
		if (!comma != !n || !b67_be_nvm_number(p, len, &x) ||
		    x > U16_MAX)
			return false;
		*v++ = x;
		if (comma) {
			p += len + 1;
			left -= len + 1;
		}
	}
	return true;
}

static void b67_be_nvm_lacks(struct b67_wl *wl, const char *name)
{
	dev_warn(&wl->core->dev, "board NVM %s without a usable %s: TX power held %u dB lower\n",
		 b67_modparam_be_nvm, name, B67_BE_UNKNOWN_CUT / 4);
}

/*
 * The one number of a record. Those by radio are looked for with its number,
 * which is that of its core: each radio has records of the other one's band.
 */
static __printf(4, 5)
bool b67_be_nvm_u32(struct b67_wl *wl, const struct firmware *nvm, u32 *v,
		    const char *fmt, ...)
{
	const char *p;
	char name[32];
	size_t len;
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(name, sizeof(name), fmt, ap);
	va_end(ap);
	p = b67_be_nvm_find(nvm->data, nvm->size, name, &len);
	if (p && b67_be_nvm_number(p, len, v))
		return true;
	b67_be_nvm_lacks(wl, name);
	return false;
}

/* The parameters by width, in the order of a cell's bytes, and their ranges */
static const struct {
	const char *name;
	unsigned int ranges;
} b67_be_pa_names[2][B67_BE_PA_SETS] = {
	{ { "pa2g", 1 }, { "pa2g40", 1 }, { "pa2g20cck", 1 }, },
	{ { "pa5g", 5 }, { "pa5g40", 5 }, { "pa5g80", 5 }, { "pa5g160", 4 }, },
};

/*
 * The board of the captures. The init's tables, the calibration and the power
 * by rate are its own, so the PAs' parameters of another one do not make them
 * right: that counts as unknown, too.
 */
static const struct {
	const char *name;
	u16 val;
} b67_be_board[] = {
	{ "boardtype", 0x0acf }, { "boardrev", 0x1104 },
};

static bool b67_be_nvm_board(struct b67_wl *wl, const struct firmware *nvm)
{
	unsigned int i;
	s16 v;

	for (i = 0; i < ARRAY_SIZE(b67_be_board); i++) {
		if (!b67_be_nvm_numbers(nvm->data, nvm->size,
					b67_be_board[i].name, &v, 1)) {
			b67_be_nvm_lacks(wl, b67_be_board[i].name);
			return false;
		}
		if ((u16)v != b67_be_board[i].val) {
			dev_warn(&wl->core->dev, "board NVM %s of another board (%s 0x%04x, not 0x%04x): TX power held %u dB lower\n",
				 b67_modparam_be_nvm, b67_be_board[i].name,
				 (u16)v, b67_be_board[i].val,
				 B67_BE_UNKNOWN_CUT / 4);
			return false;
		}
	}
	return true;
}

static bool b67_be_nvm_pa(struct b67_wl *wl, const struct firmware *nvm)
{
	struct b67_phy_be *be = wl->phy_be;
	bool is_5g = !b67_band_2g(wl);
	unsigned int core, set;
	const char *base;
	char name[16];

	for (core = 0; core < B67_PHY_AX_CORES; core++)
		for (set = 0; set < B67_BE_PA_SETS; set++) {
			base = b67_be_pa_names[is_5g][set].name;
			if (!base)
				continue;
			snprintf(name, sizeof(name), "%sa%u", base, core);
			if (!b67_be_nvm_numbers(nvm->data, nvm->size, name,
						be->pa[core][set][0],
						B67_BE_PA_PARAMS *
						b67_be_pa_names[is_5g][set]
						.ranges)) {
				b67_be_nvm_lacks(wl, name);
				return false;
			}
		}
	return true;
}

/*
 * The most of a rate: the board's maxp* less the rate's *po, in 0.5 dB, less
 * the 1.5 dB that the target is above it. So are all rates of the captured
 * levels and ups [1224-power], and all that stock's code makes at 0 to 23 dBm
 * of the 64 chanspecs on a model of the registers. Which nibble is which rate's
 * is from that code, too, with one nibble after the other changed [pmap].
 */
static u8 b67_be_cap(struct b67_be_caps *caps, u32 maxp, unsigned int po)
{
	u8 cap = maxp - B67_BE_POWER_BACKOFF - 2 * po;

	caps->max = max(caps->max, cap);
	return cap;
}

/* The board's most: that of its weaker core, as both have one target */
static bool b67_be_nvm_maxp(struct b67_wl *wl, const struct firmware *nvm,
			    unsigned int range, u32 *maxp)
{
	unsigned int core;
	char name[24];
	u32 v;

	*maxp = U32_MAX;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		if (b67_band_2g(wl))
			snprintf(name, sizeof(name), "sb/1/maxp2ga%u", core);
		else
			snprintf(name, sizeof(name), "sb/0/maxp5gb%ua%u",
				 range, core);
		if (!b67_be_nvm_u32(wl, nvm, &v, "%s", name))
			return false;
		/* No cap below 0, and the target in the 7 bits of its bytes */
		if (v < B67_BE_POWER_BACKOFF + 2 * 0x1f || v > 0x7f) {
			b67_be_nvm_lacks(wl, name);
			return false;
		}
		*maxp = min(*maxp, v);
	}
	return true;
}

/* The caps of a range of the band, whose records have @band in their names */
static bool b67_be_nvm_caps(struct b67_wl *wl, const struct firmware *nvm,
			    struct b67_be_caps *caps, const char *band,
			    unsigned int range)
{
	/* By the rate's index, 6 to 54 MBit/s */
	static const u8 ofdm_mcs[8] = { 0, 0, 1, 2, 3, 4, 5, 6 };
	static const u16 tones[B67_BE_RUS] = { 106, 242, 484, 996 };
	bool is_2g = b67_band_2g(wl);
	unsigned int bw, i, k, widths = is_2g ? 2 : 4;
	u32 maxp, po, po_1k, po_4k, ru[4];

	if (!b67_be_nvm_maxp(wl, nvm, range, &maxp) ||
	    !b67_be_nvm_u32(wl, nvm, &po_1k, "sb/%u/mcs1024qam%spo", is_2g,
			    band) ||
	    !b67_be_nvm_u32(wl, nvm, &po_4k, "sb/%u/mcs4kqam%spo", is_2g,
			    band))
		return false;
	for (bw = 0; bw < widths; bw++) {
		if (!b67_be_nvm_u32(wl, nvm, &po, "sb/%u/mcsbw%u%spo", is_2g,
				    20 << bw, band))
			return false;
		/* MCS 0 to 2 have one, 3 to 9 each its own */
		for (i = 0; i < 10; i++)
			caps->mcs[bw][i] = b67_be_cap(caps, maxp, po >>
						      (i < 3 ? 0 : 4 * i - 8) &
						      0xf);
		for (i = 0; i < 2; i++) {
			k = 8 * bw + 4 * i;
			caps->mcs[bw][10 + i] = b67_be_cap(caps, maxp,
							   po_1k >> k & 0xf);
			caps->mcs[bw][12 + i] = b67_be_cap(caps, maxp,
							   po_4k >> k & 0xf);
		}
		for (i = 0; i < 8; i++)
			caps->ofdm[bw][i] = caps->mcs[bw][ofdm_mcs[i]];
	}
	for (k = 0; k < (is_2g ? B67_BE_RU_484 : B67_BE_RUS); k++) {
		for (i = 0; i < ARRAY_SIZE(ru); i++)
			if (!b67_be_nvm_u32(wl, nvm, &ru[i], "ru%uppr_%s_%u",
					    tones[k], is_2g ? "2g" : "5g", i))
				return false;
		/* Four bits each to MCS 5, then three of five bits a record */
		for (i = 0; i < 6; i++)
			caps->ru[k][i] = b67_be_cap(caps, maxp, ru[0] >>
						    (i < 3 ? 0 : 4 * i - 8) &
						    0xf);
		for (; i < B67_BE_MCS; i++)
			caps->ru[k][i] = b67_be_cap(caps, maxp, ru[i / 3 - 1] >>
						    5 * (i % 3) & 0x1f);
	}
	if (!is_2g)
		return true;
	for (bw = 0; bw < 2; bw++) {
		if (!b67_be_nvm_u32(wl, nvm, &po, "sb/1/cckbw20%s2gpo",
				    bw ? "ul" : ""))
			return false;
		for (i = 0; i < 4; i++)
			caps->cck[bw][i] = b67_be_cap(caps, maxp,
						      po >> 4 * i & 0xf);
	}
	/* OFDM at 20 MHz: 6 and 9, 12 and 18 MBit/s have one each [I] */
	if (!b67_be_nvm_u32(wl, nvm, &po, "sb/1/ofdmlrbw202gpo"))
		return false;
	for (i = 0; i < 4; i++)
		caps->ofdm[0][i] = b67_be_cap(caps, maxp,
					      po >> 4 * (i / 2) & 0xf);
	if (!b67_be_nvm_u32(wl, nvm, &po, "sb/1/dot11agofdmhrbw202gpo"))
		return false;
	for (i = 0; i < 4; i++)
		caps->ofdm[0][4 + i] = b67_be_cap(caps, maxp,
						  po >> 4 * i & 0xf);
	return true;
}

/* None for a rate; of all together, 0 dBm */
static void b67_be_caps_none(struct b67_phy_be *be)
{
	unsigned int i;

	memset(be->caps, 0x7f, sizeof(be->caps));
	for (i = 0; i < ARRAY_SIZE(be->caps); i++)
		be->caps[i].max = 0;
}

/* At the probe. Without all of them the board counts as unknown. */
void b67_phy_be_power_init(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	const struct firmware *nvm;

	be->pa_known = false;
	b67_be_caps_none(be);
	if (firmware_request_nowarn(&nvm, b67_modparam_be_nvm,
				    &wl->core->dev)) {
		dev_warn(&wl->core->dev, "no board NVM %s: TX power held %u dB lower\n",
			 b67_modparam_be_nvm, B67_BE_UNKNOWN_CUT / 4);
		return;
	}
	be->pa_known = b67_be_nvm_board(wl, nvm) && b67_be_nvm_pa(wl, nvm);
	if (be->pa_known && b67_band_2g(wl))
		be->pa_known = b67_be_nvm_caps(wl, nvm, &be->caps[0], "2g", 0);
	else if (be->pa_known)
		be->pa_known = b67_be_nvm_caps(wl, nvm, &be->caps[0], "5gl",
					       0) &&
			       b67_be_nvm_caps(wl, nvm, &be->caps[1], "5gx2",
					       4);
	if (!be->pa_known)
		b67_be_caps_none(be);
	release_firmware(nvm);
}

/* Whether a chanspec is of the last of the NVM's ranges of the 5 GHz band */
static bool b67_be_last_range(u16 chanspec)
{
	return !b67_chanspec_2g(chanspec) && (chanspec & 0x00ff) >= 149;
}

const struct b67_be_caps *b67_phy_be_caps(const struct b67_wl *wl, u16 chanspec)
{
	return &wl->phy_be->caps[b67_be_last_range(chanspec)];
}

/*
 * Of a part of the width, from 26 tones (0) by twos to twice 996 (6): the one
 * that is all of the chanspec's width has the caps of that width. 996 tones on
 * a channel of 20 or 40 MHz, where there are none, have those of 80 MHz, as in
 * stock.
 */
const u8 *b67_phy_be_ru_caps(const struct b67_be_caps *caps, unsigned int bw,
			     unsigned int ru)
{
	static const u8 kind[] = {
		B67_BE_RU_106, B67_BE_RU_106, B67_BE_RU_106, B67_BE_RU_242,
		B67_BE_RU_484, B67_BE_RU_996, B67_BE_RU_996,
	};

	if (ru == bw + 3)
		return caps->mcs[bw];
	if (ru == 5 && bw < 2)
		return caps->mcs[2];
	return caps->ru[kind[ru]];
}

/*
 * The cap of byte @i of a word of the memory of the power by rate, or 0x7f:
 * all that is not the plain power of a rate [pmap]. MCS 14 and 15 have that of
 * MCS 0.
 */
u8 b67_phy_be_ppr_cap(const struct b67_be_caps *caps, unsigned int bw,
		      unsigned int word, unsigned int i)
{
	/* Two or more parts for one station: 52 + 26, 106 + 26, 484 + 242.. */
	static const u8 multi[] = {
		B67_BE_RU_106, B67_BE_RU_106, B67_BE_RU_484, B67_BE_RU_996,
		B67_BE_RU_996,
	};
	const u8 *cap;

	if (!word)
		return caps->cck[!!bw][i];
	if (word <= 0x08)
		return caps->ofdm[(word - 1) / 2][(word - 1) % 2 * 4 + i];
	if (word <= 0x20) {			/* HT and VHT, then HE */
		word -= 0x09;
		cap = caps->mcs[word / 3 % 4];
		i += word % 3 * 4;
	} else if (word <= 0x35) {
		word -= 0x21;
		cap = b67_phy_be_ru_caps(caps, bw, word / 3);
		i += word % 3 * 4;
	} else if (word == 0x36) {
		cap = caps->mcs[0];
	} else if (word == 0x37) {
		cap = caps->ru[B67_BE_RU_106];
	} else if (word >= 0x180 && word <= 0x18f) {	/* EHT */
		word -= 0x180;
		cap = caps->mcs[word / 4];
		i += word % 4 * 4;
	} else if (word >= 0x194 && word <= 0x1af) {
		word -= 0x194;
		cap = b67_phy_be_ru_caps(caps, bw, word / 4);
		i += word % 4 * 4;
	} else if (word >= 0x1b4 && word <= 0x1c7) {
		word -= 0x1b4;
		cap = caps->ru[multi[word / 4]];
		i += word % 4 * 4;
	} else {
		return 0x7f;
	}
	return cap[i < B67_BE_MCS ? i : 0];
}

/*
 * The power in 0.25 dBm of the detector's reading @i, each division towards 0.
 * So are all 138240 bytes of the tables that the stock driver loads in three
 * captures, at 9 chanspecs, from this board's parameters, and all that it makes
 * from 15 random sets of them on a model of the registers. A cell that is not
 * would disprove it.
 */
static u8 b67_be_est_power(const s16 *p, int i)
{
	int v = 128 * p[0] + i * p[1] / 2 + i * i * p[2] / 128 +
		i * p[3] / (i - B67_BE_EST_CELLS);

	return clamp(v / 8192, -128, 127);
}

/*
 * The tables of a chanspec, with the MAC suspended and the loop off: those of
 * core 0 are 0x40 and 0x59, of core 1 0x60 and 0x79. A cell has the power as
 * at 20, 40, 80 and 160 MHz, then 20 MHz again; at 2.4 GHz CCK's stands for
 * the two widest. The ranges of 5 GHz: the first is that of the channels 36
 * to 48, the last that of 149 to 165. The ones between are not used.
 */
void b67_phy_be_power_tables(struct b67_wl *wl)
{
	static const u16 ids[B67_PHY_AX_CORES][2] = {
		{ 0x0040, 0x0059 }, { 0x0060, 0x0079 },
	};
	struct b67_phy_be *be = wl->phy_be;
	bool is_2g = b67_chanspec_2g(be->chanspec);
	unsigned int range = 0, core, i;
	const s16 (*pa)[B67_BE_PA_RANGES][B67_BE_PA_PARAMS];
	u8 wide;
	u16 *w;

	if (b67_be_last_range(be->chanspec))
		range = 4;
	for (core = 0; core < B67_PHY_AX_CORES; core++) {
		pa = be->pa[core];
		w = be->est;
		for (i = 0; i < B67_BE_EST_CELLS; i++) {
			if (is_2g)
				wide = b67_be_est_power(pa[2][0], i);
			else if (range)		/* No 160 MHz there */
				wide = 0;
			else
				wide = b67_be_est_power(pa[3][0], i);
			*w++ = b67_be_est_power(pa[0][range], i) |
			       b67_be_est_power(pa[1][range], i) << 8;
			*w++ = b67_be_est_power(pa[2][range], i) | wide << 8;
			*w++ = b67_be_est_power(pa[0][range], i);
		}
		for (i = 0; i < 2; i++)
			b67_phy_be_table(wl, 2 << 12 | ids[core][i], 0,
					 B67_BE_EST_CELLS, be->est);
	}
}
