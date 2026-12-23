// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's TX power on this board: the tables that turn the reading of
 * the power detector into the power
 *
 * The power loop holds the estimated power at the target, so a wrong table is
 * a wrong power. The tables come from four parameters of each PA, band and
 * width, which the board's NVM has (pa2g*, pa5g*). It is a file of the image:
 * records name=value, each with a NUL.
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

/* @n numbers with commas between them, no more and no fewer */
static bool b67_be_nvm_numbers(const u8 *data, size_t size, const char *name,
			       s16 *v, unsigned int n)
{
	const char *p, *comma;
	size_t left, len;
	char word[8];
	u16 x;

	p = b67_be_nvm_find(data, size, name, &left);
	if (!p)
		return false;
	while (n--) {
		comma = memchr(p, ',', left);
		len = comma ? comma - p : left;
		if (!len || len >= sizeof(word) || !comma != !n)
			return false;
		memcpy(word, p, len);
		word[len] = 0;
		if (kstrtou16(word, 0, &x))
			return false;
		*v++ = x;
		if (comma) {
			p += len + 1;
			left -= len + 1;
		}
	}
	return true;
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
			dev_warn(&wl->core->dev, "board NVM %s without a usable %s: TX power held %u dB lower\n",
				 b67_modparam_be_nvm, b67_be_board[i].name,
				 B67_BE_UNKNOWN_CUT / 4);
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

/* At the probe. Without all of them the board counts as unknown. */
void b67_phy_be_power_init(struct b67_wl *wl)
{
	struct b67_phy_be *be = wl->phy_be;
	const struct firmware *nvm;
	unsigned int core, set;
	bool is_5g = !b67_band_2g(wl);
	const char *base;
	char name[16];

	be->pa_known = false;
	if (firmware_request_nowarn(&nvm, b67_modparam_be_nvm,
				    &wl->core->dev)) {
		dev_warn(&wl->core->dev, "no board NVM %s: TX power held %u dB lower\n",
			 b67_modparam_be_nvm, B67_BE_UNKNOWN_CUT / 4);
		return;
	}
	if (!b67_be_nvm_board(wl, nvm)) {
		release_firmware(nvm);
		return;
	}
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
				dev_warn(&wl->core->dev, "board NVM %s without a usable %s: TX power held %u dB lower\n",
					 b67_modparam_be_nvm, name,
					 B67_BE_UNKNOWN_CUT / 4);
				release_firmware(nvm);
				return;
			}
		}
	release_firmware(nvm);
	be->pa_known = true;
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

	if (!is_2g && (be->chanspec & 0x00ff) >= 149)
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
