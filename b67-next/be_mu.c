// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's 802.11be cores: soundings
 *
 * The microcode does an SU sounding by itself, before a frame whose rate entry
 * is beamformed, of a station whose link record says how (b67_txrec_link_bf()):
 * it takes one of 16 places of the steering memory for the station, and sounds
 * it again once what is there is older than the period here [its code]. The CM7
 * has no part in that.
 *
 * [T] is a record of the capture of 1223-1803. The names of the counters are
 * the stock driver's.
 */

#include <linux/kernel.h>
#include <linux/seq_file.h>

#include "b67.h"
#include "be.h"
#include "main.h"

/* Shared memory: the period of a station's soundings in us, 32 bits */
#define B67_SHM_BE_SOUND_US		0x045C
#define  B67_BE_SOUND_US		(100 << 10)
/* The streams of an NDP, less 1 [the stock driver's code] */
#define B67_SHM_BE_SOUND_NSTS		0x0462

/* At the up, after the PHY's init [T wl0 #167838-167886, wl1 #340231-340268] */
void b67_be_mu_words(struct b67_wl *wl)
{
	if (!wl->be_txbf)
		return;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_US,
			B67_BE_SOUND_US & 0xFFFF);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_US + 2,
			B67_BE_SOUND_US >> 16);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_NSTS, 1);
}

/* With the wiphy lock, while the core is up: counters of 16 bits */
void b67_be_mu_dump(struct b67_wl *wl, struct seq_file *m)
{
	static const struct {
		const char *name;
		u16 offset;
	} shm[] = {
		{ "NDPAs sent (txndpa)", 0x1BDC },
		{ "NDPs sent (txndp)", 0x1BDE },
		{ "to VHT stations", 0x3774 },
		{ "to HE stations", 0x377A },
		{ "reports received (rxsf)", 0x1BEC },
		{ "reports with an error (rxsferr)", 0x337A },
		{ "steering taken from reports (bfd_dn)", 0x1C28 },
		{ "steering failed (bfd_fl)", 0x1C2A },
		{ "beamformed frames (txbfm)", 0x1BE6 },
	};
	unsigned int i;

	seq_printf(m, "beamforming %s\n",
		   !wl->be_txbf ? "off (ax_txbf)" :
		   READ_ONCE(wl->watch.txbf_off) ? "off after a stall" : "on");
	for (i = 0; i < ARRAY_SIZE(shm); i++)
		seq_printf(m, "%s: %u\n", shm[i].name,
			   b67_shm_read16(wl, B67_SHM_SHARED, shm[i].offset));
}
