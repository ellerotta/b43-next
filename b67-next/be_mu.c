// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's 802.11be cores: beamforming and DL OFDMA
 *
 * The microcode does an SU sounding by itself, before a frame whose rate entry
 * is beamformed, of a station whose link record says how (b67_txrec_link_bf()):
 * it takes one of 16 places of the steering memory for the station, and sounds
 * it again once what is there is older than the period here [its code]. The CM7
 * has no part in that.
 *
 * The CM7 schedules DL OFDMA [its code]: among the queues of an access category
 * that have frames it looks for stations whose link records have the bits of a
 * user, at one width, whose first rate entry is of HE at that width, takes up to
 * the users that the width may have, and gives each the RU of the table here
 * for their number. The queues, the frames and their headers are as without.
 *
 * [T] is a record of the capture of 1223-1803. The names of the counters are
 * the stock driver's.
 */

#include <linux/kernel.h>
#include <linux/seq_file.h>

#include "b67.h"
#include "be.h"
#include "main.h"
#include "txrec.h"

/* Shared memory: the period of a station's soundings in us, 32 bits */
#define B67_SHM_BE_SOUND_US		0x045C
#define  B67_BE_SOUND_US		(100 << 10)
/* The streams of an NDP, less 1 [the stock driver's code] */
#define B67_SHM_BE_SOUND_NSTS		0x0462

/*
 * Shared memory of the CM7. The RUs of the users of an HE MU PPDU, for each
 * number of them and each width, are there twice: which of the two the CM7
 * takes is not known.
 */
#define B67_SHMX_MU_SOUND		0x0068
#define B67_SHMX_MSCHED			0x0F58
#define B67_SHMX_MSCHED_MAX		0x12DA	/* The most users, by width */
#define B67_SHMX_MSCHED_MIN		0x12E4	/* The fewest, in two words */
#define B67_SHMX_MSCHED_BYTES		0x5342	/* [I] of a user's frames */
#define B67_SHMX_MSCHED_RU		0x9400
#define B67_SHMX_MSCHED_RU_2		0x9A00
#define  B67_MSCHED_RU_STEP		0x0180	/* Of a width */

/*
 * Without soundings of the CM7's own: those are of MU-MIMO, which has no users
 * here, but the stock driver has them on, and with them it ran DL OFDMA. The
 * table for 160 MHz is another one and is not here, nor are users of that width.
 */
static void b67_be_dl_words(struct b67_wl *wl)
{
	/* From B67_SHMX_MU_SOUND on */
	static const u16 sound[] = {
		0x00C8, 0x0001, 0x0001, 0x0002, 0x0004, 0x0010, 0x0000, 0x0000,
		0x0014, 0x0002, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x001E,
	};
	/* At 20, 40, 80 and 160 MHz */
	static const u16 max_users[] = { 0, 4, 4, 4 };
	/* The scheduler's word grows: its policy, then how users acknowledge */
	static const u16 msched[] = { 0x0005, 0x0105, 0x0145 };
	unsigned int i, bw, users, user;
	u16 at, ru;

	/* [T wl0 #167846-167864] */
	b67_shmx_write16(wl, B67_SHMX_HOSTF2, 0x0003);
	b67_shmx_write16(wl, B67_SHMX_HOSTF3, 0x0601);
	for (i = 0; i < ARRAY_SIZE(sound); i++)
		b67_shmx_write16(wl, B67_SHMX_MU_SOUND + 2 * i, sound[i]);
	/* [T wl0 #168161-168181] */
	b67_shmx_write16(wl, B67_SHMX_MSCHED, 0x0001);
	b67_shmx_write16(wl, B67_SHMX_HOSTF2, 0x0033);
	b67_shmx_write16(wl, B67_SHMX_HOSTF3, 0x0607);
	for (i = 0; i < ARRAY_SIZE(max_users); i++)
		b67_shmx_write16(wl, B67_SHMX_MSCHED_MAX + 2 * i,
				 max_users[i]);
	b67_shmx_write16(wl, B67_SHMX_MSCHED_MIN, 2);
	b67_shmx_write16(wl, B67_SHMX_MSCHED_MIN + 2, 2);
	for (i = 0; i < ARRAY_SIZE(msched); i++)
		b67_shmx_write16(wl, B67_SHMX_MSCHED, msched[i]);
	b67_shmx_write16(wl, B67_SHMX_MSCHED_BYTES, 3000);
	b67_shmx_write16(wl, B67_SHMX_MSCHED_BYTES + 2, 1000);
	b67_shmx_write16(wl, B67_SHMX_HOSTF1, 0x01C4);
	/* [T wl0 #168187-169749, but for the last quarter] */
	for (bw = 0; bw < 3; bw++)
		for (users = 1; users <= 16; users++)
			for (user = 0; user < (users <= 8 ? 8 : 16); user++) {
				at = bw * B67_MSCHED_RU_STEP + 2 * user +
				     (users <= 8 ? 16 * (users - 1) :
						   128 + 32 * (users - 9));
				ru = b67_txrec_ru(bw, users, user);
				b67_shmx_write16(wl, B67_SHMX_MSCHED_RU + at,
						 ru);
				b67_shmx_write16(wl, B67_SHMX_MSCHED_RU_2 + at,
						 ru);
			}
}

/* At the up, after the PHY's init: what the stock driver writes there */
void b67_be_mu_words(struct b67_wl *wl, bool dlofdma)
{
	/* [T wl0 #167838-167875, wl1 #340231-340268] */
	if (wl->be_txbf) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_US,
				B67_BE_SOUND_US & 0xFFFF);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_US + 2,
				B67_BE_SOUND_US >> 16);
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_BE_SOUND_NSTS, 1);
	}
	if (dlofdma)
		b67_be_dl_words(wl);
}

struct b67_be_count {
	const char *name;
	u16 offset;
};

static const struct b67_be_count b67_be_counts[] = {
	{ "NDPAs sent (txndpa)", 0x1BDC },
	{ "NDPs sent (txndp)", 0x1BDE },
	{ "to VHT stations", 0x3774 },
	{ "to HE stations", 0x377A },
	{ "reports received (rxsf)", 0x1BEC },
	{ "reports with an error (rxsferr)", 0x337A },
	{ "steering taken from reports (bfd_dn)", 0x1C28 },
	{ "steering failed (bfd_fl)", 0x1C2A },
	{ "beamformed frames (txbfm)", 0x1BE6 },
	{ "block acks in answer to HE MU PPDUs (rxhetbba)", 0x3350 },
};

/* In the CM7's shared memory */
static const struct b67_be_count b67_be_counts_x[] = {
	{ "HE MU PPDUs queued (ofqadd)", 0x00B0 },
	{ "HE MU PPDUs done (ofqdel)", 0x00B6 },
	{ "HE MU PPDUs given to the microcode (m2vru)", 0x00E8 },
	{ "HE MU PPDUs taken back (v2mru)", 0x00EA },
	{ "soundings of the CM7's (m2vsnd)", 0x009A },
	{ "soundings of the CM7's that failed (musndfail)", 0x0092 },
	{ "feedback asked by trigger (m2vcqi)", 0x00F8 },
};

/* With the wiphy lock, while the core is up: counters of 16 bits */
void b67_be_mu_dump(struct b67_wl *wl, struct seq_file *m)
{
	unsigned int i;

	seq_printf(m, "beamforming %s\n",
		   !wl->be_txbf ? "off (ax_txbf)" :
		   READ_ONCE(wl->watch.txbf_off) ? "off after a stall" : "on");
	for (i = 0; i < ARRAY_SIZE(b67_be_counts); i++)
		seq_printf(m, "%s: %u\n", b67_be_counts[i].name,
			   b67_shm_read16(wl, B67_SHM_SHARED,
					  b67_be_counts[i].offset));
	for (i = 0; i < ARRAY_SIZE(b67_be_counts_x); i++)
		seq_printf(m, "%s: %u\n", b67_be_counts_x[i].name,
			   b67_shmx_read16(wl, b67_be_counts_x[i].offset));
}
