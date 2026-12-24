// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The BCM6764's 802.11be cores: beamforming and OFDMA
 *
 * The microcode does an SU sounding by itself, before a frame whose rate entry
 * is beamformed, of a station whose link record says how (b67_txrec_link_bf()):
 * it takes one of 16 places of the steering memory for the station, and sounds
 * it again once what is there is older than the period here [its code]. The CM7
 * has no part in that. The stock driver sounded a station of one stream so,
 * at 20 MHz, all of whose rates were beamformed, and none of two streams [L].
 * A user of DL OFDMA with such rates was sounded by the CM7, every 1.6 s, with
 * nothing more from the host than its link record [L, T4 wl0].
 *
 * The CM7 schedules DL OFDMA [its code]: among the queues of an access category
 * that have frames it looks for stations whose link records have the bits of a
 * user, at one width, whose first rate entry is of HE at that width, takes up
 * to the users that the width may have, and gives each the RU of the table here
 * for their number. The queues, the frames and their headers are as without.
 *
 * It makes the triggers of UL OFDMA too, for the stations that the host takes
 * in with a descriptor on a queue of its own (xmit.c b67_be_ul_frame()).
 *
 * [T] is a record of the capture of 1223-1803, [T4] the capture of 1224, [L]
 * its dumps. The names of the counters are the stock driver's.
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

/* UL OFDMA: umsched's block, as the AX cores have it at PSM-X 0x1778 */
#define B67_SHMX_USCHED			0x1190
#define B67_SHMX_USCHED_UNK_0BE		0x124E	/* A word for each user */
#define B67_SHMX_USCHED_UNK_032		0x11C2	/* B67_UL_UNK_17AA */
#define B67_SHMX_USCHED_MIN		0x11C8	/* The fewest users */
#define B67_SHMX_USCHED_CHANSPEC	0x11CC
#define B67_SHMX_USCHED_USERS		0x0028	/* The CM7's places for them */
#define B67_SHMX_USCHED_MAX		0x12EC	/* The most in a trigger */
#define B67_SHMX_USCHED_RATE_UNK	0x15A8
#define B67_SHMX_BSSES			0x1922

/*
 * With the words of the CM7's soundings, of users with beamformed rates. The
 * table for 160 MHz is another one and is not here, nor are users of that
 * width.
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

/*
 * [T wl0 #169754-169870, #553508, wl1 #342147-342263]: the scheduler of UL
 * OFDMA, without a user. The CM7 schedules none while the chanspec here is not
 * the one that it is on [its code].
 */
static void b67_be_ul_words(struct b67_wl *wl)
{
	static const u16 usched[] = {
		0x2024, 0x0000, 0xFFFF, 0x1504, 0x0005, 0x0000, 0x0000, 0x0001,
		0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	};
	/* From 20 MHz on, one word of 320 MHz too */
	static const u16 max_users[] = { 1, 4, 4, 4, 4 };
	static const struct {
		u16 offset;
		u16 value;
	} unk[] = {
		{ 0x12E8, 0x0003 }, { 0x0190, 0x0206 }, { 0x5350, 0xFAE0 },
		{ 0x5352, 0xFBA0 }, { 0x534C, 0x0004 }, { 0x534E, 0x0008 },
		{ 0x1302, 0x0001 }, { 0x118E, 0x0001 }, { 0x15A4, 0x0001 },
	};
	unsigned int i;

	b67_shmx_write16(wl, B67_SHMX_HOSTF1,
			 b67_shmx_read16(wl, B67_SHMX_HOSTF1) |
			 B67_UL_X_016_ON);
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_HOSTF5,
			b67_shm_read16(wl, B67_SHM_SHARED,
				       B67_SHM_SH_HOSTF5) |
			B67_UL_HOSTF5_ON);
	for (i = 0; i < ARRAY_SIZE(usched); i++)
		b67_shmx_write16(wl, B67_SHMX_USCHED + 2 * i, usched[i]);
	for (i = 0; i < 32; i++)
		b67_shmx_write16(wl, B67_SHMX_USCHED_UNK_0BE + 2 * i, 0);
	b67_shmx_write16(wl, B67_SHMX_USCHED_UNK_032, B67_UL_UNK_17AA);
	b67_be_ul_chanspec(wl, wl->chanspec);
	b67_shmx_write16(wl, B67_SHMX_USCHED_MIN, B67_UL_USERS_MIN);
	b67_shmx_write16(wl, B67_SHMX_USCHED_USERS, 32);
	for (i = 0; i < ARRAY_SIZE(max_users); i++)
		b67_shmx_write16(wl, B67_SHMX_USCHED_MAX + 2 * i,
				 max_users[i]);
	for (i = 0; i < ARRAY_SIZE(unk); i++)
		b67_shmx_write16(wl, unk[i].offset, unk[i].value);
	for (i = 0; i < 32; i++)
		b67_shmx_write16(wl, B67_SHMX_USCHED_RATE_UNK + 2 * i, 0);
	b67_shmx_write16(wl, B67_SHMX_BSSES, 16);
}

/* With each chanspec of a core that is up; [the stock driver's code] */
void b67_be_ul_chanspec(struct b67_wl *wl, u16 chanspec)
{
	if (b67_ulofdma(wl))
		b67_shmx_write16(wl, B67_SHMX_USCHED_CHANSPEC, chanspec);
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
	if (b67_ulofdma(wl))
		b67_be_ul_words(wl);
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
	{ "triggers sent (txtrig)", 0x334E },
	{ "MPDUs of a triggered station (rxmydtinrsp)", 0x3358 },
	{ "QoS nulls in answer to triggers (rxtbqnull)", 0x3370 },
	{ "block acks of HE TB PPDUs to several stations (txbamsta)", 0x3354 },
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
