// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The TX records of the 802.11ax cores
 *
 * The TX header has no rate: the microcode takes it, and what it knows about
 * the receiver, from records the driver keeps in the second slave port of the
 * 802.11 core, by the slot number in the header. Each record is an image that
 * the M2M DMA core copies there as a whole.
 *
 * The 802.11be cores (rev 139 and 140) have the same scheme with 512 slots, at
 * other addresses (struct b67_rec_map), and other places of the same fields
 * (b67_rate_words_be(), b67_link_words_be()). A link record of a station still
 * waits for a command, which the CM7 takes in place of the second PSM, by the
 * same register and by shared memory X, which that core has at an address of
 * its own. [T2] is the second capture, with multi-link off.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "b67.h"
#include "beacon.h"
#include "main.h"
#include "rx.h"
#include "m2m.h"
#include "phy_ax.h"
#include "plcp.h"
#include "rc.h"
#include "txrec.h"
#include "xmit.h"

static bool modparam_ax_rec_rate = true;
module_param_named(ax_rec_rate, modparam_ax_rec_rate, bool, 0644);
MODULE_PARM_DESC(ax_rec_rate,
		 "Load the rate record of the fixed-rate slot (test)");

static bool modparam_ax_rec_link = true;
module_param_named(ax_rec_link, modparam_ax_rec_link, bool, 0644);
MODULE_PARM_DESC(ax_rec_link,
		 "Load the link record of the fixed-rate slot, at the up (test)");

static ushort modparam_ax_rec_link_key = B67_KEYW_NO_GROUP;
module_param_named(ax_rec_link_key, modparam_ax_rec_link_key, ushort, 0644);
MODULE_PARM_DESC(ax_rec_link_key,
		 "Key word of that record: 0x7fe5 as before a group key, 0xe025 as with one of CCMP (test)");

/*
 * HE at 3.2 us with the 4x LTF: the stock driver's rate control never writes it
 * (rates-vht-he.md 10.6 [M]), and only its forced entries have it (rates-ax.md
 * 2 E16, 11 [M]). Read at the load: without it, rate control takes it of the
 * user's mask alone (b67_rc_he_gis()).
 */
static bool modparam_ax_he32;
module_param_named(ax_he32, modparam_ax_he32, bool, 0444);
MODULE_PARM_DESC(ax_he32,
		 "802.11ax: HE rates with the 3.2 us GI and the 4x LTF in rate control, without a mask of them (default off)");

static bool modparam_ax_rec_unk256 = true;
module_param_named(ax_rec_unk256, modparam_ax_rec_unk256, bool, 0644);
MODULE_PARM_DESC(ax_rec_unk256,
		 "Load the 256-byte records, at the up (test)");

#define B67_REC_WORDS_MAX		64
#define B67_RECS_MAX			8

/*
 * The names are the specification's inferences: 168 bytes whose word 0 counts
 * the copies, and 64 bytes or the first 48 of them.
 */
enum b67_rec_type {
	B67_REC_RATE,
	B67_REC_LINK,
	B67_REC_TYPES
};

static const char * const b67_rec_names[B67_REC_TYPES] = {
	[B67_REC_RATE]		= "rate",
	[B67_REC_LINK]		= "link",
};

#define B67_REC_RATE_WORDS		(168 / 4)
#define B67_REC_LINK_WORDS		(64 / 4)
#define B67_REC_LINK_PART_WORDS		(48 / 4)
#define B67_REC_UNK256_WORDS		(256 / 4)
/* Of the 802.11be cores: the copies' length [T2 wl1 #2220242, #2222519] */
#define B67_REC_BE_LINK_WORDS		(0x68 / 4)
#define B67_REC_BE_LINK_PART_WORDS	(0x60 / 4)

/* The records' places in the second slave port, or in its successor */
#define B67_SP1_RATE(slot)		(0xC0000 + 0x100 * (slot))
#define B67_LINK_SLOTS			(B67_SLOT_MBSS + B67_MBSS_AX)
#define B67_SP1_UNK256			0xCFA00
#define B67_BE_REC_WINDOW		0x4000000
#define B67_BE_REC_SLOTS		0x200

struct b67_rec_map {
	u32 m2m;		/* In the addresses of the M2M core's engine */
	u32 window;		/* In the window of the bus */
	u32 link;		/* Of the first slot's link record */
	u32 link_step;		/* To that of the next */
	u16 slots;		/* With a link record */
	u8 link_words;
	u8 link_part_words;
	u16 shmx_linked;	/* 1 after each copy of a link record */
	u16 shmx_cmd;
};

static const struct b67_rec_map b67_rec_map_ax = {
	.m2m		= B67_M2M_D11_SP1,
	.window		= B67_SP1_WINDOW,
	.link		= 0xD0000,
	.link_step	= 0x40,
	.slots		= B67_LINK_SLOTS,
	.link_words	= B67_REC_LINK_WORDS,
	.link_part_words = B67_REC_LINK_PART_WORDS,
	.shmx_linked	= 0x00F6,
	.shmx_cmd	= 0x01C0,
};

/*
 * [T wl1 #302545-306643, #394695, #1149650]; the words of shared memory X
 * [T2 wl1 #2220228-2220231, #2220244]
 *
 * [pmap]: the stock driver's functions run on a model of the registers and the
 * memory of the running driver, with one input changed, and what moved then.
 */
static const struct b67_rec_map b67_rec_map_be = {
	.m2m		= B67_M2M_D11_SP1_BE,
	.window		= B67_BE_REC_WINDOW,
	.link		= 0xE0000,
	.link_step	= 0x80,
	.slots		= B67_BE_REC_SLOTS,
	.link_words	= B67_REC_BE_LINK_WORDS,
	.link_part_words = B67_REC_BE_LINK_PART_WORDS,
	.shmx_linked	= 0x00FE,
	.shmx_cmd	= 0x02E8,
};
/*
 * The schedule ring of individual TWT: LinkMem slots 252-255, past those of
 * the stations and BSSes, 36 bytes each (records.md 3, mac/sr-twt.md 3.10.2
 * [M]). A record names its service period's start: word 0 has bit 16 (valid,
 * inferred) and bits 28:13 of the start's TSF; word 1 the trigger (bit 0)
 * and announced (bit 1) bits; the other words are 0. 0 is an empty record.
 */
#define B67_TWT_RING_SLOT0		252
#define B67_TWT_RING_WORDS		(36 / 4)
#define B67_TWT_REC_W0_VALID		BIT(16)
#define B67_TWT_REC_W0_START		GENMASK(15, 0)
#define B67_TWT_REC_W1_TRIGGER		BIT(0)
#define B67_TWT_REC_W1_ANNOUNCED	BIT(1)
/* 0 of a member in slot 0, 1 of one in slot 1: its slot by these two [I] */
#define B67_TWT_REC_W1_SLOT		GENMASK(15, 8)

/*
 * The rate record: a word that counts the copies, from any start and modulo
 * 16, and four entries of 32 bytes.
 */
#define B67_RATE_COUNT			0x0000000F	/* In word 0 */
#define B67_RATE_ENTRIES		B67_STA_RATES
#define B67_RATE_ENTRY_WORDS		8
/* An entry's RTS/CTS control: how the frame is protected, and where it ends */
#define B67_RATE_CTL_OFDM		BIT(0)		/* An RTS/CTS of OFDM */
#define B67_RATE_CTL_USE_RTS		BIT(2)
#define B67_RATE_CTL_CCK_11		BIT(4)		/* An RTS/CTS of CCK 11 MBit/s */
#define B67_RATE_CTL_LAST		BIT(5)		/* Last of the rates */
#define B67_RATE_CTL_BF			BIT(7)		/* Beamformed */
#define B67_RATE_CTL_RTS_RATE		GENMASK(11, 8)	/* As in a PLCP header */
#define B67_RATE_CTL_VHT_BF		GENMASK(15, 12)	/* VHT's beamformed: 1 */
/* Of the 802.11be cores: LDPC of EHT, whose PLCP does not say it [pmap] */
#define B67_RATE_CTL_BE_EHT_LDPC	BIT(12)
/* Word 0: that and the PLCP header's first two bytes */
#define B67_RATE_W0_CTL			GENMASK(15, 0)
#define B67_RATE_W0_PLCP		GENMASK(31, 16)
/* Word 2: PHY control, as the other cores' TX header has it */
#define B67_RATE_W2_FORMAT		GENMASK(2, 0)
#define B67_RATE_W2_UNK			BIT(6)
#define B67_RATE_W2_SHORT		BIT(7)		/* Short preamble (inferred) */
#define B67_RATE_W2_RATE		GENMASK(15, 8)
#define B67_RATE_W2_BW			GENMASK(17, 16)
#define B67_RATE_W2_SUBBAND		GENMASK(23, 18)
/* Words 3 to 7: the cores, and the power */
#define B67_RATE_W3_CORES		GENMASK(7, 0)
#define B67_RATE_W3_POWER		GENMASK(31, 16)
#define B67_RATE_W4_POWER		GENMASK(15, 0)
#define B67_RATE_W6_UNK			3
#define B67_RATE_POWER_NONE		0x7E		/* At a bandwidth */

/* Of the CCK PLCP header the entries set; the SIG fields are plcp.h's */
#define B67_CCK_LOCKED			0x0400		/* The SERVICE byte */

/* The link record */
#define B67_LINK_W0			0x80008000	/* Bits 3:0: BSS index */
#define  B67_LINK_W0_BSS_5G		4	/* The first of 5 GHz; 0 of 2.4 GHz */
#define  B67_LINK_W0_START		0x00000020	/* A station's first copy */
#define  B67_LINK_W0_COLOR		GENMASK(13, 8)	/* HE: of the BSS */
#define  B67_LINK_W0_AID		GENMASK(23, 16)	/* Its low byte */
/* Of HT too: 0x0008 of the upper half at 40 MHz */
#define B67_LINK_W1_BW			GENMASK(20, 19)
/* HE: B67_OM_*, with the bandwidth (records.md 3 [M]); above it unknown */
#define B67_LINK_W1_OM			GENMASK(27, 16)
#define B67_LINK_W1_HE			0xF0000000
/*
 * Of word 2: limits of a station's A-MPDUs (inferred). There are two: that of
 * the records with up to 97.5 MBit/s as the first rate, which would be 16
 * MPDUs, and that of the faster ones.
 */
#define B67_LINK_W2_AGG_LOW		0x04000000
#define B67_LINK_W2_AGG_HIGH		0x10000000
/*
 * Words 3 to 6 have a block ack field of each TID, the halfword at byte
 * 0xc + 2 * TID: 0 before its session, set from the copy before its BAR on
 * (records.md 3, Q43). Its high byte is 0x3f, 0x0f with the limits of the slow
 * rates (tx.md 10.5, of TID 0; of the others inferred), whatever the window.
 * The low byte is the session's window less 1: 0x3f at 64, 0x0f at 16, the
 * only ones captured (rates-ax.md 7, session 6f [M], of TID 0); of the other
 * windows and TIDs the same is inferred. The MAC ends the A-MPDUs at the
 * window (inferred: stock's had 16 MPDUs at most at 16 [M]); no register or
 * SHM word has it (6f [M]).
 */
#define B67_LINK_BA			3	/* Of TIDs 0 and 1 */
#define B67_LINK_BA_LOW			0x0F00
#define B67_LINK_BA_HIGH		0x3F00
#define B67_LINK_BA_WINDOW		GENMASK(7, 0)	/* Less 1 */
/*
 * The upper half limits the length of an A-MPDU, in us (inferred). With 0 the
 * hardware sends none, with 8000 it gave no TX status any more.
 */
#define B67_LINK_W7			0x15280000
#define B67_LINK_W7_HE			0x15280100
#define B67_LINK_W8_SPACING		GENMASK(31, 28)
/*
 * Of a station that is an SU beamformee in its format, 0 of a VHT one that is
 * not; that of HE is of the band. What the bits mean is not known.
 */
#define B67_LINK_W10_VHT		0x8021
#define B67_LINK_W10_HE_5G		0xE026
#define B67_LINK_W10_HE_2G		0xE022
/*
 * With those, of the HE AP of the station interface: stock's record of its AP
 * had 0x1E026 on 5 GHz and 0x1E022 on 2.4 GHz (sta-mode.md 6.3.1 [M]). That
 * it is of an AP that is an SU beamformer is inferred: that AP was one, and no
 * client of stock's as an AP was, whose records have it clear. "Any HE AP"
 * fits as well: no HE AP that is no SU beamformer was captured [U].
 */
#define B67_LINK_W10_BFER		BIT(16)
/*
 * Set from the activation of a TWT agreement of the station to its teardown:
 * stock's 0xE026 became 0x8E026 (mac/sr-twt.md 3.10.2 [M]). What it means is
 * not known (U-T7); with the other bits 0, as of one that is no beamformee,
 * it is inferred.
 */
#define B67_LINK_W10_TWT		BIT(19)
/*
 * 0x0200 and the primary 20 MHz of the channel at 80 MHz, 0 at 20 MHz. That
 * the 0x0200 is the bandwidth is inferred.
 */
#define B67_LINK_W12_BW			GENMASK(9, 8)
#define B67_LINK_W12_SUBBAND		GENMASK(15, 12)
#define B67_LINK_W13_OM			GENMASK(27, 16)	/* HE: as word 1's */
/*
 * Word 11 belongs to someone else: it is read from the record before every
 * copy and written back.
 */
#define B67_LINK_KEPT			11

/*
 * The rate record's entries of the 802.11be cores: the first words as above,
 * with a PLCP header of 8 bytes, so the PHY control begins a halfword later
 * [L: 44 records], [pmap: one bit of a rate at a time]. STBC was in none.
 */
#define B67_RATE_BE_W2_FORMAT		GENMASK(18, 16)
#define B67_RATE_BE_W2_UNK		BIT(23)
#define B67_RATE_BE_W2_RATE		GENMASK(31, 24)
#define B67_RATE_BE_W3_BW		GENMASK(2, 0)
#define B67_RATE_BE_W3_SUBBAND		GENMASK(7, 3)
#define B67_RATE_BE_W3_SHORT		BIT(8)		/* Short preamble */
#define B67_RATE_BE_W3_STBC		BIT(9)
#define B67_RATE_BE_W3_CORES		GENMASK(23, 16)

/*
 * The link record of the 802.11be cores [L: of the stock driver's four stations
 * on 5 GHz and one on 2.4 GHz, with its own decode]. The first copy to a
 * station's slot goes one on in the count that the slot's record has, as in all
 * 21 of the captures of 1223 [T2 wl1 #2220582-2220702]; that to the core's own
 * slot leaves it, in all 12 [T2 wl1 #1102243-1115891].
 */
#define B67_LINK_BE_W0_COUNT		GENMASK(6, 5)
#define B67_LINK_BE_W0_COLOR		GENMASK(13, 8)
#define B67_LINK_BE_W0_VALID		BIT(15)
#define B67_LINK_BE_W0_AID		GENMASK(27, 16)
/*
 * All but the AP of a station interface have it, whose AID is the own one
 * [T of 2026-12-24 wl1 #5598569], and the own slot has it but as a station's
 * [L of the same]. Without it the microcode takes the trigger frames of the
 * peer (its code, CHK_RX_TRIG).
 */
#define B67_LINK_BE_W0_CLIENT		BIT(31)
/* The key word without a slot: the algorithm and the entry of the key table */
#define B67_LINK_BE_W1_KEY		GENMASK(13, 0)
/* As the operating mode of a station (OM Control), in the upper half */
#define B67_LINK_BE_W1_RX_NSS		GENMASK(19, 16)	/* Less 1 */
#define B67_LINK_BE_W1_BW		GENMASK(24, 22)
#define B67_LINK_BE_W1_UNK_25		BIT(25)		/* Of HE stations */
#define B67_LINK_BE_W1_TX_NSS		GENMASK(31, 28)	/* Less 1 */
/* The limits of its A-MPDUs: the length as a power of two, and the MPDUs */
#define B67_LINK_BE_W2_LEN		GENMASK(21, 16)
#define B67_LINK_BE_W2_MPDUS		GENMASK(31, 22)
#define  B67_LINK_BE_MPDUS		256
/* A TID's halfword from word 3 on: the window's logarithm, and MPDUs less 1 */
#define B67_LINK_BE_BA_WINDOW		GENMASK(15, 12)
#define B67_LINK_BE_BA_MPDUS		GENMASK(11, 0)
#define B67_LINK_BE_W7_TIDS		GENMASK(15, 8)	/* Of a multi-TID A-MPDU */
#define B67_LINK_BE_W7_AMPDU_US		GENMASK(31, 16)	/* The longest */
#define  B67_LINK_BE_AMPDU_US		0x1528
/*
 * The packet extension's thresholds: of a station with HE and of another, one
 * with EHT among them: 16 us at each constellation, whatever the station says
 * in its capabilities [pmap: the stock driver's parser and its record]
 */
#define B67_LINK_BE_W8_PPET_HE		0x00E38E38
#define B67_LINK_BE_W8_PPET		0x38E38E38
/*
 * How a beamformee is sounded, in the low half of word 10: of the stock
 * driver's records one of VHT has 0xa021, users of DL OFDMA of HE have 0xa222
 * with one stream, 0xa226, 0xa626 and 0xe626 with two, and one of HE that is
 * no user has 0xe022 [L]; with 0xa222 and 0xe022 it was sounded. The fields
 * are from its code, and of the soundings that need no user
 * (B67_LINK_BE_BFI_SU) from the microcode's too. Two of the users have bit 20
 * or 22 as well, by what the station can do; the microcode looks at bit 20 for
 * triggers of 160 MHz alone [its code]. Both are 0 here, and with ax_dlofdma
 * all three stations acked HE MU PPDUs so at 80 MHz.
 */
#define B67_LINK_BE_BFI_VHT		1
#define B67_LINK_BE_BFI_HE		2
#define B67_LINK_BE_BFI_EHT		3
#define B67_LINK_BE_BFI_NC		GENMASK(4, 2)	/* Of HE: streams less 1 */
#define B67_LINK_BE_BFI_NSTS		GENMASK(7, 5)	/* Of the NDP, less 1 */
/* Of a user of DL OFDMA; and one that would give feedback for it by trigger */
#define B67_LINK_BE_BFI_DL		BIT(9)
#define B67_LINK_BE_BFI_DL_CQI		BIT(10)
#define B67_LINK_BE_BFI_UNK		BIT(13)
#define B67_LINK_BE_BFI_HE_UNK		BIT(14)		/* Of HE alone */
#define B67_LINK_BE_BFI_SU		BIT(15)
#define B67_LINK_BE_BFI1_DL		BIT(24)		/* Of a user too */
#define B67_LINK_BE_W11_SPACING		GENMASK(25, 20)	/* Of MPDUs, 4 us: 1 */
#define B67_LINK_BE_W15_HE		GENMASK(19, 16)	/* B67_LINK_HE_* */
/* Word 1's upper half again, outside the part that most copies have */
#define B67_LINK_BE_W25_OM		GENMASK(31, 16)
/* Of a beamformee, there too: its width, and the part of the channel */
#define B67_LINK_BE_W24_BW		GENMASK(8, 6)
#define B67_LINK_BE_W24_SUBBAND		GENMASK(31, 28)

/*
 * The bank of the rate records that the host's own loads and stores reach, of
 * the 802.11be cores (inferred): each write goes to both, and 0 is the rest
 * [T2 wl1 #2220245-2220253]
 */
#define B67_MMIO_BE_REC_BANK		0x7F8
#define  B67_BE_REC_BANK_0		0x0004
#define  B67_BE_REC_BANK_1		0x000C
#define B67_BE_UNK_8B4			0x0020

/* Written when a slot starts and ends; what it does is not known */
#define  B67_UNK_874_SLOT(slot)		(0x5000 | (slot))

/*
 * The command to the second PSM before the copy of a station's link record;
 * polled for 1 ms at most, about 14 times the 72 us that the stock driver's
 * commands took at most (ofdma-dl.md 16.16.11 Q4 [M])
 */
#define B67_PSMX_CMD			0x00000100
#define B67_PSMX_CMD_TIMEOUT_US		1000
/* The halfwords of shared memory X from b67_rec_map.shmx_cmd on */
#define B67_SHMX_CMD_UNK_2		2
#define B67_SHMX_CMD_UNK_6		6
#define B67_SHMX_CMD_SLOT		8
#define  B67_CMD_LINK_PART		1
#define  B67_CMD_LINK			9
#define  B67_CMD_DONE			2	/* Once it is taken, in it */
#define  B67_CMD_UNK_1C2_FREE		1	/* A station's last one (inferred) */
#define  B67_CMD_UNK_1C2_START		7	/* Its first one (inferred) */

/*
 * The rates other than legacy ones that a record may have, by format, streams,
 * bandwidth, LDPC and STBC (as in b67_rate), a bit for each MCS of a stream
 * with the long GI, with the short one and, of HE alone, with the longest; of
 * HE with the 2x LTF and a GI of 1.6 us and of 0.8 us, and with the 4x LTF and
 * one of 3.2 us. All that the encoder gives and the standard has are here, but
 * for STBC: of one stream alone, and neither of HE nor of VHT at 40 MHz.
 *
 * Of HT 91 of the 192 were captured, of both cores, and of VHT 191 of the 308
 * (rates-ax.md 11, rates-vht-he.md 6.1 to 6.3). In these each of the MCS, the
 * streams, the bandwidth, the GI, LDPC and STBC changes the same bits whatever
 * the others are: 13 of HT and 17 of VHT tell all others [M]. The power is of
 * the channel, the bandwidth and the MCS alone. Every two of what a rate here
 * is of were captured in one entry, but for MCS 1 of VHT with STBC, between 0
 * and 2. So the others are inferred to do as those did. VHT at 40 MHz was
 * never seen with STBC: a station that takes it has these rates without.
 *
 * Of one stream, VHT without STBC was seen beamformed only (+0 bit 7,
 * rates-ax.md 9), as was HE but at MCS 0 and at 80 MHz MCS 1 to 9; they are
 * inferred to do without it.
 *
 * Seven of HE with LDPC were never captured: with 0.8 us at 20 MHz MCS 0 of
 * one stream and MCS 5, 8 and 9 of two, and with 1.6 us of one stream MCS 11
 * at 40 MHz and MCS 0 and 11 at 80 MHz. The encoder gives them by the rule of
 * every captured HE entry. They and all other HE rates here with LDPC, at 20,
 * 40 and 80 MHz, and all of BCC, at 0.8, 1.6 and 3.2 us, reached a station on
 * 5 GHz with the MCS, the streams and the GI of their entry [hw].
 *
 * HE without LDPC, of BCC, is of 20 MHz and MCS 0 to 9 alone [std]. The stock
 * driver's fixed rates of it, of one and two streams at MCS 0 to 9 with the GI
 * of 0.8 us, are of both cores, and were acked on both bands as far as the
 * link took them; its entries differ from those with LDPC in PLCP bit 33 alone
 * (rates-ax.md 2, its session 6d, and 11; rates-vht-he.md 5 [M]). Of 1.6 us
 * one was captured, of one stream at MCS 7, which is the encoder's word for
 * word; the other 19 are by its same rule. Every HE station takes that GI
 * [std]. No station of BCC was captured, so the stock driver's records of one
 * are not known.
 *
 * HE at 3.2 us with the 4x LTF, of the user's mask or with ax_he32
 * (b67_rc_he_gis()): the stock driver's forced entries of it, of one and two
 * streams at MCS 0 to 11 at 40 and 80 MHz with LDPC, and at 20 MHz four with
 * LDPC and one without on 2.4 GHz and two without on 5 GHz, are its records of
 * 1.6 us but for PLCP bit 21, the low bit of the GI and LTF field, and no
 * other write of the host depends on the GI: the encoding has no input of the
 * band. Their PPDUs were acked, with the time of the 4x LTF at all three
 * widths and on both bands (rates-ax.md 2, E16 and its session 6d [M]). A
 * station's record, of the same entries, takes that bit as well, and so do the
 * other rates of BCC, as above [hw].
 *
 * EHT, of the 802.11be cores alone and always with LDPC, is from the stock
 * driver's function that writes the entries [pmap: each MCS from 0 to 13 of one
 * and two streams, at the four widths and the GIs]. No entry of it in the
 * hardware's memory was captured, but a Pixel 10 Pro acks what goes out by
 * these: MCS 8 to 13 of two streams.
 */
static const struct {
	u8 format;
	u8 streams;
	u8 bw;
	bool ldpc;
	bool stbc;
	u16 mcs[3];
} b67_rates_known[] = {
	{ B67_FORMAT_HT, 1, 0, false, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 0, false, true, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 0, true, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 0, true, true, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 1, false, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 1, false, true, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 1, true, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 1, true, true, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 2, 0, false, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 2, 0, true, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 2, 1, false, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 2, 1, true, false, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_VHT, 1, 0, false, false, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 1, 0, false, true, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 1, 0, true, false, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 1, 0, true, true, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 1, 1, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 1, true, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 2, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 2, false, true, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 2, true, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 2, true, true, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 0, false, false, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 2, 0, true, false, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 2, 1, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 1, true, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 2, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 2, true, false, { 0x3ff, 0x3ff } },
	/* Of 160 MHz [pmap: the stock driver's entries of them] */
	{ B67_FORMAT_VHT, 1, 3, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 1, 3, true, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 3, false, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_VHT, 2, 3, true, false, { 0x3ff, 0x3ff } },
	{ B67_FORMAT_HE, 1, 0, false, false, { 0x3ff, 0x3ff, 0x3ff } },
	{ B67_FORMAT_HE, 1, 0, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 1, 1, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 1, 2, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 0, false, false, { 0x3ff, 0x3ff, 0x3ff } },
	{ B67_FORMAT_HE, 2, 0, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 1, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 2, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 1, 3, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 3, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_EHT, 1, 0, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 1, 1, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 1, 2, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 1, 3, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 2, 0, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 2, 1, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 2, 2, true, false, { 0x3fff, 0x3fff, 0x3fff } },
	{ B67_FORMAT_EHT, 2, 3, true, false, { 0x3fff, 0x3fff, 0x3fff } },
};

/*
 * The RUs of the users of an HE MU PPDU: 16 bytes for each number of users from
 * 1 to 8 at 20, 40, 80 and 160 MHz, then 32 bytes for each from 9 to 16. A
 * user's halfword has the index of its RU [std] in the low byte: so the CM7 of
 * the 802.11be cores reads the same tables [its code; b67_txrec_ru()]. Loaded
 * once at the up, the same in every capture and band. From B67_SP1_UNK256 on,
 * 256 bytes each.
 */
static const u32 b67_unk256[][B67_REC_UNK256_WORDS] = {
	{
		0x0000353d, 0x00000000, 0x00000000, 0x00000000,
		0x36363535, 0x00000000, 0x00000000, 0x00000000,
		0x27273535, 0x00002828, 0x00000000, 0x00000000,
		0x26262525, 0x28282727, 0x00000000, 0x00000000,
		0x26262525, 0x07072727, 0x00000808, 0x00000000,
		0x26262525, 0x06060505, 0x08080707, 0x00000000,
		0x02022525, 0x05050303, 0x07070606, 0x00000808,
		0x01010000, 0x03030202, 0x06060505, 0x08080707,
		0x00003541, 0x00000000, 0x00000000, 0x00000000,
		0x373e353d, 0x00000000, 0x00000000, 0x00000000,
		0x3737353d, 0x00003838, 0x00000000, 0x00000000,
		0x36363535, 0x38383737, 0x00000000, 0x00000000,
		0x36363535, 0x2b2b3737, 0x00002c2c, 0x00000000,
		0x36363535, 0x2a2a2929, 0x2c2c2b2b, 0x00000000,
		0x27273535, 0x29292828, 0x2b2b2a2a, 0x00002c2c,
		0x26262525, 0x28282727, 0x2a2a2929, 0x2c2c2b2b,
	},
	{
		0x00003543, 0x00000000, 0x00000000, 0x00000000,
		0x39423541, 0x00000000, 0x00000000, 0x00000000,
		0x393f3541, 0x00003b40, 0x00000000, 0x00000000,
		0x373e353d, 0x3b40393f, 0x00000000, 0x00000000,
		0x373e353d, 0x3b3b393f, 0x00003c3c, 0x00000000,
		0x373e353d, 0x3a3a3939, 0x3c3c3b3b, 0x00000000,
		0x3737353d, 0x39393838, 0x3b3b3a3a, 0x00003c3c,
		0x36363535, 0x38383737, 0x3a3a3939, 0x3c3c3b3b,
		0x25253544, 0x25252525, 0x25252525, 0x25252525,
		0xb5c33543, 0x25252525, 0x25252525, 0x25252525,
		0xb5c13543, 0x2525b9c2, 0x25252525, 0x25252525,
		0x39423541, 0xb9c2b5c1, 0x25252525, 0x25252525,
		0x39423541, 0xb9bfb5c1, 0x2525bbc0, 0x25252525,
		0x39423541, 0xb7beb5bd, 0xbbc0b9bf, 0x25252525,
		0x393f3541, 0xb5bd3b40, 0xb9bfb7be, 0x2525bbc0,
		0x373e353d, 0x3b40393f, 0xb7beb5bd, 0xbbc0b9bf,
	},
	{
		0x01010000, 0x03030202, 0x06060505, 0x10100707,
		0x00001111, 0x00000000, 0x00000000, 0x00000000,
		0x01010000, 0x03030202, 0x06060505, 0x0f0f0e0e,
		0x11111010, 0x00000000, 0x00000000, 0x00000000,
		0x01010000, 0x03030202, 0x0b0b0505, 0x0e0e0c0c,
		0x10100f0f, 0x00001111, 0x00000000, 0x00000000,
		0x01010000, 0x03030202, 0x0a0a0909, 0x0c0c0b0b,
		0x0f0f0e0e, 0x11111010, 0x00000000, 0x00000000,
		0x01010000, 0x07070202, 0x09090808, 0x0b0b0a0a,
		0x0e0e0c0c, 0x10100f0f, 0x00001111, 0x00000000,
		0x01010000, 0x06060505, 0x08080707, 0x0a0a0909,
		0x0c0c0b0b, 0x0f0f0e0e, 0x11111010, 0x00000000,
		0x02020000, 0x05050303, 0x07070606, 0x09090808,
		0x0b0b0a0a, 0x0e0e0c0c, 0x10100f0f, 0x00001111,
		0x01010000, 0x03030202, 0x06060505, 0x08080707,
		0x0a0a0909, 0x0c0c0b0b, 0x0f0f0e0e, 0x11111010,
	},
	{
		0x26262525, 0x28282727, 0x2a2a2929, 0x10102b2b,
		0x00001111, 0x00000000, 0x00000000, 0x00000000,
		0x26262525, 0x28282727, 0x2a2a2929, 0x0f0f0e0e,
		0x11111010, 0x00000000, 0x00000000, 0x00000000,
		0x26262525, 0x28282727, 0x0b0b2929, 0x0e0e0c0c,
		0x10100f0f, 0x00001111, 0x00000000, 0x00000000,
		0x26262525, 0x28282727, 0x0a0a0909, 0x0c0c0b0b,
		0x0f0f0e0e, 0x11111010, 0x00000000, 0x00000000,
		0x26262525, 0x07072727, 0x09090808, 0x0b0b0a0a,
		0x0e0e0c0c, 0x10100f0f, 0x00001111, 0x00000000,
		0x26262525, 0x06060505, 0x08080707, 0x0a0a0909,
		0x0c0c0b0b, 0x0f0f0e0e, 0x11111010, 0x00000000,
		0x02022525, 0x05050303, 0x07070606, 0x09090808,
		0x0b0b0a0a, 0x0e0e0c0c, 0x10100f0f, 0x00001111,
		0x01010000, 0x03030202, 0x06060505, 0x08080707,
		0x0a0a0909, 0x0c0c0b0b, 0x0f0f0e0e, 0x11111010,
	},
	{
		0x36363535, 0x38383737, 0x3a3a3939, 0x33333b3b,
		0x00003434, 0x00000000, 0x00000000, 0x00000000,
		0x36363535, 0x38383737, 0x3a3a3939, 0x32323131,
		0x34343333, 0x00000000, 0x00000000, 0x00000000,
		0x36363535, 0x38383737, 0x2f2f3939, 0x31313030,
		0x33333232, 0x00003434, 0x00000000, 0x00000000,
		0x36363535, 0x38383737, 0x2e2e2d2d, 0x30302f2f,
		0x32323131, 0x34343333, 0x00000000, 0x00000000,
		0x36363535, 0x2b2b3737, 0x2d2d2c2c, 0x2f2f2e2e,
		0x31313030, 0x33333232, 0x00003434, 0x00000000,
		0x36363535, 0x2a2a2929, 0x2c2c2b2b, 0x2e2e2d2d,
		0x30302f2f, 0x32323131, 0x34343333, 0x00000000,
		0x27273535, 0x29292828, 0x2b2b2a2a, 0x2d2d2c2c,
		0x2f2f2e2e, 0x31313030, 0x33333232, 0x00003434,
		0x26262525, 0x28282727, 0x2a2a2929, 0x2c2c2b2b,
		0x2e2e2d2d, 0x30302f2f, 0x32323131, 0x34343333,
	},
	{
		0x373e353d, 0x3b40393f, 0xb7beb5bd, 0xbbbbb9bf,
		0x2525bcbc, 0x25252525, 0x25252525, 0x25252525,
		0x373e353d, 0x3b40393f, 0xb7beb5bd, 0xbabab9b9,
		0xbcbcbbbb, 0x25252525, 0x25252525, 0x25252525,
		0x373e353d, 0x3b40393f, 0xb7b7b5bd, 0xb9b9b8b8,
		0xbbbbbaba, 0x2525bcbc, 0x25252525, 0x25252525,
		0x373e353d, 0x3b40393f, 0xb6b6b5b5, 0xb8b8b7b7,
		0xbabab9b9, 0xbcbcbbbb, 0x25252525, 0x25252525,
		0x373e353d, 0x3b3b393f, 0xb5b53c3c, 0xb7b7b6b6,
		0xb9b9b8b8, 0xbbbbbaba, 0x2525bcbc, 0x25252525,
		0x373e353d, 0x3a3a3939, 0x3c3c3b3b, 0xb6b6b5b5,
		0xb8b8b7b7, 0xbabab9b9, 0xbcbcbbbb, 0x25252525,
		0x3737353d, 0x39393838, 0x3b3b3a3a, 0xb5b53c3c,
		0xb7b7b6b6, 0xb9b9b8b8, 0xbbbbbaba, 0x2525bcbc,
		0x36363535, 0x38383737, 0x3a3a3939, 0x3c3c3b3b,
		0xb6b6b5b5, 0xb8b8b7b7, 0xbabab9b9, 0xbcbcbbbb,
	},
};

/* The order in which the stock driver loads them, each twice */
static const u8 b67_unk256_order[] = { 0, 2, 0, 3, 1, 4, 1, 5 };

/* The halfword of a user, from 0, of @users from 1 to 16, up to 80 MHz */
u16 b67_txrec_ru(unsigned int bw, unsigned int users, unsigned int user)
{
	const u32 *row;

	if (users <= 8)
		row = &b67_unk256[bw / 2][(bw % 2 * 8 + users - 1) * 4];
	else
		row = &b67_unk256[2 + bw][(users - 9) * 8];
	return row[user / 2] >> user % 2 * 16;
}

/* What debugfs set, little-endian words in the memory of the records */
struct b67_rec {
	u8 type;
	u8 slot;
	u8 n_words;
	bool loaded;
	u32 words[B67_REC_WORDS_MAX];
};

struct b67_txrec {
	struct b67_wl *wl;
	const struct b67_rec_map *map;
	struct bcmn_device *m2m;	/* Whose engine copies */
	void __iomem *link_io;
	void __iomem *rate_io;		/* Of the 802.11be cores */
	struct b67_rec recs[B67_RECS_MAX];
	unsigned int n_recs;
	/* Of the rate records: the stock driver counts on over a down and up */
	DECLARE_BITMAP(counted, B67_SLOTS);
	u8 count[B67_SLOTS];
	unsigned int copies;
	unsigned int cmds;
	unsigned int cmds_odd;		/* Not B67_CMD_DONE afterwards */
	__le32 *buf;
	dma_addr_t buf_dma;
};

/* Whether debugfs set the fixed-rate slot's record of TYPE (b67_txrec_set()) */
static bool b67_txrec_has(const struct b67_txrec *txrec, u8 type)
{
	unsigned int i;

	for (i = 0; i < txrec->n_recs; i++)
		if (txrec->recs[i].type == type &&
		    txrec->recs[i].slot == B67_TXH_SLOT_SELF)
			return true;
	return false;
}

static void b67_txrec_fill(struct b67_txrec *txrec, const u32 *words,
			   unsigned int n_words)
{
	unsigned int i;

	for (i = 0; i < n_words; i++)
		txrec->buf[i] = cpu_to_le32(words[i]);
}

static int b67_txrec_copy(struct b67_txrec *txrec, u32 sp1_offset,
			  unsigned int n_words)
{
	int err;

	err = b67_m2m_copy(txrec->m2m, txrec->map->m2m + sp1_offset,
			   txrec->buf_dma, n_words * sizeof(u32));
	if (!err)
		txrec->copies++;
	return err;
}

/* Of the next copy of a slot's rate record */
static u8 b67_txrec_count(const struct b67_txrec *txrec, u8 slot,
			  u32 first)
{
	return (test_bit(slot, txrec->counted) ? txrec->count[slot] + 1 :
						 first) & B67_RATE_COUNT;
}

static int b67_txrec_copy_rate(struct b67_txrec *txrec, u8 slot,
			       const u32 *words)
{
	u8 *count = &txrec->count[slot];

	b67_txrec_fill(txrec, words, B67_REC_RATE_WORDS);
	*count = b67_txrec_count(txrec, slot, words[0]);
	__set_bit(slot, txrec->counted);
	txrec->buf[0] = cpu_to_le32((words[0] & ~B67_RATE_COUNT) | *count);
	return b67_txrec_copy(txrec, B67_SP1_RATE(slot),
			      B67_REC_RATE_WORDS);
}

static int b67_txrec_copy_link_words(struct b67_txrec *txrec, u8 slot,
				     unsigned int n_words)
{
	return b67_txrec_copy(txrec, txrec->map->link +
			      slot * txrec->map->link_step, n_words);
}

static void __iomem *b67_txrec_link_io(const struct b67_txrec *txrec, u16 slot)
{
	return txrec->link_io + slot * txrec->map->link_step;
}

/*
 * The place of a slot's station among the CM7's users of UL OFDMA, or -1 for
 * none: the CM7 has it in a word of the link record that the copies leave
 * alone, as the index of the record that it keeps for the user [its code]
 */
#define B67_LINK_BE_UL_WORD		27
#define B67_LINK_BE_UL_REC		GENMASK(9, 0)
#define  B67_LINK_BE_UL_REC_FIRST	0xDA
int b67_txrec_ul_place(const struct b67_txrec *txrec, u8 slot)
{
	unsigned int rec = FIELD_GET(B67_LINK_BE_UL_REC,
				     readl(b67_txrec_link_io(txrec, slot) +
					   4 * B67_LINK_BE_UL_WORD));

	if (rec < B67_LINK_BE_UL_REC_FIRST ||
	    rec >= B67_LINK_BE_UL_REC_FIRST + B67_BE_UL_PLACES)
		return -1;
	return rec - B67_LINK_BE_UL_REC_FIRST;
}

/* What the hardware has of a slot: its link record, and its first two rates */
void b67_txrec_be_dump(const struct b67_txrec *txrec, u8 slot,
		       struct seq_file *m)
{
	const void __iomem *link = b67_txrec_link_io(txrec, slot);
	const void __iomem *rate = txrec->rate_io + 0x100 * slot;
	unsigned int i;

	seq_printf(m, "slot %u link record:", slot);
	for (i = 0; i < txrec->map->link_step / 4; i++)
		seq_printf(m, " %08x", readl(link + 4 * i));
	seq_printf(m, "\nslot %u rate record:", slot);
	for (i = 0; i < 17; i++)
		seq_printf(m, " %08x", readl(rate + 4 * i));
	seq_putc(m, '\n');
}

static int b67_txrec_copy_unk256(struct b67_txrec *txrec)
{
	struct b67_wl *wl = txrec->wl;
	unsigned int i, n;
	int err = 0;

	for (i = 0; i < 2 * ARRAY_SIZE(b67_unk256_order) && !err; i++) {
		n = b67_unk256_order[i / 2];
		if (i % 2 == 0)
			b67_write16(wl, wl->chip->regs->unk_878,
				    B67_UNK_878_COPY);
		b67_txrec_fill(txrec, b67_unk256[n],
			       B67_REC_UNK256_WORDS);
		err = b67_txrec_copy(txrec, B67_SP1_UNK256 + 0x100 * n,
				     B67_REC_UNK256_WORDS);
		if (i % 2 || err)
			b67_write16(wl, wl->chip->regs->unk_878,
				    B67_UNK_878_IDLE);
	}
	return err;
}

/* The state of both PSMs at a command that cannot be sent or is not taken */
static void b67_txrec_command_err(struct b67_txrec *txrec, u8 slot,
				  const char *what, u32 val)
{
	struct b67_wl *wl = txrec->wl;

	dev_err(&txrec->wl->core->dev,
		"PSM-X command for slot %u %s: 0x%08x; answer %u, link copied %u, maccontrol 0x%08x, reason 0x%08x, PSM-X maccontrol 0x%08x, reason 0x%08x\n",
		slot, what, val, b67_shmx_read16(wl, txrec->map->shmx_cmd),
		b67_shmx_read16(wl, txrec->map->shmx_linked),
		b67_read32(wl, B67_MMIO_MACCTL),
		b67_read32(wl, B67_MMIO_GEN_IRQ_REASON),
		b67_read32(wl, B67_MMIO_PSMX_MACCTL),
		b67_read32(wl, B67_MMIO_PSMX_IRQ_REASON));
}

/*
 * Open questions: what the four halfwords say, above all 0x1c2. As the stock
 * driver's, with the MAC suspended: only once 0x1bc's bit is clear, which it
 * read before each command, so that one still pending is not overwritten;
 * then the halfwords and the bit, polled until it clears (ofdma-dl.md
 * 16.16.11 Q4 [M]), in at most 72 us there. Without a sleep: a user's link
 * record is copied with the TX lock taken (__b67_sta_link_user()), BHs off.
 * So the poll spins, for B67_PSMX_CMD_TIMEOUT_US at most. No caller gains from
 * a longer wait that sleeps: each stock command was taken in 72 us, or not in
 * the 11.8 ms that the stock driver polled it (16.16.13 Q11 [M]). The look
 * before the command is one read, with no wait: a bit still set there is of
 * an earlier command that was not taken, and this one fails at once.
 */
static int b67_txrec_command(struct b67_txrec *txrec, u8 slot,
			     u16 unk_1c2, u16 cmd)
{
	struct b67_wl *wl = txrec->wl;
	u16 at = txrec->map->shmx_cmd;
	u16 done;
	u32 val;
	int err;

	val = b67_read32(wl, B67_MMIO_PSMX_MACCMD);
	if (val & B67_PSMX_CMD) {
		b67_txrec_command_err(txrec, slot, "still pending", val);
		return -EBUSY;
	}
	b67_shmx_write16(wl, at + B67_SHMX_CMD_UNK_2, unk_1c2);
	b67_shmx_write16(wl, at + B67_SHMX_CMD_UNK_6, 1);
	b67_shmx_write16(wl, at + B67_SHMX_CMD_SLOT, slot);
	b67_shmx_write16(wl, at, cmd);
	b67_write32(wl, B67_MMIO_PSMX_MACCMD, B67_PSMX_CMD);
	err = read_poll_timeout_atomic(b67_read32, val, !(val & B67_PSMX_CMD),
				       10, B67_PSMX_CMD_TIMEOUT_US, false, wl,
				       B67_MMIO_PSMX_MACCMD);
	if (err) {
		b67_txrec_command_err(txrec, slot, "not taken", val);
		return err;
	}
	txrec->cmds++;
	done = b67_shmx_read16(wl, at);
	/* The 802.11be cores' has other bits too */
	if (wl->chip->be)
		done &= B67_CMD_DONE;
	if (done != B67_CMD_DONE)
		txrec->cmds_odd++;
	return 0;
}

/* The host's store to a word of a slot's rate record, in both banks */
static void b67_txrec_rate_poke(struct b67_txrec *txrec, u16 slot, u16 offset,
				u32 val)
{
	void __iomem *io = txrec->rate_io + B67_SP1_RATE(slot) -
			   B67_SP1_RATE(0) + offset;

	b67_write16(txrec->wl, B67_MMIO_BE_REC_BANK, B67_BE_REC_BANK_0);
	writel(val, io);
	b67_write16(txrec->wl, B67_MMIO_BE_REC_BANK, B67_BE_REC_BANK_1);
	writel(val, io);
}

/*
 * The 802.11be cores: all of the memory's first words are zeroed at an up
 * [T wl1 #302545-306643]
 */
static void b67_txrec_be_clear(struct b67_txrec *txrec)
{
	struct b67_wl *wl = txrec->wl;
	unsigned int slot;

	b67_write16(wl, wl->chip->regs->unk_878, B67_UNK_878_IDLE);
	b67_write16(wl, wl->chip->regs->unk_87e, B67_BE_UNK_8B4);
	for (slot = 0; slot < B67_BE_REC_SLOTS; slot++) {
		b67_txrec_rate_poke(txrec, slot, 0, 0);
		writel(0, b67_txrec_link_io(txrec, slot));
	}
	b67_write16(wl, B67_MMIO_BE_REC_BANK, 0);
}

/*
 * As __b67_txrec_copy_link_cmd(), of the 802.11be cores [T2 wl1
 * #2220226-2220253, #2222505-2222524]: FRESH is the first copy to a slot. After
 * a station's, the word with the first entry's powers at 20 and 40 MHz in the
 * slot's old rate record becomes all ones [T2 wl1 #2220245-2220253].
 */
static int b67_txrec_copy_link_be(struct b67_txrec *txrec, u8 slot, bool fresh,
				  const u32 *words, unsigned int n_words)
{
	struct b67_wl *wl = txrec->wl;
	u32 count;
	int err;

	if (slot != B67_TXH_SLOT_SELF) {
		err = b67_txrec_command(txrec, slot,
					fresh ? B67_CMD_UNK_1C2_START : 0,
					fresh ? B67_CMD_LINK :
						B67_CMD_LINK_PART);
		if (err)
			return err;
	}
	b67_txrec_fill(txrec, words, n_words);
	count = FIELD_GET(B67_LINK_BE_W0_COUNT,
			  readl(b67_txrec_link_io(txrec, slot))) +
		(fresh && slot != B67_TXH_SLOT_SELF);
	txrec->buf[0] = cpu_to_le32((words[0] & ~B67_LINK_BE_W0_COUNT) |
				    (count << 5 & B67_LINK_BE_W0_COUNT));
	err = b67_txrec_copy_link_words(txrec, slot, n_words);
	if (err)
		return err;
	b67_shmx_write16(wl, txrec->map->shmx_linked, 1);
	if (fresh && slot != B67_TXH_SLOT_SELF) {
		b67_txrec_rate_poke(txrec, slot, 0x20, ~0);
		b67_write16(wl, B67_MMIO_BE_REC_BANK, 0);
	}
	return 0;
}

/*
 * With the MAC suspended, after the command CMD. The core's own slot gets no
 * command.
 */
static int __b67_txrec_copy_link_cmd(struct b67_txrec *txrec, u8 slot,
				     u16 unk_1c2, u16 cmd, const u32 *words,
				     unsigned int n_words)
{
	u32 kept;
	int err;

	if (slot != B67_TXH_SLOT_SELF) {
		err = b67_txrec_command(txrec, slot, unk_1c2, cmd);
		if (err)
			return err;
	}
	b67_txrec_fill(txrec, words, n_words);
	kept = readl(b67_txrec_link_io(txrec, slot) +
		     B67_LINK_KEPT * sizeof(u32));
	txrec->buf[B67_LINK_KEPT] = cpu_to_le32(kept);
	err = b67_txrec_copy_link_words(txrec, slot, n_words);
	if (!err)
		b67_shmx_write16(txrec->wl, txrec->map->shmx_linked, 1);
	return err;
}

/* All 64 bytes after command 9, 48 after command 1 */
static int __b67_txrec_copy_link(struct b67_txrec *txrec, u8 slot,
				 const u32 *words, unsigned int n_words)
{
	if (txrec->wl->chip->be)
		return b67_txrec_copy_link_be(txrec, slot, false, words,
					      n_words);
	return __b67_txrec_copy_link_cmd(txrec, slot, 0,
					 n_words == B67_REC_LINK_WORDS ?
					 B67_CMD_LINK : B67_CMD_LINK_PART,
					 words, n_words);
}

static int b67_txrec_copy_link(struct b67_txrec *txrec, u8 slot,
			       const u32 *words, unsigned int n_words)
{
	struct b67_wl *wl = txrec->wl;
	int err;

	err = b67_mac_suspend(wl);
	if (err)
		return err;
	err = __b67_txrec_copy_link(txrec, slot, words, n_words);
	b67_mac_resume(wl);
	return err;
}

/* At the start and the end of a slot, with the MAC suspended */
void b67_txrec_slot(struct b67_txrec *txrec, u8 slot)
{
	b67_write16(txrec->wl, txrec->wl->chip->regs->unk_874,
		    B67_UNK_874_SLOT(slot));
}

/* The GI and the LTF size of an EHT rate, as EHT-SIG has them */
static u8 b67_rate_eht_gi(const struct b67_rate *rate)
{
	switch (rate->gi) {
	case B67_RATE_HE_GI_0_8:
		return B67_EHT_SIG_GI_0_8;
	case B67_RATE_HE_GI_1_6:
		return B67_EHT_SIG_GI_1_6;
	default:
		return B67_EHT_SIG_GI_3_2;
	}
}

/* Of a frame's rate, as far as a record's entry has it */
static u64 b67_rate_plcp(const struct b67_rate *rate)
{
	u64 v;

	switch (rate->format) {
	case B67_FORMAT_CCK:
		return FIELD_GET(B67_RATE_CODE, rate->legacy) | B67_CCK_LOCKED;
	case B67_FORMAT_OFDM:
		return FIELD_GET(B67_RATE_CODE, rate->legacy);
	case B67_FORMAT_HT:
		v = B67_HT_SMOOTHING | B67_HT_NOT_SOUNDING | B67_HT_RESERVED |
		    FIELD_PREP(B67_HT_MCS, b67_rate_ht_idx(rate)) |
		    FIELD_PREP(B67_HT_STBC, rate->stbc);
		if (rate->bw)
			v |= B67_HT_BW_40;
		if (rate->gi)
			v |= B67_HT_SHORT_GI;
		if (rate->ldpc)
			v |= B67_HT_LDPC;
		return v;
	case B67_FORMAT_VHT:
		/*
		 * An AP's group ID is 63 and its partial AID 0, as the stock
		 * driver's (rates-vht-he.md 1 [M]). To an AP they are 0 and
		 * bits 39 to 47 of the BSSID, and the TXOP power save is not
		 * allowed [std]; as the record has the PLCP, the host sets them
		 * (sta-mode.md row 11 [I], S-8).
		 */
		v = B67_VHT_RESERVED1 | B67_VHT_RESERVED2 | B67_VHT_RESERVED3 |
		    (rate->ul ? FIELD_PREP(B67_VHT_PAID, rate->paid) |
				B67_VHT_TXOP_PS_NOT_ALLOWED :
				B67_VHT_GROUP) |
		    FIELD_PREP(B67_VHT_BW, rate->bw) |
		    FIELD_PREP(B67_VHT_NSTS,
			       (rate->streams << rate->stbc) - 1) |
		    FIELD_PREP(B67_VHT_MCS, rate->mcs);
		if (rate->stbc)
			v |= B67_VHT_STBC;
		if (rate->gi)
			v |= B67_VHT_SHORT_GI;
		if (rate->ldpc)
			v |= B67_VHT_LDPC;
		return v;
	case B67_FORMAT_EHT:
		/*
		 * Without the MCS and the streams, which the entry has beside
		 * it: the number of the LTF symbols is that of the streams, 1
		 * or 2 [std]. The reserved bits are 1 [std], and as the stock
		 * driver's for a chanspec without punctured channels.
		 */
		return FIELD_PREP(B67_USIG_BW, rate->bw) |
		       FIELD_PREP(B67_USIG_BSS_COLOR, rate->color) |
		       B67_USIG_TXOP | B67_USIG_RESERVED1 |
		       FIELD_PREP(B67_USIG_TYPE, B67_USIG_TYPE_SU) |
		       B67_USIG_RESERVED2 | B67_USIG_RESERVED3 |
		       FIELD_PREP(B67_EHT_SIG_GI_LTF, b67_rate_eht_gi(rate)) |
		       FIELD_PREP(B67_EHT_SIG_NLTF, rate->streams - 1) |
		       B67_EHT_SIG_RESERVED;
	default:
		/*
		 * Without STBC, nor its +9 bit 7 (b67_rate_code()): the stock
		 * driver writes neither by default, and its microcode stopped
		 * again and again at the one HE STBC entry that `wl stbc_tx 1`
		 * made (rates-vht-he.md 9.3, H4 [M]). b67 never sends HE STBC.
		 */
		v = B67_HE_SU_FORMAT | B67_HE_SU_BEAM_CHANGE |
		    B67_HE_SU_RESERVED1 | B67_HE_SU_RESERVED2 | B67_HE_SU_TXOP |
		    FIELD_PREP(B67_HE_SU_MCS, rate->mcs) |
		    FIELD_PREP(B67_HE_SU_BSS_COLOR, rate->color) |
		    FIELD_PREP(B67_HE_SU_BW, rate->bw) |
		    FIELD_PREP(B67_HE_SU_GI_LTF, rate->gi) |
		    FIELD_PREP(B67_HE_SU_NSTS, rate->streams - 1);
		if (rate->ldpc)
			v |= B67_HE_SU_LDPC;
		/* As of VHT: the stock AP's is 0 (sta-mode.md row 11 [I]) */
		if (rate->ul)
			v |= B67_HE_SU_UL;
		return v;
	}
}

static u8 b67_rate_code(const struct b67_rate *rate)
{
	switch (rate->format) {
	case B67_FORMAT_CCK:
	case B67_FORMAT_OFDM:
		return FIELD_GET(B67_RATE_CODE, rate->legacy);
	case B67_FORMAT_HT:
		return b67_rate_ht_idx(rate) | (rate->stbc ? 0x80 : 0);
	case B67_FORMAT_VHT:
		return b67_rate_vht_idx(rate) | (rate->stbc ? 0x80 : 0);
	default:
		return b67_rate_vht_idx(rate);
	}
}

/*
 * The rate of the RTS and the CTS, as a hw_value: the frame's own of CCK, or 6
 * or 24 MBit/s OFDM. Under ERP protection, CCK 11 MBit/s for an entry with
 * RTS: the stock driver's HE entries had it, with the control bits of such an
 * RTS, and nothing else of the entry changed (mac/ap.md 12.3 [M]); every entry
 * with RTS has it, HT and VHT too (12.3 [I]). A station's entries of OFDM
 * have no RTS but by the threshold (ax_rtsth), and whether stock's have one
 * under protection is not known [U]: they keep their own. CCK's RTS is of CCK
 * already, which every station decodes [std].
 */
static u16 b67_rate_rts(const struct b67_rate *rate, u16 ctl)
{
	bool fast;

	switch (rate->format) {
	case B67_FORMAT_CCK:
		return rate->legacy;
	case B67_FORMAT_OFDM:
		/* From 24 Mbit/s on */
		fast = b67_ofdm_idx[rate->legacy & 7] >= 4;
		break;
	default:
		fast = rate->mcs >= 5;
	}
	if (rate->prot && ctl & B67_RATE_CTL_USE_RTS)
		return B67_CCK_RATE_11MB;
	return fast ? B67_OFDM_RATE_24MB : B67_OFDM_RATE_6MB;
}

/*
 * Whether the entry's frames have the short preamble: +8 bit 7. The stock
 * driver sets it on a station's CCK 2, 5.5 and 11 MBit/s entries, whose frames
 * went out with the short preamble, also where its BSS had the long one; never
 * on 1 MBit/s, nor on the fixed rates, whose frames went out with the long one
 * (rates-ax.md 13, s5-k1p and s5b-b10 [M]; that the bit is what does it is
 * inferred). With ax_cckshort, the default, as mac80211 has it for the
 * station's BSS (b67_sta_erp()); without, at 11 MBit/s with RTS, b67's old
 * rule.
 */
static bool b67_rate_short(const struct b67_rate *rate, u16 ctl)
{
	if (rate->format != B67_FORMAT_CCK ||
	    rate->legacy == B67_CCK_RATE_1MB)
		return false;
	if (b67_modparam_ax_cckshort)
		return rate->short_pre;
	return rate->legacy == B67_CCK_RATE_11MB &&
	       ctl & B67_RATE_CTL_USE_RTS;
}

static u32 b67_rate_bytes(u8 b0, u8 b1, u8 b2, u8 b3)
{
	return b0 | b1 << 8 | b2 << 16 | (u32)b3 << 24;
}

/*
 * The entry of a rate record, eight words, from what the rate is and what the
 * frame has: its control bits but for the RTS rate, and the power at each
 * bandwidth up to its own without and with beamforming. +0 bits 0 and 4 and
 * the RTS rate code are of the RTS and the CTS (b67_rate_rts()): bit 4 with
 * one of CCK 11 MBit/s, as in every captured entry with one. The stock
 * driver's of 2 and 5.5 MBit/s have it too (rates-ax.md 13 [M]), b67's not.
 */
static u16 b67_rate_ctl(const struct b67_rate *rate, u16 ctl)
{
	u16 rts = b67_rate_rts(rate, ctl);

	ctl |= FIELD_PREP(B67_RATE_CTL_RTS_RATE,
			  FIELD_GET(B67_RATE_CODE, rts) & 0xF);
	if (FIELD_GET(B67_RATE_FORMAT, rts) != B67_FORMAT_CCK)
		ctl |= B67_RATE_CTL_OFDM;
	if (rts == B67_CCK_RATE_11MB)
		ctl |= B67_RATE_CTL_CCK_11;
	return ctl;
}

static void b67_rate_entry(u32 *entry, const struct b67_rate *rate,
			   u16 ctl, const u8 (*power)[2])
{
	bool short_pre = b67_rate_short(rate, ctl);
	u64 plcp = b67_rate_plcp(rate);
	u8 pwr[3][2], own;

	memset(pwr, B67_RATE_POWER_NONE, sizeof(pwr));
	memcpy(pwr, power, (rate->bw + 1) * sizeof(pwr[0]));
	own = pwr[rate->bw][ctl & B67_RATE_CTL_BF ? 1 : 0];

	entry[0] = FIELD_PREP(B67_RATE_W0_CTL, b67_rate_ctl(rate, ctl)) |
		   FIELD_PREP(B67_RATE_W0_PLCP, plcp & 0xFFFF);
	entry[1] = plcp >> 16;
	entry[2] = B67_RATE_W2_UNK |
		   (short_pre ? B67_RATE_W2_SHORT : 0) |
		   FIELD_PREP(B67_RATE_W2_FORMAT, rate->format) |
		   FIELD_PREP(B67_RATE_W2_RATE, b67_rate_code(rate)) |
		   FIELD_PREP(B67_RATE_W2_BW, rate->bw) |
		   FIELD_PREP(B67_RATE_W2_SUBBAND, rate->subband);
	entry[3] = FIELD_PREP(B67_RATE_W3_CORES, rate->cores) |
		   FIELD_PREP(B67_RATE_W3_POWER, own << 8 | own);
	entry[4] = FIELD_PREP(B67_RATE_W4_POWER, own << 8 | own);
	entry[5] = b67_rate_bytes(pwr[0][0], pwr[1][0], pwr[2][0],
				  B67_RATE_POWER_NONE);
	entry[6] = b67_rate_bytes(B67_RATE_W6_UNK, 0, pwr[0][0],
				  pwr[0][1]);
	entry[7] = b67_rate_bytes(pwr[1][0], pwr[1][1], pwr[2][0],
				  pwr[2][1]);
}

/*
 * The same of the 802.11be cores [L]: the short preamble is with the bandwidth,
 * and the power at each is there twice, of all in words 5 and 6 and of 20 and
 * 40 MHz again, with that of a beamformed frame, in word 7 [pmap]. The place of
 * STBC is not shown by either [I].
 */
static void b67_rate_entry_be(u32 *entry, const struct b67_rate *rate,
			      u16 ctl, const u8 (*power)[2])
{
	const u8 none = B67_RATE_POWER_NONE;
	u64 plcp = b67_rate_plcp(rate);
	u8 pwr[4][2], own;

	memset(pwr, none, sizeof(pwr));
	memcpy(pwr, power, (rate->bw + 1) * sizeof(pwr[0]));
	own = pwr[rate->bw][ctl & B67_RATE_CTL_BF ? 1 : 0];
	if (rate->format == B67_FORMAT_EHT)
		ctl |= B67_RATE_CTL_BE_EHT_LDPC;

	entry[0] = FIELD_PREP(B67_RATE_W0_CTL, b67_rate_ctl(rate, ctl)) |
		   FIELD_PREP(B67_RATE_W0_PLCP, plcp & 0xFFFF);
	entry[1] = plcp >> 16;
	entry[2] = plcp >> 48 | B67_RATE_BE_W2_UNK |
		   FIELD_PREP(B67_RATE_BE_W2_FORMAT, rate->format) |
		   FIELD_PREP(B67_RATE_BE_W2_RATE, b67_rate_code(rate) & 0x7F);
	entry[3] = FIELD_PREP(B67_RATE_BE_W3_BW, rate->bw) |
		   FIELD_PREP(B67_RATE_BE_W3_SUBBAND, rate->subband) |
		   (b67_rate_short(rate, ctl) ? B67_RATE_BE_W3_SHORT : 0) |
		   (rate->stbc ? B67_RATE_BE_W3_STBC : 0) |
		   FIELD_PREP(B67_RATE_BE_W3_CORES, rate->cores);
	entry[4] = b67_rate_bytes(own, own, own, own);
	entry[5] = b67_rate_bytes(0, 0, pwr[0][0], pwr[1][0]);
	entry[6] = b67_rate_bytes(pwr[2][0], pwr[3][0], none, none);
	entry[7] = b67_rate_bytes(pwr[0][0], pwr[0][1], pwr[1][0],
				  pwr[1][1]);
}

/*
 * Of the table above: 0 for the long GI, 1 for the short one, 2 for the 3.2 us
 * of HE and EHT, or -1. HE's code 0, the 1x LTF, is never written: the stock
 * driver's `wl` writes 1 for it (rates-vht-he.md 3, rates-ax.md 2 E16 [M]).
 */
static int b67_rate_gi(const struct b67_rate *rate)
{
	if (rate->format < B67_FORMAT_HE)
		return rate->gi <= 1 ? rate->gi : -1;
	switch (rate->gi) {
	case B67_RATE_HE_GI_1_6:
		return 0;
	case B67_RATE_HE_GI_0_8:
		return 1;
	case B67_RATE_HE_GI_3_2:
		return 2;
	default:
		return -1;
	}
}

/*
 * Whether an entry of the rate has a power of its own when it is beamformed.
 * The stock driver's have 0x7e there, none, of CCK, of MCS 8 and 9 of VHT and of
 * MCS 8 and 9 of two streams of HE (rates-vht-he.md 9.4). Its steered PPDUs of
 * one stream of VHT MCS 8 went out about 30 dB weaker than those of MCS 7: the
 * hardware takes 0x7e as a power then (9.5, inferred). On the 802.11be cores
 * those of OFDM have one, as its records of the fixed-rate slot at 6 MBit/s,
 * and none of two streams [L]; of one stream each MCS of HT, VHT and HE has it
 * [pmap], which this driver writes with ax_txbf alone.
 */
bool b67_rate_bf_power(const struct b67_wl *wl, u8 format, u8 streams, u8 mcs)
{
	if (format == B67_FORMAT_CCK)
		return false;
	if (wl->chip->be)
		return format == B67_FORMAT_OFDM ||
		       (streams == 1 && wl->be_txbf);
	if (format == B67_FORMAT_VHT ||
	    (format == B67_FORMAT_HE && streams == 2))
		return mcs != 8 && mcs != 9;
	return true;
}

/*
 * Whether a record may have the rate. The entries of 12 and 48 MBit/s and of 2
 * and 5.5 MBit/s are not captured (inferred). 9 MBit/s is never used: it is not
 * captured either, and no MCS has its modulation and code rate, by which the
 * power of the other OFDM rates is (rates-ax.md 5 and 11). Of one core, the
 * stock driver's entries differ from those of both in the mask and the power
 * alone, and are of one stream without beamforming (phy/chains.md 6); STBC
 * takes two cores.
 */
bool b67_rate_known(const struct b67_rate *rate)
{
	unsigned int i;
	int gi;

	if (!rate->cores || rate->cores & ~B67_RATE_CORES ||
	    hweight8(rate->cores) < rate->streams)
		return false;
	if ((rate->stbc || rate->bf) && rate->cores != B67_RATE_CORES)
		return false;
	if (rate->bf && (rate->format < B67_FORMAT_VHT ||
			 rate->streams != 1 || rate->stbc))
		return false;
	if (rate->format == B67_FORMAT_CCK)
		return !rate->bw;
	if (rate->format == B67_FORMAT_OFDM)
		return !rate->bw && rate->legacy != B67_OFDM_RATE_9MB;
	gi = b67_rate_gi(rate);
	if (gi < 0)
		return false;
	for (i = 0; i < ARRAY_SIZE(b67_rates_known); i++)
		if (b67_rates_known[i].format == rate->format &&
		    b67_rates_known[i].streams == rate->streams &&
		    b67_rates_known[i].bw == rate->bw &&
		    b67_rates_known[i].ldpc == rate->ldpc &&
		    b67_rates_known[i].stbc == rate->stbc)
			return b67_rates_known[i].mcs[gi] & BIT(rate->mcs);
	return false;
}

/* Whether rate control takes HE of 3.2 us without the user's mask of it */
bool b67_rate_he32(void)
{
	return modparam_ax_he32;
}

/*
 * Which MCS has the power of a rate at a bandwidth, of OFDM by its modulation
 * and code rate where the PHY has no power of its own for it
 */
static int b67_rate_power(struct b67_wl *wl, u16 chanspec, unsigned int bw,
			  int limit, const struct b67_rate *rate)
{
	/* By the OFDM rate's index: 6 and 9 Mbit/s that of MCS 0, then 1 to 6 */
	static const u8 ofdm_mcs[8] = { 0, 0, 1, 2, 3, 4, 5, 6 };
	unsigned int mcs = rate->mcs, idx;

	switch (rate->format) {
	case B67_FORMAT_CCK:
		return wl->phy->power_cck(wl, chanspec, limit);
	case B67_FORMAT_OFDM:
		idx = b67_ofdm_idx[rate->legacy & 7];
		if (wl->phy->power_ofdm)
			return wl->phy->power_ofdm(wl, chanspec, bw, idx,
						   limit);
		mcs = ofdm_mcs[idx];
	}
	return wl->phy->power_mcs(wl, chanspec, bw, mcs, limit,
				  rate->cores);
}

/*
 * An entry with the chanspec's power at each bandwidth up to the rate's,
 * within the limit, sent on the part of the channel that has the primary 20
 * MHz. With beamforming it is the same where there is one: nothing is
 * beamformed without. A beamformed entry takes that power, and VHT's has 1 in
 * bits 15:12 too, as the stock driver's (rates-vht-he.md 8.3), but not on the
 * 802.11be cores [pmap]. The microcode then sounds the station, and sends with
 * STBC while it has no steering (inferred). Of one core there is none: the
 * stock driver's entries of one core have 0x7e there, of every rate at
 * 36/20 and at 149/80 (phy/chains.md 6.1), and none of them is beamformed.
 */
static int b67_rate_fill(struct b67_wl *wl, u16 chanspec, int limit,
			 const struct b67_rate *rate, u16 ctl, u32 *entry)
{
	struct b67_rate r = *rate;
	u8 power[4][2];
	unsigned int bw;
	bool no_bf;
	int own;

	no_bf = !b67_rate_bf_power(wl, rate->format, rate->streams,
				   rate->mcs) ||
		rate->cores != B67_RATE_CORES;
	if (!b67_rate_known(rate) || (rate->bf && no_bf))
		return -EINVAL;
	for (bw = 0; bw <= rate->bw; bw++) {
		own = b67_rate_power(wl, chanspec, bw, limit, rate);
		if (own < 0)
			return own;
		power[bw][0] = own;
		power[bw][1] = no_bf ? B67_RATE_POWER_NONE : own;
	}
	r.subband = FIELD_GET(B67_CHANSPEC_SB, chanspec) >> rate->bw;
	if (rate->bf)
		ctl |= B67_RATE_CTL_BF;
	if (rate->bf && rate->format == B67_FORMAT_VHT && !wl->chip->be)
		ctl |= FIELD_PREP(B67_RATE_CTL_VHT_BF, 1);
	if (wl->chip->be)
		b67_rate_entry_be(entry, &r, ctl, power);
	else
		b67_rate_entry(entry, &r, ctl, power);
	return 0;
}

/* Of a hw_value, at 20 MHz, on the cores of a mask */
void b67_rate_legacy(struct b67_rate *rate, u16 hw_value, u8 cores)
{
	*rate = (struct b67_rate) {
		.format = FIELD_GET(B67_RATE_FORMAT, hw_value),
		.legacy = hw_value,
		.streams = 1,
		.cores = cores,
	};
}

/*
 * The fixed-rate slot's rate record, for a chanspec of the core's band at a
 * limit of the TX power: that of the channel, or of a visit of a scan
 * (phy/channels.md E4, E5). Its frames, of management, group data and scans,
 * go at the lowest basic rate (b67_basic_low()), as stock's probe responses
 * and group data at OFDM 6 MBit/s under the basic rates 6, 12 and 24 on 2.4
 * GHz (mac/ap.md 12.6 [M]), and as mac80211's own rate control sends them
 * (rate_control_send_low()). Which entry a class of frames takes is not known
 * (tx.md 3: data entry 0 [I]), so all four have that rate, but for a CCK one
 * the last, which is OFDM 6 MBit/s: the stock driver's records of its default
 * basic rates, captured on channels 6, 36 and 149 at 20 MHz, are CCK 1, CCK 1,
 * CCK 1 and OFDM 6 on 2.4 GHz and four of OFDM 6 on 5 GHz (records.md 2 [M]).
 * Of other lowest basic rates no record was captured [U]. While a P2P
 * interface is on the core (ax_p2p), whose frames have no CCK, a CCK one gives
 * four of OFDM 6 MBit/s, as on 5 GHz; the other interfaces' 802.11b stations
 * receive no OFDM then.
 */
int b67_txrec_load_rate_at(struct b67_txrec *txrec, u16 chanspec, int power)
{
	struct b67_wl *wl = txrec->wl;
	u16 low = b67_basic_low(wl)->hw_value, last = low;
	u32 words[B67_REC_RATE_WORDS] = { 1 };
	struct b67_rate rate;
	unsigned int i;
	int err;

	if (!modparam_ax_rec_rate || b67_txrec_has(txrec, B67_REC_RATE))
		return 0;
	if (FIELD_GET(B67_RATE_FORMAT, low) == B67_FORMAT_CCK) {
		last = B67_OFDM_RATE_6MB;
		if (b67_p2p_on(wl))
			low = last;
	}
	for (i = 0; i < B67_RATE_ENTRIES; i++) {
		b67_rate_legacy(&rate, i < B67_RATE_ENTRIES - 1 ? low : last,
				wl->ax.txchain);
		err = b67_rate_fill(wl, chanspec, power, &rate,
				    B67_RATE_CTL_LAST,
				    &words[1 + i * B67_RATE_ENTRY_WORDS]);
		if (err)
			return err;
	}
	return b67_txrec_copy_rate(txrec, B67_TXH_SLOT_SELF, words);
}

/* That of the channel */
int b67_txrec_load_rate(struct b67_txrec *txrec)
{
	return b67_txrec_load_rate_at(txrec, txrec->wl->chanspec,
				      b67_power_now(txrec->wl));
}

/* Of the next copy of a station's, which its TX status have */
u8 b67_txrec_sta_count(const struct b67_txrec *txrec, u8 slot)
{
	return b67_txrec_count(txrec, slot, 0);
}

/*
 * A station's rate record. All but OFDM's have RTS. Of CCK that is so in the
 * captured records of 1 and 11 MBit/s; 2 and 5.5 MBit/s are inferred.
 */
int b67_txrec_sta_rates(struct b67_txrec *txrec, u8 slot,
			const struct b67_rate *rates)
{
	u32 words[B67_REC_RATE_WORDS] = { };
	unsigned int i;
	u16 ctl;
	int err;

	for (i = 0; i < B67_RATE_ENTRIES; i++) {
		ctl = rates[i].format == B67_FORMAT_OFDM ?
		      0 : B67_RATE_CTL_USE_RTS;
		if (i == B67_RATE_ENTRIES - 1)
			ctl |= B67_RATE_CTL_LAST;
		err = b67_rate_fill(txrec->wl, txrec->wl->chanspec,
				    b67_power_now(txrec->wl), &rates[i], ctl,
				    &words[1 + i * B67_RATE_ENTRY_WORDS]);
		if (err)
			return err;
	}
	return b67_txrec_copy_rate(txrec, slot, words);
}

/* A TID's block ack field: the limit of the rates, and its window less 1 */
static u32 b67_link_ba(const struct b67_link *link, unsigned int tid)
{
	return (link->low ? B67_LINK_BA_LOW : B67_LINK_BA_HIGH) |
	       FIELD_PREP(B67_LINK_BA_WINDOW, link->window[tid] - 1);
}

/* What the record of the 802.11be cores has of a station's capabilities */
void b67_txrec_link_caps(struct b67_link *link,
			 const struct ieee80211_sta *sta)
{
	const struct ieee80211_he_cap_elem *he =
		&sta->deflink.he_cap.he_cap_elem;

	if (link->format < B67_FORMAT_HE)
		return;
	link->nss = clamp_t(u8, sta->deflink.rx_nss, 1, 2);
	/*
	 * [pmap: one bit of the HE capabilities at a time, against none and
	 * against all]. Stock sets LDPC for a station with that of VHT too.
	 */
	if (he->phy_cap_info[9] &
	    IEEE80211_HE_PHY_CAP9_RX_1024_QAM_LESS_THAN_242_TONE_RU)
		link->he_caps |= B67_LINK_HE_RX_1024_SMALL_RU;
	if (he->phy_cap_info[9] &
	    IEEE80211_HE_PHY_CAP9_TX_1024_QAM_LESS_THAN_242_TONE_RU)
		link->he_caps |= B67_LINK_HE_TX_1024_SMALL_RU;
	if (he->phy_cap_info[1] & IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD)
		link->he_caps |= B67_LINK_HE_LDPC;
	if (he->mac_cap_info[2] & IEEE80211_HE_MAC_CAP2_BSR)
		link->he_caps |= B67_LINK_HE_BSR;
}

/*
 * How the microcode of the 802.11be cores sounds a beamformee, with @sound: the
 * NDP has as many streams as the station takes there, two at most, and it is
 * not sounded with less. And of a user of DL OFDMA, whose format the CM7 takes
 * from here, by its HE PHY capabilities [the stock driver's code]
 */
void b67_txrec_link_bf(struct b67_link *link, const struct ieee80211_sta *sta,
		       bool sound)
{
	const u8 *phy = sta->deflink.he_cap.he_cap_elem.phy_cap_info;
	u8 nsts = b67_rc_bfee_nsts(sta, link->format);

	if (link->format == B67_FORMAT_VHT)
		link->bfi = B67_LINK_BE_BFI_VHT;
	else
		link->bfi = B67_LINK_BE_BFI_HE | B67_LINK_BE_BFI_HE_UNK |
			    FIELD_PREP(B67_LINK_BE_BFI_NC, link->nss - 1);
	link->bfi |= B67_LINK_BE_BFI_UNK |
		     FIELD_PREP(B67_LINK_BE_BFI_NSTS, min_t(u8, nsts, 1));
	if (nsts && sound)
		link->bfi |= B67_LINK_BE_BFI_SU;
	if (!link->dl_link)
		return;
	link->bfi |= B67_LINK_BE_BFI_DL | B67_LINK_BE_BFI1_DL;
	if (phy[6] & IEEE80211_HE_PHY_CAP6_TRIG_SU_BEAMFORMING_FB)
		link->bfi |= B67_LINK_BE_BFI_DL_CQI;
	if (phy[6] & IEEE80211_HE_PHY_CAP6_CODEBOOK_SIZE_42_SU)
		link->bfi &= ~B67_LINK_BE_BFI_HE_UNK;
}

/*
 * The algorithm in bits 3:0 and the entry in 13:4; 0 without a key [pmap: 17
 * algorithms, 8 entries]. A key word has the slot from bit 13 on, which is not
 * for here: with it the MAC took another entry for the frames of slot 1 and of
 * the group key.
 */
static u32 b67_link_be_key(u16 key)
{
	if (key == B67_KEYW_NO_GROUP)
		return 0;
	return FIELD_PREP(B67_LINK_BE_W1_KEY,
			  key & (B67_KEYW_ENTRY | B67_KEYW_ALGO));
}

/*
 * A station's link record of the 802.11be cores, but for the count of the
 * slot. Of the stock driver's words these stay 0: what the MAC knows of the
 * sessions of frames from the station (word 9, of windows above 64, which
 * this driver does not take), and without ax_txbf those of beamforming (10 and
 * 24). SUBBAND is the 20 MHz channel of the chanspec that is the primary one.
 * That of a station with EHT is HE's, but for the thresholds in word 8 and the
 * format in word 10, which stock's of a station that is no beamformee has
 * alone there, too [pmap: the same station as HE and as EHT], [L: of HE].
 */
static void b67_link_words_be(u32 *words, const struct b67_link *link,
			      u8 subband)
{
	bool eht = link->format == B67_FORMAT_EHT;
	bool he = eht || link->format == B67_FORMAT_HE;
	unsigned int tid;
	u32 om;

	om = FIELD_PREP(B67_LINK_BE_W1_BW, link->bw);
	if (he)
		om |= B67_LINK_BE_W1_UNK_25 |
		      FIELD_PREP(B67_LINK_BE_W1_RX_NSS, link->nss - 1) |
		      FIELD_PREP(B67_LINK_BE_W1_TX_NSS, link->nss - 1);
	words[0] = (link->ap ? 0 : B67_LINK_BE_W0_CLIENT) |
		   B67_LINK_BE_W0_VALID | link->bss |
		   FIELD_PREP(B67_LINK_BE_W0_AID, link->aid);
	words[1] = b67_link_be_key(link->key) | om;
	words[8] = he && !eht ? B67_LINK_BE_W8_PPET_HE : B67_LINK_BE_W8_PPET;
	if (he) {
		words[0] |= FIELD_PREP(B67_LINK_BE_W0_COLOR, link->color);
		words[7] = FIELD_PREP(B67_LINK_BE_W7_TIDS, 1);
		words[15] = FIELD_PREP(B67_LINK_BE_W15_HE, link->he_caps);
		words[25] = om & B67_LINK_BE_W25_OM;
	}
	if (link->bfi) {
		words[10] = link->bfi;
		words[24] = FIELD_PREP(B67_LINK_BE_W24_BW, link->bw) |
			    FIELD_PREP(B67_LINK_BE_W24_SUBBAND,
				       subband >> link->bw);
	}
	if (eht)
		words[10] = B67_LINK_BE_BFI_EHT;
	if (!link->agg)
		return;
	words[2] = (link->agg & B67_LINK_BE_W2_LEN) |
		   FIELD_PREP(B67_LINK_BE_W2_MPDUS, B67_LINK_BE_MPDUS);
	for (tid = 0; tid < ARRAY_SIZE(link->window); tid++)
		if (link->sessions & BIT(tid))
			words[B67_LINK_BA + tid / 2] |=
				(FIELD_PREP(B67_LINK_BE_BA_WINDOW,
					    ilog2(link->window[tid])) |
				 FIELD_PREP(B67_LINK_BE_BA_MPDUS,
					    B67_LINK_BE_MPDUS - 1)) <<
				(tid % 2 * 16);
	words[7] |= FIELD_PREP(B67_LINK_BE_W7_AMPDU_US, B67_LINK_BE_AMPDU_US);
	words[11] = FIELD_PREP(B67_LINK_BE_W11_SPACING, link->spacing);
}

/*
 * A station's link record; the first copy of a slot is marked. The key word is
 * the BSS's until there is a pairwise key. With the MAC suspended. The 48
 * bytes of a part go after command 1, but those of a relink at the BSS's new
 * width, which go after command 9 as all 64 do: the stock driver's relink of
 * DL OFDMA's users after a step of the width (ofdma-dl.md 16.16.13 (d) [M]).
 */
int b67_txrec_sta_link(struct b67_txrec *txrec, u8 slot,
		       const struct b67_link *link, bool first,
		       bool part)
{
	u32 words[B67_REC_LINK_WORDS] = {
		B67_LINK_W0 | link->bss |
		FIELD_PREP(B67_LINK_W0_AID, link->aid & 0xFF) |
		(first ? B67_LINK_W0_START : 0),
		link->key
	};
	u32 be_words[B67_REC_BE_LINK_WORDS] = { };
	unsigned int tid;

	if (txrec->wl->chip->be) {
		b67_link_words_be(be_words, link,
				  FIELD_GET(B67_CHANSPEC_SB,
					    txrec->wl->chanspec));
		return b67_txrec_copy_link_be(txrec, slot, first, be_words,
					      part ? B67_REC_BE_LINK_PART_WORDS :
						     B67_REC_BE_LINK_WORDS);
	}
	if (link->agg) {
		words[2] = link->agg | (link->low ? B67_LINK_W2_AGG_LOW :
						    B67_LINK_W2_AGG_HIGH);
		for (tid = 0; tid < ARRAY_SIZE(link->window); tid++)
			if (link->sessions & BIT(tid))
				words[B67_LINK_BA + tid / 2] |=
					b67_link_ba(link, tid) << (tid % 2 * 16);
		words[7] = B67_LINK_W7;
		words[8] = FIELD_PREP(B67_LINK_W8_SPACING, link->spacing);
	}
	if (link->format >= B67_FORMAT_HT && link->format < B67_FORMAT_HE)
		words[1] |= FIELD_PREP(B67_LINK_W1_BW, link->bw);
	if (link->format > B67_FORMAT_HT) {
		words[12] = FIELD_PREP(B67_LINK_W12_BW, link->bw) |
			    FIELD_PREP(B67_LINK_W12_SUBBAND,
				       FIELD_GET(B67_CHANSPEC_SB,
						 txrec->wl->chanspec));
	}
	if (link->format == B67_FORMAT_VHT && link->bfee)
		words[10] = B67_LINK_W10_VHT;
	if (link->format == B67_FORMAT_HE) {
		words[0] |= FIELD_PREP(B67_LINK_W0_COLOR, link->color);
		words[1] |= B67_LINK_W1_HE |
			    FIELD_PREP(B67_LINK_W1_OM, link->om);
		words[7] = B67_LINK_W7_HE;
		/* With those of a user of DL OFDMA (ofdma-dl.md 16.3.2) */
		if (link->bfee)
			words[10] = (b67_band_2g(txrec->wl) ?
				     B67_LINK_W10_HE_2G :
				     B67_LINK_W10_HE_5G) | link->dl_link;
		if (link->bfer)
			words[10] |= B67_LINK_W10_BFER;
		words[13] = FIELD_PREP(B67_LINK_W13_OM, link->om);
	}
	if (link->twt)
		words[10] |= B67_LINK_W10_TWT;
	return __b67_txrec_copy_link_cmd(txrec, slot,
					 first ? B67_CMD_UNK_1C2_START : 0,
					 part && !link->moved ?
					 B67_CMD_LINK_PART : B67_CMD_LINK,
					 words,
					 part ? B67_REC_LINK_PART_WORDS :
						B67_REC_LINK_WORDS);
}

/*
 * Record @i of the TWT schedule ring (B67_TWT_RING): of the service period
 * that starts at TSF @start, of the member in @slot, or with @start 0 an empty
 * one. No suspend: stock wrote them with the MAC running (mac/sr-twt.md 3.10.2
 * [M]).
 */
int b67_txrec_twt(struct b67_txrec *txrec, unsigned int i, u64 start,
		  u8 slot, bool trigger, bool announced)
{
	u32 words[B67_TWT_RING_WORDS] = { };

	BUILD_BUG_ON(B67_TWT_RING_SLOT0 < B67_LINK_SLOTS);
	if (start) {
		words[0] = B67_TWT_REC_W0_VALID |
			   FIELD_PREP(B67_TWT_REC_W0_START,
				      start >> B67_TWT_SP_SHIFT);
		words[1] = FIELD_PREP(B67_TWT_REC_W1_SLOT, slot) |
			   (trigger ? B67_TWT_REC_W1_TRIGGER : 0) |
			   (announced ? B67_TWT_REC_W1_ANNOUNCED : 0);
	}
	b67_txrec_fill(txrec, words, B67_TWT_RING_WORDS);
	return b67_txrec_copy_link_words(txrec,
					 B67_TWT_RING_SLOT0 + i % B67_TWT_RING,
					 B67_TWT_RING_WORDS);
}

/* The slot's end, with the MAC suspended */
int b67_txrec_sta_free(struct b67_txrec *txrec, u8 slot)
{
	int err;

	/* Of the 802.11be cores [T2 wl0 #1141728-1141739] */
	err = b67_txrec_command(txrec, slot, B67_CMD_UNK_1C2_FREE,
				txrec->wl->chip->be ? B67_CMD_LINK_PART :
						      B67_CMD_LINK);
	b67_txrec_slot(txrec, slot);
	return err;
}

/* The fixed-rate slot's link record is the driver's own */
static bool b67_txrec_link_own(struct b67_txrec *txrec)
{
	return modparam_ax_rec_link && !b67_txrec_has(txrec, B67_REC_LINK);
}

/*
 * The BSS index of the fixed-rate slot's link record without a BSS: of the
 * 802.11be cores that of the own address, which the first BSS's is: 0 of wl0,
 * whose address ends in 0, and 1 of wl1, whose ends in 1 [L],
 * [T2 wl0 #670331, wl1 #1115891]; or that of the station interface
 */
u8 b67_txrec_idle_bss(const struct b67_txrec *txrec)
{
	if (txrec->wl->chip->be)
		return b67_bss_idx(b67_own_addr(txrec->wl));
	return b67_band_2g(txrec->wl) ? 0 : B67_LINK_W0_BSS_5G;
}

/* Without a BSS */
static void b67_txrec_link_idle(const struct b67_txrec *txrec,
				u32 *words)
{
	const struct b67_mgd *mgd = &txrec->wl->mgd;

	words[0] = B67_LINK_W0 | b67_txrec_idle_bss(txrec);
	if (mgd->vif && mgd->own)
		words[0] &= ~B67_LINK_BE_W0_CLIENT;
	words[1] = txrec->wl->chip->be ? 0 : modparam_ax_rec_link_key;
}

/*
 * The first copy to the fixed-rate slot, whole, on the 802.11be cores
 * [T wl1 #1149636-1149655]. The slot starts before its rate record
 * (b67_txrec_load()).
 */
static int b67_txrec_load_link_be(struct b67_txrec *txrec)
{
	u32 words[B67_REC_BE_LINK_WORDS] = { };
	int err;

	b67_txrec_link_idle(txrec, words);
	err = b67_mac_suspend(txrec->wl);
	if (err)
		return err;
	err = b67_txrec_copy_link_be(txrec, B67_TXH_SLOT_SELF, true, words,
				     B67_REC_BE_LINK_WORDS);
	b67_mac_resume(txrec->wl);
	return err;
}

/* The fixed-rate slot's link record, 64 and then 48 bytes as at the first up */
static int b67_txrec_load_link(struct b67_txrec *txrec)
{
	static const u8 n_words[] = {
		B67_REC_LINK_WORDS, B67_REC_LINK_PART_WORDS,
	};
	u32 words[B67_REC_LINK_WORDS] = { };
	unsigned int i;
	int err = 0;

	if (!b67_txrec_link_own(txrec))
		return 0;
	if (txrec->wl->chip->be)
		return b67_txrec_load_link_be(txrec);
	b67_txrec_link_idle(txrec, words);
	for (i = 0; i < ARRAY_SIZE(n_words) && !err; i++)
		err = b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF,
					  words, n_words[i]);
	return err;
}

/*
 * The fixed-rate slot's link record for a BSS, 64 bytes at first and 48 later.
 * That an open one has no key word is inferred: one in addition to another BSS
 * has 0 there. With the MAC suspended. The 802.11be cores have the same two
 * words [L], and only the part is copied [T wl1 #1428035-1428040].
 */
int b67_txrec_bss(struct b67_txrec *txrec, u8 bss, u16 key, bool first)
{
	u32 words[B67_REC_BE_LINK_WORDS] = { B67_LINK_W0 | bss, key };

	if (!b67_txrec_link_own(txrec))
		return 0;
	if (txrec->wl->chip->be) {
		words[1] = b67_link_be_key(key);
		return b67_txrec_copy_link_be(txrec, B67_TXH_SLOT_SELF, false,
					      words,
					      B67_REC_BE_LINK_PART_WORDS);
	}
	return __b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF, words,
				     first ? B67_REC_LINK_WORDS :
					     B67_REC_LINK_PART_WORDS);
}

/*
 * The link record of a BSS other than the first, in a slot of its own: 64
 * bytes at the slot's start, as at a station's, and 48 after them. That one
 * with privacy has the key word that the first one has before its group key
 * is inferred: an open one has 0. With the MAC suspended.
 */
int b67_txrec_mbss(struct b67_txrec *txrec, u8 slot, u8 bss, u16 key,
		   bool first)
{
	/* That of a station of no AID, rates or sessions */
	const struct b67_link link = {
		.bss = B67_LINK_BSS_MBSS | bss,
		.key = key,
	};

	return b67_txrec_sta_link(txrec, slot, &link, first, !first);
}

/*
 * As it was before the BSS, with the MAC suspended, but with the key word KEY,
 * if not 0, that frames in flight go out with
 */
int b67_txrec_bss_stop(struct b67_txrec *txrec, u16 key)
{
	u32 words[B67_REC_BE_LINK_WORDS] = { };

	if (!b67_txrec_link_own(txrec))
		return 0;
	b67_txrec_link_idle(txrec, words);
	if (key)
		words[1] = txrec->wl->chip->be ? b67_link_be_key(key) : key;
	return __b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF, words,
				     txrec->map->link_part_words);
}

static int b67_txrec_load_one(struct b67_txrec *txrec,
			      struct b67_rec *rec)
{
	int err;

	if (rec->type == B67_REC_RATE)
		err = b67_txrec_copy_rate(txrec, rec->slot, rec->words);
	else
		err = b67_txrec_copy_link(txrec, rec->slot, rec->words,
					  rec->n_words);
	if (!err)
		rec->loaded = true;
	return err;
}

/* The images of debugfs that have been loaded: an up starts without them */
static void b67_txrec_drop(struct b67_txrec *txrec)
{
	unsigned int i, n = 0;

	for (i = 0; i < txrec->n_recs; i++)
		if (!txrec->recs[i].loaded)
			txrec->recs[n++] = txrec->recs[i];
	txrec->n_recs = n;
}

/*
 * In an up: the 256-byte records, before the MAC enable. The 802.11be cores
 * have none of these [T]; there the copying channels start, which the reset of
 * their core stopped, and the memory is cleared.
 */
int b67_txrec_load_early(struct b67_txrec *txrec)
{
	int err = 0;

	b67_txrec_drop(txrec);
	txrec->copies = 0;
	txrec->cmds = 0;
	txrec->cmds_odd = 0;
	if (txrec->wl->chip->be) {
		b67_m2m_be_init(txrec->m2m);
		b67_txrec_be_clear(txrec);
		return b67_m2m_be_coherence(txrec->m2m,
					    txrec->wl->core->dma_dev);
	}
	if (modparam_ax_rec_unk256)
		err = b67_txrec_copy_unk256(txrec);
	if (err)
		dev_err(&txrec->wl->core->dev, "256-byte TX records not loaded (%d)\n",
			err);
	return err;
}

/* In an up: the others, with the MAC enabled */
int b67_txrec_load(struct b67_txrec *txrec)
{
	struct device *cdev = &txrec->wl->core->dev;
	unsigned int i;
	int err;

	/* [T wl1 #394663, #1035716] */
	if (txrec->wl->chip->be) {
		err = b67_mac_suspend(txrec->wl);
		if (err)
			return err;
		b67_txrec_slot(txrec, B67_TXH_SLOT_SELF);
		b67_mac_resume(txrec->wl);
	}
	err = b67_txrec_load_rate(txrec);
	if (!err)
		err = b67_txrec_load_link(txrec);
	for (i = 0; i < txrec->n_recs && !err; i++)
		err = b67_txrec_load_one(txrec, &txrec->recs[i]);
	if (err)
		dev_err(cdev, "TX records not loaded (%d)\n", err);
	else
		dev_info(cdev, "TX records: %u copies, %u images of debugfs\n",
			 txrec->copies, txrec->n_recs);
	return err;
}

/*
 * Loads an image at once if the core is up and on a channel, else the next up
 * does. The up after that drops it. In the meantime it is there in place of one
 * of the same kind, and for the slot of the fixed-rate frames instead of the
 * driver's own. A core that is not on a channel has its MAC suspended, which
 * the copy of a link record would resume.
 */
int b67_txrec_set(struct b67_txrec *txrec, const char *type, u8 slot,
		  const u32 *words, unsigned int n_words)
{
	struct b67_rec *rec;
	unsigned int i;
	int t;

	t = match_string(b67_rec_names, B67_REC_TYPES, type);
	if (t < 0 || slot >= B67_SLOTS)
		return -EINVAL;
	if (!(t == B67_REC_RATE && n_words == B67_REC_RATE_WORDS) &&
	    !(t == B67_REC_LINK && n_words == txrec->map->link_words) &&
	    !(t == B67_REC_LINK && n_words == txrec->map->link_part_words))
		return -EINVAL;

	for (i = 0; i < txrec->n_recs; i++) {
		rec = &txrec->recs[i];
		if (rec->type == t && rec->slot == slot &&
		    rec->n_words == n_words)
			break;
	}
	if (i == ARRAY_SIZE(txrec->recs))
		return -ENOSPC;
	rec = &txrec->recs[i];
	rec->type = t;
	rec->slot = slot;
	rec->n_words = n_words;
	rec->loaded = false;
	memcpy(rec->words, words, n_words * sizeof(u32));
	txrec->n_recs = max(txrec->n_recs, i + 1);
	if (!txrec->wl->tuned)
		return 0;
	return b67_txrec_load_one(txrec, rec);
}

void b67_txrec_dump(struct b67_txrec *txrec, struct seq_file *s)
{
	unsigned int i, j, slot;

	seq_printf(s, "%u copies in the last up, %u PSM-X commands, %u without the answer\n",
		   txrec->copies, txrec->cmds, txrec->cmds_odd);
	for_each_set_bit(slot, txrec->counted, B67_SLOTS)
		seq_printf(s, "rate record of slot %u: count %u\n", slot,
			   txrec->count[slot]);
	for (i = 0; i < txrec->n_recs; i++) {
		const struct b67_rec *rec = &txrec->recs[i];

		seq_printf(s, "%s %u", b67_rec_names[rec->type], rec->slot);
		for (j = 0; j < rec->n_words; j++)
			seq_printf(s, " %08x", rec->words[j]);
		seq_putc(s, '\n');
	}
}

void b67_txrec_free(struct b67_txrec *txrec)
{
	if (!txrec)
		return;
	if (txrec->rate_io)
		iounmap(txrec->rate_io);
	if (txrec->link_io)
		iounmap(txrec->link_io);
	dma_free_coherent(txrec->wl->core->dma_dev,
			  B67_REC_WORDS_MAX * sizeof(u32), txrec->buf,
			  txrec->buf_dma);
	kfree(txrec);
}

/* After the TX rings, whose allocation sets the DMA mask */
struct b67_txrec *b67_txrec_alloc(struct b67_wl *wl)
{
	struct bcmn_bus *bus = wl->core->bus;
	const struct b67_rec_map *map;
	struct b67_txrec *txrec;

	txrec = kzalloc(sizeof(*txrec), GFP_KERNEL);
	if (!txrec)
		return ERR_PTR(-ENOMEM);
	txrec->wl = wl;
	map = wl->chip->be ? &b67_rec_map_be : &b67_rec_map_ax;
	txrec->map = map;
	txrec->m2m = wl->chip->be ?
		     bcmn_find_core_unit(bus, BCMN_CORE_M2MDMA, 0) :
		     b67_rx_m2m(wl->rx);
	if (!txrec->m2m) {
		kfree(txrec);
		return ERR_PTR(-ENODEV);
	}
	txrec->buf = dma_alloc_coherent(wl->core->dma_dev,
					B67_REC_WORDS_MAX * sizeof(u32),
					&txrec->buf_dma, GFP_KERNEL);
	if (!txrec->buf) {
		kfree(txrec);
		return ERR_PTR(-ENOMEM);
	}
	txrec->link_io = ioremap(bus->window_phys + map->window + map->link,
				 map->slots * map->link_step);
	if (wl->chip->be)
		txrec->rate_io = ioremap(bus->window_phys + map->window +
					 B67_SP1_RATE(0),
					 map->slots * 0x100);
	if (!txrec->link_io || (wl->chip->be && !txrec->rate_io)) {
		b67_txrec_free(txrec);
		return ERR_PTR(-ENOMEM);
	}
	return txrec;
}
