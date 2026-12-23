// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The TX records of the 802.11ax cores
 *
 * The TX header has no rate: the microcode takes it, and what it knows about
 * the receiver, from records the driver keeps in the second slave port of the
 * 802.11 core, by the slot number in the header. Each record is an image that
 * the M2M DMA core copies there as a whole.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "b67.h"
#include "main.h"
#include "rx.h"
#include "m2m.h"
#include "phy_ax.h"
#include "plcp.h"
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

/* The records' places in the second slave port */
#define B67_SP1_RATE(slot)		(0xC0000 + 0x100 * (slot))
#define B67_SP1_LINK(slot)		(0xD0000 + 0x40 * (slot))
#define B67_LINK_SLOTS			(B67_SLOT_MBSS + B67_MBSS)
#define B67_SP1_UNK256			0xCFA00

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
#define B67_LINK_W1_HE			0xF2410000	/* Unknown */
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
 * 0x0200 and the primary 20 MHz of the channel at 80 MHz, 0 at 20 MHz. That
 * the 0x0200 is the bandwidth is inferred.
 */
#define B67_LINK_W12_BW			GENMASK(9, 8)
#define B67_LINK_W12_SUBBAND		GENMASK(15, 12)
#define B67_LINK_W13_BW			GENMASK(20, 19)
#define B67_LINK_W13_HE			0x02410000	/* Unknown */
/*
 * Word 11 belongs to someone else: it is read from the record before every
 * copy and written back.
 */
#define B67_LINK_KEPT			11

/* Written when a slot starts and ends; what it does is not known */
#define B67_MMIO_UNK_874		0x874
#define  B67_UNK_874_SLOT(slot)		(0x5000 | (slot))

/*
 * The command to the second PSM before the copy of a station's link record;
 * polled for 1 ms at most, about 14 times the 72 us that the stock driver's
 * commands took at most (ofdma-dl.md 16.16.11 Q4 [M])
 */
#define B67_PSMX_CMD			0x00000100
#define B67_PSMX_CMD_TIMEOUT_US		1000
#define B67_SHM_SH_X_UNK_0F6		0x00F6
#define B67_SHM_SH_X_CMD		0x01C0
#define  B67_CMD_LINK_PART		1
#define  B67_CMD_LINK			9
#define  B67_CMD_DONE			2	/* Once it is taken */
#define B67_SHM_SH_X_CMD_UNK_1C2	0x01C2
#define  B67_CMD_UNK_1C2_FREE		1	/* A station's last one (inferred) */
#define  B67_CMD_UNK_1C2_START		7	/* Its first one (inferred) */
#define B67_SHM_SH_X_CMD_UNK_1C6	0x01C6
#define B67_SHM_SH_X_CMD_SLOT		0x01C8

/*
 * The rates other than legacy ones that a record may have, by format, streams,
 * bandwidth, LDPC and STBC (as in b67_rate), a bit for each MCS of a stream
 * with the long GI, with the short one and, of HE alone, with the longest; of
 * HE with the 2x LTF and a GI of 1.6 us and of 0.8 us, and with the 4x LTF and
 * one of 3.2 us. The first two are those of the captured entries of both
 * cores, of a station's rates or of a fixed one (rates-ax.md 11). The encoder
 * would give the others, but they were never seen, and what the hardware does
 * with them is not known. Of one stream, VHT without STBC was seen beamformed
 * only (+0 bit 7, rates-ax.md 9), as was HE but at MCS 0 and at 80 MHz MCS 1
 * to 9; they are inferred to do without it. VHT with LDPC at 80 MHz was seen
 * for a station that never passed data, or at a fixed rate. STBC is of one
 * stream of HT and VHT alone.
 *
 * HE without LDPC, of BCC, is of 20 MHz and MCS 0 to 9 alone [std]. The stock
 * driver's fixed rates of it, of one and two streams at MCS 0 to 9 with the GI
 * of 0.8 us, are of both cores, and were acked on both bands as far as the
 * link took them; its entries differ from those with LDPC in PLCP bit 33 alone
 * (rates-ax.md 2, its session 6d, and 11; rates-vht-he.md 5 [M]). Of 1.6 us
 * it was seen of one stream at MCS 7 alone, which is left out: a lone rate of
 * the long GI would be the first rate and each step down of rate control
 * (b67_rc_chain_mcs(), b67_rc_lower()). No station of it was captured, so the
 * stock driver's records of one are not known.
 *
 * HE at 3.2 us with the 4x LTF, of the user's mask or with ax_he32
 * (b67_rc_he_gis()): the stock driver's forced entries of it, of one and two
 * streams at MCS 0 to 11 at 40 and 80 MHz with LDPC, and at 20 MHz four with
 * LDPC and one without on 2.4 GHz and two without on 5 GHz, are its records of
 * 1.6 us but for PLCP bit 21, the low bit of the GI and LTF field, and no
 * other write of the host depends on the GI: the encoding has no input of the
 * band. Their PPDUs were acked, with the time of the 4x LTF at all three
 * widths and on both bands (rates-ax.md 2, E16 and its session 6d [M]). A
 * station's record, of the same entries, is inferred to take that bit as well,
 * and so are the other rates of BCC (E16 [I]).
 */
static const struct {
	u8 format;
	u8 streams;
	u8 bw;
	bool ldpc;
	bool stbc;
	u16 mcs[3];
} b67_rates_known[] = {
	{ B67_FORMAT_HT, 1, 0, false, false, { 0x089, 0x000 } },
	{ B67_FORMAT_HT, 1, 0, false, true, { 0x03f, 0x000 } },
	{ B67_FORMAT_HT, 1, 0, true, true, { 0x0ff, 0x0ff } },
	{ B67_FORMAT_HT, 1, 1, false, false, { 0x0ff, 0x080 } },
	{ B67_FORMAT_HT, 1, 1, true, true, { 0x0fe, 0x03e } },
	{ B67_FORMAT_HT, 2, 0, false, false, { 0x0ff, 0x09c } },
	{ B67_FORMAT_HT, 2, 0, true, false, { 0x0ff, 0x07f } },
	{ B67_FORMAT_HT, 2, 1, false, false, { 0x0ff, 0x000 } },
	{ B67_FORMAT_HT, 2, 1, true, false, { 0x0fe, 0x016 } },
	{ B67_FORMAT_VHT, 1, 0, false, false, { 0x1ff, 0x0dd } },
	{ B67_FORMAT_VHT, 1, 0, false, true, { 0x001, 0x000 } },
	{ B67_FORMAT_VHT, 1, 0, true, false, { 0x1ff, 0x0ff } },
	{ B67_FORMAT_VHT, 1, 0, true, true, { 0x1fd, 0x1fd } },
	{ B67_FORMAT_VHT, 1, 1, false, false, { 0x3ff, 0x000 } },
	{ B67_FORMAT_VHT, 1, 1, true, false, { 0x1fe, 0x0fe } },
	{ B67_FORMAT_VHT, 1, 2, false, false, { 0x3ff, 0x3fc } },
	{ B67_FORMAT_VHT, 1, 2, false, true, { 0x2f0, 0x3f0 } },
	{ B67_FORMAT_VHT, 1, 2, true, false, { 0x200, 0x200 } },
	{ B67_FORMAT_VHT, 2, 0, false, false, { 0x1ff, 0x1ff } },
	{ B67_FORMAT_VHT, 2, 0, true, false, { 0x1ff, 0x01f } },
	{ B67_FORMAT_VHT, 2, 1, false, false, { 0x3ff, 0x000 } },
	{ B67_FORMAT_VHT, 2, 1, true, false, { 0x3fe, 0x004 } },
	{ B67_FORMAT_VHT, 2, 2, false, false, { 0x3ff, 0x2ff } },
	{ B67_FORMAT_VHT, 2, 2, true, false, { 0x3ff, 0x200 } },
	{ B67_FORMAT_HE, 1, 0, false, false, { 0x000, 0x3ff, 0x3ff } },
	{ B67_FORMAT_HE, 1, 0, true, false, { 0xfff, 0xffe, 0xfff } },
	{ B67_FORMAT_HE, 1, 1, true, false, { 0x7ff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 1, 2, true, false, { 0x7fe, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 0, false, false, { 0x000, 0x3ff, 0x3ff } },
	{ B67_FORMAT_HE, 2, 0, true, false, { 0xfff, 0xcdf, 0xfff } },
	{ B67_FORMAT_HE, 2, 1, true, false, { 0xfff, 0xfff, 0xfff } },
	{ B67_FORMAT_HE, 2, 2, true, false, { 0xfff, 0xfff, 0xfff } },
};

/*
 * Loaded once at the up, the same in every capture and band. Open question: what
 * they are. From B67_SP1_UNK256 on, 256 bytes each.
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
	void __iomem *link_io;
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

static const struct b67_rec *
b67_txrec_find(const struct b67_txrec *txrec, u8 type, u8 slot)
{
	unsigned int i;

	for (i = 0; i < txrec->n_recs; i++)
		if (txrec->recs[i].type == type && txrec->recs[i].slot == slot)
			return &txrec->recs[i];
	return NULL;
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

	err = b67_m2m_copy(b67_rx_m2m(txrec->wl->rx), sp1_offset,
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

static int b67_txrec_copy_unk256(struct b67_txrec *txrec)
{
	struct b67_wl *wl = txrec->wl;
	unsigned int i, n;
	int err = 0;

	for (i = 0; i < 2 * ARRAY_SIZE(b67_unk256_order) && !err; i++) {
		n = b67_unk256_order[i / 2];
		if (i % 2 == 0)
			b67_write16(wl, B67_MMIO_UNK_878,
				    B67_UNK_878_COPY);
		b67_txrec_fill(txrec, b67_unk256[n],
			       B67_REC_UNK256_WORDS);
		err = b67_txrec_copy(txrec, B67_SP1_UNK256 + 0x100 * n,
				     B67_REC_UNK256_WORDS);
		if (i % 2 || err)
			b67_write16(wl, B67_MMIO_UNK_878,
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
		"PSM-X command for slot %u %s: 0x%08x; answer %u, 0x0f6 %u, maccontrol 0x%08x, reason 0x%08x, PSM-X maccontrol 0x%08x, reason 0x%08x\n",
		slot, what, val, b67_shmx_read16(wl, B67_SHM_SH_X_CMD),
		b67_shmx_read16(wl, B67_SHM_SH_X_UNK_0F6),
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
	u32 val;
	int err;

	val = b67_read32(wl, B67_MMIO_PSMX_MACCMD);
	if (val & B67_PSMX_CMD) {
		b67_txrec_command_err(txrec, slot, "still pending", val);
		return -EBUSY;
	}
	b67_shmx_write16(wl, B67_SHM_SH_X_CMD_UNK_1C2, unk_1c2);
	b67_shmx_write16(wl, B67_SHM_SH_X_CMD_UNK_1C6, 1);
	b67_shmx_write16(wl, B67_SHM_SH_X_CMD_SLOT, slot);
	b67_shmx_write16(wl, B67_SHM_SH_X_CMD, cmd);
	b67_write32(wl, B67_MMIO_PSMX_MACCMD, B67_PSMX_CMD);
	err = read_poll_timeout_atomic(b67_read32, val, !(val & B67_PSMX_CMD),
				       10, B67_PSMX_CMD_TIMEOUT_US, false, wl,
				       B67_MMIO_PSMX_MACCMD);
	if (err) {
		b67_txrec_command_err(txrec, slot, "not taken", val);
		return err;
	}
	txrec->cmds++;
	if (b67_shmx_read16(wl, B67_SHM_SH_X_CMD) != B67_CMD_DONE)
		txrec->cmds_odd++;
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
	kept = readl(txrec->link_io + B67_SP1_LINK(slot) -
		     B67_SP1_LINK(0) + B67_LINK_KEPT * sizeof(u32));
	txrec->buf[B67_LINK_KEPT] = cpu_to_le32(kept);
	err = b67_txrec_copy(txrec, B67_SP1_LINK(slot), n_words);
	if (!err)
		b67_shmx_write16(txrec->wl, B67_SHM_SH_X_UNK_0F6,
				 1);
	return err;
}

/* All 64 bytes after command 9, 48 after command 1 */
static int __b67_txrec_copy_link(struct b67_txrec *txrec, u8 slot,
				 u16 unk_1c2, const u32 *words,
				 unsigned int n_words)
{
	return __b67_txrec_copy_link_cmd(txrec, slot, unk_1c2,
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
	err = __b67_txrec_copy_link(txrec, slot, 0, words, n_words);
	b67_mac_resume(wl);
	return err;
}

/* At the start and the end of a slot, with the MAC suspended */
void b67_txrec_slot(struct b67_txrec *txrec, u8 slot)
{
	b67_write16(txrec->wl, B67_MMIO_UNK_874,
		    B67_UNK_874_SLOT(slot));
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
static void b67_rate_entry(u32 *entry, const struct b67_rate *rate,
			   u16 ctl, const u8 (*power)[2])
{
	bool short_pre = b67_rate_short(rate, ctl);
	u16 rts = b67_rate_rts(rate, ctl);
	u64 plcp = b67_rate_plcp(rate);
	u8 pwr[3][2], own;

	memset(pwr, B67_RATE_POWER_NONE, sizeof(pwr));
	memcpy(pwr, power, (rate->bw + 1) * sizeof(pwr[0]));
	own = pwr[rate->bw][ctl & B67_RATE_CTL_BF ? 1 : 0];

	ctl |= FIELD_PREP(B67_RATE_CTL_RTS_RATE,
			  FIELD_GET(B67_RATE_CODE, rts) & 0xF);
	if (FIELD_GET(B67_RATE_FORMAT, rts) != B67_FORMAT_CCK)
		ctl |= B67_RATE_CTL_OFDM;
	if (rts == B67_CCK_RATE_11MB)
		ctl |= B67_RATE_CTL_CCK_11;
	entry[0] = FIELD_PREP(B67_RATE_W0_CTL, ctl) |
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
 * Of the table above: 0 for the long GI, 1 for the short one, 2 for HE's 3.2
 * us, or -1. HE's code 0, the 1x LTF, is never written: the stock driver's
 * `wl` writes 1 for it (rates-vht-he.md 3, rates-ax.md 2 E16 [M]).
 */
static int b67_rate_gi(const struct b67_rate *rate)
{
	if (rate->format != B67_FORMAT_HE)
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
 * hardware takes 0x7e as a power then (9.5, inferred).
 */
bool b67_rate_bf_power(u8 format, u8 streams, u8 mcs)
{
	if (format == B67_FORMAT_CCK)
		return false;
	if (format == B67_FORMAT_VHT ||
	    (format == B67_FORMAT_HE && streams == 2))
		return mcs != 8 && mcs != 9;
	return true;
}

/*
 * Whether a record may have the rate. The entries of 12 and 48 MBit/s and of 2
 * and 5.5 MBit/s are not captured (inferred). 9 MBit/s is never used: it is not
 * captured either, and no MCS has its modulation and code rate, by which the
 * power of the other OFDM rates is (rates-ax.md 5 and 11). Nothing is
 * beamformed without a power of its own for that. Of one core, the stock
 * driver's entries differ from those of both in the mask and the power alone,
 * and are of one stream without beamforming (phy/chains.md 6); STBC takes two
 * cores.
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
			 rate->streams != 1 || rate->stbc ||
			 !b67_rate_bf_power(rate->format, rate->streams,
					    rate->mcs)))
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
 * and code rate
 */
static int b67_rate_power(struct b67_wl *wl, u16 chanspec, unsigned int bw,
			  int limit, const struct b67_rate *rate)
{
	/* By the OFDM rate's index: 6 and 9 Mbit/s that of MCS 0, then 1 to 6 */
	static const u8 ofdm_mcs[8] = { 0, 0, 1, 2, 3, 4, 5, 6 };
	unsigned int mcs = rate->mcs;

	switch (rate->format) {
	case B67_FORMAT_CCK:
		return wl->phy->power_cck(chanspec, limit);
	case B67_FORMAT_OFDM:
		mcs = ofdm_mcs[b67_ofdm_idx[rate->legacy & 7]];
	}
	return wl->phy->power_mcs(chanspec, bw, mcs, limit, rate->cores);
}

/*
 * An entry with the chanspec's power at each bandwidth up to the rate's,
 * within the limit, sent on the part of the channel that has the primary 20
 * MHz. With beamforming it is the same where there is one. A beamformed entry
 * takes that power, and VHT's has 1 in bits 15:12 too, as the stock driver's
 * (rates-vht-he.md 8.3). The microcode then sounds the station, and sends with
 * STBC while it has no steering (inferred). Of one core there is none: the
 * stock driver's entries of one core have 0x7e there, of every rate at
 * 36/20 and at 149/80 (phy/chains.md 6.1), and none of them is beamformed.
 */
static int b67_rate_fill(struct b67_wl *wl, u16 chanspec, int limit,
			 const struct b67_rate *rate, u16 ctl, u32 *entry)
{
	struct b67_rate r = *rate;
	u8 power[3][2];
	unsigned int bw;
	bool no_bf;
	int own;

	if (!b67_rate_known(rate))
		return -EINVAL;
	no_bf = !b67_rate_bf_power(rate->format, rate->streams, rate->mcs) ||
		rate->cores != B67_RATE_CORES;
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
	if (rate->bf && rate->format == B67_FORMAT_VHT)
		ctl |= FIELD_PREP(B67_RATE_CTL_VHT_BF, 1);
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

	if (!modparam_ax_rec_rate ||
	    b67_txrec_find(txrec, B67_REC_RATE, B67_TXH_SLOT_SELF))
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
	unsigned int tid;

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
	if (link->format >= B67_FORMAT_HT)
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
		words[1] |= B67_LINK_W1_HE;
		words[7] = B67_LINK_W7_HE;
		/* With those of a user of DL OFDMA (ofdma-dl.md 16.3.2) */
		if (link->bfee)
			words[10] = (b67_band_2g(txrec->wl) ?
				     B67_LINK_W10_HE_2G :
				     B67_LINK_W10_HE_5G) | link->dl_link;
		words[13] = B67_LINK_W13_HE |
			    FIELD_PREP(B67_LINK_W13_BW, link->bw);
	}
	return __b67_txrec_copy_link_cmd(txrec, slot,
					 first ? B67_CMD_UNK_1C2_START : 0,
					 part && !link->moved ?
					 B67_CMD_LINK_PART : B67_CMD_LINK,
					 words,
					 part ? B67_REC_LINK_PART_WORDS :
						B67_REC_LINK_WORDS);
}

/* The slot's end, with the MAC suspended */
int b67_txrec_sta_free(struct b67_txrec *txrec, u8 slot)
{
	int err;

	err = b67_txrec_command(txrec, slot, B67_CMD_UNK_1C2_FREE,
				B67_CMD_LINK);
	b67_txrec_slot(txrec, slot);
	return err;
}

/* The fixed-rate slot's link record is the driver's own */
static bool b67_txrec_link_own(struct b67_txrec *txrec)
{
	return modparam_ax_rec_link &&
	       !b67_txrec_find(txrec, B67_REC_LINK,
			       B67_TXH_SLOT_SELF);
}

/* The BSS index of the fixed-rate slot's link record without a BSS */
u8 b67_txrec_idle_bss(const struct b67_txrec *txrec)
{
	return b67_band_2g(txrec->wl) ? 0 : B67_LINK_W0_BSS_5G;
}

/* Without a BSS */
static void b67_txrec_link_idle(const struct b67_txrec *txrec,
				u32 *words)
{
	words[0] = B67_LINK_W0 | b67_txrec_idle_bss(txrec);
	words[1] = modparam_ax_rec_link_key;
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
	b67_txrec_link_idle(txrec, words);
	for (i = 0; i < ARRAY_SIZE(n_words) && !err; i++)
		err = b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF,
					  words, n_words[i]);
	return err;
}

/*
 * The fixed-rate slot's link record for a BSS, 64 bytes at first and 48 later.
 * That an open one has no key word is inferred: one in addition to another BSS
 * has 0 there. With the MAC suspended.
 */
int b67_txrec_bss(struct b67_txrec *txrec, u8 bss, u16 key, bool first)
{
	u32 words[B67_REC_LINK_WORDS] = { B67_LINK_W0 | bss, key };

	if (!b67_txrec_link_own(txrec))
		return 0;
	return __b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF, 0, words,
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

/* As it was before the BSS; with the MAC suspended */
int b67_txrec_bss_stop(struct b67_txrec *txrec)
{
	u32 words[B67_REC_LINK_WORDS] = { };

	if (!b67_txrec_link_own(txrec))
		return 0;
	b67_txrec_link_idle(txrec, words);
	return __b67_txrec_copy_link(txrec, B67_TXH_SLOT_SELF, 0, words,
				     B67_REC_LINK_PART_WORDS);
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

/* In an up: the 256-byte records, before the MAC enable */
int b67_txrec_load_early(struct b67_txrec *txrec)
{
	int err = 0;

	b67_txrec_drop(txrec);
	txrec->copies = 0;
	txrec->cmds = 0;
	txrec->cmds_odd = 0;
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
	    !(t == B67_REC_LINK && n_words == B67_REC_LINK_WORDS) &&
	    !(t == B67_REC_LINK && n_words == B67_REC_LINK_PART_WORDS))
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
	if (!txrec->wl->up || !txrec->wl->tuned)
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
	iounmap(txrec->link_io);
	dma_free_coherent(txrec->wl->core->dma_dev,
			  B67_REC_WORDS_MAX * sizeof(u32), txrec->buf,
			  txrec->buf_dma);
	kfree(txrec);
}

/* After the TX rings, whose allocation sets the DMA mask */
struct b67_txrec *b67_txrec_alloc(struct b67_wl *wl)
{
	struct b67_txrec *txrec;

	txrec = kzalloc(sizeof(*txrec), GFP_KERNEL);
	if (!txrec)
		return ERR_PTR(-ENOMEM);
	txrec->wl = wl;
	txrec->buf = dma_alloc_coherent(wl->core->dma_dev,
					B67_REC_WORDS_MAX * sizeof(u32),
					&txrec->buf_dma, GFP_KERNEL);
	if (!txrec->buf) {
		kfree(txrec);
		return ERR_PTR(-ENOMEM);
	}
	txrec->link_io = ioremap(wl->core->bus->window_phys +
				 B67_SP1_WINDOW + B67_SP1_LINK(0),
				 B67_SP1_LINK(B67_LINK_SLOTS) -
				 B67_SP1_LINK(0));
	if (!txrec->link_io) {
		b67_txrec_free(txrec);
		return ERR_PTR(-ENOMEM);
	}
	return txrec;
}
