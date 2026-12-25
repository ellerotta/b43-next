// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The 802.11ax cores of the BCA SoCs: the rate of a received PPDU
 *
 * The PHY area of an RX buffer holds the SIG fields of the PPDU as received.
 * CCK, legacy OFDM, HT, VHT SU, HE SU, HE ER SU and EHT SU PPDUs are decoded,
 * and HE TB PPDUs known by their kind; how the others are laid out is not known.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/unaligned.h>
#include <net/ieee80211_radiotap.h>
#include <net/mac80211.h>

#include "plcp.h"
#include "b67.h"

/*
 * The PHY area: the L-SIG of an HT, VHT or HE PPDU, and 0 for the others; the
 * kind of the PPDU; and its SIG fields. Those of a legacy OFDM PPDU are its
 * L-SIG, those of a CCK one its PLCP header.
 */
#define B67_PHY_LSIG			0
#define B67_PHY_KIND			3
#define  B67_PHY_KIND_CCK		0
#define  B67_PHY_KIND_LEGACY		1
#define  B67_PHY_KIND_HT		2
#define  B67_PHY_KIND_VHT		3
#define  B67_PHY_KIND_HE		4
#define  B67_PHY_KIND_HE_ER_SU		0x0c	/* Of 242 and 106 tones [hw] */
#define  B67_PHY_KIND_HE_TB		0x1c	/* monitor.md 4.1 */
/*
 * Of EHT: the format in bits 2:0 and a type above, which is 3 of a triggered
 * PPDU. The stock driver reads the types 0 to 2 alike [its code]. The SU PPDUs
 * of a Pixel 10 Pro have one of them; b67_rx_status_fill() logs the first one,
 * which tells it.
 */
#define  B67_PHY_KIND_EHT		5
#define  B67_PHY_KIND_EHT_1		0x0d
#define  B67_PHY_KIND_EHT_2		0x15
#define B67_PHY_SIG			4

/* A CCK PPDU has its PLCP header in place of SIG fields */
#define B67_CCK_SIGNAL			4
#define B67_CCK_SERVICE			5
#define  B67_CCK_SERVICE_PBCC		0x08
#define B67_CCK_LENGTH			6	/* In us */
#define B67_CCK_CRC			8

#define B67_LSIG_RATE			0x00000F
#define B67_LSIG_LENGTH			0x01FFE0
#define B67_LSIG_PARITY			0x03FFFF	/* Even over these */

#define HE_PREP(field, val) \
	le16_encode_bits(val, IEEE80211_RADIOTAP_HE_##field)

const u8 b67_ofdm_idx[8] = { 6, 4, 2, 0, 7, 5, 3, 1 };

/* Returns whether the rate and the parity are valid */
static bool b67_lsig(const u8 *p, unsigned int *rate, unsigned int *len)
{
	u32 sig = get_unaligned_le24(p);
	unsigned int r = FIELD_GET(B67_LSIG_RATE, sig);

	if (!(r & 8) || hweight32(sig & B67_LSIG_PARITY) & 1)
		return false;
	*rate = b67_ofdm_idx[r & 7];
	*len = FIELD_GET(B67_LSIG_LENGTH, sig);
	return true;
}

/*
 * The CRC of the first @n bits of @bits, in the order received. @poly has its
 * bits in that order too, its highest power first.
 */
static u32 b67_crc(u64 bits, unsigned int n, u32 poly, u32 ones)
{
	u32 crc = ones;

	for (; n; n--, bits >>= 1) {
		bool fb = (crc ^ bits) & 1;

		crc >>= 1;
		if (fb)
			crc ^= poly;
	}
	return crc ^ ones;
}

static u32 b67_sig_crc(u64 sig, unsigned int n)
{
	return b67_crc(sig, n, 0xE0, 0xFF);
}

/* By their index in the 2.4 GHz band's bitrates */
static const u16 b67_cck_rates[B67_RATES_CCK] = {
	B67_CCK_RATE_1MB, B67_CCK_RATE_2MB, B67_CCK_RATE_5MB, B67_CCK_RATE_11MB,
};

static bool b67_plcp_cck(const u8 *phy, unsigned int len,
			 struct ieee80211_rx_status *status)
{
	unsigned int i, signal;

	if (status->band != NL80211_BAND_2GHZ ||
	    memchr_inv(phy, 0, B67_PHY_KIND) ||
	    phy[B67_CCK_SERVICE] & B67_CCK_SERVICE_PBCC ||
	    b67_crc(get_unaligned_le32(&phy[B67_CCK_SIGNAL]), 32,
		    0x8408, 0xFFFF) !=
	    get_unaligned_le16(&phy[B67_CCK_CRC]))
		return false;

	for (i = 0; i < B67_RATES_CCK; i++) {
		/* The SIGNAL, the rate in 100 kbit/s */
		signal = FIELD_GET(B67_RATE_CODE, b67_cck_rates[i]);
		if (phy[B67_CCK_SIGNAL] != signal)
			continue;
		if (get_unaligned_le16(&phy[B67_CCK_LENGTH]) !=
		    DIV_ROUND_UP(len * 80, signal))
			return false;
		status->encoding = RX_ENC_LEGACY;
		status->rate_idx = i;
		return true;
	}
	return false;
}

/* The SIG fields of an HT or VHT PPDU, as one number from bit 0 of the first */
static u64 b67_ht_vht_sig(const u8 *phy)
{
	return get_unaligned_le32(&phy[B67_PHY_SIG]) |
	       (u64)get_unaligned_le16(&phy[B67_PHY_SIG + 4]) << 32;
}

/*
 * Not of MCS 32, nor of unequal modulation, which b67 does not announce: a
 * station's last RX rate may be no such one, as cfg80211 has no bitrate for it
 */
static bool b67_plcp_ht(const u8 *phy, unsigned int len,
			struct ieee80211_rx_status *status)
{
	u64 sig = b67_ht_vht_sig(phy);
	unsigned int rate, length;

	if (!b67_lsig(&phy[B67_PHY_LSIG], &rate, &length) ||
	    !(sig & B67_HT_RESERVED) || (sig & B67_HT_TAIL) ||
	    b67_sig_crc(sig, B67_HT_VHT_CRC_OFS) !=
	    FIELD_GET(B67_HT_VHT_CRC, sig) ||
	    FIELD_GET(B67_HT_MCS, sig) > 31)
		return false;
	if (!(sig & B67_HT_AGGREGATION) &&
	    FIELD_GET(B67_HT_LENGTH, sig) != len)
		return false;

	status->encoding = RX_ENC_HT;
	status->bw = sig & B67_HT_BW_40 ? RATE_INFO_BW_40 :
					     RATE_INFO_BW_20;
	status->rate_idx = FIELD_GET(B67_HT_MCS, sig);
	if (sig & B67_HT_SHORT_GI)
		status->enc_flags |= RX_ENC_FLAG_SHORT_GI;
	if (sig & B67_HT_LDPC)
		status->enc_flags |= RX_ENC_FLAG_LDPC;
	status->enc_flags |= FIELD_GET(B67_HT_STBC, sig)
			     << RX_ENC_FLAG_STBC_SHIFT;
	return true;
}

const u8 b67_bws[4] = {
	RATE_INFO_BW_20, RATE_INFO_BW_40, RATE_INFO_BW_80, RATE_INFO_BW_160,
};

static bool b67_plcp_vht_su(const u8 *phy,
			    struct ieee80211_rx_status *status)
{
	u64 sig = b67_ht_vht_sig(phy);
	unsigned int rate, length, group, nsts;
	bool stbc = sig & B67_VHT_STBC;

	/* Group 0 is an SU PPDU to an AP, 63 one from an AP */
	group = FIELD_GET(B67_VHT_GROUP, sig);
	nsts = FIELD_GET(B67_VHT_NSTS, sig) + 1;
	if (!b67_lsig(&phy[B67_PHY_LSIG], &rate, &length) ||
	    (group && group != 63) || !(sig & B67_VHT_RESERVED1) ||
	    !(sig & B67_VHT_RESERVED2) || !(sig & B67_VHT_RESERVED3) ||
	    (sig & B67_VHT_TAIL) ||
	    b67_sig_crc(sig, B67_HT_VHT_CRC_OFS) !=
	    FIELD_GET(B67_HT_VHT_CRC, sig) ||
	    FIELD_GET(B67_VHT_MCS, sig) > 11 || (stbc && nsts & 1))
		return false;

	status->encoding = RX_ENC_VHT;
	status->bw = b67_bws[FIELD_GET(B67_VHT_BW, sig)];
	status->rate_idx = FIELD_GET(B67_VHT_MCS, sig);
	status->nss = stbc ? nsts / 2 : nsts;
	if (sig & B67_VHT_SHORT_GI)
		status->enc_flags |= RX_ENC_FLAG_SHORT_GI;
	if (sig & B67_VHT_LDPC)
		status->enc_flags |= RX_ENC_FLAG_LDPC;
	if (stbc)
		status->enc_flags |= 1 << RX_ENC_FLAG_STBC_SHIFT;
	return true;
}

/*
 * The HE-LTF symbols of 1 to 8 space-time streams, as radiotap's code: 1, 2,
 * 4, 4, 6, 6, 8 and 8 symbols [std], which radiotap has as 0 (1x) to 4 (8x)
 */
static const u8 b67_he_ltfs[8] = { 0, 1, 2, 2, 3, 3, 4, 4 };

/*
 * An HE SU PPDU, or with @er an HE ER SU one, whose SIG-A is the same but for
 * the Bandwidth field: its RU in the primary 20 MHz, of 242 tones with MCS 0
 * to 2, or the upper one of 106 tones with MCS 0, of one stream [std]. Where
 * the RU is in the 80 MHz, which radiotap has too, is not marked known: the
 * PHY area does not have it.
 */
static bool b67_plcp_he_su(u64 sig, bool er,
			   struct ieee80211_rx_status *status,
			   struct ieee80211_radiotap_he *he)
{
	unsigned int mcs = FIELD_GET(B67_HE_SU_MCS, sig);
	unsigned int bw = FIELD_GET(B67_HE_SU_BW, sig);
	bool dcm = sig & B67_HE_SU_DCM;
	bool stbc = sig & B67_HE_SU_STBC;
	bool doppler = sig & B67_HE_SU_DOPPLER;
	unsigned int nsts, nss, ltf, gi;

	if (!(sig & B67_HE_SU_FORMAT) || !(sig & B67_HE_SU_RESERVED1) ||
	    !(sig & B67_HE_SU_RESERVED2) || (sig & B67_HE_SU_TAIL) ||
	    (b67_sig_crc(sig, B67_HE_CRC_OFS) & 0xF) !=
	    FIELD_GET(B67_HE_CRC, sig) || mcs > 11)
		return false;
	if (er && (bw > B67_HE_ER_SU_106 ||
		   mcs > (bw == B67_HE_ER_SU_106 ? 0 : 2)))
		return false;

	switch (FIELD_GET(B67_HE_SU_GI_LTF, sig)) {
	case 0:
		ltf = IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE_1X;
		gi = NL80211_RATE_INFO_HE_GI_0_8;
		break;
	case 1:
		ltf = IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE_2X;
		gi = NL80211_RATE_INFO_HE_GI_0_8;
		break;
	case 2:
		ltf = IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE_2X;
		gi = NL80211_RATE_INFO_HE_GI_1_6;
		break;
	default:
		ltf = IEEE80211_RADIOTAP_HE_DATA5_LTF_SIZE_4X;
		gi = NL80211_RATE_INFO_HE_GI_3_2;
		/* Both set say this, and that neither is used */
		if (dcm && stbc) {
			gi = NL80211_RATE_INFO_HE_GI_0_8;
			dcm = false;
			stbc = false;
		}
	}
	if (doppler)
		nsts = FIELD_GET(B67_HE_SU_NSTS_DOPPLER, sig) + 1;
	else
		nsts = FIELD_GET(B67_HE_SU_NSTS, sig) + 1;
	nss = stbc ? 1 : nsts;
	if ((stbc && nsts != 2) || (er && nss != 1))
		return false;

	status->encoding = RX_ENC_HE;
	if (er) {
		status->bw = RATE_INFO_BW_HE_RU;
		status->he_ru = bw == B67_HE_ER_SU_106 ?
				NL80211_RATE_INFO_HE_RU_ALLOC_106 :
				NL80211_RATE_INFO_HE_RU_ALLOC_242;
	} else {
		status->bw = b67_bws[bw];
	}
	status->rate_idx = mcs;
	status->nss = nss;
	status->he_dcm = dcm;
	status->he_gi = gi;
	if (sig & B67_HE_SU_LDPC)
		status->enc_flags |= RX_ENC_FLAG_LDPC;
	/* Which mac80211 takes as the space-time streams of an HE PPDU */
	if (stbc)
		status->enc_flags |= nsts << RX_ENC_FLAG_STBC_SHIFT;
	status->flag |= RX_FLAG_RADIOTAP_HE;

	/* mac80211 adds what is in the status */
	he->data1 = cpu_to_le16((er ? IEEE80211_RADIOTAP_HE_DATA1_FORMAT_EXT_SU :
				      IEEE80211_RADIOTAP_HE_DATA1_FORMAT_SU) |
				IEEE80211_RADIOTAP_HE_DATA1_BSS_COLOR_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_BEAM_CHANGE_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_UL_DL_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_DATA_MCS_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_DATA_DCM_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_CODING_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_LDPC_XSYMSEG_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_STBC_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_SPTL_REUSE_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_BW_RU_ALLOC_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA1_DOPPLER_KNOWN);
	he->data2 = cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA2_GI_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA2_PRE_FEC_PAD_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA2_TXBF_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA2_PE_DISAMBIG_KNOWN |
				IEEE80211_RADIOTAP_HE_DATA2_TXOP_KNOWN);
	he->data3 = HE_PREP(DATA3_BSS_COLOR,
			    FIELD_GET(B67_HE_SU_BSS_COLOR, sig)) |
		    HE_PREP(DATA3_BEAM_CHANGE,
			    !!(sig & B67_HE_SU_BEAM_CHANGE)) |
		    HE_PREP(DATA3_UL_DL, !!(sig & B67_HE_SU_UL)) |
		    HE_PREP(DATA3_LDPC_XSYMSEG,
			    !!(sig & B67_HE_SU_LDPC_XSYMSEG));
	he->data4 = HE_PREP(DATA4_SU_MU_SPTL_REUSE,
			    FIELD_GET(B67_HE_SU_SPTL_REUSE, sig));
	he->data5 = HE_PREP(DATA5_LTF_SIZE, ltf) |
		    HE_PREP(DATA5_PRE_FEC_PAD,
			    FIELD_GET(B67_HE_SU_PRE_FEC_PAD, sig)) |
		    HE_PREP(DATA5_TXBF, !!(sig & B67_HE_SU_TXBF)) |
		    HE_PREP(DATA5_PE_DISAMBIG,
			    !!(sig & B67_HE_SU_PE_DISAMBIG));
	he->data6 = HE_PREP(DATA6_DOPPLER, doppler) |
		    HE_PREP(DATA6_TXOP, FIELD_GET(B67_HE_SU_TXOP, sig));
	/*
	 * The HE-LTF symbols follow from NSTS [std] (monitor.md 4.2); with
	 * Doppler there are midambles, whose rule is not taken here
	 */
	if (doppler) {
		he->data2 |= cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA2_MIDAMBLE_KNOWN);
		he->data6 |= HE_PREP(DATA6_MIDAMBLE_PDCTY,
				     !!(sig & B67_HE_SU_MIDAMBLE));
	} else {
		he->data2 |= cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA2_NUM_LTF_SYMS_KNOWN);
		he->data5 |= HE_PREP(DATA5_NUM_LTF_SYMS, b67_he_ltfs[nsts - 1]);
	}
	return true;
}

/*
 * An HE TB PPDU, of which only the format is known (monitor.md 4.1, 4.2): its
 * bytes 4 to 9 are not an HE-SIG-A, and its L-SIG may fail the parity, so
 * neither is checked (ofdma-ul.md 10.3, 10.6). Its colour, spatial reuse,
 * TXOP, RU, MCS and NSS are not in the RX data: none is marked known. The rate
 * is HE-MCS 0 of one stream at 20 MHz, as of a PPDU not decoded, since
 * mac80211 drops an HE frame of no stream; so radiotap's NSTS, which has no
 * bit of its own to say that it is known, has 1 and not 0. mac80211 has no
 * status of a rate not known either: it takes the rate of each data frame as
 * its station's last RX rate, so the station's shows as that one. With UL
 * OFDMA, b67_plcp_he_tb_trig() gives one of a user its trigger's rate.
 */
static void b67_plcp_he_tb(struct ieee80211_rx_status *status,
			   struct ieee80211_radiotap_he *he)
{
	status->encoding = RX_ENC_HE;
	status->rate_idx = 0;
	status->nss = 1;
	status->flag |= RX_FLAG_RADIOTAP_HE;
	he->data1 = cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA1_FORMAT_TRIG);
	he->data2 = 0;
	he->data3 = 0;
	he->data4 = 0;
	he->data5 = 0;
	he->data6 = 0;
}

/*
 * An EHT PPDU of one user: U-SIG at @sig, and EHT-SIG from its byte 6 on, as
 * the stock driver's code reads them, and as a Pixel 10 Pro's are: all that is
 * checked here held for each frame of its. The CRC of U-SIG is not checked:
 * whether the hardware leaves it there is not known. mac80211 6.12 has no radiotap
 * field of EHT that a driver fills outside the TLVs, so there is none.
 */
static bool b67_plcp_eht_su(const u8 *sig, struct ieee80211_rx_status *status)
{
	static const u8 gi[] = {
		[B67_EHT_SIG_GI_0_8]	= NL80211_RATE_INFO_EHT_GI_0_8,
		[B67_EHT_SIG_GI_1_6]	= NL80211_RATE_INFO_EHT_GI_1_6,
		[B67_EHT_SIG_GI_0_8_4X]	= NL80211_RATE_INFO_EHT_GI_0_8,
		[B67_EHT_SIG_GI_3_2]	= NL80211_RATE_INFO_EHT_GI_3_2,
	};
	u64 usig = get_unaligned_le64(sig);
	u16 user = get_unaligned_le16(sig + 8);
	unsigned int bw = FIELD_GET(B67_USIG_BW, usig);
	unsigned int mcs = FIELD_GET(B67_EHT_USER_MCS, user);

	if (FIELD_GET(B67_USIG_VERSION, usig) || bw >= ARRAY_SIZE(b67_bws) ||
	    FIELD_GET(B67_USIG_TYPE, usig) != B67_USIG_TYPE_SU ||
	    FIELD_GET(B67_EHT_USER_NSTS, user) > 7)
		return false;

	status->encoding = RX_ENC_EHT;
	status->bw = b67_bws[bw];
	status->rate_idx = mcs;
	/* MCS 14 and 15 are of one stream [std] */
	status->nss = mcs > 13 ? 1 : FIELD_GET(B67_EHT_USER_NSTS, user) + 1;
	status->eht.gi = gi[FIELD_GET(B67_EHT_SIG_GI_LTF, usig)];
	if (user & B67_EHT_USER_LDPC)
		status->enc_flags |= RX_ENC_FLAG_LDPC;
	return true;
}

/*
 * The RU of a trigger's User Info [std], as mt76 and iwlwifi take it: its
 * size, and its offset among those of that size
 */
static bool b67_plcp_ru(unsigned int ru, u8 *size, u8 *offset)
{
	static const struct {
		u8 first;
		u8 last;
		u8 size;
	} rus[] = {
		{ 0, 36, NL80211_RATE_INFO_HE_RU_ALLOC_26 },
		{ 37, 52, NL80211_RATE_INFO_HE_RU_ALLOC_52 },
		{ 53, 60, NL80211_RATE_INFO_HE_RU_ALLOC_106 },
		{ 61, 64, NL80211_RATE_INFO_HE_RU_ALLOC_242 },
		{ 65, 66, NL80211_RATE_INFO_HE_RU_ALLOC_484 },
		{ 67, 67, NL80211_RATE_INFO_HE_RU_ALLOC_996 },
		{ 68, 68, NL80211_RATE_INFO_HE_RU_ALLOC_2x996 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rus); i++)
		if (ru >= rus[i].first && ru <= rus[i].last) {
			*size = rus[i].size;
			*offset = ru - rus[i].first;
			return true;
		}
	return false;
}

/*
 * An HE TB PPDU of b67_plcp_he_tb(), of a user whose trigger is known, with
 * @exact: its rate, RU, GI and HE-LTF from the trigger's Common Info @ci and
 * User Info @ui, as ofdma-ul.md 10.6 has it [I] (the RX data have none of
 * them, 10.4 [M]). Without @exact the trigger is another one of the user's,
 * its last: the status has its rate, and its RU's size, for the station's
 * last RX rate, but radiotap marks none of them known. mac80211 still writes
 * their values to it, as it does those of a PPDU not decoded, and the NSS
 * as the NSTS (b67_plcp_he_tb()). Returns false, with nothing changed, for
 * values that are reserved [std]. What the TB PPDU's own HE-SIG-A has, colour
 * and spatial reuse, is still not known; nor is its TXOP.
 */
bool b67_plcp_he_tb_trig(struct ieee80211_rx_status *status,
			 struct ieee80211_radiotap_he *he, u64 ci, u32 ui,
			 bool exact)
{
	unsigned int gi_ltf = FIELD_GET(B67_TRIG_CI_GI_LTF, ci);
	unsigned int nltf = FIELD_GET(B67_TRIG_CI_NLTF, ci);
	u8 ru, offset;

	/*
	 * GI and HE-LTF 3 is reserved, and so are 5 HE-LTF symbols and more
	 * without Doppler, which the AP does not announce (ofdma-ul.md 3
	 * [M]). A trigger with UL STBC is not taken: stock's had none (4.3
	 * [M]).
	 */
	if (gi_ltf > 2 || nltf > 4 || FIELD_GET(B67_TRIG_UI_MCS, ui) > 11 ||
	    (ci & B67_TRIG_CI_STBC) ||
	    !b67_plcp_ru(FIELD_GET(B67_TRIG_UI_RU, ui), &ru, &offset))
		return false;

	status->rate_idx = FIELD_GET(B67_TRIG_UI_MCS, ui);
	status->nss = FIELD_GET(B67_TRIG_UI_NSS, ui) + 1;
	status->he_dcm = !!(ui & B67_TRIG_UI_DCM);
	/* 1x and 2x HE-LTF go with 1.6 us, 4x with 3.2 us */
	status->he_gi = gi_ltf == 2 ? NL80211_RATE_INFO_HE_GI_3_2 :
				      NL80211_RATE_INFO_HE_GI_1_6;
	status->bw = RATE_INFO_BW_HE_RU;
	status->he_ru = ru;
	if (ui & B67_TRIG_UI_LDPC)
		status->enc_flags |= RX_ENC_FLAG_LDPC;
	if (!exact)
		return true;

	/* mac80211 adds MCS, DCM, coding, GI, the RU's size and NSTS */
	he->data1 |= cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA1_UL_DL_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_DATA_MCS_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_DATA_DCM_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_CODING_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_LDPC_XSYMSEG_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_STBC_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA1_BW_RU_ALLOC_KNOWN);
	he->data2 |= cpu_to_le16(IEEE80211_RADIOTAP_HE_DATA2_GI_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA2_NUM_LTF_SYMS_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA2_PRE_FEC_PAD_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA2_PE_DISAMBIG_KNOWN |
				 IEEE80211_RADIOTAP_HE_DATA2_RU_OFFSET_KNOWN) |
		     HE_PREP(DATA2_RU_OFFSET, offset);
	/* A TB PPDU is sent by a station to its AP [std] */
	he->data3 |= HE_PREP(DATA3_UL_DL, 1) |
		     HE_PREP(DATA3_LDPC_XSYMSEG,
			     !!(ci & B67_TRIG_CI_LDPC_XSYMSEG));
	/* Its sizes in the order of the radiotap field's, from 1x */
	he->data5 |= HE_PREP(DATA5_LTF_SIZE, gi_ltf + 1) |
		     HE_PREP(DATA5_NUM_LTF_SYMS, nltf) |
		     HE_PREP(DATA5_PRE_FEC_PAD,
			     FIELD_GET(B67_TRIG_CI_PRE_FEC_PAD, ci)) |
		     HE_PREP(DATA5_PE_DISAMBIG,
			     !!(ci & B67_TRIG_CI_PE_DISAMBIG));
	/* The radiotap field's bandwidths are numbered as the trigger's */
	he->data6 |= HE_PREP(DATA6_TB_PPDU_BW_KNOWN, 1) |
		     HE_PREP(DATA6_TB_PPDU_BW,
			     FIELD_GET(B67_TRIG_CI_UL_BW, ci));
	return true;
}

/*
 * The L-SIG LENGTH of an HT, VHT, HE or EHT PPDU, of which its time on the air
 * follows (monitor.md 4.5, dma.md 6.4). Its RATE is that of 6 Mbit/s in all
 * [std], and is left out, as radiotap does not say how it has it.
 */
static void b67_plcp_lsig(const u8 *phy, struct ieee80211_rx_status *status,
			  struct ieee80211_radiotap_lsig *lsig)
{
	u32 sig = get_unaligned_le24(&phy[B67_PHY_LSIG]);

	status->flag |= RX_FLAG_RADIOTAP_LSIG;
	lsig->data1 = cpu_to_le16(IEEE80211_RADIOTAP_LSIG_DATA1_LENGTH_KNOWN);
	lsig->data2 = le16_encode_bits(FIELD_GET(B67_LSIG_LENGTH, sig),
				       IEEE80211_RADIOTAP_LSIG_DATA2_LENGTH);
}

/*
 * Set the rate of @status, whose band is set, from the PHY area of a frame
 * of @len bytes with its FCS; and @rtap: its HE field for an HE SU, ER SU or TB
 * PPDU, and its L-SIG, of bytes 0 to 2, for one of those, HT, VHT or EHT. That
 * of a legacy PPDU, at bytes 4 to 6, has only the rate and the frame's length,
 * which radiotap has already. An HE rate without RX_FLAG_RADIOTAP_HE says that
 * the rate is not known: mac80211 shows none for it, as it has no other way to
 * say so.
 */
enum b67_ppdu b67_plcp_parse(const u8 *phy, unsigned int len,
			     struct ieee80211_rx_status *status,
			     struct b67_rtap *rtap)
{
	struct ieee80211_radiotap_he *he = &rtap->he;
	unsigned int rate, length;
	enum b67_ppdu ppdu;
	bool er;
	u64 sig;

	switch (phy[B67_PHY_KIND]) {
	case B67_PHY_KIND_CCK:
		if (b67_plcp_cck(phy, len, status))
			return B67_PPDU_CCK;
		break;
	case B67_PHY_KIND_LEGACY:
		if (memchr_inv(phy, 0, B67_PHY_KIND) ||
		    !b67_lsig(&phy[B67_PHY_SIG], &rate, &length) ||
		    length != len)
			break;
		status->encoding = RX_ENC_LEGACY;
		status->rate_idx = rate;
		if (status->band == NL80211_BAND_2GHZ)
			status->rate_idx += B67_RATES_CCK;
		return B67_PPDU_LEGACY;
	case B67_PHY_KIND_HT:
		if (!b67_plcp_ht(phy, len, status))
			break;
		ppdu = B67_PPDU_HT;
		goto lsig;
	case B67_PHY_KIND_VHT:
		if (!b67_plcp_vht_su(phy, status))
			break;
		ppdu = B67_PPDU_VHT_SU;
		goto lsig;
	case B67_PHY_KIND_HE:
	case B67_PHY_KIND_HE_ER_SU:
		er = phy[B67_PHY_KIND] == B67_PHY_KIND_HE_ER_SU;
		sig = get_unaligned_le32(&phy[B67_PHY_SIG]) |
		      (u64)get_unaligned_le24(&phy[B67_PHY_SIG + 4]) << 32;

		/*
		 * A LENGTH of 1 modulo 3: an HE SU PPDU, or a triggered one;
		 * of 2: an HE ER SU PPDU, or an HE MU one [std], whose kind is
		 * another, not known, and its SIG-A too: it is not decoded
		 */
		if (!b67_lsig(&phy[B67_PHY_LSIG], &rate, &length) ||
		    length % 3 != (er ? 2 : 1) ||
		    !b67_plcp_he_su(sig, er, status, he))
			break;
		ppdu = er ? B67_PPDU_HE_ER_SU : B67_PPDU_HE_SU;
		goto lsig;
	case B67_PHY_KIND_HE_TB:
		/* Its LENGTH is the trigger's UL Length (ofdma-ul.md 10.3) */
		b67_plcp_he_tb(status, he);
		ppdu = B67_PPDU_HE_TB;
		goto lsig;
	case B67_PHY_KIND_EHT:
	case B67_PHY_KIND_EHT_1:
	case B67_PHY_KIND_EHT_2:
		/* A length of 0 modulo 3 [std] */
		if (!b67_lsig(&phy[B67_PHY_LSIG], &rate, &length) ||
		    length % 3 || !b67_plcp_eht_su(&phy[B67_PHY_SIG], status))
			break;
		ppdu = B67_PPDU_EHT_SU;
		goto lsig;
	}

	status->encoding = RX_ENC_HE;
	status->rate_idx = 0;
	status->nss = 1;
	return B67_PPDU_OTHER;

lsig:
	b67_plcp_lsig(phy, status, &rtap->lsig);
	return ppdu;
}
