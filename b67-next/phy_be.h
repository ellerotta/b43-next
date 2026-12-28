/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PHY_BE_H_
#define B67_PHY_BE_H_

#include <linux/types.h>
#include <linux/workqueue.h>

#include "phy_ax.h"

struct b67_wl;
struct seq_file;

/* The ticks' noise that the thresholds follow */
#define B67_BE_NOISE_RING	8

/* The parameters of a PA by width (or CCK) and range of the band, 4 each */
#define B67_BE_PA_SETS		4
#define B67_BE_PA_RANGES	5
#define B67_BE_PA_PARAMS	4
#define B67_BE_EST_CELLS	128

/* On a board of unknown PAs the power is lower by this, in 0.25 dB */
#define B67_BE_UNKNOWN_CUT	40

/* The power loop's target is this much above the strongest rate, 1.5 dB */
#define B67_BE_POWER_BACKOFF	6

#define B67_BE_MCS		14

/* The records of the parts of an OFDMA frame's width, by their tones */
enum b67_be_ru {
	B67_BE_RU_106,			/* And of the smaller ones */
	B67_BE_RU_242,
	B67_BE_RU_484,
	B67_BE_RU_996,
	B67_BE_RUS,
};

/* The most that each rate has on the board, in 0.25 dBm (phy_be_power.c) */
struct b67_be_caps {
	u8 max;				/* Of the strongest rate */
	u8 cck[2][4];			/* On a channel of 20 and of 40 MHz */
	u8 ofdm[4][8];			/* By the width of the duplicate */
	u8 mcs[4][B67_BE_MCS];		/* By width, the whole of it */
	u8 ru[B67_BE_RUS][B67_BE_MCS];
};

/* The registers whose gains a desense level adds to, and its counters */
#define B67_BE_LESI_GAINS	13
#define B67_BE_COUNTERS		4

/* The receiver's sensitivity under interference (b67_be_desense_step()) */
struct b67_be_desense {
	int level;			/* In dB below the full one */
	bool half;
	int low, high;			/* The last levels too low, too high */
	unsigned int ticks;		/* Below the limit, at this level */
	unsigned int skip;		/* Ticks that do not count */
	u32 ring[4];			/* False carriers of the last ticks */
	unsigned int pos;
	u16 last[B67_BE_COUNTERS];	/* The microcode's counters */
	bool based;			/* @last is of the tick before */
	u32 count;			/* The last tick's */
	u32 count_max;			/* The most of a tick since the init */
};

/* The PHY's own TX calibration, by RF core, beside the captured one */
struct b67_be_txcal {
	u16 chanspec;			/* Where it was measured, or 0 */
	bool used;
	int err;
	unsigned int us;
	s16 iq[B67_PHY_AX_CORES][2], was_iq[B67_PHY_AX_CORES][2];
	s16 lo[B67_PHY_AX_CORES], was_lo[B67_PHY_AX_CORES];
	/* Between I and Q, as the tap of the filter that corrects it */
	s16 delay[B67_PHY_AX_CORES], was_delay[B67_PHY_AX_CORES];
	/* On the way into the receiver, which its calibration takes */
	int rx_err;
	s16 rx_iq[B67_PHY_AX_CORES][2], rx_lo[B67_PHY_AX_CORES];
};

/* The same of the receiver */
struct b67_be_rxcal {
	u16 chanspec;
	bool used;
	int err;
	unsigned int us;
	s16 iq[B67_PHY_AX_CORES][2], was_iq[B67_PHY_AX_CORES][2];
	/* Between I and Q, in 1/256 of a sample */
	s8 delay[B67_PHY_AX_CORES], was_delay[B67_PHY_AX_CORES];
	u8 index[B67_PHY_AX_CORES];	/* The TX gain that it took */
};

#define B67_BE_PAPD_LEVELS		64
#define B67_BE_PAPD_LEVELS_MIN		56

/* The same of the power amplifiers, at 2.4 GHz */
struct b67_be_papd {
	u16 chanspec;
	bool used;
	int err;
	unsigned int us;
	u32 level[B67_PHY_AX_CORES][B67_BE_PAPD_LEVELS]; /* By the signal's */
	u8 levels[B67_PHY_AX_CORES];	/* How many of them are trained */
	u8 last[B67_PHY_AX_CORES];	/* The one that all above it have */
	s8 phase[B67_PHY_AX_CORES];	/* Of the weakest, taken off all */
};

/* What a calibration changes; the last two are the same for each RF core */
struct b67_be_cal_regs {
	const u16 *phy, *core, *radio;
	u8 phys, cores, radios;
};

/* The words of a TX gain in table 0x07 */
#define B67_BE_GAINS			3

/* What the parameter be_cal turns on */
#define B67_BE_CAL_RUN			0x1	/* Measure, and report it */
#define B67_BE_CAL_USE			0x2	/* and use it */
extern unsigned int b67_modparam_be_cal;

/* The state of the BCM6764's PHY, struct b67_wl's phy_be */
struct b67_phy_be {
	struct b67_wl *wl;
	u16 chanspec;			/* Of the last init or switch, or 0 */
	void __iomem *dsp;		/* The PHY DSP's data memory */
	/* Of the last init: what was measured, and what did not end in time */
	u16 rcal, rccal;
	int vco_gain;
	s16 tssi[B67_PHY_AX_CORES];	/* The idle TSSI */
	unsigned int timeouts;
	/* The last way back to receive, the last tone's stop did not end */
	bool seq_stuck, tone_stuck;
	unsigned int dccal_us;		/* For the DC offsets */
	ktime_t host_reads;		/* Since then: b67_be_host_reads() */
	/* The board's PAs (phy_be_power.c), if its NVM has them */
	bool pa_known;
	s8 power;			/* Of the strongest rate, in 0.25 dBm */
	struct b67_be_caps caps[2];	/* At 5 GHz: 36 to 64, 149 to 165 */
	s16 pa[B67_PHY_AX_CORES][B67_BE_PA_SETS][B67_BE_PA_RANGES]
	      [B67_BE_PA_PARAMS];
	u16 est[3 * B67_BE_EST_CELLS];	/* A table while it is made */
	struct b67_be_txcal txcal;	/* The last one */
	struct b67_be_rxcal rxcal;
	struct b67_be_papd papd;
	/* The periodic jobs (phy_be_watch.c), under the mutex */
	struct delayed_work work;
	unsigned long due;		/* The next tick, in jiffies */
	unsigned int ticks;
	unsigned int run;		/* The measurement that runs, from 1 */
	bool noise_any;			/* One of the tick's is in @best */
	s8 best[B67_PHY_AX_CORES];
	s8 noise[B67_PHY_AX_CORES];	/* The last tick's, in dBm */
	s8 ring[B67_PHY_AX_CORES][B67_BE_NOISE_RING];	/* As levels */
	unsigned int ring_n;		/* 0 since the last init */
	s8 level[B67_PHY_AX_CORES];	/* What the thresholds are for */
	s8 ref[B67_PHY_AX_CORES];	/* The core's level at its last move */
	u8 crs;				/* The threshold, 0: the init's */
	struct b67_be_desense desense;
	u16 lesi_gain[B67_BE_LESI_GAINS];	/* The init's */
	u8 crs_init;
	unsigned int desense_steps;
	int temp, temp_max;		/* In millidegrees C */
	int temp_cal;			/* After the calibration, or INT_MIN */
	bool recal;			/* The next way back measures anew */
	unsigned int recal_run;		/* temp_runs at the last try of it */
	unsigned int recals;		/* Because of the temperature */
	unsigned int noise_runs, noise_misses, crs_moves;
	unsigned int temp_runs, temp_misses, watch_errs;
};

/* The generator of the calibration's and the idle TSSI's tones [T 825788] */
#define B67_BE_TONE_CTL			0x0460
#define  B67_BE_TONE_CTL_START		0x0001
#define  B67_BE_TONE_CTL_STOP		0x0002

/* The RF sequencer's sequences [T 759638], [T 818773], [T 824731] */
#define B67_BE_RFSEQ_RX2TX	0x0001
#define B67_BE_RFSEQ_TX2RX	0x0002
#define B67_BE_RFSEQ_RESET2RX	0x0020

/* The PHY's and the radio's registers of an RF core */
static inline u16 b67_be_co(unsigned int core)
{
	return core * B67_PHY_AX_CORE_STRIDE;
}

int b67_be_run(struct b67_wl *wl, const u16 *p, u16 co);
int b67_be_poll(struct b67_wl *wl, u16 reg, u16 mask, u16 val,
		unsigned int us, unsigned int tries);
int b67_be_rfseq(struct b67_wl *wl, u16 trigger);
int b67_be_afecal(struct b67_wl *wl);
void b67_be_dac_sync(struct b67_wl *wl);
u16 b67_be_pa_open(struct b67_wl *wl, u16 co);
void b67_be_pa_close(struct b67_wl *wl, u16 co, u16 was);
void b67_be_reset_cca(struct b67_wl *wl);
u16 *b67_be_cal_save(struct b67_wl *wl, const struct b67_be_cal_regs *regs);
void b67_be_cal_restore(struct b67_wl *wl, const struct b67_be_cal_regs *regs,
			u16 *old);
void b67_be_cal_clocks(struct b67_wl *wl);
u16 b67_be_cal_gain_cell(struct b67_wl *wl, unsigned int index, u16 *gain);
void b67_be_cal_gain(struct b67_wl *wl, unsigned int core, const u16 *gain,
		     u16 bbmult);
void b67_be_cal_bbmult(struct b67_wl *wl, unsigned int core, u16 val);
void b67_be_cal_tone(struct b67_wl *wl, int step, unsigned int amplitude);
int b67_be_cal_tone_start(struct b67_wl *wl, bool engine);
int b67_be_cal_tone_stop(struct b67_wl *wl, bool engine);
void b67_phy_be_txcal(struct b67_wl *wl, enum b67_phy_ax_switch how);
void b67_phy_be_txcal_load(struct b67_wl *wl);
int b67_phy_be_txcal_to_rx(struct b67_wl *wl, u16 (*cells)[3], bool on);
void b67_phy_be_txcal_dump(struct b67_wl *wl, struct seq_file *s);
void b67_phy_be_rxcal(struct b67_wl *wl, enum b67_phy_ax_switch how);
void b67_phy_be_rxcal_load(struct b67_wl *wl);
void b67_phy_be_rxcal_dump(struct b67_wl *wl, struct seq_file *s);
bool b67_phy_be_papd(struct b67_wl *wl, enum b67_phy_ax_switch how);
void b67_phy_be_papd_dump(struct b67_wl *wl, struct seq_file *s);
void b67_phy_be_table(struct b67_wl *wl, u16 id, u16 offset, unsigned int n,
		      const u16 *words);
void b67_phy_be_power_init(struct b67_wl *wl);
const struct b67_be_caps *b67_phy_be_caps(const struct b67_wl *wl,
					  u16 chanspec);
const u8 *b67_phy_be_ru_caps(const struct b67_be_caps *caps, unsigned int bw,
			     unsigned int ru);
u8 b67_phy_be_ppr_cap(const struct b67_be_caps *caps, unsigned int bw,
		      unsigned int word, unsigned int i);
void b67_phy_be_power_tables(struct b67_wl *wl);
void b67_phy_be_adc_pulse(struct b67_wl *wl);
void b67_phy_be_desense_reset(struct b67_wl *wl);
void b67_phy_be_watch_init(struct b67_phy_be *be);
void b67_phy_be_watch_start(struct b67_wl *wl);
void b67_phy_be_watch_stop(struct b67_wl *wl);
void b67_phy_be_watch_switch(struct b67_wl *wl, bool visit);
bool b67_phy_be_recal(struct b67_wl *wl);
void b67_phy_be_watch_dump(struct b67_wl *wl, struct seq_file *s);

#endif /* B67_PHY_BE_H_ */
