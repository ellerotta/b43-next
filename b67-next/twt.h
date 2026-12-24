/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_TWT_H_
#define B67_TWT_H_

#include <linux/types.h>

struct b67_wl;
struct b67_sta;
struct ieee80211_hw;
struct ieee80211_sta;
struct ieee80211_twt_setup;
struct seq_file;
struct sk_buff;

/*
 * How many agreements there can be, of all stations; a station can have eight,
 * by the flow ID. The places for them come from the interval: at the 13 units
 * of 8192 us that a usual request of 100 << 10 us gets, three have one; at the
 * 62 of 500 ms, 15.
 */
#define B67_TWT_MAX			16

/* What a TWT Setup asks, for b67_twt_decide() */
struct b67_twt_ask {
	u8 control;		/* Of the TWT element */
	u16 req_type;		/* Request Type, without the request bit */
	u16 mantissa;
	u8 min_dur;		/* Nominal Minimum TWT Wake Duration, in 256 us */
	u64 twt;
	u64 now;		/* The AP's TSF */
	bool he;		/* Of an HE station of the AP */
	bool busy;		/* No other agreement can be, or none at all */
	/*
	 * Those of the others that are up: one service period each @every
	 * units of 8192 us, at the TSF's that are @at modulo it
	 */
	unsigned int n;
	struct {
		u16 every;
		u16 at;
	} others[B67_TWT_MAX - 1];
};

/* Why an answer is Reject, or what a Dictate changes */
enum b67_twt_why {
	B67_TWT_OK,
	B67_TWT_BROADCAST,	/* No negotiation of an individual one */
	B67_TWT_UNIT,		/* Wake duration in TUs */
	B67_TWT_NDP,		/* NDP paging */
	B67_TWT_EXPLICIT,
	B67_TWT_PROTECTED,
	B67_TWT_COMMAND,	/* No Request, Suggest or Demand */
	B67_TWT_NOT_HE,
	B67_TWT_BUSY,
	B67_TWT_WAKE,		/* No interval, or a wake longer than it */
	B67_TWT_LONG,		/* An interval over 65535 * 8192 us */
	B67_TWT_WHYS
};

/* What a Dictate changes, a bit each */
#define B67_TWT_CHG_INTERVAL		BIT(0)
#define B67_TWT_CHG_DUR			BIT(1)
#define B67_TWT_CHG_TRIGGER		BIT(2)
#define B67_TWT_CHG_TWT			BIT(3)

/* The answer, which mac80211 sends */
struct b67_twt_answer {
	u8 cmd;			/* TWT_SETUP_CMD_ACCEPT, _DICTATE or _REJECT */
	u8 why;			/* Of a Reject, B67_TWT_* */
	u8 changed;		/* Of a Dictate, B67_TWT_CHG_* */
	u8 control;
	u16 req_type;
	u16 mantissa;
	u8 min_dur;
	u64 twt;
	u32 interval;		/* In us, of an Accept or a Dictate */
};

void b67_twt_decide(const struct b67_twt_ask *ask,
		    struct b67_twt_answer *ans);

void b67_twt_op_setup(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
		      struct ieee80211_twt_setup *twt);
void b67_twt_op_teardown(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
			 u8 flowid);
void b67_twt_leave(struct b67_wl *wl, struct b67_sta *s, bool stays);
void b67_twt_forget(struct b67_wl *wl);
void b67_twt_assoc(struct b67_wl *wl, struct b67_sta *s);
void b67_twt_replayed(struct b67_wl *wl);
u64 b67_twt_at(const struct b67_wl *wl);
void b67_twt_irq(struct b67_wl *wl, u32 reason);
void b67_twt_pmq(struct b67_wl *wl, int slot);
void b67_twt_rx(struct b67_wl *wl, struct sk_buff *skb);
void b67_twt_dump(struct b67_wl *wl, struct seq_file *s);

#endif /* B67_TWT_H_ */
