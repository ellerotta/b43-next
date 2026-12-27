// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * Individual TWT: an AP's responder (mac/sr-twt.md 3.10, 4.1)
 *
 * The AP's HE MAC capabilities have TWT Responder (b67_iftype_data[]), by
 * which hostapd sets the BSS's twt_responder if its he_twt_responder is on, as
 * it is by default; only then does mac80211 hand each station's TWT Setup to
 * add_twt_setup and send the answer (rx.c, s1g.c). Up to B67_TWT_MAX agreements
 * in all, each of a flow of a station; what is accepted is b67_twt_decide()'s.
 *
 * Nothing is set up before it is used: the state (wl->twt) at the first TWT
 * Setup, the members' TX queues at the first Accept (b67_tx_twt_alloc()). Until
 * the first Setup every hook sees no wl->twt, and b67 does what it does
 * without TWT; after it, without an agreement, the hooks find none and write
 * nothing.
 *
 * The schedule is the host's and the microcode's together, as stock's
 * (3.10.2 [M]; the split is [I]). Of one agreement:
 * - at an Accept, the four records of the ring are emptied, the member's TX
 *   queues are taken no more (twt_gated), and the timer is set for the
 *   activation, 25 ms before the TWT;
 * - the activation writes the member's link record with word 10 bit 19,
 *   the MAC suspended, the record of the first service period, SHM 0x2930 =
 *   1 and 0x124 = 0x804; from then on its data and the frames of its block
 *   ack sessions go on the members' queues, one for each access category
 *   (b67_tx_twt());
 * - each service period has its record 24.5 ms before it. The microcode
 *   raises bit 27 of 0x128 2.045 ms before it, and holds what is posted to
 *   its start. Unannounced, the host opens the gate at bit 27: the frames
 *   held back, then the TX queues. Announced, at the member's first frame
 *   or PMQ entry after it. The gate closes 8192 us after the start. The
 *   microcode sends back what it did not send by about 7.3 ms with reason
 *   13, which b67_txq_complete() holds for the next one;
 * - the teardown mirrors the activation (bit 19 clear, 0x2930 = 0, 0x804
 *   again); the frames held go out on the queues of any station.
 *
 * Several share the ring and the members' queues. Stock was seen with one
 * alone; on our hardware the microcode serves two members, and two flows of
 * one, each in its own service periods, like this:
 * - the ring has the records of all, in the order of their times: each names
 *   its member's slot;
 * - bit 19 is the member's, SHM 0x2930 and 0x124 = 0x804 are the radio's: the
 *   first activation and the last end write the two. A second member is served
 *   without another write of them, and so is the one that goes on after the
 *   other's end;
 * - the record that an agreement leaves as it ends beside others stays, as
 *   stock's do at a teardown (3.10.4 [M]): it may bring bit 27 once more, and
 *   does the others nothing.
 * All else is as with one, however many there are: the service periods are far
 * enough apart that the ring has one record at most of one to come, and the
 * members' queues have the frames of one member (B67_TWT_GAP); a pass has one
 * agreement's work, but of late ones. More than two agreements, records out of
 * their order and service periods nearer to each other were not tried.
 *
 * A restart of the core keeps an agreement: the TSF goes on over it, so the
 * member, which is told nothing, goes on waking each interval. mac80211 does
 * not replay it, so b67_twt_assoc() programs it again at the member's replay,
 * at the same times. One set up, or programmed again, less than a minute before
 * the restart may be what the core died of: it ends, and the member is told by
 * a TWT Teardown (b67_twt_tell()), as is one whose activation failed.
 *
 * A member is no user of DL or UL OFDMA meanwhile (b67_ofdma_he()). Stock's
 * stays one, its MU PPDUs from 0x00 and its triggers in its service periods
 * (3.11.2, 3.11.3 [M]): not done here yet.
 *
 * What SHM 0x2930, 0x124 = 0x804, bit 19 and PSM-X 0xf6 mean is not known
 * (U-T7). Stock's SHM 0xd0 = 3 at each bit 27 is not written: b67's 0xd0 is
 * the TX cores (U-T7). The timer is the general-purpose one, which the
 * beacons' writes have too (b67_free_timer()): each sets it for the sooner.
 * A member's power save in an agreement is mac80211's, as of any station: in
 * PM 1 its frames wait until it polls or wakes. Stock serves one in PM 1 in its
 * service periods, as in PM 0 (3.11.4 [M]). The microcode makes no PMQ entry
 * for its change to PM 1 [I], so nothing here waits for one alone.
 */

#include <linux/device.h>
#include <linux/etherdevice.h>
#include <linux/gcd.h>
#include <linux/seq_file.h>
#include <net/mac80211.h>

#include "b67.h"
#include "main.h"
#include "ofdma.h"
#include "plcp.h"
#include "twt.h"
#include "xmit.h"

/*
 * The interval's unit and exponent of every answer: a record has its service
 * period's start in units of 8192 us, so starts, TWTs and intervals are
 * multiples of it. Stock's answers had exponent 13 and the interval rounded
 * up to a multiple (3.10.1 [M]).
 */
#define B67_TWT_UNIT_US			8192
#define B67_TWT_EXP			13
/*
 * The first TWT is the first service period at least this far after the setup,
 * for one agreement alone the first multiple of the interval in the TSF.
 * Stock's was so of a lead X in (36.9, 53.3] ms; X itself is not known (3.10.1,
 * [I]).
 */
#define B67_TWT_LEAD_US			50000
/* The activation this long before the TWT (stock: 25.15 ms, 3.10.2 [M]) */
#define B67_TWT_ACT_US			25000
/* A record this long before its service period (3.10.2 [M]) */
#define B67_TWT_REC_US			24500
/*
 * No record for one that starts sooner, which is skipped [I]: its bit 27 comes
 * 2.045 ms before it
 */
#define B67_TWT_LATE_US			4096
/*
 * The gate's close after a start: stock's timer came 8192 + 45 us after it;
 * the microcode sent to about 7.3 ms (3.10.2, 3.10.3 [M]). Where its length
 * comes from is not known (U-T6).
 */
#define B67_TWT_SP_US			8192
/* The least wake, in 256 us: that of one such service period [I] */
#define B67_TWT_DUR_MIN			(B67_TWT_SP_US / 256)
/*
 * The least time from the start of one's service period to that of another's,
 * in units: the record of the later one, B67_TWT_REC_US before it, comes after
 * the close of the earlier one. So bit 27 of one can't be the other's either.
 */
#define B67_TWT_GAP			4
/*
 * How much longer an interval is offered at most in place of one without a
 * place, in units, 8.4 s: one far from what was asked is of no use, and the
 * search has the mutex [I]
 */
#define B67_TWT_LONGER			1024
/*
 * The longest wait the timer is set for; a longer one goes in steps. Stock's
 * writes were up to 115721 us (3.10.2 [M]).
 */
#define B67_TWT_TIMER_MAX_US		100000

/* SHM 0x2930 and the MAC command of the activation and the teardown (U-T7) */
#define B67_SHM_SH_TWT			0x2930
#define B67_MACCMD_TWT			0x00000804

/* An agreement that a restart ends, if it was not this old by then */
#define B67_TWT_PROVEN_US		(60 * USEC_PER_SEC)

/*
 * The TWT Flow field of a Teardown (802.11ax 9.6.24.9), and the negotiation
 * type in an element's Control: 0 of an individual agreement
 */
#define B67_TWT_FLOW_ID			GENMASK(2, 0)
#define B67_TWT_FLOW_NEG		GENMASK(6, 5)
#define B67_TWT_FLOW_ALL		BIT(7)	/* Each of the station's */
#define B67_TWT_CONTROL_NEG		GENMASK(3, 2)

struct b67_twt_counts {
	unsigned int answers[TWT_SETUP_CMD_REJECT + 1];
	unsigned int why[B67_TWT_WHYS];
	unsigned int activations;
	unsigned int failed;		/* Activations whose link copy failed */
	unsigned int teardowns;		/* Of the station's */
	unsigned int teardowns_none;	/* Of no agreement of ours */
	unsigned int leaves;		/* Stations that left with one */
	unsigned int again;		/* Programmed again after a restart */
	unsigned int told;		/* Teardowns to the station */
	unsigned int records;
	unsigned int late;		/* Service periods without a record */
	unsigned int bit27;
	unsigned int bit27_none;	/* Of no service period of one */
	unsigned int opens;
	unsigned int heard;		/* Of them, of an announced member */
	unsigned int fallbacks;		/* At the start, without bit 27 */
	unsigned int closes;
	unsigned int idle;		/* Service periods without an open */
};

/* An agreement */
struct b67_twt {
	/* The member, or NULL; then nothing below holds */
	struct b67_sta *sta;
	/* But then, with one of these, from bss to interval that of the last */
	bool kept;			/* It ended with a restart: for its replay */
	bool tell;			/* The member is to be told of the end */
	struct b67_bss *bss;
	u8 addr[ETH_ALEN];
	u8 flow;
	bool announced;
	bool active;			/* Activated: bit 19, its queues */
	bool open;			/* Its frames go */
	bool heard;			/* Of it, since armed: by the RX too */
	bool bit27;			/* Came for the service period sp */
	bool next27;			/* Came in sp, for the one after it */
	u64 twt;			/* The first service period's start */
	u32 interval;			/* In us */
	u64 sp;				/* Start of the next one, or the one open */
	u64 rec;			/* Start of the next one to have a record */
	unsigned int records;		/* Written */
	unsigned int bits;		/* Bit 27 of its service periods */
	unsigned int opens;
	unsigned int back;		/* b67_tx_twt_back() at the setup */
	u64 at;				/* The next step's TSF, or U64_MAX */
	u64 since;			/* The TSF when it was set up, or again */
};

/* Those of all stations */
struct b67_twts {
	struct b67_twt t[B67_TWT_MAX];
	/* Announced, its bit 27 came: it is waited for; or NULL. Also for the RX */
	struct b67_twt *armed;
	unsigned int ring;		/* Records written: the next one's index */
	struct b67_twt_counts n;
};

#define b67_for_each_twt(all, t)					\
	for ((t) = (all)->t; (t) < (all)->t + B67_TWT_MAX; (t)++)

static const char *const b67_twt_whys[B67_TWT_WHYS] = {
	[B67_TWT_OK]		= "ok",
	[B67_TWT_BROADCAST]	= "broadcast",
	[B67_TWT_UNIT]		= "TU unit",
	[B67_TWT_NDP]		= "NDP paging",
	[B67_TWT_EXPLICIT]	= "explicit",
	[B67_TWT_PROTECTED]	= "protected",
	[B67_TWT_COMMAND]	= "command",
	[B67_TWT_NOT_HE]	= "not HE",
	[B67_TWT_BUSY]		= "busy",
	[B67_TWT_WAKE]		= "wake over interval",
	[B67_TWT_LONG]		= "interval too long",
};

static const char *const b67_twt_cmds[TWT_SETUP_CMD_REJECT + 1] = {
	"request", "suggest", "demand", "grouping",
	"accept", "alternate", "dictate", "reject",
};

/*
 * The first service period at least B67_TWT_LEAD_US after @now, of those each
 * @interval from @at on, which is less than one ahead
 */
static u64 b67_twt_next(u64 now, u64 at, u32 interval)
{
	return at + div_u64(now + B67_TWT_LEAD_US + interval - 1 - at,
			    interval) * interval;
}

/*
 * The place of the service periods of an agreement each @every units: the
 * first unit of the TSF whose service periods are B67_TWT_GAP from each one of
 * the others', 0 for one alone, or -1. Those of two agreements come as near to
 * each other as their places are, modulo the greatest common divisor of the
 * intervals: so what is free is the same again after each multiple of all of
 * those.
 */
static int b67_twt_place(const struct b67_twt_ask *ask, u32 every)
{
	u32 g[ARRAY_SIZE(ask->others)], end = 1, at, step, d;
	unsigned int i;

	for (i = 0; i < ask->n; i++) {
		g[i] = gcd(every, ask->others[i].every);
		if (g[i] < 2 * B67_TWT_GAP)
			return -1;
		end = end / gcd(end, g[i]) * g[i];
	}
	for (at = 0; at < end; at += step) {
		step = 0;
		for (i = 0; i < ask->n && !step; i++) {
			/* So far after one of its service periods */
			d = (at + g[i] - ask->others[i].at % g[i]) % g[i];
			if (d < B67_TWT_GAP)
				step = B67_TWT_GAP - d;
			else if (d > g[i] - B67_TWT_GAP)
				step = g[i] - d + B67_TWT_GAP;
		}
		if (!step)
			return at;
	}
	return -1;
}

/*
 * The place at the next longer interval that has one, by which @every goes on,
 * or -1 if there is none within B67_TWT_LONGER of it
 */
static int b67_twt_longer(const struct b67_twt_ask *ask, u32 *every)
{
	u32 last = min_t(u32, *every + B67_TWT_LONGER, U16_MAX);
	int at = -1;

	while (at < 0 && *every < last)
		at = b67_twt_place(ask, ++*every);
	return at;
}

/*
 * The answer to a TWT Setup (4.1). Reject: what is no negotiation of an
 * individual agreement (broadcast, or the wake TBTT), NDP paging, a wake in
 * TUs, explicit or protected agreements, commands but Request, Suggest and
 * Demand, a station that is no HE one, more than B67_TWT_MAX agreements, no
 * interval or a wake longer than it, an interval over that of mantissa 65535 at
 * exponent 13, and service periods without a place beside the others' at that
 * interval and the next longer ones. Otherwise the interval is rounded up to a
 * multiple of 8192 us, or to the next one that has a place (b67_twt_longer()),
 * the wake to at least 8192 us, the trigger bit cleared (no trigger is sent),
 * and the TWT the first service period of its place (b67_twt_place()) at least
 * B67_TWT_LEAD_US after @ask->now: Accept, or Dictate if that changed what
 * was asked, a Demand's TWT too. A Dictate sets up no agreement: the station
 * may ask again with a Demand of what it said. The flow ID, the implicit and
 * the flow type bits are the station's; Control keeps RX_DISABLED, which
 * mac80211 sets, as mt7915's answer.
 */
void b67_twt_decide(const struct b67_twt_ask *ask,
		    struct b67_twt_answer *ans)
{
	u16 req = ask->req_type & ~IEEE80211_TWT_REQTYPE_REQUEST;
	u8 cmd = FIELD_GET(IEEE80211_TWT_REQTYPE_SETUP_CMD, req);
	u8 exp = FIELD_GET(IEEE80211_TWT_REQTYPE_WAKE_INT_EXP, req);
	u64 asked = (u64)ask->mantissa << exp, interval;
	u8 why = B67_TWT_OK, dur;
	u32 every = 0;
	int at = 0;

	*ans = (struct b67_twt_answer){
		.cmd = TWT_SETUP_CMD_REJECT,
		.control = (ask->control &
			    IEEE80211_TWT_CONTROL_WAKE_DUR_UNIT) |
			   IEEE80211_TWT_CONTROL_RX_DISABLED,
		.mantissa = ask->mantissa,
		.min_dur = ask->min_dur,
		.twt = ask->twt,
	};
	if (ask->control & B67_TWT_CONTROL_NEG)
		why = B67_TWT_BROADCAST;
	else if (ask->control & IEEE80211_TWT_CONTROL_WAKE_DUR_UNIT)
		why = B67_TWT_UNIT;
	else if (ask->control & IEEE80211_TWT_CONTROL_NDP)
		why = B67_TWT_NDP;
	else if (!(req & IEEE80211_TWT_REQTYPE_IMPLICIT))
		why = B67_TWT_EXPLICIT;
	else if (req & IEEE80211_TWT_REQTYPE_PROTECTION)
		why = B67_TWT_PROTECTED;
	else if (cmd > TWT_SETUP_CMD_DEMAND)
		why = B67_TWT_COMMAND;
	else if (!ask->he)
		why = B67_TWT_NOT_HE;
	else if (ask->busy)
		why = B67_TWT_BUSY;
	else if (!asked || (u64)ask->min_dur * 256 > asked)
		why = B67_TWT_WAKE;
	else if (round_up(asked, B67_TWT_UNIT_US) / B67_TWT_UNIT_US > U16_MAX)
		why = B67_TWT_LONG;
	if (!why) {
		every = round_up(asked, B67_TWT_UNIT_US) / B67_TWT_UNIT_US;
		at = b67_twt_place(ask, every);
		if (at < 0)
			at = b67_twt_longer(ask, &every);
		if (at < 0)
			why = B67_TWT_BUSY;
	}
	if (why) {
		ans->why = why;
		ans->req_type = (req & ~IEEE80211_TWT_REQTYPE_SETUP_CMD) |
				FIELD_PREP(IEEE80211_TWT_REQTYPE_SETUP_CMD,
					   TWT_SETUP_CMD_REJECT);
		return;
	}

	interval = (u64)every * B67_TWT_UNIT_US;
	if (interval != asked)
		ans->changed |= B67_TWT_CHG_INTERVAL;
	dur = max_t(u8, ask->min_dur, B67_TWT_DUR_MIN);
	if (dur != ask->min_dur)
		ans->changed |= B67_TWT_CHG_DUR;
	if (req & IEEE80211_TWT_REQTYPE_TRIGGER)
		ans->changed |= B67_TWT_CHG_TRIGGER;
	ans->twt = b67_twt_next(ask->now, (u64)at * B67_TWT_UNIT_US, interval);
	/*
	 * A Demand may have the grid's point before that, a Dictate's of a
	 * moment ago, while the activation can still be on time [I]
	 */
	if (cmd == TWT_SETUP_CMD_DEMAND && ask->twt + interval == ans->twt &&
	    ask->twt >= ask->now + B67_TWT_ACT_US)
		ans->twt = ask->twt;
	if (cmd == TWT_SETUP_CMD_DEMAND && ask->twt != ans->twt)
		ans->changed |= B67_TWT_CHG_TWT;
	ans->cmd = ans->changed ? TWT_SETUP_CMD_DICTATE : TWT_SETUP_CMD_ACCEPT;
	ans->req_type = (req & ~(IEEE80211_TWT_REQTYPE_SETUP_CMD |
				 IEEE80211_TWT_REQTYPE_TRIGGER |
				 IEEE80211_TWT_REQTYPE_WAKE_INT_EXP)) |
			FIELD_PREP(IEEE80211_TWT_REQTYPE_SETUP_CMD, ans->cmd) |
			FIELD_PREP(IEEE80211_TWT_REQTYPE_WAKE_INT_EXP,
				   B67_TWT_EXP);
	ans->mantissa = every;
	ans->min_dur = dur;
	ans->interval = interval;
}

/*
 * The state, at the first TWT Setup, with the mutex held; NULL without the
 * memory for it, which is a Reject. It stays to the core's removal. The hooks
 * that run without the mutex (the RX poll's, the interrupt thread's, the TX
 * statuses') take wl->twt with READ_ONCE(): its fields are set before it.
 */
static struct b67_twts *b67_twt_get(struct b67_wl *wl)
{
	struct b67_twts *all = wl->twt;
	struct b67_twt *t;

	if (all)
		return all;
	all = devm_kzalloc(&wl->core->dev, sizeof(*all), GFP_KERNEL);
	if (!all)
		return NULL;
	b67_for_each_twt(all, t)
		t->at = U64_MAX;
	/* Its fields before it, for the READ_ONCE() of the hooks */
	smp_store_release(&wl->twt, all);
	return all;
}

/* What the agreements are of a station, or with @s NULL of all, but for @but */
struct b67_twt_have {
	bool up;
	bool active;
	bool open;
};

static struct b67_twt_have b67_twt_have(const struct b67_twts *all,
					const struct b67_sta *s,
					const struct b67_twt *but)
{
	struct b67_twt_have have = { };
	const struct b67_twt *t;

	b67_for_each_twt(all, t) {
		if (!t->sta || t == but || (s && t->sta != s))
			continue;
		have.up = true;
		have.active |= t->active;
		have.open |= t->open;
	}
	return have;
}

/* Whether an agreement, also one that has ended, is or was the station's */
static bool b67_twt_of(const struct b67_twt *t, struct b67_sta *s)
{
	return t->bss == s->bss &&
	       ether_addr_equal(b67_sta_to_sta(s)->addr, t->addr);
}

/*
 * That of a station's flow, up or not, which a new one takes the place of; else
 * a free one, or NULL
 */
static struct b67_twt *b67_twt_find(struct b67_twts *all, struct b67_sta *s,
				    u8 flow)
{
	struct b67_twt *t, *found = NULL;

	b67_for_each_twt(all, t) {
		if (t->flow == flow && b67_twt_of(t, s))
			return t;
		if (!found && !t->sta && !t->kept && !t->tell)
			found = t;
	}
	return found;
}

/* The service periods of the agreements but @but, for b67_twt_place() */
static void b67_twt_others(struct b67_twts *all, const struct b67_twt *but,
			   struct b67_twt_ask *ask)
{
	struct b67_twt *t;
	u32 every, at;

	BUILD_BUG_ON(B67_TWT_GAP * B67_TWT_UNIT_US <
		     B67_TWT_SP_US + B67_TWT_REC_US);
	b67_for_each_twt(all, t) {
		if (t == but || (!t->sta && !t->kept))
			continue;
		every = t->interval / B67_TWT_UNIT_US;
		div_u64_rem(t->twt >> B67_TWT_SP_SHIFT, every, &at);
		ask->others[ask->n].every = every;
		ask->others[ask->n++].at = at;
	}
}

/* The next step's TSF, or U64_MAX without an agreement; with the mutex held */
u64 b67_twt_at(const struct b67_wl *wl)
{
	const struct b67_twt *t;
	u64 at = U64_MAX;

	b67_for_each_twt(wl->twt, t)
		at = min(at, t->at);
	return at;
}

/*
 * The general-purpose timer for the sooner of the TWT's next step and the
 * beacons' next pass (b67_free_timer()), as that sets it; with the mutex held
 */
static void b67_twt_timer(struct b67_wl *wl, u64 now)
{
	u64 at = min(b67_twt_at(wl), wl->ap.at);

	if (at == U64_MAX)
		return;
	b67_irq_set(wl, B67_IRQ_TIMEOUT, true);
	b67_write32(wl, B67_MMIO_GPTIMER,
		    at > now ? min_t(u64, at - now, B67_TWT_TIMER_MAX_US) : 1);
}

/* The ring emptied, for the first record of an activation in its first place */
static int b67_twt_empty(struct b67_wl *wl)
{
	unsigned int i;
	int err;

	for (i = 0; i < B67_TWT_RING; i++) {
		err = b67_txrec_twt(wl->txrec, i, 0, 0, false, false);
		if (err)
			return err;
	}
	wl->twt->ring = 0;
	return 0;
}

/*
 * The records due by @now: one for each service period, 24.5 ms before it, or
 * at the activation 25 ms before the first (@lead). None for those that it is
 * too late for, however many, nor again for one that failed.
 */
static int b67_twt_records(struct b67_wl *wl, struct b67_twt *t, u64 now,
			   u32 lead)
{
	u64 first = now + B67_TWT_LATE_US, k;
	struct b67_twts *all = wl->twt;
	bool trigger = false;
	int err = 0;

	if (t->rec < first) {
		k = div_u64(first - t->rec - 1, t->interval) + 1;
		all->n.late += k;
		t->rec += k * t->interval;
	}
	for (; !err && t->rec <= now + lead; t->rec += t->interval) {
		err = b67_txrec_twt(wl->txrec, all->ring, t->rec, t->sta->slot,
				    trigger, t->announced);
		if (err) {
			all->n.late++;
		} else {
			all->ring++;
			t->records++;
			all->n.records++;
		}
	}
	return err;
}

/* An announced member is waited for no more */
static void b67_twt_disarm(struct b67_twts *all, struct b67_twt *t)
{
	if (all->armed == t)
		WRITE_ONCE(all->armed, NULL);
	WRITE_ONCE(t->heard, false);
}

/* A member's TX queues are taken only in a service period, of any flow of it */
static void b67_twt_gate(const struct b67_twts *all, struct b67_sta *s)
{
	struct b67_twt_have have = b67_twt_have(all, s, NULL);

	WRITE_ONCE(s->twt_gated, have.up && !have.open);
}

/*
 * The member's TX queues, and the frames held back first: the end of the last
 * service period's left ones (reason 13), then those of its block ack sessions
 * that came since (b67_tx_frame()); but of one that dozes, whose frames held
 * back b67_ap_held() gives to mac80211
 */
static void b67_twt_open(struct b67_wl *wl, struct b67_twt *t)
{
	struct b67_twts *all = wl->twt;
	struct b67_sta *s = t->sta;

	t->open = true;
	b67_twt_disarm(all, t);
	all->n.opens++;
	t->opens++;
	b67_tx_twt_sp(wl->tx, s->slot, t - all->t, t->sp >> B67_TWT_SP_SHIFT);
	b67_twt_gate(all, s);
	if (!test_bit(s->slot, wl->ap.dozing)) {
		wl->ap.again[s->slot] = 0;
		b67_tx_again(wl->tx, s, true);
	}
	b67_tx_sta_wake(wl, b67_sta_to_sta(s));
}

static void b67_twt_close(struct b67_twts *all, struct b67_twt *t)
{
	if (!t->open)
		all->n.idle++;
	t->open = false;
	b67_twt_disarm(all, t);
	all->n.closes++;
	b67_twt_gate(all, t->sta);
}

/*
 * The member's link record, with bit 19 or without. One that is not written
 * is written again in jobs_work, once the channel is set (b67_ap_links()).
 */
static int b67_twt_link(struct b67_wl *wl, struct b67_sta *s)
{
	int err = wl->tuned ? b67_sta_link(wl, b67_sta_to_sta(s), true) :
			      -EAGAIN;

	if (err) {
		s->relink = true;
		b67_ap_links_dirty(&wl->ap);
		b67_ap_jobs(wl);
	}
	return err;
}

/*
 * The agreement's end: with @hw, the activation's writes mirrored, but what
 * others need still; with @wake the station stays, and its TX queues are taken
 * again, if no other flow of it has them wait. Its frames held back go on those
 * of any station at the thread's next look at them (b67_ap_held()).
 */
static void b67_twt_end(struct b67_wl *wl, struct b67_twt *t, bool hw,
			bool wake)
{
	struct b67_twts *all = wl->twt;
	struct b67_sta *s = t->sta;
	struct b67_twt_have flows = b67_twt_have(all, s, t);
	bool last = !b67_twt_have(all, NULL, t).active;
	bool active = t->active;
	int err;

	t->sta = NULL;
	t->active = false;
	t->open = false;
	b67_twt_disarm(all, t);
	t->at = U64_MAX;
	if (!flows.active) {
		b67_tx_twt(wl->tx, s->slot, false);
		s->twt = false;
	}
	if (active && last)
		b67_irq_set(wl, B67_IRQ_TWT, false);
	if (active && hw && !flows.active) {
		err = b67_twt_link(wl, s);
		if (err && err != -EAGAIN)
			dev_err(&wl->core->dev, "TWT: slot %u's link record not written at the teardown (%d)\n",
				s->slot, err);
	}
	if (active && hw && last) {
		b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TWT, 0);
		b67_write32(wl, B67_MMIO_MACCMD, B67_MACCMD_TWT);
	}
	b67_twt_gate(all, s);
	if (!wake || flows.up)
		return;
	wl->ap.again[s->slot] = 0;
	b67_tx_sta_wake(wl, b67_sta_to_sta(s));
	/* It may be a user of DL OFDMA again */
	b67_ap_ofdma_dirty(&wl->ap);
	b67_ap_ofdma(wl);
}

/*
 * 25 ms before the TWT: the link record with bit 19, through the mailbox
 * with the MAC suspended; the first record; SHM 0x2930 = 1; 0x124 = 0x804
 * (3.10.2 [M]). Beside others only what they have not written.
 */
static void b67_twt_activate(struct b67_wl *wl, struct b67_twt *t, u64 now)
{
	struct b67_twts *all = wl->twt;
	bool first = !b67_twt_have(all, NULL, t).active;
	struct b67_sta *s = t->sta;
	int err = 0;

	/* The records of one that has ended since the setup */
	if (first && all->ring)
		b67_twt_empty(wl);
	if (!s->twt) {
		s->twt = true;
		err = b67_twt_link(wl, s);
	}
	if (err) {
		s->twt = false;
		all->n.failed++;
		t->tell = true;
		dev_err(&wl->core->dev, "TWT: slot %u's link record not written at the activation (%d): no agreement\n",
			s->slot, err);
		b67_twt_end(wl, t, false, true);
		return;
	}
	t->active = true;
	all->n.activations++;
	b67_tx_twt(wl->tx, s->slot, true);
	err = b67_twt_records(wl, t, now, B67_TWT_ACT_US);
	if (err)
		dev_err(&wl->core->dev, "TWT: the first record not written (%d)\n",
			err);
	if (!first)
		return;
	b67_shm_write16(wl, B67_SHM_SHARED, B67_SHM_SH_TWT, 1);
	b67_write32(wl, B67_MMIO_MACCMD, B67_MACCMD_TWT);
	b67_irq_set(wl, B67_IRQ_TWT, true);
}

/*
 * What is due of an agreement at @now, with bit 27 if it came, and the next
 * step's time; returns whether the bit is of a service period of its
 */
static bool b67_twt_step(struct b67_wl *wl, struct b67_twt *t, u64 now,
			 bool bit27)
{
	struct b67_twts *all = wl->twt;
	int err;
	u64 k;

	if (!t->active) {
		bit27 = false;
		/* A user of DL OFDMA whose frames drain: not its link record yet */
		if (now + B67_TWT_ACT_US >= t->twt &&
		    b67_ofdma_has(wl, t->sta)) {
			t->twt = b67_twt_next(now, t->twt, t->interval);
			t->sp = t->twt;
			t->rec = t->twt;
		}
		if (now + B67_TWT_ACT_US < t->twt) {
			t->at = t->twt - B67_TWT_ACT_US;
			return false;
		}
		b67_twt_activate(wl, t, now);
		if (!t->sta)
			return false;
	}
	/* Those that ended: one, and those that no pass came in */
	if (now >= t->sp + B67_TWT_SP_US) {
		b67_twt_close(all, t);
		k = div_u64(now - t->sp - B67_TWT_SP_US, t->interval);
		all->n.closes += k;
		all->n.idle += k;
		t->sp += (k + 1) * t->interval;
		t->bit27 = !k && t->next27;
		t->next27 = false;
	}
	/*
	 * Bit 27 comes 2.045 ms before its service period: one that came after
	 * sp's start is sp's, late, but if sp had its own. That of the one after
	 * comes in sp only with an interval of 8192 us, near its end; another
	 * is counted only [I]. One long before sp is of another agreement, or of
	 * none: a record has 16 bits of its start, which an old one in the ring
	 * meets again 537 s later, between the service periods of an interval
	 * over a quarter of that.
	 */
	if (now + B67_TWT_LATE_US < t->sp)
		bit27 = false;
	if (bit27 && !t->bit27)
		t->bit27 = true;
	else if (bit27 && now + B67_TWT_LATE_US >= t->sp + t->interval)
		t->next27 = true;
	if (!t->open && all->armed != t && (t->bit27 || now >= t->sp)) {
		if (!t->bit27)
			all->n.fallbacks++;
		if (t->announced)
			WRITE_ONCE(all->armed, t);
		else
			b67_twt_open(wl, t);
	}
	if (all->armed == t && READ_ONCE(t->heard)) {
		all->n.heard++;
		b67_twt_open(wl, t);
	}
	err = b67_twt_records(wl, t, now, B67_TWT_REC_US);
	if (err)
		dev_err_ratelimited(&wl->core->dev, "TWT: a record not written (%d)\n",
				    err);
	t->at = min(t->rec - B67_TWT_REC_US,
		    t->open || all->armed == t ? t->sp + B67_TWT_SP_US : t->sp);
	t->bits += bit27;
	return bit27;
}

/*
 * The member of an agreement that ended here: a TWT Teardown, as mac80211's of
 * an answer that was not acknowledged (s1g.c), which has no call for it. Its
 * category is not one of the robust ones, so it goes unprotected. With the
 * mutex held.
 */
static void b67_twt_tell(struct b67_wl *wl, struct b67_twt *t)
{
	struct ieee80211_hdr_3addr *hdr;
	struct ieee80211_vif *vif;
	struct sk_buff *skb;
	struct b67_sta *s;
	unsigned int slot;

	t->tell = false;
	b67_for_each_sta(&wl->ap, s, slot)
		if (b67_twt_of(t, s))
			break;
	if (!s)
		return;
	skb = dev_alloc_skb(wl->hw->extra_tx_headroom + sizeof(*hdr) + 3);
	if (!skb)
		return;
	skb_reserve(skb, wl->hw->extra_tx_headroom);
	vif = t->bss->vif;
	hdr = skb_put_zero(skb, sizeof(*hdr));
	hdr->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT |
					 IEEE80211_STYPE_ACTION);
	ether_addr_copy(hdr->addr1, t->addr);
	ether_addr_copy(hdr->addr2, vif->addr);
	ether_addr_copy(hdr->addr3, vif->addr);
	skb_put_u8(skb, WLAN_CATEGORY_S1G);
	skb_put_u8(skb, WLAN_S1G_TWT_TEARDOWN);
	skb_put_u8(skb, t->flow);
	skb_set_queue_mapping(skb, IEEE80211_AC_VO);

	local_bh_disable();
	rcu_read_lock();
	if (ieee80211_tx_prepare_skb(wl->hw, vif, skb, wl->sband.band, NULL))
		b67_tx_mgd(wl, skb);
	rcu_read_unlock();
	local_bh_enable();
	wl->twt->n.told++;
	dev_info(&wl->core->dev, "TWT: slot %u told of the end of flow %u\n",
		 slot, t->flow);
}

/*
 * In the interrupt thread, after the AP's: at the timer, at bit 27, at PMQ
 * entries and at a kick of the RX (b67_twt_rx())
 */
void b67_twt_irq(struct b67_wl *wl, u32 reason)
{
	bool bit27 = reason & B67_IRQ_TWT, of_one = false;
	struct b67_twt_have have;
	struct b67_twts *all;
	struct b67_twt *t;
	u64 now;

	mutex_lock(&wl->mutex);
	all = wl->twt;
	have = b67_twt_have(all, NULL, NULL);
	if (!have.up || !wl->up) {
		all->n.bit27_none += bit27;
	} else {
		b67_tsf_read(wl, &now);
		/*
		 * Not while the channel changes or after a switch that failed,
		 * nor at the all ones of a core that is gone: looked at again
		 */
		if (wl->tuned && now != U64_MAX) {
			all->n.bit27 += bit27 && have.active;
			b67_for_each_twt(all, t)
				if (t->sta)
					of_one |= b67_twt_step(wl, t, now, bit27);
			all->n.bit27_none += bit27 && !of_one;
		} else {
			b67_for_each_twt(all, t)
				if (t->sta)
					t->at = now + B67_TWT_SP_US;
		}
		if (b67_twt_at(wl) != U64_MAX)
			b67_twt_timer(wl, now);
	}
	b67_for_each_twt(all, t)
		if (t->tell && !wl->watch.replay)
			b67_twt_tell(wl, t);
	mutex_unlock(&wl->mutex);
}

/* A PMQ entry of a slot, with the mutex held (b67_ap_pmq()) */
void b67_twt_pmq(struct b67_wl *wl, int slot)
{
	struct b67_twt *t = wl->twt->armed;

	if (t && slot == t->sta->slot)
		WRITE_ONCE(t->heard, true);
}

/*
 * A frame received, in the RX poll: one of an announced member that is waited
 * for opens its service period (b67_twt_irq())
 */
void b67_twt_rx(struct b67_wl *wl, struct sk_buff *skb)
{
	const struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	const struct b67_twts *all = READ_ONCE(wl->twt);
	struct b67_twt *t = READ_ONCE(all->armed);
	const struct ieee80211_hdr *hdr;
	unsigned int off;

	if (!t || READ_ONCE(t->heard) || st->flag & RX_FLAG_FAILED_FCS_CRC)
		return;
	off = b67_rtap_len(st);
	if (skb->len < off + offsetofend(struct ieee80211_hdr, addr2))
		return;
	hdr = (const void *)(skb->data + off);
	if (!ether_addr_equal(hdr->addr2, t->addr))
		return;
	WRITE_ONCE(t->heard, true);
	b67_ctl_kick(wl, B67_CTL_TWT);
}

/*
 * The setup of an Accept, in @t's place, whose old one ends: the members' TX
 * queues, at the first one; the ring emptied, if no other has records in it;
 * the gate shut, the timer set
 */
static int b67_twt_start(struct b67_wl *wl, struct b67_twt *t,
			 struct b67_sta *s, const struct b67_twt_answer *ans,
			 u64 now)
{
	struct b67_twts *all = wl->twt;
	int err;

	err = b67_tx_twt_alloc(wl->tx);
	if (!err && !b67_twt_have(all, NULL, t).up)
		err = b67_twt_empty(wl);
	if (err)
		return err;
	if (t->sta)
		b67_twt_end(wl, t, true, false);
	t->sta = s;
	t->kept = false;
	t->tell = false;
	t->bss = s->bss;
	ether_addr_copy(t->addr, b67_sta_to_sta(s)->addr);
	t->flow = FIELD_GET(IEEE80211_TWT_REQTYPE_FLOWID, ans->req_type);
	t->announced = !(ans->req_type & IEEE80211_TWT_REQTYPE_FLOWTYPE);
	t->active = false;
	t->open = false;
	WRITE_ONCE(t->heard, false);
	t->bit27 = false;
	t->next27 = false;
	t->twt = ans->twt;
	t->interval = ans->interval;
	t->sp = ans->twt;
	t->rec = ans->twt;
	t->records = 0;
	t->bits = 0;
	t->opens = 0;
	t->back = b67_tx_twt_back(wl->tx, t - all->t);
	t->since = now;
	b67_twt_gate(all, s);
	t->at = t->twt - B67_TWT_ACT_US;
	b67_twt_timer(wl, now);
	/* If it is a user of one */
	b67_ul_leave(wl, s);
	b67_ap_ofdma_dirty(&wl->ap);
	b67_ap_ofdma(wl);
	return 0;
}

/*
 * mac80211's add_twt_setup: the answer into @twt, which it sends. It is called
 * only in a BSS with twt_responder (hostapd's he_twt_responder).
 */
void b67_twt_op_setup(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
		      struct ieee80211_twt_setup *twt)
{
	struct ieee80211_twt_params *p = (void *)twt->params;
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_wl *wl = hw->priv;
	struct b67_twt_answer ans;
	struct b67_twt *t = NULL;
	struct b67_twts *all;
	struct b67_twt_ask ask = {
		.control = twt->control,
		.req_type = le16_to_cpu(p->req_type),
		.mantissa = le16_to_cpu(p->mantissa),
		.min_dur = p->min_twt_dur,
		.twt = le64_to_cpu(p->twt),
		.he = !s->mgd && s->format == B67_FORMAT_HE,
	};

	mutex_lock(&wl->mutex);
	all = b67_twt_get(wl);
	/* One of the same flow takes the place of the one that is up */
	if (all)
		t = b67_twt_find(all, s, FIELD_GET(IEEE80211_TWT_REQTYPE_FLOWID,
						   ask.req_type));
	ask.busy = !t || !wl->tuned || !wl->txrec;
	if (!ask.busy) {
		b67_tsf_read(wl, &ask.now);
		b67_twt_others(all, t, &ask);
	}
	b67_twt_decide(&ask, &ans);
	if (ans.cmd == TWT_SETUP_CMD_ACCEPT &&
	    b67_twt_start(wl, t, s, &ans, ask.now)) {
		ans.cmd = TWT_SETUP_CMD_REJECT;
		ans.why = B67_TWT_BUSY;
		ans.req_type = (ans.req_type &
				~IEEE80211_TWT_REQTYPE_SETUP_CMD) |
			       FIELD_PREP(IEEE80211_TWT_REQTYPE_SETUP_CMD,
					  TWT_SETUP_CMD_REJECT);
	}
	twt->control = ans.control;
	p->req_type = cpu_to_le16(ans.req_type);
	p->mantissa = cpu_to_le16(ans.mantissa);
	p->min_twt_dur = ans.min_dur;
	p->twt = cpu_to_le64(ans.twt);
	if (all) {
		all->n.answers[ans.cmd]++;
		all->n.why[ans.why]++;
	}
	mutex_unlock(&wl->mutex);
	dev_info(&wl->core->dev, "TWT: slot %u, flow %lu, %s of %u << %u us, wake %u: %s%s%s, %u us from TWT %llu, changed 0x%x\n",
		 s->slot, FIELD_GET(IEEE80211_TWT_REQTYPE_FLOWID, ask.req_type),
		 b67_twt_cmds[FIELD_GET(IEEE80211_TWT_REQTYPE_SETUP_CMD,
					ask.req_type)],
		 ask.mantissa,
		 (u32)FIELD_GET(IEEE80211_TWT_REQTYPE_WAKE_INT_EXP,
				ask.req_type), ask.min_dur,
		 b67_twt_cmds[ans.cmd],
		 ans.why ? " for " : "", ans.why ? b67_twt_whys[ans.why] : "",
		 ans.interval, ans.twt, ans.changed);
}

/*
 * mac80211's twt_teardown_request: of the station's Teardown, with its TWT
 * Flow field, which may be of all its agreements or of broadcast ones; and of
 * an answer of ours that it did not acknowledge (s1g.c), with the flow ID
 * alone, which may be of no agreement
 */
void b67_twt_op_teardown(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
			 u8 flowid)
{
	struct b67_sta *s = b67_sta_priv(sta);
	struct b67_wl *wl = hw->priv;
	struct b67_twts *all;
	struct b67_twt *t;
	bool ours = false;

	mutex_lock(&wl->mutex);
	/* None before the first Setup */
	all = wl->twt;
	if (all) {
		b67_for_each_twt(all, t) {
			if (t->sta != s ||
			    !(flowid & B67_TWT_FLOW_ALL ||
			      (flowid & (B67_TWT_FLOW_NEG |
					 B67_TWT_FLOW_ID)) == t->flow))
				continue;
			ours = true;
			b67_twt_end(wl, t, wl->up, true);
		}
		if (ours)
			all->n.teardowns++;
		else
			all->n.teardowns_none++;
	}
	mutex_unlock(&wl->mutex);
	/* Its frames held back, for the thread (b67_ap_held()) */
	if (ours && b67_tx_held(wl->tx))
		b67_ctl_kick(wl, B67_CTL_HELD);
	dev_info(&wl->core->dev, "TWT: slot %u, teardown of flow 0x%02x%s\n",
		 s->slot, flowid, ours ? "" : ": no such agreement");
}

/*
 * A station that leaves (b67_sta_remove()), or that associates without having
 * left (b67_sta_assoc(), @stays), with the mutex held
 */
void b67_twt_leave(struct b67_wl *wl, struct b67_sta *s, bool stays)
{
	struct b67_twts *all = wl->twt;
	struct b67_twt *t;

	all->n.leaves += b67_twt_have(all, s, NULL).up;
	b67_for_each_twt(all, t)
		if (t->sta == s)
			b67_twt_end(wl, t, wl->up, stays);
}

/*
 * mac80211's restart, and each start (b67_forget()): no agreement, without
 * the hardware, which is down. Those there were are for b67_twt_assoc(), in
 * the replay that follows; a start's own forget, in it, leaves them so.
 */
void b67_twt_forget(struct b67_wl *wl)
{
	struct b67_twt *t;

	b67_for_each_twt(wl->twt, t) {
		if (t->sta) {
			b67_twt_end(wl, t, false, false);
			t->kept = true;
		} else if (!wl->watch.replay) {
			t->kept = false;
			t->tell = false;
		}
	}
}

/*
 * A station's association, once it has its records: in a restart's replay the
 * agreements that it had, each with its next service period at least
 * B67_TWT_LEAD_US ahead, if it is proven (B67_TWT_PROVEN_US). One whose TSF did
 * not go on is not either. With the mutex held.
 */
void b67_twt_assoc(struct b67_wl *wl, struct b67_sta *s)
{
	struct b67_twt_answer ans = { };
	struct b67_twts *all = wl->twt;
	struct b67_twt *t;
	u64 now;

	b67_for_each_twt(all, t) {
		if (!t->kept || !b67_twt_of(t, s))
			continue;
		t->kept = false;
		if (!wl->watch.replay)
			continue;
		b67_tsf_read(wl, &now);
		ans.req_type = FIELD_PREP(IEEE80211_TWT_REQTYPE_FLOWID,
					  t->flow) |
			       (t->announced ? 0 : IEEE80211_TWT_REQTYPE_FLOWTYPE);
		ans.interval = t->interval;
		ans.twt = b67_twt_next(now, t->twt, t->interval);
		if (s->format != B67_FORMAT_HE ||
		    now < t->since + B67_TWT_PROVEN_US ||
		    b67_twt_start(wl, t, s, &ans, now)) {
			t->tell = true;
			continue;
		}
		all->n.again++;
		dev_info(&wl->core->dev, "TWT: slot %u, flow %u again after the restart, %u us from TWT %llu\n",
			 s->slot, t->flow, t->interval, t->twt);
	}
}

/* The end of a restart's replay, once the queues go (b67_replay_work()) */
void b67_twt_replayed(struct b67_wl *wl)
{
	struct b67_twt *t;

	mutex_lock(&wl->mutex);
	b67_for_each_twt(wl->twt, t) {
		/* That of a station that mac80211 did not replay */
		t->kept = false;
		if (t->tell)
			b67_twt_tell(wl, t);
	}
	mutex_unlock(&wl->mutex);
}

/* Before the first TWT Setup: no agreement, and each count 0 */
void b67_twt_dump(struct b67_wl *wl, struct seq_file *s)
{
	static const struct b67_twts none;
	const struct b67_twts *all;
	const struct b67_twt_counts *n;
	const struct b67_twt *t;
	unsigned int i;

	mutex_lock(&wl->mutex);
	all = wl->twt ?: &none;
	n = &all->n;
	b67_for_each_twt(all, t)
		if (t->sta)
			seq_printf(s, "agreement: slot %u, flow %u, %s, TWT %llu (set up at %llu), interval %u us, %s; service period %llu%s%s, next record %llu (%u written), next step %llu; bit 27 %u, opens %u, frames back with reason 13 %u\n",
				   t->sta->slot, t->flow,
				   t->announced ? "announced" : "unannounced",
				   t->twt, t->since, t->interval,
				   t->active ? "active" : "not active yet", t->sp,
				   t->open ? " open" : "",
				   all->armed == t ? " armed" : "", t->rec,
				   t->records, t->at, t->bits, t->opens,
				   b67_tx_twt_back(wl->tx, t - all->t) -
				   t->back);
	if (!b67_twt_have(all, NULL, NULL).up)
		seq_puts(s, "agreement: none\n");
	seq_puts(s, "answers:");
	for (i = 0; i < ARRAY_SIZE(n->answers); i++)
		if (n->answers[i])
			seq_printf(s, " %s %u", b67_twt_cmds[i], n->answers[i]);
	seq_puts(s, "; rejected for:");
	for (i = 1; i < ARRAY_SIZE(n->why); i++)
		if (n->why[i])
			seq_printf(s, " %s %u", b67_twt_whys[i], n->why[i]);
	seq_puts(s, "\n");
	seq_printf(s, "activations %u (%u failed), teardowns %u (%u of none), leaves %u; after restarts %u again; %u told of the end\n",
		   n->activations, n->failed, n->teardowns, n->teardowns_none,
		   n->leaves, n->again, n->told);
	seq_printf(s, "records %u (%u late), bit 27 %u (%u of no service period), opens %u (%u heard, %u at the start), closes %u (%u idle)\n",
		   n->records, n->late, n->bit27, n->bit27_none, n->opens,
		   n->heard, n->fallbacks, n->closes, n->idle);
	mutex_unlock(&wl->mutex);
}
