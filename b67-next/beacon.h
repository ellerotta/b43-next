/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_BEACON_H_
#define B67_BEACON_H_

#include <linux/types.h>

struct b67_ap;
struct b67_beacon;
struct b67_bss;
struct b67_wl;

struct ieee80211_bss_conf;
struct seq_file;
struct sk_buff;
struct work_struct;

struct b67_bss *b67_bss_next_on(const struct b67_ap *ap, unsigned int *n);

/*
 * Every BSS of @ap that is on: the first, then the others in the order of their
 * indexes
 */
#define b67_for_each_bss_on(ap, bss, n) \
	for (n = 0, bss = (ap)->first; bss; \
	     bss = b67_bss_next_on(ap, &(n)), n++)

/* The BSSes of the 802.11ax cores, by their AP interfaces. */
int b67_vif_add(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_vif_remove(struct b67_wl *wl, struct ieee80211_vif *vif);
int b67_vif_start(struct b67_wl *wl, struct ieee80211_vif *vif,
		  struct ieee80211_bss_conf *conf);
void b67_vif_stop(struct b67_wl *wl, struct ieee80211_vif *vif);
bool b67_vif_on(struct b67_wl *wl, struct ieee80211_vif *vif);
u16 b67_beacon_key(const struct b67_beacon *b);
void b67_vif_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed);
int b67_bss_record(struct b67_wl *wl, const struct b67_bss *bss, u16 key,
		   bool first);
/* Of the first BSS */
void b67_ap_changed(struct b67_wl *wl, struct ieee80211_bss_conf *conf,
		    u64 changed);
u64 b67_ap_irq(struct b67_wl *wl, u32 reason);
void b67_ap_hold(struct b67_wl *wl, bool hold);
void b67_ap_returned(struct b67_wl *wl);
bool b67_ap_releases(struct b67_wl *wl);
void b67_ap_move(struct b67_wl *wl);
void b67_ap_moved(struct b67_wl *wl);
void b67_ap_power(struct b67_wl *wl);
void b67_ap_bigtk(struct b67_wl *wl, struct ieee80211_vif *vif, bool set);
void b67_ap_dump(struct b67_wl *wl, struct seq_file *s);
void b67_color_dump(struct b67_wl *wl, struct seq_file *s);
int b67_color_switch(struct b67_wl *wl, bool on);
/* A MAC address to three shared memory words from @offset */
void b67_write_addr(struct b67_wl *wl, u16 offset, const u8 *addr);
/* Of the station interface */
void b67_up_words(struct b67_wl *wl);
void b67_self_blank(struct b67_wl *wl, bool blank);
int b67_mgd_add(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_mgd_remove(struct b67_wl *wl, struct ieee80211_vif *vif);
void b67_mgd_changed(struct b67_wl *wl, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *conf, u64 changed);
u32 b67_mgd_filter(const struct b67_wl *wl);
void b67_mgd_rx(struct b67_wl *wl, struct sk_buff *skb);
/* Its power save, with ax_staps */
bool b67_mgd_ps_hold(struct b67_wl *wl, struct sk_buff *skb);
void b67_mgd_ps_work(struct work_struct *work);
void b67_mgd_ps_status(struct b67_wl *wl, struct sk_buff *skb);
void b67_mgd_ps_config(struct b67_wl *wl, bool on);
void b67_mgd_ps_apply(struct b67_wl *wl);
void b67_mgd_ps_drop(struct b67_wl *wl);
void b67_mgd_ps_stop(struct b67_wl *wl);
void b67_mgd_ps_tick(struct b67_wl *wl, u32 reason);
bool b67_mgd_ps_doze(const struct b67_wl *wl);
bool b67_mgd_pm(const struct b67_wl *wl);
const u8 *b67_own_addr(const struct b67_wl *wl);

#endif /* B67_BEACON_H_ */
