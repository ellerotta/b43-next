/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_OFDMA_H_
#define B67_OFDMA_H_

#include <linux/types.h>

struct b67_sta;
struct b67_ul;
struct b67_wl;
struct seq_file;
struct sk_buff;
struct work_struct;

/* What DL and UL OFDMA both ask for */
bool b67_ofdma_chan(u16 chanspec);
bool b67_ofdma_bss(const struct b67_wl *wl);
bool b67_ofdma_he(const struct b67_wl *wl, const struct b67_sta *s);
bool b67_ofdma_bw(const struct b67_wl *wl, const struct b67_sta *s);
bool b67_ofdma_narrow(const struct b67_wl *wl, const struct b67_sta *s);

/* DL OFDMA (ofdma_dl.c) */
/*
 * The fewest users of DL OFDMA: the stock driver's, which
 * b67_phy_ax_psmx_init() writes to PSM-X 0x18a0 and 0x18a2 (ofdma-dl.md
 * 16.3.1, inferred; 16.16.13 U6 [M])
 */
#define B67_OFDMA_USERS_MIN		2

bool b67_ofdma_on(const struct b67_wl *wl);
void b67_ofdma_settled(struct b67_wl *wl, struct b67_sta *s);
struct b67_sta *b67_ofdma_sta(struct b67_wl *wl, unsigned int i);
bool b67_ofdma_has(struct b67_wl *wl, const struct b67_sta *s);
bool b67_ofdma_moving(struct b67_wl *wl, const struct b67_sta *s);
void b67_ofdma_step(struct b67_wl *wl);
void b67_stas_readmit(struct b67_wl *wl);
void b67_ofdma_next(struct b67_wl *wl, u16 chanspec);
void b67_ofdma_move(struct b67_wl *wl, u16 chanspec);
void b67_ofdma_shut(struct b67_wl *wl);
void b67_ofdma_work(struct work_struct *work);
void b67_ap_ofdma(struct b67_wl *wl);
void b67_be_ofdma_step(struct b67_wl *wl);
void b67_ofdma_reset(struct b67_wl *wl);

/* UL OFDMA (ofdma_ul.c) */
bool b67_ul_user(const struct b67_ul *ul, unsigned int slot);
void b67_ul_rx(struct b67_wl *wl, struct sk_buff *skb);
void b67_ap_ul(struct b67_wl *wl);
void b67_ul_work(struct work_struct *work);
void b67_ul_om(struct b67_wl *wl);
void b67_ul_latch(struct b67_wl *wl);
void b67_ul_tick(struct b67_wl *wl);
void b67_ul_shut(struct b67_wl *wl);
void b67_ul_leave(struct b67_wl *wl, struct b67_sta *s);
void b67_ul_reset(struct b67_wl *wl);
void b67_ul_dump(struct b67_wl *wl, struct seq_file *m);
void b67_ul_sta_dump(struct b67_wl *wl, struct b67_sta *s, struct seq_file *m);
void b67_om_dump(const struct b67_sta *s, struct seq_file *m);
void b67_ul_rx_dump(struct b67_wl *wl, struct seq_file *m);
void b67_ul_file_dump(struct b67_wl *wl, struct seq_file *m);
int b67_ul_set(struct b67_wl *wl, const char *name, bool clear, u16 val);
u16 b67_ul_word(struct b67_wl *wl, u16 addr, u16 val);

#endif /* B67_OFDMA_H_ */
