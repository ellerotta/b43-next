/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_BE_H_
#define B67_BE_H_

#include <linux/types.h>

struct b67_wl;
struct seq_file;

/*
 * The 802.11be cores of the BCM6764: D11 rev 139 at 5 GHz and rev 140 at 2.4
 * GHz (docs/bcm6764.md). What they do otherwise than the AX cores is in
 * be_mac.c, be_hwa.c and phy_be.c.
 */

/* be_mac.c: the up and the down, in the order of b67_up() */
int b67_be_core_up(struct b67_wl *wl);
int b67_be_identify(struct b67_wl *wl);
int b67_be_firmware(struct b67_wl *wl);
int b67_be_mac_enable(struct b67_wl *wl);
int b67_be_core_down(struct b67_wl *wl);

/* be_hwa.c: the MLC core, which holds the indexes of the FIFOs' rings */
int b67_hwa_alloc(struct b67_wl *wl);
void b67_hwa_free(struct b67_wl *wl);
int b67_hwa_init(struct b67_wl *wl);
void b67_hwa_stop(struct b67_wl *wl);
void b67_hwa_rx_post(struct b67_wl *wl, unsigned int fifo, u16 index);
void b67_hwa_tx_post(struct b67_wl *wl, u16 queue, u16 index);
void b67_hwa_dump(struct b67_wl *wl, struct seq_file *s);

#endif /* B67_BE_H_ */
