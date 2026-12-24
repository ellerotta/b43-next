/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_SR_H_
#define B67_SR_H_

struct b67_wl;
struct seq_file;

/* Spatial reuse (OBSS-PD) of the radio */
void b67_sr_update(struct b67_wl *wl);
void b67_sr_down(struct b67_wl *wl);
void b67_sr_dump(struct b67_wl *wl, struct seq_file *s);
int b67_sr_test(struct b67_wl *wl, int options, int flag);

#endif /* B67_SR_H_ */
