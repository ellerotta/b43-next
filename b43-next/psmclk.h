/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B43_PSMCLK_H_
#define B43_PSMCLK_H_

struct b43_wldev;

/*
 * With psmclk=1 or 2, measures the PSM's clock with a probe in place of the
 * microcode, the PSM stopped before and after. Nonzero when the core init
 * must stop there.
 */
int b43_psmclk_probe(struct b43_wldev *dev);

#endif /* B43_PSMCLK_H_ */
