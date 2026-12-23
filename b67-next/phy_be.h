/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_PHY_BE_H_
#define B67_PHY_BE_H_

#include <linux/types.h>

struct b67_wl;

/* The state of the BCM6764's PHY, struct b67_wl's phy_be */
struct b67_phy_be {
	u16 chanspec;			/* Of the last init or switch */
};

#endif /* B67_PHY_BE_H_ */
