// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The up and the down of the BCM6764's 802.11be cores
 */

#include "b67.h"
#include "be.h"
#include "main.h"

int b67_be_core_up(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

int b67_be_identify(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

int b67_be_firmware(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

int b67_be_mac_enable(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

int b67_be_core_down(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}
