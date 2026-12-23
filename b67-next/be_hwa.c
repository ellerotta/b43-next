// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The MLC core of the BCM6764: the indexes of the 802.11 core's rings
 */

#include "b67.h"
#include "be.h"
#include "main.h"

int b67_hwa_alloc(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

void b67_hwa_free(struct b67_wl *wl)
{
}

int b67_hwa_init(struct b67_wl *wl)
{
	return -EOPNOTSUPP;
}

void b67_hwa_stop(struct b67_wl *wl)
{
}

void b67_hwa_rx_post(struct b67_wl *wl, unsigned int fifo, u16 index)
{
}

void b67_hwa_tx_post(struct b67_wl *wl, u16 queue, u16 index)
{
}

void b67_hwa_dump(struct b67_wl *wl, struct seq_file *s)
{
}
