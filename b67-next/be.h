/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef B67_BE_H_
#define B67_BE_H_

#include <linux/bits.h>
#include <linux/types.h>

struct b67_wl;
struct seq_file;

/*
 * The 802.11be cores of the BCM6764: D11 rev 139 at 5 GHz and rev 140 at 2.4
 * GHz (docs/bcm6764.md). What they do otherwise than the AX cores is in
 * be_mac.c, be_hwa.c and phy_be.c.
 */

/* The map of the TX queues, written with b67_be_queue_map() */
#define B67_BE_QMAP_ENTRIES		256
#define B67_BE_QMAP_VALID		BIT(15)
#define B67_BE_QMAP_TID			GENMASK(13, 11)
#define B67_BE_QMAP_SLOT		GENMASK(8, 0)	/* A station's */

/* Shared memory of the CM7: the chanspec, as in B67_SHM_SH_CHAN */
#define B67_SHMX_CHANSPEC		0x0062
#define B67_SHMX_HOSTF1			0x0016
#define B67_SHMX_HOSTF2			0x0018
#define B67_SHMX_HOSTF3			0x001A
#define B67_SHMX_HOSTF4			0x0020

/* be_mac.c: of the probe, the up and the down, in the order of __b67_up() */
int b67_be_attach(struct b67_wl *wl);
void b67_be_detach(struct b67_wl *wl);
int b67_be_fw_check(struct b67_wl *wl);
void b67_be_pmu_init(struct b67_wl *wl);
void b67_be_gpio_up(struct b67_wl *wl);
void b67_be_front_end(struct b67_wl *wl, bool on);
int b67_be_core_up(struct b67_wl *wl);
void b67_be_m2m_off(struct b67_wl *wl);
int b67_be_identify(struct b67_wl *wl);
int b67_be_firmware(struct b67_wl *wl);
/* The shared memory's words that stock writes after the PHY's init */
void b67_be_mac_words(struct b67_wl *wl);
void b67_be_enable_words(struct b67_wl *wl);
void b67_be_queue_map(struct b67_wl *wl, unsigned int queue, u32 entry);
/* After the PSM: the CM7 at work */
int b67_be_cm7_enable(struct b67_wl *wl);

/*
 * The CM7 stopped, as for the reset of a queue, with the MAC suspended. Not
 * around what goes through its mailbox: the copies of the records.
 */
int b67_be_cm7_suspend(struct b67_wl *wl);
void b67_be_cm7_resume(struct b67_wl *wl);

/* be_mu.c: beamforming and OFDMA */
void b67_be_mu_words(struct b67_wl *wl, bool dlofdma);
void b67_be_ul_chanspec(struct b67_wl *wl, u16 chanspec);
void b67_be_ul_bytes(struct b67_wl *wl, u8 slot, u32 rate);
void b67_be_mu_dump(struct b67_wl *wl, struct seq_file *m);

#endif /* B67_BE_H_ */
