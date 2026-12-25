/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Included before every source of the module: the one place where it
 * adapts to the kernel it is built against.
 */
#ifndef B43_NEXT_COMPAT_H_
#define B43_NEXT_COMPAT_H_

#include <linux/version.h>

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
#error "b43-next follows the kernel's API from Linux 6.18, and b67-next also builds on 6.12"
#endif

/*
 * What b67-next needs of a kernel from 6.12 on. The radio index of
 * mac80211's ops, and the link ID of get_txpower(), as parameters.
 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
#define B43N_OP_RADIO_IDX	int radio_idx,
#define B43N_RADIO_ALL		-1,
#else
#define B43N_OP_RADIO_IDX
#define B43N_RADIO_ALL
#endif

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 14, 0)
#define B43N_OP_LINK_ID		unsigned int link_id,
#else
#define B43N_OP_LINK_ID
#endif

/* The TIM of an 802.11 frame but S1G's, which has the argument since 6.18 */
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 18, 0)
#define b43n_check_tim(tim, len, aid)	ieee80211_check_tim(tim, len, aid, false)
#else
#define b43n_check_tim(tim, len, aid)	ieee80211_check_tim(tim, len, aid)
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 18, 0)
#include <linux/hrtimer.h>
#include <linux/ktime.h>

/* Enumerators since 6.17, which the preprocessor does not see */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 17, 0)
#define NETDEV_NAPI_THREADED_DISABLED	false
#define NETDEV_NAPI_THREADED_ENABLED	true
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
static inline void b43n_hrtimer_setup(struct hrtimer *timer,
				      enum hrtimer_restart (*fn)(struct hrtimer *),
				      clockid_t clock, enum hrtimer_mode mode)
{
	hrtimer_init(timer, clock, mode);
	timer->function = fn;
}
#define hrtimer_setup	b43n_hrtimer_setup
#endif

static inline ktime_t b43n_us_to_ktime(u64 us)
{
	return us * NSEC_PER_USEC;
}
#define us_to_ktime	b43n_us_to_ktime

/* 802.11-2020 table 9-376, of ieee80211.h's enum ieee80211_radio_measurement_actioncode */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 17, 0)
#define WLAN_RM_ACTION_LINK_MEASUREMENT_REQUEST	2
#endif
#endif

/* FIELD_PREP() and FIELD_GET() of masks that are no constants, newer than 6.18 */
#include <linux/bitfield.h>
#ifndef field_prep
#define field_prep(mask, val)	(((val) << __ffs(mask)) & (mask))
#endif
#ifndef field_get
#define field_get(mask, reg)	(((reg) & (mask)) >> __ffs(mask))
#endif

/* FIELD_PREP() and FIELD_GET() of masks that are no constants, newer than 6.18 */
#include <linux/bitfield.h>
#ifndef field_prep
#define field_prep(mask, val)	(((val) << __ffs(mask)) & (mask))
#endif
#ifndef field_get
#define field_get(mask, reg)	(((reg) & (mask)) >> __ffs(mask))
#endif

/* Kbuild looks for the kernel's typed allocators in its slab.h */
#ifndef B43_NEXT_HAVE_KZALLOC_OBJ
#define __b43n_gfp(a, gfp, ...)	gfp
#define b43n_gfp(...)		__b43n_gfp(, ##__VA_ARGS__, GFP_KERNEL)
#define kmalloc_obj(obj, ...)	kmalloc(sizeof(obj), b43n_gfp(__VA_ARGS__))
#define kzalloc_obj(obj, ...)	kzalloc(sizeof(obj), b43n_gfp(__VA_ARGS__))
#define kzalloc_objs(obj, n, ...) \
	kcalloc(n, sizeof(obj), b43n_gfp(__VA_ARGS__))
#define kzalloc_flex(obj, fam, n, ...) \
	kzalloc(struct_size_t(typeof(obj), fam, n), b43n_gfp(__VA_ARGS__))
#endif

/*
 * mac80211's DTIM count of beacon templates, for ax_bcnprot, which is off
 * without it, and in the profiles of nontransmitted BSSes, which without it
 * have the DTIM periods of a count of 0 alone (b67_nontx_refusal()): Kbuild
 * looks for the call in mac80211's header
 */
#ifndef B67_HAVE_DTIM_COUNT
#define B67_HAVE_DTIM_COUNT 0

struct ieee80211_bss_conf;

static inline void
ieee80211_beacon_set_dtim_count(struct ieee80211_bss_conf *link_conf,
				unsigned char dtim_count)
{
}
#endif

#endif /* B43_NEXT_COMPAT_H_ */
