// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom B43 wireless driver
 *
 * A probe of the PSM's clock, loaded in place of the microcode. The PSM
 * counts the turns of a loop of two lengths while the host times them: the
 * difference is the time of the instructions added, without that of the
 * loop. The host also times the TSF, which with TSF_CLK_FRAC gives the
 * clock the TSF counts.
 */

#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>

#include "b43.h"
#include "main.h"
#include "psmclk.h"

static int modparam_psmclk;
module_param_named(psmclk, modparam_psmclk, int, 0644);
MODULE_PARM_DESC(psmclk,
		 "Probe the PSM clock at core init: 1 before the microcode, 2 in its place");

/* Shared memory words 0 to 2: the loop to run, then the turns, low and high */
#define B43_PSMCLK_SHM_LOOP	0x0000
#define B43_PSMCLK_SHM_TURNS_LO	0x0002
#define B43_PSMCLK_SHM_TURNS_HI	0x0004
#define B43_PSMCLK_SHM_WORDS	3
/* r0 to r2 */
#define B43_PSMCLK_GPRS		3

#define B43_PSMCLK_PAD		32
#define B43_PSMCLK_MS		100

/*
 * b43-asm's %arch 5, for core revisions up to 14, and %arch 15 of
 *
 *	mov	0, r0
 *	mov	0, r1
 *	jne	[0x000], 0, padded
 * plain:
 *	add.	r0, 1, r0
 *	addc	r1, 0, r1
 *	mov	r0, [0x001]
 *	mov	r1, [0x002]
 *	jmp	plain
 * padded:
 *	add.	r0, 1, r0
 *	addc	r1, 0, r1
 *	mov	r0, [0x001]
 *	mov	r1, [0x002]
 *	add	r2, 1, r2	B43_PSMCLK_PAD times
 *	jmp	padded
 */
struct b43_psmclk_code {
	u32 head[24];
	u32 pad[2];
	u32 tail[2];
};

static const struct b43_psmclk_code b43_psmclk_arch5 = {
	.head = {
		0x00c00bc0, 0x0000160c, 0x00c00bc1, 0x0000160c,
		0x00c00008, 0x00000d10, 0xc0c01bc0, 0x00001c2b,
		0xc1c00bc1, 0x00001c1b, 0xc0c00001, 0x0000160b,
		0xc1c00002, 0x0000160b, 0xc0bc0003, 0x000077fb,
		0xc0c01bc0, 0x00001c2b, 0xc1c00bc1, 0x00001c1b,
		0xc0c00001, 0x0000160b, 0xc1c00002, 0x0000160b,
	},
	.pad = { 0xc2c01bc2, 0x00001c0b },
	.tail = { 0xc0bc0008, 0x000077fb },
};

static const struct b43_psmclk_code b43_psmclk_arch15 = {
	.head = {
		0x03001780, 0x0000b060, 0x03001781, 0x0000b060,
		0x03000008, 0x00006880, 0x03003780, 0x0000e15e,
		0x07001781, 0x0000e0de, 0x03000001, 0x0000b05e,
		0x07000002, 0x0000b05e, 0x02f00003, 0x0003bfde,
		0x03003780, 0x0000e15e, 0x07001781, 0x0000e0de,
		0x03000001, 0x0000b05e, 0x07000002, 0x0000b05e,
	},
	.pad = { 0x0b003782, 0x0000e05e },
	.tail = { 0x02f00008, 0x0003bfde },
};

struct b43_psmclk_run {
	u32 turns;
	u64 ns;
};

static void b43_psmclk_put(struct b43_wldev *dev, const u32 *words,
			   unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		b43_write32(dev, B43_MMIO_SHM_DATA, words[i]);
		udelay(10);
	}
}

static void b43_psmclk_upload(struct b43_wldev *dev)
{
	const struct b43_psmclk_code *code;
	unsigned int i;

	code = dev->dev->core_rev < 15 ? &b43_psmclk_arch5 : &b43_psmclk_arch15;
	b43_shm_control_word(dev, B43_SHM_UCODE | B43_SHM_AUTOINC_W, 0x0000);
	b43_psmclk_put(dev, code->head, ARRAY_SIZE(code->head));
	for (i = 0; i < B43_PSMCLK_PAD; i++)
		b43_psmclk_put(dev, code->pad, ARRAY_SIZE(code->pad));
	b43_psmclk_put(dev, code->tail, ARRAY_SIZE(code->tail));
}

/* The times are taken after a read that commits the write of MACCTL. */
static void b43_psmclk_run(struct b43_wldev *dev, u16 loop,
			   struct b43_psmclk_run *run)
{
	ktime_t start;

	b43_shm_write16(dev, B43_SHM_SHARED, B43_PSMCLK_SHM_LOOP, loop);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_PSMCLK_SHM_TURNS_LO, 0);
	b43_shm_write16(dev, B43_SHM_SHARED, B43_PSMCLK_SHM_TURNS_HI, 0);

	b43_macctl_maskset(dev, ~B43_MACCTL_PSM_JMP0, B43_MACCTL_PSM_RUN);
	b43_read32(dev, B43_MMIO_MACCTL);
	start = ktime_get();
	msleep(B43_PSMCLK_MS);
	b43_macctl_maskset(dev, ~B43_MACCTL_PSM_RUN, B43_MACCTL_PSM_JMP0);
	b43_read32(dev, B43_MMIO_MACCTL);
	run->ns = ktime_to_ns(ktime_sub(ktime_get(), start));

	run->turns = b43_shm_read16(dev, B43_SHM_SHARED, B43_PSMCLK_SHM_TURNS_LO);
	run->turns |= (u32)b43_shm_read16(dev, B43_SHM_SHARED,
					  B43_PSMCLK_SHM_TURNS_HI) << 16;
}

/* A value in thousandths, as "units.thousandths" */
static const char *b43_psmclk_milli(char *buf, size_t len, u64 milli)
{
	u32 rem;
	u64 units = div_u64_rem(milli, 1000, &rem);

	snprintf(buf, len, "%llu.%03u", units, rem);
	return buf;
}

static void b43_psmclk_report(struct b43_wldev *dev,
			      const struct b43_psmclk_run *plain,
			      const struct b43_psmclk_run *padded,
			      u64 tsf_us, u64 tsf_ns, u32 frac)
{
	struct b43_wl *wl = dev->wl;
	u64 plain_fs, padded_fs, add_fs, khz;
	char a[24], b[24], c[24];

	b43info(wl, "PSM clock probe: %u turns of the plain loop in %llu ns, %u of the padded loop in %llu ns; TSF %llu us in %llu ns, TSF_CLK_FRAC 0x%05X\n",
		plain->turns, plain->ns, padded->turns, padded->ns,
		tsf_us, tsf_ns, frac);
	if (!plain->turns || !padded->turns) {
		b43err(wl, "PSM clock probe: the PSM did not run\n");
		return;
	}

	plain_fs = div_u64(plain->ns * 1000000, plain->turns);
	padded_fs = div_u64(padded->ns * 1000000, padded->turns);
	if (padded_fs <= plain_fs) {
		b43err(wl, "PSM clock probe: the padded loop is not slower\n");
		return;
	}
	add_fs = div_u64(padded_fs - plain_fs, B43_PSMCLK_PAD);
	b43info(wl, "PSM clock probe: %s ns per add, %s MHz at one add per cycle; %s ns per turn of the plain loop\n",
		b43_psmclk_milli(a, sizeof(a), div_u64(add_fs, 1000)),
		b43_psmclk_milli(b, sizeof(b), div64_u64(1000000000000ULL, add_fs)),
		b43_psmclk_milli(c, sizeof(c), div_u64(plain_fs, 1000)));

	if (!tsf_us || !frac)
		return;
	/* TSF_CLK_FRAC is 2^26 / MHz: the TSF adds it every cycle, in 2^-26 us */
	khz = mul_u64_u64_div_u64(tsf_us << 26, 1000000, tsf_ns * frac);
	b43info(wl, "PSM clock probe: the TSF counts a %s MHz clock: %s cycles per add, %s per turn of the plain loop\n",
		b43_psmclk_milli(a, sizeof(a), khz),
		b43_psmclk_milli(b, sizeof(b),
				 mul_u64_u64_div_u64(add_fs, khz, 1000000000)),
		b43_psmclk_milli(c, sizeof(c),
				 mul_u64_u64_div_u64(plain_fs, khz, 1000000000)));
}

int b43_psmclk_probe(struct b43_wldev *dev)
{
	int mode = READ_ONCE(modparam_psmclk);
	struct b43_psmclk_run plain, padded;
	u16 shm[B43_PSMCLK_SHM_WORDS], gpr[B43_PSMCLK_GPRS];
	u64 tsf0, tsf1;
	ktime_t t0, t1;
	unsigned int i;
	u32 macctl, frac;

	if (mode != 1 && mode != 2)
		return 0;
	macctl = b43_read32(dev, B43_MMIO_MACCTL);
	if (B43_WARN_ON(macctl & B43_MACCTL_PSM_RUN))
		return 0;

	for (i = 0; i < ARRAY_SIZE(shm); i++)
		shm[i] = b43_shm_read16(dev, B43_SHM_SHARED, 2 * i);
	for (i = 0; i < ARRAY_SIZE(gpr); i++)
		gpr[i] = b43_shm_read16(dev, B43_SHM_SCRATCH, i);

	b43_macctl_write(dev, macctl | B43_MACCTL_PSM_JMP0);
	b43_psmclk_upload(dev);

	b43_tsf_read(dev, &tsf0);
	t0 = ktime_get();
	b43_psmclk_run(dev, 0, &plain);
	b43_psmclk_run(dev, 1, &padded);
	b43_tsf_read(dev, &tsf1);
	t1 = ktime_get();
	frac = (u32)b43_read16(dev, B43_MMIO_TSF_CLK_FRAC_HIGH) << 16 |
	       b43_read16(dev, B43_MMIO_TSF_CLK_FRAC_LOW);

	for (i = 0; i < ARRAY_SIZE(shm); i++)
		b43_shm_write16(dev, B43_SHM_SHARED, 2 * i, shm[i]);
	for (i = 0; i < ARRAY_SIZE(gpr); i++)
		b43_shm_write16(dev, B43_SHM_SCRATCH, i, gpr[i]);
	b43_macctl_write(dev, macctl);

	b43_psmclk_report(dev, &plain, &padded,
			  tsf1 > tsf0 ? tsf1 - tsf0 : 0,
			  ktime_to_ns(ktime_sub(t1, t0)), frac);

	if (mode == 2) {
		b43info(dev->wl, "PSM clock probe: psmclk=2, core init stopped\n");
		return -ECANCELED;
	}
	return 0;
}
