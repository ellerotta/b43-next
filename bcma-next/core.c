/*
 * Broadcom specific AMBA
 * Core ops
 *
 * Licensed under the GNU/GPL. See COPYING for details.
 */

#include "bcmn_private.h"
#include <linux/iopoll.h>
#include <bcma-next/bcmn.h>

static bool bcmn_core_wait_value(struct bcmn_device *core, u16 reg, u32 mask,
				 u32 value, int timeout)
{
	u32 val;

	if (!read_poll_timeout_atomic(bcmn_aread32, val, (val & mask) == value,
				      10, jiffies_to_usecs(timeout), false,
				      core, reg))
		return true;

	bcmn_warn(core->bus, "Timeout waiting for register 0x%04X!\n", reg);

	return false;
}

bool bcmn_core_is_enabled(struct bcmn_device *core)
{
	if ((bcmn_aread32(core, BCMN_IOCTL) & (BCMN_IOCTL_CLK | BCMN_IOCTL_FGC))
	    != BCMN_IOCTL_CLK)
		return false;
	if (bcmn_aread32(core, BCMN_RESET_CTL) & BCMN_RESET_CTL_RESET)
		return false;
	return true;
}

void bcmn_core_disable(struct bcmn_device *core, u32 flags)
{
	if (bcmn_aread32(core, BCMN_RESET_CTL) & BCMN_RESET_CTL_RESET)
		return;

	bcmn_core_wait_value(core, BCMN_RESET_ST, ~0, 0, 300);

	bcmn_awrite32(core, BCMN_RESET_CTL, BCMN_RESET_CTL_RESET);
	bcmn_aread32(core, BCMN_RESET_CTL);
	udelay(1);

	bcmn_awrite32(core, BCMN_IOCTL, flags);
	bcmn_aread32(core, BCMN_IOCTL);
	udelay(10);
}

int bcmn_core_enable(struct bcmn_device *core, u32 flags)
{
	bcmn_core_disable(core, flags);

	bcmn_awrite32(core, BCMN_IOCTL, (BCMN_IOCTL_CLK | BCMN_IOCTL_FGC | flags));
	bcmn_aread32(core, BCMN_IOCTL);

	bcmn_awrite32(core, BCMN_RESET_CTL, 0);
	bcmn_aread32(core, BCMN_RESET_CTL);
	udelay(1);

	bcmn_awrite32(core, BCMN_IOCTL, (BCMN_IOCTL_CLK | flags));
	bcmn_aread32(core, BCMN_IOCTL);
	udelay(1);

	return 0;
}

/* The agent registers of one of a core's master wrappers */
struct bcmn_agent {
	const char *name;
	u32 (*read)(struct bcmn_device *core, u16 offset);
	void (*write)(struct bcmn_device *core, u16 offset, u32 value);
};

/*
 * Cores whose every ioctrl write in a reset is followed by the value read
 * back without FGC, and that leave reset with FGC pulsed.
 */
static const struct bcmn_core_revs {
	u16 id;
	u8 rev_min;
	u8 rev_max;
} bcmn_core_reset_fgc_pulse[] = {
	{ BCMN_CORE_80211, 61, 61 },
	{ BCMN_CORE_80211, 128, 132 },
};

static bool bcmn_core_reset_pulses_fgc(struct bcmn_device *core)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bcmn_core_reset_fgc_pulse); i++) {
		const struct bcmn_core_revs *c = &bcmn_core_reset_fgc_pulse[i];

		if (core->id.id == c->id && core->id.rev >= c->rev_min &&
		    core->id.rev <= c->rev_max)
			return true;
	}
	return false;
}

/* Wait up to 300 us for the agent's backplane operations to drain. */
static void bcmn_agent_wait_idle(struct bcmn_device *core,
				 const struct bcmn_agent *agent)
{
	u32 status;

	if (read_poll_timeout_atomic(agent->read, status, !status, 10, 300,
				     false, core, BCMN_RESET_ST))
		bcmn_warn(core->bus, "core 0x%03x %s: reset status 0x%08x\n",
			  core->id.id, agent->name, status);
}

static void bcmn_agent_ioctl(struct bcmn_device *core,
			     const struct bcmn_agent *agent, u32 value,
			     bool fgc_pulse)
{
	agent->write(core, BCMN_IOCTL, value);
	value = agent->read(core, BCMN_IOCTL);
	if (fgc_pulse) {
		udelay(1);
		agent->write(core, BCMN_IOCTL, value & ~BCMN_IOCTL_FGC);
	}
}

static int bcmn_agent_reset(struct bcmn_device *core,
			    const struct bcmn_agent *agent, u32 bits,
			    u32 resetbits, bool fgc_pulse)
{
	unsigned int tries = 10;

	bcmn_agent_wait_idle(core, agent);
	agent->write(core, BCMN_RESET_CTL, BCMN_RESET_CTL_RESET);
	usleep_range(10, 20);
	bcmn_agent_wait_idle(core, agent);

	bcmn_agent_ioctl(core, agent,
			 bits | resetbits | BCMN_IOCTL_FGC | BCMN_IOCTL_CLK,
			 fgc_pulse);
	bcmn_agent_wait_idle(core, agent);

	while (agent->read(core, BCMN_RESET_CTL) && --tries) {
		bcmn_agent_wait_idle(core, agent);
		agent->write(core, BCMN_RESET_CTL, 0);
		bcmn_agent_wait_idle(core, agent);
	}

	bcmn_agent_ioctl(core, agent,
			 bits | (fgc_pulse ? BCMN_IOCTL_FGC : 0) | BCMN_IOCTL_CLK,
			 fgc_pulse);
	udelay(1);

	if (!tries) {
		bcmn_err(core->bus, "core 0x%03x %s: stays in reset\n",
			 core->id.id, agent->name);
		return -ETIMEDOUT;
	}
	return 0;
}

/*
 * Reset a core and take it out of reset with its clock on: bits are the
 * core's ioctrl bits during and after the reset, resetbits those set only
 * while it is held. A core with more than one master wrapper is reset through
 * the second, the third and then the first [T wl1 #209737-209775]. Returns
 * -ETIMEDOUT if a wrapper stays in reset. May sleep.
 */
int bcmn_core_reset(struct bcmn_device *core, u32 bits, u32 resetbits)
{
	const struct bcmn_host_ops *ops = core->bus->ops;
	const struct bcmn_agent wrap = {
		.name = "wrapper",
		.read = ops->aread32,
		.write = ops->awrite32,
	};
	const struct bcmn_agent wrap2 = {
		.name = "second wrapper",
		.read = ops->aread32_wrap2,
		.write = ops->awrite32_wrap2,
	};
	const struct bcmn_agent wrap3 = {
		.name = "third wrapper",
		.read = ops->aread32_wrap3,
		.write = ops->awrite32_wrap3,
	};
	bool fgc_pulse = bcmn_core_reset_pulses_fgc(core);
	int err = 0, err3 = 0;

	if ((core->wrap2 && !(wrap2.read && wrap2.write)) ||
	    (core->wrap3 && !(wrap3.read && wrap3.write)))
		return -EOPNOTSUPP;

	if (core->wrap2)
		err = bcmn_agent_reset(core, &wrap2, bits, resetbits,
				       fgc_pulse);
	if (core->wrap3)
		err3 = bcmn_agent_reset(core, &wrap3, bits, resetbits,
					fgc_pulse);
	return bcmn_agent_reset(core, &wrap, bits, resetbits, fgc_pulse) ?:
	       err ?: err3;
}

void bcmn_core_set_clockmode(struct bcmn_device *core,
			     enum bcmn_clkmode clkmode)
{
	u32 v;

	WARN_ON(core->id.id != BCMN_CORE_CHIPCOMMON &&
		core->id.id != BCMN_CORE_PCIE &&
		core->id.id != BCMN_CORE_80211);

	switch (clkmode) {
	case BCMN_CLKMODE_FAST:
		bcmn_set32(core, BCMN_CLKCTLST, BCMN_CLKCTLST_FORCEHT);
		fsleep(64);
		if (read_poll_timeout_atomic(bcmn_read32, v,
					     v & BCMN_CLKCTLST_HAVEHT,
					     10, 15000, false,
					     core, BCMN_CLKCTLST))
			bcmn_err(core->bus, "HT force timeout\n");
		break;
	case BCMN_CLKMODE_DYNAMIC:
		bcmn_mask32(core, BCMN_CLKCTLST, ~BCMN_CLKCTLST_FORCEHT);
		break;
	}
}

void bcmn_core_pll_ctl(struct bcmn_device *core, u32 req, u32 status, bool on)
{
	u32 v;

	WARN_ON(req & ~BCMN_CLKCTLST_EXTRESREQ);
	WARN_ON(status & ~BCMN_CLKCTLST_EXTRESST);

	if (on) {
		bcmn_set32(core, BCMN_CLKCTLST, req);
		if (read_poll_timeout_atomic(bcmn_read32, v,
					     (v & status) == status,
					     10, 100000, false,
					     core, BCMN_CLKCTLST))
			bcmn_err(core->bus, "PLL enable timeout\n");
	} else {
		/*
		 * Mask the PLL but don't wait for it to be disabled. PLL may be
		 * shared between cores and will be still up if there is another
		 * core using it.
		 */
		bcmn_mask32(core, BCMN_CLKCTLST, ~req);
		bcmn_read32(core, BCMN_CLKCTLST);
	}
}

u32 bcmn_core_dma_translation(struct bcmn_device *core)
{
	switch (core->bus->hosttype) {
	case BCMN_HOSTTYPE_SOC:
		return 0;
	case BCMN_HOSTTYPE_PCI:
		if (bcmn_aread32(core, BCMN_IOST) & BCMN_IOST_DMA64)
			return BCMN_DMA_TRANSLATION_DMA64_CMT;
		else
			return BCMN_DMA_TRANSLATION_DMA32_CMT;
	default:
		bcmn_err(core->bus, "DMA translation unknown for host %d\n",
			 core->bus->hosttype);
	}
	return BCMN_DMA_TRANSLATION_NONE;
}
