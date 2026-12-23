// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom BCA SoC integrated WLAN backplane host driver
 *
 * Each WLAN slice of these SoCs is a little-endian AXI backplane of its
 * own, with ChipCommon, an EROM and DMP wrappers as on a PCIe chip, seen
 * through a window of the CPU's address space. The EROM gives backplane
 * addresses, which the scan moves into the window.
 */

#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/slab.h>

#include <bcma-next/bcmn.h>

#include "bcmn_private.h"

#define BCMN_HOST_SOC_BCA_IRQS	3

/*
 * The decode configuration of a master's UBUS port: whether its accesses to
 * memory are coherent with the CPUs' caches is said by the port, by the
 * master, or by the port's cache configuration. The reset and the stock value.
 */
#define BCMN_UBUS_PORT_CTL		0xA00
#define  BCMN_UBUS_PORT_CACHE_SEL	0x30
#define  BCMN_UBUS_PORT_CACHE_CFG	0x20
#define  BCMN_UBUS_PORT_CTL_RESET	0x04
#define BCMN_UBUS_PORT_CACHE		0xA04
#define  BCMN_UBUS_PORT_CACHE_ON	0x01
#define BCMN_UBUS_PORT_SIZE		0x1000

/* The interrupt line of a core: its name in the node, or its index there */
struct bcmn_host_soc_bca_irq {
	u16 core;
	u8 unit;
	u8 index;
	const char *name;
};

struct bcmn_host_soc_bca_data {
	/* Backplane address at the start of a slice's window */
	u32 window_bp;
	/* What ChipCommon reports, 0 for the node's brcm,devid */
	u16 chip_id;
	/* The UBUS ports of each WLAN's masters, by brcm,coreid */
	phys_addr_t ubus[2][2];
	/* The lines used, up to an entry without a core */
	struct bcmn_host_soc_bca_irq irqs[BCMN_HOST_SOC_BCA_IRQS + 1];
};

struct bcmn_host_soc_bca {
	struct bcmn_bus		bus;
	struct dev_pm_domain_list *pd_list;
	int			irqs[BCMN_HOST_SOC_BCA_IRQS];
};

/*
 * Several drivers can share the WLANs of a BCM6764: the nodes left out here
 * stay free for another one.
 */
static uint bcmn_host_soc_bca_buses = 0x3;
module_param_named(buses, bcmn_host_soc_bca_buses, uint, 0444);
MODULE_PARM_DESC(buses,
		 "WLANs of the BCM6764 to take, a mask: 1 for 5 GHz, 2 for 2.4 GHz (3)");

/*
 * What the node's dma-coherent says for good. The kernel must map memory as
 * outer shareable: this cannot be told from here.
 */
static bool bcmn_host_soc_bca_coherent;
module_param_named(dma_coherent, bcmn_host_soc_bca_coherent, bool, 0444);
MODULE_PARM_DESC(dma_coherent,
		 "The DMA of the BCM6764's WLANs is coherent with the CPUs' caches (0)");

static u8 bcmn_host_soc_bca_read8(struct bcmn_device *core, u16 offset)
{
	return readb(core->io_addr + offset);
}

static u16 bcmn_host_soc_bca_read16(struct bcmn_device *core, u16 offset)
{
	return readw(core->io_addr + offset);
}

static u32 bcmn_host_soc_bca_read32(struct bcmn_device *core, u16 offset)
{
	return readl(core->io_addr + offset);
}

static void bcmn_host_soc_bca_write8(struct bcmn_device *core, u16 offset,
				     u8 value)
{
	writeb(value, core->io_addr + offset);
}

static void bcmn_host_soc_bca_write16(struct bcmn_device *core, u16 offset,
				      u16 value)
{
	writew(value, core->io_addr + offset);
}

static void bcmn_host_soc_bca_write32(struct bcmn_device *core, u16 offset,
				      u32 value)
{
	writel(value, core->io_addr + offset);
}

#ifdef CONFIG_BCMN_BLOCKIO
static void bcmn_host_soc_bca_block_read(struct bcmn_device *core,
					 void *buffer, size_t count,
					 u16 offset, u8 reg_width)
{
	void __iomem *addr = core->io_addr + offset;

	switch (reg_width) {
	case sizeof(u8): {
		u8 *buf = buffer;

		while (count) {
			*buf = __raw_readb(addr);
			buf++;
			count--;
		}
		break;
	}
	case sizeof(u16): {
		__le16 *buf = buffer;

		WARN_ON(count & 1);
		while (count) {
			*buf = (__force __le16)__raw_readw(addr);
			buf++;
			count -= 2;
		}
		break;
	}
	case sizeof(u32): {
		__le32 *buf = buffer;

		WARN_ON(count & 3);
		while (count) {
			*buf = (__force __le32)__raw_readl(addr);
			buf++;
			count -= 4;
		}
		break;
	}
	default:
		WARN_ON(1);
	}
}

static void bcmn_host_soc_bca_block_write(struct bcmn_device *core,
					  const void *buffer, size_t count,
					  u16 offset, u8 reg_width)
{
	void __iomem *addr = core->io_addr + offset;

	switch (reg_width) {
	case sizeof(u8): {
		const u8 *buf = buffer;

		while (count) {
			__raw_writeb(*buf, addr);
			buf++;
			count--;
		}
		break;
	}
	case sizeof(u16): {
		const __le16 *buf = buffer;

		WARN_ON(count & 1);
		while (count) {
			__raw_writew((__force u16)*buf, addr);
			buf++;
			count -= 2;
		}
		break;
	}
	case sizeof(u32): {
		const __le32 *buf = buffer;

		WARN_ON(count & 3);
		while (count) {
			__raw_writel((__force u32)*buf, addr);
			buf++;
			count -= 4;
		}
		break;
	}
	default:
		WARN_ON(1);
	}
}
#endif /* CONFIG_BCMN_BLOCKIO */

static u32 bcmn_host_soc_bca_agent_read(struct bcmn_device *core,
					void __iomem *wrap, const char *name,
					u16 offset)
{
	if (!wrap) {
		dev_warn_once(core->bus->dev,
			      "core 0x%03x: agent read at 0x%03x without a %s\n",
			      core->id.id, offset, name);
		return ~0;
	}
	return readl(wrap + offset);
}

static void bcmn_host_soc_bca_agent_write(struct bcmn_device *core,
					  void __iomem *wrap, const char *name,
					  u16 offset, u32 value)
{
	if (!wrap) {
		dev_warn_once(core->bus->dev,
			      "core 0x%03x: agent write 0x%08x at 0x%03x without a %s\n",
			      core->id.id, value, offset, name);
		return;
	}
	writel(value, wrap + offset);
}

static u32 bcmn_host_soc_bca_aread32(struct bcmn_device *core, u16 offset)
{
	return bcmn_host_soc_bca_agent_read(core, core->io_wrap, "wrapper",
					    offset);
}

static void bcmn_host_soc_bca_awrite32(struct bcmn_device *core, u16 offset,
				       u32 value)
{
	bcmn_host_soc_bca_agent_write(core, core->io_wrap, "wrapper", offset,
				      value);
}

static u32 bcmn_host_soc_bca_aread32_wrap2(struct bcmn_device *core,
					   u16 offset)
{
	return bcmn_host_soc_bca_agent_read(core, core->io_wrap2,
					    "second wrapper", offset);
}

static void bcmn_host_soc_bca_awrite32_wrap2(struct bcmn_device *core,
					     u16 offset, u32 value)
{
	bcmn_host_soc_bca_agent_write(core, core->io_wrap2,
				      "second wrapper", offset, value);
}

static u32 bcmn_host_soc_bca_aread32_wrap3(struct bcmn_device *core,
					   u16 offset)
{
	return bcmn_host_soc_bca_agent_read(core, core->io_wrap3,
					    "third wrapper", offset);
}

static void bcmn_host_soc_bca_awrite32_wrap3(struct bcmn_device *core,
					     u16 offset, u32 value)
{
	bcmn_host_soc_bca_agent_write(core, core->io_wrap3,
				      "third wrapper", offset, value);
}

static const struct bcmn_host_ops bcmn_host_soc_bca_ops = {
	.read8		= bcmn_host_soc_bca_read8,
	.read16		= bcmn_host_soc_bca_read16,
	.read32		= bcmn_host_soc_bca_read32,
	.write8		= bcmn_host_soc_bca_write8,
	.write16	= bcmn_host_soc_bca_write16,
	.write32	= bcmn_host_soc_bca_write32,
#ifdef CONFIG_BCMN_BLOCKIO
	.block_read	= bcmn_host_soc_bca_block_read,
	.block_write	= bcmn_host_soc_bca_block_write,
#endif
	.aread32	= bcmn_host_soc_bca_aread32,
	.awrite32	= bcmn_host_soc_bca_awrite32,
	.aread32_wrap2	= bcmn_host_soc_bca_aread32_wrap2,
	.awrite32_wrap2	= bcmn_host_soc_bca_awrite32_wrap2,
	.aread32_wrap3	= bcmn_host_soc_bca_aread32_wrap3,
	.awrite32_wrap3	= bcmn_host_soc_bca_awrite32_wrap3,
};

/*
 * A single power domain is attached and powered on by the driver core.
 * Several (one per PMB device of the slice) are attached here, on until
 * the driver is unbound. A node without one, as the BCM6764's, has to be
 * powered already: a read of a slice without power may never complete [I].
 */
static const struct dev_pm_domain_attach_data bcmn_host_soc_bca_pd_data = {
	.pd_flags = PD_FLAG_DEV_LINK_ON,
};

/*
 * The BCM6764's nodes: which of the WLANs it is, and its chip ID. The node
 * says both, so that nothing of a WLAN that is not wanted is touched.
 */
static int bcmn_host_soc_bca_node_chip(struct device *dev, u32 *chip_id,
				       u32 *unit)
{
	int err;

	err = of_property_read_u32(dev->of_node, "brcm,coreid", unit);
	if (!err)
		err = of_property_read_u32(dev->of_node, "brcm,devid", chip_id);
	if (err)
		return dev_err_probe(dev, err, "no brcm,coreid or brcm,devid\n");
	if (*unit >= 2 || !(bcmn_host_soc_bca_buses & BIT(*unit)))
		return -ENODEV;
	return 0;
}

static int bcmn_host_soc_bca_get_irqs(struct platform_device *pdev,
				      const struct bcmn_host_soc_bca_data *data,
				      struct bcmn_host_soc_bca *host)
{
	const struct bcmn_host_soc_bca_irq *irq;
	int i;

	for (i = 0, irq = data->irqs; irq->core; i++, irq++) {
		host->irqs[i] = irq->name ?
			platform_get_irq_byname(pdev, irq->name) :
			platform_get_irq(pdev, irq->index);
		if (host->irqs[i] < 0)
			return host->irqs[i];
	}
	return 0;
}

static void bcmn_host_soc_bca_assign_coherent(struct device *dev, bool on)
{
#ifdef CONFIG_ARCH_HAS_SYNC_DMA_FOR_DEVICE
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 2, 0)
	dev_assign_dma_coherent(dev, on);
#else
	dev->dma_coherent = on;
#endif
#endif
}

/* The node may get another driver, which counts on what it had */
static void bcmn_host_soc_bca_not_coherent(void *dev)
{
	bcmn_host_soc_bca_assign_coherent(dev, false);
}

/* As the stock kernel has the port, which stays so to the SoC's reset */
static int bcmn_host_soc_bca_ubus_port(struct device *dev, phys_addr_t port)
{
	void __iomem *io = ioremap(port, BCMN_UBUS_PORT_SIZE);
	u32 ctl, cache;

	if (!io)
		return -ENOMEM;
	ctl = readl(io + BCMN_UBUS_PORT_CTL);
	cache = readl(io + BCMN_UBUS_PORT_CACHE);
	dev_info(dev, "UBUS port %pa: control 0x%08x, cache 0x%08x\n", &port,
		 ctl, cache);
	if (ctl == BCMN_UBUS_PORT_CTL_RESET && !cache) {
		writel(BCMN_UBUS_PORT_CACHE_ON, io + BCMN_UBUS_PORT_CACHE);
		writel((ctl & ~BCMN_UBUS_PORT_CACHE_SEL) |
		       BCMN_UBUS_PORT_CACHE_CFG, io + BCMN_UBUS_PORT_CTL);
		ctl = readl(io + BCMN_UBUS_PORT_CTL);
		cache = readl(io + BCMN_UBUS_PORT_CACHE);
	}
	iounmap(io);
	if (ctl != (BCMN_UBUS_PORT_CTL_RESET | BCMN_UBUS_PORT_CACHE_CFG) ||
	    cache != BCMN_UBUS_PORT_CACHE_ON)
		return dev_err_probe(dev, -EIO,
				     "UBUS port %pa not coherent: control 0x%08x, cache 0x%08x\n",
				     &port, ctl, cache);
	return 0;
}

/*
 * By the parameter or the node's dma-coherent. Before the first DMA mask,
 * mapping and allocation of the device. Where the kernel has no other than
 * coherent devices, nothing is to be set.
 */
static int bcmn_host_soc_bca_dma_coherent(struct device *dev,
					  const phys_addr_t *ports)
{
	int err;

	if (!IS_ENABLED(CONFIG_ARCH_HAS_SYNC_DMA_FOR_DEVICE) ||
	    (!bcmn_host_soc_bca_coherent && !dev_is_dma_coherent(dev)))
		return 0;
	err = bcmn_host_soc_bca_ubus_port(dev, ports[0]);
	if (!err)
		err = bcmn_host_soc_bca_ubus_port(dev, ports[1]);
	if (err)
		return err;
	dev_info(dev, "DMA coherent with the CPUs' caches\n");
	if (dev_is_dma_coherent(dev))
		return 0;
	bcmn_host_soc_bca_assign_coherent(dev, true);
	return devm_add_action_or_reset(dev, bcmn_host_soc_bca_not_coherent,
					dev);
}

static int bcmn_host_soc_bca_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct bcmn_host_soc_bca_data *data;
	struct bcmn_host_soc_bca *host;
	struct bcmn_device *core;
	struct bcmn_bus *bus;
	struct resource *res;
	u32 chip_id, unit;
	int err, i;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;
	chip_id = data->chip_id;
	if (!chip_id) {
		err = bcmn_host_soc_bca_node_chip(dev, &chip_id, &unit);
		if (err)
			return err;
	}

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	bus = &host->bus;
	bus->dev = dev;

	/*
	 * The window is the slice's, but only ChipCommon, at its start, is
	 * mapped here: the scan maps the cores.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	if (!devm_request_mem_region(dev, res->start, resource_size(res),
				     dev_name(dev)))
		return -EBUSY;
	bus->mmio = devm_ioremap(dev, res->start, BCMN_CORE_SIZE);
	if (!bus->mmio)
		return -ENOMEM;

	err = bcmn_host_soc_bca_get_irqs(pdev, data, host);
	if (err)
		return err;

	if (!data->chip_id) {
		err = bcmn_host_soc_bca_dma_coherent(dev, data->ubus[unit]);
		if (err)
			return err;
	}

	/* The DMA engines of the slices take 32-bit addresses */
	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return dev_err_probe(dev, err, "no 32-bit DMA\n");

	if (!dev->pm_domain) {
		err = devm_pm_domain_attach_list(dev, &bcmn_host_soc_bca_pd_data,
						 &host->pd_list);
		if (err < 0)
			return dev_err_probe(dev, err,
					     "failed to attach power domains\n");
	}

	bus->hosttype = BCMN_HOSTTYPE_SOC;
	bus->ops = &bcmn_host_soc_bca_ops;
	bus->window_bp = data->window_bp;
	bus->window_phys = res->start;
	bus->window_size = resource_size(res);

	bcmn_init_bus(bus);
	if (!data->chip_id)
		bus->unit = unit;
	if (bus->chipinfo.id != chip_id) {
		dev_err(dev, "unexpected chip id 0x%04x\n", bus->chipinfo.id);
		return -ENODEV;
	}

	/* Scanned first for the interrupts of the cores */
	err = bcmn_bus_scan(bus);
	if (err) {
		bcmn_err(bus, "Failed to scan: %d\n", err);
		goto err_unregister_cores;
	}

	for (i = 0; data->irqs[i].core; i++) {
		core = bcmn_find_core_unit(bus, data->irqs[i].core,
					   data->irqs[i].unit);
		if (core)
			core->irq = host->irqs[i];
	}

	err = bcmn_bus_register(bus);
	if (err)
		goto err_unregister_cores;

	platform_set_drvdata(pdev, host);

	return 0;

err_unregister_cores:
	bcmn_unregister_cores(bus);
	return err;
}

static void bcmn_host_soc_bca_remove(struct platform_device *pdev)
{
	struct bcmn_host_soc_bca *host = platform_get_drvdata(pdev);

	bcmn_bus_unregister(&host->bus);
}

static const struct bcmn_host_soc_bca_data bcmn_host_soc_bca_bcm47622 = {
	.window_bp	= 0x84000000,
	.chip_id	= BCMN_CHIP_ID_BCM63178,
	.irqs		= {
		{ BCMN_CORE_80211, 0, .name = "d11mac" },
		{ BCMN_CORE_M2MDMA, 0, .name = "m2mdma" },
	},
};

/*
 * Both WLANs of the BCM6764 have their EROM's addresses at 0x90000000, the
 * CPU address of the 5 GHz one [T wl0 #3, wl1 #10031]. The nodes list ten
 * lines without names: CCM, D11MAC, M2MDMA, WDRST, M2MDMA1, MLC, PHY and
 * three THERM. Stock requests the lines of MLC and PHY too.
 */
static const struct bcmn_host_soc_bca_data bcmn_host_soc_bca_bcm6764 = {
	.window_bp	= 0x90000000,
	/* WIFI0 and MLO0, WIFI1 and MLO1 of the SoC's device tree */
	.ubus		= {
		{ 0x83060000, 0x83070000 },
		{ 0x83068000, 0x83078000 },
	},
	.irqs		= {
		{ BCMN_CORE_80211, 0, .index = 1 },
		{ BCMN_CORE_M2MDMA, 0, .index = 2 },
		{ BCMN_CORE_M2MDMA, 1, .index = 4 },
	},
};

static const struct of_device_id bcmn_host_soc_bca_of_match[] = {
	{
		.compatible = "brcm,bcm6755-wlan-bus-axi",
		.data = &bcmn_host_soc_bca_bcm47622,
	},
	{
		.compatible = "brcm,bcm963xx-vpcie",
		.data = &bcmn_host_soc_bca_bcm6764,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, bcmn_host_soc_bca_of_match);

static struct platform_driver bcmn_host_soc_bca_driver = {
	.driver = {
		.name = "bcma-next-host-soc-bca",
		.of_match_table = bcmn_host_soc_bca_of_match,
	},
	.probe		= bcmn_host_soc_bca_probe,
	.remove		= bcmn_host_soc_bca_remove,
};

int __init bcmn_host_soc_bca_register_driver(void)
{
	return platform_driver_register(&bcmn_host_soc_bca_driver);
}

void bcmn_host_soc_bca_unregister_driver(void)
{
	platform_driver_unregister(&bcmn_host_soc_bca_driver);
}
