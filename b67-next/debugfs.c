// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Broadcom 802.11ax wireless driver
 * The 802.11ax cores' files in debugfs, for tests of the transmission
 *
 * In b67-<wiphy>:
 * tx		Read: the state of the TX rings, the last header and descriptors
 *		and the last TX statuses; the TX statuses by their MPDUs, the
 *		rounds over mac80211's TX queues and the interrupt thread's
 *		times.
 * rx		Read: the frames received by interrupt and by PPDU.
 * irq		Read: the interrupts and what handled them since the up: the
 *		lines' hard handlers, the NAPIs and the interrupt thread.
 * ap		Read: the state of the BSS, with the shared memory words, address
 *		match entries and template it has, of a core that is up.
 * stas		Read: the stations, with their rates, the BSS colour of their HE
 *		rates, and block ack sessions.
 * restart	Write: "stall" restarts the core and has mac80211 replay its
 *		interfaces, stations and keys, as the watch does at a TX stall;
 *		"fatal" as at a microcode fatal error, without a wait for the
 *		PSMs. The file watch has the counts.
 * raw_frame	Write: an 802.11 frame in hex, without FCS, to send as it is. A
 *		management frame goes out on the VO queue, others on BE.
 * record	Write: a TX record's kind, slot and words, such as
 *		"rate 63 00000000 ..."; it is loaded now if the core is up and
 *		on a channel, else by the next up, and the up after that drops
 *		it. For slot 63 it is loaded instead of the driver's own. Word
 *		11 of a link record is not taken: what the record has there is
 *		written back. Read: the counts of the rate records and the
 *		records kept.
 * sp1		Write: the offset and length, in hex, of a part of the core's
 *		second slave port. Read: that part, in words. The stock driver
 *		reads nothing there but link records.
 * bss_color	Write: 0 or 1. With 0 the PHY has the colours of its reset,
 *		at once if the core is up, until a 1 puts back the own BSS's
 *		and the station interface's AP's (on by default). Read: which,
 *		the own colour and the PHY's word, then the AP's colour and the
 *		PHY's two words of it.
 * loop_home	Read and write: whether the TX power loop starts from the
 *		home's index at the way back from a scan's visits and at the
 *		changes after it (Y, the default), as stock's, or from that of a
 *		channel set (N).
 * napi_threaded
 *		Read and write: the NAPIs threaded (1) or in the softirq (0);
 *		written only while they are enabled.
 * rx_gro	Read and write: the frames to the stack by GRO (Y, the default)
 *		or as lists (N).
 * sr		Read: spatial reuse (OBSS-PD) with ax_sr: whether it is on, what
 *		mac80211's interfaces ask, and its shared memory words of a core
 *		that is up, read now, with the counters sr_opp_cnt and sr_tx_cnt.
 *		Write, while it is on: "OPTIONS FLAG", such as "5 0", puts 0 to 7
 *		in SHM 0x3f6 and 0 or 1 in bit 1 of host flags 2 instead of its
 *		own words, for the A/B of U-SR2, until "-" or its next change.
 *
 * With ax_ulofdma:
 * ul		Read: UL OFDMA's counters at the survey's last tick, of all and
 *		of each station: "<name> <total> <in the period> <a second>",
 *		then the knobs. Write: "<knob> <value>" sets a word of `wl
 *		umsched`'s from the next start on, "<knob> -" leaves it
 *		stock's; "mcs <0-11>" or "mcs -" the UL MCS of the users'
 *		records from the next admission on; "-" all as stock's.
 *
 * With ax_dfs, on a 5 GHz core (radar.c):
 * radar_detector
 *		Write: 1 runs the radar detector and its poll on the 5 GHz
 *		chanspec of a core that is up, as mac80211's radar_enabled
 *		does, also after a simulated radar; 0 leaves them to mac80211.
 *		Read: the detector's state and counts: polls, records, full
 *		FIFOs and the TX hold.
 * radar_fifo	Read: the newest polls and raw records of the FIFOs since the
 *		last read, which takes them: "P <poll> <ns> <tsf> <P 0x251>
 *		<P 0x252> <P 0x250> <P 0x160> <P 0x260> <us suspended>", then
 *		"R <poll> <A|B> <words>", in hex.
 * radar_poll_ms
 *		Read and write: the poll's interval, 10-1000 ms (151, stock's).
 * radar_simulate
 *		Write: 1 reports a radar on the channel to mac80211, as a
 *		detection would.
 *
 * With ax_phywatch (phy_ax_watch.c):
 * phywatch	Read: the PHY's periodic jobs: the ticks, those skipped in
 *		power save and those with HPS out of it (a scan's), the jobs
 *		that run (ax_dbg_pwjobs), the last tempsense's temperature, V
 *		and estimates and the state it read, the runs, job 4's state,
 *		window and steps, and the CRS group's high byte moves. What
 *		the jobs found: the read does not access the PHY.
 *		On the BCM6764 always there, with the jobs of be_watch
 *		(phy_be_watch.c).
 *
 * gapdump	Read, with ax_dbg_gapdump or ax_dbg_gapw only: the BF gap's
 *		reads and writes, a key and a value on each line, under a
 *		"point" line with its up (b67_bfgap_dump()).
 */

#include <linux/debugfs.h>
#include <linux/hex.h>
#include <linux/ieee80211.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <net/mac80211.h>

#include "b67.h"
#include "beacon.h"
#include "bfgap.h"
#include "main.h"
#include "rx.h"
#include "xmit.h"
#include "txrec.h"

#define B67_DFS_TEXT_MAX		8192
#define B67_DFS_WORDS_MAX		64

/* Of the second slave port */
#define B67_SP1_SIZE			0x800000
#define B67_SP1_LEN_MAX			0x400

static char *b67_dfs_text(const char __user *ubuf, size_t count)
{
	if (count > B67_DFS_TEXT_MAX)
		return ERR_PTR(-E2BIG);
	return memdup_user_nul(ubuf, count);
}

/*
 * The show of the file @name: under the wiphy lock, if @on, the call @dump, of
 * the struct b67_wl *wl of the file and its struct seq_file *s
 */
#define B67_DFS_SHOW(name, on, dump)					\
static int name##_show(struct seq_file *s, void *unused)		\
{									\
	struct b67_wl *wl = s->private;					\
									\
	wiphy_lock(wl->hw->wiphy);					\
	if (on)								\
		dump;							\
	wiphy_unlock(wl->hw->wiphy);					\
	return 0;							\
}

static int tx_show(struct seq_file *s, void *unused)
{
	struct b67_wl *wl = s->private;

	wiphy_lock(wl->hw->wiphy);
	b67_tx_dump(wl->tx, s);
	b67_pull_dump(wl, s);
	wiphy_unlock(wl->hw->wiphy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tx);

B67_DFS_SHOW(irq, true, b67_irq_dump(wl, s))
DEFINE_SHOW_ATTRIBUTE(irq);
static int rx_show(struct seq_file *s, void *unused)
{
	struct b67_wl *wl = s->private;

	wiphy_lock(wl->hw->wiphy);
	b67_rx_dump(wl->rx, s);
	b67_ul_rx_dump(wl, s);
	wiphy_unlock(wl->hw->wiphy);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(rx);
B67_DFS_SHOW(ap, wl->up, b67_ap_dump(wl, s))
DEFINE_SHOW_ATTRIBUTE(ap);
B67_DFS_SHOW(stas, true, b67_stas_dump(wl, s))
DEFINE_SHOW_ATTRIBUTE(stas);
B67_DFS_SHOW(watch, true, b67_watch_dump(wl, s))
DEFINE_SHOW_ATTRIBUTE(watch);
B67_DFS_SHOW(gapdump, true, b67_bfgap_dump(wl, s))
DEFINE_SHOW_ATTRIBUTE(gapdump);

static int b67_dfs_send(struct b67_wl *wl, const char *hex)
{
	size_t len = strlen(hex) / 2;
	struct ieee80211_hdr *hdr;
	struct sk_buff *skb;
	int err = -EINVAL;

	skb = alloc_skb(sizeof(struct b67_txhdr) + len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, sizeof(struct b67_txhdr));
	hdr = skb_put(skb, len);
	if (strlen(hex) % 2 || len < sizeof(hdr->frame_control) ||
	    hex2bin(skb->data, hex, len))
		goto out;
	skb_set_queue_mapping(skb, ieee80211_is_mgmt(hdr->frame_control) ?
				   IEEE80211_AC_VO : IEEE80211_AC_BE);

	wiphy_lock(wl->hw->wiphy);
	err = -ENETDOWN;
	if (b67_tx_enabled() && wl->up)
		err = b67_tx_frame(wl->tx, skb, wl->chanspec, NULL,
				   B67_TX_F_RAW);
	wiphy_unlock(wl->hw->wiphy);
out:
	if (err)
		kfree_skb(skb);
	return err;
}

static ssize_t raw_frame_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	char *text;
	int err;

	text = b67_dfs_text(ubuf, count);
	if (IS_ERR(text))
		return PTR_ERR(text);
	err = b67_dfs_send(file->private_data, strim(text));
	kfree(text);
	return err ? err : count;
}

static const struct file_operations raw_frame_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = raw_frame_write,
};

B67_DFS_SHOW(record, wl->txrec, b67_txrec_dump(wl->txrec, s))

static int b67_dfs_record(struct b67_wl *wl, char *text)
{
	u32 words[B67_DFS_WORDS_MAX];
	char *type, *tok;
	unsigned int n;
	u8 slot;
	int err;

	type = strsep(&text, " ");
	tok = strsep(&text, " ");
	if (!tok || kstrtou8(tok, 0, &slot))
		return -EINVAL;
	for (n = 0; (tok = strsep(&text, " ")); n++)
		if (n == ARRAY_SIZE(words) || kstrtou32(tok, 16, &words[n]))
			return -EINVAL;

	wiphy_lock(wl->hw->wiphy);
	mutex_lock(&wl->mutex);
	err = -EOPNOTSUPP;
	if (wl->txrec)
		err = b67_txrec_set(wl->txrec, type, slot, words, n);
	mutex_unlock(&wl->mutex);
	wiphy_unlock(wl->hw->wiphy);
	return err;
}

static ssize_t record_write(struct file *file, const char __user *ubuf,
			    size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	char *text;
	int err;

	text = b67_dfs_text(ubuf, count);
	if (IS_ERR(text))
		return PTR_ERR(text);
	err = b67_dfs_record(s->private, strim(text));
	kfree(text);
	return err ? err : count;
}

DEFINE_SHOW_STORE_ATTRIBUTE(record);

static int sp1_show(struct seq_file *s, void *unused)
{
	struct b67_wl *wl = s->private;
	void __iomem *io;
	unsigned int i;
	int err = -ENETDOWN;

	wiphy_lock(wl->hw->wiphy);
	if (!wl->up || !wl->dfs_sp1_len)
		goto out;
	err = -ENOMEM;
	io = ioremap(wl->core->bus->window_phys + B67_SP1_WINDOW +
		     wl->dfs_sp1, wl->dfs_sp1_len);
	if (!io)
		goto out;
	for (i = 0; i < wl->dfs_sp1_len; i += sizeof(u32)) {
		if (i % 16 == 0)
			seq_printf(s, "%s%06x:", i ? "\n" : "",
				   wl->dfs_sp1 + i);
		seq_printf(s, " %08x", readl(io + i));
	}
	seq_putc(s, '\n');
	iounmap(io);
	err = 0;
out:
	wiphy_unlock(wl->hw->wiphy);
	return err;
}

static ssize_t sp1_write(struct file *file, const char __user *ubuf,
			 size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct b67_wl *wl = s->private;
	u32 offset, len;
	char *text;
	int n;

	text = b67_dfs_text(ubuf, count);
	if (IS_ERR(text))
		return PTR_ERR(text);
	n = sscanf(text, "%x %x", &offset, &len);
	kfree(text);
	if (n != 2 || !IS_ALIGNED(offset | len, sizeof(u32)) ||
	    len > B67_SP1_LEN_MAX || offset > B67_SP1_SIZE - len)
		return -EINVAL;

	wiphy_lock(wl->hw->wiphy);
	wl->dfs_sp1 = offset;
	wl->dfs_sp1_len = len;
	wiphy_unlock(wl->hw->wiphy);
	return count;
}

DEFINE_SHOW_STORE_ATTRIBUTE(sp1);

static int bss_color_show(struct seq_file *s, void *unused)
{
	struct b67_wl *wl = s->private;

	wiphy_lock(wl->hw->wiphy);
	b67_color_dump(wl, s);
	wiphy_unlock(wl->hw->wiphy);
	return 0;
}

static ssize_t bss_color_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct b67_wl *wl = s->private;
	bool on;
	int err;

	err = kstrtobool_from_user(ubuf, count, &on);
	if (err)
		return err;
	wiphy_lock(wl->hw->wiphy);
	err = b67_color_switch(wl, on);
	wiphy_unlock(wl->hw->wiphy);
	return err ? err : count;
}

static int bss_color_open(struct inode *inode, struct file *file)
{
	return single_open(file, bss_color_show, inode->i_private);
}

static const struct file_operations bss_color_fops = {
	.owner = THIS_MODULE,
	.open = bss_color_open,
	.read = seq_read,
	.write = bss_color_write,
	.llseek = seq_lseek,
	.release = single_release,
};

B67_DFS_SHOW(sr, true, b67_sr_dump(wl, s))

static ssize_t sr_write(struct file *file, const char __user *ubuf,
			size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct b67_wl *wl = s->private;
	int options = -1, flag = 0;
	char *text;
	int err;

	text = b67_dfs_text(ubuf, count);
	if (IS_ERR(text))
		return PTR_ERR(text);
	err = strim(text)[0] != '-' &&
	      sscanf(text, "%i %i", &options, &flag) != 2 ? -EINVAL : 0;
	kfree(text);
	if (err)
		return err;
	wiphy_lock(wl->hw->wiphy);
	err = b67_sr_test(wl, options, flag);
	wiphy_unlock(wl->hw->wiphy);
	return err ? err : count;
}

static int sr_open(struct inode *inode, struct file *file)
{
	return single_open(file, sr_show, inode->i_private);
}

static const struct file_operations sr_fops = {
	.owner = THIS_MODULE,
	.open = sr_open,
	.read = seq_read,
	.write = sr_write,
	.llseek = seq_lseek,
	.release = single_release,
};

B67_DFS_SHOW(ul, true, b67_ul_file_dump(wl, s))

/* "<name> <value>", "<name> -" or "-" alone */
static ssize_t ul_write(struct file *file, const char __user *ubuf,
			size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct b67_wl *wl = s->private;
	char name[16], arg[16], more, *text;
	bool clear = false, alone;
	u16 val = 0;
	int n, err;

	text = b67_dfs_text(ubuf, count);
	if (IS_ERR(text))
		return PTR_ERR(text);
	n = sscanf(text, "%15s %15s %c", name, arg, &more);
	kfree(text);
	/* A name and a value, or "-" alone */
	alone = n == 1;
	if (n < 1 || n > 2 || !strcmp(name, "-") != alone)
		return -EINVAL;
	if (!alone) {
		clear = !strcmp(arg, "-");
		if (!clear && kstrtou16(arg, 0, &val))
			return -EINVAL;
	}
	wiphy_lock(wl->hw->wiphy);
	err = b67_ul_set(wl, name, clear, val);
	wiphy_unlock(wl->hw->wiphy);
	return err ? err : count;
}

static int ul_open(struct inode *inode, struct file *file)
{
	return single_open(file, ul_show, inode->i_private);
}

static const struct file_operations ul_fops = {
	.owner = THIS_MODULE,
	.open = ul_open,
	.read = seq_read,
	.write = ul_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int phywatch_show(struct seq_file *s, void *unused)
{
	struct b67_wl *wl = s->private;

	wl->phy->watch_dump(wl, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(phywatch);

static int radar_detector_show(struct seq_file *s, void *unused)
{
	b67_radar_dump(s->private, s);
	return 0;
}

static ssize_t radar_detector_write(struct file *file,
				    const char __user *ubuf, size_t count,
				    loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct b67_wl *wl = s->private;
	bool on;
	int err;

	err = kstrtobool_from_user(ubuf, count, &on);
	if (err)
		return err;
	err = b67_radar_force(wl, on);
	return err ? err : count;
}

static int radar_detector_open(struct inode *inode, struct file *file)
{
	return single_open(file, radar_detector_show, inode->i_private);
}

static const struct file_operations radar_detector_fops = {
	.owner = THIS_MODULE,
	.open = radar_detector_open,
	.read = seq_read,
	.write = radar_detector_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/* The text of b67_radar_text(), taken at the open */
struct b67_radar_file {
	char *text;
	size_t len;
};

static int radar_fifo_open(struct inode *inode, struct file *file)
{
	struct b67_wl *wl = inode->i_private;
	struct b67_radar_file *f;

	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->text = b67_radar_text(wl, &f->len);
	if (!f->text) {
		kfree(f);
		return -ENOMEM;
	}
	file->private_data = f;
	return nonseekable_open(inode, file);
}

static ssize_t radar_fifo_read(struct file *file, char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	struct b67_radar_file *f = file->private_data;

	return simple_read_from_buffer(ubuf, count, ppos, f->text, f->len);
}

static int radar_fifo_release(struct inode *inode, struct file *file)
{
	struct b67_radar_file *f = file->private_data;

	kvfree(f->text);
	kfree(f);
	return 0;
}

static const struct file_operations radar_fifo_fops = {
	.owner = THIS_MODULE,
	.open = radar_fifo_open,
	.read = radar_fifo_read,
	.release = radar_fifo_release,
};

static int radar_poll_ms_get(void *data, u64 *val)
{
	struct b67_wl *wl = data;

	*val = READ_ONCE(wl->radar->poll_ms);
	return 0;
}

static int radar_poll_ms_set(void *data, u64 val)
{
	struct b67_wl *wl = data;

	if (val < 10 || val > 1000)
		return -EINVAL;
	WRITE_ONCE(wl->radar->poll_ms, val);
	return 0;
}
DEFINE_DEBUGFS_ATTRIBUTE(radar_poll_ms_fops, radar_poll_ms_get,
			 radar_poll_ms_set, "%llu\n");

static ssize_t radar_simulate_write(struct file *file,
				    const char __user *ubuf, size_t count,
				    loff_t *ppos)
{
	struct b67_wl *wl = file->private_data;
	bool on;
	int err;

	err = kstrtobool_from_user(ubuf, count, &on);
	if (err)
		return err;
	if (!on)
		return count;
	err = b67_radar_simulate(wl);
	return err ? err : count;
}

static const struct file_operations radar_simulate_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = radar_simulate_write,
	.llseek = noop_llseek,
};

static ssize_t restart_write(struct file *file, const char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct b67_wl *wl = file->private_data;
	char buf[8] = {};
	int err;

	if (count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	if (sysfs_streq(buf, "stall"))
		err = b67_watch_test(wl, false);
	else if (sysfs_streq(buf, "fatal"))
		err = b67_watch_test(wl, true);
	else
		err = -EINVAL;
	return err ? err : count;
}

static const struct file_operations restart_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = restart_write,
	.llseek = noop_llseek,
};

/* The NAPIs threaded (1) or in the softirq (0), as mt76's napi_threaded */
static int napi_threaded_get(void *data, u64 *val)
{
	struct b67_wl *wl = data;

	*val = READ_ONCE(wl->napi_dev->threaded);
	return 0;
}

static int napi_threaded_set(void *data, u64 val)
{
	struct b67_wl *wl = data;

	if (val > 1)
		return -EINVAL;
	return b67_napi_threaded(wl, val);
}
DEFINE_DEBUGFS_ATTRIBUTE(napi_threaded_fops, napi_threaded_get,
			 napi_threaded_set, "%llu\n");

/*
 * A directory of its own, not one in the wiphy's: that one goes with the wiphy
 * lock held, which the handlers here take.
 */
void b67_debugfs_add(struct b67_wl *wl)
{
	char name[32];

	snprintf(name, sizeof(name), "b67-%s", wiphy_name(wl->hw->wiphy));
	wl->dfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("tx", 0400, wl->dfs, wl, &tx_fops);
	debugfs_create_file("rx", 0400, wl->dfs, wl, &rx_fops);
	debugfs_create_file("irq", 0400, wl->dfs, wl, &irq_fops);
	debugfs_create_file("ap", 0400, wl->dfs, wl, &ap_fops);
	debugfs_create_file("stas", 0400, wl->dfs, wl, &stas_fops);
	debugfs_create_file("watch", 0400, wl->dfs, wl, &watch_fops);
	debugfs_create_file("restart", 0200, wl->dfs, wl, &restart_fops);
	debugfs_create_file("raw_frame", 0200, wl->dfs, wl, &raw_frame_fops);
	debugfs_create_file("record", 0600, wl->dfs, wl, &record_fops);
	if (b67_cap(wl, B67_CAP_SP1))
		debugfs_create_file("sp1", 0600, wl->dfs, wl, &sp1_fops);
	debugfs_create_file("bss_color", 0600, wl->dfs, wl, &bss_color_fops);
	if (b67_cap(wl, B67_CAP_SR))
		debugfs_create_file("sr", 0600, wl->dfs, wl, &sr_fops);
	if (!wl->chip->be)
		debugfs_create_bool("loop_home", 0600, wl->dfs,
				    &wl->ax.power_home_on);
	debugfs_create_file_unsafe("napi_threaded", 0600, wl->dfs, wl,
				   &napi_threaded_fops);
	/* The frames to the stack by GRO (1) or as lists (0) */
	debugfs_create_bool("rx_gro", 0600, wl->dfs, &wl->rx_gro);
	if (b67_ulofdma(wl))
		debugfs_create_file("ul", 0600, wl->dfs, wl, &ul_fops);
	if (wl->phywatch || wl->phy_be)
		debugfs_create_file("phywatch", 0400, wl->dfs, wl,
				    &phywatch_fops);
	if (wl->bfgap)
		debugfs_create_file("gapdump", 0400, wl->dfs, wl,
				    &gapdump_fops);
	if (!wl->radar)
		return;
	debugfs_create_file("radar_detector", 0600, wl->dfs, wl,
			    &radar_detector_fops);
	debugfs_create_file("radar_fifo", 0400, wl->dfs, wl,
			    &radar_fifo_fops);
	debugfs_create_file_unsafe("radar_poll_ms", 0600, wl->dfs, wl,
				   &radar_poll_ms_fops);
	debugfs_create_file("radar_simulate", 0200, wl->dfs, wl,
			    &radar_simulate_fops);
}

void b67_debugfs_remove(struct b67_wl *wl)
{
	debugfs_remove_recursive(wl->dfs);
}
