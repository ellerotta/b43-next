# SPDX-License-Identifier: GPL-2.0
#
# The sources of b67-next/, the driver of the 802.11ax cores of Broadcom's BCA
# SoCs, the ax family of Kbuild.

b67n-src	:= main.c ofdma_dl.c ofdma_ul.c beacon.c sr.c xmit.c rx.c \
		   txrec.c rc.c plcp.c m2m.c debugfs.c phy_common.c phy_ax.c \
		   phy_ax_cal.c radio_20704.c tables_phy_ax.c \
		   tables_phy_ax_cal.c qmath.c radar.c phy_ax_watch.c \
		   bfgap.c twt.c be_mac.c be_mu.c be_hwa.c phy_be.c \
		   tables_phy_be.c phy_be_watch.c phy_be_power.c \
		   phy_be_cal.c phy_be_rxcal.c phy_be_papd.c
