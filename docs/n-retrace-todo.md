# N-PHY retrace: what is left

The gate is `test/phy_n/gates.sh --min-block 8 --gap-tol 2`, against the
RT-AC56U's cold captures (BCM43217, N-PHY rev 17, radio 2057 rev 14,
external PA and LNA; wl 7.14.164.18 under DD-WRT r66477); the scores are in
[`test/phy_n/README.md`](../test/phy_n/README.md). Operation numbers here
are from `cold-2g6-20`.

## Changed, to confirm

- A-MPDU members at least 4 us apart (`b43_ampdu_tx_density()`), from
  reverbd's A/B of wl and b43-next on the virtual 43217 only (#54). To
  confirm: a two-stream client's HT40 upload on the RT-AC56U, and wl's null
  delimiters in a capture of its TX headers at other rates and lengths.

## Open

- Inside the RX I/Q calibration (#25240-#26214): b43 writes table 27 at
  0x14a where wl does other things.
- Inside the TX I/Q-LO calibration's phases.
- The small blocks of `up` b43 does not write: the CRS registers from
  `STRA_2U` 0x1df on (#953), the 20 MHz TX filter coefficients
  `TXF_20CO_*` 0x186-0x196 (#3295, b43 writes 0x2c6 only), table 7 from
  0x152 (#3445), and an RX gain block, 0x0c75 = 1 then 0x021/0x2a8 polled
  and gain tables 0-3, 7 and 8 (#3547, 313 ops).
- `ssid` and `bss-up`, what wl does when the BSS starts: b43 runs none of
  it on the N-PHY, and the gate does not score them.
- 40 MHz: the gate runs at 20 MHz only.
- The radio registers: b43 reaches the radio through 0x3f6/0x3fa; wl, on
  core rev 30, through 0x3d8/0x3da (`B43_MMIO_RADIO24_*`).

## The BCM43228 at 5 GHz

N-PHY rev 16 with radio 2057 rev 9, internal PA: wl 6.30.223.248 (ucode
832.122) on an HP card (subsystem 103c:182c, board type 0x182c) in an x86
desktop, `bcm43228-rev0/hp-182c/traces/mmio-attach/attach.txt.gz` in
b43-next-traces; operation numbers here are from its mmio2ops output. The
capture has no marks, and it is not cold: wl read ucode 986.137's revision
from SHM before its upload. It holds scans of channels 1-13, 36-64, 100-140
and 149-165 at 20 MHz, and associations at 40 MHz on the centres 38, 46 and
151.

A band change, and a change of width, runs a band init (the 5 GHz one at
#56925-#63299, the 2.4 GHz one at #91172-#98364, a 40 MHz one from
#168428), and a channel change in the same band runs only the channel
switch (#63300-#64299 is 36 to 40). The `switch` flow of the harness matches
the start of every switch of the capture (radio table, BW registers, BPHY
reset, classifier, iPA bias); the `full` flow against the three band inits
leaves the differences below, by the last value written (the harness serves the window's reads, and the full init's RCAL
and RCCAL polls run past it).

Captures needed: a cold one per band, marked as the hitchhiker's guide
says, with 40 MHz on other centres (54, 62, 102-142, 159).

*Changed, to confirm* on the board:

- The radio 2057 rev 9 table has every channel of the scans and the three
  40 MHz centres; b43 offers those channels and pairs only
  (`b43_restrict_5ghz()`), and HT on 5 GHz as on 2.4.
- At 40 MHz, `PAD_BIAS_FILTER_BWS` 0x4c on both cores (0x3c at 20).
- The iPA's bias on every 5 GHz tune, in wl's order: below channel 100
  both cores' `IPA5G_IMAIN` then both `IPA5G_CASCONV` at 0x14, from 100 on
  core by core at 0x12.
- Spur avoidance on channel 128 at 20 MHz and on the centre 151 at 40, off
  everywhere else wl tuned; the PLL is programmed only when the mode
  changes, as wl does.
- The band init's tail at 5 GHz, as `b43_nphy_channel_setup_2057_rev9()`:
  0x09f, `NONPAYDECODETIMEOUTLEN`, `TISRC_TLEN` at 40 MHz, `TIMEOUTEN`,
  0x30b, the XTAL sizes (radio 0x00e, 0x00f, 0x030, 0x0ce, on both bands),
  0x323 and the noise variances (the second set at 5 GHz, at both widths);
  table 16 at 0x33/0x35.
- The gain control at 5 GHz (`b43_nphy_gain_ctl_workarounds_2057_rev9_5g()`),
  the auxiliary ADC's VMID and gain at 5 GHz, the 5 GHz TX gain table (the
  harness lacked the SROM's 5 GHz values) and the RF power offsets at 5 GHz.

Open:

- The per-rate power table (tables 26/27 at 0x040-0x093): wl's values change
  with the channel and its locale's limits, which the capture does not
  give.
- After the band inits these still differ: the TX power control (0x1e7,
  0x1e9/0x1ea, 0x222, 0x297/0x298, 0x29b/0x29c, table 7 at 0x163-0x169),
  the RSSI calibration's results (0x1a4-0x1b7, radio 0x0b4/0x139), 0x0e7
  and 0x0ec, 0x274/0x277 (wl 0xa580, b43 none), 0x2ff, 0x342/0x343 and table
  9 at 0x010-0x038; at 40 MHz also 0x08f, 0x091/0x092, 0x0a5, radio
  0x17a/0x17b and 0x19a/0x19b, and table 17 (zero in wl, b43's calibration
  tone); at 2.4 GHz 0x340/0x341, 0x343 and table 7 at 0x090.
- wl writes table 30 at 0x002 (0x44444444) on every switch; b43 does not.
- At a spur channel wl sets `BBCFG_RSTRX` twice; b43 once.
- wl 6.30.223.248 differs from the BCM43227's wl that b43's 2.4 GHz code
  follows: it writes the band init's tail at band inits only (b43 on every
  switch), never 0x324, on every 2.4 GHz switch table 16 at 0x12-0x15 and
  0x32-0x35 by read-modify-write (0x020c0257 and 0x020c0277 at 0x32 and
  0x34 after the band init, 0x020c020c in b43), and the strength filters in
  another order.
- On b43-tools' virtual chip (Revèrbd's `hp-182c` board) b43-next probes the
  chip, reads its SROM and starts hostapd on channel 36 at 40 MHz. The MAC
  suspends its ucode left unanswered waited on the N-PHY's RX I/Q estimate,
  which the chip models now. A station (`boardd.py --station`, MCS 7 at
  40 MHz) authenticates, associates and uploads 20 A-MPDUs, 324 frames,
  when the chip's FRAMELEN counts every byte (`--framelen-short 0`); with
  b43-tools' default for corerev 30, 2 bytes never counted, hostapd drops
  its authentication ("too short payload").

## wl's calibration at `up`, as measured

The same steps as brcmsmac's `wlc_phy_cal_perical_nphy_run()` (open source,
an older wl), on `cold-2g6-20`:

| wl | step |
|---|---|
| #10686-#10695 | the original power index from `C1/C2_TXPCTL_STAT` 0x1ed/0x1ee, the original TX gain from table 7 at 0x110 (0x101a on both cores) |
| #10873 | TX power control off (0x1e7 0xe019 -> 0x0019) |
| #10873-#13659 | **the TX gain pre-calibration** (`b43_nphy_precal_txgain_2057_rev14_epa()`) |
| #13660-#13841 | the power index read again, the TX power control |
| #13842-... | the TX I/Q-LO calibration at the gain the pre-calibration found: table 7 at 0x110 = 0x10fa on both cores (#13877) |
| ...-#31821 | the RX I/Q calibration and the save |

**The pre-calibration** is not brcmsmac's: for rev >= 7 brcmsmac sets a
fixed index, and its `wlc_phy_cal_txgainctrl_nphy()` estimates the power
from 0x1e9 and the TX power tables, which wl does not read here. wl 7.14,
in five rounds of one tone each (table 17, 160 samples):

1. the TSSI path set up as for the idle TSSI (radio 0x175-0x17c and
   0x195-0x19c, the RSSI select), the tone, one `RSSI1`/`RSSI2` read;
2. then per core, two rounds: the baseband multiplier of table 15 at 87
   (and 95) set to that core's byte only (0x4000 for core 1, 0x0040 for
   core 2, from 0x4040), the TX gain forced through `RFCTL_TXG1`/`TXG2`
   (0x07c/0x07f, enabled by bit 12 of 0x0e7/0x0ec), the tone, ten
   `RSSI1`/`RSSI2` reads.

The forced gains are a two-step search on the PAD field (rev 7 layout: txgm
14:12, pga 11:8, pad 7:3, ipa 2:0), the same on both cores:

| capture | first round | second round | result (table 7, 0x110) |
|---|---|---|---|
| 20 MHz, ch 1, 6, 11 and the hot sweep | 0x10c2 (pad 24) | 0x10fa (pad 31) | 0x10fa |
| 40 MHz, 6l | 0x109a (pad 19) | 0x10c2 (pad 24) | 0x10c2 |

**The rule**, fitted on all twelve cold runs and the 25 + 28 cycles of the hot
sweeps (`rounds.py`-style extraction: each round's forced gain, the core whose
multiplier is on, and the mean of its ten RSSI reads, 6-bit signed):

- idle: one read per core with no tone gain forced (-23/-24 at 20 MHz,
  -24/-25 at 40 MHz);
- delta = mean TSSI at the forced gain - that core's idle TSSI;
- first round per core: pad 24. If delta >= 20, the second round tries
  pad 19, otherwise pad 31 (every case, including the 40 MHz cycles where
  core 2 measured -5.0 against an idle -24, delta 19, and went up, and -5.0
  against -25, delta 20, and went down);
- the result, written to table 7 at 0x110 for both cores before the TX
  I/Q-LO calibration, is the pad whose delta is closest to 20: 31 at 20 MHz
  (deltas 14/20 and 13/19), 24 at 40 MHz (22/16, and on 1l core 2 19/26).
  The two cores' picks agree in every capture, so what wl does when they
  differ is not observable here.

| capture | core 1: pad 24 / second | core 2: pad 24 / second | result |
|---|---|---|---|
| cold-2g6-20 | 14 / 31: 20 | 13 / 31: 19 | pad 31 (0x10fa) |
| cold-2g6l-40 | 22 / 19: 16 | 20 / 19: 14 | pad 24 (0x10c2) |
| cold-2g1l-40 | 21 / 19: 15 | 19 / 31: 26 | pad 24 (0x10c2) |
