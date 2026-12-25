# Provenance

What this tree adds to Linux 6.18's b43, bcma and ssb (the AC-PHY port,
the LCN40-PHY, the LP-, LCN-, N- and HT-PHY retraces, b67) is derived from
what Broadcom's drivers do on the hardware: the accesses `wl`, and `dhd` with
its firmware on the BCA boards, make to the chip, captured on real boards
and on b43-tools' simulated one, and the tables and ucode read out of the
`wl` objects. The captures and the tools that took and decode them are
public. The BCM43602 format and symbol references are listed below. The
BCM6764 is an exception in two ways, its captures and its sources: see
[its section](#bcm6764-core-revs-139-and-140).

## BCM43602 (core rev 49)

The reference is Broadcom's 43602 tree at
[afeng11/43602, ccf6c7adde7f218242dcb312d6a0f09247e2a221](https://github.com/afeng11/43602/tree/ccf6c7adde7f218242dcb312d6a0f09247e2a221/43602/src).
Paths below are relative to `43602/src`.

- `include/bcmsrom_fmt.h` and `include/bcmsrom_tbl.h` give word offsets,
  masks and field order. Rev 12 has 512 words. Paths start at 256, 328
  and 400. Words 81–83 hold agbg0–2 and aga0–2, high byte first.
  Path words 6 and 7 hold maxp5gb0a through maxp5gb3a, low byte first.
  Word 0 holds maxp2ga and maxp5gb4a. The extractor keeps b4 separate.
  It reads the 20 MHz PA table and the first and last 80 MHz groups.
  The 5gm and 5gh RX entries are commented out in the vendor table.
- `shared/bcmsrom.c` handles `SRFL_ETHADDR` high byte first in words
  72–74. The synthetic vector (`make -C test/sprom check-r12`) checks
  this order. The [public MacBook capture](https://github.com/aleferri/b43-next-traces/tree/main/bcm43602-rev1/macbook-pro-2015#redaction)
  zeros those words, so matching the card's address remains unverified.
- `wl/sys/d11ucode.h` and `wl/sys/d11ucode_ge40.c` name
  `d11ucode49`, `d11ac9initvals49` and `d11ac9bsinitvals49`.
  The driver drops the `d11` prefix and appends `.fw` for its requests.
  These names establish neither availability nor successful loading.

## BCM6764 (core revs 139 and 140)

b67's support for the BCM6764 comes from the stock driver of a Cudy WR3600E,
`wl.ko` and `hnd.ko` 17.10.369.61. What it is built on:

1. Nine captures of the driver's register accesses on that router, listed in
   [`docs/bcm6764.md`](docs/bcm6764.md#the-captures). **They are not
   published**, because they hold the firmware uploads. The decoder, the
   simulator and the generator of the PHY tables are not published either.
2. The memory of the running stock driver: descriptors, headers, station
   records and status rings, and what its own `dump` command prints.
3. Data of `wl.ko`: the firmware images, the initvals, and the tables of
   register and shared memory offsets.
4. `wl.ko` run in an emulator. For two PHY inits it ran against the capture,
   which gives the masks of the register updates. For the other 54 it ran on
   a model of the registers. `b67-next/tables_phy_be.c` is generated from
   these runs. For `txrec.c` its functions that make the rate and link records
   ran on a copy of the router's memory, with one input changed at a time: the
   802.11be rates and stations, of which there is no capture, are from there.
5. Names of registers and structures from the headers of the Broadcom driver
   in [asuswrt-merlin.ng](https://github.com/RMerl/asuswrt-merlin.ng)
   (`release/src-rt-5.04behnd.4916`), for the names only.
6. The code of `wl.ko`, disassembled.

The last one departs from the method of this repository, where the stock
driver's code is not a source for what the driver does
([the guide](docs/hitchhikers-guide.md#sources-and-scope-of-the-comparison)).
**This is the one list of what was read from it.** In the source each place
says "stock's code" or "the stock driver's code". Where the comment names
nothing else, the code of `wl.ko` is the only evidence.

| file in `b67-next/` | read from the stock driver's code |
|---|---|
| `phy_be.c` | the colour of a station's access point in the PHY; the order and the masks of the radio's and the ADCs' calibrations, their waits and fallback values, the range of the resistor's code, the formula of the RC constant; the RF sequencer's and the carrier search's steps; which memory has the power by rate, and what the power's words are at levels that no capture has |
| `phy_be_power.c` | the formula of the detector's tables and its rounding; its results equal the captured tables. Which nibble of the NVM's `*po` records is which rate's: I changed one after the other in a run of the code on a model and saw which cells moved |
| `phy_be_watch.c` | the thresholds by the noise, the temperature's scale, the steps and limits under interference, how often the noise is measured in a scan |
| `be_mac.c` | the clock of the MAC and the formula of the TSF's fraction, the pauses of the PHY's reset, when a running processor is reset first, one bit that is set in any mode, the wait for the CM7, the name of one interrupt |
| `be_hwa.c` | that the MLC core is used with multi-link alone, the masks of the status engines' control, their idle bits, the marks of a missing PHY status |
| `main.c` | the interframe space at 40 MHz, the CM7 suspended around a channel change, that 16 BSSes fit, the group key of each in its link record, the group key of a station's access point in the default key words; which stations may be users of DL OFDMA, and that the host finds the rate of UL OFDMA |
| `be_mu.c` | the streams of the NDPs, the chanspec of the UL scheduler with each channel |
| `rc.c` | which stations and rates may be beamformed |
| `plcp.c`, `plcp.h` | the rate of a received 802.11be PPDU: the places of its fields and its types |
| `txrec.c`, `txrec.h` | the fields of the rate and link records, the station's capabilities in them, the count of the copies, the slots of the BSSes' link records, the word of the soundings and of the users of OFDMA in the link record, and when its bit 20 counts |
| `xmit.c`, `xmit.h` | fields of the TX status and the TX header, when a frame counts as received, the AQM index, the reset of a queue, the fields of the descriptors of UL OFDMA |
| `beacon.c` | the wait for the hand-over of the templates, no group bits in shared memory, the address of the BSSes after the first, that a station has the first one's |

From the PSM's microcode, which `wl.ko` carries, I have read what it does
with several BSSes: which beacons it sends at a TBTT and which addresses it
takes for its own, the order of the group frames after them, the transmitter
address of its control frames, and when it sounds a station by itself. Of a
station interface I have read what the rows of the address match table mean,
when the TSF follows a beacon, which frames reach the host, where the key of a
received frame is looked for, and that the power management bit of each frame
is the register's. The comments say "the microcode's code" or "its code".

From the CM7's program, which `wl.ko` carries too, I have read how it picks
the users of DL OFDMA, by which bits of a TX header and a link record it does,
and what it takes from a descriptor of UL OFDMA. There "its code" and "the
CM7's code" stand for that.

Many of these are also seen in a capture or in the driver's memory, which
the comment then names. The writes to the PHY DSP's data memory are in no
capture: they come from the emulator alone.

## Captures

[aleferri/b43-next-traces](https://github.com/aleferri/b43-next-traces),
one directory per chip and board (`bcmNNNN-revN/<board>/`): the board's
SROM, NVRAM or OTP, `wl revinfo`, and the captures under `traces/`. Each
set's README or log names the driver, the tool with its version and the
command lines.

| sets | what | taken with |
|---|---|---|
| `mmio-*` | `wl`'s BAR0 accesses | `wl-mmio-trap` on the routers, the kernel's mmiotrace on x86 |
| `vfio-attach` | `wl` in a QEMU guest on the card passed through | QEMU's VFIO trace events |
| `vfio-<phase>-redacted-ops` (`bcm43602-rev1/macbook-pro-2015`) | the stock macOS driver of the MacBook Pro (Early 2015) in a QEMU Recovery guest, the BCM43602 passed through; four cells of channel and width, six phases each | QEMU's VFIO trace events, decoded by `b43trace mmio2ops --format qemu-vfio` |
| `cold-*`, `hot-*`, `sta-*`, `txrx-*` | `wl` at its hardware accessors | `wl-diag`, `wl-capture-scripts` |
| `efw-*`, `bpdump` | the BCM43664's firmware and backplane | trace-tools' `efw-*` |
| `read-perturbation` | which of `wl`'s writes follow which read | b43-tools' `pmap` |
| `ucode784-rx-5g36`, `hardware-ccmp`, ... | the d11 core's registers around each frame | b43-tools' `capture/` on b43-next |

The AC-PHY port's earlier captures are in b43-ac-wip's `router-data/`, which
the source's `[capture-ref: …]` comments name.

## Tools

- [aleferri/b43-next-trace-tools](https://github.com/aleferri/b43-next-trace-tools):
  what runs on the device (`device/`: `wl-diag`, `wl-mmio-trap`,
  `mmiotrace.sh`, `wl-cc-dump`, the capture scripts; `src/efw-*` for the
  BCA firmware), and the `b43trace` package that decodes the captures
  (`mmio2ops`, `decode-wl-diag`, `decode-wl-mmio`, `ops-fold`,
  `fw-from-capture`), analyses them against the driver and extracts ucode
  and tables from the `wl` objects.
- [aleferri/b43-tools](https://github.com/aleferri/b43-tools/tree/vchip),
  branch `vchip`: QEMU's `bcm-board` (`qemu/`) and `interpreter/boardd.py`,
  which run `wl` on a capture's replay or on the virtual chip
  (`interpreter/vchipd.py`); `pmap/`, the perturbation maps; `capture/`, the
  register timelines of the real chip; the firmware assembler,
  disassembler and fwcutter.

The tests run against the three repositories: `test/README.md` says where
they are looked for (`TRACES`, `TRACE_TOOLS`, `B43_TOOLS`), and
`test/linked.sh` fetches the parts a suite reads.
