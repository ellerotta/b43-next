# test/phy_n — the N-PHY against wl's bus

Compiles `phy_n.c`, `tables_nphy.c`, `radio_2055.c`, `radio_2056.c`,
`radio_2057.c`, `phy_common.c` and `ppr.c` as they are, against the kernel
headers (as `../integration` does), puts a BCM43217 (chip rev 0, core rev 30,
N-PHY rev 17, radio 2057 rev 14) on a bus that turns their MMIO and agent
accesses into the ops `mmio2ops.py` prints, serves every read from the
capture and compares the two streams. It is `../phy_ht` for the N-PHY; the
captures are the RT-AC56U's under `$TRACES/bcm43217-rev0/rt-ac56u`.

```sh
make K=... KG=...        # the kernel headers, see ../integration/README.md
./gates.sh --min-block 8 --gap-tol 2   # PHY init to `wl up`, scored
./n-trace FLOW OPS FIRST LAST [-v | -o TRACE]
./regions.py OPS TRACE FIRST:LAST      # where the two streams part, largest first
make N_FN=1 && N_FN=1 ./n-trace full OPS FIRST LAST -o TRACE
./fnmap.py OPS TRACE FIRST:LAST        # each b43 call and the wl ops it matches
```

`gates.sh` needs `$TRACE_TOOLS` for `tracelib`; `GATE_TMP=DIR` keeps the
window's ops and b43's trace for `regions.py`.

## From the PHY init through up

The window runs from wl's first PHY operation after the `up` mark to the
`ssid` mark. b43 runs, on the capture's channel at 20 MHz (flow `full`), the
PHY calls of its core in its order: the analog switch of
`b43_wireless_core_reset()` and of `b43_phy_bringup()`, `b43_phy_init()`,
and the TX power check of mac80211's first config. `../unit/cmp_skip.py
--bus --rmw` scores the two streams; the line to quote is `raw`, with its
two parameters. The captures are MMIO, without the read-modify-writes of the
accessors: `--rmw` takes a read followed by a write of the same PHY or radio
register as one, on both sides, as the AC captures carry them. The second row compares the PHY's and radio's operations only:
the core's MMIO, shared memory and wrapper accesses are outside a harness
that compiles no core, and its calls into the core are counted on stderr.

On 2026-11-13, `--min-block 8 --gap-tol 2`:

| capture | PHY+radio, 30 dBm | PHY+radio, `N_MAXPWR=20` |
|---|---|---|
| cold-2g1-20 | 22806/27646 = 82.49% | 21485/28967 = 74.17% |
| cold-2g6-20 | 22808/27646 = 82.50% | 21487/28967 = 74.18% |
| cold-2g11-20 | 22811/27651 = 82.50% | 21490/28972 = 74.18% |

At 30 dBm the adjusted power table b43 writes (tables 26/27 at 64-147)
is wl's, and wl rewrites the same table many times, in steps b43 does not
have yet: with equal contents the alignment pairs b43's writes with one
or another of wl's, so the scores at 30 dBm move from capture to capture
for that reason alone. At 20 dBm the table is all zeros, the operations
are otherwise the same, and the scores are steadier.

What is left is mapped in `../../docs/n-retrace-todo.md`.

Every run prints, on stderr:

- **reads past the window**: 60 on every capture, all of them reads b43
  makes and wl does not, in this window: table 15 at 0x50-0x57, which
  b43_nphy_tx_power_ctrl() reads again each time it turns the control on,
  between the TX I/Q-LO phases and after the calibration (wl reads them
  once, before it); ChipCommon `chipcontrol` (0x028,
  b43 sets bit 6 on a board with an external LNA; wl never accesses it),
  PHY 0x009, 0x0c01 and 0x0c0a, MMIO 0x492, and one radio 0x35e read more
  than wl's. They are served from b43's own writes, or 0.
- **radio accesses through 0x3f6/0x3fa**: b43's N-PHY reaches the radio
  through the registers of core revs before 24; wl, on this core rev 30,
  through 0x3d8/0x3da. The harness prints both as `RAD.*`, so the stream
  compares the radio registers; the count says how many go the other way.
- **b43 messages**: none. Before the 2.4 GHz EPA TX gain table of radio
  2057 rev 14, "No 2GHz EPA gain table available for this device", twice.

## How the harness differs from ../phy_ht

- **Table reads are served per cell.** PHY 0x072 selects the table and the
  offset, 0x074 is a 32-bit cell's high half and 0x073 its low half, and
  the offset advances on each 0x073 access. A read of 0x073 or 0x074 is
  served from wl's reads of the same (table, offset, half), not from wl's
  reads of the register in wl's order: b43 reads its tables in another
  order, and a per-register queue gave it other cells' values (on these
  captures 1022 table writes with a wrong value, that were wl's zeros of
  table 15's I/Q and LO results copied into tables 26/27 at 320 and 448).
  On ../phy_ht's captures the per-cell oracle gives the same scores and
  `check.sh` results as the per-register one.
- **ChipCommon is on the bus**, for `bcmn_cc_set32()` of the N-PHY init:
  its accesses are `CC.RD`/`CC.WR` ops, served by `CC` key.
- **The nvram** is the CFE's `0:name=value` as well as `pci/1/1/name`.

## Flows

- `full`: above.
- `bw40`: `full` at 20 MHz, then what `b43_op_config()` does on a switch to
  40 MHz: `b43_switch_bandwidth()` (its EDCRS is the core's, a call on
  stderr), the retune and `channel_calibrate`, on `N_CHANNEL2` (default
  `N_CHANNEL`) with `N_SB`. Reads past the window come from b43's own
  writes, which its calibrations do not survive: give it the `up` window of
  `cold-2g6-20` followed by that of `cold-2g6l-40`, renumbered, as one OPS.
- `noise`: a link quality round of the core over the noise samples of the
  window, as `b43_calculate_link_quality()` starts it: the PHY's
  `noise_sample_done()` once per sample, until the round has its eight or
  `N_NOISE_TURNS` (12) have run. `b43_shm_read32()` is served as wl reads
  the cell, two 16-bit `OBJ.RD`; the request of the next sample is a core
  call. The result goes to stderr. `gates.sh` runs it from `bss-up` to
  `done`, where wl samples once a second, and checks that its reads are
  wl's; on 2026-11-17 they are on all six captures, at -83 to -88 dBm.
- `N_PERICAL=0` (any flow) overrides `nphy->perical`, which
  `b43_nphy_op_prepare_structs()` sets to 2: with 2, `b43_phy_initn()` runs
  neither the TX I/Q-LO nor the RX I/Q calibration. An experiment, not
  b43's flow; see the todo.

## The calibration statistics

`N_CALSTAT=1` keeps the driver's calibration statistics (the `cal/` debugfs
directory of a `B43_NEXT_CALSTAT=y` build) with `calstat.c` as the driver
does, and prints them on stderr at the end of the flow, a slot a line in the
order they were reported, without sequence number, run and channel. The
readback entries read in peek mode, from the mirror of the driver's writes,
and change neither the stream nor the reads served. `wlref.py OPS
FIRST:LAST` prints wl's values in the window for the readback entries it
can rebuild and the TX gain pre-calibration's decisions, so the two diff
line by line:

```sh
N_CALSTAT=1 N_HWPCTL=1 ./n-trace full OPS FIRST LAST -o /tmp/t 2> /tmp/b43.rep
./wlref.py OPS FIRST:LAST > /tmp/wl.rep
grep -E 'cal=txgain entry=(idle|delta|best|gain) |entry=(state|comp|cache|pctl|adj|chipctl) stage=readback' /tmp/b43.rep |
	grep -v '^cal=txgain entry=state' | diff - /tmp/wl.rep
```

In the harness b43's calibration results are computed from wl's own
measurement reads, so a difference is in the computation, not in the
hardware. Three keys are not b43's in the harness:

- the power control status registers (0x1ed/0x1ee) are read-only, and the
  harness has no value for them;
- the RSSI calibration's radio values come from read-backs of the radio,
  which the harness serves from wl's reads: b43's writes to 0x0b4/0x139
  are wl's (0x4a/0x4b) though the statistics print others;
- `TXPCTL_CMD`: b43 enables the control (0xe019), then reads the register
  back for its "recover state" step, and gets wl's read there, so the
  mirror ends at 0.

## A channel switch on another board

Flow `switch` runs only the PHY's `switch_channel`, as mac80211's config
does on a PHY already up. On the HP BCM43228's mmiotrace (N-PHY rev 16,
radio 2057 rev 9; `N_CHIP=43228 N_PHYREV=16 N_RADIOREV=9`, the nvram that
`../sprom/decode_r8` makes of its SROM), against wl's scan step from
channel 36 to 40, from wl's write of the channel to SHM 0x00a0 to the next
one, on 2026-12-19:

| window | PHY+radio |
|---|---|
| 5 GHz, 36 to 40 | 82/741 = 11.07% `[block>=8 tol=2]` |

b43's operations start as wl's, in its order; the 20 with another value
are the band init's tail, which b43 writes on every switch and wl at band
inits only. The 606 operations wl has more are its TX power control on the
new channel, which b43 runs from `channel_calibrate` and the power check,
outside this flow.

## Environment

`N_NVRAM` (the board's nvram file), `N_CHANNEL` (default 6; above 14 a
5 GHz channel), `N_CHIP`, `N_PHYREV`, `N_RADIOREV` (default the BCM43217's
43217, 17 and 14),
`N_PERICAL`, `N_MAXPWR` (the channel's regulatory limit, 30 dBm), `N_HWPCTL`
(the hwpctl module parameter), `N_NOISE_TURNS` (flow `noise`), `N_CALSTAT=1`
(above), `N_DEBUG=1` (each
read past the window on stderr), `N_FN=1`
(function markers, `----FN:name----` and `----/FN:name----`, in the trace;
the binary must be built with `make N_FN=1`, which instruments the
functions of `phy_n.c` but not the register accessors; `cmp_skip.py` skips
the markers, so the score is the same).
