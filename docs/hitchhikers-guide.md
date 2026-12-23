# A Hitchhiker’s Guide to Reverse Engineering

*The b43-next Way*

## Abstract

One problem in reverse engineering a Wi-Fi chip is determining how the
driver or firmware chooses the values it writes to the radio. A value
seen in a trace may be fixed for a chip revision, come from the board's
configuration or depend on a measurement taken during calibration.
Several of these explanations can fit a single trace.

In a clean-room implementation, the team studying the proprietary
driver (the *dirty room*) documents its findings for the team writing
the new driver. A condition specific to a board or channel can be
missed when preparing the specification or translating it into code.

b43-next works from what the stock driver does on the hardware. This
guide describes the workflow we use for Broadcom Wi-Fi chips. We record
accesses on a physical board, replay the run in QEMU and vary individual
hardware replies to identify which inputs affect each write. We then
compare b43-next with the stock driver on the same inputs and test the
implementation on the board.

## What you are looking at

A Broadcom Wi-Fi chip is several blocks behind one bus. The host driver
talks to the wireless MAC core, which Broadcom calls D11. Inside that
core a small processor, the PSM, runs microcode (ucode) that handles
whatever has to happen within microseconds: acknowledging a frame,
sending a beacon on time, retrying a transmission. The baseband
processor, the PHY, turns frames into samples and samples into frames.
The radio converts those samples to and from the signal on the antenna.
The host reaches the PHY and the radio only through registers of the
D11 core.

Each board also carries a small store of board data (SROM, OTP or
NVRAM, depending on the device). It describes what surrounds the chip:
the antennas, the amplifiers, the power limits and a number of
calibration constants.

Broadcom ships two closed drivers. `wl` runs on the host and writes the
chip's registers itself. `dhd` is used with chips that run their own
firmware on an ARM core: the firmware writes the registers, and the
host exchanges only commands and frames with it. Linux's open driver
for the older chips is b43, written from specifications of an early wl.
b43-next continues from b43, and b67-next is the companion driver for
the 802.11ax cores.

Bringing a chip up means writing several thousand registers in the
right order with the right values. Some values are constants, some come
from the board data and some are computed from measurements the chip
takes of itself, which is what a calibration is. The work described
here is finding out which is which, and making b43-next write what the
stock driver writes on the same board.

The work is spread over four repositories: the driver, the captures,
the tracers with their decoders, and the emulation tools. The
[links](#links) list them, and the [glossary](#glossary) explains the
terms used below.

## How to use this guide

The specifications used to develop b43 describe an earlier version of
wl than the one on your board. To check the code b43-next inherited
from b43, start with a capture of the stock driver on your board and
record the driver's version.

Where you capture depends on which processor accesses D11. With wl it
is the host, so you trace the host driver. With dhd it is the firmware
on the chip, so you trace the firmware. The capture then feeds two
pieces of emulation. The virtual board answers the driver's reads from
the capture. The virtual chip goes further: it runs the D11 ucode and
models the hardware the ucode uses.

```mermaid
flowchart TD
    A["Stock driver on the board"] -->|Capture| B["Recorded reads and writes"]
    B --> C["QEMU board and virtual chip"]
    C -->|Vary one input| D["pmap"]
    B --> E["Compare b43-next with the stock driver"]
    D -->|Test a rule| E
    E --> F["Check on a physical board"]
    F -->|Disagreement| A
```

The steps are numbered in the order a new chip goes through them.

1. Capture the stock driver on the board.
2. Check the capture and publish it.
3. Run the stock driver in QEMU on a replay of the capture.
4. Model the D11 core so the driver can go past the bring-up.
5. Teach b43-next to recognise the chip and read its board data.
6. Vary the hardware's replies to learn what each write depends on.
7. Make b43-next write what the stock driver writes, and test it.
8. Add the features beyond basic traffic, one at a time.
9. Open the pull request.

Each step ends by saying when it is done. Skip the steps already done
for your board. Appendix A explains the
calibrations, Appendices B and C describe the hardware as b43-next and
b67-next see it, and
[Appendix D](#appendix-d-lcn40-on-the-hp-2230) follows one calibration
from the capture to the hardware test.

## 1. Capture the behaviour

A capture is a recording of the accesses the stock driver makes to the
chip, with the values the chip returned. The capture tools live in
b43-next-trace-tools. The tools that run on a board are under
`device/`, and those for chips that run their own firmware are under
`src/efw-*`.

The same repository holds `b43trace`, the Python package that decodes
and analyses captures. Install it on the machine that will collect
them.

```sh
cd b43-next-trace-tools && pip install -e '.[elf]'
```

### wl on x86

For a PCI card in a laptop or desktop, use the hybrid wl from the
broadcom-sta package (`bcmwl-kernel-source` on Ubuntu) and record the
same sequence at two levels. Note which version of wl you trace, from
`modinfo wl` or the line wl prints when it attaches: the guest of step
3 has to run the same one, and `pmap/build-guest.sh` builds another
version than broadcom-sta's with `WL_DEB`.

- The kernel's mmiotrace records every access wl makes to BAR0, with
  the value read or written. `device/mmiotrace.sh` sets it up, and
  [Starting mmiotrace](#starting-mmiotrace) explains how to start it so
  that it loses nothing. `b43trace mmio2ops` decodes the log into
  operations and takes the address of BAR0 from the trace's `MAP` line.
- `device/wl-diag/x86_64/` hooks wl's register accessors with kprobes,
  so PHY, radio, table and shared memory operations are recorded as wl
  calls them. With `bus=1` the BAR0 accesses are recorded in the same
  stream.

  ```sh
  cd x86_64 && make
  modprobe wl
  insmod wl_diag.ko; dmesg | grep wl_diag; rmmod wl_diag   # which hooks attach
  rmmod wl
  insmod wl_diag.ko arm=1
  cat /proc/wl_diag | b43trace decode-wl-diag > attach.txt &
  modprobe wl
  ```

Run the sequence by hand and mark or note the time of each step. Load
the module, bring the interface up and scan. Then disable MPC, which
stops wl from powering the core down while idle, and leave the
interface up for a few minutes so that the periodic calibration runs
at least once. Associate, pass traffic, and finally bring the interface
down and up again. The laptops' `mmio-attach` sets in b43-next-traces
follow this sequence.

#### Starting mmiotrace

mmiotrace takes every CPU but the first offline, makes each access to
BAR0 fault, and writes each access as an event of about 45 bytes into
the ftrace ring buffer of the CPU that is left. `cat trace_pipe` moves
the events from the buffer to a file, but it runs on that same CPU, so
while wl holds the CPU through a long sequence, such as the upload of
the ucode or the PHY's initialization and calibrations, the events pile
up in the buffer. When the buffer is full the oldest unread events are
overwritten, and the log gets a line `MARK 0.000000 Lost N events.` where
the reader resumed, which is where the hole is. A hole cannot be filled
afterwards. An HP BCM43228's mmiotrace lost 30,728 events at its first
up: the radio's initialization, the first tune, the RC calibrations and
the head of the ucode upload, so its up cannot be scored.

The kernel's default buffer is 1.4 MB per CPU, about 30,000 accesses.
Give the CPU that stays online room for the whole sequence even if the
reader never ran: 512 MB holds about 11 million accesses, and a seven
minute capture with scans and two associations has about 4 million.

The attach has to start from a cold chip. Whatever loads a driver for
the card before the capture initializes it: udev at boot, through the
card's PCI ID, for wl, b43, brcmsmac or bcma, and the package's own
installation, since Ubuntu's `bcmwl-kernel-source` builds wl and then
runs `modprobe wl`. `rmmod` does not put the chip back as it was, and a
reboot can leave the card powered, so the attach traced after either
starts from what the earlier load left. The HP BCM43228's trace shows it:
wl read 0x0340 and 0x007a, the revision of the ucode it was about to
upload, from shared memory before the upload.

Ban every driver of the card before installing wl, by name and not
only by alias:

```sh
cat > /etc/modprobe.d/00-b43-capture.conf <<'END'
install wl /bin/false
install b43 /bin/false
install b43legacy /bin/false
install brcmsmac /bin/false
install brcmfmac /bin/false
install bcma /bin/false
install ssb /bin/false
END
update-initramfs -u
```

`blacklist` stops only the loading by alias at boot; `install NAME
/bin/false` makes `modprobe NAME` fail too, including the one the
package's installation runs. kmod reads the files of `modprobe.d` in
alphabetical order and takes the first `install` line for a module, so
`00-` comes before the package's `blacklist-bcm43.conf`, which has an
`install wl` line of its own. A laptop whose Ethernet is a b44 needs
ssb: leave ssb out there. Then install wl, shut the machine down rather
than rebooting it, and power it on again. Delete the file when the
captures are done.

1. Work in a root shell (`sudo -i`). `sudo echo 524288 >
   buffer_size_kb` does not work: the redirection is done by the
   unprivileged shell, the write fails, and the buffer keeps its size.
2. Stop NetworkManager (`systemctl stop NetworkManager`, or
   `stop network-manager` on Ubuntu 14.04) and any other
   wpa_supplicant. They bring the interface up and scan on their own,
   which puts steps you did not ask for into the capture, and their
   periodic scans fill it.
3. Check that no driver of the card is loaded:
   `lsmod | grep -wE 'wl|b43|b43legacy|brcmsmac|brcmfmac|bcma|ssb'`
   prints nothing. If it prints a module, the chip is no longer cold:
   find what loaded it and power off again.
4. Start the tracer in its own terminal.

   ```sh
   sh device/mmiotrace.sh /dev/shm/trace.log 512
   ```

   The script sets the buffer of the CPU that stays online, in MB, and
   stops if the kernel did not take the size. It then copies
   `trace_pipe` to the file until Ctrl-C. Keep the file on a tmpfs such
   as `/dev/shm`, so that the reader never waits for the disk, and copy
   it elsewhere at the end.
5. In another terminal, run the sequence and write the name of each step
   to `trace_marker` before it. Each name becomes a line
   `MARK <time> <name>` in the log, and `b43trace mmio2ops` keeps it as a
   `MARK` operation, so the windows of the later steps are found by name.

   ```sh
   mark() { echo "$*" > /sys/kernel/tracing/trace_marker; }
   mark load;    modprobe --ignore-install wl
   mark up;      ip link set wlan0 up
   mark scan;    iw dev wlan0 scan > /dev/null
   mark mpc0;    ./wlvar wlan0 mpc 0
   sleep 180
   mark assoc;   wpa_supplicant -B -i wlan0 -D nl80211 -c ap.conf
   sleep 20
   mark traffic; ping -c 200 -i 0.05 192.168.1.1
   mark down;    ip link set wlan0 down
   mark up2;     ip link set wlan0 up
   ```

   On kernels before 4.1 the tracing directory is
   `/sys/kernel/debug/tracing`. `wlvar` is in `pmap/` in b43-tools and
   builds on the laptop with `cc -o wlvar wlvar.c`.

   Take each band in a capture of its own, each from a cold chip, so
   that each has its cold attach: 2.4 GHz at 20 MHz, then after a power
   off 5 GHz at 40 MHz. To choose the band, give the network in `ap.conf`
   the BSSID of the access point's radio in that band (`bssid=`) and its
   channels in MHz (`scan_freq=`). For 40 MHz the access point itself
   has to use 40 MHz.
6. Stop with Ctrl-C. The script prints the buffer's counters, `overrun`,
   `commit overrun` and `dropped events`, which must all be 0, and the
   number of loss lines in the log. `b43trace mmio2ops` reports each
   loss on stderr with its line. Take again a capture that lost events
   in the attach, in the up or in a window you want to score.

A card can also be passed through to a QEMU guest that runs wl. The
bus is then traced from the host with QEMU's VFIO trace events, which
is how the `vfio-attach` sets were taken.

### A kernel tree for the device

On a router, the stock driver is a module of the vendor's kernel, and
a tracer is another module loaded beside it. The kernel accepts a
module only if it was built for that exact kernel, so the tracer has to
be cross-compiled against a kernel tree with the same version and the
same configuration as the one on the device. The same tree is needed
again in step 3, to build the kernel that runs in QEMU. There are two
ways to get it.

- The router's GPL release contains the tree its firmware was built
  from, with its configuration and often its toolchain.
- Where there is no usable release, take any BSP for the same SoC and
  kernel version and configure it with the configuration of the kernel
  running on the router, read from the device (`/proc/config.gz`,
  where the kernel provides it).

Prepare the tree with that configuration, then build the tracer from
its directory, naming the tree, the architecture and the cross
compiler.

```sh
make KDIR=/path/to/kernel ARCH=mips CROSS_COMPILE=mips-linux-gnu- -j
```

The module's vermagic, and its symbol checksums where the kernel uses
them, must match the device's, or the kernel refuses to load it. Each
tracer's README lists what else its build needs. `efw-monitor-dbg` can
also be built as an OpenWrt package, and its tracer blob is committed
pre-built, so patching a firmware image needs no ARM toolchain.
`efw-bpdump` is a userspace program and is compiled with the router's
toolchain.

### wl on a router

On a router, wl is a kernel module of the vendor's firmware.
`device/wl-diag/` hooks its accessors, with one variant per kernel
generation and architecture; pick the directory that matches the
router's kernel. Some register accesses are made through inline macros
and never pass through an accessor, the initvals among them. Use
`device/wl-mmio-trap/` to capture those at the bus.

Check which hooks will attach before taking a capture. A hook that
does not attach gives no error, and the capture then simply lacks
that class of operation. Loading `wl_diag.ko` without `arm=1` is a dry
run that logs its plan to dmesg. It looks for the hooks in the loaded
wl, so wl has to be loaded when it runs; with no wl it has nothing to
check. The same check can be made on the PC from the wl object.

```sh
insmod wl_diag.ko; dmesg | grep wl_diag; rmmod wl_diag   # on the router
b43trace audit-hooks WL_OBJECT VARIANT/wl_diag.c         # on the PC
```

The wl object is the one in the router's firmware. It is needed only
for `wl-diag`, and it stays on your machine.

On the 2.6.30 kernels the tracer has to be given the address of the
kernel's symbol lookup function. Copy `/proc/kallsyms` from the router
and let `b43trace gen-syms` build the `insmod` line from it.

```sh
ssh root@router cat /proc/kallsyms > kallsyms.txt
b43trace gen-syms kallsyms.txt
```

The scripts in `device/wl-capture-scripts/` drive wl through its `wl`
utility and insert MARK records in the stream so it can be cut into
segments later. Copy `capture_profiles.sh` next to them. It holds the
channel lists, and both the cold and the hot sweep read it, so a cold
and a hot capture of the same profile cover the same channels. Each
channel belongs to exactly one profile.

Start the reader on the host first and leave it running for the whole
sweep.

```sh
ncat -l 5555 | b43trace decode-wl-diag | tee cold.txt
```

Then arm `wl_diag` once on the router and send its stream to the host.

```sh
insmod /tmp/wl_diag.ko arm=1
cat /proc/wl_diag | nc HOST 5555 &
```

- `capture_cold_init.sh` reloads wl for each channel, so every segment
  is a first bring-up. Each cycle unloads and loads the module, sets
  the chanspec, brings the interface up, waits, optionally starts the
  BSS, and brings the interface down. `wl_diag` arms itself again each
  time wl loads. Set `WL_KO` to the module's path and give `SETTLE`
  enough time for the calibration. On radar channels the driver must
  also listen for radar before it may transmit (the channel
  availability check). Those channels are in the `dfs` and `meteo`
  profiles and need a longer `SETTLE`. Unloading wl takes both radios
  down, so run the sweep over serial or Ethernet.

  ```sh
  IF=wl1 SETTLE=12 SSID=test-ap5 WL_KO=$WL sh capture_cold_init.sh 20
  IF=wl1 SETTLE=70 SETTLE_BSS=15 SSID=test-ap5 WL_KO=$WL sh capture_cold_init.sh 20dfs
  ```

- `capture_hot_init.sh` keeps wl loaded and brings the interface down
  and up on each channel. Comparing it with the cold sweep shows which
  settings wl keeps between bring-ups. Run one phase at a time to limit
  the volume of data.

  ```sh
  sh capture_hot_init.sh 20 wl1 10 test-ap
  ```

- `capture_txrx.sh` records the template RAM writes of the bring-up and
  then, for each chanspec, the TX and RX frames and the TX statuses of
  a station passing traffic. Set `MANUAL=1` if the channel has to be
  changed in the vendor's web interface.
- `capture_cold_tg789vac.sh` is an example of adapting the cold sweep
  to a firmware that does not allow wl to be reloaded.
- `ddwrt/` has a shim that lets the scripts run with the reduced `wl`
  utility DD-WRT ships.

Split the result on the marks.

```sh
b43trace split-trace --on mark cold.txt split/
b43trace split-trace --on chanspec hot.txt split/
```

On radar channels the radar detector reads the same few PHY registers
many times a second, and those reads fill the capture. Take two or
three captures with everything recorded, find the registers, and for a
whole sweep pass them to the tracer's `skipphyrd=` parameter so they
are left out.

### dhd on a router

On a FullMAC chip, dhd exchanges commands and data with a firmware
running on the chip's ARM core. A trace of the host bus records only
that exchange. To record the accesses to D11, trace the firmware.

`efw-monitor-dbg` adds a tracer to the firmware image. The tracer sets
a watchpoint on the D11 register window, steps over each access and
appends it to a ring in the chip's RAM. A host module drains the ring
through BAR2 to debugfs. The patched image is served from `/tmp`, so
the router's flash is left unchanged.

This example is for a router whose dhd loads `rtecdc.bin` for a
BCM4366.

```sh
tools/patch_fw.py rtecdc.bin traced.bin --d11 0x18001000 --block POLLS   # on the PC
mkdir -p /tmp/dhd/4366c0 && cp /tmp/traced.bin /tmp/dhd/4366c0/rtecdc.bin
insmod efw_monitor_dbg.ko ring=... d11=... dhd=1 pci=0000:01:00.0
cat /sys/kernel/debug/efw_monitor_dbg/trace | nc PC_IP 5000 &
```

Use the `ring=` and `d11=` values that `patch_fw.py` prints, and load
dhd after the monitor module. With `dhd=1` the monitor hooks dhd's
resets and firmware downloads, so it can stop reading the ring while
the chip is in reset.

Two options of `patch_fw.py` decide what happens when there is more to
record than the ring can hold.

- `--block POLLS` makes the tracer wait for the reader when the ring is
  full. It checks for room up to POLLS times before it drops the
  record. The firmware is stopped while it waits, so the wait shows up
  in the intervals between accesses. Mark those waits before analysing
  timing.
- `--skip-sel SEL` leaves out the accesses to the object window's
  data register while the window selects SEL. With
  `--skip-sel 0 --skip-sel 8` the uploads of the ucode, which the
  firmware image already contains, take no room in the ring.

Send the trace over a wired link, so the tracer's own traffic does not
pass through the radio being traced. In AP mode, `capture_efw_ap.sh`
runs the profiles of `capture_profiles.sh` and waits for the ring to
drain after each command.

```sh
nohup sh capture_efw_ap.sh wl0 5g > /tmp/sweep.log 2>&1 &
```

The trace holds the firmware's accesses to the D11 window. Accesses
made by the ucode, by the DMA engines and by dhd do not go through the
ARM core's watchpoint and are not in it.

The QEMU board and the virtual chip also need two dumps from the chip.

- The EROM is the chip's table of contents. It lists the cores, their
  revisions, their addresses and their wrappers, and the backplane
  model is built from it.
- The ROM holds code that the firmware calls. The trace records the
  program counter of each access, and the ROM is needed to place the
  ones that fall in its address range.

Run `efw-bpdump` in userspace with no driver bound to the device, and
save the output on the PC over SSH. It reads both regions, together
with the core wrappers, ChipCommon, the PMU and its tables, GCI and the
PCIe core. The ROM can be read only while the chip's memory core is
up, which `-u` takes care of.

```sh
ssh root@router efw-bpdump 0000:01:00.0 > erom-scan.txt           # with no driver loaded since boot
ssh root@router efw-bpdump -u 0000:01:00.0 > erom-plus-rom.txt    # memory core up, the ROM included
```

`-a` adds the reads that can hang the backplane and makes them last.

To see the registers' reset values, boot with the driver disabled and
take the dump before anything else. If dhd loads automatically, unload
it and label the dump as taken after the driver ran. Keep the ROM bytes
local. Save the rest of the dump in the board's `bpdump/` directory in
b43-next-traces, and record the ROM's size and SHA-256 in the README.

### Capture metadata

Save `wl revinfo` and the board's SROM, NVRAM or OTP dump with the
captures. Record the driver and tracer versions, the commands you ran
and the timing of any manual steps, so that someone else can repeat the
run.

Capture two bring-ups: the first attach after loading the driver
(cold), and a down and up with the driver still loaded (hot). Comparing
the two shows which initialisation steps run every time and which reuse
earlier results. Some chip state survives a reboot and a reload of the
driver, such as the BCM4331's chip control in ChipCommon, so a cold
attach after a reboot can differ from one after power-on. Write down
whether the board was power-cycled before it.

The capture tools check for dropped records. Save their report with the
run. If a drop falls in the part you need, capture that part again, and
if you cannot tell where the gap is, repeat the run. A clean report
covers what the tracer was set up to see and nothing more, so keep the
list of hooks, filters and skipped reads with the capture.

This step is done when you have a cold and a hot bring-up of the stock
driver on the board, with no dropped records in the parts you need,
together with the board data, `wl revinfo`, the versions and the
commands.

## 2. Check the trace and add it to b43-next-traces

Decode the capture into operations. A bus capture is decompressed
first.

```sh
zcat attach.txt.gz > attach.txt
b43trace mmio2ops attach.txt -o attach.ops              # bus captures
b43trace mmio2ops attach.txt --erom                     # the chip's cores
b43trace mmio2ops attach.txt --srom attach.srom         # the SROM's words
b43trace trace-filter --retvals capture.txt folded.txt  # wl-diag captures
b43trace check-class-coverage folded.txt                # which op classes it has
```

The result has one line per access.

```
96.506921 #1        cpu0 CC.RD off=0x0000 val=0x1381a886 reg=chipid
96.506936 #3        cpu0 EROM.RD off=0x0000 val=0x4bf80001
96.709139 #7540     cpu0 RAD.RD addr=0x0214 val=0x0010
96.709154 #7543     cpu0 RAD.WR addr=0x0040 val=0x0003
```

Each line gives the time, the operation's number in this capture, and
the operation: a class, `RD` or `WR`, the register's address and the
value read or written. The class says which part of the chip was
accessed.

| Class | What was accessed |
| --- | --- |
| `CC`, `EROM`, `WRAP`, `PCIE`, `SROM` | ChipCommon, the EROM, a core's wrapper, the PCIe core, the board data |
| `REG` | A register of the D11 core, by offset |
| `MAC.MCTRL`, `MAC.MCMD` | MAC control and MAC command |
| `OBJ` | The object window, with the memory it selects (`sel=`) |
| `PHY`, `RAD` | A PHY or radio register |

A PHY or radio access is two bus accesses on the board, the register's
number and then the data, and the decoder joins them into one
operation. Appendix B describes the registers behind each class.

Pass `--retvals` to keep the values that `wl-diag` recorded for reads;
without it they are written as `val=UNDEFINED`. `--srom` writes the
words the driver read through ChipCommon's SROM window, numbered from
the window's start, where the board data may not start: on the HP 2230
it starts at word `0x20`. `strip-other-core` removes the attach of a
second wireless core from the start of a capture, and `split-trace`
cuts a sweep into segments.

Check that the capture holds what you meant to record. It should show
the cores and their revisions, the reads that identify the PHY and the
radio, and a recognisable start and end for the attach, the up, each
channel change and each calibration. If something is missing, capture
again while the board is still on the bench.

Before publishing, look through the board data and the traces for
credentials, keys, MAC addresses and frame payloads. Keep the originals
local, and document any redaction that changes what a replay sees.

Add the set to b43-next-traces unless it is already there. Each chip
has a directory `bcmNNNN-revN/` with one directory per board under it.
The board data goes at the top of the board's directory and each set
under `traces/<set>/` (`mmio-attach`, `cold-*`, `hot-*`, `sta-*`,
`txrx-*` and so on) with its README or log.

b43-next loads the same ucode and initvals as the stock driver, so
extract them from that driver. `b43-fwcutter` takes them from a wl
object it knows, `b43trace fw-from-capture` rebuilds them from a bus
capture of the stock driver's up, and `scripts/b67-fwcutter.py` takes
b67's from a dongle image, or from the `wl.ko` of a BCM6764. Record the driver's version with them,
because the layout of shared memory is defined by the ucode and the
driver has to match it.

This step is done when the capture decodes, each phase of the bring-up
can be found in it, the set is in b43-next-traces with its README, and
the ucode and initvals of the same driver are extracted.

## 3. The board in QEMU

Running the stock driver in an emulator makes each run repeatable and
lets you change what the hardware answers. In b43-tools, QEMU's
`bcm-board` device presents a PCI function with the board's IDs and
BAR0 size (see `qemu/README.md`). A backend process answers the
driver's reads: `interpreter/boardd.py`, or its extension
`pmap/boardx.py`. It takes most answers from a capture and computes
the rest from models, which are described at the end of this step.

This is the first step that needs b43-tools and a QEMU that has the
`bcm-board` device and the SoC machines. Clone b43-tools at branch
`vchip` and build QEMU as `qemu/README.md` describes: unpack the QEMU
release it names, apply the patch, copy the device and machine sources
into the tree, and build the targets you need.

For a PCI card, wl runs in an x86 guest: broadcom-sta on Ubuntu's
kernel, which `pmap/build-guest.sh` builds once. `pmap/boot.sh` boots
it on the board.

```sh
pmap/boot.sh QEMU MMIOTRACE DEVICE DIR
# MMIOTRACE: the board's attach capture, uncompressed, as an mmiotrace
# DEVICE: bcm-board's IDs from the board's wl revinfo, for example
#   device-id=0x4365,subsys-vendor=0x103c,subsys-id=0x2230,revision=1
```

A capture taken with `wl-mmio-trap` is converted to an mmiotrace by
`qemu/northstar/wmt2mmiotrace.py`. `DIR` receives the guest's console,
the board's access log and its report.

For a router's wl, the guest is the router's own kernel with its own
wl, both unmodified, on a QEMU model of the router's SoC. The machines
written so far are in `qemu/`, with notes per board in
`qemu/<board>.md` and scripts in `qemu/<board>/`.

For a new SoC, use the existing machines as a guide to the hardware
that a guest kernel touches.

- Start from the kernel tree of step 1, which is the GPL release's or
  a BSP's configured as the running kernel. The modules stay the
  router's own in both cases. Note the tree and its `.config`, the
  platform code (`arch/.../mach-*`, `plat-*`) and the backplane sources
  (`siutils.c`, `aiutils.c` or `sbutils.c`, `hndpci.c`, `sbchipc.h`,
  `pcie_core.h`). Model the devices in the order the kernel reads
  them.
- List each device, its physical address and how the machine models
  it: the CPU ID, the RAM size as the kernel sees it, the interrupt
  controller, the timers, the UART, ChipCommon's ID and capabilities,
  the EROM, the core wrappers and the flash or NVRAM. PLL and power
  controls can report the requested state at once. For the PCI or PCIe
  host, model the configuration space, the link state, the PCI memory
  windows, inbound DMA mapped one-to-one onto RAM and the interrupt
  line. Leave every other region reading as zero
  (`unimplemented-device`).
- Build the kernel so that its vermagic matches the shipped `wl.ko`
  and the router's modules load unchanged. The vendor's toolchain and
  configuration give this directly, and with another BSP the running
  kernel's configuration does. Reproduce what the boot loader hands to
  the kernel: ATAGS, CFE arguments or a TRX header for the initrd, as
  the platform requires. Provide stubs for the symbols of modules that
  need hardware you do not model.
- Supply NVRAM where the kernel looks for it, which may be an image
  buffer, NAND behind the boot window or a loader device. To attach,
  wl needs the radio's variables (`pci/1/1/...`), `boardrev`,
  `boardtype` and the board ID. On chips without SROM or OTP, wl looks
  up a variables file by chip number.
- Check whether the PCIe bridge swaps byte lanes. Where it does, a
  16-bit access arrives at the register's offset XOR 2.
- Run QEMU with `-icount shift=1,sleep=off`. If the virtual clock
  follows host time, the time the guest spends waiting for the board
  is added to what the board has to simulate on the next access, and
  successive waits can stall the guest. Counting instructions keeps
  the clock from advancing during the wait.
- Use `run.sh` to start `pmap/boardx.py` on the capture and boot the
  machine. Have the guest's `init` run wl's steps (`wl ap 1`,
  `chanspec`, `up`, `ssid`, `bss up` and so on) and mark each one with
  a read at BAR0 offset `0x3f00 + 4 * step`. The marks let you find
  each step in the access log, and let a scripted station follow the
  sequence.

End the board's notes with how far the boot gets, which of wl's steps
complete, what was measured and what is still open.

### Replay and models

A replay keeps, for each register, the values the capture read from
it, and hands them out in the same order. That is the right answer
only while the driver in QEMU does what it did on the board. Some reads
do not fit this, and they have to be modelled: the board computes the
answer from its own state. Expect to write the first models early,
before wl completes its attach, and to add more as the part you replay
grows.

A read needs a model when its value depends on something other than
its position in the capture.

- It reflects what the driver has just written. Examples are a
  register read back after a write, a table or memory behind a data
  register, and a clock or power request that the chip acknowledges in
  a status bit.
- The capture does not hold it. This covers accesses made before the
  capture started, and accesses of a kernel or a bus that the board
  did not have, such as the PCI configuration space or a SoC's host
  bridge.

The replay copes with a poll that lasts longer or shorter than it did
on the board, so a wait on a busy bit does not need a model by itself.

The models of the chip are Python classes in b43-tools' `interpreter/`.
The board (`board.py`) routes each access to a core by its backplane
address. A core model is an object with two methods, `mmio_read(off,
bits)` and `mmio_write(off, val, bits)`, placed at the core's address.
It may also have `models(off, bits)`, which says whether it answers a
given read itself. Every read it does not claim goes to the replay, so
a model can start with one register and grow.

`backplane.py` holds the models of what a driver meets at attach: the
EROM, ChipCommon with its PMU, the wrappers and the PCIe core. Its
`Registers` class is the usual starting point. A register in its
`MODELLED` set reads back what was last written, from an initial
value, and a subclass overrides `read` or `write` for the registers
that do more. A chip is an entry in `CHIPS`: its cores as the EROM
lists them, ChipCommon's identification and capabilities, and the
values the registers hold before the driver writes them, which come
from the capture or from a dump of the chip.

On a router, the SoC's own hardware (the UART, the interrupt
controller, the PCIe host) is a different matter. It belongs to the
QEMU machine and is written in C, as described above.

The board's report tells you what to model next. It lists, by
backplane address and starting with the most frequent, the reads that
no model answered, and it compares wl's writes with those in the
capture. When wl's writes depart from the capture, look for the read
before that point whose replayed value no longer fits what wl had
done, and model it.

This step is done when wl attaches and its writes agree with the
capture through the part you intend to replay. Record which reads the
replay is still answering. With a replay alone, wl usually stops at the first
MAC suspend after the up, because it waits for the chip to do
something and a replay only answers reads.

## 4. The virtual chip

To take the driver past that point, the D11 core has to behave like
one. `interpreter/vchip.py` runs the real ucode in an interpreter of
the PSM and models the hardware around it.
`boardd.py --d11 ADDR --corerev N` places it at the core's backplane
address, where it takes over from the replay.

A new chip may need the following.

- A profile of the core revision in `core.py`. The profile describes
  the hardware around the PSM as the ucode uses it: the instruction
  set, the SPRs behind which the PHY, the radio and other indirect
  registers sit, the SPR bits the ucode sets and waits on, the write
  that launches a frame, and the crypto engine's ports. It is read off
  the ucode. A revision with no ucode of its own starts
  from the profile of its generation, marked as assumed.
- The chip's ucode booting to its main loop and sending beacons.
  `fwmatrix.py` checks this for every ucode in a fwcutter directory,
  and `interpreter/STATUS.md` records the state of each.
- Models of the PHY and the radio in `devices.py`, selected by PHY type
  and radio ID. A device is a set of registers with a list of
  behaviours, each owning a few registers: a table port, busy bits,
  status bits, bits cleared by writing one. A register that no
  behaviour owns reads back what was written. `calibrated()` learns
  from a capture which bits do not, and which table cells the hardware
  changes, and takes those from the capture. `devcheck.py` replays a
  capture's PHY and radio accesses against the models and counts the
  reads they predict.

  ```sh
  ./devcheck.py CAPTURE --phy-type TYPE --radio-id ID
  ```

- The chip's backplane (`backplane.py`, `--chip`) when the capture
  does not include an attach, or `--ssb-ids` for an SSB chip.

With `--ap`, a scripted access point answers on the virtual air. This
step is done when wl brings the interface up on the virtual chip,
scans, and either associates with that access point or sends beacons
as one.

### Fitting the model

A model fitted to a capture reproduces that capture, so it has to be
checked on another. Decide beforehand which captures to fit on and
which to keep back. For example, fit on a cold attach, use a second run
to debug the model and keep a fresh attach from another board for the
final test. Choose runs that exercise the rule in question: a warm
restart may reuse a calibration result and never run the code you want
to test.

For each read, record whether its value came from the model, from the
replay or from a default. Score the model only on the reads it
answered. If you corrected the model with a run, validate it on a
different one. If you have a single capture, report the fit for that
capture and say so.

`lockstep.py` runs the vendor's ucode alongside a host capture and
advances the PSM after each host operation. Its report lists the values
it supplied for external conditions, the SPRs the ucode read before
anything wrote them and the source of each PHY register value the
ucode read. Each of these is an assumption of the model that may need a
measurement.

```sh
./lockstep.py CAPTURE UCODE --settle 200000 --initvals INITVALS --initvals BSINITVALS
```

With `--settle`, the report also gives the instruction count per host
operation, the timing of interrupts and the writes to shared memory
that the host reads later. Compare these events with the capture. If a
result depends on `--psm-mhz`, `--tx-engine` or `--bus-latency`, record
the values you assumed, as `docs/ucode42/11-TIMETABLE.md` does. These
parameters have not been measured yet.

The following tools help to find the source of a discrepancy.

- `hwscan.py` lists each hardware event the ucode waits for, names the
  model that supplies it and flags the events nothing supplies.
- `extcond_scan.py` and `cond.py` name the external conditions the
  ucode tests.
- `condfuzz.py` raises one condition at a time from a given state and
  reports which conditions make an address reachable and which keep
  the ucode from reaching it.
- `rxframe.py`, `txframe.py` and `phyctl.py` trace how the ucode
  handles one frame in the receive or transmit engine. For
  transmission they start from a captured TX header.
- `fwmatrix.py` boots every ucode in a fwcutter directory and sends
  beacons with it.

Step 8 describes how to measure the real chip when the model and the
board disagree.

## 5. Add the chip and board support

Before any PHY code can run, b43-next has to identify the chip and read
its board data. Stage the work as a series of commits in which each
one builds and can be reviewed alone.

1. Move any code the new family shares with an existing one into files
   of its own, with no change in behaviour.
2. Generalise the test harness if the new family will reuse it.
3. Add the bus, clock and PMU support the PHY needs.
4. Register the family, add its files and update the build and the
   probe.
5. Add the features one commit at a time.
6. Add the family's test suite and its integration script.
7. Document the results in the README.

Pull request #73, which added the LCN40-PHY, is an example of this
staging. In a clone with its history, `git log --reverse
9e7e18f^..2afddf3` lists its commits from the harness to the README.

For a new family, go through these parts of the driver.

- Add the PCI ID to `bcma-next/host_pci.c` or to the SSB host. A WLAN
  integrated in a SoC uses a SoC host (`host_soc_*.c`).
  `udev/b43-next-bind` hands the device to b43-next when the module's
  aliases match it.
- Check the SROM revision in `bcma-next/sprom.c` or `ssb-next/`, and
  the NVRAM path in `nvram/`, against the board dumps in `test/sprom`.
- Add the ChipCommon and PMU support the PHY needs.
- List the new files in `b43-next/files.mk`, the family's bus in
  `Kbuild` (`b43n-on-BCMA`, `b43n-on-SSB`) and the family in
  `B43_NEXT_PHYS`.
- Name the ucode and initvals files the core revision loads, in the
  driver and in `fw-from-capture`, which writes the files under those
  names. The ucode's revision selects the layout of shared memory and
  of the headers in `fw_layout.c`. For a new ucode that layout is not
  known at this point. It is worked out by comparison with wl, during
  the bring-up for shared memory and in step 8 for the headers, and
  recorded there.
- Register the core revision in the bus's core table, identify the PHY
  and the radio at probe, and add empty operations for the family.
  Cores that need different data structures have a driver of their
  own, as the 802.11ax cores do in `b67-next/`.

Use `test/phy_lp` as the model for the family's suite. A suite compiles
the driver's PHY files unchanged in userspace, translates their bus
accesses into the same operations `mmio2ops` produces, serves their
reads from the capture and scores a window of the result with
`gates.sh` (step 7). It has four parts.

| File | What it does |
| --- | --- |
| `Makefile` | Compiles the family's files from `files.mk` as they are, against the kernel's headers (`K`, `KG`). |
| `flows.c` | The kernel side. It builds a device with the board's data, gives it a bus whose reads and writes go to the user side, and stands in for the kernel functions the PHY code calls (delays, allocation, messages). A flow is a sequence of PHY calls in the order the driver's core makes them, such as the bring-up or a channel switch. |
| `trace.c` | The user side. It turns the bus accesses into operations, joining a register number and its data as the decoder does, answers each read with the capture's value, and writes the flow's operations to a file. |
| `gates.sh` | Decodes the capture, finds the window by its landmarks, runs the flow and scores the two streams. |

A new suite starts from the nearest existing one. Where the bus and
the table port are the same, reuse its harness, as the LCN40 suite
does with the LCN-PHY's. Otherwise copy it and change the bus and its
register offsets in `trace.c`, the device setup and the flows in
`flows.c`, and the landmarks of the window in `gates.sh`. With every
PHY operation still empty the suite already runs, and its result is
the first score.

Add a profile for the board to `test/board_profile.h`, and an
integration script under `test/integration` that runs the whole
bring-up on the capture. The scripts already there show the form.

### The PHY operations

The core of b43-next calls a PHY family through a table of operations,
`struct b43_phy_operations` in `b43-next/phy_common.h`. A new family
starts as a file of its own in which every operation is empty, and the
work of step 7 is to implement them one at a time.

| Group | Operations |
| --- | --- |
| Register access | `phy_read`, `phy_write`, `phy_maskset`, `radio_read`, `radio_write` |
| Initialisation | `allocate`, `prepare_structs`, `prepare_hardware`, `init`, `exit` |
| Radio | `software_rfkill`, `switch_analog`, `switch_channel` |
| TX power | `recalc_txpower`, `adjust_txpower` |
| Periodic work | `pwork_1sec`, `pwork_15sec`, `pwork_60sec` |

Register access comes first, because every other operation uses it.
For each of the others, find the part of wl's capture that corresponds
to it, write the operation from that part and score it before going on
to the next. `driver-status.md` describes what each operation does
for some of the families already written.

This step is done when b43-next identifies the core, the PHY and the
radio, reads the same board data as the dump, builds with the new
family's empty operations, and the family's suite and integration
script run on the capture and give a first score.

## 6. pmap, the perturbation map

A write of `0x89` in a capture could be a constant, a word of the SROM
or the result of a calibration that read three registers. A capture
cannot tell these apart, because it shows one run with one set of
inputs. `pmap/pmap.py` in b43-tools tells them apart by experiment. It
boots wl on the virtual board of step 3 many times, changes one of the
board's answers in each run and compares what wl writes with an
unchanged run, the baseline.

- An input is a register that wl reads, identified as the replay
  identifies it: a PHY or radio register, a shared memory word, or any
  other BAR0 offset, which includes the words of the SROM. The board
  fixes the SROM's CRC, so wl accepts a changed word. By default pmap
  changes all the reads of a register together. With `--per-read N`,
  each of a register's first N reads is an input of its own.
- Each input is tried with four values. They are four different prime
  numbers, none equal to the baseline value: the two nearest the
  baseline at the same distance on either side, one from about 5/2 of
  it and one below 2/5 of it. Being primes, no two of them share a
  factor, which makes it less likely that two trials give the same
  write through a common factor. With `--spread` the four values are
  instead spread over the register's range.
- An output is the sequence of values wl writes to one register over
  the whole run. The register may be in the PHY, the radio, shared
  memory, MMIO or the vendor's part of the PCI configuration space. An
  output has changed when its sequence differs from the baseline's.

First check that the run repeats. Under QEMU's TCG, `-icount` advances
the virtual clock by counting instructions, so two runs with the same
inputs execute the same way. pmap measures this with several unmodified
runs and excludes the outputs that differ between them, such as the
addresses of the DMA rings, which the guest kernel chooses. Record
which outputs were excluded so they can be recognised in later
comparisons.

When a result is surprising, repeat the trial and look for the first
difference from the baseline. Check that wl reached the same phase and
that the replay still served the reads you meant to change. If the
changed value made the driver take a different branch, the writes
after it may differ only because that branch ran. Reads inside a poll
keep their captured values by default, so that the poll ends as it did
on the board; `--polls` maps them separately.

```sh
./pmap.py QEMU $TRACES CHIP/BOARD -j JOBS                         # the whole map
./pmap.py QEMU $TRACES CHIP/BOARD -j JOBS --only REGEX            # the inputs matching REGEX
./pmap.py QEMU $TRACES CHIP/BOARD -j JOBS --reads pmap.reads --per-read 8 --diffs 64
./pmap.py QEMU $TRACES CHIP/BOARD -j JOBS --sets FILE             # the runs FILE names
# for example:
./pmap.py qemu-system-x86_64 $TRACES bcm43142-rev1/hp-2230 -j 16
```

Each run boots the guest once and takes a fraction of a minute. A map
of every read a driver makes during a bring-up is a few thousand runs,
which is under an hour on a sixteen-core machine. A second invocation
with the same `--out` runs only what is missing. The results go to
`map-BOARD/`.

| File | Content |
| --- | --- |
| `reads.tsv` | The baseline's reads, numbered. `--reads`, `--from` and `--to` take these numbers. |
| `map.tsv`, `map.jsonl` | One row per run: the input, the value tried and the outputs that changed. |
| `outputs.tsv` | One row per output: the inputs that change it, starting with those that change it most. |

Maps that have been published are in the board's `read-perturbation/`
directory in b43-next-traces.

### Reading the map

- For a write, look at which inputs changed it. A word of the SROM
  means the value is board data. A register read means the value is
  measured, or that the read selects a branch. An empty list means only
  that these trials found no dependency.
- For a read, follow the writes it moved. A change in the length of a
  sequence (`n=a>b` in `map.tsv`) suggests a branch or a loop. A read
  with no visible effect may still acknowledge an interrupt, flush a
  posted write or affect something outside the window.
- For a read-modify-write, compare the bits that changed in the read
  with the bits that changed in the write.
- With `--diffs N`, look for single entries that changed inside a
  table load. With `--d11`, the board models the D11 core, and the
  result can be followed into the DMA rings, including TX headers and
  frames. On the Northstar machine, `--nvram-map` maps the keys of
  the NVRAM instead of the board's reads.

Start with the whole map. Afterwards keep the reads behind the
family's open items in the suite's `pmap.reads`, and name the map's
date and options in the todo.

### Coverage and replay limits

Four values per input leave a good deal untried. Before concluding
that a write does not depend on a read, check what the trials covered.

- Every trial value is a prime of at least 2. No trial is 0 or 1, and
  bit 0 is set in nearly all of them. A test for zero, a flag in bit 0
  or a mask is therefore not exercised by the default values. Look at
  which bits varied across the baseline and the trials, and use
  `--sets` to try the values that are missing. For a threshold, try
  values on both sides of it.
- A bit that had the same value in every trial of a read-modify-write
  needs a trial of its own.
- A branch may depend on several inputs. For `a && b` with both inputs
  zero in the baseline, changing either one alone leaves the branch
  untaken. Repeat the trial with the other input already set, or find
  a board on which it is set.
- wl reads each SROM word twice and does not come up if the two reads
  disagree. Map the SROM without `--per-read`.
- The replay identifies an MMIO read by its BAR0 offset. Two settings
  of the bus window can place different registers at the same offset.
  Shared memory words are identified together with the window
  selector and do not have this problem.
- A read that the capture does not contain returns zero on the virtual
  board. Flag every calculation or branch that used such a default.

The suites that have a `vboard.sh` go one step further. They run wl on
the virtual board with a changed SROM or register value that turns the
board into another variant, such as one with a different front-end or
PHY revision, and score b43-next on the same board data. Use these runs
to find the first branch to check when a real board of that variant
becomes available.

pmap is used again throughout step 7. As a step, it is done when the
unmodified runs repeat, the map of the whole bring-up exists with its
excluded outputs recorded, and the reads behind the family's open
items are in `pmap.reads`.

## 7. The base loop

The loop is: compare b43-next with the capture in software, find the
first difference, change the driver, and repeat. From time to time,
check on the board that the driver still probes, brings the interface
up, scans, associates, and transmits and receives at 802.11g rates
without errors in the log.

### Test in software

```sh
cd test/phy_FAMILY && make K=... KG=...
./gates.sh --min-block 8 --gap-tol 2
```

`K` and `KG` are the kernel's source and build trees
(`test/phy_n/README.md`). The suites look for the other repositories
beside b43-next, or where `TRACES`, `TRACE_TOOLS` and `B43_TOOLS`
point (`test/README.md`). `test/linked.sh` fetches only the parts of
them that a suite reads. The AC-PHY does not have a suite of this form
yet and is measured by `test/unit`.

The suite compiles the driver's PHY code,
runs it against the capture and produces the stream of operations
b43-next would have made. The capture supplies the value of every
read; the suites call this source of answers the oracle. `gates.sh`
then compares the two streams with `test/unit/cmp_skip.py`.

### How the score is computed

`cmp_skip.py` aligns wl's operations with b43-next's and counts the
pairs that correspond and are equal. The score is that count divided
by the union of the two streams: every operation of wl, plus every
operation b43-next makes that wl does not. An extra operation costs as
much as a missing one, and the score reaches 100% only when the two
streams are identical.

Two parameters decide which equal pairs count. Both are mandatory, so
a score is always quoted together with them.

- `--min-block N` sets the smallest block that counts. A block is a
  stretch of the two streams that run in parallel, and it counts only
  if it holds at least N equal pairs. The reason is that many
  operations occur thousands of times in a bring-up: the same register
  read back, the same table address written. One equal pair, or a
  handful, can therefore line up at a place where the two drivers are
  doing different things. Requiring a run of N removes these chance
  matches from the score. The pairs of a block that is too short are
  counted as one missing and one extra operation each.
- `--gap-tol M` lets a block continue across up to M operations that
  do not correspond. Without it, a single wrong value in a long and
  otherwise identical sequence would cut the block in two, and a short
  remainder could fall below the minimum and be thrown away, so that
  one defect would be charged as many. The tolerated operations still
  count as differences. The tolerance only keeps the block around them
  in one piece.

Scores taken with different parameters cannot be compared. The suites
and their READMEs use `--min-block 8 --gap-tol 2`. Eight is also the
length of the run on which the alignment anchors the two streams.

The result looks like this.

```
raw             : 29820/29846 = 99.91%   [block>=8 tol=2]   3 blocks
                  0 with the wrong value, 26 wl ops missing, 0 port ops too many
                  0 equal pairs in blocks too short, 15 non-corresponding ops tolerated in the blocks
```

The first line is the score with its parameters. The second splits the
differences into three kinds, and each kind is a different job.

| Count | Meaning | What to do |
| --- | --- | --- |
| With the wrong value | The right register, the wrong number | Find the formula |
| wl ops missing | wl makes the operation and b43-next does not | Write the code |
| Port ops too many | b43-next makes the operation and wl does not | Find the condition that gates it |

Quote the `raw` line for a build of the whole driver, and the PHY+radio
line for a harness that leaves out the core, since such a harness
cannot make the core's operations.

`cmp_skip.py` also holds a list of declared divergences for each
board: operations of wl that b43-next is known not to make, each with a
written reason and the context in which it applies. The result always
reports how many operations were skipped under that list.

### Finding the first difference

The two drivers may schedule the same operation at different points in
the bring-up. The comparison then reports it as missing in one block
and extra in another. Look at the first discrepancy inside each
aligned block before changing the code.

- For a value that differs, check the inputs and the formula.
- For an operation of wl that is missing, check whether b43-next makes
  it somewhere else.
- For an extra operation of b43-next, look for a condition that gates
  it in wl.

A suite can keep the two streams and mark each operation of b43-next
with the function that made it. On the LP-PHY suite, for example:

```sh
GATE_TMP=/tmp/gate ./gates.sh --min-block 8 --gap-tol 2   # prints "attach, ops FIRST:LAST"
python3 ../unit/cmp_skip.py /tmp/gate/attach.ops /tmp/gate/attach.trace FIRST:LAST \
    --board hp-550 --bus --rmw --min-block 8 --gap-tol 2 --verbose
make LP_FN=1 && LP_FN=1 ./lp-trace full /tmp/gate/attach.ops FIRST LAST -o /tmp/b43.trace
```

`test/phy_n/regions.py` sorts the differing regions by size, and
`test/phy_n/fnmap.py` pairs each function of b43-next with the
operations of wl it matches. If the harness reports on stderr a read
past the end of the window, look for an extra read in b43-next first:
one extra read shifts every later answer for that register.

`test/integration` runs the core as well as the PHY, either on the
capture or on the virtual chip (`VCHIP`).

### Adapt

Read wl's operations in the region that differs. The `b43trace` tools
answer the usual questions.

| Question | Tool |
| --- | --- |
| Where does a written value come from? | `trova-sorgente` |
| Which write uses a given read? | `reads consumers` |
| Which values are board data? | `srom literals`, `srom correlate` |
| What changes with channel, width or frequency? | `decorrelate-channels` |
| What changes on 2.4 GHz? | `band-delta` |
| Does wl run a phase at all? | `phase-absent` |

Before writing that wl skips a phase, find a register that only that
phase touches, check for it in every segment, and check that the
capture records that class of operation at all.

The older code in brcmsmac, the open driver Broadcom derived from wl,
can help to recognise the steps of a calibration or a table load.
Confirm the sequence against a capture of the wl version you are
tracing.

From the wl object, read only data: `.rodata` and static tables,
located by symbol or offset, and check each value against the captures
(see [Sources and scope](#sources-and-scope-of-the-comparison)).
[`crs-min-power.md`](crs-min-power.md) shows the form: it labels the
source of each claim as **[BLOB]** or **[MEASURED]**.

Write down the evidence as you go. For a pmap result, record the read
that was changed, the values tried and the write that moved. For a rule
fitted to data, describe an observation that would disprove it. For a
check on hardware, name the board and the measurement.

### From operations to code

Writing an operation of the driver starts as a transcription. Read
wl's operations in the window and write, in the same order, the calls
that make them. A few patterns cover most of a capture.

| In the capture | In the driver |
| --- | --- |
| A write | `b43_phy_write()`, `b43_radio_write()` |
| A read followed by a write of the same register | `b43_phy_maskset()`, `b43_phy_set()`, `b43_phy_mask()` and the radio's counterparts. Compare the value read with the value written to see which bits wl keeps and which it sets. |
| The same register read again and again until a bit changes | A wait, such as `b43_radio_wait_value()`, with wl's interval and limit |
| A read whose value wl uses nowhere | `b43_phy_read_log()`, `b43_radio_read_log()`. The read stays in the stream, and a debug build logs its value. |
| A read whose value returns in later writes | A read into a variable, and the formula that links them (step 6) |
| One table address followed by a run of data writes | A table in the family's tables file, written with the family's table helper |

A sequence transcribed this way reproduces the capture and nothing
else. The next passes turn it into code that is right on other
boards and channels: literal values that are board data become reads
of the board data, values that follow a measurement become
calculations, and repeated sequences become functions. Appendix D
shows one sequence both ways.

### Implement the change

- Follow wl's order for the table loads, the baseband and radio
  initialisation, the tuning, the calibrations and the TX power
  control. The order inside a block can differ as long as each step
  finds the state it needs; the channel has to be tuned before it is
  calibrated, for example. Split a function or move a call if needed.
- Compute a value from the board data, the channel and the register
  reads it depends on. `test/unit/read_perturb.py` checks that the
  write follows the read.
- For a constant, document on which boards and over what range wl
  wrote the same value. If you suspect it depends on an input that
  never varied in your captures, list that in the family's todo.
- For a value you cannot explain, add a warning in the driver and an
  item in the todo. Leave the comparison's list of declared
  divergences unchanged, so the discrepancy stays visible in the score.
- Limit checks on revisions and board flags to the cases your captures
  cover.
- If the purpose of a function is still unclear, name it after the
  registers it accesses.

A comment in the code says what the code does. The history of a change
belongs in the commit message. To tie a function to the capture it was
written from, the code carries a capture-ref marker.

```c
/*
 * [capture-ref: router-data/d6220/cold-sweep.zip!cold01-ch36-bw20.txt;
 *   4988-5006]
 */
```

The marker names a capture file and the range of operations in it that
the function accounts for. The AC-PHY's markers are generated and not
written by hand: `b43trace anchors write` produces them from the
function markers of the AC-PHY's harness and from the runs listed in
`capture-refs.conf`, beside the tool in b43-next-trace-tools. It works
on the b43-ac-wip checkout named by `B43_TREE`, where the AC-PHY was
written, and the capture paths in the markers are relative to it. A
capture that is replaced, or a function that moves, then shows up as a
diff in the markers. A bare operation number is not used as a
reference, because every capture numbers its operations from the start
and the number alone does not say which capture is meant.

Where a value was established on the virtual board and not on a
capture, say so in the comment with `(pmap)` or `(vboard.sh VARIANT)`.

```c
/* wl's count is one less than the rounded one (vboard.sh rev2) */
```

If the captures do not cover what you need, go back to step 1 for a
new set, or to pmap and `vboard.sh`.

### When the reference is a firmware

For a chip driven by dhd, the reference is the firmware's trace from
step 1. The loop is the same, with these differences. The work is in
progress on the `bcm4366c0` branch of b43-next, where
`docs/b67-4366c0.md` and `test/b67_phy_ac/README.md` show its state.

- The trace holds only the register windows the tracer watched. What
  the firmware does in other cores, and what it puts in DMA memory, is
  not there. Decide which windows you need before the capture, and
  list what was left out afterwards.
- Each record carries the program counter of the access. The firmware
  reaches the PHY through a few accessor functions, so the program
  counter tells what kind of access a record is: a
  read-modify-write, a set or a clear of bits, a cell of a wide table.
- The capture is cut into segments at landmarks, from the write of a
  chanspec to shared memory to the MAC enable that follows it. A
  segment is one PHY initialisation or one channel switch.
- pmap works on wl. For a firmware, what a value depends on is learned
  from captures taken under different conditions. A sweep over
  channels and widths (`capture_efw_ap.sh`) separates what follows the
  chanspec from what does not.
- The tables and the values per chanspec are generated from the
  captures by a script. The code is written by hand, following the
  phases the firmware goes through.
- The suite compiles the driver's files as they are, on a bus that
  logs every access and answers each read with the value the capture
  read from the same register, in order. Its score is the share of the
  capture's operations that the driver makes, in order.

### Test on hardware

This is the first point at which b43-next itself is built and loaded.
It needs a kernel of version 6.18 or later with PCI and mac80211, for
b67-next alone 6.12 or later; the
top-level README lists the options.

```sh
make B43_NEXT_DEBUG=y              # against the running kernel
make KVER=... B43_NEXT_DEBUG=y     # or against another installed one
make B43_NEXT_PHYS=lcn40           # only the families named
make install                       # the module, the modprobe and udev files
```

The installed files hand the Broadcom cards to b43-next and keep the
kernel's b43 from loading. If wl is installed on the machine, unload it
first. The firmware is the ucode and initvals of step 2, in
`/lib/firmware/b43/` as `b43-fwcutter` writes them, or in
`/lib/firmware/b67/` for b67-next.

Load the module with `verbose=3` to see the bring-up's messages. This
step is done when all of the following hold on the board, and every
difference from the capture that remains in software is listed in the
family's todo.

- The probe finds the core, the PHY and the radio, and reads the board
  data without warnings.
- The interface comes up, goes down and comes up again.
- A scan finds a known access point on each channel you test.
- As a station it associates with an access point, or as an access
  point under hostapd a station associates with it.
- Transmission and reception work at 802.11g rates, with traffic
  passing in both directions and no errors in the log.
- As an access point, iperf3 runs in each direction for at least an
  hour with no TX stall (`Out of order TX status report`) and no
  controller restart (`Controller RESET`) in the log. Faults in the TX
  status path, such as the one fixed in
  [#124](https://github.com/aleferri/b43-next/pull/124), show only under
  sustained load; once the chip sends A-MPDUs (step 8), repeat the run
  with small ones.

Measure throughput with TCP. With the figure, write down the board,
the band and channel width, the client, the commit of b43-next you
tested and what else was running. The figures vary a lot with the
distance, the interference and the client, so compare two runs only
under the same conditions. The download is usually below the upload:
the client's firmware builds the upload's aggregates, while b43-next
sends each frame from the host and by default does not beamform
(`txbf`, AC-PHY only). The
[b43-next build kit](https://github.com/egc112/Broadcom/tree/main/b43-next-build-kit#testing-the-wi-fi-throughput)
describes how to measure it and what to expect.

### The calibration statistics

The statistics show what each calibration measured, decided and
computed. The driver on the board and the test harness produce them in
the same format, so the two can be compared. Build with them enabled.

```sh
make B43_NEXT_DEBUG=y B43_NEXT_CALSTAT=y
```

At probe the driver creates `cal/` under
`/sys/kernel/debug/b43_next/phy0/`. From that directory,
`echo 1 > cal/enable` clears earlier statistics and starts recording.
Copy the results before `echo 0 > cal/enable`, which stops recording
and frees the data.

Each `cal/<calibration>/<entry>` holds either the latest value or a
ring of recent values, oldest first. `cal/all` lists every entry in
the order it was recorded. Each line carries a global sequence number
(`seq`), the channel (`ch`) and the number of times that calibration
has run since recording started (`run`).

An entry without a ring keeps only its latest value. A channel switch,
another up or a periodic calibration can overwrite a measurement
before you read it.

- For the initialisation, leave the interface down after loading the
  module, keep NetworkManager away from it and leave hostapd stopped.
  Enable the statistics, bring the interface up and copy `cal/all` at
  once.
- To keep the channel fixed, run as an access point on that channel or
  disable scanning on an associated station. A scan can trigger a
  calibration on every channel it visits.
- For the periodic calibration, enable the statistics, wait past the
  interval with the channel fixed, and use `run` to tell the passes
  apart.
- For a channel switch, enable the statistics just before the switch
  and read them just after it.

With `*_CALSTAT=1` the harness writes the same fields to stderr.
Compare the same phase of each run. Check first that both sides made
the same measurement reads in the same order and started from the same
state. Then compare the intermediate values to find the first
calculation that differs. On hardware, compare with wl at the same
stage and on the same channel, with the temperature as close as you
can manage. A script that rebuilds wl's values from the reads in a
capture makes the two comparable line by line; `test/phy_n/wlref.py`
is one. To compare the board's file with the harness's output, remove
the context from each line first.

```sh
sed 's/^seq=[0-9]* ch=[0-9]* run=[0-9]* //' all.txt > b43-hw.rep
```

## 8. The advanced loop

Once the base works, add one feature at a time. Depending on the chip,
the features are HT and VHT rates, 40 and 80 MHz channels, the second
band, A-MPDU and A-MSDU aggregation, hardware TX power control,
periodic calibration, hardware encryption, multiple interfaces and
radar detection.

Most of these depend on what the driver hands to the ucode with each
frame, so the comparison moves from registers to frames. With `--d11`
the virtual chip logs the DMA descriptors the driver posts and the
core consumes. In the log, `TXn +off` is a TX header with its frame and
`AIRn +off` is the PLCP header and frame as sent on the virtual air.
`pmap/txhdr.py` lists one TX header per frame.

Run wl and b43-next on the same virtual chip with the same peer and
the same traffic. Compare the TX headers, the transmitted frames and
the handling of received frames, and only then repeat the test on the
board.

The peer on the virtual air is scripted, for either role.

- With the driver as a station, `boardd.py --ap` puts an access point
  on the air (`accesspoint.py`). It answers probes, authentication,
  association and ARP, acknowledges frames and sends beacons.
  `--ap-wmm` makes it announce WMM with the given TXOP limits, and
  `--ap-brcm` makes it carry Broadcom's vendor element. In the guest,
  `JOIN=SSID` joins it and `TX=DST,COUNT,LEN[,PRIO]` sends it UDP
  datagrams.

  ```sh
  JOIN=b43test TX=10.0.0.1,20,1472 boot.sh QEMU MMIOTRACE DEVICE DIR \
      --d11 D11_ADDR --corerev REV --ap --ap-wmm
  ```

- With the driver as an access point, `boardd.py --station MARK` puts
  a station on the air (`station.py`) once the guest reaches the step
  mark MARK. The station joins with HT capabilities, opens a block ack
  session and sends A-MPDUs. `--station-mcs`, `--station-bw`,
  `--station-ppdus` and `--station-members` shape its traffic; with one
  member per A-MPDU the frames go out unaggregated.

In the guest, `IOC=` and `VAR=` set wl's ioctls and integer variables,
`SCAN=1` asks for a scan, and `MPC=0` with `WAIT=` keeps the core up so
that the periodic work runs.

The guest that `pmap/build-guest.sh` builds carries only wl, and its
kernel is older than the one b43-next needs. A guest for b43-next is a
directory holding a `vmlinuz` and an `initrd.gz`, booted with
`GUEST=DIR`. It needs a kernel recent enough for b43-next, with PCI,
cfg80211 and mac80211 (and a PCIe root port, `PCIE=1`, for the chips on
bcma), b43-next built against that kernel, the firmware in
`/lib/firmware/b43/`, and an `init` that takes `WAIT`, `SCAN`, `JOIN`
and `TX` from the kernel's command line and prints `== done` at the
end, as the one in `build-guest.sh` does. `wltx` and `wscan` use the
wireless extensions and work with any driver. `wljoin`, `wlioc` and
`wlvar` use wl's private ioctls, so under b43-next the join goes
through `iw`.

Without a guest, `test/integration` runs b43-next's core in userspace
on the same virtual chip (`VCHIP`, step 7).

A feature is done when b43-next and wl hand the same TX headers to
the virtual chip for the same traffic, and the feature passes traffic
on the board without errors in the log. A feature that wl has on a
chip and b43-next leaves out is listed in the family's todo with the
reason. The step is done when every feature of the chip is in one of
these two states.

### When the virtual chip and the board disagree

The virtual chip is a model, and a feature may behave differently on
the board. When it does, measure the real chip, correct the model
(`txe.py`, `rxe.py`, `devices.py` or the profile in `core.py`) and run
the same script again. Check the corrected model on a separate run, as
in step 4.

The measurement is taken with b43-next driving the chip under the
vendor's ucode from step 2, which is possible once the base loop is
done. In b43-tools' `capture/` directory, `b43-next-capture.patch` adds
two files to each PHY's debugfs directory. `pdtrace` samples a pair of
MMIO addresses in quick succession and keeps a history around a
trigger. `regwatch` records, with a TSF timestamp, each change it sees
at a list of addresses. Associate a station and send frames of a known
size, so that the samples can be aligned on the frame.

```sh
matrix.sh DEBUGFS LO HI > matrix.txt                # every SPR, sampled on each side of one frame
watchlist.py matrix.txt > groups.txt                # the registers that move around the frame, in groups
watch.sh DEBUGFS groups.txt 300000 > watch.txt      # the timeline of each group
frames.py watch.txt GROUP 5                         # five frames of one group, relative to the mark
```

A matrix of all the registers takes a few hours for one ucode. Before
publishing, run `redact.py` with the station's and the access point's
addresses, because the address match registers and shared memory hold
them. The results go in the board's directory in b43-next-traces.

When the timeline of the chip and that of the model disagree, align
them on the same frame and check the sampling interval, since a
register can change twice between two samples. Work on the first
difference you can resolve, update the model, and run `frames.py` and
`matrixcmp.py` again. Check the fix on another frame or another
capture.

### Logging from the ucode

Some decisions of the ucode leave no trace in a register. To observe
one, add a log point to the vendor's ucode. First confirm that the
tools reproduce the image: disassemble it, assemble the result and
compare.

```sh
b43-dasm ucode42.fw ucode42.asm -a 15 -f b43
b43-asm ucode42.asm check.fw -f b43 && cmp ucode42.fw check.fw
```

Both are in b43-tools, in `disassembler/` and `assembler/`; install
them with `make install` in each directory. `b43-asm` is a script that
runs `b43-asm.bin`, and before it is installed it finds it only from
`assembler/`.

If the two files differ, find out why before editing anything. On
ucode42 784.2 comes back byte for byte; the 928 builds differ only in
their 12 `nap`, which the vendor's assembler encodes with zero operands
and b43-asm with r0.

The log is a mailbox of four shared memory words that the ucode does
not otherwise use: KEY, MARKER, VALUE and ACK. The ucode zeroes them
once its boot has cleared shared memory, and then writes their address
to the shared memory word `B43_SHM_SH_FWLOG`, where the host looks for
it. At each point you want to observe, the ucode checks whether ACK
equals MARKER, which means the host has taken the previous entry. If
it has, the ucode writes KEY and VALUE and then MARKER with the next
sequence number. If it has not, the ucode drops the entry but still
uses up the sequence number, so the host can count what was lost.
Sequence numbers run from 1 to 0xffff and then start again from 1.
Keep the counter outside the mailbox. At a log point, use only
registers that the surrounding code leaves free, or save and restore
them.

b43-asm accepts `b43-dasm`'s output as it is. For a longer routine,
b43-masm produces the same encoding and adds macros and procedures
whose use of registers it checks. Run the patched ucode in the
interpreter before loading it on the chip: `fwmatrix.py` or
`lockstep.py` must still see it boot, suspend and send beacons. Then
install it in `/lib/firmware/b43/` in place of the vendor's.

The host side of the log is on the `fwlog` branch of b43-next. Build
it with `B43_NEXT_DEBUG=y` and load the module with `fwlog=1`. When the
core starts, the host reads the mailbox's address, then polls the
mailbox, acknowledges each entry and keeps the most recent ones in
`/sys/kernel/debug/b43_next/phyN/fwlog`, one per line.

```
time-ns marker key value lost
```

An entry that arrives before the host has taken the previous one is
dropped, and `lost` gives the number dropped since the previous line.
Assign a different key to each point you instrument.

## 9. Pull request

Before opening the pull request, check the following.

- The CI's jobs pass locally (`.github/workflows/tests.yml`): the
  module builds with `-Werror`, the suites pass, and `test/txhdr`
  passes when the change is not meant to alter the TX headers.
- If the change touches shared code, the suites of the other families
  give the same scores as before.
- The suite's README gives the scores with their date, the parameters
  and the capture windows. It says which captures guided the
  implementation, which checks were independent of them and which
  replay defaults affected the result.
- Everything still open is in the family's todo in `docs/`, one item
  each, with the evidence and the check that would close it. Mark a
  change that no capture has confirmed yet as *Changed, to confirm*,
  and put the captures still needed at the head of the file.
- `driver-status.md` and the table in the top-level README show the
  family's state, and `PROVENANCE.md` lists any new capture set or
  tool.

Keep each change in a commit of its own. The subject says what b43-next
now does. The body names the board and the capture and states what wl
does and what b43-next did before.

```
b43: LP-PHY: no TX power in the ACK/CTS and probe response words

wl writes them 0x0000 on the HP 550, b43 0xfc00.
```

## Sources and scope of the comparison

The reference for register writes is a capture of wl on the target
board. Record the chip revision, the SROM, the channel, the driver's
version and the values the hardware returned, because together they
define the run being compared.

The specifications at bcm-v4.sipsolutions.net describe an older wl,
and upstream b43 implements them. If either differs from a capture,
check the chip revision, the driver version, what the tracer covers
and the decoder before attributing the difference to the driver. A
finding on one board holds for that board; to extend it to another,
repeat the comparison there.

What the driver does is taken from captures. The wl object is read for
its data: `.rodata` and static tables, found by symbol, by offset or
through the relocations that refer to them, and checked against a
capture. Its code is disassembled only as far as the tracers need.
`b43trace mipsdis` reads function prologues and argument order so that
a hook can be placed, `callsites-pic` and `audit-hooks` find where a
hook can attach, and `cmp-funcs` tells whether two builds of wl share
a function body. These are not used as a source for the driver's
behaviour.

For dhd, the firmware image is patched to add the tracer of step 1,
and the chip's ROM is dumped to place the program counters of a trace.
The D11 ucode is disassembled, and it is run in the interpreter of
step 4.

The open ucode ([#18](https://github.com/aleferri/b43-next/issues/18),
[flatstik/b43-open-ucode](https://github.com/flatstik/b43-open-ucode))
is written clean-room, from what the host and the air see: the virtual
chip and register traces, never an instruction listing. Work that used
a disassembly of the vendor's ucode, such as a patched logging image,
cannot be contributed to it. Its README gives the rules.

b43-next inherited code from upstream b43. List code that has not been
compared with a capture as *Not reviewed* in the family's todo.

## Appendix A. The calibrations

The analog parts of a radio are never exactly as designed. Filters,
mixers, the power amplifier and the converters all have errors that
vary from part to part and with channel, gain and temperature. A
calibration measures one of these errors on the chip and writes a
correction to the PHY or the radio. The names below are those of the
statistics groups (`cal/<group>/`). Each PHY family implements a
subset; see its code and its todo.

### What they correct

The analog front end:

- `rcal`. The radio's bias currents depend on the absolute value of a
  resistor. The radio compares its internal resistor with a reference,
  and the driver reads the resulting trim code and writes it back.
  This runs once, when the radio is initialised.
- `rccal` and `lpf`. The corner frequency of an RC filter varies with
  the manufacturing process. The calibration measures the RC product,
  either by passing a tone through the filter at several capacitor
  settings and comparing the measured power with the ideal response,
  or by reading a counter that the radio runs from an RC oscillator.
  The capacitor codes of the TX and RX low-pass filters (`lpf`) are
  then computed from the result, often with a scale factor per filter
  stage (`txlpf-formula.md`).
- `afe`. The ADCs and DACs have offsets and gain errors. The analog
  front end has a calibration engine of its own, which the driver
  arms, starts and polls.
- `vcocal`. The synthesizer's oscillator covers the band in several
  ranges, and the PLL has to select the right one for the channel. The
  driver writes the channel's PLL words, starts the calibration and
  waits a fixed time or polls a done bit. This runs at every channel
  change.

I/Q and LO. A direct-conversion radio has two signal paths, I and Q,
which should have equal gain and be 90 degrees apart, and a mixer that
leaks some of the carrier.

- `txiqlo`. On transmit, the errors are a gain mismatch and a phase
  error between I and Q, which produce an image of the signal at the
  mirror frequency, and a DC offset on each path, which produces a
  carrier at the centre. The correction is a pair of coefficients
  applied to the samples and an offset subtracted from each path,
  either digitally or in the radio. It is measured by playing a tone,
  looping the transmitter back to a detector or to the receiver, and
  searching each coefficient for the smallest image or carrier. The
  search runs in hardware. The PHY has an engine with a command
  register that selects what to search and how finely, a step count, a
  gain control word and a table of step sizes. The driver issues a
  sequence of commands, waits for each and reads the coefficients the
  engine left in a table.
- `rxiq`. On receive, the same mismatch is measured on a tone the
  receiver is given, looped back from its own transmitter or from a
  tone generator. The PHY's estimator accumulates `I * Q`, `I²` and
  `Q²` over a number of samples. The cross term divided by the power
  measures the phase error, and the square root of the ratio of the
  two powers gives the relative gain. The result is a pair of
  compensation coefficients per receive chain, written to registers.
  On wide channels some PHYs add a filter.

Power:

- `idle_tssi`. The TSSI is the detector of the amplifier's output
  power, read through an ADC. Its reading when nothing is transmitted
  is its zero, which the power control subtracts. It is measured with
  the power control off and the amplifier idle or sending a dummy
  frame, as the average of a few samples.
- `txpwr`. The TX power control is a closed loop in hardware. A model
  of the amplifier, built from a few coefficients per band in the
  board data, gives the output power as a function of the TSSI
  reading. The driver fills a table with the power for each TSSI
  value, sets the target (from the regulatory limits and the board
  data, with an offset per rate) and a starting gain index. The
  hardware then moves the gain index until the estimated power reaches
  the target. What the driver reads back later is the index at which
  the loop settled.
- `txgain`. A calibration that transmits a tone needs a gain to
  transmit it at. The driver steps the gain index until a measured
  power falls inside a window. This runs before the I/Q and LO
  calibration, and as the loopback gain search of others.
- `papd`. A power amplifier compresses near its maximum: its gain and
  phase change with the amplitude. The correction is a predistortion
  table indexed by amplitude. An engine plays samples of rising
  amplitude through the amplifier, loops them back and fills the
  table. The driver sets the engine up, runs it and adjusts a few
  entries afterwards.

Receive levels and environment:

- `rssi`. The offsets of the RSSI detectors, found by stepping an
  offset and reading the detector back.
- `crs`. The carrier sense threshold, set a margin above the noise
  level that the ucode measures and leaves in shared memory
  (`crs-min-power.md`).
- `temp`. The temperature sensor, read through the PHY or the radio
  and converted. A change beyond a threshold makes the driver run the
  other calibrations again.
- `rpcal`. Coefficients per sub-band taken from the board data and
  written to a PHY table at each channel change.

Some older PHYs have calibrations of their own, which b43-next keeps
as upstream b43 has them.

### When they run

A driver can calibrate after the first channel change, at later
channel changes, when its watchdog runs and when the temperature
moves. On returning to a channel it has visited, it may reload saved
results without measuring again. To capture a periodic calibration,
record for longer than the watchdog's interval, and use `run` in the
statistics to tell the passes apart (step 7).

### How to recognise one in a capture

A calibration shows several of these signs together. Which of them you
see depends on the calibration and on what the tracer records.

- A bracket. A run of register reads at the start, and the same
  registers written back with those values at the end. The calibration
  saves what it is about to override and restores it afterwards.
- Overrides. RF and AFE override registers are set, to force a gain,
  the antenna switch or the amplifier off, and cleared at the end. The
  TX power control is turned off and restored. The MAC is often
  suspended for the duration.
- A tone. A table of sine samples is written, or the tone generator is
  set up, and a play register is started and stopped.
- An engine. A few setup writes, a start bit or a command register,
  and then a poll of a done or busy bit. The number of polls depends
  on how long the hardware takes, how often the driver reads and how
  much the tracing slows it down.
- An estimate. The high and low halves of accumulators, read in pairs
  after the poll.
- A loop. The same short sequence repeated with one register stepping
  (a sweep), or with steps that halve or follow a ladder (a search).
- Results. Writes whose values derive from the reads above, to
  compensation registers or table cells, and often copied into every
  entry of a gain table.

Use pmap to test the link between the estimator's reads and the final
writes. Use `trova-sorgente` to look for a formula, then predict the
write for a fresh measurement. Compare the intermediate results with
the calibration statistics in the harness, on the same reads.

## Appendix B. b43-next: the host and the D11 core

This appendix describes the hardware as the host sees it, so that the
operations in a capture can be recognised. Offsets are in bytes from
the start of the D11 core.

### Host and D11

A Broadcom chip is a set of cores on an internal bus, the backplane.
The older chips use the SSB backplane and the others AI, which Linux
calls bcma. On a PCI card the host reaches the backplane through BAR0,
which shows one core at a time: a register in the PCI configuration
space selects the core, and bcma-next or ssb-next moves it. On a SoC
the backplane is part of the CPU's address space. Each core has a
wrapper, a small set of registers that resets the core and gates its
clock. The D11's wrapper also carries the PHY's clock and reset, the
PHY's bandwidth and clock speed, and the G-mode bit.

| Offset | Register |
| --- | --- |
| `0x120`, `0x124` | MAC control and MAC command |
| `0x128`, `0x12C` | Interrupt reason and mask |
| `0x20 + 8 * n` | Interrupt reason and mask of DMA engine n |
| `0x130`, `0x134` | Template RAM: address and data |
| `0x160`, `0x164` | Object window: selector and data |
| `0x170`–`0x17C` | TX status FIFO |
| `0x180`, `0x188` | TSF and beacon interval |
| `0x200` on | DMA engines |
| `0x3E0`, `0x3E6` | PHY version, PHY analog power |
| `0x3FC`, `0x3FE` | PHY register: number and data |
| `0x3F6`, `0x3FA` | Radio register: number and data, up to core revision 23 |
| `0x3D8`, `0x3DA` | Radio register: number and data, from core revision 24 |

MAC control holds the MAC enable, the PSM's run and jump bits and the
operating mode (infrastructure, access point, promiscuous). MAC command
passes commands to the ucode, such as "a beacon template is valid" or
"a queue is ready".

The object window gives access to several memories through one pair of
registers. The selector names the memory in its high half (the ucode's
program, shared memory, scratch registers, hardware registers, the
address match table) and the word in its low half, and can advance
automatically on each access.

The template RAM holds the frames the ucode sends by itself, the
beacon and the probe response.

The host loads the ucode into the PSM through the object window and
starts it. Once the ucode's boot has cleared shared memory and
suspended the MAC, the host writes the initvals, a list of MMIO writes
that comes with the ucode, and then the bsinitvals for the band.

Host and ucode communicate through shared memory. It holds the host
flags that switch features of the ucode, the ucode's soft registers
and counters, the key table, the rate tables and the address match
table. Before the host changes something the ucode is using, it
suspends the MAC: it clears the enable bit in MAC control and waits
for the "MAC suspended" interrupt. This pair appears throughout a
capture.

### DMA

Frames move between the host and the core through DMA engines,
numbered from 0. The layout of an engine's registers and the size of a
descriptor depend on whether the engine is 32-bit or 64-bit.

| Engine | Base in D11 | TX control | RX control | Descriptor |
| --- | --- | --- | --- | --- |
| DMA32 | `0x200 + 0x20 * n` | `+0x00` | `+0x10` | 8 bytes |
| DMA64 | `0x200 + 0x40 * n` | `+0x00` | `+0x20` | 16 bytes |

Each half of an engine has a control register, a ring address, an
index and a status register. The rings are arrays of descriptors in
host memory. A descriptor gives the address and length of one buffer,
with control bits that mark the first and last buffer of a frame,
request an interrupt and mark the end of the ring. The host advances
the TX index past the descriptors it has filled, and the engine
advances the RX status past the buffers it has filled.

On transmit, engines 0 to 3 are the four access categories
(background, best effort, video, voice) and engine 4 carries the
multicast frames sent after a DTIM beacon. On receive, frames arrive
on engine 0.

### The TX and RX headers

Every transmitted buffer starts with a TX header that the host fills
in and the ucode reads, followed by the 802.11 frame. The header tells
the ucode how to send the frame: the rate and its fallbacks with the
PHY control words for each, whether to expect an acknowledgement or
send an RTS first, the encryption key and IV, the frame's position in
an A-MPDU, and a cookie that identifies the frame. For each frame the
ucode later reports a TX status through the FIFO at `0x170`. The
status returns the cookie and says whether the frame was acknowledged,
how many attempts were made and, for an A-MPDU, how many frames the
report covers.

Every received buffer starts with an RX header written by the ucode:
the frame's length, the PHY status words (rate, signal strength,
gains), the MAC status (checksum error, decryption result, key index),
the time of reception and the channel. The frame follows, preceded by
its PLCP header.

The layout of both headers depends on the ucode's revision. b43-next
selects it in `fw_layout.c`, and the structures are in `xmit.h`
(`struct b43_txhdr` for the older ucodes, `struct b43_txhdr_ac` for the
AC ucode, `struct b43_rxhdr_fw4`). A difference in a header between wl
and b43-next is read against those structures (step 8).

### D11 and PHY

The PHY is reached only through the D11 core. A PHY register access is
two MMIO accesses: the register's number written to `0x3FC`, then the
data read or written at `0x3FE`. The PHY version register gives the
PHY's type and revision.

The PHY's larger data sets are tables, reached through PHY registers
of their own: one or two that select a table and an offset, and one or
more that carry the data, with the offset advancing on each access. A
table load therefore appears in a capture as one address write
followed by a long run of data writes.

| PHY family | Table address | Table data |
| --- | --- | --- |
| N, HT | `0x072` | `0x073`, `0x074` |
| LP, LCN | `0x455` | `0x456`, `0x457` |
| AC | `0x00d` (table), `0x00e` (offset) | `0x00f`–`0x011` |

The ucode reaches the PHY's registers too, through SPRs of its own.
The host therefore runs its PHY sequences with the MAC suspended, or
confines them to what the ucode leaves alone.

### D11 and radio

The radio is also reached through the D11 core, by a register number
and a data register as in the table above. On a radio with more than
one RF core, the core is encoded in the upper bits of the register
number. The ucode has its own path to the radio. The host reads the
radio's identity from it at probe.

## Appendix C. b67-next: the 802.11ax cores

The 802.11ax cores integrated in Broadcom's access point SoCs differ
from the cores above in most respects, and b67-next is a separate
driver for them.

### Host and D11

The WLAN is part of the SoC. Each radio is a backplane of its own,
with ChipCommon, an EROM and wrappers as on a PCIe chip, and it
appears in a window of the CPU's address space
(`bcma-next/host_soc_bca.c`). The D11 core has two PSMs, the main one
and a second called PSM-X. Each has its own ucode, initvals and shared
memory. The second has control registers laid out like the first's and
memories of its own in the object window. The firmware set is accordingly two ucodes, two sets of
initvals and the bsinitvals, plus the programs of two
auxiliary processors described below.

### DMA

A selector register maps one of the core's TX queues at a time into a
common window. Each queue has two engines: one fetches the frame's
buffers, and the other takes one descriptor per frame. The rate and
key of a frame are not in its TX header. The ucode looks them up in a
record kept per station, which the driver transfers through a channel
of the SoC's memory-to-memory DMA core. TX statuses are read from a
FIFO.

Received frames arrive in a ring of buffers, one buffer per subframe
of an A-MSDU. Another channel of the memory-to-memory core copies each
frame's PHY status to a second ring and raises its own interrupt. The
platform leaves that core in reset, so the driver has to release it
before anything can be received.

### The TX header and the RX buffer

The TX header (`struct b67_txhdr`) carries what remains once the rates
and the key have moved to the station's record: the control flags, the
chanspec, the cookie, the sequence number, the frame and header
lengths, and the index of the station's record. An RX buffer starts
with the engine's status and flags, followed by an RX header with the
MAC status, the chanspec, the time of reception and a reference to the
frame's entry in the PHY status ring.

### D11 and PHY

The AX-PHY is a core of the backplane with its own address and
wrapper. Its registers are still reached through the D11's PHY port,
but a write is a single 32-bit access that carries both the register
number and the value. Its tables use the same registers as the
AC-PHY's.

Two processors sit beside the PHY, each with a program the driver has
to load: the VASIP, loaded through the AX-PHY core's own window, and
the SMC, loaded through a PHY table. Both are loaded at the first up
and kept across a restart that follows a fatal error of the ucode.

### D11 and radio

The radio is reached through the same pair of D11 registers as on the
later b43 cores, with the RF core encoded in the register number.

### Calibration

The AX-PHY calibrates per chanspec and keeps the results until the
next initialisation. Switching back to a chanspec writes its saved
results again and does not measure. The steps are the idle TSSI, the
TX I/Q and LO calibration and the RX I/Q compensation, and the
`ax_cal` parameter selects how many of them run.

### The 802.11be cores

b67-next also drives the two radios of the BCM6764, core revs 139 and 140,
as 802.11ax ones. [`bcm6764.md`](bcm6764.md) has their state and what the
stock driver does with them. The differences from the above:

- The second PSM is a Cortex-M7 (CM7), loaded and reached through the
  window of the bus. Its shared memory is there too.
- Each station has TX queues of its own, one per TID, which the CM7's
  program puts on the core's contexts. The frame ID has no queue number.
- Data and management frames come in two receive rings. TX statuses are read
  from a ring in memory, as PHY statuses are, and not from a FIFO.
- The microcode hands the beacon's template to the host before each beacon
  and takes it back.
- In place of the VASIP there is a DSP of the PHY, and a second program in a
  PHY table beside the SMC's.
- The PHY init is a list of register writes for each chanspec. The TX and RX
  I/Q results are those of the captured router: nothing is calibrated but
  the converters, the DC offsets, the radio's resistor and RC constant and
  the idle TSSI.

Part of this support was not derived by the method of this guide: some facts
were read from the stock driver's code, and the captures are not published.
[`PROVENANCE.md`](../PROVENANCE.md#bcm6764-core-revs-139-and-140) says which.

## Appendix D. LCN40 on the HP 2230

This appendix follows one value through the whole workflow. During its
bring-up, wl runs the radio's RC calibration and then writes a small
number to radio register `0x40`. The question is where that number
comes from.

### D.1. Start with a known capture

The HP 2230 is a laptop with a BCM43142, a single-band chip with an
LCN40-PHY and a 2065 radio. The reference run in b43-next-traces is
wl's attach and first up on x86, on channel 1 at 20 MHz, taken with
mmiotrace as in step 1. To take a new one, follow step 1 and keep the
board data dump, the driver and tracer versions and the report of
dropped records.

To follow the existing run, set `TRACES` to your checkout of
b43-next-traces and `B43_TOOLS` to b43-tools on branch `vchip`, both as
absolute paths. Start in the root of b43-next with `b43trace` on your
path.

```sh
board=bcm43142-rev1/hp-2230
work=$(mktemp -d)
zcat "$TRACES/$board/traces/mmio-attach/attach.txt.gz" > "$work/attach.txt"
b43trace mmio2ops "$work/attach.txt" -o "$work/attach.ops"
```

Keep the board's `srom.txt` as well. wl does not read every word of
the board data during attach, and the integration test takes the
remaining ones from the dump.

### D.2. Locate the write

This capture has no marks, so use landmarks. The PHY initialisation
lies between wl's write of the channel number to shared memory and its
first MAC enable. Inside it, in order, are the radio's setup with the
RC calibration, the first channel tune with a temperature measurement,
the TX I/Q and LO calibration with the idle TSSI and PAPD, and a final
round of TX power settings. The
[LCN40 suite's README](../test/phy_lcn40/README.md) gives the range of
operations of each phase.

The RC calibration is an engine of the kind Appendix A describes. It
runs three passes, and each pass ends with a poll: a run of reads of
the radio's status register that stops when a done bit comes up. On
this chip a radio read carries `0x200` in the register number and a
write does not, so in the capture the status register is read as
`0x214`, the result register as `0x217`, and the write goes to
`0x040`.

Find the three polls. The first one ends like this.

```
96.709116 #7538     cpu0 RAD.RD addr=0x0214 val=0x0000
96.709133 #7539     cpu0 RAD.RD addr=0x0214 val=0x0010
96.709139 #7540     cpu0 RAD.RD addr=0x0214 val=0x0010
96.709145 #7541     cpu0 RAD.RD addr=0x0217 val=0x0700
96.709151 #7542     cpu0 RAD.RD addr=0x0240 val=0x000c
96.709154 #7543     cpu0 RAD.WR addr=0x0040 val=0x0003
```

The status changes from 0 to `0x10` when the pass is done. wl then
reads `0x217`, which returns `0x0700`, reads register `0x40`, writes 3
to it and reads `0x217` once more. After the second pass it reads
`0x217` again and gets `0x0708`. The values derived from that read
are written later to filter registers of the PHY, which is a different
address space from the radio's.

### D.3. Change the measurement

From one capture, the 3 could be a constant, or it could derive from
the `0x0700`. pmap decides between the two. The whole map of this
board is published in
`$TRACES/$board/read-perturbation/srom-phy-radio/`. To make the part
that concerns this read yourself, build the x86 guest as in step 3 and
map the reads of the result register one by one.

```sh
(
    cd "$B43_TOOLS/pmap" || exit 1
    ./pmap.py qemu-system-x86_64 "$TRACES" "$board" -j 4 \
        --only 'radio:0x217$' --per-read 8
)
```

In `map.tsv`, the rows for the read after the first pass are these.

| Value served for the read | Bits 8–12 | Write to radio `0x40` |
| --- | ---: | ---: |
| `0x0700` (the baseline) | 7 | `0x03` |
| `0x06f7` | 6 | `0x02` |
| `0x0709` | 7 | `0x03` |
| `0x1181` | 17 | `0x0d` |
| `0x02c5` | 2 | `0x1e` |

The write follows the read, so it is not a constant. It does not
change when only the low byte of the read changes, so the code is a
field in the upper byte. Where the field is 6, 7 and 17 the write is
the field minus 4. Where the field is 2 the write is `0x1e`, which is
2 minus 4 kept to five bits.

The same map shows that the read after the second pass moves the
filter registers and leaves radio `0x40` alone. The reads of `0x217`
that wl makes before the first pass and after the write move no PHY or
radio register.

Check each run before using it: the completion poll has to end as in
the baseline, and wl has to reach the same phase. Reject a run in
which the pass never completed.

### D.4. Turn the observation into a test

The rule that fits the five rows is

```c
trim = (((code >> 8) & 0x1f) - 4) & 0x1f;
```

and it is what [the LCN40 driver](../b43-next/phy_lcn40.c) writes
after the first pass. The operations of D.2 and the driver's calls
correspond one to one.

| Operations | Driver |
| --- | --- |
| The reads of `0x214` until bit 4 is set | `b43_radio_wait_value()` on the status register and its done bit |
| One more read of `0x214` | `b43_radio_read_log()` of the status register |
| The read of `0x217` | `b43_radio_read()` of the code register, kept in a variable |
| The read of `0x240` and the write of `0x040` | `b43_radio_maskset()` of register `0x40` with a mask of 0 and the trim as the value |
| The read of `0x217` after the write | `b43_radio_read_log()` of the code register |

The mask of 0 says that nothing of the value read from `0x40` is kept,
which is what the capture shows: wl reads `0x000c` and writes 3.

A rule fitted to data should come with an
observation that would disprove it. Here, a board whose first pass
returns a different code predicts a different write, and a write that
does not match would disprove the rule. Four trials also leave most of
the field's values untried. `--sets` can serve any value you choose
for the read, which is the way to probe the ends of the range.

Keep the computation next to the first pass, before the next pass
reuses the result register. When b43-next and wl disagree on a trial,
compare in this order: the code each one read, the trim each computed,
and the value each wrote. If the codes differ, the read order is
wrong. If the codes agree and the trims differ, the arithmetic is
wrong. If both agree, the fault is in how the value reaches the
register.

### D.5. Run the family and integration tests

Set `K` and `KG` to the kernel's source and prepared build trees and
`TRACE_TOOLS` to the decoder directory used by
[`test/paths.sh`](../test/paths.sh). Use the same shell as in D.1.

```sh
export K KG TRACES TRACE_TOOLS B43_TOOLS
mkdir -p "$work/gate"
(
    cd test/phy_lcn40 || exit 1
    make K="$K" KG="$KG" &&
    GATE_TMP="$work/gate" ./gates.sh --min-block 8 --gap-tol 2
)
(
    cd test/integration || exit 1
    ./hp2230.sh
)
```

The first test compiles the driver's PHY code and serves it the
captured reads. Use the files in `$work/gate` to compare all three
passes and the writes after each. The second test runs the core as
well, from the probe through the first up and a scan. Both use the
same attach capture, so they check different parts of the driver
against one set of measurements.

The current scores are in the
[family suite's README](../test/phy_lcn40/README.md) and the
[integration suite's](../test/integration/README.md). A score is a
summary of tens of thousands of operations, and one wrong write does
not move it visibly, so compare the writes of the RC calibration one
by one.

### D.6. Check on the board

Keep the interface down until the calibration statistics are enabled,
as in step 7. Bring it up once on a fixed channel, save `cal/all`
before a scan or another calibration overwrites it, and find the first
RC pass. Record the code and the write to radio `0x40` together. If
the statistics lack either value, take a trace of that pass. Make the
same comparison on a fresh capture of wl, using each run's own code to
predict its write.

For an independent check, use a second board with the same chip, or a
fresh cold run whose first code differs from the one the rule was
fitted on. Write the prediction down before reading the write. Check
that the RC pass actually ran, since a warm restart can reuse the
previous codes.

The [hardware report](driver-status.md) records what has been tested
on the board and what is still open. Keep the independent check of
this formula in the todo until both the code and the corresponding
write have been recorded on hardware.

## Glossary

### Drivers and the project

| Term | Meaning in this guide |
| --- | --- |
| wl | Broadcom's closed driver that runs on the host and programs the chip itself. The "hybrid" wl is the x86 build distributed as broadcom-sta. |
| dhd | Broadcom's host driver for FullMAC chips. It loads a firmware onto the chip and exchanges commands and frames with it. |
| FullMAC, dongle | A chip that runs its own firmware on an ARM core. The firmware, not the host, programs the wireless core. |
| b43 | The open Linux driver for the older Broadcom chips, written from specifications of an early wl. "Upstream b43" is the one in the Linux tree. |
| b43-next | The driver this guide is about, which continues from b43. |
| b67-next | The companion driver for the 802.11ax cores. |
| brcmsmac | An open Linux driver that Broadcom derived from an old wl. |
| bcma, ssb | The Linux drivers for the two kinds of backplane. bcma-next and ssb-next are b43-next's copies. |
| mac80211, cfg80211 | The Linux kernel's wireless stack, on which b43-next sits. |
| hostapd, iw | The Linux programs that run an access point and configure a wireless interface. |
| Family | The PHY types that share a driver file and a test suite: G, N, LP, LCN, LCN40, HT, AC, AX. |
| Family todo | The file in `docs/` that lists a family's open items with their evidence. |
| PHY operations | The table of functions through which the driver's core calls a PHY family. |
| Suite, harness | A family's tests under `test/`. The harness compiles the driver's PHY code in userspace and runs it against a capture. |
| Oracle | The source of the answers to the driver's reads in a test: the capture, or the virtual board. |
| Gate | A window of a capture with a score, checked by `gates.sh`. |
| Retrace | Going through inherited code again, comparing it with a capture. |
| capture-ref | A generated marker in a code comment that names the capture and the operations a function accounts for. |

### The chip

| Term | Meaning in this guide |
| --- | --- |
| Backplane | The chip's internal bus, to which its cores are attached. SSB is the older kind and AI the newer. |
| Core | One functional block on the backplane, with an ID and a revision. |
| Wrapper, agent | The registers beside a core that reset it and gate its clock. |
| EROM | The table in the chip that lists its cores, their addresses and their wrappers. |
| ChipCommon | The core that holds chip-wide functions: identification, clocks, GPIO, access to the board data. |
| PMU | The power management unit, which controls the chip's regulators and PLLs. |
| GCI | The global coexistence interface, a core for chip-level control signals. |
| D11 | The wireless MAC core. |
| PSM | The processor inside D11 that runs the ucode. PSM-X is the second one on the 802.11ax cores. |
| ucode | The microcode the PSM runs. It handles the time-critical parts of the protocol. |
| initvals, bsinitvals | Lists of register writes shipped with the ucode. The host applies the first after loading the ucode and the second for the band in use. |
| SPR | A special purpose register of the PSM, through which the ucode reaches the core's hardware. |
| SHM | Shared memory, through which the host and the ucode exchange data. |
| Object window | The pair of D11 registers through which the host reaches shared memory and the core's other memories. |
| Template RAM | The memory holding frames the ucode sends by itself, such as the beacon. |
| Address match table | The table of MAC addresses the receiver compares incoming frames with. |
| TSF | The 802.11 timing synchronisation function: the core's microsecond clock. |
| MAC suspend | Stopping the ucode's protocol work so the host can change state the ucode uses. |
| DMA engine, ring, descriptor | The mechanism that moves frames between host memory and the core. A ring is an array of descriptors, each naming one buffer. |
| FIFO | A queue inside the core. TX frames wait in one per engine, and TX statuses are read from one. |
| TX header, RX header | The structure before each frame in a DMA buffer. The host writes the first for the ucode, and the ucode writes the second for the host. |
| TX status | The ucode's report on a transmitted frame. |
| Cookie | The frame ID the host puts in the TX header and gets back in the TX status. |
| PHY | The baseband processor. |
| PHY table | A block of PHY data reached through an address register and data registers. |
| Radio | The RF circuitry, with a register space of its own. |
| RF core, chain | One transmit and receive path of a radio. A MIMO radio has several. |
| VASIP, SMC | Two auxiliary processors beside the AX-PHY, each with a program the driver loads. |
| Watchdog | The driver's periodic housekeeping, which among other things runs the periodic calibration. |
| MPC | wl's setting that powers the core down while the interface is idle. |

### Radio and calibration

| Term | Meaning in this guide |
| --- | --- |
| Calibration | A measurement the chip takes of one of its own errors, and the correction written as a result. |
| AFE | The analog front end: the converters between the PHY's samples and the radio's signals. |
| ADC, DAC | Analog-to-digital and digital-to-analog converters. |
| PA, LNA | The power amplifier on transmit and the low-noise amplifier on receive. |
| FEM | A front-end module: an external part that combines amplifiers and the antenna switch. |
| TR switch | The switch that connects the antenna to the transmitter or to the receiver. |
| I, Q | The two components of the baseband signal. |
| LO | The local oscillator, the carrier the mixers use. LO leakage is carrier that reaches the output. |
| PLL, VCO | The synthesizer that generates the channel's frequency, and its oscillator. |
| Tune | Programming the radio and the PHY for a channel. |
| Tone | A sine wave the PHY plays for a calibration to measure. |
| Loopback | Routing the transmitter's output to the receiver or to a detector inside the chip. |
| TSSI | The reading of the transmit power detector. |
| RSSI | The received signal strength, and the detectors that measure it. |
| PAPD | Predistortion of the samples to compensate the power amplifier's compression. |
| CRS | Carrier sense: the receiver's decision that a signal is present. |
| Override | A register that forces a signal the hardware normally controls by itself. |
| Engine | A hardware block that carries out a measurement or a search when started. |
| Poll | Repeated reads of a register while waiting for a bit to change. |
| Read-modify-write | A read of a register followed by a write of the same register with some bits changed. |

### Board data

| Term | Meaning in this guide |
| --- | --- |
| SROM | The serial ROM beside the chip that holds the board data. Its layout has a revision. |
| OTP | One-time programmable memory inside the chip, used for the same purpose. |
| NVRAM | On routers, the list of `key=value` variables in flash that holds the board data. |
| Board flags | Bits in the board data that describe how the board is built. |
| CFE, ATAGS, TRX | The boot loader of many Broadcom routers, the ARM boot parameters and a firmware image format. They come up when booting a router's kernel in QEMU. |
| vermagic | The string in a kernel module that names the kernel version and build options it was compiled for. A kernel refuses a module whose vermagic differs from its own. |
| BSP | Board support package: the kernel tree and platform code a chip vendor supplies for a SoC, from which router vendors build their firmware. |
| GPL release | The source archive a router vendor publishes, which contains the BSP's kernel tree as its firmware was built from it. |

### 802.11

| Term | Meaning in this guide |
| --- | --- |
| Station, access point (AP) | The two roles in a network. |
| BSS | The network an access point runs. |
| Beacon | The frame an access point sends periodically to announce its network. |
| DTIM | The beacons after which an access point sends buffered multicast frames. |
| Scan, association | Looking for networks, and joining one. |
| Channel, band | A channel is a frequency. The bands are 2.4 GHz and 5 GHz. |
| Chanspec | Broadcom's channel specification: band, width and the position of the primary channel. |
| Legacy, HT, VHT, HE rates | The rate sets of 802.11a/b/g, 802.11n, 802.11ac and 802.11ax. |
| PLCP | The header the PHY puts before each frame, giving its rate and length. |
| FCS | The checksum at the end of a frame. |
| ACK, RTS, CTS | Short control frames: the acknowledgement, and the exchange that reserves the air before a frame. |
| A-MPDU, A-MSDU | Two ways of sending several frames in one transmission. |
| Block ack | The acknowledgement of an A-MPDU, and the session that sets it up. |
| WMM, access category, TXOP | Quality of service: four traffic classes with different priorities, and the time a station may hold the air. |
| TKIP, CCMP | Encryption protocols. Hardware encryption is the core applying them. |
| DFS, CAC | On some 5 GHz channels a device must detect radar. Before using such a channel it listens for a set time, the channel availability check. |

### Tracing and emulation

| Term | Meaning in this guide |
| --- | --- |
| Capture, trace | A recording of the accesses a driver made to the chip, with the values returned. |
| Operation (op) | One decoded access: a read or write of a register, with its kind, address and value. |
| Segment | One part of a capture, cut at a mark or a channel change. |
| MARK | A record a capture script inserts so the stream can be cut into segments. |
| Attach | The driver's first probe and setup of a device. |
| Up, down | Bringing the interface up or down. |
| Cold, hot | A cold bring-up follows a fresh load of the driver. A hot one follows a down with the driver still loaded. |
| MMIO | Memory-mapped I/O: registers accessed as memory. |
| BAR0, BAR2 | Memory regions of a PCI device. BAR0 reaches the chip's registers. |
| Window | For MMIO, the range of chip addresses currently visible through a BAR. For a comparison, a range of operations. |
| mmiotrace | The Linux kernel's tracer of a driver's MMIO accesses. |
| kprobes | The Linux kernel's mechanism for hooking functions at run time. |
| Hook | A point where a tracer intercepts a function of the driver. |
| VFIO | The Linux mechanism for passing a PCI device to a virtual machine. |
| QEMU, guest | The emulator, and the system running inside it. |
| TCG, icount | QEMU's software CPU, and its mode in which virtual time advances with the number of instructions executed. |
| Replay | Answering a driver's reads with the values recorded in a capture. |
| Virtual board | The QEMU device and backend that present a board to the driver and answer from a replay. |
| Virtual chip | The model of the D11 core that runs the real ucode. |
| Virtual air | The simulated medium on which the virtual chip and a scripted peer exchange frames. |
| pmap | The perturbation map: which writes change when one read is changed. |
| Input, output | In pmap, a register the driver reads, and the sequence of values it writes to one register. |
| Baseline, trial | An unmodified run, and a run with one input changed. |
| vboard | A suite's script that runs wl on the virtual board as a variant of the real one. |
| Block, score | In a comparison, a stretch where the two streams run in parallel, and the fraction of operations that match (step 7). |

## Links

The repositories:

- [aleferri/b43-next](https://github.com/aleferri/b43-next): the driver,
  its suites and its docs;
- [aleferri/b43-next-traces](https://github.com/aleferri/b43-next-traces):
  the captures and the board data, one directory per chip and board;
- [aleferri/b43-next-trace-tools](https://github.com/aleferri/b43-next-trace-tools):
  the tracers (`device/`, `src/efw-*`) and the `b43trace` package;
- [aleferri/b43-tools, branch `vchip`](https://github.com/aleferri/b43-tools/tree/vchip):
  QEMU's `bcm-board` and the SoC machines, the virtual chip, pmap,
  `capture/`, the assembler, the macro assembler and the disassembler;
- [aleferri/b43-ac-wip](https://github.com/aleferri/b43-ac-wip): where
  the AC-PHY port started; its `router-data/` holds the captures that
  the AC-PHY's capture-ref markers name.

In this tree:

- [`PROVENANCE.md`](../PROVENANCE.md): what the driver comes from;
- [`test/README.md`](../test/README.md) and each suite's README: how
  b43-next is measured;
- [`driver-status.md`](driver-status.md) and the family todos
  (`*-retrace-todo.md`);
- [`ucode42/`](ucode42/00-INDEX.md): the D11 ucode of core revision 42,
  its formats, the interpreter and the timetable of host and ucode;
- [`crs-min-power.md`](crs-min-power.md) and
  [`txlpf-formula.md`](txlpf-formula.md): two derivations, one from the
  wl object's data and the captures, one from the captures alone.

The tools' own documentation:

- b43-next-trace-tools: `README.md`, `device/wl-diag/README.md`,
  `device/wl-mmio-trap/README.md`, the head of each script in
  `device/wl-capture-scripts/`, `src/efw-monitor-dbg/README.md`,
  `src/efw-bpdump/README.md`;
- b43-tools: `qemu/README.md` and `qemu/<board>.md`,
  `interpreter/README.md` and `interpreter/STATUS.md`, `pmap/README.md`,
  `capture/README.md`, `macroassembler/README.md`, `assembler/README`.

Outside:

- brcmsmac, in Linux's
  `drivers/net/wireless/broadcom/brcm80211/brcmsmac/`;
- [OpenFWWF](https://github.com/fullstory/openfwwf): a free ucode for
  an early core revision, from which `cond.py` takes the names of the
  external conditions;
- [flatstik/b43-open-ucode](https://github.com/flatstik/b43-open-ucode):
  the clean-room open ucode for core revisions 42 and 30
  ([Sources and scope](#sources-and-scope-of-the-comparison)).
