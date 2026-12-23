#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""
Write b67's firmware files from a dongle firmware image of Broadcom's, or from
the wl.ko of a BCM6764 router.

    scripts/b67-fwcutter.py rtecdc.bin|wl.ko OUTDIR

A dongle image is recognised by its MD5, a wl.ko is an ELF file and its images
are found by their symbols: it must not be stripped. The files go to OUTDIR,
to be installed in /lib/firmware/b67/. Each dongle image of the table was
checked against the accesses of its own firmware at its boot: the ucodes are
what the firmware loads through the object window, the initvals the records it
writes after them, in the order initvals, initvalsx, bsinitvals. The files of
wl.ko 17.10.369.61 were checked against what it writes on a Cudy WR3600E
(docs/bcm6764.md).

In the image an initvals table is little-endian records of a u16 offset, a
u16 size and a u32 value, closed by offset 0xffff. A b67 file is the header
of b67_fw_header, then the ucode's 32-bit words as the dongle image has them,
the words of an image of wl.ko in big-endian, or the initvals records as
b67_write_initvals() reads them.
"""

import hashlib
import os
import struct
import sys

IV_32BIT = 0x8000

# Of each image: the ucodes (offset, bytes) and the initvals tables (offset)
IMAGES = {
    # BCM4366c0 10.10.122.309 (r673690), FWID 01-ec09f002, ucode 1128.13905:
    # /etc/wlan/dhd/4366c0/rtecdc.bin of the Askey RTV1907
    "a9c40bf93110a8a0f548ffe3579e1a7f": {
        "name": "BCM4366c0 10.10.122.309",
        "ucode": {
            "ucode65": (0xa0e98, 0xa888),
            "ucodex65": (0xab720, 0x21e0),
        },
        "iv": {
            "ac33initvals65": 0x7d244,
            "ac33initvalsx65": 0x7ee1c,
            "ac33bsinitvals65": 0x7cfac,
        },
    },
}


# The images of the BCM6764's radios in wl.ko, by their symbols; a file has the
# symbol's name without "d11". The words are what is written to the ucode
# memory, to PHY table 0xed (SMC) or 0xec (WAR engine) in 32-bit cells, and to
# the memories of the CM7 (smac), the CM4 (mlo) and the PHY DSP.
WL_WORDS = [
    "d11ucode_mu139", "d11ucode_mu140",
    "d11smc_rev134", "d11wareng_v7d1",
    "d11smac_instr_mu139", "d11smac_data_mu139",
    "d11smac_instr_mu140", "d11smac_data_mu140",
    "d11mlo_instr_mu139", "d11mlo_data_mu139",
    "d11mlo_instr_mu140", "d11mlo_data_mu140",
    "phydsp_11be_2x2_itcm",
]
WL_IV = [
    "d11ax138initvals139", "d11ax138initvalsx139", "d11ax138bsinitvals139",
    "d11ax136initvals140", "d11ax136initvalsx140", "d11ax136bsinitvals140",
]


def header(kind, size):
    return struct.pack(">BBxxI", ord(kind), 1, size)


def ucode(image, off, size):
    if size % 4 or off + size > len(image):
        raise ValueError(f"ucode at {off:#x}: {size} bytes out of the image")
    return header("u", size) + image[off:off + size]


def words(data):
    n, rest = divmod(len(data), 4)
    if not n or rest:
        raise ValueError(f"{len(data)} bytes are not 32-bit words")
    return header("u", len(data)) + \
        struct.pack(f">{n}I", *struct.unpack(f"<{n}I", data))


def elf_symbols(image):
    """The data symbols of a 32-bit little-endian ELF file: (offset, bytes)"""
    if image[4:6] != b"\x01\x01":
        raise ValueError("not a 32-bit little-endian ELF file")
    shoff, = struct.unpack_from("<I", image, 0x20)
    shentsize, shnum = struct.unpack_from("<HH", image, 0x2e)
    sections = [struct.unpack_from("<10I", image, shoff + i * shentsize)
                for i in range(shnum)]
    symbols = {}
    for _, kind, _, _, off, size, link, _, _, entsize in sections:
        if kind != 2:   # SHT_SYMTAB
            continue
        names = sections[link][4]
        for pos in range(off, off + size, entsize):
            name, value, length, info, _, index = \
                struct.unpack_from("<IIIBBH", image, pos)
            if info & 0xf != 1 or not 0 < index < shnum:   # STT_OBJECT
                continue
            start = names + name
            name = image[start:image.index(b"\0", start)].decode("latin-1")
            symbols[name] = (sections[index][4] + value, length)
    return symbols


def cut_wl(image):
    symbols = elf_symbols(image)
    missing = [n for n in WL_WORDS + WL_IV if n not in symbols]
    if missing:
        raise ValueError("no symbols " + ", ".join(missing))
    files = {}
    for name in WL_WORDS:
        off, size = symbols[name]
        files[name.removeprefix("d11")] = words(image[off:off + size])
    for name in WL_IV:
        off, size = symbols[name]
        files[name.removeprefix("d11")] = initvals(image[:off + size], off)
    return files


def initvals(image, off):
    out = []
    while True:
        addr, size, value = struct.unpack_from("<HHI", image, off)
        off += 8
        if addr == 0xffff:
            break
        if addr >= 0x1000 or size not in (2, 4) or \
           (size == 2 and value > 0xffff):
            raise ValueError(f"initvals record at {off - 8:#x}: "
                             f"{addr:#x}/{size}/{value:#x}")
        if size == 4:
            out.append(struct.pack(">HI", addr | IV_32BIT, value))
        else:
            out.append(struct.pack(">HH", addr, value))
    return header("i", len(out)) + b"".join(out)


def main():
    if len(sys.argv) != 3:
        sys.exit(f"usage: {sys.argv[0]} rtecdc.bin|wl.ko OUTDIR")
    with open(sys.argv[1], "rb") as f:
        image = f.read()
    if image.startswith(b"\x7fELF"):
        try:
            files = cut_wl(image)
        except (ValueError, struct.error) as e:
            sys.exit(f"{sys.argv[1]}: {e}")
        print("wl.ko, BCM6764")
    else:
        md5 = hashlib.md5(image).hexdigest()
        desc = IMAGES.get(md5)
        if desc is None:
            sys.exit(f"{sys.argv[1]}: unknown image (MD5 {md5})")
        files = {n: ucode(image, *u) for n, u in desc["ucode"].items()}
        files.update({n: initvals(image, o) for n, o in desc["iv"].items()})
        print(desc["name"])

    os.makedirs(sys.argv[2], exist_ok=True)
    for name, data in files.items():
        path = os.path.join(sys.argv[2], name + ".fw")
        with open(path, "wb") as f:
            f.write(data)
        print(f"  {path}: {len(data)} bytes")


if __name__ == "__main__":
    main()
