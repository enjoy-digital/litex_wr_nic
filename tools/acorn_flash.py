#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Update the SQRL Acorn's SPI flash over PCIe, through the running design.

Needs an image built with acorn_liteeth_nic.py --with-spi-flash (loaded once over JTAG, or flashed).
On the host the Acorn is plugged in, as root (BAR0 through sysfs), with tang_flash.py next to this
file:

    python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv build/<running>/csr.csv --info
    python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv build/<running>/csr.csv \\
        --bin build/<new>/gateware/sqrl_acorn_operational.bin --reload

Multiboot layout: a fallback image at 0, which the FPGA always starts from and which jumps to the
operational image at 0x400000. An operational image that is missing or bad (CRC error, watchdog)
makes the FPGA run the fallback one, which has the same flash access: updates only write the
operational image, so an interrupted or wrong one is repaired over PCIe too.

--fallback installs the fallback image (build/<image>/gateware/sqrl_acorn_fallback.bin), once, on a
flash that has none (e.g. a single image at 0). It is written last, after the operational image was
verified. An interruption while it is written leaves a board that only JTAG recovers: use an image
known to work on this board, and --dump first to keep the previous contents.
"""

import argparse
import os
import sys
import time

from tang_flash import PCIeBAR, SPIFlash, write_flash, reload_pcie

OPERATIONAL_OFFSET = 0x00400000
REGION_SIZE        = 0x00400000 # Per image.
DUMP_SIZE          = 0x00800000 # Both images.
DIVISOR            = 20         # 6.25 MHz SCK at sys = 125 MHz.

# 7-Series Bitstreams (UG470) ----------------------------------------------------------------------

SYNC        = bytes.fromhex("aa995566")
REG_CMD     = 0x04
REG_IDCODE  = 0x0c
REG_WBSTAR  = 0x10
REG_TIMER   = 0x11
REG_BOOTSTS = 0x16
CMD_IPROG   = 0x0f

BOOTSTS_BITS = ["valid", "fallback", "iprog", "watchdog timeout", "IDCODE error", "CRC error",
    "wrap error", "HMAC error"]

class BitstreamError(Exception):
    pass

def parse_bitstream(data):
    """Boot settings of a raw bitstream (.bin): {iprog, wbstar, timer, idcode}. Reads the type 1
    writes from the sync word up to the IDCODE."""
    sync = data[:256].find(SYNC)
    if sync < 0 or data[:16] != b"\xff"*16:
        raise BitstreamError("no 7-Series bitstream (raw .bin expected)")
    info  = dict(iprog=False, wbstar=0, timer=0, idcode=None)
    words = [int.from_bytes(data[i:i + 4], "big") for i in range(sync + 4, min(len(data) - 3, 1024), 4)]
    n = 0
    while n < len(words) and info["idcode"] is None:
        word  = words[n]
        count = word & 0x7ff
        if (word >> 27) == 0b00110: # Type 1 write.
            reg = (word >> 13) & 0x1f
            if count and n + 1 < len(words):
                value = words[n + 1]
                if reg == REG_CMD and value == CMD_IPROG:
                    info["iprog"] = True
                elif reg in (REG_WBSTAR, REG_TIMER, REG_IDCODE):
                    info[{REG_WBSTAR: "wbstar", REG_TIMER: "timer", REG_IDCODE: "idcode"}[reg]] = value
            n += count
        n += 1
    if info["idcode"] is None:
        raise BitstreamError("no IDCODE in the bitstream")
    return info

def is_fallback(info):
    return info["iprog"] and info["wbstar"] == OPERATIONAL_OFFSET

def describe(data):
    if data[:1024] == b"\xff"*len(data[:1024]):
        return "blank"
    try:
        info = parse_bitstream(data)
    except BitstreamError as e:
        return str(e)
    kind = (f"fallback image, jumps to 0x{info['wbstar']:06x}" if info["iprog"] else
        "operational image (watchdog)" if info["timer"] else "plain image")
    return f"{kind}, IDCODE 0x{info['idcode']:08x}"

def check_image(data, idcode, fallback):
    """Refuse a file that would not boot from its place in the flash."""
    info = parse_bitstream(data)
    # The top 4 bits are the silicon revision.
    if (info["idcode"] ^ idcode) & 0x0fffffff:
        raise BitstreamError(f"built for IDCODE 0x{info['idcode']:08x}, this FPGA is 0x{idcode:08x}")
    if len(data) > REGION_SIZE:
        raise BitstreamError(f"{len(data)} bytes, more than the {REGION_SIZE} of an image")
    if fallback and not is_fallback(info):
        raise BitstreamError("not a fallback image (use sqrl_acorn_fallback.bin)")
    if not fallback and (info["iprog"] or info["wbstar"] or not info["timer"]):
        raise BitstreamError("not an operational image (use sqrl_acorn_operational.bin)")

# Acorn --------------------------------------------------------------------------------------------

def icap_read(bus, addr, timeout=1.0):
    """Read a configuration register through the image's ICAPE2."""
    regs = bus.regs
    def wait_done(value):
        t = time.time()
        while regs.icap_done.read() & 1 != value:
            if time.time() - t > timeout:
                raise TimeoutError("no answer from the ICAP")
    regs.icap_read.write(0)
    wait_done(0) # The FSM restarts on the slow ICAP clock: done of a previous read may still be set.
    regs.icap_addr.write(addr)
    regs.icap_read.write(1)
    wait_done(1)
    value = regs.icap_data.read()
    regs.icap_read.write(0)
    return value

def boot_status(value):
    """BOOTSTS: the last configuration (0) and the one before it (1)."""
    return [", ".join(name for bit, name in enumerate(BOOTSTS_BITS) if (value >> (8*n + bit)) & 1)
        or "-" for n in range(2)]

class AcornFlash(SPIFlash):
    def __init__(self, bus):
        SPIFlash.__init__(self, bus, name="spiflash", divisor=DIVISOR)

    def check(self):
        """JEDEC ID, or an error when this is not a flash of 16 MB or more that accepts writes."""
        jid = self.jedec_id()
        if jid in (0x000000, 0xffffff) or not 0x18 <= (jid & 0xff) <= 0x20:
            raise RuntimeError(f"unexpected SPI flash answer (JEDEC ID 0x{jid:06x})")
        if self.status() & 0b11100:
            raise RuntimeError("the SPI flash is write protected (block protect bits set)")
        return jid

def update(flash, idcode, operational=None, fallback=None):
    """Check then write the operational image, then the fallback one. Raises before any write when
    the flash would not boot with the result."""
    if operational is not None:
        check_image(operational, idcode, fallback=False)
    if fallback is not None:
        check_image(fallback, idcode, fallback=True)
    else:
        at_0 = flash.read(0, 1024)
        try:
            present = is_fallback(parse_bitstream(at_0))
        except BitstreamError:
            present = False
        if not present:
            raise BitstreamError(f"no fallback image at 0 in the flash ({describe(at_0)}): the "
                "operational image would not be started, install one with --fallback")
    for name, data, offset in (("Operational", operational, OPERATIONAL_OFFSET),
                               ("Fallback",    fallback,    0)):
        if data is None:
            continue
        print(f"{name} image at 0x{offset:06x}, {len(data)} bytes.")
        if not write_flash(flash, data + b"\xff"*(-len(data) % 4), offset):
            raise RuntimeError(f"{name.lower()} image: the read-back differs, do not reload or power cycle")

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pcie",     required=True, help="The Acorn's PCI address (e.g. 0000:05:00.0).")
    parser.add_argument("--csr-csv",  required=True, help="csr.csv of the running image.")
    parser.add_argument("--info",     action="store_true", help="Show the flash contents and the boot status (default).")
    parser.add_argument("--dump",     default=None,  help="Save the first 8 MB of the flash (both images) to a file first.")
    parser.add_argument("--bin",      default=None,  help="Operational image to write at 0x400000 (sqrl_acorn_operational.bin).")
    parser.add_argument("--fallback", default=None,  help="Fallback image to write at 0 (sqrl_acorn_fallback.bin).")
    parser.add_argument("--reload",   action="store_true", help="Reload the FPGA from the flash at the end (NIC driver unloaded).")
    args = parser.parse_args()

    if args.reload and os.path.exists(f"/sys/bus/pci/devices/{args.pcie}/driver"):
        sys.exit(f"--reload: unload the NIC driver first ({args.pcie} is bound to a driver).")
    images = {name: None if path is None else open(path, "rb").read()
        for name, path in (("operational", args.bin), ("fallback", args.fallback))}

    bus = PCIeBAR(args.pcie, args.csr_csv)
    if not all(hasattr(bus.regs, r) for r in ("spiflash_master_rxtx", "icap_addr", "reload_reconfig")):
        sys.exit("The running image has no SPI flash access (build it with --with-spi-flash).")
    if bus.regs.ctrl_scratch.read() == 0xffffffff:
        sys.exit("No answer from the board (device disabled or link down).")
    try:
        idcode = icap_read(bus, REG_IDCODE)
        flash  = AcornFlash(bus)
        jid    = flash.check()
        boot   = boot_status(icap_read(bus, REG_BOOTSTS))
        print(f"FPGA IDCODE 0x{idcode:08x}, last boot: {boot[0]}, previous: {boot[1]}")
        print(f"SPI flash JEDEC ID 0x{jid:06x}")
        for offset in (0, OPERATIONAL_OFFSET):
            print(f"0x{offset:06x}: {describe(flash.read(offset, 1024))}")
        if args.dump is not None:
            t = time.time()
            with open(args.dump, "wb") as f:
                for offset in range(0, DUMP_SIZE, 64*1024):
                    f.write(flash.read(offset, 64*1024))
            print(f"Saved {DUMP_SIZE} bytes to {args.dump} ({time.time() - t:.0f} s).")
        if any(data is not None for data in images.values()):
            update(flash, idcode, **images)
    except (BitstreamError, RuntimeError, TimeoutError) as e:
        sys.exit(f"Error: {e}.")
    if args.reload:
        print("Reloading the FPGA from the flash.")
        sys.exit(0 if reload_pcie(bus, args.pcie) else 1)
    bus.close()

if __name__ == "__main__":
    main()
