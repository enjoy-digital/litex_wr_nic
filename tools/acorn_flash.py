#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Update the SQRL Acorn's SPI flash over PCIe, through the running design.

Needs an image built with acorn_liteeth_nic.py --with-spi-flash (loaded once over JTAG, or flashed).
On the host the Acorn is plugged in, as root (BAR0 through sysfs), with spi_flash.py next to this
file:

    python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv build/<running>/csr.csv
    python3 tools/acorn_flash.py --pcie 0000:05:00.0 --csr-csv build/<running>/csr.csv \\
        --bin build/<new>/gateware/sqrl_acorn_operational.bin --reload

Without --bin/--fallback it only shows the flash contents and the boot status.

Multiboot layout: a fallback image at 0, which the FPGA always starts from and which jumps to the
operational image at 0x400000. An operational image that is missing or does not configure (CRC
error, watchdog) makes the FPGA run the fallback one, which has the same flash access: updates only
write the operational image, so an interrupted one is repaired over PCIe too. An image that
configures but does not work on PCIe is not detected: it needs JTAG.

--fallback installs the fallback image (build/<image>/gateware/sqrl_acorn_fallback.bin), once, on a
flash that has none (e.g. a single image at 0). It is written last, after the operational image was
verified. While it is written the flash has no boot image: do not power cycle or reload before the
tool ends, and rerun the same command if it was interrupted. Use an image known to work on this
board, --dump first to keep the previous contents (JTAG restores them), and a terminal that survives
a lost connection (tmux).

Files and flash contents are checked with the bitstream's own CRC. Images built without
--with-spi-flash are refused (--force accepts them): the flash could then only be updated over JTAG.
"""

import argparse
import os
import struct
import sys
import time

from spi_flash import PCIeBAR, SPIFlash, Uninterrupted, write_flash, reload_pcie

OPERATIONAL_OFFSET = 0x00400000
REGION_SIZE        = 0x00400000 # Per image.
DUMP_SIZE          = 0x00800000 # Both images.
DIVISOR            = 20         # 6.25 MHz SCK at sys = 125 MHz.
READ_SIZE          = 0x00080000
RELOAD_TIMEOUT     = 15.0       # 1 s delay, 2 s watchdog, 1.4-2.1 s x1 load of the fallback, margin.

# 7-Series Bitstreams (UG470) ----------------------------------------------------------------------

SYNC        = bytes.fromhex("aa995566")
REG_CRC     = 0x00
REG_CMD     = 0x04
REG_IDCODE  = 0x0c
REG_AXSS    = 0x0d
REG_WBSTAR  = 0x10
REG_TIMER   = 0x11
REG_BOOTSTS = 0x16
CMD_RCRC    = 0x07
CMD_DESYNC  = 0x0d
CMD_IPROG   = 0x0f

PCI_ID          = (0x10ee, 0xe021) # litex_nic images.
IDENTIFIER_ADDR = 0x800            # In BAR0, one character per 32-bit word.
IDENTIFIER_SIZE = 128

FLASH_ACCESS_ID = 0x4c58464c # USR_ACCESS of the --with-spi-flash images (acorn_liteeth_nic.py).

BOOTSTS_BITS = ["valid", "fallback", "iprog", "watchdog timeout", "IDCODE error", "CRC error",
    "wrap error", "HMAC error"]
BOOTSTS_FALLBACK = 0b00000010
BOOTSTS_ERRORS   = 0b11111000

LOAD_RATE      = 16e6*4/8    # B/s, SPI x4 at CONFIGRATE 16.
TIMER_FREQ     = 65e6/256    # Configuration watchdog.
TIMER_CFG_MON  = 1 << 30
WATCHDOG_USAGE = 0.7         # Load time/watchdog time at most (both from the same oscillator).

class BitstreamError(Exception):
    pass

def _crc_table(bits):
    table = []
    for value in range(1 << bits):
        for _ in range(bits):
            value = (value >> 1) ^ (0x82f63b78 if value & 1 else 0)
        table.append(value)
    return table

# CRC-32C over each written word (32 bits) and its register address (5 bits), LSB first.
_CRC5 = _crc_table(5)
_CRC8 = [_crc_table(8)]
for _ in range(3):
    _CRC8.append([(c >> 8) ^ _CRC8[0][c & 0xff] for c in _CRC8[-1]])

def parse_bitstream(data):
    """Boot settings of a raw bitstream (.bin): {iprog, wbstar, timer, idcode, usr_access, end}. Runs
    through its packets as the FPGA does and checks its CRCs; `end` is the offset after the final
    DESYNC, or None when the data stops before it."""
    sync = data[:256].find(SYNC)
    if sync < 0 or data[:16] != b"\xff"*16:
        raise BitstreamError("no 7-Series bitstream (raw .bin expected)")
    info  = dict(iprog=False, wbstar=0, timer=0, idcode=None, usr_access=None, end=None)
    names = {REG_WBSTAR: "wbstar", REG_TIMER: "timer", REG_IDCODE: "idcode", REG_AXSS: "usr_access"}
    base  = sync + 4
    count = (len(data) - base)//4
    words = struct.unpack_from(f">{count}I", data, base)
    crc8_0, crc8_1, crc8_2, crc8_3 = _CRC8
    n = reg = crc = 0
    while n < count:
        word = words[n]
        n   += 1
        if (word >> 29) == 0b001:   # Type 1 packet.
            reg  = (word >> 13) & 0x1f
            size = word & 0x7ff
        elif (word >> 29) == 0b010: # Type 2 packet (same register).
            size = word & 0x7ffffff
        else:
            continue
        if (word >> 27) & 0b11 != 0b10 or size == 0: # Writes only.
            continue
        if n + size > count:
            break
        value = words[n]
        if reg == REG_CRC:
            if value != crc:
                raise BitstreamError(f"corrupted bitstream (CRC error at 0x{base + 4*n:06x})")
            crc = 0
        else:
            for w in words[n:n + size]:
                w  ^= crc
                w   = (crc8_3[w & 0xff] ^ crc8_2[(w >> 8) & 0xff] ^ crc8_1[(w >> 16) & 0xff] ^
                    crc8_0[w >> 24])
                crc = _CRC5[(w ^ reg) & 0x1f] ^ (w >> 5)
        if reg in names:
            info[names[reg]] = value
        elif reg == REG_CMD:
            if value == CMD_IPROG:
                info["iprog"] = True
            elif value == CMD_RCRC:
                crc = 0
            elif value == CMD_DESYNC:
                info["end"] = base + 4*(n + 1)
                break
        n += size
    return info

def is_fallback(info):
    return info["iprog"] and info["wbstar"] == OPERATIONAL_OFFSET

def is_operational(info):
    return not info["iprog"] and info["wbstar"] == 0 and bool(info["timer"] & TIMER_CFG_MON)

def has_flash_access(info):
    return info["usr_access"] == FLASH_ACCESS_ID

def describe(info):
    """One line for an image read by read_image."""
    if isinstance(info, str):
        return info
    kind = (f"fallback image, jumps to 0x{info['wbstar']:06x}" if info["iprog"] else
        "operational image" if is_operational(info) else "plain image")
    state = "INCOMPLETE" if info["end"] is None else f"{info['end']} bytes, CRC OK"
    return f"{kind}, {state}, {'with' if has_flash_access(info) else 'without'} flash access"

def is_complete(info):
    return not isinstance(info, str) and info["end"] is not None

def check_image(data, idcode, fallback, force=False):
    """Refuse a file that would not boot from its place in the flash."""
    info = parse_bitstream(data)
    # The top 4 bits are the silicon revision.
    if info["idcode"] is None or (info["idcode"] ^ idcode) & 0x0fffffff:
        raise BitstreamError(f"built for IDCODE 0x{info['idcode'] or 0:08x}, this FPGA is 0x{idcode:08x}")
    if info["end"] is None:
        raise BitstreamError("incomplete file")
    if len(data) > REGION_SIZE:
        raise BitstreamError(f"{len(data)} bytes, more than the {REGION_SIZE} of an image")
    if fallback and not is_fallback(info):
        raise BitstreamError("not a fallback image (use sqrl_acorn_fallback.bin)")
    if not fallback and not is_operational(info):
        raise BitstreamError("not an operational image (use sqrl_acorn_operational.bin)")
    watchdog = (info["timer"] & 0x3fffffff)/TIMER_FREQ
    if not fallback and len(data)/LOAD_RATE > WATCHDOG_USAGE*watchdog:
        raise BitstreamError(f"{len(data)} bytes load in about {len(data)/LOAD_RATE:.2f} s, too close "
            f"to the image's {watchdog:.2f} s watchdog: the fallback image would run instead")
    if not has_flash_access(info) and not force:
        raise BitstreamError("this image has no flash access (built without --with-spi-flash): only "
            "JTAG could then update the flash (--force to write it anyway)")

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
    # Spansion/Infineon S25FL-S: an erase or program error leaves WIP set and the other commands
    # ignored until CLSR.
    CLSR, WRDI, RDCR  = 0x30, 0x04, 0x35
    SR_WIP, SR_ERRORS = 0x01, 0x60
    CR_QUAD           = 0x02

    def __init__(self, bus):
        SPIFlash.__init__(self, bus, name="spiflash", divisor=DIVISOR)
        self.spansion = False

    def wait_ready(self, timeout=5.0):
        t = time.time()
        while True:
            status = self.status()
            if self.spansion and status & self.SR_ERRORS:
                self.xfer(self.CLSR, 1)
                self.xfer(self.WRDI, 1)
                raise RuntimeError(f"SPI flash erase/program error (status 0x{status:02x})")
            if not status & self.SR_WIP:
                return
            if time.time() - t > timeout:
                raise TimeoutError("SPI flash still busy")

    def check(self):
        """JEDEC ID, or an error when this is not a flash of 16 MB or more that accepts writes and
        that the FPGA can boot from."""
        t = time.time()
        while (status := self.status()) & self.SR_WIP: # Of an interrupted run: no ID until then.
            if status != 0xff and status & self.SR_ERRORS:
                self.xfer(self.CLSR, 1)
                self.xfer(self.WRDI, 1)
            if time.time() - t > 20.0:
                break
        jid = self.jedec_id()
        if jid in (0x000000, 0xffffff) or not 0x18 <= (jid & 0xff) <= 0x20:
            raise RuntimeError(f"unexpected SPI flash answer (JEDEC ID 0x{jid:06x})")
        self.spansion = (jid >> 16) == 0x01
        if self.status() & 0b11100:
            raise RuntimeError("the SPI flash is write protected (block protect bits set)")
        if self.spansion and not self.xfer(self.RDCR << 8, 2) & self.CR_QUAD:
            raise RuntimeError("the SPI flash has its QUAD bit cleared: the FPGA could not load the "
                "x4 images (set it over JTAG, openFPGALoader --enable-quad)")
        return jid

def read_image(flash, offset):
    """Boot settings of the image in the flash (see parse_bitstream), read up to its end, or what is
    there instead."""
    data = flash.read(offset, 1024)
    if data == b"\xff"*len(data):
        return "blank"
    try:
        info = parse_bitstream(data)
        while info["end"] is None and len(data) < REGION_SIZE:
            size  = min(READ_SIZE - len(data) % READ_SIZE, REGION_SIZE - len(data))
            data += flash.read(offset + len(data), size)
            info  = parse_bitstream(data)
        return info
    except BitstreamError as e:
        return str(e)

def update(flash, idcode, at_0, operational=None, fallback=None, force=False):
    """Check then write the operational image, then the fallback one. `at_0`: read_image(flash, 0).
    Raises before any write when the flash would not boot with the result."""
    if operational is not None:
        check_image(operational, idcode, fallback=False, force=force)
    if fallback is not None:
        check_image(fallback, idcode, fallback=True, force=force)
        if not isinstance(at_0, str) and at_0["end"] is None and not at_0["iprog"] and not force:
            raise BitstreamError("the image at 0 does not end before 0x400000: installing the "
                "operational image would damage it first (--force to go on)")
    elif not (is_complete(at_0) and is_fallback(at_0)):
        raise BitstreamError(f"no fallback image at 0 in the flash ({describe(at_0)}): the "
            "operational image would not be started, install one with --fallback")
    elif not has_flash_access(at_0) and not force:
        raise BitstreamError("the fallback image in the flash has no flash access: it could not "
            "repair a bad update (replace it with --fallback, or --force)")

    def write(name, data, offset):
        print(f"{name} image at 0x{offset:06x}, {len(data)} bytes.")
        if not write_flash(flash, data + b"\xff"*(-len(data) % 4), offset, header_last=True):
            raise RuntimeError(f"{name.lower()} image: the read-back differs from the file")

    if operational is not None:
        write("Operational", operational, OPERATIONAL_OFFSET)
    if fallback is not None:
        try:
            with Uninterrupted():
                write("Fallback", fallback, 0)
        except BaseException as e:
            raise RuntimeError(f"{e}. THE FLASH HAS NO BOOT IMAGE: do not power cycle or reload, "
                "rerun the same command") from e

def check_reload(at_0, operational):
    """Refuse a reload that would leave the FPGA without an image."""
    if not is_complete(at_0):
        raise BitstreamError(f"no complete image at 0 ({describe(at_0)}), no reload")
    # From a running fallback image, the FPGA jumps to the operational one without a watchdog.
    if is_fallback(at_0) and not is_complete(operational):
        raise BitstreamError(f"no complete operational image ({describe(operational)}), no reload")

def check_board(bdf):
    """Refuse the other PCI devices, and the other boards with the NIC's PCI ID: nothing is written to
    the device before."""
    def pci_id(name):
        return int(open(f"/sys/bus/pci/devices/{bdf}/{name}").read(), 16)
    ids = (pci_id("vendor"), pci_id("device"))
    if ids != PCI_ID:
        raise RuntimeError(f"{bdf} is not an Acorn NIC (PCI ID {ids[0]:04x}:{ids[1]:04x}, "
            f"{PCI_ID[0]:04x}:{PCI_ID[1]:04x} expected)")

def check_identifier(bus):
    words = [bus.words[IDENTIFIER_ADDR//4 + n] & 0xff for n in range(IDENTIFIER_SIZE)]
    ident = bytes(words).split(b"\0")[0].decode("ascii", "replace")
    if "Acorn" not in ident:
        raise RuntimeError(f"{bus.bdf} does not run an Acorn image (identifier: {ident!r})")

def check_boot(args):
    """BOOTSTS of the image that runs after the reload. The flash access CSRs have the same addresses
    in every image that has them."""
    bus = PCIeBAR(args.pcie, args.csr_csv)
    try:
        value = icap_read(bus, REG_BOOTSTS)
    finally:
        bus.close()
    print(f"Boot status: {boot_status(value)[0]}")
    return not value & (BOOTSTS_FALLBACK | BOOTSTS_ERRORS)

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pcie",     required=True, help="The Acorn's PCI address (e.g. 0000:05:00.0).")
    parser.add_argument("--csr-csv",  required=True, help="csr.csv of the running image.")
    parser.add_argument("--dump",     default=None,  help="Save the first 8 MB of the flash (both images) to a new file first.")
    parser.add_argument("--bin",      default=None,  help="Operational image to write at 0x400000 (sqrl_acorn_operational.bin).")
    parser.add_argument("--fallback", default=None,  help="Fallback image to write at 0 (sqrl_acorn_fallback.bin).")
    parser.add_argument("--reload",   action="store_true", help="Reload the FPGA from the flash at the end (NIC driver unloaded).")
    parser.add_argument("--force",    action="store_true", help="Accept images without flash access.")
    args = parser.parse_args()

    if args.reload and os.path.exists(f"/sys/bus/pci/devices/{args.pcie}/driver"):
        sys.exit(f"--reload: unload the NIC driver first ({args.pcie} is bound to a driver).")
    images = {name: None if path is None else open(path, "rb").read()
        for name, path in (("operational", args.bin), ("fallback", args.fallback))}

    try:
        check_board(args.pcie)
        bus = PCIeBAR(args.pcie, args.csr_csv)
        check_identifier(bus)
    except (RuntimeError, OSError) as e:
        sys.exit(f"Error: {e}.")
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
        def show():
            contents = [read_image(flash, offset) for offset in (0, OPERATIONAL_OFFSET)]
            for offset, image in zip((0, OPERATIONAL_OFFSET), contents):
                print(f"0x{offset:06x}: {describe(image)}")
            return contents
        contents = show()
        if args.dump is not None:
            t = time.time()
            with open(args.dump, "xb") as f:
                for offset in range(0, DUMP_SIZE, 64*1024):
                    f.write(flash.read(offset, 64*1024))
            print(f"Saved {DUMP_SIZE} bytes to {args.dump} ({time.time() - t:.0f} s).")
        if any(data is not None for data in images.values()):
            update(flash, idcode, contents[0], force=args.force, **images)
            contents = show()
        if not args.reload:
            bus.close()
            return
        check_reload(*contents)
        print("Reloading the FPGA from the flash.")
        if not reload_pcie(bus, args.pcie, timeout=RELOAD_TIMEOUT):
            raise RuntimeError("the board did not come back on PCIe")
        started = contents[1] if is_fallback(contents[0]) else contents[0]
        if not has_flash_access(started):
            print("The new image has no flash access: boot status not checked.")
        elif not check_boot(args):
            raise RuntimeError("the operational image did not start, the fallback image runs")
    except (BitstreamError, RuntimeError, OSError) as e: # OSError: files, timeouts, link down.
        sys.exit(f"Error: {e}.")

if __name__ == "__main__":
    main()
