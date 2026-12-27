#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Write the Tang Mega 138K Pro SPI flash through the running design, over UARTBone or PCIe.

For a dock in a PCIe slot, where JTAG does not work (A5-A8) and JTAG-SPI flash writes corrupt the
flash. Needs an image built with tang_mega_138k_pro_liteeth_nic.py --with-spi-flash.

Over UARTBone, with a litex_server on the dock's UART:

    litex_server --uart --uart-port /dev/ttyUSBx --uart-baudrate 115200
    python3 tools/tang_flash.py --csr-csv build/<image>/csr.csv --bin <image>/gateware/impl/pnr/project.bin

Over PCIe, on the host the dock is plugged in (root, BAR0 through sysfs, the NIC driver can stay
loaded while writing):

    python3 tools/tang_flash.py --pcie 0000:01:00.0 --csr-csv build/<image>/csr.csv --bin <image>/gateware/impl/pnr/project.bin

Erases the 64 KB blocks covering the file (master CSRs), programs it (UART: through the memory-mapped
window with LiteSPI mmap writes; PCIe: page programs with the master CSRs, as BAR0 only maps the
CSRs), then reads it back. The new image runs after the SoM RESET key, a power cycle or, with
--reload and an image that has the reconfig CSR, right after the verify (the design pulls
RECONFIG_N low). Over UART, unload the driver and remove the device first, then rescan once the
new image runs. Over PCIe, unload the driver first: the tool writes the reconfig CSR, removes the
device before the delayed reload, then rescans the bus.
"""

import argparse
import csv
import mmap
import os
import sys
import time
import zlib


FLASH_MMAP   = 0x4000_0000
FLASH_SIZE   = 16*1024*1024
BLOCK_SIZE   = 64*1024
BURST_WORDS  = 128
STEP_SIZE    = 4096

PAGE_SIZE    = 256

# PCIe BAR0 Access ---------------------------------------------------------------------------------

class _BARReg:
    def __init__(self, bar, addr):
        self.bar, self.addr = bar, addr

    def read(self):
        return self.bar.words[self.addr//4]

    def write(self, value):
        self.bar.words[self.addr//4] = value

class _BARRegs:
    def __init__(self, regs):
        self.__dict__.update(regs)

class PCIeBAR:
    """CSRs by name (csr.csv) through the device's BAR0 (sysfs resource0)."""
    def __init__(self, bdf, csr_csv):
        self.bdf  = bdf
        path      = f"/sys/bus/pci/devices/{bdf}/resource0"
        self.file = open(path, "r+b")
        self.mem  = mmap.mmap(self.file.fileno(), os.path.getsize(path))
        # One 32-bit access per CSR access (struct's "<I" would access the BAR byte by byte, and
        # each byte access of a FIFO register such as master_rxtx would act as a full one).
        assert sys.byteorder == "little"
        self.words = memoryview(self.mem).cast("I")
        regs = {}
        for row in csv.reader(open(csr_csv)):
            if row and row[0] == "csr_register":
                regs[row[1]] = _BARReg(self, int(row[2], 0))
        self.regs = _BARRegs(regs)

    def close(self):
        self.words.release()
        self.mem.close()
        self.file.close()

# SPI Flash ----------------------------------------------------------------------------------------

class SPIFlash:
    def __init__(self, bus, name="spiflash_mmap", divisor=4):
        self.bus  = bus
        self.regs = {r: getattr(bus.regs, f"{name}_{r}") for r in (
            "master_cs", "master_phyconfig", "master_rxtx", "master_status", "mmap_write_config")
            if hasattr(bus.regs, f"{name}_{r}")} # No mmap_write_config on a master-only LiteSPI.
        # SCK = sys/(2*(divisor+1)). At 75 MHz the build default (2, 12.5 MHz) reads one bit early
        # (JEDEC ID 0xf7a00c for 0xef4018); 4 (7.5 MHz) reads correctly.
        bus.regs.spiflash_phy_clk_divisor.write(divisor)
        self.regs["master_cs"].write(0) # An interrupted run can leave the flash selected.

    def _wait_rx(self, ready, timeout=5.0):
        t = time.time()
        while True:
            status = self.regs["master_status"].read()
            if status == 0xffffffff:
                raise ConnectionError("the board does not answer (link down)")
            if bool(status & 0b10) == ready:
                return
            if not ready:
                self.regs["master_rxtx"].read()
            if time.time() - t > timeout:
                raise TimeoutError("no answer from the SPI master")

    def xfer(self, value, nbytes):
        regs = self.regs
        self._wait_rx(False) # Drain RX.
        regs["master_phyconfig"].write((8*nbytes) | (1 << 8) | (1 << 16)) # len, width 1, mask 1.
        regs["master_cs"].write(1)
        try:
            regs["master_rxtx"].write(value)
            self._wait_rx(True)
            return regs["master_rxtx"].read()
        finally:
            regs["master_cs"].write(0)

    def jedec_id(self):
        return self.xfer(0x9f << 24, 4) & 0xffffff

    def status(self):
        return self.xfer(0x05 << 8, 2) & 0xff

    def wait_ready(self, timeout=5.0):
        t = time.time()
        while self.status() & 0x01:
            if time.time() - t > timeout:
                raise TimeoutError("SPI flash still busy")

    def erase_block(self, addr):
        self.xfer(0x06, 1)                       # WREN.
        self.xfer((0xd8 << 24) | addr, 4)        # 64 KB block erase.
        self.wait_ready(timeout=20.0) # S25FL256S: 10.4 s at most (4 KB parameter sectors).

    def _words(self, words):
        # 32-bit transfers with CS held (master_cs set by the caller), RX drained per word.
        regs = self.regs
        out  = []
        regs["master_phyconfig"].write(32 | (1 << 8) | (1 << 16))
        for w in words:
            regs["master_rxtx"].write(w)
            self._wait_rx(True)
            out.append(regs["master_rxtx"].read())
        return out

    def program_page(self, addr, data):
        """Page program (0x02) of up to 256 bytes (a multiple of 4) with the master CSRs."""
        self.xfer(0x06, 1) # WREN.
        self.regs["master_cs"].write(1)
        try:
            self._words([(0x02 << 24) | addr] +
                [int.from_bytes(data[i:i + 4], "big") for i in range(0, len(data), 4)])
        finally:
            self.regs["master_cs"].write(0)
        self.wait_ready()

    def read(self, addr, size):
        """Read (0x03) with the master CSRs."""
        self.regs["master_cs"].write(1)
        try:
            self._words([(0x03 << 24) | addr])
            words = self._words([0]*(size//4))
        finally:
            self.regs["master_cs"].write(0)
        return b"".join(w.to_bytes(4, "big") for w in words)

def write_flash(flash, data, offset, verify=True, header_last=False):
    """Erase the 64 KB blocks covering `data`, program it and read it back with the master CSRs.
    With `header_last`, the first page (sync word, boot settings) is only programmed once the rest is
    verified: an interrupted write never looks like an image. Returns False when the read-back
    differs."""
    blocks = range(offset, offset + len(data), BLOCK_SIZE)
    t = time.time()
    for i, addr in enumerate(blocks):
        flash.erase_block(addr)
        print(f"\rErase {i + 1}/{len(blocks)}", end="", flush=True)
    print(f" ({time.time() - t:.0f} s)")

    def program(start, end):
        for pos in range(start, end, PAGE_SIZE):
            page = data[pos:pos + PAGE_SIZE]
            if page != b"\xff"*len(page): # Erased already.
                flash.program_page(offset + pos, page)
            if (pos // PAGE_SIZE) % 256 == 0:
                print(f"\rProgram {pos*100//len(data)}%", end="", flush=True)

    def read_back(start, end):
        return b"".join(flash.read(offset + pos, min(BLOCK_SIZE, end - pos))
            for pos in range(start, end, BLOCK_SIZE))

    t     = time.time()
    start = PAGE_SIZE if header_last else 0
    program(start, len(data))
    print(f"\rProgram 100% ({time.time() - t:.0f} s)")

    if verify or header_last:
        t    = time.time()
        back = read_back(start, len(data))
        if header_last and back == data[start:]:
            program(0, start)
        back = read_back(0, start) + back
        ok   = back == data
        print(f"Verify {'OK' if ok else 'FAILED'}: CRC32 file 0x{zlib.crc32(data):08x}, "
              f"flash 0x{zlib.crc32(back):08x} ({time.time() - t:.0f} s)")
        if not ok:
            return False
    return True

def reload_pcie(bus, bdf, timeout=3.0):
    """Trigger the image's delayed reload, remove the device from the host first (so the link drop
    is not a surprise to it), then rescan from 3 s on, until the device is back or `timeout` s have
    passed. Returns whether it is back."""
    bus.regs.reload_reconfig.write(0xac)
    bus.regs.ctrl_scratch.read() # Flush the posted write.
    bus.close()
    with open(f"/sys/bus/pci/devices/{bdf}/remove", "w") as f:
        f.write("1")
    t = time.time()
    time.sleep(3)
    while True:
        with open("/sys/bus/pci/rescan", "w") as f:
            f.write("1")
        time.sleep(1)
        present = os.path.exists(f"/sys/bus/pci/devices/{bdf}")
        if present or time.time() - t > timeout:
            break
    print(f"Rescanned: {bdf} {'present' if present else 'missing'}.")
    return present

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csr-csv", required=True,  help="csr.csv of the running image.")
    parser.add_argument("--bin",     required=True,  help="Raw bitstream for the flash (Gowin project.bin).")
    parser.add_argument("--offset",  default="0",    help="Flash offset (default: 0).")
    parser.add_argument("--port",    default=1234, type=int, help="litex_server port.")
    parser.add_argument("--pcie",    default=None,
        help="Over PCIe instead of UARTBone: the dock's PCI address (e.g. 0000:01:00.0), as root.")
    parser.add_argument("--no-verify", action="store_true", help="Skip the read-back.")
    parser.add_argument("--reload",    action="store_true",
        help="Reload the FPGA from the flash once written (reconfig CSR of the running image).")
    args = parser.parse_args()

    data   = open(args.bin, "rb").read()
    offset = int(args.offset, 0)
    data  += b"\xff"*((-len(data)) % 4)
    assert offset % BLOCK_SIZE == 0 and offset + len(data) <= FLASH_SIZE

    if args.pcie is not None:
        return flash_pcie(args, data, offset)

    from litex import RemoteClient # UARTBone only (the PCIe path needs no LiteX on the host).

    def connect():
        bus = RemoteClient(port=args.port, csr_csv=args.csr_csv, timeout=30.0, raise_on_timeout=True)
        bus.open()
        return bus, SPIFlash(bus)
    bus, flash = connect()
    jid = flash.jedec_id()
    print(f"JEDEC ID 0x{jid:06x}")
    if jid in (0x000000, 0xffffff):
        sys.exit("No SPI flash answer.")

    blocks = range(offset, offset + len(data), BLOCK_SIZE)
    t = time.time()
    for i, addr in enumerate(blocks):
        flash.erase_block(addr)
        print(f"\rErase {i + 1}/{len(blocks)}", end="", flush=True)
    print(f" ({time.time() - t:.0f} s)")

    # Program in 4 KB steps, each ended by a register read (the writes then never queue deep in
    # the UART path); after a timeout, reconnect and resume from the last completed step
    # (programming the same bytes again does not change NOR flash).
    t   = time.time()
    pos = 0
    retries = 0
    while pos < len(data):
        try:
            flash.regs["mmap_write_config"].write(1)
            while pos < len(data):
                step = data[pos:pos + STEP_SIZE]
                for sub in range(0, len(step), 4*BURST_WORDS):
                    chunk = step[sub:sub + 4*BURST_WORDS]
                    bus.write(FLASH_MMAP + offset + pos + sub,
                        [int.from_bytes(chunk[i:i + 4], "big") for i in range(0, len(chunk), 4)])
                bus.regs.ctrl_scratch.read() # Barrier.
                pos += len(step)
                if (pos // STEP_SIZE) % 32 == 0:
                    print(f"\rProgram {pos*100//len(data)}%", end="", flush=True)
            flash.regs["mmap_write_config"].write(0)
        except (TimeoutError, OSError) as e:
            retries += 1
            if retries > 10:
                raise
            print(f"\nTimeout at 0x{offset + pos:06x} ({e}), reconnecting", flush=True)
            try:
                bus.close()
            except Exception:
                pass
            time.sleep(5)
            bus, flash = connect()
    print(f"\rProgram 100% ({time.time() - t:.0f} s, {retries} retries)")

    if not args.no_verify:
        t = time.time()
        back = bytearray()
        for pos in range(0, len(data), 4*BURST_WORDS):
            n = min(BURST_WORDS, (len(data) - pos)//4)
            for w in bus.read(FLASH_MMAP + offset + pos, n, burst="incr"):
                back += w.to_bytes(4, "big")
        ok = bytes(back) == data
        print(f"Verify {'OK' if ok else 'FAILED'}: CRC32 file 0x{zlib.crc32(data):08x}, "
              f"flash 0x{zlib.crc32(bytes(back)):08x} ({time.time() - t:.0f} s)")
        if not ok:
            sys.exit(1)
    if args.reload:
        reconfig = _reconfig_reg(bus)
        if reconfig is None:
            print("The running image has no reconfig CSR: press the SoM RESET key.")
            sys.exit(1)
        print("Reloading the FPGA from the flash.")
        try:
            reconfig.write(0xac) # The link drops as the FPGA reconfigures.
        except Exception:
            pass
        bus.close()
        return
    bus.close()

def _reconfig_reg(bus):
    # reload_reconfig (FPGAReload, delayed reload); main_reconfig in earlier images (immediate).
    for name in ("reload_reconfig", "main_reconfig"):
        if hasattr(bus.regs, name):
            return getattr(bus.regs, name)
    return None

def flash_pcie(args, data, offset):
    bdf = args.pcie
    if args.reload and os.path.exists(f"/sys/bus/pci/devices/{bdf}/driver"):
        sys.exit(f"--reload: unload the NIC driver first ({bdf} is bound to a driver).")
    bus   = PCIeBAR(bdf, args.csr_csv)
    flash = SPIFlash(bus)
    if args.reload and not hasattr(bus.regs, "reload_reconfig"):
        # Earlier images (main_reconfig) reload at once: the link would drop under the host.
        sys.exit("The running image has no delayed reload (reload_reconfig): write without "
            "--reload, then reload over UART with the device removed, or press the SoM RESET key.")
    jid = flash.jedec_id()
    print(f"JEDEC ID 0x{jid:06x}")
    if jid in (0x000000, 0xffffff):
        sys.exit("No SPI flash answer.")

    if not write_flash(flash, data, offset, verify=not args.no_verify):
        sys.exit(1)

    if args.reload:
        print("Reloading the FPGA from the flash.")
        reload_pcie(bus, bdf)
        return
    bus.close()

if __name__ == "__main__":
    main()
