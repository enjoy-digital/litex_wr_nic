#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""CSRs over PCIe and SPI flash access through the master CSRs of LiteSPI, for the flash tools of the
boards. Python standard library only: the tools run on the PCIe host, without LiteX."""

import csv
import mmap
import os
import signal
import sys
import time
import zlib

BLOCK_SIZE = 64*1024
PAGE_SIZE  = 256

# PCIe BAR0 Access ---------------------------------------------------------------------------------

class _BARReg:
    """Register of `size` 32-bit words, the most significant one first (as litex_server's client)."""
    def __init__(self, bar, addr, size=1):
        self.bar, self.addr, self.size = bar, addr, size

    def read(self):
        value = 0
        for n in range(self.size):
            value = (value << 32) | self.bar.words[self.addr//4 + n]
        return value

    def write(self, value):
        for n in range(self.size):
            self.bar.words[self.addr//4 + n] = (value >> 32*(self.size - 1 - n)) & 0xffffffff

class _BARRegs:
    def __init__(self, regs):
        self.__dict__.update(regs)

class PCIeBAR:
    """CSRs by name (csr.csv) through the device's BAR0 (sysfs resource0)."""
    def __init__(self, bdf, csr_csv):
        self.bdf  = bdf
        enable    = f"/sys/bus/pci/devices/{bdf}/enable"
        if open(enable).read().strip() == "0": # No driver bound: BAR0 does not answer.
            with open(enable, "w") as f:
                f.write("1")
        path      = f"/sys/bus/pci/devices/{bdf}/resource0"
        self.file = open(path, "r+b")
        self.mem  = mmap.mmap(self.file.fileno(), os.path.getsize(path))
        # One 32-bit access per CSR access (struct's "<I" would access the BAR byte by byte, and
        # each byte access of a FIFO register such as master_rxtx would act as a full one).
        assert sys.byteorder == "little"
        self.words = memoryview(self.mem).cast("I")
        regs      = {}
        constants = {}
        for row in csv.reader(open(csr_csv)):
            if row and row[0] == "csr_register":
                regs[row[1]] = _BARReg(self, int(row[2], 0), int(row[3], 0))
            if row and row[0] == "constant":
                constants[row[1]] = row[2]
        self.regs      = _BARRegs(regs)
        self.constants = _BARRegs(constants)

    def close(self):
        self.words.release()
        self.mem.close()
        self.file.close()

# SPI Flash ----------------------------------------------------------------------------------------

class SPIFlash:
    """Flash behind the master CSRs of a LiteSPI core (`name`): SCK = sys/(2*(divisor + 1))."""
    def __init__(self, bus, name="spiflash", divisor=20):
        self.bus  = bus
        self.regs = {r: getattr(bus.regs, f"{name}_{r}") for r in (
            "master_cs", "master_phyconfig", "master_rxtx", "master_status")}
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

class _SafeOutput:
    """Output that a closed terminal or pipe does not make fail."""
    def __init__(self, stream):
        self.stream = stream
    def write(self, text):
        try:
            return self.stream.write(text)
        except (OSError, ValueError):
            return len(text)
    def flush(self):
        try:
            self.stream.flush()
        except (OSError, ValueError):
            pass

class Uninterrupted:
    """Ctrl+C, a termination and a lost terminal do not stop the write of the boot image."""
    def __enter__(self):
        self.handlers = {s: signal.signal(s, signal.SIG_IGN)
            for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        self.stdout, sys.stdout = sys.stdout, _SafeOutput(sys.stdout)
    def __exit__(self, *args):
        sys.stdout = self.stdout
        for s, handler in self.handlers.items():
            signal.signal(s, handler)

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
