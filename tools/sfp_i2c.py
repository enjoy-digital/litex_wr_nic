#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Identify the module of an SFP cage of the Tang Mega 138K Pro dock, over PCIe.

Needs an image built with tang_mega_138k_pro_liteeth_nic.py --with-pcie --with-sfp-i2c. On the host, as root:

    python3 tools/sfp_i2c.py --csr-csv csr.csv --sfp 1               # Vendor, part, type.
    python3 tools/sfp_i2c.py --csr-csv csr.csv --sfp 1 --phy 0 27    # Registers of a copper module's PHY.

Only reads, unless --phy-write is used: it changes a register of the PHY until the module loses its power.
"""

import argparse
import csv
import mmap
import os
import struct
import time

EEPROM = 0x50
PHY    = 0x56 # Copper modules that give access to it (Marvell 88E1111 and others).

class I2C:
    """Bit-banged master on read(name)/write(name, value) of the CSRs."""
    def __init__(self, read, write, sfp, half_period=20e-6):
        self.read_csr    = read
        self.write_csr   = write
        self.half_period = half_period
        write("sfp_i2c_sel", sfp)
        for _ in range(9): # Frees a module stopped in the middle of a read.
            self.bus(0, 1)
            self.bus(1, 1)
        self.stop()

    def bus(self, scl, sda):
        self.write_csr("sfp_i2c_i2c_w", scl | (not sda) << 1 | sda << 2)
        self.sda = self.read_csr("sfp_i2c_i2c_r") # Also flushes the write.
        end = time.perf_counter() + self.half_period
        while time.perf_counter() < end:
            pass
        self.sda = self.read_csr("sfp_i2c_i2c_r") & 1

    def start(self):
        self.bus(0, 1)
        self.bus(1, 1)
        self.bus(1, 0)
        self.bus(0, 0)

    def stop(self):
        self.bus(0, 0)
        self.bus(1, 0)
        self.bus(1, 1)

    def bit(self, value):
        self.bus(0, value)
        self.bus(1, value)
        sda = self.sda
        self.bus(0, value)
        return sda

    def write_byte(self, value):
        for n in reversed(range(8)):
            self.bit(value >> n & 1)
        return not self.bit(1)

    def read_byte(self, ack):
        value = 0
        for _ in range(8):
            value = value << 1 | self.bit(1)
        self.bit(0 if ack else 1)
        return value

    def write(self, device, data):
        self.start()
        ok = all(self.write_byte(byte) for byte in [device << 1, *data])
        self.stop()
        return ok

    def read(self, device, register, length):
        """Bytes read, None without answer."""
        self.start()
        ok = self.write_byte(device << 1) and self.write_byte(register)
        if ok:
            self.start()
            ok = self.write_byte(device << 1 | 1)
        data = bytes(self.read_byte(n < length - 1) for n in range(length)) if ok else None
        self.stop()
        return data

def decode_eeprom(data):
    """Fields of the first 96 bytes of the EEPROM (SFF-8472 A0h)."""
    def text(start, end):
        return "".join(chr(c) if 32 <= c < 127 else "." for c in data[start:end]).strip()
    codes = [name for bit, name in enumerate(["1000BASE-SX", "1000BASE-LX", "1000BASE-CX", "1000BASE-T",
        "100BASE-LX", "100BASE-FX", "BASE-BX10", "BASE-PX"]) if data[6] >> bit & 1]
    return {
        "vendor"       : text(20, 36),
        "part"         : text(40, 56),
        "revision"     : text(56, 60),
        "serial"       : text(68, 84),
        "date"         : text(84, 92),
        "connector"    : {0x07: "LC", 0x21: "copper pigtail", 0x22: "RJ45"}.get(data[2], f"{data[2]:#x}"),
        "ethernet"     : ", ".join(codes) or "none",
        "rate (Mbaud)" : data[12]*100,
        "checksum"     : "OK" if sum(data[:63]) & 0xff == data[63] else "BAD",
    }

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pcie",    default="0000:01:00.0", help="PCIe address of the board.")
    parser.add_argument("--csr-csv", default="csr.csv",      help="CSR map of the running image.")
    parser.add_argument("--sfp",     default=0, type=int, choices=[0, 1], help="SFP cage.")
    parser.add_argument("--dump",    action="store_true",    help="Show the bytes of the EEPROM.")
    parser.add_argument("--phy",     nargs="*", type=lambda v: int(v, 0), help="PHY registers to read (default: 0 to 31).")
    parser.add_argument("--phy-write", nargs=2, type=lambda v: int(v, 0), metavar=("REGISTER", "VALUE"),
        help="Write a PHY register, until the module loses its power.")
    args = parser.parse_args()

    with open(args.csr_csv) as f:
        csrs = {row[1]: int(row[2], 0) for row in csv.reader(f) if row and row[0] == "csr_register"}
    if "sfp_i2c_sel" not in csrs:
        raise SystemExit("The image has no access to the modules: build it with --with-sfp-i2c.")
    with open(f"/sys/bus/pci/devices/{args.pcie}/resource0", "r+b") as f:
        bar0 = memoryview(mmap.mmap(f.fileno(), os.fstat(f.fileno()).st_size)).cast("I") # 32-bit accesses.
    i2c = I2C(sfp=args.sfp,
        read  = lambda name: bar0[csrs[name]//4],
        write = lambda name, value: bar0.__setitem__(csrs[name]//4, value))

    data = i2c.read(EEPROM, 0, 96)
    if data is None:
        raise SystemExit(f"No module answers in SFP{args.sfp}.")
    for name, value in decode_eeprom(data).items():
        print(f"{name:13s}: {value}")
    if args.dump:
        for n in range(0, len(data), 16):
            print(f"{n:02x}: {data[n:n + 16].hex(' ')}")
    if args.phy_write is not None:
        register, value = args.phy_write
        if not i2c.write(PHY, [register, *struct.pack(">H", value)]):
            raise SystemExit("The PHY of the module does not answer.")
    if args.phy is not None:
        for register in args.phy or range(32):
            data = i2c.read(PHY, register, 2)
            if data is None:
                raise SystemExit("The PHY of the module does not answer.")
            print(f"PHY {register:2d}: 0x{data.hex()}")

if __name__ == "__main__":
    main()
