#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""tools/sfp_i2c.py on a model of a module in SFP1."""

import importlib.util
import os

spec = importlib.util.spec_from_file_location("sfp_i2c",
    os.path.join(os.path.dirname(__file__), "..", "tools", "sfp_i2c.py"))
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)

class Module:
    """I2C slave seen through the registers: EEPROM (8-bit registers) and PHY (16-bit)."""
    def __init__(self, eeprom, phy, sfp=1):
        self.eeprom, self.phy, self.sfp = eeprom, phy, sfp
        self.sel, self.scl, self.sda, self.drive = 0, 1, 1, 1
        self.state = None

    def memory(self):
        return self.eeprom if self.device == 0x50 else b"".join(v.to_bytes(2, "big") for v in self.phy)

    def write(self, name, value):
        if name == "sfp_i2c_sel":
            self.sel = value
            return
        scl, sda = value & 1, 0 if (value >> 1 & 1) and not (value >> 2 & 1) else 1
        if self.sel == self.sfp:
            if self.scl and scl and self.sda and not sda:   # Start.
                self.state, self.bits, self.bytes, self.drive = "write", [], [], 1
            elif self.scl and scl and not self.sda and sda: # Stop.
                if self.state == "write" and len(self.bytes) == 4: # Device, register, value.
                    self.phy[self.bytes[1]] = self.bytes[2] << 8 | self.bytes[3]
                self.state, self.drive = None, 1
            elif not self.scl and scl and self.state:
                self.bits.append(sda & self.drive)
            elif self.scl and not scl and self.state:
                self.falling()
        self.scl, self.sda = scl, sda

    def falling(self):
        self.drive = 1
        n = len(self.bits)
        if self.state == "write" and n == 8:
            byte = int("".join(map(str, self.bits)), 2)
            self.bytes.append(byte)
            if len(self.bytes) == 1:
                self.device = byte >> 1
                if self.device not in [0x50, 0x56] or (self.device == 0x56 and self.phy is None):
                    self.state = None
                    return
                self.reading = byte & 1
            elif len(self.bytes) == 2:
                self.pointer = byte*(1 if self.device == 0x50 else 2)
            self.drive = 0
        elif n == 9:
            if self.state == "write" and self.reading:
                self.state = "read"
            elif self.state == "read":
                self.pointer += 1
                if self.bits[8]: # Not acknowledged: last byte.
                    self.state = None
            self.bits = []
        if self.state == "read" and len(self.bits) < 8:
            self.drive = self.memory()[self.pointer] >> (7 - len(self.bits)) & 1

    def read(self, name):
        return self.sda & self.drive | self.scl << 1

def get_eeprom():
    data = bytearray(96)
    data[0], data[2], data[6], data[12] = 3, 0x22, 0x08, 13
    data[20:36] = b"VENDOR".ljust(16)
    data[40:56] = b"COPPER-T".ljust(16)
    data[63] = sum(data[:63]) & 0xff
    return bytes(data)

def test_identification():
    module = Module(get_eeprom(), [0x1140, 0x796d, 0x0141, 0x0cc2] + [0]*28)
    i2c    = tool.I2C(module.read, module.write, sfp=1, half_period=0)
    data   = i2c.read(tool.EEPROM, 0, 96)
    assert data == get_eeprom()
    fields = tool.decode_eeprom(data)
    assert (fields["vendor"], fields["part"]) == ("VENDOR", "COPPER-T")
    assert (fields["connector"], fields["ethernet"], fields["checksum"]) == ("RJ45", "1000BASE-T", "OK")
    assert fields["rate (Mbaud)"] == 1300
    assert i2c.read(tool.PHY, 2, 2).hex() == "0141"
    assert i2c.write(tool.PHY, [27, 0x90, 0x84])
    assert i2c.read(tool.PHY, 27, 2).hex() == "9084"

def test_no_answer():
    module = Module(get_eeprom(), None)
    assert tool.I2C(module.read, module.write, sfp=0, half_period=0).read(tool.EEPROM, 0, 96) is None # Other cage.
    i2c = tool.I2C(module.read, module.write, sfp=1, half_period=0)
    assert i2c.read(tool.PHY, 2, 2) is None # Module without access to its PHY.
    assert i2c.read(tool.EEPROM, 20, 6) == b"VENDOR"
