#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""SPI flash of the Tang, with the register between LiteSPI's cores and its PHY: memory-mapped writes and
reads, and the commands of the flash tools (master), on LiteSPI's flash model."""

import pytest

from migen import *

from litex.gen.sim import run_simulation

litespi = pytest.importorskip("litespi")
flash_model = pytest.importorskip("litespi.flash_model")

from litespi import LiteSPI
from litespi.ids import SpiNorFlashManufacturerIDs
from litespi.opcodes import SpiNorFlashOpCodes as Codes
from litespi.phy.generic import LiteSPIPHY
from litespi.spi_nor_flash_module import SpiNorFlashModule

from litex_wr_nic.gateware.spiflash import SPIFlashPHYRegister

class Flash(SpiNorFlashModule):
    manufacturer_id   = SpiNorFlashManufacturerIDs.NONJEDEC
    device_id         = 0x1234
    name              = "flash"
    total_size        = 512
    page_size         = 256
    total_pages       = 2
    supported_opcodes = [Codes.READ_1_1_1, Codes.PP_1_1_1]
    dummy_bits        = 8

class DUT(Module):
    def __init__(self, with_register):
        flash = Flash(Codes.READ_1_1_1, program_cmd=Codes.PP_1_1_1)
        pads  = Record([("clk", 1), ("cs_n", 1), ("mosi", 1), ("miso", 1)])
        self.submodules.phy = phy = LiteSPIPHY(pads, flash, device="sim", default_divisor=4, rate="1:1")
        if with_register:
            self.submodules.register = phy = SPIFlashPHYRegister(phy)
        self.submodules.spi = LiteSPI(phy, mmap_endianness="big", with_master=True, with_mmap_write="csr")
        self.submodules.model = flash_model.LiteSPINORFlashModel(pads, flash, with_program=True, program_cycles=200)

@pytest.mark.parametrize("with_register", [False, True])
def test_mmap_and_master(with_register):
    dut    = DUT(with_register)
    mmap   = dut.spi.mmap
    master = dut.spi.master
    words  = [(62, 0x11223344), (63, 0x55667788), (64, 0x99aabbcc), (10, 0x0f1e2d3c)]
    mapped, by_master, status = [], [], []

    def transfer(data):
        """One byte, as tools/tang_flash.py: waits for TX ready, then for RX ready."""
        while not (yield master._status.fields.tx_ready):
            yield
        yield from master._rxtx.write(data)
        while not (yield master._status.fields.rx_ready):
            yield
        value = (yield master._rxtx.w) & 0xff
        yield master._rxtx.we.eq(1)
        yield
        yield master._rxtx.we.eq(0)
        yield
        return value

    def command(data):
        yield from master._cs.write(1)
        answer = []
        for byte in data:
            answer.append((yield from transfer(byte)))
        yield from master._cs.write(0)
        for _ in range(40):
            yield
        return answer

    def generator():
        yield mmap.write_config.fields.write_enable.eq(1)
        yield
        for address, data in words:
            yield from mmap.bus.write(address, data)
        yield mmap.write_config.fields.write_enable.eq(0)
        yield
        for address, _ in words:
            mapped.append((yield from mmap.bus.read(address)))
        for _ in range(300): # The memory-mapped core releases the chip select.
            yield
        yield from master._phyconfig.write(8 | 1 << 8 | 1 << 16)
        by_master.extend((yield from command([0x03, 0, 0, 40] + [0]*4))[4:])
        yield from command([0x06])
        status.append((yield from command([0x05, 0]))[1])
        yield from command([0x02, 0, 1, 16, 0xa5, 0x5a])
        status.append((yield from command([0x05, 0]))[1])
        for _ in range(400):
            yield
        by_master.extend((yield from command([0x03, 0, 1, 16] + [0]*3))[4:])
        mapped.append((yield from mmap.bus.read(68)))

    run_simulation(dut, generator())
    assert mapped    == [data for _, data in words] + [0xa55affff]
    assert by_master == [0x0f, 0x1e, 0x2d, 0x3c, 0xa5, 0x5a, 0xff]
    assert status[0] == 0b10 and status[1] in (0b11, 0b00)
