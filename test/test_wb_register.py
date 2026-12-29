#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Registers between the Wishbone bus and the CSRs or the SPI flash."""

import random

from migen import *

from litex.gen import *
from litex.gen.sim import run_simulation, passive

from litex.soc.interconnect import csr_bus, wishbone

from litex_wr_nic.gateware.wb_register import (CSRInterconnectRegister, PipelinedWishbone2CSR,
    WishboneRegister)

# Wishbone Register --------------------------------------------------------------------------------

def test_wishbone_register():
    class DUT(LiteXModule):
        def __init__(self):
            self.ram      = wishbone.SRAM(64*4)
            self.register = WishboneRegister(self.ram.bus)
            self.bus      = self.register.master
    dut    = DUT()
    writes = []

    @passive
    def monitor():
        while True:
            bus = dut.ram.bus
            if (yield bus.cyc) & (yield bus.stb) & (yield bus.ack) & (yield bus.we):
                writes.append(((yield bus.adr), (yield bus.dat_w)))
            yield

    def master():
        prng, model = random.Random(5), {}
        for _ in range(200):
            adr = prng.randrange(64)
            if adr not in model or prng.random() < 0.5:
                model[adr] = prng.getrandbits(32)
                yield from dut.bus.write(adr, model[adr])
            else:
                assert (yield from dut.bus.read(adr)) == model[adr]
            assert not (yield dut.ram.bus.cyc) # One access per request.
        assert len(writes) == len(set(writes))
    run_simulation(dut, [master(), monitor()])


def test_csr_bus_with_registers():
    """One CSR access per request, also back to back, with the read data of its CSR."""
    class DUT(LiteXModule):
        def __init__(self):
            self.csr          = csr_bus.Interface(address_width=14, data_width=32)
            self.banks        = [csr_bus.Interface(address_width=14, data_width=32) for _ in range(2)]
            self.bus          = wishbone.Interface(data_width=32)
            self.bridge       = PipelinedWishbone2CSR(self.bus, self.csr)
            self.interconnect = CSRInterconnectRegister([self.csr], self.banks)
            for n, bank in enumerate(self.banks): # Even/odd addresses, registered read data.
                self.sync += bank.dat_r.eq(Mux(bank.adr[0] == n, bank.adr*3, 0))
    dut  = DUT()
    logs = [[], []]

    @passive
    def monitor():
        while True:
            for bank, log in zip(dut.banks, logs):
                if (yield bank.we):
                    log.append(("w", (yield bank.adr), (yield bank.dat_w)))
                if (yield bank.re):
                    log.append(("r", (yield bank.adr)))
            yield

    def master():
        expected = []
        yield dut.bus.sel.eq(0xf)
        for n in range(20):
            if n % 3:
                yield from dut.bus.write(n, 100 + n)
                expected.append(("w", n, 100 + n))
            else:
                assert (yield from dut.bus.read(n)) == 3*n
                expected.append(("r", n))
            for _ in range(n % 4):
                yield
        assert logs == [expected]*2
        # Request held after the response (cyc and stb not released between two accesses).
        del logs[0][:], logs[1][:]
        yield dut.bus.cyc.eq(1)
        yield dut.bus.stb.eq(1)
        yield dut.bus.we.eq(0)
        yield dut.bus.adr.eq(40)
        for n in range(40, 45):
            yield
            while not (yield dut.bus.ack):
                yield
            assert (yield dut.bus.dat_r) == 3*n
            yield dut.bus.adr.eq(n + 1)
        yield dut.bus.cyc.eq(0)
        yield
        yield
        assert logs == [[("r", n) for n in range(40, 45)]]*2
        # Request given up before its response (interconnect timeout): the next one gets its own.
        yield dut.bus.adr.eq(50)
        yield dut.bus.cyc.eq(1)
        yield
        yield
        yield dut.bus.cyc.eq(0)
        yield
        assert (yield from dut.bus.read(61)) == 3*61
    run_simulation(dut, [master(), monitor()])


def test_wishbone_register_forwards_errors_and_drops_abandoned_accesses():
    slave = wishbone.Interface()
    dut   = WishboneRegister(slave)

    def generator():
        yield dut.master.cyc.eq(1)
        yield dut.master.stb.eq(1)
        for _ in range(4):
            yield
            assert not (yield dut.master.ack) | (yield dut.master.err)
        assert (yield slave.cyc)
        yield slave.err.eq(1)
        yield
        yield slave.err.eq(0)
        yield
        assert (yield dut.master.err) and not (yield dut.master.ack)
        yield
        # The access goes on (request held): given up by the master.
        yield
        yield
        assert (yield slave.cyc)
        yield dut.master.cyc.eq(0)
        yield
        yield
        yield
        assert not (yield slave.cyc)
        for _ in range(4):
            assert not (yield dut.master.ack) | (yield dut.master.err)
            yield
    run_simulation(dut, generator())
