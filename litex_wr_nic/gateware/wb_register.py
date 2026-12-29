#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from litex.gen import *

from litex.soc.interconnect import csr_bus, wishbone

# Helpers ------------------------------------------------------------------------------------------

def replace_logic(module, submodule):
    """Keep the signals of a (not finalized) module, but drive them from a submodule."""
    module._fragment.comb.clear()
    module._fragment.sync.clear()
    module._fragment.specials.clear()
    module._fragment.clock_domains.clear()
    module._submodules.clear()
    module.submodules += submodule

# Wishbone Register --------------------------------------------------------------------------------

class WishboneRegister(LiteXModule):
    """Register slice on a Wishbone bus, between the interconnect and a slave (classic cycles).

    It cuts the paths from the masters through the arbiter and decoder to the slave's logic, and back:
    one more cycle per access for the request and one for the response."""
    def __init__(self, slave):
        self.master = master = wishbone.Interface(
            data_width = slave.data_width,
            adr_width  = slave.adr_width,
            addressing = slave.addressing,
        )

        # # #

        # Request (not in the cycle of its response: the master still holds it).
        request = Signal()
        self.comb += [
            request.eq(master.cyc & master.stb & ~master.ack & ~master.err),
            slave.stb.eq(slave.cyc),
        ]
        self.sync += [
            If(slave.cyc,
                If(slave.ack | slave.err | ~request, slave.cyc.eq(0)),
            ).Else(
                slave.cyc.eq(request),
                [getattr(slave, name).eq(getattr(master, name)) for name in ("adr", "dat_w", "sel", "we")],
            )
        ]

        # Response, unless the master has given up (interconnect timeout).
        self.sync += [
            master.ack.eq(slave.cyc & slave.ack & request),
            master.err.eq(slave.cyc & slave.err & request),
            master.dat_r.eq(slave.dat_r),
        ]

# CSR Bus ------------------------------------------------------------------------------------------

class PipelinedWishbone2CSR(LiteXModule):
    """LiteX's Wishbone2CSR (32-bit) for a CSR bus with the registers of CSRInterconnectRegister."""
    def __init__(self, bus, csr):
        assert bus.data_width == csr.data_width == csr.alignment == 32

        # # #

        # Request, first copy of the bus, second copy (one per bank), read data of the bank.
        steps   = Signal(3)
        request = Signal()
        held    = Signal() # The master still waits for this access (else: interconnect timeout).
        self.comb += request.eq(bus.cyc & bus.stb & ~bus.ack & (steps == 0))
        self.sync += [
            steps.eq(Cat(request, steps[:-1])),
            csr.re.eq(request & ~bus.we & (bus.sel != 0)),
            csr.we.eq(request &  bus.we & (bus.sel != 0)),
            csr.adr.eq(0),
            If(request,
                csr.adr.eq(bus.adr[{"word": 0, "byte": 2}[bus.addressing]:]),
                csr.dat_w.eq(bus.dat_w),
            ),
            held.eq((request | held) & bus.cyc & bus.stb),
            bus.ack.eq(steps[2] & held & bus.cyc & bus.stb),
            bus.dat_r.eq(csr.dat_r),
        ]

class CSRInterconnectRegister(LiteXModule):
    """LiteX's InterconnectShared for the CSR banks, with a register of the bus for each bank: the CSRs are
    all over the FPGA, next to their logic, and the address goes through wide multiplexers there."""
    def __init__(self, masters, slaves):
        bus = csr_bus.Interface.like(masters[0])
        for name in ("adr", "re", "we", "dat_w"):
            self.comb += getattr(bus, name).eq(Reduce("OR", [getattr(master, name) for master in masters]))
        for slave in slaves:
            for name in ("adr", "re", "we", "dat_w"):
                copy = Signal.like(getattr(bus, name))
                copy.attr.add(("syn_preserve", 1)) # Do not merge them.
                self.sync += copy.eq(getattr(bus, name))
                self.comb += getattr(slave, name).eq(copy)
        for master in masters:
            self.comb += master.dat_r.eq(Reduce("OR", [slave.dat_r for slave in slaves]))
