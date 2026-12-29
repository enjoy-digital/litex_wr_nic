#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""LitePCIe's GW5 PHY datapaths (64-bit core in sys, 256-bit hard controller at 125 MHz) and crossbar
with shorter paths: same streams, with registers at the ports of the controller, around the CDCs and
between the crossbar and the ports that read the host's memory.

PERST# resets the pcie domain, not sys. The CDCs reset both their sides (with_common_rst): their sys side
accepts and loses the words written during the reset (stalled instead, the core would send its old TLPs to
the host after PERST#, starting inside one). This needs LiteX's fix of the old words that such a CDC sent
again after a reset (see doc/tang_mega_138k_pro.md)."""

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream

from litepcie.common import msi_layout, phy_layout
from litepcie.core.common import LitePCIeMasterInternalPort, LitePCIeSlaveInternalPort
from litepcie.phy.gw5apciephy import GW5ARXUnpacker

from litex_wr_nic.gateware.mac_pipelining import WideBuffer, replace_logic

# Pipe Ready ---------------------------------------------------------------------------------------

class WidePipeReady(LiteXModule):
    """LiteX's PipeReady with one select register per 32 bits of data: with a single one, the select
    of a 256-bit word is the critical path to the PCIe controller. All the bits of stalls are ~sink.ready."""
    def __init__(self, layout):
        self.sink   = sink   = stream.Endpoint(layout)
        self.source = source = stream.Endpoint(layout)

        # # #

        valid   = Signal()
        sink_d  = stream.Endpoint(layout)
        selects = Signal(len(sink.dat)//32 + 1) # Copies of valid.
        self.stalls = selects
        for signal in sink_d.flatten():
            signal.reset_less = True
        selects.attr.add(("syn_preserve", 1)) # Do not merge them.
        self.sync += [
            If(sink.valid & ~source.ready,
                valid.eq(1),
                selects.eq(2**len(selects) - 1),
            ).Elif(source.ready,
                valid.eq(0),
                selects.eq(0),
            ),
            If(~valid,
                sink_d.valid.eq(sink.valid),
                sink_d.first.eq(sink.first),
                sink_d.last.eq(sink.last),
            ),
        ]
        self.comb += [
            sink.ready.eq(~valid),
            sink.connect(source, omit={"ready", "dat", "be"}),
            If(selects[-1], sink_d.connect(source, omit={"ready", "dat", "be"})),
        ]
        for n in range(len(selects) - 1):
            for name, width in (("dat", 32), ("be", 4)):
                bits  = slice(width*n, width*(n + 1))
                word  = getattr(sink,   name)[bits]
                saved = getattr(sink_d, name)[bits]
                self.sync += If(~selects[n], saved.eq(word))
                self.comb += getattr(source, name)[bits].eq(Mux(selects[n], saved, word))

# Datapaths ----------------------------------------------------------------------------------------

class TLPAligner(LiteXModule):
    """Drop the words received before the first word of a TLP: the end of a TLP cut by a reset."""
    def __init__(self, layout):
        self.sink   = sink   = stream.Endpoint(layout)
        self.source = source = stream.Endpoint(layout)

        # # #

        in_tlp = Signal()
        drop   = Signal()
        self.comb += [
            drop.eq(~in_tlp & ~sink.first),
            sink.connect(source, omit={"valid", "ready"}),
            source.valid.eq(sink.valid & ~drop),
            sink.ready.eq(source.ready | drop),
        ]
        self.sync += If(source.valid & source.ready, in_tlp.eq(~sink.last))

class TLPUpConverter(LiteXModule):
    """64-bit words to 256-bit words, with the byte enables of the words not loaded at 0.

    LiteX's StrideConverter keeps `last` during a reset: after PERST#, it can then end the first TLP on
    its first word.

    stalls: one copy of ~source.ready per 64-bit word, for the clock enable of its registers."""
    def __init__(self):
        self.sink   = sink   = stream.Endpoint(phy_layout(64))
        self.source = source = stream.Endpoint(phy_layout(256))
        self.stalls = stalls = Signal(4)

        # # #

        word = Signal(4, reset=0b0001) # Word to load, one-hot.
        self.comb += sink.ready.eq(~source.valid | source.ready)
        self.sync += [
            If(source.ready, source.valid.eq(0)),
            If(sink.valid & sink.ready,
                source.last.eq(sink.last),
                word.eq(word << 1),
                If(sink.last | word[3],
                    word.eq(0b0001),
                    source.valid.eq(1),
                ),
                If(word[0],
                    source.first.eq(sink.first),
                    source.be.eq(0),
                ),
                [If(word[n], source.be[8*n:8*(n + 1)].eq(sink.be)) for n in range(4)],
            ),
            [If(sink.valid & ~(source.valid & stalls[n]) & word[n],
                source.dat[64*n:64*(n + 1)].eq(sink.dat),
            ) for n in range(4)],
        ]

class PipelinedTXDatapath(LiteXModule):
    def __init__(self, sink, source, cd="sys"):
        self.buffer    = ClockDomainsRenamer(cd)(stream.Buffer(phy_layout(64), pipe_valid=True, pipe_ready=True))
        self.cdc       = stream.ClockDomainCrossing(phy_layout(64), cd_from=cd, cd_to="pcie", depth=16,
            with_common_rst=True)
        self.valid     = ClockDomainsRenamer("pcie")(stream.PipeValid(phy_layout(64)))
        self.aligner   = ClockDomainsRenamer("pcie")(TLPAligner(phy_layout(64)))
        self.aligned   = ClockDomainsRenamer("pcie")(stream.PipeValid(phy_layout(64)))
        self.converter = ClockDomainsRenamer("pcie")(TLPUpConverter())
        self.output    = ClockDomainsRenamer("pcie")(WidePipeReady(phy_layout(256)))
        self.comb += sink.connect(self.buffer.sink)
        stages = [self.buffer, self.cdc, self.valid, self.aligner, self.aligned, self.converter, self.output]
        for stage, next_stage in zip(stages, stages[1:]):
            self.comb += stage.source.connect(next_stage.sink)
        self.comb += [
            self.converter.stalls.eq(Cat(*[self.output.stalls[2*n] for n in range(4)])),
            self.output.source.connect(source),
        ]

class PipelinedRXDatapath(LiteXModule):
    def __init__(self, sink, source, cd="sys"):
        # The unpacker's ready, a long path, only drives the select registers of ready.
        self.valid    = ClockDomainsRenamer("pcie")(stream.PipeValid(phy_layout(256)))
        self.ready    = ClockDomainsRenamer("pcie")(WidePipeReady(phy_layout(256)))
        self.unpacker = ClockDomainsRenamer("pcie")(GW5ARXUnpacker())
        self.buffer   = ClockDomainsRenamer("pcie")(stream.Buffer(phy_layout(64), pipe_valid=True, pipe_ready=True))
        self.cdc      = stream.ClockDomainCrossing(phy_layout(64), cd_from="pcie", cd_to=cd, depth=16,
            with_common_rst=True)
        self.output   = ClockDomainsRenamer(cd)(WideBuffer(phy_layout(64)))
        self.comb += sink.connect(self.valid.sink)
        stages = [self.valid, self.ready, self.unpacker, self.buffer, self.cdc, self.output]
        for stage, next_stage in zip(stages, stages[1:]):
            self.comb += stage.source.connect(next_stage.sink)
        self.comb += self.output.source.connect(source)

class PipelinedMSICDC(LiteXModule):
    """The acknowledge of the controller, late in its cycle, only drives the registers of the buffer."""
    def __init__(self, sink, source, cd="sys"):
        self.cdc    = stream.ClockDomainCrossing(msi_layout(), cd_from=cd, cd_to="pcie", with_common_rst=True)
        self.buffer = ClockDomainsRenamer("pcie")(stream.Buffer(msi_layout(), pipe_valid=True, pipe_ready=True))
        self.comb += [
            sink.connect(self.cdc.sink),
            self.cdc.source.connect(self.buffer.sink),
            self.buffer.source.connect(source),
        ]

# PHY Pipelining -----------------------------------------------------------------------------------

def add_pcie_pipelining(phy, cd="sys"):
    """Replace the datapaths of a (not finalized) LitePCIe GW5APCIEPHY by the pipelined ones, and the
    CDC of its MSIs."""
    assert phy.data_width == 64 and phy.pcie_data_width == 256
    for module, cls in [(phy.tx_datapath, PipelinedTXDatapath), (phy.rx_datapath, PipelinedRXDatapath),
        (phy.msi_cdc, PipelinedMSICDC)]:
        replace_logic(module, cls(module.sink, module.source, cd=cd))

# Crossbar Pipelining ------------------------------------------------------------------------------

def add_crossbar_pipelining(crossbar):
    """Add buffers to the read requests and to their Completions, and to the host's requests, in a LitePCIe
    crossbar (all its ports created, before finalize).

    The memory writes are not buffered: a Completion for the host (CSR read), arbitrated after the
    crossbar, could then pass the writes accepted before it. A read request can be late, and it does
    not matter when a Completion reaches its port. The host's requests keep their order."""
    def buffered(sink, source):
        buf = WideBuffer(sink.description)
        crossbar.submodules += buf
        crossbar.comb += [sink.connect(buf.sink), buf.source.connect(source)]

    def new_port(**kwargs):
        return LitePCIeMasterInternalPort(crossbar.data_width, crossbar.address_width,
            with_configuration=crossbar.with_configuration, **kwargs)

    # PHY to controller.
    phy = crossbar.master
    crossbar.master = new_port()
    crossbar.comb += crossbar.master.sink.connect(phy.sink)
    buffered(phy.source, crossbar.master.source)

    # Host's requests to the slaves (CSRs).
    phy = crossbar.slave
    crossbar.slave = LitePCIeSlaveInternalPort(crossbar.data_width)
    crossbar.comb += crossbar.slave.sink.connect(phy.sink)
    buffered(phy.source, crossbar.slave.source)

    # Controller to/from the ports.
    for n, port in enumerate(crossbar.user_masters):
        if port.read_only:
            crossbar.user_masters[n] = new_port(channel=port.channel, read_only=True)
            buffered(port.sink, crossbar.user_masters[n].sink)
            buffered(crossbar.user_masters[n].source, port.source)
