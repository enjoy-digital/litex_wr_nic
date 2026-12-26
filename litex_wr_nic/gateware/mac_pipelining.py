#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Extra pipelining of LiteEth's 64-bit MAC core (with_sys_datapath) for PHY clocks of about 160 MHz
on slow fabrics, where LiteEth does not add its own (eth_needs_pipelining: over 200 MHz)."""

from migen import *
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect import stream

from liteeth.common   import eth_mtu_default, eth_packet_fifo_depth, eth_phy_description
from liteeth.fifo     import PacketDropFIFO
from liteeth.mac.core import LiteEthMACCDC

# Helpers ------------------------------------------------------------------------------------------

def replace_logic(module, submodule):
    """Keep the signals of a (not finalized) LiteEth module, but drive them from a submodule."""
    module._fragment.comb.clear()
    module._fragment.sync.clear()
    module._fragment.specials.clear()
    module._submodules.clear()
    module.submodules += submodule

def add_resynchronized_domain(module, name, cd):
    """Clock domain on the clock of `cd` with its own reset synchronizer, after the one of `cd`: one
    synchronizer does not drive both the PHY and the MAC, which are placed apart. As in `cd`, the
    reset also asserts while the clock is stopped (PLL lost): the MAC CDC then discards TX frames
    instead of stalling sys."""
    domain     = ClockDomain(name)
    domain.clk = cd.clk
    module.clock_domains += domain
    module.specials += AsyncResetSynchronizer(domain, cd.rst)

# Pipelined Packet Drop FIFO -----------------------------------------------------------------------

class PipelinedPacketDropFIFO(LiteXModule):
    """LiteEth's PacketDropFIFO (no discard) with its full flag computed in registers.

    The flag comes two words late: a packet is dropped when it leaves less than 4 free words.
    """
    def __init__(self, fifo, payload_depth):
        sink, source = fifo.sink, fifo.source
        assert payload_depth == 2**log2_int(payload_depth) and payload_depth >= 16
        assert sink.description.param_layout == []
        addr_bits = log2_int(payload_depth)

        # # #

        data_bits = len(sink.payload.raw_bits())
        mem       = Memory(data_bits + 2, payload_depth)
        wr_port   = mem.get_port(write_capable=True)
        rd_port   = mem.get_port(has_re=True)
        self.specials += mem, wr_port, rd_port

        # Write side.
        wr_ptr     = Signal(addr_bits + 1) # Next slot to write, uncommitted words included.
        commit_ptr = Signal(addr_bits + 1) # One past the last committed word.
        rd_ptr     = Signal(addr_bits + 1) # Next word to fetch out of the memory.
        used       = Signal(addr_bits + 1)
        full       = Signal()
        overflow   = Signal()              # This packet has already lost a word.
        store      = Signal()
        commit     = Signal()
        self.comb += [
            sink.ready.eq(1), # Cannot backpressure!
            store.eq(sink.valid & ~overflow & ~full),
            commit.eq(store & sink.last),
            fifo.drop.eq(sink.valid & sink.last & ~commit),
            wr_port.adr.eq(wr_ptr[:addr_bits]),
            wr_port.dat_w.eq(Cat(sink.payload.raw_bits(), sink.first, sink.last)),
            wr_port.we.eq(sink.valid), # When full: in the margin, free words.
        ]
        self.sync += [
            used.eq(wr_ptr - rd_ptr),
            full.eq(used[addr_bits] | (used[2:addr_bits] == 2**(addr_bits - 2) - 1)),
            If(sink.valid,
                If(store, wr_ptr.eq(wr_ptr + 1)),
                overflow.eq(~store & ~sink.last),
                # Rewind: as far as the read side knows, this packet never arrived.
                If(sink.last & ~store, wr_ptr.eq(commit_ptr)),
            ),
            If(commit, commit_ptr.eq(wr_ptr + 1)),
        ]

        # Read side: committed words only.
        out_valid = Signal() # rd_port.dat_r holds a fetched word.
        fetch     = Signal()
        self.comb += [
            fetch.eq((rd_ptr != commit_ptr) & (~out_valid | source.ready)),
            rd_port.adr.eq(rd_ptr[:addr_bits]),
            rd_port.re.eq(fetch),
            source.payload.raw_bits().eq(rd_port.dat_r[:data_bits]),
            source.first.eq(rd_port.dat_r[data_bits + 0]),
            source.last.eq( rd_port.dat_r[data_bits + 1]),
            source.valid.eq(out_valid),
        ]
        self.sync += [
            If(fetch,
                rd_ptr.eq(rd_ptr + 1),
                out_valid.eq(1),
            ).Elif(source.ready,
                out_valid.eq(0),
            )
        ]

# MAC Pipelining -----------------------------------------------------------------------------------

def add_mac_pipelining(core):
    """Add buffers between the stages of a LiteEthMACCore with its datapath in sys (before finalize).

    TX: around the CDC (it masks its valid with the resets) and before the PHY (its ready).
    RX: between the packet drop FIFO, which is replaced by the pipelined one, and the CDC; after the
    CRC and padding checkers, whose error is combinational from the byte enables."""
    layout = eth_phy_description(64)

    def insert(datapath, index, cd):
        buf = stream.Buffer(layout, pipe_valid=True, pipe_ready=True)
        buf = datapath.to_cd(buf, cd) if hasattr(datapath, "to_cd") else ClockDomainsRenamer(cd)(buf)
        datapath.submodules += buf
        datapath.pipeline.insert(index, buf)

    def find(datapath, cls):
        return [isinstance(stage, cls) for stage in datapath.pipeline].index(True)

    # TX: core sink, padding, CRC, preamble, CDC, packet FIFO, (gap), PHY.
    tx  = core.tx_datapath
    cdc = find(tx, LiteEthMACCDC)
    insert(tx, len(tx.pipeline) - 1, "eth_tx")
    insert(tx, cdc + 1, "eth_tx")
    insert(tx, cdc,     "sys")

    # RX: PHY, packet drop FIFO, CDC, preamble, CRC, padding, core source.
    rx  = core.rx_datapath
    cdc = find(rx, LiteEthMACCDC)
    assert len(rx.pipeline) - cdc == 5
    insert(rx, cdc + 4, "sys")
    insert(rx, cdc + 3, "sys")
    insert(rx, cdc,     "eth_rx")
    fifo = rx.pipeline[find(rx, PacketDropFIFO)]
    replace_logic(fifo, PipelinedPacketDropFIFO(fifo,
        payload_depth = eth_packet_fifo_depth(eth_mtu_default, 64)))
