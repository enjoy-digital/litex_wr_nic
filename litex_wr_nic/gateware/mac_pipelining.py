#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Extra pipelining of LiteEth's 64-bit MAC core (with_sys_datapath) for PHY clocks of about 160 MHz
on slow fabrics, where LiteEth does not add its own (eth_needs_pipelining: over 200 MHz)."""

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect import stream
from litex.soc.interconnect.packet import PacketFIFO

from liteeth.common   import eth_mtu_default, eth_packet_fifo_depth, eth_phy_description
from liteeth.fifo     import PacketDropFIFO
from liteeth.mac.core import LiteEthMACCDC
from liteeth.mac.crc  import LiteEthMACCRC32Checker, LiteEthMACCRC32Inserter

from litex_wr_nic.gateware.mac_crc import PipelinedCRC32Checker, PipelinedCRC32Inserter

# Helpers ------------------------------------------------------------------------------------------

def replace_logic(module, submodule):
    """Keep the signals of a (not finalized) LiteEth module, but drive them from a submodule."""
    module._fragment.comb.clear()
    module._fragment.sync.clear()
    module._fragment.specials.clear()
    module._fragment.clock_domains.clear()
    module._submodules.clear()
    module.submodules += submodule

def endpoint_bits(endpoint):
    """All the bits of a word. An empty record is left out: `{}` is not allowed in Verilog."""
    records = [record for record in (endpoint.payload, endpoint.param) if len(record)]
    return Cat(*[record.raw_bits() for record in records], endpoint.first, endpoint.last)

def add_resynchronized_domain(module, name, cd):
    """Clock domain on the clock of `cd` with its own reset synchronizer, after the one of `cd`: one
    synchronizer does not drive both the PHY and the MAC, which are placed apart. As in `cd`, the
    reset also asserts while the clock is stopped (PLL lost): the MAC CDC then discards TX frames
    instead of stalling sys."""
    domain     = ClockDomain(name)
    domain.clk = cd.clk
    module.clock_domains += domain
    module.specials += AsyncResetSynchronizer(domain, cd.rst)

# Wide Buffer --------------------------------------------------------------------------------------

class WideBuffer(LiteXModule):
    """LiteX's Buffer (pipe_valid and pipe_ready) with one select/enable register per 32 bits: a single
    one drives all the payload registers and multiplexers, a critical path with 64 bits and more."""
    def __init__(self, layout, width=32):
        self.sink   = sink   = stream.Endpoint(layout)
        self.source = source = stream.Endpoint(layout)

        # # #

        nbits = len(endpoint_bits(sink))
        valid = Signal()                         # Output of the pipe valid register.
        full  = Signal()                         # The word of the pipe ready register is used.
        fulls = Signal((nbits + width - 1)//width) # Copies of full.
        fulls.attr.add(("syn_preserve", 1))      # Do not merge them.
        self.comb += [
            sink.ready.eq(~valid | ~full),
            source.valid.eq(valid | full),
        ]
        full_next = Signal()
        self.comb += full_next.eq(~source.ready & (full | valid))
        self.sync += [
            If(sink.ready, valid.eq(sink.valid)),
            full.eq(full_next),
            fulls.eq(Replicate(full_next, len(fulls))),
        ]
        # Through a signal: slices of a Cat can't be assigned one by one (in the generated Verilog, each
        # assignment clears the other slices; Migen's simulator does not show it).
        output = Signal(nbits)
        self.comb += endpoint_bits(source).eq(output)
        for n in range(len(fulls)):
            word  = slice(width*n, min(width*(n + 1), nbits))
            size  = word.stop - word.start
            data  = Signal(size, reset_less=True)
            saved = Signal(size, reset_less=True)
            self.sync += [
                If(~valid | ~fulls[n], data.eq(endpoint_bits(sink)[word])),
                If(~fulls[n], saved.eq(data)),
            ]
            self.comb += output[word].eq(Mux(fulls[n], saved, data))

# Pipelined MAC CDC --------------------------------------------------------------------------------

def gray_to_binary(gray):
    return Cat(*[Reduce("XOR", [gray[i] for i in range(n, len(gray))]) for n in range(len(gray))])

class PipelinedAsyncFIFO(LiteXModule):
    """Asynchronous FIFO ("write" to "read" clock domains) with its flags computed in registers.

    ready comes late: it is released with less than 8 free words."""
    def __init__(self, layout, depth):
        self.sink   = sink   = stream.Endpoint(layout)
        self.source = source = stream.Endpoint(layout)
        assert depth == 2**log2_int(depth) and depth >= 32
        addr_bits = log2_int(depth)

        # # #

        mem     = Memory(len(endpoint_bits(sink)), depth)
        wr_port = mem.get_port(write_capable=True, clock_domain="write")
        rd_port = mem.get_port(has_re=True, clock_domain="read")
        self.specials += mem, wr_port, rd_port

        # Pointers, Gray coded between the clock domains.
        wr_ptr,   rd_ptr   = Signal(addr_bits + 1), Signal(addr_bits + 1)
        wr_gray,  rd_gray  = Signal(addr_bits + 1), Signal(addr_bits + 1)
        wr_gray_r, rd_gray_w = Signal(addr_bits + 1), Signal(addr_bits + 1)
        wr_ptr_r, rd_ptr_w = Signal(addr_bits + 1), Signal(addr_bits + 1)
        wr_gray.attr.add("no_retiming")
        rd_gray.attr.add("no_retiming")
        self.specials += [
            MultiReg(wr_gray, wr_gray_r, "read"),
            MultiReg(rd_gray, rd_gray_w, "write"),
        ]

        # Write side. ready is 1 in reset: the words are then discarded.
        used  = Signal(addr_bits + 1)
        ready = Signal(reset=1)
        self.comb += [
            sink.ready.eq(ready),
            wr_port.adr.eq(wr_ptr[:addr_bits]),
            wr_port.dat_w.eq(endpoint_bits(sink)),
            wr_port.we.eq(sink.valid), # When not ready: in a free word.
        ]
        self.sync.write += [
            wr_gray.eq(wr_ptr ^ wr_ptr[1:]),
            rd_ptr_w.eq(gray_to_binary(rd_gray_w)),
            used.eq(wr_ptr - rd_ptr_w),
            ready.eq(~used[addr_bits] & (used[3:addr_bits] != 2**(addr_bits - 3) - 1)),
            If(sink.valid & ready, wr_ptr.eq(wr_ptr + 1)),
        ]

        # Read side.
        valid = Signal() # rd_port.dat_r holds a word.
        fetch = Signal()
        self.comb += [
            fetch.eq((rd_ptr != wr_ptr_r) & (~valid | source.ready)),
            rd_port.adr.eq(rd_ptr[:addr_bits]),
            rd_port.re.eq(fetch),
            endpoint_bits(source).eq(rd_port.dat_r),
            source.valid.eq(valid),
        ]
        self.sync.read += [
            rd_gray.eq(rd_ptr ^ rd_ptr[1:]),
            wr_ptr_r.eq(gray_to_binary(wr_gray_r)),
            If(fetch,
                rd_ptr.eq(rd_ptr + 1),
                valid.eq(1),
            ).Elif(source.ready,
                valid.eq(0),
            )
        ]

class PipelinedMACCDC(LiteXModule):
    """LiteEthMACCDC (either reset also resets the other side) with a PipelinedAsyncFIFO."""
    def __init__(self, cdc, cd_from, cd_to, depth):
        write_ext_rst = Signal() # cd_to reset, synchronized to cd_from.
        write_rst     = Signal() # Write side reset (cd_from).
        self.specials += [
            MultiReg(ResetSignal(cd_to, allow_reset_less=True), write_ext_rst, odomain=cd_from),
            MultiReg(write_rst, cdc.ext_rst_to, odomain=cd_to),
        ]
        self.comb += write_rst.eq(ResetSignal(cd_from, allow_reset_less=True) | write_ext_rst)
        fifo = ResetInserter(["write", "read"])(PipelinedAsyncFIFO(cdc.sink.description, depth))
        self.fifo = ClockDomainsRenamer({"write": cd_from, "read": cd_to})(fifo)
        self.comb += [
            fifo.reset_write.eq(write_ext_rst),
            fifo.reset_read.eq(cdc.ext_rst_to),
            cdc.sink.connect(fifo.sink),
            fifo.source.connect(cdc.source, omit={"valid"}),
            cdc.source.valid.eq(fifo.source.valid & ~cdc.ext_rst_to & ~ResetSignal(cd_to, allow_reset_less=True)),
        ]

# Pipelined Packet FIFOs ---------------------------------------------------------------------------

class PipelinedPacketFIFO(LiteXModule):
    """LiteEth's PacketDropFIFO (no discard) or, with stall, LiteX's PacketFIFO, with the full flag
    computed in registers.

    The flag comes two words late. Without stall, a packet is dropped when it leaves less than 4 free
    words. With stall, the sink waits; only a packet that can't fit in the FIFO is dropped.
    """
    def __init__(self, fifo, payload_depth, stall=False):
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
        if stall:
            # Full without any whole packet to read (for more cycles than the flag is late): too long.
            stuck = Signal(4)
            self.sync += stuck.eq(Cat(full & (rd_ptr == commit_ptr) & ~overflow, stuck[:-1]))
            self.comb += [
                sink.ready.eq(~full | overflow),
                fifo.overflow.eq((stuck == 2**len(stuck) - 1) & ~overflow),
            ]
        else:
            self.comb += [
                sink.ready.eq(1), # Cannot backpressure!
                fifo.drop.eq(sink.valid & sink.last & ~commit),
            ]
        self.comb += [
            store.eq(sink.valid & ~overflow & ~full),
            commit.eq(store & sink.last),
            wr_port.adr.eq(wr_ptr[:addr_bits]),
            wr_port.dat_w.eq(Cat(sink.payload.raw_bits(), sink.first, sink.last)),
            wr_port.we.eq(sink.valid), # When full: in the margin, free words.
        ]
        self.sync += [
            used.eq(wr_ptr - rd_ptr),
            full.eq(used[addr_bits] | (used[2:addr_bits] == 2**(addr_bits - 2) - 1)),
            If(sink.valid & sink.ready,
                If(store, wr_ptr.eq(wr_ptr + 1)),
                overflow.eq(~store & ~sink.last),
                # Rewind: as far as the read side knows, this packet never arrived.
                If(sink.last & ~store, wr_ptr.eq(commit_ptr)),
            ),
            If(commit, commit_ptr.eq(wr_ptr + 1)),
        ]
        if stall:
            self.sync += If(fifo.overflow, overflow.eq(1))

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

def add_mac_pipelining(core, tx_cdc_depth=32, rx_cdc_depth=32):
    """Add buffers between the stages of a LiteEthMACCore with its datapath in sys (before finalize).

    TX: around the CDC (it masks its valid with the resets) and before the PHY (its ready).
    RX: between the packet drop FIFO and the CDC; after the CRC and padding checkers, whose error is
    combinational from the byte enables.
    The CRC stages, the CDCs and the packet FIFOs are replaced by pipelined ones."""
    layout = eth_phy_description(64)

    def insert(datapath, index, cd):
        buf = WideBuffer(layout)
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

    # Pipelined stages.
    fifo_depth = eth_packet_fifo_depth(eth_mtu_default, 64)
    def replace(datapath, cls, logic):
        stage = datapath.pipeline[find(datapath, cls)]
        replace_logic(stage, logic(stage))
    replace(tx, LiteEthMACCRC32Inserter, lambda crc:  PipelinedCRC32Inserter(crc.sink, crc.source))
    replace(tx, LiteEthMACCDC,           lambda cdc:  PipelinedMACCDC(cdc, "sys", "eth_tx", tx_cdc_depth))
    replace(tx, PacketFIFO,              lambda fifo: PipelinedPacketFIFO(fifo, fifo_depth, stall=True))
    replace(rx, PacketDropFIFO,          lambda fifo: PipelinedPacketFIFO(fifo, fifo_depth))
    replace(rx, LiteEthMACCDC,           lambda cdc:  PipelinedMACCDC(cdc, "eth_rx", "sys", rx_cdc_depth))
    replace(rx, LiteEthMACCRC32Checker,  lambda crc:  PipelinedCRC32Checker(crc.sink, crc.source, crc.error))
