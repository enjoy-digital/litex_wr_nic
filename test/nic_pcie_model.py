#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""PCIe link and host memory model for the NIC datapath simulations.

The real LitePCIe endpoint/DMAs run on top of PHYModel, which behaves as a 64-bit 7-series PHY
connected to a host: both directions have a limited bandwidth, reads have a round trip latency and
the Completions are split. The host can also read the CSRs (BAR0). Host memory is a dict of 32-bit
words, in host (little-endian) byte order.
"""

import random

from collections import deque

from migen import *
from migen.sim import passive

from litex.gen import *

from litex.soc.interconnect import stream

from litepcie.common import phy_layout, get_bar_mask

# Helpers ------------------------------------------------------------------------------------------

def swap32(value):
    return int.from_bytes(value.to_bytes(4, "little"), "big")

# PHY Model ----------------------------------------------------------------------------------------

class PHYModel(LiteXModule):
    """64-bit PHY + PCIe link + host.

    - bytes_per_cycle: link bandwidth per direction (4 = 500 MB/s at 125 MHz: Gen2 x1).
    - read_latency   : cycles from a read request on the link to its first Completion (225 = 1.8 us).
    - tlp_overhead   : link bytes per TLP in addition to its DWs (framing, sequence number, LCRC).
    - tx_buffer      : bytes buffered by the hard IP before it stalls the user side.
    - stall          : probability to stall the user side on a cycle, random extra read latency too.
    """
    endianness = "big" # As S7PCIEPHY.

    def __init__(self, bytes_per_cycle=4, read_latency=225, max_payload_size=256, max_request_size=512,
        completion_size=256, tlp_overhead=8, tx_buffer=2048, stall=0, seed=0):
        self.data_width       = 64
        self.id               = 0x0100
        self.bar0_mask        = get_bar_mask(0x100000)
        self.max_request_size = Signal(10, reset=max_request_size)
        self.max_payload_size = Signal(10, reset=max_payload_size)
        self.sink             = stream.Endpoint(phy_layout(64))
        self.source           = stream.Endpoint(phy_layout(64))

        # # #

        self.bytes_per_cycle = bytes_per_cycle
        self.read_latency    = read_latency
        self.completion_size = completion_size
        self.tlp_overhead    = tlp_overhead
        self.tx_buffer       = tx_buffer
        self.stall           = stall
        self.random          = random.Random(seed)
        self.memory          = {}      # Host memory: DW address -> host order 32-bit word.
        self.cycle           = 0
        self.writes          = []      # (cycle, address, bytes), when emitted by the DMA.
        self.reads           = []      # (cycle, address, bytes).
        self.write_hold      = False   # Refuse the user side (link down/no credits).
        self.up_free         = 0       # Cycle the upstream   link is free at.
        self.dn_free         = 0       # Cycle the downstream link is free at.
        self.completions     = deque() # To the user: (cycle, dwords).
        self.csr_data        = None    # Completion of the CSR read.

    # Host memory access.
    def write_host(self, address, data):
        assert address%4 == 0
        data = data + bytes(-len(data)%4)
        for i in range(0, len(data), 4):
            self.memory[(address + i)//4] = int.from_bytes(data[i:i+4], "little")

    def read_host(self, address, length):
        assert address%4 == 0
        data = b"".join(self.memory.get(address//4 + i, 0xdeadbeef).to_bytes(4, "little")
            for i in range((length + 3)//4))
        return data[:length]

    # Link.
    def link_cycles(self, ndwords):
        return (4*ndwords + self.tlp_overhead)/self.bytes_per_cycle

    def csr_read(self, address):
        """32-bit read in BAR0: its Completion is ordered with the writes to the host memory."""
        self.csr_data = None
        self.completions.appendleft((self.cycle, [(0b00_00000 << 24) | 1, 0x0000_ff0f, address]))
        while self.csr_data is None:
            yield
        return self.csr_data

    def receive_tlp(self, dwords):
        fmt_type     = (dwords[0] >> 24) & 0x7f
        length       = dwords[0] & 0x3ff
        address      = dwords[2] & 0xfffffffc
        self.up_free = max(self.up_free, self.cycle) + self.link_cycles(len(dwords))
        if fmt_type == 0b10_01010:   # Completion.
            assert length == 1
            self.csr_data = swap32(dwords[3])
            return
        assert length != 0 and address//4096 == (address + 4*length - 1)//4096, "4KB crossing"
        if fmt_type == 0b10_00000:   # Memory Write.
            assert len(dwords) == 3 + length
            for i, dword in enumerate(dwords[3:]):
                self.memory[address//4 + i] = swap32(dword)
            self.writes.append((self.cycle, address, 4*length))
        elif fmt_type == 0b00_00000: # Memory Read.
            assert len(dwords) == 3
            self.reads.append((self.cycle, address, 4*length))
            tag   = (dwords[1] >> 8) & 0xff
            ready = self.up_free + self.read_latency
            if self.stall:
                ready += self.random.randrange(self.read_latency + 1)
            remaining = 4*length
            while remaining:
                # Completions end on a multiple of the completion size (Read Completion Boundary).
                size = min(remaining, self.completion_size - address%self.completion_size)
                cpld = [
                    (0b10_01010 << 24) | size//4,
                    (0x0000 << 16) | remaining,
                    (self.id << 16) | (tag << 8) | (address & 0x7f),
                ] + [swap32(self.memory.get(address//4 + i, 0xdeadbeef)) for i in range(size//4)]
                self.dn_free = max(self.dn_free, ready) + self.link_cycles(len(cpld))
                self.completions.append((self.dn_free, cpld))
                address   += size
                remaining -= size
        else:
            raise ValueError(f"Unexpected TLP {fmt_type:07b}")

    @passive
    def generator(self):
        rx_dwords = []
        tx_beats  = deque()
        while True:
            # User -> Host.
            if (yield self.sink.valid) and (yield self.sink.ready):
                dat, be = (yield self.sink.dat), (yield self.sink.be)
                rx_dwords += [(dat >> 32*i) & 0xffffffff for i in range(2) if (be >> 4*i) & 0xf]
                if (yield self.sink.last):
                    self.receive_tlp(rx_dwords)
                    rx_dwords = []
            ready = (self.up_free - self.cycle)*self.bytes_per_cycle < self.tx_buffer
            if self.write_hold or (self.stall and self.random.random() < self.stall):
                ready = False
            yield self.sink.ready.eq(ready)
            # Host -> User.
            if (yield self.source.valid) and (yield self.source.ready):
                tx_beats.popleft()
            while self.completions and self.completions[0][0] <= self.cycle:
                dwords = self.completions.popleft()[1]
                for i in range(0, len(dwords), 2):
                    beat = dwords[i:i+2]
                    tx_beats.append((
                        sum(dword << 32*j for j, dword in enumerate(beat)),
                        (1 << 4*len(beat)) - 1,
                        i + 2 >= len(dwords)))
            if tx_beats:
                yield self.source.dat.eq(tx_beats[0][0])
                yield self.source.be.eq(tx_beats[0][1])
                yield self.source.last.eq(tx_beats[0][2])
            yield self.source.valid.eq(len(tx_beats) != 0)
            yield
            self.cycle += 1
