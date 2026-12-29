#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2015-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from litex.gen import *

from litex.soc.interconnect.csr import CSRConstant

from liteeth.common   import *
from liteeth.mac.core import LiteEthMACCore

from litex_wr_nic.gateware.nic.link import LiteEthLinkStatus, get_link_signals
from litex_wr_nic.gateware.nic.ring_sram import LiteEthMACSRAM, rx_header_length

# MAC PCIe Interface -------------------------------------------------------------------------------

class LiteEthMACPCIeInterface(LiteXModule):
    """MAC interface with its packet SRAMs connected to the PCIe DMAs instead of a Wishbone bus."""
    def __init__(self, nrxslots, ntxslots, eth_mtu=eth_mtu_default, with_rx_header=False,
        with_events=False, sys_clk_freq=125e6):
        depth = (eth_mtu + 7)//8
        assert 8*depth + rx_header_length <= 2**bits_for(eth_mtu) # RX frame + header in a host slot.
        self.sram = LiteEthMACSRAM(depth, nrxslots, ntxslots,
            with_rx_header = with_rx_header,
            with_events    = with_events,
            sys_clk_freq   = sys_clk_freq,
        )
        self.sink, self.source = self.sram.sink, self.sram.source

    def connect_dma(self, dma):
        """Connect to a LitePCIeDMA (without table)."""
        writer, reader = self.sram.writer, self.sram.reader
        return [
            # RX.
            writer.desc.connect(dma.writer.desc_sink),
            writer.source.connect(dma.sink),
            writer.done.eq(dma.writer.irq),
            # TX.
            reader.desc.connect(dma.reader.desc_sink),
            dma.source.connect(reader.sink),
        ]

# MAC ----------------------------------------------------------------------------------------------

class LiteEthPCIeMAC(LiteXModule):
    """64-bit LiteEthMAC with the PCIe interface (same CSRs/constants as with the Wishbone one).

    Constants for the driver, in addition to the slots:

    - rx_ring  : 1: the RX slots are used in ring order.
    - rx_header: bytes of the header before the frame in the RX host buffers, 0: no header.
    - events   : 1: interrupts on request and TX status in the host memory (LiteEthMACEvents).
    """
    def __init__(self, phy, nrxslots, ntxslots, eth_mtu=eth_mtu_default, with_sys_datapath=False,
        with_rx_header=False, with_events=False, sys_clk_freq=125e6, rx_cdc_depth=32):
        self.rx_slots  = CSRConstant(nrxslots)
        self.tx_slots  = CSRConstant(ntxslots)
        self.slot_size = CSRConstant(2**bits_for(eth_mtu))
        self.rx_ring   = CSRConstant(1)
        self.rx_header = CSRConstant(rx_header_length if with_rx_header else 0)
        self.events    = CSRConstant(int(with_events))

        self.core = LiteEthMACCore(phy,
            dw                = 64,
            with_sys_datapath = with_sys_datapath,
            eth_mtu           = eth_mtu,
            rx_cdc_depth      = rx_cdc_depth,
            rx_cdc_buffered   = rx_cdc_depth > 32,
        )
        self.interface = LiteEthMACPCIeInterface(nrxslots, ntxslots, eth_mtu, with_rx_header,
            with_events  = with_events,
            sys_clk_freq = sys_clk_freq,
        )
        self.ev        = self.interface.sram.ev
        self.comb += [
            self.interface.source.connect(self.core.sink),
            self.core.source.connect(self.interface.sink),
        ]

        # Link state, for the PHYs that report it.
        link = get_link_signals(phy)
        if link is not None:
            self.link = LiteEthLinkStatus(*link)

    # CSRs without the core/interface prefixes (as LiteEthMAC).
    def get_csrs(self):
        csrs = self.interface.get_csrs() + self.core.get_csrs()
        if hasattr(self, "link"):
            csrs += self.link.get_csrs()
        return csrs
