#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# Copyright (c) 2022 Tongchen126 <https://github.com/tongchen126>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect import wishbone

from litex.soc.cores.dma import *

from litepcie.frontend.dma import *

# LitePCIe2WishboneDMA -----------------------------------------------------------------------------

class LitePCIe2WishboneDMA(LiteXModule):
    def __init__(self, endpoint, dma, data_width=64, mode="pcie2wb"):
        assert mode in ["pcie2wb", "wb2pcie"]
        assert dma.data_width == data_width
        self.bus  =  bus = wishbone.Interface(data_width=data_width)
        self.desc = desc = stream.Endpoint([("host_addr", 32), ("bus_addr", 32), ("length", 32)])
        self.irq  = Signal()

        # # #

        # Signals.
        # --------
        host_addr = Signal(32)
        bus_addr  = Signal(32)
        length    = Signal(32)
        dma_done  = Signal()
        dma_sent  = Signal()

        # PCIe -> Wishbone.
        # -----------------
        if mode == "pcie2wb":
            self.wb_dma = wb_dma = WishboneDMAWriter(self.bus, endianness="big")
            self.wb_dma.add_ctrl()
            self.comb += dma.source.connect(wb_dma.sink)

        # Wishbone -> PCIe.
        # -----------------
        if mode == "wb2pcie":
            self.wb_dma = wb_dma = WishboneDMAReader(self.bus, endianness="big")
            self.wb_dma.add_ctrl()
            self.comb += wb_dma.source.connect(dma.sink)

        # PCIe DMA Sent.
        # --------------
        # Wishbone -> PCIe: the PCIe DMA accepts the descriptor at the start and buffers up to a few
        # requests of data, so the transfer is only complete once its last request has been emitted
        # (DMA IRQ). Reporting it earlier lets the host see the slot (MSI/pending) before its last
        # writes and read a partial frame.
        self.fsm = fsm = FSM(reset_state="IDLE")
        if mode == "wb2pcie":
            self.sync += If(fsm.ongoing("IDLE"), dma_sent.eq(0)).Elif(dma.irq, dma_sent.eq(1))
        else:
            self.comb += dma_sent.eq(1)

        # FSM.
        # ----
        fsm.act("IDLE",
            wb_dma.enable.eq(0),
            # Wait for a Descriptor.
            If(desc.valid,
                NextValue(host_addr, desc.host_addr),
                NextValue(bus_addr,  desc.bus_addr),
                NextValue(length,    desc.length),
                NextValue(dma_done,  0),
                NextState("RUN")
            )
        )
        fsm.act("RUN",
            # Initiate Wishbone DMA.
            wb_dma.enable.eq(1),
            wb_dma.base.eq(bus_addr),
            wb_dma.length.eq(length),

            # Initiate PCIe DMA.
            dma.desc_sink.valid.eq(~dma_done),
            dma.desc_sink.address.eq(host_addr),
            dma.desc_sink.length.eq(length),
            If(dma.desc_sink.ready,
                NextValue(dma_done, 1)
            ),

            # Wait Wishbone DMA and PCIe DMA to be done.
            If(wb_dma.done & dma_done & dma_sent,
                self.irq.eq(1),
                desc.ready.eq(1),
                NextState("IDLE"),
            )
        )
