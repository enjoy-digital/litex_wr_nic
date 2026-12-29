#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Register between LiteSPI's cores and its PHY.

The paths from the state of the memory-mapped core, through the crossbar, to the shift registers of the
PHY are among the slowest ones of the Tang's images. The cores wait for the answer of the PHY to each
transfer before they release the chip select: a transfer can wait one cycle in the register.
"""

from litex.gen import *

from litex.soc.interconnect import stream

from litespi.common import spi_core2phy_layout

# SPI Flash PHY Register ---------------------------------------------------------------------------

class SPIFlashPHYRegister(LiteXModule):
    """PHY with a registered sink, to give to LiteSPI instead of ``phy``."""
    def __init__(self, phy):
        self.buffer = buffer = stream.Buffer(spi_core2phy_layout)
        self.comb += buffer.source.connect(phy.sink)
        self.sink   = buffer.sink
        self.source = phy.source
        self.cs     = phy.cs
        self.flash  = phy.flash
        if hasattr(phy, "dummy_bits"):
            self.dummy_bits = phy.dummy_bits
