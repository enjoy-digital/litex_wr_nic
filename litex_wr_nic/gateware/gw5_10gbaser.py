#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""10GBASE-R (and 5GBASE-R) on a GW5AST-138 Q1 lane next to PCIe (Tang Mega 138K Pro Dock SFP cages).

LiteEth's GW5_10G_BASER (soft 66b/64b gearboxes, 64b/66b PCS, XGMII adapters, 64 bits per clock at
linerate/64) without its own quad and configuration: Gowin only places a Q1 quad in the PCIe SerDes
wrapper (gw5_pcie_serdes.GW5APCIEPHYQ1.add_q1_lane) and takes one configuration for all quads. The
lane signals are in `serdes`; the configuration for both lanes is gw5_q1_10g_config.serdes_baser_csr.

Reference: 125 MHz on Q1 REFCLK0, from the dock's second MS5351 (PLL1): the 100 MHz REFCLK1 of the
BASE-X PHYs does not reach these line rates (CPLL feedback divider). eth_tx runs at the reference x
165/128 (10GBASE-R): 161.13 MHz with a 125 MHz reference, so tx_clk_freq checks the reference.

MAC (mac_sys_datapath): at 161.13 MHz only the packet FIFOs and CDCs run at the PHY clocks, the
64-bit preamble/CRC/padding stages run in sys. A 64-bit sys path under 156.25 MHz is slower than the
line (75 MHz: 4.8 Gb/s), which only bounds the average rate:
- TX: the MAC's packet FIFO (eth_tx) holds a frame whole before it starts, so it leaves at line rate
  whatever the sys rate; the PHY never sees a gap in a frame.
- RX: the MAC's packet drop FIFO (eth_rx) always accepts and only passes on whole frames; a frame that
  does not fit is dropped whole (ethmacN_rx_datapath_drops). The deeper RX CDC behind it
  (mac_rx_cdc_depth words) absorbs the difference between the line and sys rates in a burst: 2048
  words, about 10 full-size frames. The NIC's SRAM slots come after it and never stall it: when the
  host does not empty them in time, frames are dropped there (ethmacN_sram_writer_errors).
mac_pipelining adds buffers between these stages (mac_pipelining.add_mac_pipelining).
"""

from migen import *

from litex.gen import *

from litex.soc.interconnect.csr import CSRStatus

from liteeth.phy.serial.baser.wrappers.gw5 import GW5_10G_BASER
from liteeth.phy.serial.basex.wrappers.a7_gtp import LinkDownReset

from litex_wr_nic.gateware.baser_pipelining import add_baser_pipelining

# GW5 Q1 Lane --------------------------------------------------------------------------------------

class GW5Q1Lane:
    """Signals of the lane used by a GTR12_QUAD instance, named as in LiteEth's GW5SerDes."""
    def __init__(self, quad, lane):
        io = quad.get_io
        self.reset         = io(f"LANE{lane}_PCS_TX_RST")
        self.tx_clk        = io(f"LANE{lane}_FABRIC_TX_CLK")
        self.rx_clk        = io(f"LANE{lane}_FABRIC_RX_CLK")
        self.tx_data       = io(f"FABRIC_LN{lane}_TXDATA_I")
        self.rx_data       = io(f"FABRIC_LN{lane}_RXDATA_O")
        self.rx_valid      = io(f"FABRIC_LN{lane}_RX_VLD_OUT")
        self.rx_empty      = io(f"LANE{lane}_RX_IF_FIFO_EMPTY")
        self.pll_lock      = io(f"FABRIC_LANE{lane}_CMU_OK_O")
        self.cdr_lock      = io(f"FABRIC_LN{lane}_PMA_RX_LOCK_O")
        self.rx_fifo_level = io(f"LANE{lane}_RX_IF_FIFO_RDUSEWD")
        self.tx_fifo_level = io(f"LANE{lane}_TX_IF_FIFO_WRUSEWD")
        self.aligned       = Signal() # No comma alignment at BASE-R.

# GW5 10GBASE-R PHY --------------------------------------------------------------------------------

class GW5_10GBASER(GW5_10G_BASER):
    """10GBASE-R PHY on GW5AST-138 Q1 lane 0 or 1, for GW5APCIEPHYQ1 (see the module description)."""
    mac_sys_datapath = True # MAC framing/checking in sys (see the module description).
    mac_rx_cdc_depth = 2048 # 64-bit words.
    mac_pipelining   = True # Extra buffers between the MAC stages.

    def __init__(self, platform, lane=0, with_csr=True, with_prbs=False, sys_clk_freq=None,
        link_down_reset_time=None):
        # Drop the single-lane configuration that LiteEth's PMA adds to the project script.
        tcl  = platform.toolchain.additional_tcl_commands
        ntcl = len(tcl)
        GW5_10G_BASER.__init__(self, platform, lane=lane, with_csr=False, with_prbs=with_prbs)
        assert "set_csr gw5_10gbaser.csr" in tcl[ntcl:]
        del tcl[ntcl:]

        # Take the lane out of the PMA's quad: it goes in the PCIe SerDes wrapper.
        quads = [s for s in self.pma._fragment.specials
            if isinstance(s, Instance) and s.of == "GTR12_QUAD"]
        assert len(quads) == 1
        self.pma._fragment.specials.remove(quads[0])
        self.serdes = GW5Q1Lane(quads[0], lane)

        # LiteEth's PCS and XGMII adapters do not reach 161 MHz with the rest of the NIC.
        add_baser_pipelining(self)

        self.pll_lock = self.pma.pll_lock
        self.cdr_lock = self.pma.cdr_lock

        # The PCS status is a register on the recovered clock: when that clock stops (cable removed),
        # it keeps its value. The eth_rx reset is asserted without the clock (CDR lock lost).
        pcs_link_up  = self.link_up
        self.link_up = Signal()
        self.comb += self.link_up.eq(pcs_link_up & ~self.cd_eth_rx.rst)

        # Reset: the PHY reset (CSR) and the link-down reset, as the BASE-X PHYs: the PCS only slips
        # bits, it cannot restart the receiver when its clock recovery locked wrong. Held off while the
        # PRBS31 checker is enabled: the pattern has no blocks, so no link, and is not a fault.
        self.link_down_reset_hold = Signal() # In sys: the recovered clock can be stopped.
        self.link_down_reset = None
        if link_down_reset_time is not None:
            assert sys_clk_freq is not None
            self.link_down_reset = LinkDownReset(self.link_up | self.link_down_reset_hold,
                sys_clk_freq, timeout=link_down_reset_time)
            phy_reset  = self.reset
            self.reset = Signal()
            self.comb += phy_reset.eq(self.reset | self.link_down_reset.reset)

        if with_csr:
            self.add_csr()

    def add_csr(self):
        GW5_10G_BASER.add_csr(self)
        if self.link_down_reset is not None:
            self._link_resets = CSRStatus(32, description="PHY resets issued because the link stayed down.")
            self.comb += [
                self._link_resets.status.eq(self.link_down_reset.count),
                self.link_down_reset_hold.eq(self._control.fields.rx_prbs31_enable),
            ]

# GW5 5GBASE-R PHY ---------------------------------------------------------------------------------

class GW5_5GBASER(GW5_10GBASER):
    """5GBASE-R: the same datapath at half the rate (80.57 MHz)."""
    linerate    = 5.15625e9
    tx_clk_freq = linerate/64
    rx_clk_freq = linerate/64
