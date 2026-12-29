#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""2500BASE-X on a GW5AST-138 Q1 lane (Tang Mega 138K Pro Dock SFP cages).

The SerDes runs at 3.125 Gb/s in raw 20-bit mode with its 1:2 gearbox, so the fabric sees four
10-bit code-groups per 78.125 MHz cycle (code-group n in bits [10n, 10n + 10) of the quad's data
buses, first in time at n = 0). The fabric side is basex32.BaseX32Datapath: 8b/10b in fabric, the
code-group aligner (the SerDes word aligner only aligns to 10-bit boundaries) and LiteEth's 32-bit
PCS. A 10-bit symbol rate PCS would need 312.5 MHz, beyond the GW5 fabric.

The quad's lane (GW5SerDes2500) carries no configuration: it goes in the PCIe SerDes wrapper
(gw5_pcie_serdes.GW5APCIEPHYQ1.add_q1_lane), which takes one configuration for all quads (see
gw5_q1_2500_config).
"""

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import CSRStorage, CSRStatus, CSRField
from liteeth.phy.serial.gw5_serdes import gw5_check_lane, gw5_gtr12_quad_params
from liteeth.phy.serial.basex.wrappers.a7_gtp import LinkDownReset

from litex_wr_nic.gateware.basex32 import BaseX32Datapath

# GW5 Raw 40-bit SerDes ----------------------------------------------------------------------------

class GW5SerDes2500(LiteXModule):
    """Raw 3.125 Gb/s Q1 lane: four 10-bit code-groups per fabric clock (78.125 MHz).

    Same interface as LiteEth's GW5SerDes, with a 40-bit tx_data; rx_data[10*n:10*n + 10] is
    code-group n. No configuration: see the module description.
    """
    def __init__(self, platform, lane=0, tx_clk=None, rx_clk=None):
        gw5_check_lane(platform, lane, "GW5SerDes2500")
        self.reset    = Signal()
        self.tx_clk   = Signal() if tx_clk is None else tx_clk
        self.rx_clk   = Signal() if rx_clk is None else rx_clk
        self.tx_clk.attr.add(("syn_keep", 1))
        self.rx_clk.attr.add(("syn_keep", 1))
        self.tx_data  = Signal(40)
        self.rx_data  = Signal(88)
        self.rx_valid = Signal()
        self.rx_empty = Signal()
        self.pll_lock = Signal()
        self.cdr_lock = Signal()
        self.aligned  = Signal()
        self.rx_fifo_level = Signal(5)
        self.tx_fifo_level = Signal(5)

        # # #

        serdes_params = gw5_gtr12_quad_params()
        serdes_params.update({
            f"i_FABRIC_LN{lane}_RSTN_I"         : ~self.reset,
            f"i_LANE{lane}_PCS_TX_RST"          : self.reset,
            f"i_LANE{lane}_PCS_RX_RST"          : self.reset,
            f"i_LANE{lane}_FABRIC_TX_CLK"       : self.tx_clk,
            f"i_LANE{lane}_FABRIC_RX_CLK"       : self.rx_clk,
            f"i_FABRIC_LN{lane}_TXDATA_I"       : Cat(self.tx_data, Constant(0, 40)),
            f"i_FABRIC_LN{lane}_TX_VLD_IN"      : 1,
            f"i_LANE{lane}_RX_IF_FIFO_RDEN"     : ~self.rx_empty,
            f"o_LANE{lane}_PCS_TX_O_FABRIC_CLK" : self.tx_clk,
            f"o_LANE{lane}_PCS_RX_O_FABRIC_CLK" : self.rx_clk,
            f"o_FABRIC_LN{lane}_RXDATA_O"       : self.rx_data,
            f"o_FABRIC_LN{lane}_RX_VLD_OUT"     : self.rx_valid,
            f"o_LANE{lane}_RX_IF_FIFO_EMPTY"    : self.rx_empty,
            f"o_FABRIC_LANE{lane}_CMU_OK_O"     : self.pll_lock,
            f"o_FABRIC_LN{lane}_PMA_RX_LOCK_O"  : self.cdr_lock,
            f"o_LANE{lane}_ALIGN_LINK"          : self.aligned,
            f"o_LANE{lane}_RX_IF_FIFO_RDUSEWD"  : self.rx_fifo_level,
            f"o_LANE{lane}_TX_IF_FIFO_WRUSEWD"  : self.tx_fifo_level,
        })
        self.specials += Instance("GTR12_QUAD", **serdes_params)

# GW5 2500BASE-X PHY -------------------------------------------------------------------------------

class GW5_2500BASEX(LiteXModule):
    """2500BASE-X PHY on GW5AST-138 Q1 lane 0 or 1 (see the module description)."""
    dw          = 32
    linerate    = 3.125e9
    tx_clk_freq = 78.125e6
    rx_clk_freq = 78.125e6

    def __init__(self, platform, lane=0, with_csr=True, pcs_kwargs=None, sys_clk_freq=None,
        link_down_reset_time=None):
        self.reset     = Signal()
        self.pll_lock  = Signal()
        self.cdr_lock  = Signal()
        self.aligned   = Signal()
        self.cd_eth_tx = ClockDomain()
        self.cd_eth_rx = ClockDomain()

        # Datapath (PCS, 8b/10b, code-group alignment) ---------------------------------------------
        self.datapath = datapath = BaseX32Datapath(pcs_kwargs, eth_tx_clk_freq=self.tx_clk_freq)
        self.pcs     = pcs = datapath.pcs
        self.sink    = datapath.sink
        self.source  = datapath.source
        self.link_up = pcs.link_up
        self.aligner = datapath.aligner

        # Cycles without a word from the SerDes: the PCS needs a continuous stream.
        self.rx_gaps = Signal(32)
        self.sync.eth_rx += If(~datapath.rx_valid, self.rx_gaps.eq(self.rx_gaps + 1))

        # Link Down Reset: as GW5_1000BASEX (comma alignment can stay lost after a partner reset).
        self.link_down_reset = None
        if link_down_reset_time is not None:
            assert sys_clk_freq is not None
            self.link_down_reset = LinkDownReset(pcs.link_up, sys_clk_freq, timeout=link_down_reset_time)

        # # #

        # Clocking / Reset -------------------------------------------------------------------------
        reset = self.reset | ResetSignal("sys")
        self.specials += [
            AsyncResetSynchronizer(self.cd_eth_tx, reset | ~self.pll_lock),
            AsyncResetSynchronizer(self.cd_eth_rx, reset | ~self.cdr_lock),
        ]

        # Raw SerDes -------------------------------------------------------------------------------
        self.serdes = serdes = GW5SerDes2500(platform, lane=lane,
            tx_clk = self.cd_eth_tx.clk,
            rx_clk = self.cd_eth_rx.clk)
        self.comb += [
            serdes.reset.eq(reset),
            serdes.tx_data.eq(datapath.tx_data),
            datapath.rx_data.eq(serdes.rx_data[:40]),
            datapath.rx_valid.eq(serdes.rx_valid),
            self.pll_lock.eq(serdes.pll_lock),
            self.cdr_lock.eq(serdes.cdr_lock),
            self.aligned.eq(serdes.aligned),
        ]

        if with_csr:
            self.add_csr()
        elif self.link_down_reset is not None:
            self.comb += self.reset.eq(self.link_down_reset.reset)

    def add_csr(self):
        self._reset = CSRStorage(fields=[
            CSRField("reset", description="PHY reset."),
        ])
        self._status = CSRStatus(fields=[
            CSRField("pll_lock", description="Transmit PLL locked."),
            CSRField("cdr_lock", description="Receive clock recovery locked."),
            CSRField("aligned",  description="Receive comma alignment (10-bit) established."),
            CSRField("link_up",  description="PCS autonegotiation completed."),
            CSRField("shift", size=2, offset=8, description="Code-group rotation of the RX words."),
        ])
        self._rx_gaps = CSRStatus(32, description="RX cycles without SerDes data (should stay 0).")
        reset = self._reset.fields.reset
        if self.link_down_reset is not None:
            self._link_resets = CSRStatus(32, description="PHY resets issued because the link stayed down.")
            self.comb += self._link_resets.status.eq(self.link_down_reset.count)
            reset = reset | self.link_down_reset.reset
        self.comb += self.reset.eq(reset)
        self.specials += [
            MultiReg(Cat(self.pll_lock, self.cdr_lock, self.aligned, self.link_up),
                self._status.status[:4]),
            MultiReg(self.aligner.shift, self._status.status[8:10]),
            MultiReg(self.rx_gaps, self._rx_gaps.status),
        ]
