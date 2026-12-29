#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""2500BASE-X on an Artix-7 GTP with a 4-code-group (40-bit) fabric interface.

LiteEth's A7_2500BASEX runs its 8-bit PCS and 8b/10b at 312.5 MHz, which misses timing on the
Acorn (XC7A200T-3). Here the GTP uses its 4-byte fabric interface (RX/TX_DATA_WIDTH = 40, 8b/10b
disabled): TXUSRCLK/RXUSRCLK stay at 156.25 MHz (line rate / 20) and TXUSRCLK2/RXUSRCLK2, the
eth_tx/eth_rx domains, run at 78.125 MHz from the same PLLs. The fabric side is the 32-bit
datapath of basex32 (fabric 8b/10b, code-group aligner, LiteEth's PCS(dw=32)).
"""

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import CSRStorage, CSRStatus, CSRField

from liteeth.phy.serial.basex.pma.gtp_7series import PMA_A7_GTP_BASEX
from liteeth.phy.serial.basex.wrappers.a7_gtp import LinkDownReset

from litex_wr_nic.gateware.basex32 import BaseX32Datapath

# GTP PMA, 40-bit Fabric Interface -----------------------------------------------------------------

class PMA_A7_GTP_BASEX40(PMA_A7_GTP_BASEX):
    """LiteEth's GTP BASE-X PMA at 3.125 Gb/s with the GTP's 4-byte fabric interface.

    tx_data/rx_data: four raw 10-bit code-groups per eth_tx/eth_rx (78.125 MHz) cycle, first in
    time in the LSBs. eth_tx_half/eth_rx_half (156.25 MHz) clock TXUSRCLK/RXUSRCLK. The base
    class's 20-bit gearbox is left without loads.

    tx_clocking: another PMA_A7_GTP_BASEX40 on the same QPLL to take the TX clocks from (its
    TXOUTCLK PLL), instead of this one's. The 4-byte interface needs two clocks per direction at
    the GTP: on the Acorn, two SFP PHYs and the PCIe GTP exceed the 12 clocks of the GTP's clock
    region unless the SFP PHYs share TX clocks.
    """
    def __init__(self, qpll_channel, data_pads, sys_clk_freq,
        tx_cm_buf_type="BUFH", rx_cm_buf_type="BUFG", with_channel=True, tx_clocking=None, **kwargs):
        PMA_A7_GTP_BASEX.__init__(self, qpll_channel, data_pads, sys_clk_freq,
            linerate       = 3.125e9,
            tx_clk_freq    = 312.5e6,
            rx_clk_freq    = 312.5e6,
            tx_cm_buf_type = tx_cm_buf_type,
            rx_cm_buf_type = rx_cm_buf_type,
            with_channel   = False,
            **kwargs)
        self.with_channel = with_channel
        self.tx_clk_freq  = 78.125e6
        self.rx_clk_freq  = 78.125e6

        # Clocking: eth_tx/eth_rx at 78.125 MHz (TXUSRCLK2/RXUSRCLK2) ----------------------------
        # The base class creates them at 312.5 MHz: retarget its PLL outputs (the PLL configuration
        # is computed at finalization). Each extra clock counts in the GTP's clock region, which is
        # full on the Acorn.
        for cm, cd in [(self.tx_cm, self.cd_eth_tx), (self.rx_cm, self.cd_eth_rx)]:
            n = [i for i, (other_cd, _, _) in enumerate(cm._clkout_cds) if other_cd is cd]
            assert len(n) == 1
            cm.clkouts[n[0]] = cm.clkouts[n[0]]._replace(freq=self.tx_clk_freq)

        # Shared TX clocking: drop this PMA's TX PLL (with its buffers and reset synchronizers),
        # clock the TX domains and the GTP's TX side from the other PMA's.
        if tx_clocking is not None:
            assert tx_clocking.tx_clk_freq == self.tx_clk_freq
            self._submodules = [(n, m) for n, m in self._submodules if m is not self.tx_cm]
            object.__setattr__(self, "tx_cm", tx_clocking.tx_cm)
            # Same clock signals (no alias nets): the clock constraints on this PHY's TX clocks
            # (LiteX add_ethernet) then apply to the other PHY's clocks.
            self.cd_eth_tx_half.clk = tx_clocking.cd_eth_tx_half.clk
            self.cd_eth_tx.clk      = tx_clocking.cd_eth_tx.clk
            self.specials += AsyncResetSynchronizer(self.cd_eth_tx, ~tx_clocking.tx_cm.locked)
            self.gtp_params.update(
                i_TXUSRCLK  = ClockSignal("eth_tx_half"),
                i_TXUSERRDY = tx_clocking.tx_cm.locked,
            )

        # 40-bit data -----------------------------------------------------------------------------
        self.tx_data = tx_data = Signal(40)
        self.rx_data = rx_data = Signal(40)
        tx_cgs = [tx_data[10*i:10*(i + 1)] for i in range(4)]
        rx_cgs = [rx_data[10*i:10*(i + 1)] for i in range(4)]
        self.gtp_params.update(
            p_RX_DATA_WIDTH  = 40,
            p_TX_DATA_WIDTH  = 40,
            # 8b/10b disabled: each 10-bit code-group is data byte + CHARISK/DISPERR (RX) or
            # CHARDISPVAL/CHARDISPMODE (TX) bits.
            o_RXDATA         = Cat(*[cg[:8] for cg in rx_cgs]),
            o_RXCHARISK      = Cat(*[cg[8]  for cg in rx_cgs]),
            o_RXDISPERR      = Cat(*[cg[9]  for cg in rx_cgs]),
            i_RXUSRCLK2      = ClockSignal("eth_rx"),
            i_TXDATA         = Cat(*[cg[:8] for cg in tx_cgs]),
            i_TXCHARDISPVAL  = Cat(*[cg[8]  for cg in tx_cgs]),
            i_TXCHARDISPMODE = Cat(*[cg[9]  for cg in tx_cgs]),
            i_TXUSRCLK2      = ClockSignal("eth_tx"),
        )

# A7_2500BASEX32 PHY -------------------------------------------------------------------------------

class A7_2500BASEX32(LiteXModule):
    """2500BASE-X PHY on an Artix-7 GTP, 32-bit at 78.125 MHz (see the module description).

    Same parameters and public handles as LiteEth's A7_1000BASEX/A7_2500BASEX.
    """
    dw          = 32
    linerate    = 3.125e9
    tx_clk_freq = 78.125e6
    rx_clk_freq = 78.125e6

    def __init__(self, qpll_channel, data_pads, sys_clk_freq, with_csr=True,
        pcs_kwargs           = None,
        tx_cm_type           = "PLL",
        tx_cm_buf_type       = "BUFH",
        tx_polarity          = 0,
        rx_cm_type           = "PLL",
        rx_cm_buf_type       = "BUFG",
        rx_polarity          = 0,
        link_down_reset_time = None,
        tx_clocking          = None, # Other A7_2500BASEX32 to take the TX clocks from (see PMA).
    ):
        # Datapath (PCS, 8b/10b, code-group alignment) ---------------------------------------------
        self.datapath = datapath = BaseX32Datapath(pcs_kwargs, eth_tx_clk_freq=self.tx_clk_freq)
        self.pcs     = pcs = datapath.pcs
        self.sink    = datapath.sink
        self.source  = datapath.source
        self.link_up = pcs.link_up

        # PMA --------------------------------------------------------------------------------------
        self.pma = pma = PMA_A7_GTP_BASEX40(qpll_channel, data_pads, sys_clk_freq,
            tx_cm_type     = tx_cm_type,
            tx_cm_buf_type = tx_cm_buf_type,
            rx_cm_type     = rx_cm_type,
            rx_cm_buf_type = rx_cm_buf_type,
            rx_polarity    = rx_polarity,
            tx_polarity    = tx_polarity,
            with_channel   = False,
            tx_clocking    = None if tx_clocking is None else tx_clocking.pma,
        )
        self.comb += [
            pma.tx_data.eq(datapath.tx_data),
            datapath.rx_data.eq(pma.rx_data),
            datapath.rx_valid.eq(pma.rx_valid),
            pma.align.eq(pcs.align),
            pma.restart.eq(pcs.restart),
        ]

        # Link Down Reset: optional, the PHY reset is also driven by the CSR (with_csr). The reset stops
        # the TX clocks: not while the PHY that takes them from this one has a link.
        self.tx_clocks_in_use = Signal()
        if tx_clocking is not None:
            tx_clocking.comb += tx_clocking.tx_clocks_in_use.eq(self.link_up)
        self.link_down_reset = None
        if link_down_reset_time is not None:
            self.link_down_reset = LinkDownReset(pcs.link_up | self.tx_clocks_in_use, sys_clk_freq,
                timeout=link_down_reset_time)

        # Preserve public handles without registering the PMA's submodules twice.
        for name in (
            "cd_eth_tx", "cd_eth_rx", "cd_eth_tx_half", "cd_eth_rx_half",
            "txoutclk", "rxoutclk", "txoutclk_freq", "rxoutclk_freq", "reset",
            "gtp_params", "tx_cm", "rx_cm", "tx_init", "rx_init",
        ):
            object.__setattr__(self, name, getattr(pma, name))
        if with_csr:
            self.add_csr()
        elif self.link_down_reset is not None:
            self.comb += self.reset.eq(self.link_down_reset.reset)

    def add_csr(self):
        self._reset = CSRStorage(description="PHY reset.")
        self._status = CSRStatus(fields=[
            CSRField("link_up", description="PCS autonegotiation completed."),
            CSRField("shift", size=2, offset=8, description="Code-group rotation of the RX words."),
        ])
        reset = self._reset.storage
        if self.link_down_reset is not None:
            self._link_resets = CSRStatus(32, description="PHY resets issued because the link stayed down.")
            self.comb += self._link_resets.status.eq(self.link_down_reset.count)
            reset = reset | self.link_down_reset.reset
        self.comb += self.reset.eq(reset)
        self.specials += [
            MultiReg(self.link_up, self._status.status[0]),
            MultiReg(self.datapath.aligner.shift, self._status.status[8:10]),
        ]

    def do_finalize(self):
        self.specials += Instance("GTPE2_CHANNEL", **self.gtp_params)
