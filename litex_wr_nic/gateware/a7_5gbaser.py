#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""5GBASE-R on an Artix-7 GTP: LiteEth's A7_GTP_5G_BASER with the handles the NIC targets use and TX
clock sharing between SFP ports.

Reference: 5.15625 Gb/s needs a 2.578125 GHz QPLL VCO (TX/RX output divider /1), 16.5 x 156.25 MHz:
the QPLL takes a 171.875 MHz reference (fbdiv 3, fbdiv_45 5, see SharedQPLL), from a fabric PLL on
the Acorn.

Clocking: per PHY, TXOUTCLK/RXOUTCLK (linerate/16, 322.27 MHz) each feed an MMCM through a BUFG;
each MMCM gives the GTP's xxUSRCLK (322.27 MHz) and xxUSRCLK2 (eth_tx/eth_rx, 161.13 MHz) on BUFGs.
That is 4 clocks per PHY in the GTP's clock region: on the Acorn, two SFP PHYs, the PCIe GTP, sys
and the Ethernet reference exceed its 12 clocks unless the SFP PHYs share TX clocks (tx_clocking).

TX clock sharing (tx_clocking: the first A7_5GBASER on the same QPLL): this PHY drops its TX MMCM
and clocks its GTP TX side and eth_tx domain from the other PHY's (same QPLL, same rate, TX buffer
on). The RX clocks stay per PHY (recovered clocks, no clock correction).

Resets: the PHY reset re-runs both GTP init sequences and resets the QPLL channel. With a shared
QPLL, only the first PHY drives the QPLL reset (the others get a QPLL channel without it), and the
PHYs taking their TX clocks from it also follow its reset: a reset of the first PHY resets all the
SFP ports on the QPLL (the QPLL and the shared TX MMCM restart), a reset of another one only resets
its own port; its eth_tx domain is then not reset (the shared TX MMCM stays locked), only its GTP
TX init sequence restarts. No link-down reset: the PCS watchdog already restarts the RX side when
block lock fails.

MAC (mac_sys_datapath): at 161.13 MHz the MAC's 64-bit CRC checker/inserter do not close timing on
the Artix-7 fabric (eth_rx WNS -1 ns): the NIC runs the MAC's preamble/CRC/padding stages in sys
(64-bit, at least 78.125 MHz for 5 Gb/s), only the CDCs and the packet FIFOs at the PHY clocks.

Media: 10G SFP+ optics with a fixed-rate CDR do not pass 5.15625 Gb/s: use passive DAC cables or
multirate/CDR-less modules (no SFP rate-select control).

Loopback (PHY control CSR): in near-end PMA loopback (2) the TX polarity inversion applies before
the serializer and the RX one after it: with different TX/RX polarities the data comes back
inverted. Block lock (sync headers 01/10) can still be reached while PRBS31 counts errors: set the
RX polarity (pma.rx_polarity) equal to the TX polarity for loopback tests (Acorn Standard:
sfp_polarity CSR), or check PRBS31 between two ports over a cable (Acorn Mini: fixed polarities).
"""

from migen import *
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from liteeth.phy.serial.baser.wrappers.a7_gtp import A7_GTP_5G_BASER

# QPLL Channel Proxy -------------------------------------------------------------------------------

class _QPLLChannelProxy:
    """QPLL channel seen by a PHY that must not drive the shared QPLL reset (private reset)."""
    def __init__(self, channel):
        self.index  = channel.index
        self.clk    = channel.clk
        self.refclk = channel.refclk
        self.lock   = channel.lock
        self.reset  = Signal() # Unconnected.

# A7_5GBASER PHY -----------------------------------------------------------------------------------

class A7_5GBASER(A7_GTP_5G_BASER):
    """5GBASE-R PHY on an Artix-7 GTP (see the module description).

    tx_clocking: another A7_5GBASER on the same QPLL to take the TX clocks and QPLL reset from.
    """
    txoutclk_freq    = A7_GTP_5G_BASER.linerate/16
    rxoutclk_freq    = A7_GTP_5G_BASER.linerate/16
    mac_sys_datapath = True # MAC framing/checking in sys (see the module description).

    def __init__(self, qpll_channel, data_pads, sys_clk_freq,
        refclk_freq = 171.875e6,
        rx_polarity = 0,
        tx_polarity = 0,
        tx_clocking = None,
        with_csr    = True,
        with_prbs   = True,
    ):
        # The MAC datapath runs in sys (mac_sys_datapath): 64 bits per sys cycle carry 5 Gb/s.
        assert sys_clk_freq*self.dw >= self.linerate*64/66
        if tx_clocking is not None:
            qpll_channel = _QPLLChannelProxy(qpll_channel)
        A7_GTP_5G_BASER.__init__(self, qpll_channel, data_pads, sys_clk_freq,
            refclk_freq = refclk_freq,
            with_csr    = False,
            rx_polarity = rx_polarity,
            tx_polarity = tx_polarity,
            with_prbs   = with_prbs,
        )
        pma = self.pma

        # Reset: the PHY reset (CSR) and, with tx_clocking, the other PHY's (shared QPLL/TX MMCM).
        pma_reset  = self.reset
        self.reset = reset = Signal()
        if tx_clocking is not None:
            reset = reset | tx_clocking.reset
        self.comb += pma_reset.eq(reset)

        # Shared TX clocking: drop this PMA's TX MMCM (with its buffers and reset synchronizer) and
        # the BUFG on its TXOUTCLK, clock the GTP's TX side and the TX domains from the other PMA's.
        if tx_clocking is not None:
            tx_pma = tx_clocking.pma
            assert tx_pma.tx_clk_freq == pma.tx_clk_freq
            tx_cm  = pma.tx_cm
            pma._submodules = [(n, m) for n, m in pma._submodules if m is not tx_cm]
            def is_txoutclk_bufg(s):
                return (isinstance(s, Instance) and s.of == "BUFG" and
                    any(getattr(item, "expr", None) is pma.txoutclk for item in s.items))
            pma._fragment.specials = {s for s in pma._fragment.specials if not is_txoutclk_bufg(s)}
            object.__setattr__(pma, "tx_cm", tx_pma.tx_cm)
            # Same clock signals (no alias nets): the clock constraints on this PHY's TX clocks then
            # apply to the other PHY's clocks (this GTP's TXOUTCLK is left unused, unconstrained).
            pma.cd_eth_tx_usr.clk = tx_pma.cd_eth_tx_usr.clk
            pma.cd_eth_tx.clk     = tx_pma.cd_eth_tx.clk
            self.txoutclk         = tx_clocking.txoutclk
            self.specials += AsyncResetSynchronizer(pma.cd_eth_tx, ~tx_pma.tx_cm.locked)
            # The dropped MMCM's lock drives the GTP's TXUSERRDY (and tx_mmcm_locked).
            self.comb += tx_cm.locked.eq(tx_pma.tx_cm.locked)

        # Preserve public handles without registering the PMA's submodules twice.
        for name in ("tx_init", "rx_init", "tx_cm", "rx_cm"):
            object.__setattr__(self, name, getattr(pma, name))

        if with_csr:
            self.add_csr()
