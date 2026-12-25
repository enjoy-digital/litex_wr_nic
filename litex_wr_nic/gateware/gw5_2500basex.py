#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""2500BASE-X on a GW5AST-138 Q1 lane (Tang Mega 138K Pro Dock SFP cages).

The SerDes runs at 3.125 Gb/s in raw 20-bit mode with its 1:2 gearbox, so the fabric sees four
10-bit code-groups per 78.125 MHz cycle (code-group n in bits [10n, 10n + 10) of the quad's data
buses, first in time at n = 0). 8b/10b coding is done in fabric, and LiteEth's 32-bit PCS
(PCS(dw=32)) handles ordered sets and autonegotiation. A 10-bit symbol rate PCS would need 312.5
MHz, beyond the GW5 fabric.

The SerDes word aligner only aligns code-groups to 10-bit boundaries: the code-group position in
the 4-code-group word is arbitrary. LiteEth's 32-bit PCS needs configuration ordered sets
(K28.5 D21.5/D2.2 + config register) at byte 0, so the RX path rotates the word: on a /C/ ordered
set it moves the K28.5 to byte 0, and on an idle whose K28.5 lands at an odd byte it moves it to
byte 0 too (ordered sets start at even code-groups).

The quad's lane (GW5SerDes2500) carries no configuration: it goes in the PCIe SerDes wrapper
(gw5_pcie_serdes.GW5APCIEPHYQ1.add_q1_lane), which takes one configuration for all quads (see
gw5_q1_2500_config).
"""

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect import stream
from litex.soc.interconnect.csr import CSRStorage, CSRStatus, CSRField
from litex.soc.cores.code_8b10b import Encoder, Decoder, K, D

from liteeth.common import eth_phy_description
from liteeth.phy.serial.basex.pcs import PCS
from liteeth.phy.serial.gw5_serdes import gw5_check_lane, gw5_gtr12_quad_params
from liteeth.phy.serial.basex.wrappers.a7_gtp import LinkDownReset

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

# Code-Group Word Aligner --------------------------------------------------------------------------

class CodeGroupAligner(LiteXModule):
    """Rotates 4-code-group words so ordered sets start at byte 0 (see the module description).

    Inputs/outputs: d (4 x 8 bits), k (4 bits), err (4 bits), one word per cycle; one cycle of
    latency. `shift` is the current rotation (code-groups taken from the previous word).
    """
    def __init__(self):
        self.d     = Signal(32)
        self.k     = Signal(4)
        self.err   = Signal(4)
        self.d_o   = Signal(32)
        self.k_o   = Signal(4)
        self.err_o = Signal(4)
        self.shift = Signal(2)

        # # #

        # Window: previous word (code-groups 0-3), then the current one (4-7).
        prev_d   = Signal(32)
        prev_k   = Signal(4)
        prev_err = Signal(4)
        self.sync += [prev_d.eq(self.d), prev_k.eq(self.k), prev_err.eq(self.err)]
        win_d   = [prev_d[8*i:8*(i + 1)] for i in range(4)] + [self.d[8*i:8*(i + 1)] for i in range(4)]
        win_k   = [prev_k[i] for i in range(4)] + [self.k[i] for i in range(4)]
        win_err = [prev_err[i] for i in range(4)] + [self.err[i] for i in range(4)]

        # Output: window code-groups shift..shift+3.
        cases = {}
        for s in range(4):
            cases[s] = [
                self.d_o.eq(Cat(*win_d[s:s + 4])),
                self.k_o.eq(Cat(*win_k[s:s + 4])),
                self.err_o.eq(Cat(*win_err[s:s + 4])),
            ]
        self.sync += Case(self.shift, cases)

        # Rotation: K28.5 of a /C/ ordered set to byte 0; K28.5 of an idle at an odd byte to byte 0.
        for p in range(4):
            comma = win_k[p] & (win_d[p] == K(28, 5)) & ~win_k[p + 1]
            cfg   = comma & ((win_d[p + 1] == D(21, 5)) | (win_d[p + 1] == D( 2, 2)))
            idle  = comma & ((win_d[p + 1] == D( 5, 6)) | (win_d[p + 1] == D(16, 2)))
            odd   = Signal()
            self.comb += odd.eq((p - self.shift)[0])
            self.sync += If((cfg & (self.shift != p)) | (idle & odd), self.shift.eq(p))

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

        # PCS --------------------------------------------------------------------------------------
        pcs_kwargs = {} if pcs_kwargs is None else dict(pcs_kwargs)
        pcs_kwargs.setdefault("eth_tx_clk_freq", self.tx_clk_freq)
        self.pcs = pcs = PCS(dw=32, **pcs_kwargs)
        self.link_up = pcs.link_up

        # Link Down Reset: as GW5_1000BASEX (comma alignment can stay lost after a partner reset).
        self.link_down_reset = None
        if link_down_reset_time is not None:
            assert sys_clk_freq is not None
            self.link_down_reset = LinkDownReset(pcs.link_up, sys_clk_freq, timeout=link_down_reset_time)

        # # #

        # MAC Interface ----------------------------------------------------------------------------
        self.tx_buffer = tx_buffer = ClockDomainsRenamer("eth_tx")(
            stream.Buffer(eth_phy_description(self.dw), pipe_ready=True))
        self.rx_buffer = rx_buffer = ClockDomainsRenamer("eth_rx")(
            stream.Buffer(eth_phy_description(self.dw), pipe_ready=True))
        self.sink   = tx_buffer.sink
        self.source = rx_buffer.source
        self.comb += [
            tx_buffer.source.connect(pcs.sink),
            pcs.source.connect(rx_buffer.sink),
        ]

        # TX: 8b/10b (running disparity across the four code-groups) ------------------------------
        self.encoder = encoder = ClockDomainsRenamer("eth_tx")(Encoder(nwords=4, lsb_first=True))
        tx_data = Signal(40)
        for i in range(4):
            self.comb += [
                encoder.k[i].eq(pcs.tx.char_is_k[i]),
                encoder.d[i].eq(pcs.tx.data[8*i:8*(i + 1)]),
            ]
        self.sync.eth_tx += tx_data.eq(Cat(*encoder.output))

        # RX: 8b/10b decoding, code-group rotation ------------------------------------------------
        rx_data  = Signal(88)
        rx_valid = Signal()
        self.rx_gaps = rx_gaps = Signal(32) # Cycles without RX data (the PCS needs a continuous stream).
        self.sync.eth_rx += If(~rx_valid, rx_gaps.eq(rx_gaps + 1))
        decoders = [ClockDomainsRenamer("eth_rx")(Decoder(lsb_first=True)) for _ in range(4)]
        self.submodules += decoders
        self.aligner = aligner = ClockDomainsRenamer("eth_rx")(CodeGroupAligner())
        for i, decoder in enumerate(decoders):
            self.comb += [
                decoder.input.eq(rx_data[10*i:10*(i + 1)]),
                aligner.d[8*i:8*(i + 1)].eq(decoder.d),
                aligner.k[i].eq(decoder.k),
                aligner.err[i].eq(decoder.invalid),
            ]
        self.comb += [
            pcs.rx.data.eq(aligner.d_o),
            pcs.rx.char_is_k.eq(aligner.k_o),
            pcs.rx.table_err.eq(aligner.err_o),
            pcs.rx.disparity_err.eq(0),
        ]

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
            serdes.tx_data.eq(tx_data),
            rx_data.eq(serdes.rx_data),
            rx_valid.eq(serdes.rx_valid),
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
