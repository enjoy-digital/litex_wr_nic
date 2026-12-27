#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""BASE-X datapath with four code-groups per clock (2500BASE-X at 78.125 MHz).

A 10-bit symbol rate PCS runs at 312.5 MHz for 2500BASE-X, too fast for the Artix-7 and GW5 fabrics.
Here the transceiver exchanges four raw 10-bit code-groups per cycle (code-group n in bits
[10n, 10n + 10), first in time at n = 0), 8b/10b coding is done in fabric, and LiteEth's 32-bit
PCS (PCS(dw=32)) handles ordered sets and autonegotiation.

The transceiver's comma alignment only aligns code-groups to 10-bit (or 20-bit) boundaries: the
code-group position in the word is arbitrary. LiteEth's 32-bit PCS needs configuration ordered
sets (K28.5 D21.5/D2.2 + config register) at byte 0, so the RX path rotates the word: on a /C/
ordered set it moves the K28.5 to byte 0, and on an idle whose K28.5 lands at an odd byte it moves
it to byte 0 too (ordered sets start at even code-groups).
"""

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream
from litex.soc.cores.code_8b10b import Encoder, Decoder, K, D

from liteeth.common import eth_phy_description
from liteeth.phy.serial.basex.pcs import PCS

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

# BASE-X 32-bit Datapath ---------------------------------------------------------------------------

class BaseX32Datapath(LiteXModule):
    """MAC stream <-> 32-bit PCS <-> fabric 8b/10b <-> four raw code-groups per cycle.

    Runs in the eth_tx/eth_rx clock domains. tx_data/rx_data: four 10-bit code-groups, first in
    time in the LSBs. rx_valid: the transceiver delivered a word this cycle (the PCS needs a
    continuous stream, rx_gaps counts the cycles without one).
    """
    def __init__(self, pcs_kwargs=None, eth_tx_clk_freq=78.125e6):
        self.tx_data  = Signal(40)
        self.rx_data  = Signal(40)
        self.rx_valid = Signal(reset=1)
        self.rx_gaps  = Signal(32)

        # PCS --------------------------------------------------------------------------------------
        pcs_kwargs = {} if pcs_kwargs is None else dict(pcs_kwargs)
        pcs_kwargs.setdefault("eth_tx_clk_freq", eth_tx_clk_freq)
        self.pcs = pcs = PCS(dw=32, **pcs_kwargs)
        self.link_up = pcs.link_up

        # # #

        # MAC Interface ----------------------------------------------------------------------------
        self.tx_buffer = tx_buffer = ClockDomainsRenamer("eth_tx")(
            stream.Buffer(eth_phy_description(32), pipe_ready=True))
        self.rx_buffer = rx_buffer = ClockDomainsRenamer("eth_rx")(
            stream.Buffer(eth_phy_description(32), pipe_ready=True))
        self.sink   = tx_buffer.sink
        self.source = rx_buffer.source
        self.comb += [
            tx_buffer.source.connect(pcs.sink),
            pcs.source.connect(rx_buffer.sink),
        ]

        # TX: 8b/10b (running disparity across the four code-groups) ------------------------------
        self.encoder = encoder = ClockDomainsRenamer("eth_tx")(Encoder(nwords=4, lsb_first=True))
        for i in range(4):
            self.comb += [
                encoder.k[i].eq(pcs.tx.char_is_k[i]),
                encoder.d[i].eq(pcs.tx.data[8*i:8*(i + 1)]),
            ]
        self.sync.eth_tx += self.tx_data.eq(Cat(*encoder.output))

        # RX: 8b/10b decoding, code-group rotation ------------------------------------------------
        self.sync.eth_rx += If(~self.rx_valid, self.rx_gaps.eq(self.rx_gaps + 1))
        decoders = [ClockDomainsRenamer("eth_rx")(Decoder(lsb_first=True)) for _ in range(4)]
        self.submodules += decoders
        self.aligner = aligner = ClockDomainsRenamer("eth_rx")(CodeGroupAligner())
        for i, decoder in enumerate(decoders):
            self.comb += [
                decoder.input.eq(self.rx_data[10*i:10*(i + 1)]),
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
