#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""BaseX32Datapath (2500BASE-X, four code-groups per clock) in simulation: TX code-groups looped back
to RX at each code-group offset (transceivers align to 10-bit boundaries only), autonegotiation with
itself, then frames."""

import pytest

from migen import *

from litex.gen.sim import run_simulation

from litex_wr_nic.gateware.basex32 import BaseX32Datapath


class _Loopback(Module):
    def __init__(self, offset):
        self.clock_domains.cd_sys    = ClockDomain()
        self.clock_domains.cd_eth_tx = ClockDomain()
        self.clock_domains.cd_eth_rx = ClockDomain()
        # Short autonegotiation timers for simulation (in eth_tx cycles at 78.125 MHz).
        t = 1/78.125e6
        self.submodules.phy = phy = BaseX32Datapath(pcs_kwargs=dict(check_period=2000*t,
            breaklink_time=100*t, more_ack_time=100*t, sgmii_ack_time=100*t))
        # Loopback with `offset` code-groups of delay (TX words are 40 bits, LSB first in time).
        history = Signal(80)
        self.sync.eth_tx += history.eq(Cat(history[40:], phy.tx_data))
        self.comb += phy.rx_data.eq(history[40 - 10*offset:80 - 10*offset])


def _frame(n):
    return [0x55]*7 + [0xd5] + [(i*7 + n) & 0xff for i in range(60 + n)]


@pytest.mark.parametrize("offset", [0, 1, 2, 3])
def test_loopback_links_up_and_carries_frames(offset):
    dut = _Loopback(offset)
    phy = dut.phy
    frames   = [_frame(n) for n in range(4)]
    received = []

    def tx():
        for _ in range(4000):
            if (yield phy.link_up):
                break
            yield
        else:
            raise AssertionError("no link")
        for frame in frames:
            words = [frame[i:i + 4] for i in range(0, len(frame), 4)]
            for n, word in enumerate(words):
                yield phy.sink.valid.eq(1)
                yield phy.sink.data.eq(sum(b << 8*i for i, b in enumerate(word)))
                yield phy.sink.last.eq(n == len(words) - 1)
                yield phy.sink.be.eq((1 << len(word)) - 1)
                yield
                while not (yield phy.sink.ready):
                    yield
            yield phy.sink.valid.eq(0)
            for _ in range(8):
                yield

    def rx():
        current = []
        yield phy.source.ready.eq(1)
        for _ in range(8000):
            if (yield phy.source.valid):
                data = (yield phy.source.data)
                be   = (yield phy.source.be)
                current += [(data >> 8*i) & 0xff for i in range(4) if be & (1 << i)]
                if (yield phy.source.last):
                    received.append(current)
                    current = []
                    if len(received) == len(frames):
                        return
            yield

    run_simulation(dut, {"eth_tx": [tx()], "eth_rx": [rx()]},
        clocks={"sys": 10, "eth_tx": 10, "eth_rx": 10})
    assert received == frames


class _QPLLChannel:
    def __init__(self):
        self.index  = 0
        self.clk    = Signal()
        self.refclk = Signal()
        self.reset  = Signal()
        self.lock   = Signal()


class _Pads:
    def __init__(self):
        for name in ["txp", "txn", "rxp", "rxn"]:
            setattr(self, name, Signal())


def test_a7_2500basex32_uses_the_gtp_4_byte_interface():
    from litex_wr_nic.gateware.a7_2500basex import A7_2500BASEX32
    phy = A7_2500BASEX32(_QPLLChannel(), _Pads(), sys_clk_freq=125e6, link_down_reset_time=2.0)
    p = phy.gtp_params
    assert p["p_RX_DATA_WIDTH"] == 40 and p["p_TX_DATA_WIDTH"] == 40
    assert len(p["o_RXDATA"]) == 32 and len(p["i_TXDATA"]) == 32
    assert len(p["o_RXCHARISK"]) == 4 and len(p["i_TXCHARDISPMODE"]) == 4
    # USRCLK at line rate/20, USRCLK2 (eth_tx/eth_rx, the PCS clock) at half that.
    assert (phy.cd_eth_tx.name, phy.cd_eth_rx.name) == ("eth_tx", "eth_rx")
    assert p["i_TXUSRCLK2"].cd == "eth_tx" and p["i_TXUSRCLK"].cd == "eth_tx_half"
    assert p["i_RXUSRCLK2"].cd == "eth_rx" and p["i_RXUSRCLK"].cd == "eth_rx_half"
    assert phy.txoutclk_freq == 156.25e6 and phy.tx_clk_freq == 78.125e6
    freqs = sorted(c.freq for c in phy.tx_cm.clkouts.values())
    assert freqs == [78.125e6, 156.25e6]


def test_a7_2500basex32_can_share_tx_clocking():
    from litex_wr_nic.gateware.a7_2500basex import A7_2500BASEX32
    qpll = _QPLLChannel()
    phy0 = A7_2500BASEX32(qpll, _Pads(), sys_clk_freq=125e6)
    phy1 = A7_2500BASEX32(qpll, _Pads(), sys_clk_freq=125e6, tx_clocking=phy0)
    assert phy1.cd_eth_tx.clk is phy0.cd_eth_tx.clk
    assert phy1.cd_eth_tx_half.clk is phy0.cd_eth_tx_half.clk
    assert phy1.cd_eth_rx.clk is not phy0.cd_eth_rx.clk
    assert phy1.tx_cm is phy0.tx_cm
    assert phy1.gtp_params["i_TXUSERRDY"] is phy0.tx_cm.locked
    assert all(m is not phy0.tx_cm for _, m in phy1.pma._submodules)


@pytest.mark.parametrize("link0, link1, resets", [(0, 0, (1, 1)), (0, 1, (0, 0)), (1, 0, (0, 1)), (1, 1, (0, 0))])
def test_link_down_reset_keeps_the_tx_clocks_of_the_other_phy(link0, link1, resets):
    # The reset of phy0 stops the TX clocks of phy1: not while phy1 has a link.
    from litex_wr_nic.gateware.a7_2500basex import A7_2500BASEX32
    qpll = _QPLLChannel()
    phy0 = A7_2500BASEX32(qpll, _Pads(), sys_clk_freq=1e6, with_csr=False, link_down_reset_time=100e-6)
    phy1 = A7_2500BASEX32(qpll, _Pads(), sys_clk_freq=1e6, with_csr=False, link_down_reset_time=100e-6,
        tx_clocking=phy0)
    dut = Module()
    dut.submodules.reset0 = phy0.link_down_reset
    dut.submodules.reset1 = phy1.link_down_reset
    dut.comb += [
        phy0.link_up.eq(link0), phy1.link_up.eq(link1),
        *[s for s in phy0._fragment.comb if getattr(s, "l", None) is phy0.tx_clocks_in_use],
    ]
    counts = []
    def check():
        yield from [None]*150
        counts.extend([(yield phy0.link_down_reset.count), (yield phy1.link_down_reset.count)])
    run_simulation(dut, check())
    assert tuple(counts) == resets
