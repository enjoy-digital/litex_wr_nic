#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""GW5_2500BASEX datapath in simulation: TX code-groups looped back to RX at each code-group offset
(the SerDes aligns to 10-bit boundaries only), autonegotiation with itself, then frames."""

import pytest

from migen import *

from litex.gen.sim import run_simulation

from litex_boards.platforms import sipeed_tang_mega_138k_pro

from litex_wr_nic.gateware.gw5_2500basex import GW5_2500BASEX


class _Loopback(Module):
    def __init__(self, offset):
        platform = sipeed_tang_mega_138k_pro.Platform()
        self.clock_domains.cd_sys = ClockDomain()
        # Short autonegotiation timers for simulation (in eth_tx cycles at 78.125 MHz).
        t = 1/78.125e6
        self.submodules.phy = phy = GW5_2500BASEX(platform, lane=0, with_csr=False,
            pcs_kwargs=dict(check_period=2000*t, breaklink_time=100*t, more_ack_time=100*t,
                sgmii_ack_time=100*t))
        # No quad and no reset synchronizers in simulation: drive the SerDes signals directly.
        serdes = phy.serdes
        serdes._fragment.specials.clear()
        phy._fragment.specials = {s for s in phy._fragment.specials
            if type(s).__name__ != "AsyncResetSynchronizer"}
        # Loopback with `offset` code-groups of delay (TX words are 40 bits, LSB first in time).
        history = Signal(80)
        self.sync.eth_tx += history.eq(Cat(history[40:], serdes.tx_data))
        self.comb += [
            serdes.rx_data.eq(history[40 - 10*offset:80 - 10*offset]),
            serdes.rx_valid.eq(1),
            serdes.pll_lock.eq(1),
            serdes.cdr_lock.eq(1),
        ]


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
