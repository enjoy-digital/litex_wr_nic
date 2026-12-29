#!/usr/bin/env python3
#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""Link state register of the NIC ports: same meaning whatever the PHY."""

from types import SimpleNamespace

import pytest

from migen import *

from litex.gen import *
from litex.gen.sim import run_simulation

from liteeth.phy.serial.basex.pcs import PCS

from litex_wr_nic.gateware.nic.link import LiteEthLinkStatus, get_link_signals

def read_link(phy, writes):
    """Register after these writes to the signals of the PHY."""
    dut    = LiteEthLinkStatus(*get_link_signals(phy))
    result = {}
    def generator():
        for signal, value in writes:
            yield signal.eq(value)
        for _ in range(8):
            yield
        fields = dut.link_status.fields
        for name in ["up", "full_duplex", "autoneg", "speed"]:
            result[name] = (yield getattr(fields, name))
    dut.finalize()
    run_simulation(dut, generator())
    return result

@pytest.mark.parametrize("status, up, duplex, speed", [
    (0b1101, 1, 1, 1000), (0b1011, 1, 1, 100), (0b1001, 1, 1, 10), # Values read on the Tang's dock.
    (0b0011, 1, 0, 100),  (0b0000, 0, 0, 10),
])
def test_rgmii(status, up, duplex, speed):
    signal = Signal(4)
    phy    = SimpleNamespace(rx=SimpleNamespace(link_monitor=SimpleNamespace(status=signal)))
    assert read_link(phy, [(signal, status)]) == dict(up=up, full_duplex=duplex, autoneg=1, speed=speed)

@pytest.mark.parametrize("sgmii, code, duplex, speed, full_duplex", [
    (0, 0b10, 0, 1000, 1), (1, 0b10, 1, 1000, 1), (1, 0b01, 1, 100, 1), (1, 0b00, 1, 10, 1), (1, 0b01, 0, 100, 0),
])
def test_1000basex_sgmii(sgmii, code, duplex, speed, full_duplex):
    link_up, is_sgmii, sgmii_speed, lp_abi = Signal(), Signal(), Signal(2), Signal(16)
    phy = SimpleNamespace(link_up=link_up, linerate=1.25e9, pcs=SimpleNamespace(is_sgmii=is_sgmii,
        tx=SimpleNamespace(sgmii_speed=sgmii_speed), lp_abi=SimpleNamespace(o=lp_abi)))
    writes = [(link_up, 1), (is_sgmii, sgmii), (sgmii_speed, code), (lp_abi, duplex << 12)]
    assert read_link(phy, writes) == dict(up=1, full_duplex=full_duplex, autoneg=1, speed=speed)

@pytest.mark.parametrize("bypass", [0, 1])
def test_1000basex_autoneg_bypass(bypass):
    """Link with a partner that doesn't negotiate: 1000 Mb/s full duplex without autonegotiation."""
    link_up, autoneg_bypass = Signal(), Signal()
    phy = SimpleNamespace(link_up=link_up, linerate=1.25e9, pcs=SimpleNamespace(is_sgmii=Signal(),
        tx=SimpleNamespace(sgmii_speed=Signal(2, reset=0b10)), lp_abi=SimpleNamespace(o=Signal(16)),
        autoneg_bypass=autoneg_bypass))
    writes = [(link_up, 1), (autoneg_bypass, bypass)]
    assert read_link(phy, writes) == dict(up=1, full_duplex=1, autoneg=1 - bypass, speed=1000)

def test_pcs_of_liteeth_has_the_signals():
    pcs = PCS(eth_tx_clk_freq=125e6)
    up, speed, _, _ = get_link_signals(SimpleNamespace(link_up=pcs.link_up, linerate=1.25e9, pcs=pcs))
    assert len(up) == 1 and len(speed) == 2

@pytest.mark.parametrize("linerate, speed, autoneg", [(3.125e9, 2500, 1), (5.15625e9, 5000, 0), (10.3125e9, 10000, 0)])
@pytest.mark.parametrize("up", [0, 1])
def test_fixed_speeds(linerate, speed, autoneg, up):
    link_up = Signal()
    phy     = SimpleNamespace(link_up=link_up, linerate=linerate, pcs=None)
    assert read_link(phy, [(link_up, up)]) == dict(up=up, full_duplex=1, autoneg=autoneg, speed=speed)

def test_phy_without_link_state():
    assert get_link_signals(SimpleNamespace(rx=None)) is None

def test_value_taken_when_stable():
    """The bits of a speed change can arrive in different cycles: no other speed is seen."""
    status = Signal(4, reset=0b1101)
    dut    = LiteEthLinkStatus(*get_link_signals(SimpleNamespace(rx=SimpleNamespace(
        link_monitor=SimpleNamespace(status=status)))))
    speeds = []
    def generator():
        for value, cycles in [(0b1101, 10), (0b1001, 1), (0b1011, 10)]: # 1000 -> 100, bit 2 before bit 1.
            yield status.eq(value)
            for _ in range(cycles):
                yield
                speeds.append((yield dut.link_status.fields.speed))
    run_simulation(dut, generator())
    assert speeds[-1] == 100 and 10 not in speeds[8:]
