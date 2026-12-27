#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Shared QPLL: Ethernet QPLL dividers per (reference, line rate)."""

import pytest

from litex_wr_nic.gateware.qpll import SharedQPLL, ETH_QPLL_DIVIDERS, ETH_QPLL_VCO_FREQS


def test_eth_qpll_dividers():
    # Settings of the existing targets (unchanged): WR NICs at 125 MHz, LiteEth NICs at 156.25 MHz.
    assert SharedQPLL.get_eth_dividers(125e6,    1.25e9)  == (4, 5)
    assert SharedQPLL.get_eth_dividers(156.25e6, 1.25e9)  == (4, 4)
    assert SharedQPLL.get_eth_dividers(125e6,    3.125e9) == (5, 5)
    assert SharedQPLL.get_eth_dividers(156.25e6, 3.125e9) == (5, 4)
    # 5GBASE-R: VCO 2.578125 GHz (16.5 x 156.25 MHz), from 171.875 MHz.
    assert SharedQPLL.get_eth_dividers(171.875e6, 5.15625e9) == (3, 5)


def test_eth_qpll_vco():
    for (refclk, linerate), (fbdiv, fbdiv_45) in ETH_QPLL_DIVIDERS.items():
        assert refclk*fbdiv*fbdiv_45 == ETH_QPLL_VCO_FREQS[linerate]
        assert fbdiv in (1, 2, 3, 4, 5) and fbdiv_45 in (4, 5)


@pytest.mark.parametrize("refclk,linerate,match", [
    (156.25e6,  5.15625e9,  "171.875 MHz"),       # VCO would be 1.875 GHz.
    (171.875e6, 1.25e9,     "125 MHz, 156.25 MHz"), # VCO would be 3.4375 GHz.
    (125e6,     10.3125e9,  "none"),
])
def test_eth_qpll_rejects_bad_pairs(refclk, linerate, match):
    with pytest.raises(ValueError, match=match):
        SharedQPLL.get_eth_dividers(refclk, linerate)
