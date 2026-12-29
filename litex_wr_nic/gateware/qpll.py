#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from liteeth.phy.a7_gtp import QPLLSettings, QPLL

# Ethernet QPLL Dividers ---------------------------------------------------------------------------

# VCO frequency per line rate: the GTP TX/RX output divider then gives the line rate (VCO*2/div):
# /4 at 1.25 Gb/s, /2 at 3.125 Gb/s, /1 at 5.15625 Gb/s.
ETH_QPLL_VCO_FREQS = {
    1.25e9    : 2.5e9,
    3.125e9   : 3.125e9,
    5.15625e9 : 2.578125e9,
}

# (Reference, line rate): (fbdiv, fbdiv_45), VCO = reference*fbdiv*fbdiv_45 (refclk_div = 1).
ETH_QPLL_DIVIDERS = {
    (125e6,     1.25e9)    : (4, 5),
    (156.25e6,  1.25e9)    : (4, 4),
    (125e6,     3.125e9)   : (5, 5),
    (156.25e6,  3.125e9)   : (5, 4),
    (171.875e6, 5.15625e9) : (3, 5), # 16.5 x 156.25 MHz: no integer divider from 156.25 MHz.
}

# Shared QPLL --------------------------------------------------------------------------------------

class SharedQPLL(LiteXModule):
    def __init__(self, platform, with_pcie=False, with_eth=False, eth_refclk_freq=125e6, eth_refclk_from_pll=True,
        eth_linerate=1.25e9):
        self.platform = platform
        self.uses_gtgrefclk = False

        # PCIe QPLL Settings.
        qpll_pcie_settings = QPLLSettings(
            refclksel  = 0b001,
            fbdiv      = 5,
            fbdiv_45   = 5,
            refclk_div = 1,
        )

        # Ethernet QPLL Settings.
        eth_fbdiv, eth_fbdiv_45 = self.get_eth_dividers(eth_refclk_freq, eth_linerate)
        if eth_refclk_from_pll:
            eth_refclksel = 0b111
            self.uses_gtgrefclk = True
        else:
            # With PCIe enabled, GTREFCLK0 is already used by PCIe and the
            # Ethernet reference is routed on GTREFCLK1.
            eth_refclksel = 0b010 if with_pcie else 0b001
        qpll_eth_settings = QPLLSettings(
            refclksel  = eth_refclksel,
            fbdiv      = eth_fbdiv,
            fbdiv_45   = eth_fbdiv_45,
            refclk_div = 1,
        )

        # QPLL Configs.
        class QPLLConfig:
            def __init__(self, refclk, settings):
                self.refclk   = refclk
                self.settings = settings

        self.configs = configs = {}
        if with_pcie:
            configs["pcie"] = QPLLConfig(
                refclk   = ClockSignal("refclk_pcie"),
                settings = qpll_pcie_settings,
            )
        if with_eth:
            configs["eth"] = QPLLConfig(
                refclk   = ClockSignal("refclk_eth"),
                settings = qpll_eth_settings,
            )

        # Shared QPLL.
        self.qpll        = None
        self.channel_map = {}
        # Single QPLL configuration.
        if len(configs) == 1:
            name, config = next(iter(configs.items()))
            gtrefclk0, gtgrefclk0 = self.get_gt_refclks(config)
            self.qpll = QPLL(
                gtrefclk0     = gtrefclk0,
                gtgrefclk0    = gtgrefclk0,
                qpllsettings0 = config.settings,
                gtrefclk1     = None,
                gtgrefclk1    = None,
                qpllsettings1 = None,
            )
            self.channel_map[name] = 0
         # Dual QPLL configuration.
        elif len(configs) == 2:
            config_items = list(configs.items())
            gtrefclk0, gtgrefclk0 = self.get_gt_refclks(config_items[0][1])
            gtrefclk1, gtgrefclk1 = self.get_gt_refclks(config_items[1][1])
            self.qpll = QPLL(
                gtrefclk0     = gtrefclk0,
                gtgrefclk0    = gtgrefclk0,
                qpllsettings0 = config_items[0][1].settings,
                gtrefclk1     = gtrefclk1,
                gtgrefclk1    = gtgrefclk1,
                qpllsettings1 = config_items[1][1].settings,
            )
            self.channel_map[config_items[0][0]] = 0
            self.channel_map[config_items[1][0]] = 1

    @staticmethod
    def get_eth_dividers(refclk_freq, linerate):
        """(fbdiv, fbdiv_45) of the Ethernet QPLL for a reference and a line rate."""
        dividers = ETH_QPLL_DIVIDERS.get((refclk_freq, linerate), None)
        if dividers is None:
            refclks = [f"{r/1e6:g} MHz" for r, l in ETH_QPLL_DIVIDERS if l == linerate]
            raise ValueError(f"Ethernet QPLL: no divider setting for a {refclk_freq/1e6:g} MHz "
                f"reference at {linerate/1e9:g} Gb/s (references: {', '.join(refclks) or 'none'}).")
        fbdiv, fbdiv_45 = dividers
        assert refclk_freq*fbdiv*fbdiv_45 == ETH_QPLL_VCO_FREQS[linerate]
        return dividers

    def enable_pll_refclk(self):
        if self.uses_gtgrefclk:
            self.platform.add_platform_command("set_property SEVERITY {{Warning}} [get_drc_checks REQP-49]")

    @staticmethod
    def get_gt_refclks(config):
        if config.settings.refclksel == 0b111:
            return None, config.refclk
        else:
            return config.refclk, None

    def get_channel(self, name):
        if name in self.channel_map:
            channel_index = self.channel_map[name]
            return self.qpll.channels[channel_index]
        else:
            raise ValueError(f"Invalid QPLL name: {name}")
