#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import argparse
import os
import subprocess
import sys

from migen import *

from litex.gen import *

from litex.build.io             import DifferentialInput
from litex.build.openfpgaloader import OpenFPGALoader

from spec_a7_platform import *

from litex.soc.interconnect.csr     import *
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.clock import *
from litex.soc.cores.led   import LedChaser

from litepcie.software      import generate_litepcie_software_headers
from litepcie.phy.s7pciephy import S7PCIEPHY

from liteeth.phy.a7_gtp       import QPLLSettings, QPLL
from liteeth.phy.a7_1000basex import A7_1000BASEX

from litepcie.software import generate_litepcie_software

from litex_wr_nic.gateware.qpll import SharedQPLL
from litex_wr_nic.eth_ports import (SFP_PHY_DEFAULT, parse_eth_ports, check_sfp_phy, sfp_index,
    add_eth_port_arguments)
from litex_wr_nic.gateware.soc  import LiteXWRNICSoC

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, with_eth=False):
        self.rst            = Signal()
        self.cd_sys         = ClockDomain()
        self.cd_refclk_pcie = ClockDomain()
        self.cd_refclk_eth  = ClockDomain()

        # # #

        # Clk/Rst.
        clk125m_oe = platform.request("clk125m_oe")
        clk125m    = platform.request("clk125m")
        self.comb += clk125m_oe.eq(1)

        # PLL.
        self. pll = pll = S7PLL(speedgrade=-2)
        self.comb += pll.reset.eq(self.rst)
        pll.register_clkin(clk125m, 125e6)
        pll.create_clkout(self.cd_sys, sys_clk_freq, margin=0)
        platform.add_false_path_constraints(self.cd_sys.clk, pll.clkin)

        # Eth PLL.
        if with_eth:
            pll.create_clkout(self.cd_refclk_eth, 156.25e6, margin=0)

# BaseSoC ------------------------------------------------------------------------------------------

SPEC_A7_ETH_PORTS = ["sfp0", "sfp1"]
SPEC_A7_SFP_PHYS  = ["1000basex"]

class BaseSoC(LiteXWRNICSoC):
    def __init__(self, sys_clk_freq=125e6, with_led_chaser=True, eth_ports="sfp0",
        sfp_phy=SFP_PHY_DEFAULT, **kwargs):
        eth_ports = parse_eth_ports(eth_ports, SPEC_A7_ETH_PORTS, board="the SPEC-A7")
        check_sfp_phy(sfp_phy, SPEC_A7_SFP_PHYS, board="the SPEC-A7")
        if len(eth_ports) > 1:
            raise ValueError("--eth-ports: one SFP port at a time on the SPEC-A7 (sfp0 or sfp1).")
        sfp = sfp_index(eth_ports[0])
        # Platform ---------------------------------------------------------------------------------
        platform = Platform(variant="xc7a50t")
        platform.name = "spec_a7_liteeth_nic"

        # Clocking ---------------------------------------------------------------------------------

        self.crg = CRG(platform, sys_clk_freq, with_eth=True)

        # Shared QPLL.
        self.qpll = SharedQPLL(platform,
            with_pcie           = True,
            with_eth            = True,
            eth_refclk_freq     = 156.25e6,
            eth_refclk_from_pll = True,
        )
        self.qpll.enable_pll_refclk()

        # SoCMini ----------------------------------------------------------------------------------

        SoCMini.__init__(self, platform, sys_clk_freq, ident="LiteX SoC on SPEC-A7", ident_version=True)

        # JTAGBone ---------------------------------------------------------------------------------

        self.add_jtagbone()
        platform.add_period_constraint(self.jtagbone_phy.cd_jtag.clk, 1e9/20e6)
        platform.add_false_path_constraints(self.jtagbone_phy.cd_jtag.clk, self.crg.cd_sys.clk)

        # PCIe -------------------------------------------------------------------------------------

        self.pcie_phy = S7PCIEPHY(platform, platform.request("pcie_x1"),
            data_width = 64,
            bar0_size  = 0x20000,
            pclk_mux_direct_from_mmcm = True,
        )
        self.add_pcie_pipe_clock_constraints()
        self.pcie_phy.update_config({
            "Base_Class_Menu"          : "Network_controller",
            "Sub_Class_Interface_Menu" : "Ethernet_controller",
            "Class_Code_Base"          : "02",
            "Class_Code_Sub"           : "00",
        })
        self.comb += ClockSignal("refclk_pcie").eq(self.pcie_phy.pcie_refclk)
        self.pcie_phy.use_external_qpll(qpll_channel=self.qpll.get_channel("pcie"))
        platform.toolchain.pre_placement_commands.append("reset_property LOC [get_cells -hierarchical -filter {{NAME=~pcie_s7/*gtp_channel.gtpe2_channel_i}}]")
        platform.toolchain.pre_placement_commands.append("set_property LOC GTPE2_CHANNEL_X0Y0 [get_cells -hierarchical -filter {{NAME=~pcie_s7/*gtp_channel.gtpe2_channel_i}}]")

        # Ethernet ---------------------------------------------------------------------------------

        self.comb += platform.request("sfp_disable", sfp).eq(0)
        self.ethphy0 = A7_1000BASEX(
            qpll_channel = self.qpll.get_channel("eth"),
            data_pads    = self.platform.request("sfp", sfp),
            sys_clk_freq = sys_clk_freq,
            rx_polarity  = 0,
            tx_polarity  = 0,
        )
        self.platform.add_period_constraint(self.ethphy0.txoutclk, 1e9/62.5e6)
        self.platform.add_period_constraint(self.ethphy0.rxoutclk, 1e9/62.5e6)
        platform.add_false_path_constraints(self.ethphy0.txoutclk, self.ethphy0.rxoutclk, self.crg.cd_sys.clk)

        # PCIe NIC ---------------------------------------------------------------------------------

        self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=[self.ethphy0])

        # Leds -------------------------------------------------------------------------------------

        if with_led_chaser:
            self.leds = LedChaser(
                pads         = platform.request("user_led", 0),
                sys_clk_freq = sys_clk_freq)
        self.comb += platform.request("user_led", 2).eq(~self.ethphy0.link_up) # Inverted.

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="LiteX-LiteEth-NIC on SPEC-A7.")

    # Build/Load/Flash Arguments.
    # ---------------------------
    parser.add_argument("--build", action="store_true", help="Build bitstream.")
    parser.add_argument("--load",  action="store_true", help="Load bitstream.")
    parser.add_argument("--flash", action="store_true", help="Flash bitstream.")

    parser.add_argument("--output-dir", default=None, help="Build directory.")
    add_eth_port_arguments(parser,
        ports_help    = "sfp0 (J12) or sfp1, one at a time",
        default_ports = "sfp0",
        sfp_phys      = SPEC_A7_SFP_PHYS)
    parser.add_argument("--skip-software-headers", action="store_true",
        help="Do not overwrite the checked-in PCIe software headers.")
    args = parser.parse_args()

    # Build SoC.
    # ----------
    try:
        soc = BaseSoC(eth_ports=args.eth_ports, sfp_phy=args.sfp_phy)
    except ValueError as e:
        parser.error(str(e))
    builder = Builder(soc, csr_csv=(os.path.join(args.output_dir, "csr.csv")
        if args.output_dir else "test/csr.csv"), **(
        {} if args.output_dir is None else {"output_dir": args.output_dir}))
    builder.build(run=args.build)

    # Generate PCIe C Headers.
    # ------------------------
    if not args.skip_software_headers:
        generate_litepcie_software_headers(soc, "litex_wr_nic/software/kernel")

    # Generate Bitstream.
    # -------------------
    if args.load or args.flash:
        subprocess.run([sys.executable, "litex_wr_nic/gateware/xilinx-bitstream.py",
            builder.get_bitstream_filename(mode="sram"),
            builder.get_bitstream_filename(mode="flash"),
        ], check=True)

    # Load FPGA.
    # ----------
    if args.load:
        prog = soc.platform.create_programmer()
        prog.load_bitstream(builder.get_bitstream_filename(mode="flash"))

    # Flash FPGA.
    # -----------
    if args.flash:
        prog = soc.platform.create_programmer()
        prog.flash(0, builder.get_bitstream_filename(mode="flash"))

if __name__ == "__main__":
    main()
