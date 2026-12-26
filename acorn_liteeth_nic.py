#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import argparse
import os

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.build.io             import DifferentialInput
from litex.build.openfpgaloader import OpenFPGALoader

from litex_boards.platforms import sqrl_acorn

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
from litex_wr_nic.gateware.a7_2500basex import A7_2500BASEX32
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
        clk200    = platform.request("clk200")
        clk200_se = Signal()
        self.specials += DifferentialInput(clk200.p, clk200.n, clk200_se)

        # PLL.
        self.pll = pll = S7PLL()
        self.comb += pll.reset.eq(self.rst)
        pll.register_clkin(clk200_se, 200e6)
        pll.create_clkout(self.cd_sys, sys_clk_freq)
        platform.add_false_path_constraints(self.cd_sys.clk, pll.clkin)

        # Eth PLL.
        if with_eth:
            self.eth_pll = eth_pll = S7PLL()
            self.comb += eth_pll.reset.eq(self.rst)
            eth_pll.register_clkin(clk200_se, 200e6)
            eth_pll.create_clkout(self.cd_refclk_eth, 156.25e6, margin=0)

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(LiteXWRNICSoC):
    def __init__(self, sys_clk_freq=125e6, with_led_chaser=True, eth_rx_slots=16, pcie_device_id=None,
        eth_2500=False, **kwargs):
        ethphy_cls = A7_2500BASEX32 if eth_2500 else A7_1000BASEX
        # Platform ---------------------------------------------------------------------------------
        platform = sqrl_acorn.Platform(variant="cle-215+")
        platform.add_extension(sqrl_acorn._litex_acorn_baseboard_mini_io, prepend=True)

        # Clocking ---------------------------------------------------------------------------------

        self.crg = CRG(platform, sys_clk_freq, with_eth=True)

        # Shared QPLL.
        self.qpll = SharedQPLL(platform,
            with_pcie           = True,
            with_eth            = True,
            eth_refclk_freq     = 156.25e6,
            eth_refclk_from_pll = True,
            eth_linerate        = ethphy_cls.linerate,
        )
        self.qpll.enable_pll_refclk()

        # SoCMini ----------------------------------------------------------------------------------

        SoCMini.__init__(self, platform, sys_clk_freq,
            ident         = "LitePCIe/LiteEth NIC with LiteX Acorn Baseboard Mini",
            ident_version = True,
        )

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
        # The Xilinx default ID (10ee:7021) is also claimed by other drivers (e.g. m2sdr), which then
        # bind the NIC and write their own setup into its CSRs: a distinct ID avoids that.
        if pcie_device_id is not None:
            self.pcie_phy.update_config({"Device_ID": f"{pcie_device_id:04X}"})
        self.comb += ClockSignal("refclk_pcie").eq(self.pcie_phy.pcie_refclk)
        self.pcie_phy.use_external_qpll(qpll_channel=self.qpll.get_channel("pcie"))
        platform.toolchain.pre_placement_commands.append("reset_property LOC [get_cells -hierarchical -filter {{NAME=~pcie_s7/*gtp_channel.gtpe2_channel_i}}]")
        platform.toolchain.pre_placement_commands.append("set_property LOC GTPE2_CHANNEL_X0Y7 [get_cells -hierarchical -filter {{NAME=~pcie_s7/*gtp_channel.gtpe2_channel_i}}]")

        # Ethernet 0 -------------------------------------------------------------------------------

        self.ethphy0 = ethphy_cls(
            qpll_channel = self.qpll.get_channel("eth"),
            data_pads    = self.platform.request("sfp", 0),
            sys_clk_freq = sys_clk_freq,
            rx_polarity  = 1,  # Inverted on Acorn.
            tx_polarity  = 0,  # Inverted on Acorn and on baseboard.
            # Reset the PHY when the link stays down 2 s: after the link partner power-cycled, a
            # link stayed down until a PHY reset (autonegotiation restarts did not recover it).
            link_down_reset_time = 2.0,
        )
        self.platform.add_period_constraint(self.ethphy0.txoutclk, 1e9/self.ethphy0.txoutclk_freq)
        self.platform.add_period_constraint(self.ethphy0.rxoutclk, 1e9/self.ethphy0.rxoutclk_freq)
        platform.add_false_path_constraints(self.ethphy0.txoutclk, self.ethphy0.rxoutclk, self.crg.cd_sys.clk)

        # Ethernet 1 -------------------------------------------------------------------------------

        self.ethphy1 = ethphy_cls(
            qpll_channel = self.qpll.get_channel("eth"),
            data_pads    = self.platform.request("sfp", 1),
            sys_clk_freq = sys_clk_freq,
            rx_polarity  = 1,  # Inverted on Acorn.
            tx_polarity  = 0,  # Inverted on Acorn and on baseboard.
            # Reset the PHY when the link stays down 2 s: after the link partner power-cycled, a
            # link stayed down until a PHY reset (autonegotiation restarts did not recover it).
            link_down_reset_time = 2.0,
            # 2500BASE-X: TX clocks from SFP0's PHY (clock region budget, see A7_2500BASEX32).
            **({"tx_clocking": self.ethphy0} if eth_2500 else {}),
        )
        self.platform.add_period_constraint(self.ethphy1.txoutclk, 1e9/self.ethphy1.txoutclk_freq)
        self.platform.add_period_constraint(self.ethphy1.rxoutclk, 1e9/self.ethphy1.rxoutclk_freq)
        platform.add_false_path_constraints(self.ethphy1.txoutclk, self.ethphy1.rxoutclk, self.crg.cd_sys.clk)

        # PCIe NIC ---------------------------------------------------------------------------------

        self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=[self.ethphy0, self.ethphy1],
            eth_nrxslots     = eth_rx_slots)

        # Leds -------------------------------------------------------------------------------------

        if with_led_chaser:
            self.leds = LedChaser(
                pads         = platform.request("user_led", 0),
                sys_clk_freq = sys_clk_freq)
        self.comb += platform.request("user_led", 2).eq(~self.ethphy0.link_up) # Inverted.
        self.comb += platform.request("user_led", 3).eq(~self.ethphy1.link_up) # Inverted.

        # Link Status (JTAGBone-readable, for host-less bench checks) ------------------------------

        self.eth_link_status = CSRStatus(fields=[
            CSRField("sfp0", description="SFP0 1000BASE-X PCS link up (autonegotiation complete)."),
            CSRField("sfp1", description="SFP1 1000BASE-X PCS link up (autonegotiation complete)."),
        ])
        self.specials += MultiReg(Cat(self.ethphy0.link_up, self.ethphy1.link_up),
            self.eth_link_status.status)

        # PHY Clocking/Init Status (JTAGBone/PCIe-readable): shows whether the Ethernet reference
        # PLL, the shared QPLL and each PHY's GTP init sequences completed (a link that stays down
        # with these low needs more than a PHY reset).
        self.eth_phy_status = CSRStatus(fields=[
            CSRField("eth_pll_locked", description="156.25 MHz Ethernet reference PLL locked."),
            CSRField("qpll_lock",      description="Shared QPLL (Ethernet channel) locked."),
            CSRField("phy0_tx_done",   description="SFP0 GTP TX init sequence done."),
            CSRField("phy0_rx_done",   description="SFP0 GTP RX init sequence done."),
            CSRField("phy1_tx_done",   description="SFP1 GTP TX init sequence done."),
            CSRField("phy1_rx_done",   description="SFP1 GTP RX init sequence done."),
        ])
        self.specials += MultiReg(Cat(
            self.crg.eth_pll.locked,
            self.qpll.get_channel("eth").lock,
            self.ethphy0.tx_init.done, self.ethphy0.rx_init.done,
            self.ethphy1.tx_init.done, self.ethphy1.rx_init.done,
        ), self.eth_phy_status.status)

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="LiteX-LiteEth-NIC on Acorn Baseboard Mini.")

    # Build/Load/Flash Arguments.
    # ---------------------------
    parser.add_argument("--build", action="store_true", help="Build bitstream.")
    parser.add_argument("--load",  action="store_true", help="Load bitstream.")
    parser.add_argument("--flash", action="store_true", help="Flash bitstream.")

    parser.add_argument("--output-dir", default=None, help="Build directory.")
    parser.add_argument("--pcie-device-id", default=None, type=lambda v: int(v, 16),
        help="PCI device ID in hex (default: Xilinx 7021; E021 is in the driver's table and not claimed by m2sdr).")
    parser.add_argument("--eth-rx-slots", default=16, type=int,
        help="RX slots (2 KB each) per Ethernet port (default: 16; 4 dropped frames at ~650 Mb/s).")
    parser.add_argument("--eth-2500", action="store_true",
        help="2500BASE-X (3.125 Gb/s) on both SFP ports instead of 1000BASE-X.")
    parser.add_argument("--skip-software-headers", action="store_true",
        help="Do not overwrite the checked-in PCIe software headers.")
    args = parser.parse_args()

    # Build SoC.
    # ----------
    soc = BaseSoC(eth_rx_slots=args.eth_rx_slots, pcie_device_id=args.pcie_device_id,
        eth_2500=args.eth_2500)
    builder = Builder(soc, csr_csv=(os.path.join(args.output_dir, "csr.csv")
        if args.output_dir else "test/csr.csv"), **(
        {} if args.output_dir is None else {"output_dir": args.output_dir}))
    builder.build(run=args.build)

    # Generate PCIe C Headers.
    # ------------------------
    if not args.skip_software_headers:
        generate_litepcie_software_headers(soc, "litex_wr_nic/software/kernel")

    # Load FPGA.
    # ----------
    if args.load:
        prog = soc.platform.create_programmer()
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

    # Flash FPGA.
    # -----------
    if args.flash:
        prog = soc.platform.create_programmer()
        prog.flash(0, builder.get_bitstream_filename(mode="flash"))

if __name__ == "__main__":
    main()
