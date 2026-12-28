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

from litex.soc.interconnect.csr     import *
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.clock import *
from litex.soc.cores.icap  import ICAP
from litex.soc.cores.led   import LedChaser

from litepcie.phy.s7pciephy import S7PCIEPHY

from liteeth.phy.a7_gtp       import QPLLSettings, QPLL
from liteeth.phy.a7_1000basex import A7_1000BASEX

from litex_wr_nic.gateware.qpll import SharedQPLL
from litex_wr_nic.gateware.a7_2500basex import A7_2500BASEX32
from litex_wr_nic.gateware.a7_5gbaser import A7_5GBASER
from litex_wr_nic.acorn_baseboard import (ACORN_BASEBOARDS, ACORN_BASEBOARD_DEFAULT,
    ACORN_STANDARD_RJ45_ERROR, acorn_baseboard, acorn_platform, pcie_gtp_loc_commands)
from litex_wr_nic.eth_ports import (SFP_PHYS, SFP_PHY_DEFAULT, parse_eth_ports, check_sfp_phy,
    sfp_index, add_eth_port_arguments)
from litex_wr_nic.gateware.soc  import LiteXWRNICSoC
from litex_wr_nic.gateware.eth_traffic import (add_traffic_tester, add_traffic_tester_argument,
    check_traffic_tester)
from litex_wr_nic.gateware.fpga_reload import FPGAReload

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, with_eth=False, eth_refclk_freq=156.25e6):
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
            eth_pll.create_clkout(self.cd_refclk_eth, eth_refclk_freq, margin=0)

# BaseSoC ------------------------------------------------------------------------------------------

ACORN_SFP_PHYS = {
    "1000basex" : A7_1000BASEX,
    "2500basex" : A7_2500BASEX32,
    "5gbaser"   : A7_5GBASER,
}

# Ethernet QPLL reference (from the 200 MHz clock, fabric PLL) per line standard: 5GBASE-R's
# 2.578125 GHz VCO is not an integer multiple of 156.25 MHz.
ACORN_SFP_REFCLKS = {
    "1000basex" : 156.25e6,
    "2500basex" : 156.25e6,
    "5gbaser"   : 171.875e6,
}

# Flash offset of the operational image (NEXT_CONFIG_ADDR of the platform's fallback image).
OPERATIONAL_OFFSET = 0x00400000

# USR_ACCESS of the images with SPI flash access ("LXFL"): tools/acorn_flash.py refuses the others,
# which would leave the board without a way to update its flash over PCIe.
FLASH_ACCESS_ID = 0x4c58464c

def set_flash_image_options(platform):
    """Mark the bitstreams, and set the configuration watchdog of the multiboot pair to 2 s: the
    platform's 0.5 s is about the load time of a 4 MB image (x4, 16 MHz)."""
    toolchain = platform.toolchain
    toolchain.bitstream_commands.append(
        f"set_property BITSTREAM.CONFIG.USR_ACCESS 0x{FLASH_ACCESS_ID:08x} [current_design]")
    timer = [c for c in toolchain.additional_commands if "BITSTREAM.CONFIG.TIMER_CFG" in c]
    assert len(timer) == 1
    toolchain.additional_commands[toolchain.additional_commands.index(timer[0])] = (
        "set_property BITSTREAM.CONFIG.TIMER_CFG 0x0007ef40 [current_design]")

class BaseSoC(LiteXWRNICSoC):
    # No White Rabbit here: the SPI flash access takes CSR locations LiteXWRNICSoC reserves for it (all
    # 32 are reserved or used otherwise); the other CSRs keep their addresses.
    csr_map = {k: v for k, v in LiteXWRNICSoC.csr_map.items() if v not in range(20, 24)}
    csr_map.update(spiflash_phy=20, spiflash=21, icap=22, reload=23)

    def __init__(self, sys_clk_freq=125e6, with_led_chaser=True, eth_rx_slots=16, eth_tx_slots=16,
        with_rx_header=True, with_events=True, pcie_msi="msi",
        baseboard=ACORN_BASEBOARD_DEFAULT, eth_ports=None, sfp_phy=SFP_PHY_DEFAULT,
        with_traffic_tester=False, with_spi_flash=False, **kwargs):
        bb = acorn_baseboard(baseboard)
        if eth_ports is not None and "rj45" in str(eth_ports).lower() and baseboard == "standard":
            raise ValueError(ACORN_STANDARD_RJ45_ERROR)
        eth_ports = parse_eth_ports(bb["eth_ports"] if eth_ports is None else eth_ports,
            bb["eth_ports"], board=bb["name"])
        check_sfp_phy(sfp_phy, list(ACORN_SFP_PHYS), board="the Acorn")
        ethphy_cls      = ACORN_SFP_PHYS[sfp_phy]
        if with_traffic_tester:
            check_traffic_tester(ethphy_cls)
        eth_refclk_freq = ACORN_SFP_REFCLKS[sfp_phy]

        # Platform ---------------------------------------------------------------------------------
        platform = acorn_platform(baseboard, variant="cle-215+")

        # Clocking ---------------------------------------------------------------------------------

        self.crg = CRG(platform, sys_clk_freq, with_eth=True, eth_refclk_freq=eth_refclk_freq)

        # Shared QPLL: one Ethernet PLL for all SFP cages (one line rate, --sfp-phy).
        self.qpll = SharedQPLL(platform,
            with_pcie           = True,
            with_eth            = True,
            eth_refclk_freq     = eth_refclk_freq,
            eth_refclk_from_pll = True,
            eth_linerate        = ethphy_cls.linerate,
        )
        self.qpll.enable_pll_refclk()

        # SoCMini ----------------------------------------------------------------------------------

        ports = "+".join(p.upper() for p in eth_ports)
        ports += "" if sfp_phy == SFP_PHY_DEFAULT else " " + SFP_PHYS[sfp_phy][1].split(",")[0]
        SoCMini.__init__(self, platform, sys_clk_freq,
            ident         = f"LitePCIe/LiteEth NIC with {bb['name']} ({ports})",
            ident_version = True,
        )

        # JTAGBone ---------------------------------------------------------------------------------

        self.add_jtagbone()
        platform.add_period_constraint(self.jtagbone_phy.cd_jtag.clk, 1e9/20e6)
        platform.add_false_path_constraints(self.jtagbone_phy.cd_jtag.clk, self.crg.cd_sys.clk)

        # PCIe -------------------------------------------------------------------------------------

        # MSI-X: one vector per port and direction (a single MSI has only one). The hard IP gives the
        # PBA/table at fixed offsets in BAR0: CSR locations 3 and 4 (checked by add_pcie).
        if pcie_msi == "msi-x":
            self.csr.locs.update(pcie_msi=3, pcie_msi_table=4, leds=9, clk_measurement=13)
        self.pcie_phy = S7PCIEPHY(platform, platform.request("pcie_x1"),
            data_width = 64,
            bar0_size  = 0x20000,
            msi_type   = pcie_msi,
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
        platform.toolchain.pre_placement_commands.extend(pcie_gtp_loc_commands(baseboard))

        # SPI Flash --------------------------------------------------------------------------------

        # Flash updates over PCIe (tools/acorn_flash.py): LiteSPI master CSRs only (BAR0 maps the
        # CSRs), clock through STARTUPE2, then a reload from the flash through ICAPE2.
        if with_spi_flash:
            from litespi import LiteSPI
            from litespi.phy.generic import LiteSPIPHY
            from litespi.modules import S25FL256S
            from litespi.opcodes import SpiNorFlashOpCodes as Codes
            spiflash_pads      = platform.request("flash")
            spiflash_pads.cs_n = platform.request("flash_cs_n")
            # divisor 20: 6.25 MHz SCK, far from the sampling limit (STARTUPE2 + board delays); the
            # CSR accesses over PCIe take as long as the transfers.
            self.spiflash_phy = LiteSPIPHY(spiflash_pads, S25FL256S(Codes.READ_1_1_1),
                device=platform.device, default_divisor=20, rate="1:1")
            self.spiflash = LiteSPI(self.spiflash_phy, with_mmap=False, with_master=True)

            # IPROG restarts from WBSTAR: 0 in an image without NEXT_CONFIG_ADDR (plain,
            # operational), the operational image in a fallback one. The ICAP CSRs give the boot
            # status (BOOTSTS) and the device's IDCODE.
            self.icap = ICAP()
            self.icap.add_reload()
            self.icap.add_timing_constraints(platform, sys_clk_freq, self.crg.cd_sys.clk)
            self.reload = FPGAReload(sys_clk_freq)
            self.comb += self.icap.reload.eq(self.reload.active)
            set_flash_image_options(platform)

        # Ethernet ---------------------------------------------------------------------------------

        # SFP polarity: on the Mini, RX inverted on the Acorn, TX inverted on the Acorn and on the
        # baseboard. On the Standard (untested) the TX pair is swapped on the baseboard and the
        # Acorn's polarity on that lane is not documented: same default, CSR-adjustable. At 5GBASE-R
        # the CSR is also there on the Mini, for the GTP loopbacks (RX polarity = TX polarity, see
        # A7_5GBASER).
        tx_polarity, rx_polarity = 0, 1
        with_polarity_csr = (baseboard == "standard") or (sfp_phy == "5gbaser")
        if with_polarity_csr:
            self.sfp_polarity = CSRStorage(fields=[
                CSRField("tx", reset=tx_polarity, description="SFP GTP TX polarity inversion."),
                CSRField("rx", reset=rx_polarity, description="SFP GTP RX polarity inversion."),
            ], description="SFP polarity (all SFP ports; Standard baseboard: not verified on hardware).")
        self.ethphys = []
        for n, port in enumerate(eth_ports):
            phy_kwargs = dict(
                qpll_channel = self.qpll.get_channel("eth"),
                data_pads    = self.platform.request("sfp", sfp_index(port)),
                sys_clk_freq = sys_clk_freq,
                rx_polarity  = rx_polarity,
                tx_polarity  = tx_polarity,
            )
            if sfp_phy == "5gbaser":
                # No link-down reset: the PCS watchdog restarts the RX side (see A7_5GBASER).
                phy_kwargs["refclk_freq"] = eth_refclk_freq
            else:
                # Reset the PHY when the link stays down 2 s: after the link partner power-cycled, a
                # link stayed down until a PHY reset (autonegotiation restarts did not recover it).
                phy_kwargs["link_down_reset_time"] = 2.0
            # 2500BASE-X/5GBASE-R: TX clocks from the first SFP's PHY (clock region budget, see
            # A7_2500BASEX32/A7_5GBASER).
            if n and sfp_phy in ["2500basex", "5gbaser"]:
                phy_kwargs["tx_clocking"] = self.ethphys[0]
            # Assigned to self.ethphyN directly: Migen names the PHY's signals after it.
            if n == 0:
                self.ethphy0 = ethphy_cls(**phy_kwargs)
            else:
                self.ethphy1 = ethphy_cls(**phy_kwargs)
            ethphy = getattr(self, f"ethphy{n}")
            if with_polarity_csr:
                if hasattr(ethphy, "gtp_params"):
                    ethphy.gtp_params.update(
                        i_TXPOLARITY = self.sfp_polarity.fields.tx,
                        i_RXPOLARITY = self.sfp_polarity.fields.rx,
                    )
                else:
                    # 5GBASE-R: GTP polarity ports driven by the PMA's polarity signals.
                    self.comb += [
                        ethphy.pma.tx_polarity.eq(self.sfp_polarity.fields.tx),
                        ethphy.pma.rx_polarity.eq(self.sfp_polarity.fields.rx),
                    ]
            if with_traffic_tester:
                add_traffic_tester(ethphy) # ethphyN_traffic_*.
            self.ethphys.append(ethphy)
            self.platform.add_period_constraint(ethphy.txoutclk, 1e9/ethphy.txoutclk_freq)
            self.platform.add_period_constraint(ethphy.rxoutclk, 1e9/ethphy.rxoutclk_freq)
            platform.add_false_path_constraints(ethphy.txoutclk, ethphy.rxoutclk, self.crg.cd_sys.clk)

        # PCIe NIC ---------------------------------------------------------------------------------

        self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=self.ethphys, driver="litex_nic",
            eth_nrxslots   = eth_rx_slots,
            eth_ntxslots   = eth_tx_slots,
            with_rx_header = with_rx_header,
            with_events    = with_rx_header and with_events,
            msi_type       = pcie_msi,
            # The reads take 2 us, 8 us with traffic: 4 requests of 512 bytes would limit the TX to 1.7 Gb/s.
            max_pending_requests = 8)

        # Leds -------------------------------------------------------------------------------------

        if with_led_chaser:
            self.leds = LedChaser(
                pads         = platform.request("user_led", 0),
                sys_clk_freq = sys_clk_freq)
        for n, ethphy in enumerate(self.ethphys[:2]):
            self.comb += platform.request("user_led", 2 + n).eq(~ethphy.link_up) # Inverted.

        # Link Status (JTAGBone-readable, for host-less bench checks) ------------------------------

        link_up = "block lock, no high BER" if sfp_phy == "5gbaser" else "autonegotiation complete"
        self.eth_link_status = CSRStatus(fields=[
            CSRField(port, description=f"{port.upper()} PCS link up ({link_up}).")
            for port in eth_ports])
        self.specials += MultiReg(Cat(*[ethphy.link_up for ethphy in self.ethphys]),
            self.eth_link_status.status)

        # PHY Clocking/Init Status (JTAGBone/PCIe-readable): shows whether the Ethernet reference
        # PLL, the shared QPLL and each PHY's GTP init sequences completed (a link that stays down
        # with these low needs more than a PHY reset).
        fields = [
            CSRField("eth_pll_locked",
                description=f"{eth_refclk_freq/1e6:g} MHz Ethernet reference PLL locked."),
            CSRField("qpll_lock",      description="Shared QPLL (Ethernet channel) locked."),
        ]
        for n, port in enumerate(eth_ports):
            fields += [
                CSRField(f"phy{n}_tx_done", description=f"{port.upper()} GTP TX init sequence done."),
                CSRField(f"phy{n}_rx_done", description=f"{port.upper()} GTP RX init sequence done."),
            ]
        self.eth_phy_status = CSRStatus(fields=fields)
        self.specials += MultiReg(Cat(
            self.crg.eth_pll.locked,
            self.qpll.get_channel("eth").lock,
            *[Cat(ethphy.tx_init.done, ethphy.rx_init.done) for ethphy in self.ethphys],
        ), self.eth_phy_status.status)

def check_multiboot_sizes(*images):
    """The fallback image has to end before the operational one, which has as much room."""
    for image in images:
        if os.path.getsize(image) > OPERATIONAL_OFFSET:
            raise SystemExit(f"Error: {image} is larger than {OPERATIONAL_OFFSET} bytes, nothing written "
                "(fewer slots or ports give a smaller image).")

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="LiteX-LiteEth-NIC on SQRL Acorn with a LiteX Acorn Baseboard (Mini or Standard).")

    # Build/Load/Flash Arguments.
    # ---------------------------
    parser.add_argument("--build", action="store_true", help="Build bitstream.")
    parser.add_argument("--load",  action="store_true", help="Load bitstream.")
    parser.add_argument("--flash", action="store_true", help="Flash bitstream.")

    parser.add_argument("--output-dir", default=None, help="Build directory.")
    parser.add_argument("--eth-rx-slots", default=16, type=int,
        help="RX slots (2 KB each) per Ethernet port, 1 to 32 (default: 16; 4 dropped frames at ~650 Mb/s, measured at 1000BASE-X).")
    parser.add_argument("--eth-tx-slots", default=16, type=int,
        help="TX slots (2 KB each) per Ethernet port, 1 to 32 (default: 16; the 4 of before were often all in use).")
    parser.add_argument("--no-rx-header", action="store_true",
        help="Do not write the frame length before the RX frames in the host buffers, also disables the events.")
    parser.add_argument("--no-events", action="store_true",
        help="Without the interrupts on request and the TX status in the host memory (LiteEthMACEvents).")
    parser.add_argument("--pcie-msi", default="msi", choices=["msi", "msi-x"],
        help="Interrupts: msi (default, one vector for all the ports) or msi-x (one per port and direction, not verified on hardware).")
    parser.add_argument("--baseboard", default=ACORN_BASEBOARD_DEFAULT, choices=list(ACORN_BASEBOARDS),
        help="LiteX Acorn Baseboard: mini (default) or standard (not verified on hardware yet).")
    add_eth_port_arguments(parser,
        ports_help    = "sfp0, sfp1 (Mini, default sfp0,sfp1) or sfp0 (Standard, default)",
        default_ports = None,
        sfp_phys      = list(ACORN_SFP_PHYS))
    add_traffic_tester_argument(parser)
    parser.add_argument("--with-spi-flash", action="store_true",
        help="SPI flash master and FPGA reload CSRs, for flash updates over PCIe (tools/acorn_flash.py); --flash then writes the fallback and operational images.")
    args = parser.parse_args()

    # Build SoC.
    # ----------
    try:
        soc = BaseSoC(eth_rx_slots=args.eth_rx_slots, eth_tx_slots=args.eth_tx_slots,
            with_rx_header=not args.no_rx_header, with_events=not args.no_events,
            pcie_msi=args.pcie_msi,
            baseboard=args.baseboard, eth_ports=args.eth_ports, sfp_phy=args.sfp_phy,
            with_traffic_tester=args.with_traffic_tester, with_spi_flash=args.with_spi_flash)
    except ValueError as e:
        parser.error(str(e))
    builder = Builder(soc, csr_csv=(os.path.join(args.output_dir, "csr.csv")
        if args.output_dir else "test/csr.csv"), **(
        {} if args.output_dir is None else {"output_dir": args.output_dir}))
    # 5GBASE-R: little margin on the MAC's 64-bit CRC paths (sys and the 161 MHz PHY clocks):
    # timing-driven place/route directives (as spec_a7_wr_nic.py).
    build_kwargs = {}
    if args.sfp_phy == "5gbaser":
        build_kwargs = dict(
            vivado_place_directive               = "ExtraTimingOpt",
            vivado_post_place_phys_opt_directive = "AggressiveExplore",
            vivado_route_directive               = "Explore",
            vivado_post_route_phys_opt_directive = "Explore",
        )
    builder.build(run=args.build, **build_kwargs)

    # Load FPGA.
    # ----------
    if args.load:
        prog = soc.platform.create_programmer()
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

    # Flash FPGA.
    # -----------
    if args.flash:
        prog  = soc.platform.create_programmer()
        image = builder.get_bitstream_filename(mode="flash")
        if args.with_spi_flash:
            # Multiboot: the fallback image at 0 jumps to the operational one, the only one that
            # tools/acorn_flash.py then updates over PCIe.
            operational = image.replace(".bin", "_operational.bin")
            fallback    = image.replace(".bin", "_fallback.bin")
            check_multiboot_sizes(operational, fallback)
            prog.flash(OPERATIONAL_OFFSET, operational)
            prog.flash(0x00000000,         fallback)
        else:
            prog.flash(0, image)

if __name__ == "__main__":
    main()
