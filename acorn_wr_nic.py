#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import argparse
import os

from migen.genlib.cdc import MultiReg

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer


from litex.build.generic_platform import *
from litex.build.io               import DifferentialInput, DifferentialOutput
from litex.build.openfpgaloader   import OpenFPGALoader

from litex.soc.interconnect.csr     import *
from litex.soc.interconnect         import stream
from litex.soc.interconnect         import wishbone

from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *
from litex.soc.integration.common   import get_mem_data
from litex.soc.integration.soc      import SoCRegion

from litex.soc.cores.clock          import S7PLL, S7MMCM
from litex.soc.cores.led            import LedChaser
from litex.soc.cores.spi.spi_master import SPIMaster

from litepcie.phy.s7pciephy import S7PCIEPHY
from litepcie.software      import generate_litepcie_software_headers

from litescope import LiteScopeAnalyzer

from litex_wr_nic.gateware.uart              import UARTShared
from litex_wr_nic.gateware.soc               import LiteXWRNICSoC
from litex_wr_nic.gateware.time              import TimeGenerator
from litex_wr_nic.gateware.qpll              import SharedQPLL
from litex_wr_nic.acorn_baseboard            import (ACORN_BASEBOARDS, ACORN_BASEBOARD_DEFAULT,
    acorn_baseboard, acorn_platform, pcie_gtp_loc_commands)
from litex_wr_nic.gateware.ad5683r.core      import AD5683RDAC
from litex_wr_nic.gateware.ad9516.core       import AD9516PLL, AD9516_MAIN_CONFIG, AD9516_EXT_CONFIG
from litex_wr_nic.gateware.measurement       import MultiClkMeasurement
from litex_wr_nic.gateware.delay.core        import MacroDelay, CoarseDelay, FineDelay
from litex_wr_nic.gateware.pps               import PPSGenerator
from litex_wr_nic.gateware.pps_timestamper   import PPSTimestamper
from litex_wr_nic.gateware.clk10m            import Clk10MGenerator
from litex_wr_nic.gateware.nic.phy           import LiteEthPHYWRGMII
from litex_wr_nic.gateware.wr_clock          import WRMMCMBackend, WRTXPIBackend
from litex_wr_nic.gateware.wr_cpu            import (
    WR_CORE_CPU_TYPES,
    WR_CPU_MEMORY_ORIGIN,
    WR_CPU_MEMORY_SIZE,
    validate_wr_cpu_config,
    wr_cpu_firmware_filename,
)

# CRG ----------------------------------------------------------------------------------------------

class _CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, with_white_rabbit=True):
        self.rst              = Signal()
        self.cd_sys           = ClockDomain()
        self.cd_clk200        = ClockDomain()
        self.cd_refclk_pcie   = ClockDomain()
        self.cd_refclk_eth    = ClockDomain()
        self.cd_clk_125m_gtp  = ClockDomain()
        self.cd_clk_62m5_dmtd = ClockDomain()
        self.cd_clk10m_in     = ClockDomain()
        self.cd_clk62m5_in    = ClockDomain()

        # # #

        # Sys PLL (Free-Running from clk200).
        # ----------------------------------
        clk200 = platform.request("clk200")

        self.pll = pll = S7PLL(speedgrade=-3)
        # The reset-delay chains run on the 200 MHz input clock, independently
        # of the system clock that writes the software reset CSR.
        rst_clk200 = Signal()
        self.specials += MultiReg(self.rst, rst_clk200, odomain="clk200")
        self.comb += pll.reset.eq(rst_clk200)
        pll.register_clkin(clk200, 200e6)
        pll.create_clkout(self.cd_sys, sys_clk_freq, margin=0)
        # PSCLK also clocks the tuning logic; distribute it on a global buffer.
        self.specials += Instance("BUFG", i_I=pll.clkin, o_O=self.cd_clk200.clk)

        # RefClk MMCM (125MHz).
        # ---------------------
        self.refclk_mmcm = S7MMCM(speedgrade=-3, fractional=False)
        self.comb += self.refclk_mmcm.reset.eq(rst_clk200)
        self.refclk_mmcm.register_clkin(ClockSignal("clk200"), 200e6)
        self.refclk_mmcm.create_clkout(self.cd_clk_125m_gtp,  125e6, margin=0)
        self.refclk_mmcm.expose_dps("clk200", with_csr=False)
        self.refclk_mmcm.params.update(p_CLKOUT0_USE_FINE_PS="TRUE")
        self.comb += self.cd_refclk_eth.clk.eq(self.cd_clk_125m_gtp.clk)

        # DMTD MMCM (62.5MHz).
        # --------------------
        self.dmtd_mmcm = S7MMCM(speedgrade=-3, fractional=False)
        self.comb += self.dmtd_mmcm.reset.eq(rst_clk200)
        self.dmtd_mmcm.register_clkin(ClockSignal("clk200"), 200e6)
        self.dmtd_mmcm.create_clkout(self.cd_clk_62m5_dmtd, 62.5e6, margin=0)
        self.dmtd_mmcm.expose_dps("clk200", with_csr=False)
        self.dmtd_mmcm.params.update(p_CLKOUT0_USE_FINE_PS="TRUE")

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(LiteXWRNICSoC):
    csr_map = {name: location for name, location in LiteXWRNICSoC.csr_map.items()
        if name not in ("refclk_dac", "dmtd_dac")}
    csr_map.update({"refclk_mmcm_ps_gen": 21, "dmtd_mmcm_ps_gen": 22})

    def __init__(self, sys_clk_freq=125e6,
        # PCIe Parameters.
        # ----------------
        with_pcie = True,

        # White Rabbit Parameters.
        # ------------------------
        with_white_rabbit          = True,
        white_rabbit_sfp_connector = 0,
        white_rabbit_cpu_firmware  = None,
        white_rabbit_cpu_binary    = None,
        wr_cpu_type               = "urv",
        wr_cpu_variant            = None,
        wr_cpu_memory             = "private",
        with_wr_pll_debug         = False,
        with_pps_in               = False,

        # Main clock actuator.
        wr_refclk_tuning = "mmcm",

        # LiteX Acorn Baseboard: "mini" or "standard" (see litex_wr_nic/acorn_baseboard.py).
        baseboard = ACORN_BASEBOARD_DEFAULT,
    ):
        if wr_refclk_tuning not in ("mmcm", "txpi"):
            raise ValueError(f"Unsupported WR reference clock tuning: {wr_refclk_tuning}")
        # Platform ---------------------------------------------------------------------------------

        bb = acorn_baseboard(baseboard)
        if f"sfp{white_rabbit_sfp_connector}" not in bb["eth_ports"]:
            raise ValueError(f"--sfp: the {bb['name']} has no SFP{white_rabbit_sfp_connector} "
                f"(SFP cages: {', '.join(p.upper() for p in bb['eth_ports'])}).")
        platform = acorn_platform(baseboard)
        platform.add_extension([
            ("pps_out",    0, Pins("H5"), IOStandard("LVCMOS33")),
            ("wr_clk_out", 0, Pins("J5"), IOStandard("LVCMOS33")),
            # PPS input: Acorn P2 pin 3 (AIO2_N), baseboard J4 pin 4.
            ("pps_in",     0, Pins("J2"), IOStandard("LVCMOS33"), Misc("PULLDOWN True")),
            # SPIFlash.
            ("flash", 1,
                Subsignal("cs_n", Pins("T19")),
                Subsignal("mosi", Pins("P22")),
                Subsignal("miso", Pins("R22")),
                Subsignal("wp",   Pins("P21")),
                Subsignal("hold", Pins("R21")),
                IOStandard("LVCMOS33")
            ),
        ])

        # Clocking ---------------------------------------------------------------------------------

        # General / WR.
        self.crg = _CRG(platform,
            sys_clk_freq      = sys_clk_freq,
            with_white_rabbit = with_white_rabbit,
        )

        # Shared QPLL.
        self.qpll = SharedQPLL(platform,
            with_pcie           = True, # Always True even when PCIe is disabled for correct WR Clocking.
            with_eth            = with_white_rabbit,
            eth_refclk_freq     = 125e6,
            eth_refclk_from_pll = True,
        )
        self.qpll.enable_pll_refclk()

        # SoCMini ----------------------------------------------------------------------------------

        SoCMini.__init__(self, platform,
            clk_freq      = sys_clk_freq,
            ident         = f"LiteX-WR-NIC on {bb['short_name']}.",
            ident_version = True,
        )

        if wr_cpu_memory not in ("private", "integrated"):
            raise ValueError(f"Unsupported WR CPU memory mode: {wr_cpu_memory}")
        wr_cpu_variant = validate_wr_cpu_config(
            wr_cpu_type, wr_cpu_variant, wr_cpu_memory)
        if not with_white_rabbit and wr_cpu_memory != "private":
            raise ValueError("External WR CPU memory requires White Rabbit support.")
        if white_rabbit_cpu_firmware is None:
            white_rabbit_cpu_firmware = os.path.join("litex_wr_nic", "firmware",
                wr_cpu_firmware_filename(wr_cpu_type, "bram"))
        if white_rabbit_cpu_binary is None:
            white_rabbit_cpu_binary = os.path.join("litex_wr_nic", "firmware",
                wr_cpu_firmware_filename(wr_cpu_type, "bin"))
        wr_cpu_region = None
        if wr_cpu_memory == "integrated":
            if not os.path.isfile(white_rabbit_cpu_binary):
                raise FileNotFoundError(
                    f"WR CPU binary not found: {white_rabbit_cpu_binary}; build the firmware first.")
            contents = get_mem_data(white_rabbit_cpu_binary,
                data_width=32, endianness="little", mem_size=WR_CPU_MEMORY_SIZE)
            self.add_ram("wr_cpu_mem", WR_CPU_MEMORY_ORIGIN, WR_CPU_MEMORY_SIZE, contents=contents)
            wr_cpu_region = SoCRegion(origin=WR_CPU_MEMORY_ORIGIN, size=WR_CPU_MEMORY_SIZE, mode="rwx")

        if with_wr_pll_debug:
            from litex.soc.cores.xadc import S7SystemMonitor
            self.xadc = S7SystemMonitor()

        # UART -------------------------------------------------------------------------------------

        self.uart = UARTShared(pads=platform.request("serial"), sys_clk_freq=sys_clk_freq)

        # JTAGBone ---------------------------------------------------------------------------------

        self.add_jtagbone()
        platform.add_period_constraint(self.jtagbone_phy.cd_jtag.clk, 1e9/20e6)
        platform.add_false_path_constraints(self.jtagbone_phy.cd_jtag.clk, self.crg.cd_sys.clk)

        # PCIe PHY ---------------------------------------------------------------------------------

        if with_pcie:
            self.pcie_phy = S7PCIEPHY(platform, platform.request("pcie_x1"),
                data_width  = 64,
                bar0_size   = 0x20000,
                with_ptm    = True,
                refclk_freq = 100e6,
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
            platform.add_period_constraint(self.crg.cd_sys.clk, 1e9/sys_clk_freq)
            platform.toolchain.pre_placement_commands.extend(pcie_gtp_loc_commands(baseboard))

            # PCIe <-> Sys-Clk false paths.
            # Resolve clocks through surviving domain nets. Unused optional
            # clocks (such as clk250 with dedicated PIPE outputs) are trimmed.
            pairs = [(self.crg.cd_sys.clk, cd.clk) for cd in (
                self.pcie_phy.cd_clk125, self.pcie_phy.cd_clk250,
                self.pcie_phy.cd_userclk1, self.pcie_phy.cd_userclk2,
                self.pcie_phy.cd_pclk)]
            pairs.append((self.pcie_phy.cd_clk125.clk, self.pcie_phy.cd_clk250.clk))
            for clk0, clk1 in pairs:
                for source, destination in ((clk0, clk1), (clk1, clk0)):
                    platform.toolchain.pre_placement_commands.add(
                        "set_false_path -quiet "
                        "-from [get_clocks -quiet -of_objects [get_nets -quiet {source}]] "
                        "-to [get_clocks -quiet -of_objects [get_nets -quiet {destination}]]",
                        source=source, destination=destination)

        # White Rabbit -----------------------------------------------------------------------------

        if with_white_rabbit:
            # Core Instance.
            # --------------
            self.add_wr_core(
                # CPU.
                cpu_firmware      = white_rabbit_cpu_firmware,
                cpu_type          = wr_cpu_type,
                cpu_variant       = wr_cpu_variant,
                cpu_memory_region = wr_cpu_region,

                # Board name.
                board_name       = "SAWR",
                with_softpll_debug = with_wr_pll_debug,

                # SFP.
                # The Mini exposes a single SFP I2C bus (sfp_i2c 0), whatever the WR cage; on the
                # Standard the SFP I2C is on the ECP5 (sfp_i2c 0: no SFP EEPROM, see acorn_baseboard).
                sfp_pads        = platform.request("sfp",     white_rabbit_sfp_connector),
                sfp_i2c_pads    = platform.request("sfp_i2c", 0),
                # Mini: TX inverted on the Acorn and on the baseboard, RX on the Acorn. Standard: same
                # default, not verified (see acorn_baseboard).
                sfp_tx_polarity = 0,
                sfp_rx_polarity = 1,

                # QPLL.
                qpll            = self.qpll,
                with_ext_clk    = False,
                with_txpi       = wr_refclk_tuning == "txpi",

                # Serial.
                serial_pads     = self.uart.shared_pads,

                # Flash.
                flash_pads      = platform.request("flash", 1),
            )

            # Reference Clock Tuning.
            # -----------------------
            if wr_refclk_tuning == "txpi":
                # Keep the QPLL reference fixed; tune only the WR transmitter.
                # div_n=2 gives a nominal 0.00596 ppm/code at 1.25 Gb/s,
                # TXOUT_DIV=4 and TXUSRCLK2=62.5 MHz (UG482/XAPP589).
                self.refclk_txpi = refclk_tuning = WRTXPIBackend(div_n=2)
                self.comb += [
                    self.wr_core.txpippmstepsize.eq(refclk_tuning.txpippmstepsize),
                    self.crg.refclk_mmcm.psen.eq(0),
                    self.crg.refclk_mmcm.psincdec.eq(0),
                ]
            else:
                self.refclk_mmcm_ps_gen = refclk_tuning = WRMMCMBackend(
                    cd_psclk="clk200", cd_command="wr_sys", width=16)
                self.comb += [
                    self.crg.refclk_mmcm.psen.eq(refclk_tuning.psen),
                    self.crg.refclk_mmcm.psincdec.eq(refclk_tuning.psincdec),
                    refclk_tuning.psdone.eq(self.crg.refclk_mmcm.psdone),
                ]
            self.comb += [
                refclk_tuning.command.data.eq(self.dac_refclk_data),
                refclk_tuning.command.load.eq(self.dac_refclk_load),
            ]

            # DMTD MMCM Phase Shift.
            # ----------------------
            self.dmtd_mmcm_ps_gen = WRMMCMBackend(
                 cd_psclk    = "clk200",
                 cd_command  = "wr_sys",
                 width       = 16,
                 )
            self.comb += [
                self.dmtd_mmcm_ps_gen.command.data.eq(self.dac_dmtd_data),
                self.dmtd_mmcm_ps_gen.command.load.eq(self.dac_dmtd_load),
                self.crg.dmtd_mmcm.psen.eq(self.dmtd_mmcm_ps_gen.psen),
                self.crg.dmtd_mmcm.psincdec.eq(self.dmtd_mmcm_ps_gen.psincdec),
                self.dmtd_mmcm_ps_gen.psdone.eq(self.crg.dmtd_mmcm.psdone),
            ]

            # Timings Constraints.
            # --------------------
            platform.add_platform_command("set_property SEVERITY {{Warning}} [get_drc_checks REQP-123]") # FIXME: Add 10MHz Ext Clk.
            platform.add_platform_command("create_clock -name wr_txoutclk -period 16.000 [get_pins -hierarchical *gtpe2_i/TXOUTCLK]")
            platform.add_platform_command("create_clock -name wr_rxoutclk -period 16.000 [get_pins -hierarchical *gtpe2_i/RXOUTCLK]")

            # Leds.
            # -----
            self.comb += [
                # Leds Output.
                platform.request("user_led", 0).eq(~self.led_link),
                platform.request("user_led", 1).eq(~self.led_act),
                platform.request("user_led", 2).eq(~self.led_pps),
            ]

            # GPIOs.
            # ------
            self.comb += [
                # PPS/Clk Output.
                platform.request("pps_out").eq(self.pps_out),
                platform.request("wr_clk_out").eq(ClockSignal("wr")),
            ]

            # PPS Timestamping.
            # -----------------
            # Timestamp an external PPS against the WR time, one sample per WR cycle (16 ns), and
            # the generated PPS through the same synchronizer: its cycle count is the latency to
            # subtract from the input's.
            if with_pps_in:
                pps_in_sampled  = Signal()
                pps_out_sampled = Signal()
                self.specials += [
                    MultiReg(platform.request("pps_in"), pps_in_sampled,  odomain="wr"),
                    MultiReg(self.pps_out,               pps_out_sampled, odomain="wr"),
                ]
                self.pps_timestamper = PPSTimestamper(pps_in_sampled,
                    tm_seconds = self.tm_seconds,
                    tm_cycles  = self.tm_cycles,
                    tm_valid   = self.tm_time_valid,
                    cd         = "wr",
                )
                self.pps_out_timestamper = PPSTimestamper(pps_out_sampled,
                    tm_seconds = self.tm_seconds,
                    tm_cycles  = self.tm_cycles,
                    tm_valid   = self.tm_time_valid,
                    cd         = "wr",
                )

            # White Rabbit Ethernet PHY (over White Rabbit Fabric) ---------------------------------

            self.ethphy0 = LiteEthPHYWRGMII(
                wrf_stream2wb = self.wrf_stream2wb,
                wrf_wb2stream = self.wrf_wb2stream,
            )

        # PCIe NIC ---------------------------------------------------------------------------------

        if with_pcie and with_white_rabbit:
            self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=[self.ethphy0], with_timing_constraints=False)
            self.add_pcie_ptm()

        # Etherbone --------------------------------------------------------------------------------

        if (not with_pcie) and with_white_rabbit:
            self.add_etherbone(phy=self.ethphy0, data_width=8, with_timing_constraints=False)

        # Time Generator ---------------------------------------------------------------------------

        if with_pcie and with_white_rabbit:
            # Time Generator.
            self.time_generator = TimeGenerator(
                clk_domain = "wr",
                clk_freq   = 62.5e6,
            )

            # Connect White Rabbit Time Interface to TimeGenerator's Sync Interface.
            self.comb += [
                self.time_generator.time_sync.eq(self.pps_out_pulse),
                self.time_generator.time_seconds.eq(self.tm_seconds),
            ]

            # Connect TimeGenerator's Time to PCIe PTM.
            self.comb += [
                self.ptm_requester.time_clk.eq(ClockSignal("wr")),
                self.ptm_requester.time_rst.eq(ResetSignal("wr")),
                self.ptm_requester.time.eq(self.time_generator.time)
            ]

        # Timing Constraints -----------------------------------------------------------------------

        asynchronous_clk_domains = [
            self.crg.cd_sys.clk,
            self.crg.cd_clk_62m5_dmtd.clk,
            self.crg.cd_clk_125m_gtp.clk,
            "wr_txoutclk",
            "wr_rxoutclk",
        ]
        if with_white_rabbit:
            # Host/WR register and fabric traffic crosses asynchronous FIFOs.
            platform.add_false_path_constraints(self.crg.cd_sys.clk, self.cd_wr_sys.clk)
            platform.add_false_path_constraints(self.crg.cd_clk200.clk, self.cd_wr_sys.clk)

        platform.add_false_path_constraints(*asynchronous_clk_domains)

        # Clk Measurement (Debug) ------------------------------------------------------------------

        self.clk_measurement = MultiClkMeasurement(clks={
            "clk0" : ClockSignal("sys"),
            "clk1" : ClockSignal("clk_62m5_dmtd"),
            "clk2" : ClockSignal("clk_125m_gtp"),
            "clk3" : ClockSignal("clk10m_in"),
            "clk4" : ClockSignal("clk62m5_in"),
        })

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="LiteX-WR-NIC on SQRL Acorn with a LiteX Acorn Baseboard (Mini or Standard).")

    # Build/Load/Flash Arguments.
    # ---------------------------
    parser.add_argument("--with-wr-pll-debug", action="store_true",
        help="Enable the SoftPLL host trace FIFO and FPGA temperature/supply CSRs.")
    parser.add_argument("--build", action="store_true", help="Build bitstream.")
    parser.add_argument("--load",  action="store_true", help="Load bitstream.")
    parser.add_argument("--flash", action="store_true", help="Flash bitstream.")
    parser.add_argument("--wr-cpu-memory", default="private", choices=["private", "integrated"],
        help="WR CPU memory implementation (default: private).")
    parser.add_argument("--wr-cpu-type", default="urv", choices=WR_CORE_CPU_TYPES,
        help="WR CPU implementation (default: embedded uRV).")
    parser.add_argument("--wr-cpu-variant", default=None,
        help="LiteX WR CPU variant (VexRiscv defaults to lite).")
    parser.add_argument("--output-dir", default=None, help="Build directory.")
    parser.add_argument("--baseboard", default=ACORN_BASEBOARD_DEFAULT, choices=list(ACORN_BASEBOARDS),
        help="LiteX Acorn Baseboard: mini (default) or standard (not verified on hardware yet).")
    parser.add_argument("--sfp", default=0, type=int, choices=[0, 1],
        help="Baseboard SFP cage carrying the WR link (default: 0; the Standard has SFP0 only).")
    parser.add_argument("--wr-refclk-tuning", default="mmcm", choices=["mmcm", "txpi"],
        help="WR main-clock actuator (default: mmcm; txpi uses the GTP phase interpolator).")
    parser.add_argument("--with-pps-in", action="store_true",
        help="Timestamp a PPS input on P2 pin 3 (FPGA J2, baseboard J4 pin 4) against the WR time.")

    parser.add_argument("--skip-firmware-build", action="store_true",
        help="Reuse firmware built separately (for example the read-only bench profile).")
    parser.add_argument("--skip-software-headers", action="store_true",
        help="Do not overwrite the checked-in PCIe software headers.")

    # Probes.
    # -------
    parser.add_argument("--with-wishbone-fabric-interface-probe", action="store_true")
    parser.add_argument("--with-wishbone-slave-probe",            action="store_true")
    parser.add_argument("--with-dac-vcxo-probe",                  action="store_true")
    parser.add_argument("--with-time-pps-probe",                  action="store_true")

    args = parser.parse_args()

    # Build Firmware.
    # ---------------
    if args.build and not args.skip_firmware_build:
        print("Building firmware...")
        r = os.system("cd litex_wr_nic/firmware && ./build.py --target acorn --wr-cpu-type {}".format(
            args.wr_cpu_type))
        if r != 0:
            raise RuntimeError("Firmware build failed.")

    # Build SoC/Gateware (with integrated Firmware).
    # ----------------------------------------------
    try:
        soc = BaseSoC(
            baseboard        = args.baseboard,
            white_rabbit_sfp_connector = args.sfp,
            wr_refclk_tuning = args.wr_refclk_tuning,
            wr_cpu_type    = args.wr_cpu_type,
            wr_cpu_variant = args.wr_cpu_variant,
            wr_cpu_memory  = args.wr_cpu_memory,
            with_wr_pll_debug = args.with_wr_pll_debug,
            with_pps_in       = args.with_pps_in,
        )
    except ValueError as e:
        parser.error(str(e))
    if args.with_wishbone_fabric_interface_probe:
        soc.add_wishbone_fabric_interface_probe()
    if args.with_wishbone_slave_probe:
        soc.add_wishbone_slave_probe()
    if args.with_dac_vcxo_probe:
        soc.add_dac_vcxo_probe()
    if args.with_time_pps_probe:
        soc.add_time_pps_probe()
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
        prog.flash(0x0000_0000, builder.get_bitstream_filename(mode="flash"))
        prog.flash(0x002e_0000, "firmware/sdb-wrpc.bin")

if __name__ == "__main__":
    main()
