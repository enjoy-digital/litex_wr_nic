#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""LiteEth on Tang Mega 138K Pro: SFP link check, or PCIe NIC on the SFP cages or the RJ45 port (no White Rabbit).

Link check (default): the same GW5 SerDes lane and dock reference clock as
tang_mega_138k_pro_wr.py (MS5351 PLL0, 100 MHz on Q1 REFCLK1), but with LiteEth's own 1000BASE-X
PCS and autonegotiation instead of the WR endpoint. It checks the SFP physical layer against any
1000BASE-X peer (e.g. acorn_liteeth_nic.py) without WR firmware, clock actuators or a host
Ethernet interface. `--eth-ports rj45` checks the dock's RJ45 port (RGMII PHY) the same way.

Ethernet ports (`--eth-ports`, one NIC interface each, in this order): `sfp0` and/or `sfp1` (SFP
cages, Q1 lanes 0/1, line standard `--sfp-phy`: 1000basex by default, 2500basex, 5gbaser or
10gbaser), then `rj45` (RGMII, 10/100/1000 Mb/s). Default: `sfp0`. Several ports need `--with-pcie`.

PCIe NIC (`--with-pcie`): the dock's PCIe x4 edge (Gowin hard controller, LitePCIe GW5APCIEPHY)
carries a LiteEth MAC on an SFP port (default) or the RJ45 port to the host, with the NIC driver of
this repository. PCIe (Q0) and the SFP lane (Q1) share the GW5 SerDes, which takes one
configuration for both quads: the script combines the PCIe configuration (`--pcie-serdes-csr`)
with LiteEth's 1000BASE-X lane configuration (see combine_serdes_csr).

Host access is UARTBone on the debugger's second UART interface:

    litex_server --uart --uart-port /dev/serial/by-id/FPGA_UART --uart-baudrate 115200

Link-check CSRs (1000BASE-X): ethphy_status (pll_lock, cdr_lock, aligned, link_up),
ethphy_pcs_status (link_up, is_sgmii, config_reg = link partner ability word),
link_up_events/link_down_events and tx/rx_clk_freq_value (SerDes clocks in Hz, about 125 MHz).
LEDs: 0 = PLL lock, 1 = CDR lock, 2 = comma alignment, 3 = PCS link up. With RGMII,
rx_clk_freq_value measures the PHY's receive clock (125/25/2.5 MHz at 1000/100/10 Mbps).
PCIe NIC CSRs: pcie_phy_link_status (status, rate, width, ltssm). LEDs: 0 = PCIe link up, and with
an SFP port 1 = CDR lock, 2 = comma alignment, 3 = PCS link up. `--eth-ports sfp0,sfp1` (PCIe
only) gives one NIC interface per SFP cage, with the two-lane SerDes configuration
(gw5_q1_dual_config.py), CSRs ethphy0/1 and sfp0_/sfp1_ link events and clock meters; LEDs 1/2 =
SFP0/SFP1 link up. `--sfp-phy 2500basex` (with `--eth-ports sfp0,sfp1 --with-pcie`) runs both
cages at 2500BASE-X (gw5_2500basex.py), `--sfp-phy 10gbaser` or `5gbaser` at 10GBASE-R/5GBASE-R
(gw5_10gbaser.py), from the dock's second reference clock (MS5351 PLL1, 125 MHz on Q1 REFCLK0);
ethphyN_status then gives the PCS block lock and link, ethphyN_serdes_status the PLL/CDR locks.
`rj45` after SFP ports (PCIe only) adds the RJ45 port as the last NIC interface (e.g. ethphy2 after both SFP cages),
its receive clock in rj45_rx_clk_freq. The RJ45 port follows the speed (10, 100 or 1000 Mb/s, full duplex only) that its
PHY negotiated and reports between the frames (ethphyN_rx_inband_status: link, speed, duplex).

--build fails when the place and route timing report has violations: such an image can
lose PCIe and UARTBone, and so the ways to rewrite the flash of a board in a slot.
"""

import argparse
import glob
import math
import os
import re

from migen import *
from migen.fhdl.specials import Tristate
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.build.generic_platform import IOStandard, Pins, Subsignal
from litex.build.io import DDROutput

from litex.soc.interconnect.csr import CSRStatus, CSRStorage
from litex.soc.cores.bitbang import I2CMaster
from litex.soc.cores.clock.gowin_gw5a import GW5APLL
from litex.soc.cores.freqmeter import FreqMeter
from litex.soc.integration.builder import Builder

from litex_boards.platforms import sipeed_tang_mega_138k_pro

from liteeth.phy.gw5_1000basex import GW5_1000BASEX
from liteeth.phy.serial.gw5_serdes import gw5_add_serdes_csr
from liteeth.phy.gw5rgmii import LiteEthPHYRGMII

from litepcie.phy.gw5apciephy import GW5APCIEPHY

from litex_wr_nic.eth_ports import (SFP_PHY_DEFAULT, parse_eth_ports, check_sfp_phy, sfp_index,
    add_eth_port_arguments)
from litex_wr_nic.gateware.driver_table import NIC_PCI_DEVICE_ID
from litex_wr_nic.gateware.soc import LiteXWRNICSoC
from litex_wr_nic.gateware.eth_traffic import (add_traffic_tester, add_traffic_tester_argument,
    check_traffic_tester)
from litex_wr_nic.gateware.fpga_reload import FPGAReload
from litex_wr_nic.gateware.spiflash import SPIFlashPHYRegister
from litex_wr_nic.gateware.wb_register import WishboneRegister
from litex_wr_nic.gateware.gw5_pcie_serdes import GW5APCIEPHYQ1
from litex_wr_nic.gateware.gw5_pcie_pipelining import add_crossbar_pipelining, add_pcie_pipelining
from litex_wr_nic.gateware.gw5_q1_dual_config import dual_serdes_csr
from litex_wr_nic.gateware.gw5_q1_2500_config import serdes_2500_csr
from litex_wr_nic.gateware.gw5_q1_10g_config import serdes_baser_csr
from litex_wr_nic.gateware.gw5_2500basex import GW5_2500BASEX
from litex_wr_nic.gateware.gw5_10gbaser import GW5_10GBASER, GW5_5GBASER

# SerDes Configuration -----------------------------------------------------------------------------

_upar_write = re.compile(r"upar_write_driver\((0x[0-9a-fA-F]+),(0x[0-9a-fA-F]+)\)")

def set_nic_pcie_id(pcie_csr):
    """PCIe configuration with the PCI ID of the NIC gateware (vendor: still Gowin, 22c2)."""
    if not _upar_write.search(pcie_csr):
        raise ValueError("No register writes in the PCIe SerDes configuration.")
    write = f"upar_write_driver(0xb000c8,0x{NIC_PCI_DEVICE_ID:04X}22C2)"
    pcie_csr, n = re.subn(r"upar_write_driver\(0xb000c8,0x[0-9a-fA-F]+\)", write, pcie_csr)
    if n == 0: # The IP's own ID.
        pcie_csr = pcie_csr.rstrip() + "\n" + write + "\n"
    return pcie_csr

def combine_serdes_csr(pcie_csr, lane_csr):
    """One GW5 SerDes configuration for PCIe on Q0 and Ethernet lanes on Q1.

    Gowin takes a single configuration for all quads. The lane configuration (Q0 disabled) runs
    first, then the PCIe configuration (Gowin's x4 template plus its ID/class/BAR
    writes) without its Q1 writes: the template also writes its PCIe tables and lane settings to
    Q1, which would override the lane's. Q1 so ends exactly as the lane configuration sets it, and the
    PCIe writes to Q0 (e.g. its reference clock mux) come after the lane's.
    """
    lines = ["# Ethernet lanes (Q1)."]
    lines += [f"upar_write_driver({a},{v})" for a, v in _upar_write.findall(lane_csr)]
    pcie = _upar_write.findall(pcie_csr)
    if not pcie:
        raise ValueError("No register writes in the PCIe SerDes configuration.")
    lines.append("# PCIe (Q0), without its Q1 writes.")
    for a, v in pcie:
        if (int(a, 16) >> 20) == 0x9: # Q1.
            continue
        lines.append(f"upar_write_driver({a},{v})")
    return "\n".join(lines) + "\n"

# Timing -------------------------------------------------------------------------------------------

def tighten_clocks(toolchain, margin):
    """Constrain the clocks declared so far `margin` % faster than they run: Gowin's place and route
    stops as soon as the constraints are met, with no margin left."""
    for constraint in toolchain.clocks.values():
        constraint[0] = math.floor(constraint[0]/(1 + margin/100)*1e3)/1e3
    toolchain.generated_clocks[:] = [(clk, source, divide_by*1000, multiply_by*round(1000 + 10*margin), name, pin)
        for clk, source, divide_by, multiply_by, name, pin in toolchain.generated_clocks]

def constrained_clocks(output_dir):
    """Frequency in MHz of each clock in the timing constraints (.sdc) given to Gowin."""
    clocks, objects = {}, {} # By clock name; by port or net (the sources of the generated clocks).
    for sdc in glob.glob(os.path.join(output_dir, "gateware", "*.sdc")):
        with open(sdc) as f:
            for line in f:
                if not line.startswith("create_"):
                    continue
                base      = re.match(r"create_clock -name (\S+) -period ([\d.]+) \[get_\w+ \{(\S+)\}\]", line)
                generated = re.match(r"create_generated_clock -name (\S+) -source \[get_\w+ \{(\S+)\}\] "
                    r"-divide_by (\d+) -multiply_by (\d+) \[get_\w+ \{(\S+)\}\]", line)
                if base:
                    name, period, obj = base.groups()
                    freq = 1e3/float(period)
                elif generated and generated[2] in objects:
                    name, source, divide_by, multiply_by, obj = generated.groups()
                    freq = objects[source]*int(multiply_by)/int(divide_by)
                else:
                    raise ValueError(f"Clock constraint not understood in {sdc}: {line.strip()}")
                clocks[name] = objects[obj] = freq
    if not clocks:
        raise ValueError(f"No clock constraint found in {os.path.join(output_dir, 'gateware')}.")
    return clocks

def check_timing(output_dir, margin=0):
    """Raise a ValueError if Gowin's timing report has violations (Gowin does not fail), or does not tell.

    Each clock of the timing constraints has to be in the report, with its constraint and the frequency
    reached: without a constraint, the paths of a clock are not checked and no violation is listed.

    With clocks constrained `margin` % faster (tighten_clocks), setup violations inside a clock are
    accepted when all the clocks still reach their real frequency."""
    report = os.path.join(output_dir, "gateware", "impl", "pnr", "project_tr_content.html")
    with open(report, errors="replace") as f:
        content = f.read()
    violated = dict(re.findall(r"Numbers of (Setup|Hold) Violated Endpoints</td>\s*<td>(\d+)</td>", content))
    if set(violated) != {"Setup", "Hold"}:
        raise ValueError(f"No setup/hold summary in {report}.")
    violated = {name: int(n) for name, n in violated.items()}
    clocks   = re.findall(r"<td>([^<>]+)</td>\s*<td>(\d+\.\d+)\(MHz\)</td>\s*<td[^>]*>(\d+\.\d+)\(MHz\)</td>", content)
    slow     = [name for name, constraint, fmax in clocks if float(fmax) < float(constraint)/(1 + margin/100)]

    # Worst paths of a table, one per endpoint: (slack, from clock, to clock).
    def paths(name):
        table = re.search(rf">{name} Paths Table<.*?</table>", content, re.DOTALL)
        return [(float(slack), a, b) for slack, a, b in re.findall(
            r"<td[^>]*>(-?\d+\.\d+)</td>\s*<td>[^<]*</td>\s*<td>[^<]*</td>\s*"
            r"<td>([^<:]+):\[\w\]</td>\s*<td>([^<:]+):\[\w\]</td>", table.group(0) if table else "")]

    errors   = []
    reported = {name: float(constraint) for name, constraint, _ in clocks}
    for name, freq in constrained_clocks(output_dir).items():
        if name not in reported:
            errors.append(f"no frequency reported for {name}")
        elif abs(reported[name]/freq - 1) > 1e-3: # Periods are rounded to 1 ps.
            errors.append(f"{name} constrained to {reported[name]} MHz instead of {freq:.3f} MHz")
    if violated["Hold"] or (violated["Setup"] and (slow or not clocks or not margin)):
        errors.append(f"{violated['Setup']} setup and {violated['Hold']} hold violated endpoints")
    elif violated["Setup"]:
        # The frequency summary does not cover the paths between two clocks: check them in the table.
        setup = [(a, b) for slack, a, b in paths("Setup") if slack < 0]
        if any(a != b for a, b in setup):
            errors.append("setup violated between two clocks")
        if len(setup) < violated["Setup"]:
            errors.append(f"only {len(setup)} of the {violated['Setup']} setup violated endpoints listed, "
                "the others can be between two clocks")
    for name in ("Recovery", "Removal"): # Asynchronous resets, not in the summaries.
        slacks = [slack for slack, _, _ in paths(name)]
        if not slacks:
            errors.append(f"no {name.lower()} path in the report")
        elif min(slacks) < 0:
            errors.append(f"{name.lower()} violated ({min(slacks)} ns)")
    if errors:
        raise ValueError(f"Timing not met: {'; '.join(errors)}. Do not flash this image "
            f"(see {report}; try another --place-option or --timing-margin).")
    for name, constraint, fmax in clocks:
        print(f"{name:20s} {float(fmax):7.2f} MHz, constraint {float(constraint):7.2f} MHz")

def get_bitstreams(output_dir):
    gateware = os.path.join(output_dir, "gateware")
    return [name for pattern in ("*.fs", "impl/pnr/project.fs", "impl/pnr/project.bin", "impl/pnr/project.binx")
        for name in glob.glob(os.path.join(gateware, pattern))]

def remove_bitstreams(output_dir):
    """A build that fails must not leave the image of the one before."""
    for name in get_bitstreams(output_dir):
        os.remove(name)

def put_bitstreams_aside(output_dir):
    """An image that misses timing must not be where the flash tool is told to take it."""
    for name in get_bitstreams(output_dir):
        os.replace(name, name + ".timing_not_met")

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    def __init__(self, platform, sys_clk_freq, with_pcie=False, with_rgmii=False):
        self.cd_sys = ClockDomain()
        self.cd_por = ClockDomain(reset_less=True)

        # # #

        # Power-on reset.
        clk50 = platform.request("clk50")
        por   = Signal(16, reset=2**16 - 1)
        self.comb += self.cd_por.clk.eq(clk50)
        self.sync.por += If(por != 0, por.eq(por - 1))

        if with_pcie:
            # PLL: system clock and the 125 MHz PCIe controller clock (crg_pcie, used by
            # GW5APCIEPHY).
            self.cd_crg_pcie = ClockDomain()
            self.pll = pll = GW5APLL(devicename=platform.devicename, device=platform.device, name="PLL")
            pll.vco_freq_range = (650e6, 1300e6) # GW5AST-138 PLL limits (Gowin UG306).
            self.comb += pll.reset.eq(por != 0)
            pll.register_clkin(clk50, 50e6)
            pll.create_clkout(self.cd_sys,      sys_clk_freq, with_reset=False)
            pll.create_clkout(self.cd_crg_pcie, 125e6, with_reset=False)
            self.specials += AsyncResetSynchronizer(self.cd_sys, ~pll.locked)
            # Declare the PLL outputs on the PLL pins (Gowin does not take PLL output nets as
            # clocks). The PCIe clock is named pcie_clk: LitePCIe's false paths refer to it.
            config = pll.compute_config()
            for n, cd, name in ((0, self.cd_sys, None), (1, self.cd_crg_pcie, "pcie_clk")):
                platform.add_generated_clock_constraint(cd.clk, clk50,
                    divide_by   = config["idiv"]*config[f"odiv{n}"],
                    multiply_by = config["fdiv"]*config["mdiv"],
                    name        = name,
                    pin         = f"PLL/CLKOUT{n}",
                )
        else:
            # The 50 MHz oscillator directly as the system clock.
            assert sys_clk_freq == 50e6
            self.comb += self.cd_sys.clk.eq(clk50)
            self.specials += AsyncResetSynchronizer(self.cd_sys, por != 0)

        if with_rgmii:
            # The dock's Ethernet PHY takes its 25 MHz reference from the FPGA (ephy_clk).
            clk25 = Signal()
            self.specials += Instance("CLKDIV",
                p_DIV_MODE = "2",
                i_HCLKIN   = clk50,
                i_RESETN   = 1,
                i_CALIB    = 0,
                o_CLKOUT   = clk25,
            )
            self.specials += DDROutput(1, 0, platform.request("ephy_clk"), clk25)

# BaseSoC ------------------------------------------------------------------------------------------

TANG_ETH_PORTS = ["sfp0", "sfp1", "rj45"]
# --sfp-phy: (PHY, both SFP cages with PCIe only, line standard name).
TANG_SFP_PHYS  = {
    "1000basex" : (GW5_1000BASEX, False, "1000BASE-X"),
    "2500basex" : (GW5_2500BASEX, True,  "2500BASE-X"),
    "5gbaser"   : (GW5_5GBASER,   True,  "5GBASE-R"),
    "10gbaser"  : (GW5_10GBASER,  True,  "10GBASE-R"),
}

# Dock SFP I2C --------------------------------------------------------------------------------------

_dock_i2c_io = [
    ("dock_i2c", 0,
        Subsignal("scl", Pins("K25")),
        Subsignal("sda", Pins("K26")),
        IOStandard("LVCMOS33")
    ),
    ("dock_i2c_sel", 0, Pins("N19 P19 P26"), IOStandard("LVCMOS33")),
]

class DockSFPI2C(LiteXModule):
    """Bit-banged I2C to the modules in the SFP cages (EEPROM at 0x50, PHY of a copper module at 0x56).

    The dock's 8-way multiplexer has SFP0 and SFP1 on its channels 0 and 1. The clock generators that feed
    the SerDes are on other channels (MS5351 PLL0 on 3): they can't be selected here.
    """
    def __init__(self, platform):
        platform.add_extension(_dock_i2c_io)
        self.sel = CSRStorage(1, description="SFP cage.")
        self.i2c = I2CMaster(connect_pads=False)

        # # #

        pads = platform.request("dock_i2c")
        w, r = self.i2c._w.fields, self.i2c._r.fields
        self.specials += [
            # I2C uses pull-ups: only drive low.
            Tristate(pads.scl, o=0, i=r.scl, oe=~w.scl),
            Tristate(pads.sda, o=0, i=r.sda, oe=w.oe & ~w.sda),
        ]
        self.comb += platform.request("dock_i2c_sel").eq(self.sel.storage)

# Default --timing-margin (%), for the line standards built with one.
TANG_TIMING_MARGINS = {"5gbaser": 6, "10gbaser": 4}

class BaseSoC(LiteXWRNICSoC):
    with_csr_register = True
    def __init__(self, eth_ports="sfp0", sfp_phy=SFP_PHY_DEFAULT, with_pcie=False, sys_clk_freq=None,
        pcie_serdes_csr=None, with_pcie_analyzer=False, analyzer_csv="analyzer.csv",
        with_spi_flash=False, eth_rx_slots=4, eth_tx_slots=4, with_rx_header=True, with_events=False,
        with_prbs=False, with_traffic_tester=False, with_sfp_i2c=False):
        # Ethernet ports: SFP cages (Q1 lanes, LiteEth BASE-X) then the RJ45 port (RGMII PHY).
        board     = "the Tang Mega 138K Pro"
        eth_ports = parse_eth_ports(eth_ports, TANG_ETH_PORTS, board=board)
        check_sfp_phy(sfp_phy, list(TANG_SFP_PHYS), board=board)
        sfp_phy_cls, sfp_both, sfp_phy_name = TANG_SFP_PHYS[sfp_phy]
        sfps      = [sfp_index(p) for p in eth_ports if sfp_index(p) is not None]
        with_rj45 = "rj45" in eth_ports
        if eth_ports != [f"sfp{n}" for n in sorted(sfps)] + (["rj45"] if with_rj45 else []):
            raise ValueError("--eth-ports: SFP cages in order (sfp0 before sfp1), then rj45 (the "
                "RJ45 port is the last NIC interface).")
        if len(eth_ports) > 1 and not with_pcie:
            raise ValueError("--eth-ports: several Ethernet ports are only supported with --with-pcie "
                "(link check: one port).")
        if not with_pcie and (with_events or with_pcie_analyzer or pcie_serdes_csr is not None):
            raise ValueError("--with-events, --with-pcie-analyzer and --pcie-serdes-csr need --with-pcie.")
        if sfp_phy != SFP_PHY_DEFAULT and not sfps:
            raise ValueError("--sfp-phy: no SFP port in --eth-ports (the RJ45 port is RGMII).")
        if sfp_both and (sfps != [0, 1] or not with_pcie):
            raise ValueError(f"--sfp-phy {sfp_phy} is only supported on both SFP cages "
                "(--eth-ports sfp0,sfp1) with --with-pcie (its SerDes configuration covers both Q1 lanes).")
        if with_prbs and not (sfps and issubclass(sfp_phy_cls, GW5_10GBASER)):
            raise ValueError("--with-prbs: only the 5gbaser and 10gbaser PHYs have a PRBS checker.")
        if with_traffic_tester:
            check_traffic_tester(sfp_phy_cls if sfps else None)
        if with_pcie and sfps and pcie_serdes_csr is None:
            raise ValueError("An SFP port with PCIe needs the PCIe SerDes configuration "
                "(--pcie-serdes-csr) to combine with the SFP lanes'.")
        # Internal names: eth_phy is the main port's PHY (SFP cages, or the RJ45 port alone);
        # with_rj45 adds the RJ45 port after the SFP cages.
        eth_phy   = "1000basex" if sfps else "rgmii"
        with_rj45 = with_rj45 and bool(sfps)
        sfp_baser = issubclass(sfp_phy_cls, GW5_10GBASER)
        if sys_clk_freq is None:
            sys_clk_freq = 75e6 if with_pcie else 50e6
        platform = sipeed_tang_mega_138k_pro.Platform()

        # CRG / SoC --------------------------------------------------------------------------------
        pcie_pads = platform.request("pcie") if with_pcie else None
        self.crg = CRG(platform, sys_clk_freq, with_pcie=with_pcie, with_rgmii=eth_phy == "rgmii" or with_rj45)
        if with_pcie:
            port  = "RJ45" if eth_phy == "rgmii" else "+".join(f"SFP{n}" for n in sfps)
            port += f" {sfp_phy_name}" if sfp_phy != SFP_PHY_DEFAULT else ""
            port += "+RJ45" if with_rj45 else ""
            ident = f"LitePCIe/LiteEth NIC with Tang Mega 138K Pro ({port})"
        elif eth_phy == "rgmii":
            ident = "LiteEth RGMII link check on Tang Mega 138K Pro (RJ45)"
        else:
            ident = "LiteEth 1000BASE-X link check on Tang Mega 138K Pro ({})".format(
                "+".join(f"SFP{n}" for n in sfps))
        # Several NIC interfaces, or one with the SPI flash, need more CSR locations than the default 32
        # (most are reserved for the White Rabbit cores): 64, the CSR space still ending at ethmac0
        # (0x20000).
        nports     = (len(sfps) if eth_phy == "1000basex" else 1) + with_rj45
        csr_kwargs = {"csr_address_width": 15} if nports > 1 or with_spi_flash else {}
        LiteXWRNICSoC.__init__(self, platform, sys_clk_freq, ident=ident, ident_version=True,
            **csr_kwargs)
        self.add_uartbone(baudrate=115200)

        # SPI Flash (rewritable in a PCIe slot) ----------------------------------------------------
        # JTAG is unusable in the dock's PCIe slot (A5-A8) and JTAG-SPI flash writes there corrupt
        # the flash: the design writes its own flash instead (tools/tang_flash.py), over PCIe
        # (master CSRs, BAR0) or UARTBone (memory-mapped window writes, enabled by
        # spiflash_mmap_write_config); FPGAReload or the SoM RESET key then reloads the FPGA.
        if with_spi_flash:
            from litespi import LiteSPI
            from litespi.phy.generic import LiteSPIPHY
            from litespi.modules import W25Q128JV
            from litespi.opcodes import SpiNorFlashOpCodes as Codes
            from litex.soc.integration.soc import SoCRegion
            spiflash_pads = platform.request("spiflash")
            self.comb += [spiflash_pads.wp_n.eq(1), spiflash_pads.hold_n.eq(1)]
            # SCK of 7.5 MHz at most: 12.5 MHz reads one bit early.
            self.spiflash_phy = LiteSPIPHY(spiflash_pads, W25Q128JV(Codes.READ_1_1_1),
                device=platform.device, default_divisor=max(4, math.ceil(sys_clk_freq/(2*7.5e6)) - 1),
                rate="1:1")
            self.spiflash_phy_register = SPIFlashPHYRegister(self.spiflash_phy) # Timing.
            self.spiflash_mmap = LiteSPI(self.spiflash_phy_register, mmap_endianness="big",
                with_master=True, with_mmap_write="csr")
            self.spiflash_register = WishboneRegister(self.spiflash_mmap.bus)
            self.bus.add_slave("spiflash", self.spiflash_register.master,
                SoCRegion(origin=0x4000_0000, size=0x100_0000, cached=False))

            # Reload from flash without the SoM RESET key (see FPGAReload).
            platform.add_extension([("reconfig_n", 0, Pins("AE16"), IOStandard("LVCMOS33"))])
            self.reload = FPGAReload(sys_clk_freq)
            # Gowin only places an output buffer (OBUF/TBUF) on RECONFIG_N.
            self.specials += Instance("TBUF", i_I=0, i_OEN=~self.reload.active,
                o_O=platform.request("reconfig_n"))

        # SFP I2C ----------------------------------------------------------------------------------
        if with_sfp_i2c:
            self.sfp_i2c = DockSFPI2C(platform)

        # Ethernet PHY -----------------------------------------------------------------------------
        if eth_phy == "rgmii":
            self.ethphy = LiteEthPHYRGMII(
                clock_pads = platform.request("eth_clocks"),
                pads       = platform.request("eth"),
                tx_delay   = 2e-9,
                rx_delay   = 2e-9,
                with_dynamic_link = True, # 10/100/1000 Mb/s.
            )
            self.ethphys = [self.ethphy]
            if not with_pcie: # Else done by add_pcie_nic.
                rx_clk = self.ethphy.crg.cd_eth_rx.clk
                platform.add_period_constraint(rx_clk, 1e9/125e6)
                platform.add_false_path_constraints(platform.lookup_request("clk50"), rx_clk)
        else:
            # One PHY per SFP cage (Q1 lane n for SFP n). With several NIC interfaces, the PHYs are
            # ethphy0/1/.. in NIC interface order: the MACs name their PHY clock domains after the
            # PHY index (see add_pcie_nic).
            self.ethphys = []
            for i, n in enumerate(sfps):
                sfp_pads = platform.request("sfp", n)
                self.comb += sfp_pads.tx_disable.eq(0)
                # Reset the PHY when the link stays down 2 s: after the link partner resets, the
                # SerDes comma aligner can stay unaligned (CDR locked) until a PHY reset.
                ethphy = sfp_phy_cls(platform, lane=n,
                    sys_clk_freq         = sys_clk_freq,
                    link_down_reset_time = 2.0,
                    **({"with_prbs": True} if with_prbs else {}),
                )
                if with_traffic_tester:
                    add_traffic_tester(ethphy) # ethphyN_traffic_*.
                if not sfp_baser: # BASE-R: PCS status in ethphyN_status.
                    ethphy.pcs.add_csr(sys_clk_freq)
                self.add_module(name="ethphy" if nports == 1 else f"ethphy{i}", module=ethphy)
                self.ethphys.append(ethphy)
                platform.add_period_constraint(ethphy.cd_eth_tx.clk, 1e9/ethphy.tx_clk_freq)
                platform.add_period_constraint(ethphy.cd_eth_rx.clk, 1e9/ethphy.rx_clk_freq)
                # sys is the clk50 pad itself or, with PCIe, a PLL output declared on the PLL pin.
                sys_clk = self.crg.cd_sys.clk if with_pcie else platform.lookup_request("clk50")
                platform.add_false_path_constraints(sys_clk, ethphy.cd_eth_tx.clk, ethphy.cd_eth_rx.clk)
            if len(sfps) > 1:
                platform.add_false_path_constraints(*[cd.clk for phy in self.ethphys
                    for cd in (phy.cd_eth_tx, phy.cd_eth_rx)])
            if with_rj45:
                # The RJ45 port as the last NIC interface, after the SFP ports.
                ethphy = LiteEthPHYRGMII(
                    clock_pads = platform.request("eth_clocks"),
                    pads       = platform.request("eth"),
                    tx_delay   = 2e-9,
                    rx_delay   = 2e-9,
                    with_dynamic_link = True, # 10/100/1000 Mb/s.
                )
                self.add_module(name=f"ethphy{len(self.ethphys)}", module=ethphy)
                self.ethphys.append(ethphy)

        # PCIe NIC ---------------------------------------------------------------------------------
        if with_pcie:
            # x4 Gowin hard controller on the dock's PCIe edge (reference clock on Q0 REFCLK0);
            # its prebuilt IP has no PTM and reports class 05/80, Gowin ID 22c2:1100.
            # With an SFP port, the SFP lane (Q1) goes in the PCIe SerDes wrapper: Gowin only places
            # quads in the module of the SerDes control blocks (see gw5_pcie_serdes.py).
            pcie_phy_cls = GW5APCIEPHY if eth_phy == "rgmii" else GW5APCIEPHYQ1
            self.pcie_phy = pcie_phy_cls(platform, pcie_pads,
                nlanes     = 4,
                data_width = 64,
                cd         = "sys",
                bar0_size  = 0x100000,
            )
            if sfp_baser:
                add_pcie_pipelining(self.pcie_phy)
            # PERST# has no pull-up on the dock: standalone it would float and hold the NIC in reset.
            platform.toolchain.additional_cst_commands.append('IO_PORT "pcie_rst_n" PULL_MODE=UP;')
            self.add_pcie_nic(pcie_phy=self.pcie_phy, eth_phys=self.ethphys, with_ptm=False,
                driver="litex_nic",
                eth_nrxslots=eth_rx_slots, eth_ntxslots=eth_tx_slots,
                with_rx_header=with_rx_header, with_events=with_events)
            if sfp_baser:
                add_crossbar_pipelining(self.pcie_endpoint.crossbar)
            # The GW5 SerDes needs a configuration (csr) for its PCIe quad; the LitePCIe IP has
            # none yet, so it is given here. serdesRetiming relaxes the hard-block paths.
            platform.toolchain.options["serdesRetiming"] = 1
            if sfp_baser:
                # The one that met timing at 10GBASE-R (1.9.12.04's default, not 1.9.12.02's).
                platform.toolchain.options["place_option"] = 3
            tcl = platform.toolchain.additional_tcl_commands
            if eth_phy == "1000basex":
                # The lanes use the wrapper's Q1 quad, not quads of their own.
                for n, ethphy in zip(sfps, self.ethphys):
                    serdes = ethphy.serdes
                    if not sfp_baser: # GW5_10GBASER has already dropped its quad.
                        quads = [s for s in serdes._fragment.specials
                            if isinstance(s, Instance) and s.of == "GTR12_QUAD"]
                        assert len(quads) == 1
                        serdes._fragment.specials.remove(quads[0])
                    self.pcie_phy.add_q1_lane(n, serdes)
                if sfp_baser:
                    # Run time access to the lanes' SerDes registers (tools/tang_serdes.py).
                    self.serdes_drp = self.pcie_phy.add_q1_drp()
                # Replace the lane-only configurations written by LiteEth with the combined one
                # (both lanes: the two-lane configuration, see gw5_q1_dual_config.py).
                lane_csrs = []
                while "set_csr gw5_1000basex.csr" in tcl:
                    i = tcl.index("set_csr gw5_1000basex.csr")
                    lane_csrs.append(tcl[i - 2][len("puts -nonewline $serdes_csr {"):-1])
                    del tcl[i - 3:i + 1]
                if sfp_both:
                    # These PHYs write no lane configuration: one configuration for both lanes.
                    assert not lane_csrs
                    lane_csr = serdes_baser_csr(ethphy.linerate) if sfp_baser else serdes_2500_csr
                else:
                    assert len(lane_csrs) == len(sfps)
                    lane_csr = lane_csrs[0] if len(sfps) == 1 else dual_serdes_csr
                with open(pcie_serdes_csr) as f:
                    gw5_add_serdes_csr(platform, f"gw5_pcie_{sfp_phy}.csr",
                        combine_serdes_csr(set_nic_pcie_id(f.read()), lane_csr))
            elif pcie_serdes_csr is not None:
                with open(pcie_serdes_csr) as f:
                    gw5_add_serdes_csr(platform, "gw5_pcie.csr", set_nic_pcie_id(f.read()))
            self.comb += platform.request("led_n", 0).eq(~self.pcie_phy._link_status.fields.status)
            if with_pcie_analyzer:
                # TLP streams at the Gowin hard IP boundary (pcie domain): with the same-cycle
                # handshake, tx.ready is ~tl_tx_wait, so this shows how wait answers valid.
                from litescope import LiteScopeAnalyzer
                tx = self.pcie_phy.tx_datapath.source
                rx = self.pcie_phy.rx_datapath.sink
                self.analyzer = LiteScopeAnalyzer([
                        tx.valid, tx.first, tx.last, tx.ready, tx.be, tx.dat[:32],
                        rx.valid, rx.first, rx.last, rx.ready, rx.dat[:32],
                    ],
                    depth        = 256,
                    clock_domain = "pcie",
                    samplerate   = 125e6,
                    csr_csv      = analyzer_csv,
                )
            if eth_phy == "rgmii":
                return

        # Link Events (SFP ports) ------------------------------------------------------------------
        # Per port; with both SFP cages the CSRs are prefixed sfp0_/sfp1_.
        if eth_phy == "1000basex":
            for n, ethphy in zip(sfps, self.ethphys):
                prefix    = "" if len(sfps) == 1 else f"sfp{n}_"
                link_up   = Signal()
                link_up_d = Signal()
                self.specials += MultiReg(ethphy.link_up, link_up)
                up   = CSRStatus(32, name=f"{prefix}link_up_events",   description="PCS link-up transitions since reset.")
                down = CSRStatus(32, name=f"{prefix}link_down_events", description="PCS link-down transitions since reset.")
                setattr(self, f"{prefix}link_up_events",   up)
                setattr(self, f"{prefix}link_down_events", down)
                self.sync += [
                    link_up_d.eq(link_up),
                    If(link_up & ~link_up_d, up.status.eq(up.status + 1)),
                    If(~link_up & link_up_d, down.status.eq(down.status + 1)),
                ]

        # Diagnostics ------------------------------------------------------------------------------
        # PHY clocks in Hz over a one-second sys window: a wrong dock reference shows here even
        # while the SerDes reports PLL/CDR lock; with RGMII the receive clock gives the link speed.
        if eth_phy == "1000basex":
            for n, ethphy in zip(sfps, self.ethphys):
                prefix = "" if len(sfps) == 1 else f"sfp{n}_"
                self.add_module(name=f"{prefix}tx_clk_freq",
                    module=FreqMeter(int(sys_clk_freq), clk=ethphy.cd_eth_tx.clk))
                self.add_module(name=f"{prefix}rx_clk_freq",
                    module=FreqMeter(int(sys_clk_freq), clk=ethphy.cd_eth_rx.clk))
            if with_rj45:
                # The RJ45 PHY's receive clock gives its link speed (125/25/2.5 MHz).
                self.rj45_rx_clk_freq = FreqMeter(int(sys_clk_freq),
                    clk=self.ethphys[-1].crg.cd_eth_rx.clk)
        else:
            self.rx_clk_freq = FreqMeter(int(sys_clk_freq), clk=ClockSignal("eth_rx"))

        # Leds (active low) ------------------------------------------------------------------------
        if eth_phy == "1000basex":
            if len(sfps) == 1:
                ethphy = self.ethphys[0]
                status = Signal(4)
                self.specials += MultiReg(Cat(ethphy.pll_lock, ethphy.cdr_lock,
                    ethphy.aligned, ethphy.link_up), status)
                for i in range(1 if with_pcie else 0, 4): # LED 0 shows the PCIe link with PCIe.
                    self.comb += platform.request("led_n", i).eq(~status[i])
            else:
                # Both cages: LEDs 1/2 = SFP0/SFP1 link up (LED 0 = PCIe link with PCIe).
                status = Signal(2)
                self.specials += MultiReg(Cat(*[phy.link_up for phy in self.ethphys[:2]]), status)
                for i in range(2):
                    self.comb += platform.request("led_n", 1 + i).eq(~status[i])

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build",      action="store_true",                 help="Build the bitstream.")
    parser.add_argument("--load",       action="store_true",                 help="Load the bitstream.")
    add_eth_port_arguments(parser,
        ports_help    = "sfp0, sfp1, rj45 (SFP cages first; several ports need --with-pcie)",
        default_ports = "sfp0",
        sfp_phys      = list(TANG_SFP_PHYS))
    parser.add_argument("--with-pcie",  action="store_true",
        help="PCIe NIC on the dock's PCIe x4 edge, one NIC interface per --eth-ports port.")
    parser.add_argument("--with-events", action="store_true",
        help="Interrupts on request and TX status in the host memory (LiteEthMACEvents), with --with-pcie.")
    parser.add_argument("--no-rx-header", action="store_true",
        help="Do not write the frame length before the RX frames in the host buffers.")
    parser.add_argument("--pcie-serdes-csr", default=None,
        help="GW5 SerDes configuration (.csr) for the PCIe quad; Gowin requires one and the "
             "LitePCIe IP does not provide it yet. Combined with the SFP lane's on an SFP port.")
    parser.add_argument("--eth-rx-slots", default=4, type=int,
        help="RX slots (2 KB each) per Ethernet port with --with-pcie, 1 to 32 (default: 4): "
             "received frames are dropped when the host has not emptied one (ethmacN_sram_writer_errors).")
    parser.add_argument("--eth-tx-slots", default=4, type=int,
        help="TX slots (2 KB each) per Ethernet port with --with-pcie, 1 to 32 (default: 4).")
    parser.add_argument("--with-pcie-analyzer", action="store_true",
        help="LiteScope capture of the TLP streams at the Gowin PCIe hard IP (over UARTBone).")
    parser.add_argument("--with-spi-flash", action="store_true",
        help="SPI flash master and FPGA reload CSRs, for flash updates over PCIe or UARTBone "
             "(tools/tang_flash.py), for a board in a PCIe slot.")
    parser.add_argument("--with-prbs", action="store_true",
        help="PRBS31 generator and error counter in the 5gbaser/10gbaser PHYs (ethphyN_control/rx_prbs_errors).")
    parser.add_argument("--with-sfp-i2c", action="store_true",
        help="I2C access to the SFP modules, to identify them (tools/sfp_i2c.py).")
    add_traffic_tester_argument(parser)
    parser.add_argument("--sys-clk-freq", default=None, type=float,
        help="System clock frequency (default: 50 MHz, 75 MHz with --with-pcie).")
    parser.add_argument("--output-dir", default=None,                        help="Build output directory.")
    for option in ["place", "route"]:
        parser.add_argument(f"--{option}-option", default=None, type=int,
            help=f"Gowin's {option}_option: another {'placement' if option == 'place' else 'routing'}, for a build that misses timing.")
    parser.add_argument("--timing-margin", default=None, type=float,
        help="Constrain the clocks this much faster than they run, in %% (default: "
             f"{', '.join(f'{m} for {phy}' for phy, m in TANG_TIMING_MARGINS.items())}; else 0).")
    parser.add_argument("--allow-timing-violations", action="store_true",
        help="Do not fail on timing violations after --build (for timing work: do not flash the image).")
    args = parser.parse_args()

    timing_margin = args.timing_margin
    if timing_margin is None:
        timing_margin = TANG_TIMING_MARGINS.get(args.sfp_phy, 0)

    try:
        soc = BaseSoC(eth_ports=args.eth_ports, sfp_phy=args.sfp_phy, with_pcie=args.with_pcie,
            sys_clk_freq=args.sys_clk_freq, pcie_serdes_csr=args.pcie_serdes_csr,
            with_pcie_analyzer=args.with_pcie_analyzer, with_spi_flash=args.with_spi_flash,
            eth_rx_slots=args.eth_rx_slots, eth_tx_slots=args.eth_tx_slots,
            with_rx_header=not args.no_rx_header, with_events=args.with_events, with_prbs=args.with_prbs,
            with_traffic_tester=args.with_traffic_tester, with_sfp_i2c=args.with_sfp_i2c,
            analyzer_csv=os.path.join(args.output_dir or ".", "analyzer.csv"))
    except ValueError as e:
        parser.error(str(e))
    for option in ["place", "route"]:
        if getattr(args, f"{option}_option") is not None:
            soc.platform.toolchain.options[f"{option}_option"] = getattr(args, f"{option}_option")
    if timing_margin:
        tighten_clocks(soc.platform.toolchain, timing_margin)
    builder = Builder(soc, output_dir=args.output_dir,
        csr_csv=None if args.output_dir is None else f"{args.output_dir}/csr.csv")
    if args.build:
        remove_bitstreams(builder.output_dir)
    builder.build(run=args.build)

    if args.build and not args.allow_timing_violations:
        try:
            check_timing(builder.output_dir, timing_margin)
        except ValueError as e:
            put_bitstreams_aside(builder.output_dir)
            raise SystemExit(f"Error: {e}")

    if args.load:
        soc.platform.create_programmer().load_bitstream(builder.get_bitstream_filename(mode="sram"))

if __name__ == "__main__":
    main()
