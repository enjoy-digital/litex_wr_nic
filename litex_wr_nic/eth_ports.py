#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Ethernet port options shared by the LiteEth NIC targets.

--eth-ports: the board's Ethernet connectors to use (sfp0, sfp1, rj45...), comma-separated, in NIC
interface order (ethmac0, ethmac1...). Each target accepts the connectors its board has.

--sfp-phy: the line standard of the SFP cages (all of them: on the supported boards, the SFP cages
of one NIC share a transceiver PLL or SerDes configuration). Default 1000basex. RJ45 ports are
RGMII (10/100/1000) and take no option.
"""

# SFP Line Standards -------------------------------------------------------------------------------

# Name: (line rate, description). A target lists the ones it implements; the others are the names
# to use when they are added.
SFP_PHYS = {
    "1000basex" : (1.25e9,    "1000BASE-X, 1.25 Gb/s"),
    "2500basex" : (3.125e9,   "2500BASE-X, 3.125 Gb/s"),
    "5gbaser"   : (5.15625e9, "5GBASE-R, 5.15625 Gb/s"),
    "10gbaser"  : (10.3125e9, "10GBASE-R, 10.3125 Gb/s"),
}

SFP_PHY_DEFAULT = "1000basex"

# Helpers ------------------------------------------------------------------------------------------

def parse_eth_ports(eth_ports, available, board="this board"):
    """Return the list of connectors from "sfp0,sfp1" (or a list), checked against `available`."""
    if isinstance(eth_ports, str):
        ports = [p.strip().lower() for p in eth_ports.split(",") if p.strip()]
    else:
        ports = [str(p).lower() for p in eth_ports]
    if not ports:
        raise ValueError("--eth-ports: no Ethernet port given.")
    for port in ports:
        if port not in available:
            raise ValueError(f"--eth-ports: {port} is not an Ethernet port of {board} "
                f"(ports: {', '.join(available)}).")
    if len(set(ports)) != len(ports):
        raise ValueError(f"--eth-ports: {','.join(ports)} lists a port twice.")
    return ports

def check_sfp_phy(sfp_phy, available, board="this board"):
    """Check --sfp-phy against the line standards a target implements."""
    if sfp_phy not in SFP_PHYS:
        raise ValueError(f"--sfp-phy: unknown line standard {sfp_phy} "
            f"(names: {', '.join(SFP_PHYS)}).")
    if sfp_phy not in available:
        raise ValueError(f"--sfp-phy: {sfp_phy} is not supported on {board} "
            f"(supported: {', '.join(available)}).")

def sfp_index(port):
    """SFP cage number of an "sfpN" port (None for other ports)."""
    return int(port[3:]) if port.startswith("sfp") else None

def add_eth_port_arguments(parser, ports_help, default_ports, sfp_phys):
    """Add --eth-ports and --sfp-phy to a target's argument parser.

    ports_help: the board's connectors, for the help text. default_ports: the default value of
    --eth-ports (None: the target's default, which can depend on other options). sfp_phys: the
    SFP line standards the target implements.
    """
    default_help = default_ports if default_ports is not None else "see below"
    parser.add_argument("--eth-ports", default=default_ports,
        help=f"Ethernet connectors, comma-separated, in NIC interface order: {ports_help} "
             f"(default: {default_help}).")
    parser.add_argument("--sfp-phy", default=SFP_PHY_DEFAULT, choices=sfp_phys,
        help="Line standard of the SFP cages: " +
             ", ".join(f"{name} ({SFP_PHYS[name][1]})" for name in sfp_phys) +
             f" (default: {SFP_PHY_DEFAULT}).")
