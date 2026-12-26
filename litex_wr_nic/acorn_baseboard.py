#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""SQRL Acorn CLE-215(+) on a LiteX Acorn Baseboard: Mini or Standard.

Both baseboards take the Acorn in an M.2 connector, which carries its four GTP lanes (quad 216),
the PCIe reference clock and PERST#. They route the lanes differently:

    Acorn pins (TX/RX)  GTP site            Mini        Standard
    B4-A4 / B8-A8       GTPE2_CHANNEL_X0Y4  SFP1        ECP5 link
    D5-C5 / D11-C11     GTPE2_CHANNEL_X0Y5  SFP0        PCIe x1 edge
    B6-A6 / B10-A10     GTPE2_CHANNEL_X0Y6  SATA        M.2 SSD
    D7-C7 / D9-C9       GTPE2_CHANNEL_X0Y7  PCIe x1     SFP

Mini (litex_boards sqrl_acorn._litex_acorn_baseboard_mini_io): two SFP cages, PCIe x1 edge, SATA,
SFP I2C and the USB UART on Acorn pins.

Standard (schematic rev 0.95, 2021-07-02, github.com/enjoy-digital/litex-acorn-baseboard): one SFP
cage, PCIe x1 edge, and an ECP5 (LFE5UM5G-45F) with the RJ45 port (KSZ9031 RGMII PHY), HDMI, SATA,
SD card, PMODs and the USB UART. On the Acorn side: the SFP's I2C, MOD_ABS, RX_LOS and TX_FAULT go
to the ECP5 (the Acorn cannot read the SFP EEPROM), the RJ45 PHY too (an RJ45 NIC port needs the
ECP5 to bridge it), and the Acorn UART pins (M.2 CLKREQ#/SMB_ALERT#, as on the Mini) go to headers
J15/J4 instead of the USB UART. The SFP TX pair is swapped on the baseboard and the Acorn's own
polarity on that lane is not documented: targets give the Standard's SFP a polarity CSR.
Untested on hardware (written from the schematic).
"""

from litex.build.generic_platform import Pins, Subsignal, IOStandard, Misc

from litex_boards.platforms import sqrl_acorn

# Standard Baseboard IOs (Acorn side) --------------------------------------------------------------

_litex_acorn_baseboard_standard_io = [
    # Serial: same Acorn pins as the Mini, on headers J15 (CLKREQ#, TX) and J4 (SMB_ALERT#, RX).
    ("serial", 0,
        Subsignal("tx", Pins("G1"),  IOStandard("LVCMOS33")), # CLKREQ#
        Subsignal("rx", Pins("Y13"), IOStandard("LVCMOS18")), # SMB_ALERT#
    ),

    # PCIe x1 edge: M.2 lane on GTPE2_CHANNEL_X0Y5 (SFP0 on the Mini).
    ("pcie_x1", 0,
        Subsignal("rst_n", Pins("J1"), IOStandard("LVCMOS33"), Misc("PULLUP=TRUE")),
        Subsignal("clk_p", Pins("F6")),
        Subsignal("clk_n", Pins("E6")),
        Subsignal("rx_p",  Pins("D11")),
        Subsignal("rx_n",  Pins("C11")),
        Subsignal("tx_p",  Pins("D5")),
        Subsignal("tx_n",  Pins("C5")),
    ),

    # M.2 SMBus (the Mini's SFP I2C pins): on the Standard, the baseboard's I2C-SPI bridge (ECP5
    # boot flash), not the SFP. Given as sfp_i2c for the WR core: no SFP EEPROM answers on it.
    ("sfp_i2c", 0,
        Subsignal("sda", Pins("Y12")),
        Subsignal("scl", Pins("Y11")),
        IOStandard("LVCMOS18"),
    ),

    # SFP: M.2 lane on GTPE2_CHANNEL_X0Y7 (PCIe on the Mini).
    ("sfp", 0,
        Subsignal("txp", Pins("D7")),
        Subsignal("txn", Pins("C7")),
        Subsignal("rxp", Pins("D9")),
        Subsignal("rxn", Pins("C9")),
    ),
]

# Baseboards ---------------------------------------------------------------------------------------

ACORN_BASEBOARDS = {
    "mini" : dict(
        name         = "LiteX Acorn Baseboard Mini",
        short_name   = "Acorn Baseboard Mini",
        io           = sqrl_acorn._litex_acorn_baseboard_mini_io,
        eth_ports    = ["sfp0", "sfp1"],
        pcie_gtp_loc = "GTPE2_CHANNEL_X0Y7",
        sfp_i2c      = True,
        tested       = True,
    ),
    "standard" : dict(
        name         = "LiteX Acorn Baseboard",
        short_name   = "Acorn Baseboard",
        io           = _litex_acorn_baseboard_standard_io,
        eth_ports    = ["sfp0"],
        pcie_gtp_loc = "GTPE2_CHANNEL_X0Y5",
        sfp_i2c      = False,
        tested       = False,
    ),
}

ACORN_BASEBOARD_DEFAULT = "mini"

# The Standard baseboard's RJ45 port is wired to its ECP5, not to the Acorn.
ACORN_STANDARD_RJ45_ERROR = ("The RJ45 port of the LiteX Acorn Baseboard (Standard) is wired to the "
    "baseboard's ECP5, not to the Acorn: an RJ45 NIC port needs an ECP5 design bridging it to the "
    "Acorn (not available yet).")

def acorn_baseboard(name):
    """Return the description of an Acorn baseboard (see ACORN_BASEBOARDS)."""
    if name not in ACORN_BASEBOARDS:
        raise ValueError(f"--baseboard: unknown Acorn baseboard {name} "
            f"(baseboards: {', '.join(ACORN_BASEBOARDS)}).")
    return ACORN_BASEBOARDS[name]

def acorn_platform(baseboard, **kwargs):
    """SQRL Acorn platform with the IOs of a baseboard ("mini" or "standard")."""
    platform = sqrl_acorn.Platform(**kwargs)
    platform.add_extension(acorn_baseboard(baseboard)["io"], prepend=True)
    return platform

def pcie_gtp_loc_commands(baseboard):
    """Vivado commands placing the PCIe PHY's GTP on the baseboard's PCIe lane."""
    loc = acorn_baseboard(baseboard)["pcie_gtp_loc"]
    cells = "[get_cells -hierarchical -filter {{NAME=~pcie_s7/*gtp_channel.gtpe2_channel_i}}]"
    return [
        f"reset_property LOC {cells}",
        f"set_property LOC {loc} {cells}",
    ]
