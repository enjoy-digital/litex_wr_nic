#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Olivier Hault
# SPDX-License-Identifier: BSD-2-Clause

"""State of the link of an Ethernet port, in the same register whatever its PHY.

The litex_nic driver reads it (ethmacN_link_status) to give the link and its speed to Linux.
"""

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *

from litex.soc.interconnect.csr import CSRField, CSRStatus

# Speed of the links (Mb/s) by line rate.
LINK_SPEEDS = {1.25e9: 1000, 3.125e9: 2500, 5.15625e9: 5000, 10.3125e9: 10000}

# Link Signals -------------------------------------------------------------------------------------

def get_link_signals(phy):
    """Signals of a PHY, in its clock domains: link up, speed code or speed in Mb/s, full duplex and
    autonegotiation. None when the PHY doesn't report its link.

    The speed codes are the ones of RGMII and SGMII: 0: 10, 1: 100, 2: 1000 Mb/s."""
    # RGMII: status that the PHY sends between the frames.
    link_monitor = getattr(getattr(phy, "rx", None), "link_monitor", None)
    if link_monitor is not None:
        status = link_monitor.status
        return status[0], status[1:3], status[3], 1
    if not hasattr(phy, "link_up"):
        return None
    linerate = getattr(phy, "linerate", 1.25e9)
    # 1000BASE-X/SGMII: speed and duplex of the SGMII partner, which are fixed at 1000BASE-X.
    if linerate == 1.25e9 and hasattr(phy, "pcs"):
        pcs = phy.pcs
        # Autonegotiation, except with a partner that doesn't negotiate.
        bypass = getattr(pcs, "autoneg_bypass", None)
        autoneg = 1 if bypass is None else ~bypass
        return phy.link_up, pcs.tx.sgmii_speed, ~pcs.is_sgmii | pcs.lp_abi.o[12], autoneg
    # 2500BASE-X, 5GBASE-R, 10GBASE-R: the BASE-R ones have no autonegotiation.
    return phy.link_up, LINK_SPEEDS[linerate], 1, int(linerate == 3.125e9)

# LiteEth Link Status ------------------------------------------------------------------------------

class LiteEthLinkStatus(LiteXModule):
    """Link state register, in sys.

    The signals of the PHY change together but are resynchronized one by one: a value is taken once it is
    the same for two cycles."""
    def __init__(self, up, speed, full_duplex=1, autoneg=1):
        self.link_status = CSRStatus(fields=[
            CSRField("up",          size=1,  offset=0,  description="Link up."),
            CSRField("full_duplex", size=1,  offset=1,  description="Full duplex (the MAC has no half duplex)."),
            CSRField("autoneg",     size=1,  offset=2,  description="Autonegotiation."),
            CSRField("speed",       size=16, offset=16, description="Speed (Mb/s), only valid with the link up."),
        ])

        # # #

        fixed_speed = isinstance(speed, int)
        signals     = Cat(up, full_duplex, Constant(autoneg, 1) if isinstance(autoneg, int) else autoneg)
        if not fixed_speed:
            signals = Cat(signals, speed)
        synced      = Signal(len(signals))
        synced_d    = Signal(len(signals))
        stable      = Signal(len(signals))
        self.specials += MultiReg(signals, synced)
        self.sync += [
            synced_d.eq(synced),
            If(synced == synced_d, stable.eq(synced_d)),
        ]
        fields = self.link_status.fields
        self.comb += [
            fields.up.eq(stable[0]),
            fields.full_duplex.eq(stable[1]),
            fields.autoneg.eq(stable[2]),
        ]
        if fixed_speed:
            self.comb += fields.speed.eq(speed)
        else:
            self.comb += Case(stable[3:5], {
                0b00      : fields.speed.eq(10),
                0b01      : fields.speed.eq(100),
                "default" : fields.speed.eq(1000),
            })
