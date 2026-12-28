#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect.csr import CSRStorage

# FPGA Reload --------------------------------------------------------------------------------------

class FPGAReload(LiteXModule):
    """Reload the FPGA from its SPI flash: writing 0xAC to `reconfig` sets `active` for `pulse` s,
    `delay` s after the write, so a host that wrote it over PCIe can remove the device before the
    link drops. `active` triggers the reload: RECONFIG_N low on the Tang, IPROG through
    ICAPE2 on the Acorn."""
    def __init__(self, sys_clk_freq, delay=1.0, pulse=1e-3):
        self.active   = Signal()
        self.reconfig = CSRStorage(8, description="Write 0xAC to reload the FPGA from the SPI "
            f"flash, {delay:g} s after the write.")

        # # #

        # active is combinational from a counter that powers up at 0: a register driving it (or its
        # inverse) can power up active before the first sys clock edge resets it, and would reload
        # the FPGA in a loop (RECONFIG_N low at wake-up).
        pulse_ticks = max(int(pulse*sys_clk_freq), 1)
        delay_ticks = int(delay*sys_clk_freq)
        count       = Signal(max=delay_ticks + pulse_ticks + 1)
        self.sync += [
            If(self.reconfig.re & (self.reconfig.storage == 0xac),
                count.eq(delay_ticks + pulse_ticks)
            ).Elif(count != 0,
                count.eq(count - 1)
            ),
        ]
        self.comb += self.active.eq((count != 0) & (count <= pulse_ticks))
