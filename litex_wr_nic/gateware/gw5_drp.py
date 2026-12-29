#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Run time access to the registers of the GW5AST-138 Q1 SerDes quad (Ethernet lanes) next to PCIe.

The registers are the ones of the SerDes configuration (upar_write_driver(address, value) in the
.csr files). The PCIe controller's wrapper already has a port on them, which LitePCIe ties off: the
PCIe user DRP port (pcie_tl_drp_*), an input of the SerDes' register arbiter. Its protocol was
checked in simulation on Gowin's netlist of this arbiter: a write request is held until ready, a read
request until rd_valid.
"""

from migen import *
from migen.genlib.cdc import PulseSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import *

# GW5 Q1 DRP ---------------------------------------------------------------------------------------

class GW5Q1DRP(LiteXModule):
    """Read/write a Q1 SerDes register (0x9xxxxx) over CSR.

    The top digit of the address is fixed to 9: the registers of the PCIe quad (0x8xxxxx), of the
    PCIe controller (0xbxxxxx) and the common ones (0xcxxxxx) can't be reached.

    To write: set addr and wdata, write 1 to ctrl. To read: set addr, write 2 to ctrl, rdata is valid
    when status.busy is back to 0 with status.error at 0 (no answer from the SerDes in 0.5 ms).
    A write without an answer stays pending in the arbiter and blocks the reads: write again. The late
    answer to a read can be taken for the one of the next read: read twice after an error.
    """
    def __init__(self, cd="crg_pcie", timeout=2**16 - 1):
        # DRP port (cd).
        self.drp_addr   = Signal(24)
        self.drp_wdata  = Signal(32)
        self.drp_wr     = Signal()
        self.drp_rd     = Signal()
        self.drp_ready  = Signal()
        self.drp_rvalid = Signal()
        self.drp_rdata  = Signal(32)

        # CSRs.
        self._addr   = CSRStorage(20, description="Q1 register address, without its top digit (0x083dc: 0x9083dc).")
        self._wdata  = CSRStorage(32, description="Write data.")
        self._ctrl   = CSRStorage(fields=[
            CSRField("write", size=1, pulse=True, description="Start a write."),
            CSRField("read",  size=1, pulse=True, description="Start a read."),
        ])
        self._status = CSRStatus(fields=[
            CSRField("busy",  size=1, description="Access in progress: the other registers must not be written."),
            CSRField("error", size=1, description="No answer to the last access."),
        ])
        self._rdata  = CSRStatus(32, description="Read data.")

        # # #

        # sys: addr, wdata and read are stable while busy.
        busy  = self._status.fields.busy
        write = self._ctrl.fields.write
        start = Signal()
        read  = Signal()
        self.start = PulseSynchronizer("sys", cd)
        self.done  = PulseSynchronizer(cd, "sys")
        self.comb += [
            start.eq((write | self._ctrl.fields.read) & ~busy),
            self.start.i.eq(start),
        ]
        error = Signal()
        rdata = Signal(32)
        self.sync += [
            If(start,
                busy.eq(1),
                read.eq(~write),
            ),
            If(self.done.o,
                busy.eq(0),
                self._status.fields.error.eq(error),
                If(read & ~error, self._rdata.status.eq(rdata)),
            )
        ]

        # DRP: the request is held until its answer.
        sync  = getattr(self.sync, cd)
        count   = Signal(max=timeout + 1)
        expired = Signal() # count == 0.
        end     = Signal()
        self.comb += [
            self.drp_addr.eq(Cat(self._addr.storage, C(0x9, 4))),
            self.drp_wdata.eq(self._wdata.storage),
            end.eq((self.drp_wr & self.drp_ready) | (self.drp_rd & self.drp_rvalid) | expired),
            self.done.i.eq((self.drp_wr | self.drp_rd) & end),
        ]
        sync += [
            expired.eq(count == 1),
            If(self.drp_rvalid, rdata.eq(self.drp_rdata)),
            If(self.start.o,
                self.drp_wr.eq(~read),
                self.drp_rd.eq(read),
                count.eq(timeout),
                expired.eq(0),
            ).Elif(self.drp_wr | self.drp_rd,
                count.eq(count - 1),
                If(end,
                    self.drp_wr.eq(0),
                    self.drp_rd.eq(0),
                    error.eq(expired),
                )
            )
        ]
