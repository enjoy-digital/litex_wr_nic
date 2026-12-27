#!/usr/bin/env python3

#
# This file is part of LiteX-WR-NIC.
#
# SPDX-License-Identifier: BSD-2-Clause

"""Read and write the SerDes registers of the Tang Mega 138K Pro's SFP lanes (GW5 Q1) at run time.

Needs an image with the serdes_drp CSRs (tang_mega_138k_pro_liteeth_nic.py with --sfp-phy 10gbaser
or 5gbaser), over UARTBone (litex_server) or, with --pcie, over PCIe on the host (as root):

    python3 tools/tang_serdes.py --csr-csv build/<image>/csr.csv lanes
    python3 tools/tang_serdes.py --csr-csv build/<image>/csr.csv read 0x9083dc 0x9085dc
    python3 tools/tang_serdes.py --csr-csv build/<image>/csr.csv --pcie 0000:01:00.0 write 0x9083dc 0x31

`lanes` compares the receiver registers of lanes 0 (SFP0) and 1 (SFP1). Only Q1 registers (0x9xxxxx)
can be reached, not the PCIe quad's (Q0). The changes last until the FPGA is configured again.
"""

import argparse
import sys
import time

# Registers of lane 0 and their offset for lane 1 (doc/tang_mega_138k_pro.md).
LANE_REGS = [
    (0x9082dc, 0x100, "RX couple mode"),
    (0x9082d0, 0x100, "CTLE boost, manual (B: 0x000BBBB1)"),
    (0x9082d4, 0x100, "CTLE attenuation, manual (A: 0x000AAAA1)"),
    (0x9003a2, 0x200, "CTLE manual mode (0x00010000)"),
    (0x9003a7, 0x200, "CTLE manual mode (0x60000000)"),
    (0x90025c, 0x200, "signal detect threshold [7:5], CDR VCO bias [4:1]"),
    (0x900258, 0x200, "CDR loop"),
    (0x900259, 0x200, "CDR loop"),
    (0x90025b, 0x200, "CDR loop"),
    (0x90025d, 0x200, "CDR loop"),
    (0x9082b8, 0x100, "CDR"),
    (0x9082bc, 0x100, "CDR"),
    (0x9082c0, 0x100, "CDR"),
    (0x90033e, 0x200, "CDR restart (0x00010000 then 0)"),
    (0x908234, 0x100, "TX level"),
    (0x908238, 0x100, "TX cursors"),
    (0x9082d8, 0x100, "TX FFE mode"),
]

# SerDes Registers ---------------------------------------------------------------------------------

class SerDes:
    def __init__(self, bus):
        self.addr, self.wdata, self.ctrl, self.status, self.rdata = [
            getattr(bus.regs, f"serdes_drp_{r}") for r in ("addr", "wdata", "ctrl", "status", "rdata")]

    def _access(self, address, ctrl):
        if (address >> 20) != 0x9:
            raise ValueError(f"0x{address:06x}: not a Q1 register (0x9xxxxx).")
        self.addr.write(address & 0xfffff)
        self.ctrl.write(ctrl)
        timeout = time.time() + 2.0
        while (status := self.status.read()) & 0b01:
            if time.time() > timeout:
                raise TimeoutError(f"0x{address:06x}: access still in progress.")
        if status & 0b10:
            raise TimeoutError(f"0x{address:06x}: no answer from the SerDes.")

    def read(self, address):
        self._access(address, 0b10)
        return self.rdata.read()

    def write(self, address, value):
        self.wdata.write(value)
        self._access(address, 0b01)

# Main ---------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csr-csv", required=True,             help="csr.csv of the running image.")
    parser.add_argument("--port",    default=1234, type=int,    help="litex_server port.")
    parser.add_argument("--pcie",    default=None,
        help="Over PCIe instead of UARTBone: the dock's PCI address (e.g. 0000:01:00.0), as root.")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("lanes", help="Compare the lanes' registers.")
    command = commands.add_parser("read", help="Read registers.")
    command.add_argument("address", nargs="+", type=lambda x: int(x, 0))
    command = commands.add_parser("write", help="Write a register, then read it back.")
    command.add_argument("address", type=lambda x: int(x, 0))
    command.add_argument("value",   type=lambda x: int(x, 0))
    args = parser.parse_args()

    if args.pcie is not None:
        from tang_flash import PCIeBAR
        bus = PCIeBAR(args.pcie, args.csr_csv)
    else:
        from litex import RemoteClient
        bus = RemoteClient(port=args.port, csr_csv=args.csr_csv, raise_on_timeout=True)
        bus.open()
    try:
        serdes = SerDes(bus)
        if args.command == "lanes":
            print("lane 0   value       lane 1   value")
            for address, offset, name in LANE_REGS:
                values = [serdes.read(address), serdes.read(address + offset)]
                print(f"0x{address:06x} 0x{values[0]:08x}  0x{address + offset:06x} 0x{values[1]:08x}"
                      f" {' ' if values[0] == values[1] else '!'} {name}")
        elif args.command == "read":
            for address in args.address:
                print(f"0x{address:06x} 0x{serdes.read(address):08x}")
        else:
            old = serdes.read(args.address)
            serdes.write(args.address, args.value)
            print(f"0x{args.address:06x} 0x{old:08x} -> 0x{serdes.read(args.address):08x}")
    except (TimeoutError, ValueError) as e:
        sys.exit(f"Error: {e}")
    finally:
        bus.close()

if __name__ == "__main__":
    main()
