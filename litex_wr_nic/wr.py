#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Manage White Rabbit through a LiteX RemoteClient connection."""

import sys
import json
import struct
import time
import select
import termios
import argparse
import contextlib
from pathlib import Path

from litex import RemoteClient

from litex_wr_nic.wr_boot import WR_BOOT_MAGIC, inspect_boot_image

# Constants ----------------------------------------------------------------------------------------

WR_INFO_MAGIC = 0x57524331
CPU_CSR       = 0x20b00
CPU_RESET     = 0x00
CPU_ADDRESS   = 0x04
CPU_DATA      = 0x08
CPU_HALTED    = 0x80
CPU_HALT      = 0x84
CPU_TYPES     = {0: "urv", 1: "vexriscv", 2: "external"}

# WRPC sfp_info: version, then the packed s_sfpinfo (pn[16], alpha, dTx, dRx, chksum), then
# sfp_in_db at the next word. dTx/dRx (ps) are applied at each "ptp start".
SFP_INFO_VERSION   = 1
SFP_INFO_SIZE      = 48
SFP_INFO_PN        = 4
SFP_INFO_PN_LEN    = 16
SFP_INFO_ALPHA     = 20
SFP_INFO_DTX       = 28
SFP_INFO_DRX       = 32
SFP_INFO_IN_DB     = 40
SFP_NOT_MATCHED    = 1
SFP_MATCHED        = 2

# ELF Symbols --------------------------------------------------------------------------------------

def elf_symbol(data, name):
    """Value of the defined symbol ``name`` in a little-endian ELF32 image (the WRPC ``wrc.elf``).

    Undefined references are skipped, and a global definition is preferred over a local one.
    """
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError("Not a little-endian ELF32 file.")
    shoff,            = struct.unpack_from("<I", data, 0x20)
    shentsize, shnum  = struct.unpack_from("<HH", data, 0x2e)
    sections = [struct.unpack_from("<10I", data, shoff + i*shentsize) for i in range(shnum)]
    found    = []
    for section in sections:
        if section[1] != 2: # SHT_SYMTAB.
            continue
        offset, size, link, entsize = section[4], section[5], section[6], section[9] or 16
        strtab = sections[link][4]
        for entry in range(offset, offset + size, entsize):
            st_name, st_value, _, st_info, _, st_shndx = struct.unpack_from("<IIIBBH", data, entry)
            if st_shndx == 0: # SHN_UNDEF.
                continue
            end = data.index(b"\0", strtab + st_name)
            if data[strtab + st_name:end] == name.encode():
                found.append((st_info >> 4 != 1, st_value)) # STB_GLOBAL first.
    if not found:
        raise KeyError(f"Symbol {name} not found.")
    return sorted(found)[0][1]

def decode_sfp_info(raw):
    alpha,    = struct.unpack_from("<q", raw, SFP_INFO_ALPHA)
    dtx, drx  = struct.unpack_from("<ii", raw, SFP_INFO_DTX)
    return dict(
        version = struct.unpack_from("<I", raw, 0)[0],
        pn      = raw[SFP_INFO_PN:SFP_INFO_PN + SFP_INFO_PN_LEN].decode("ascii", errors="replace").rstrip("\0 "),
        alpha   = alpha,
        dtx_ps  = dtx,
        drx_ps  = drx,
        matched = struct.unpack_from("<i", raw, SFP_INFO_IN_DB)[0] == SFP_MATCHED,
    )

def check_sfp_info(raw):
    """Refuse a structure that is not the running firmware's sfp_info (wrong ELF or address)."""
    version, = struct.unpack_from("<I", raw, 0)
    if version != SFP_INFO_VERSION:
        return f"version {version}, expected {SFP_INFO_VERSION}"
    pn       = raw[SFP_INFO_PN:SFP_INFO_PN + SFP_INFO_PN_LEN].rstrip(b"\0")
    alpha,   = struct.unpack_from("<q", raw, SFP_INFO_ALPHA)
    in_db,   = struct.unpack_from("<i", raw, SFP_INFO_IN_DB)
    if not pn:
        # No module read yet (no module, or its EEPROM did not answer): WRPC copies the part
        # number before matching, so nothing was matched and alpha keeps its default.
        if in_db not in (0, SFP_NOT_MATCHED) or alpha != 0:
            return "no part number, but a module match or an alpha is set"
        return None
    if not pn.strip() or any(not 0x20 <= c < 0x7f for c in pn):
        return f"part number {bytes(pn)!r} is not printable"
    return None

# Management ---------------------------------------------------------------------------------------

class WRClient:
    def __init__(self, bus, cpu_type=None, wr_region="wr_wb_slave", memory_region="wr_cpu_mem",
        timeout=5.0):
        self.bus     = bus
        self.timeout = timeout
        self.region  = getattr(bus.mems, wr_region)
        self.memory  = getattr(bus.mems, memory_region, None)
        self.regs    = vars(bus.regs)
        info = [name[:-6] for name in self.regs if name.endswith("wr_info_magic")]
        if len(info) > 1:
            raise ValueError("Multiple WR information banks found; use a CSR map for one core.")
        self.info = info[0] if info else None
        if self.info:
            if self.reg("magic").read() != WR_INFO_MAGIC:
                raise RuntimeError("WR information signature mismatch; check the bitstream and csr.csv.")
            detected = CPU_TYPES.get(self.reg("cpu_type").read())
            if detected is None:
                raise RuntimeError("Unsupported WR CPU identifier.")
            external = self.reg("memory_mode").read()
            if bool(external) != (self.memory is not None):
                raise RuntimeError("WR memory map disagrees with hardware; check --memory-region and csr.csv.")
            if cpu_type and cpu_type != detected:
                raise ValueError("Requested CPU type disagrees with hardware.")
            cpu_type = detected
        elif cpu_type is None and self.memory is None:
            cpu_type = "urv"
        self.host_ready = next((reg for name, reg in self.regs.items()
            if name.endswith("wr_cpu_boot_host_ready")), None)
        self.memory_ready = next((reg for name, reg in self.regs.items()
            if name.endswith("wr_cpu_boot_memory_ready")), None)
        self.cpu_type = cpu_type
        self.size     = min(self.memory.size if self.memory else 128*1024, 128*1024)

    def reg(self, name):
        return self.regs[self.info + "_" + name]

    def read_cpu(self, offset):
        return self.bus.read(self.region.base + CPU_CSR + offset)

    def write_cpu(self, offset, value):
        self.bus.write(self.region.base + CPU_CSR + offset, value)

    def wait(self, predicate, message):
        deadline = time.monotonic() + self.timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(message)
            time.sleep(0.01)

    def stop(self):
        if self.cpu_type == "external":
            raise ValueError("A SoC-provided WR CPU and its firmware are managed by the SoC.")
        if self.cpu_type not in CPU_TYPES.values():
            raise ValueError("This older image needs --cpu-type urv or --cpu-type vexriscv.")
        if self.read_cpu(CPU_RESET) & 1:
            return
        if self.cpu_type == "urv" and not (self.host_ready and not self.host_ready.read()):
            # Drain the pipeline before reset. Direct early resets on the
            # upstream private-memory uRV wrapper can otherwise hang.
            previous = self.read_cpu(CPU_HALT)
            self.write_cpu(CPU_HALT, 1)
            try:
                self.wait(lambda: self.read_cpu(CPU_HALTED) & 1,
                    "uRV did not halt; CPU reset was not asserted.")
            except Exception:
                self.write_cpu(CPU_HALT, previous)
                raise
        self.write_cpu(CPU_RESET, 1)
        if not self.read_cpu(CPU_RESET) & 1:
            raise RuntimeError("CPU reset assertion did not read back.")
        if self.cpu_type == "urv":
            self.write_cpu(CPU_HALT, 0)
        time.sleep(0.05)

    def start(self):
        if self.host_ready:
            if not self.memory_ready.read():
                raise RuntimeError("The memory controller is not ready; CPU remains in reset.")
            self.host_ready.write(1)
            if self.info:
                self.wait(lambda: self.reg("status").read() & 1, "Host boot readiness did not reach the CPU.")
        if self.info and not self.reg("status").read() & 1:
            raise RuntimeError("WR memory is not ready; CPU remains in reset.")
        self.write_cpu(CPU_RESET, 0)
        if self.read_cpu(CPU_RESET) & 1:
            raise RuntimeError("CPU reset release did not read back.")

    def restart(self):
        self.stop()
        self.start()

    def read_word(self, offset):
        if self.memory:
            return self.bus.read(self.memory.base + offset)
        self.write_cpu(CPU_ADDRESS, offset // 4)
        return self.read_cpu(CPU_DATA)

    def write_word(self, offset, value):
        if self.memory:
            self.bus.write(self.memory.base + offset, value)
        else:
            self.write_cpu(CPU_ADDRESS, offset // 4)
            self.write_cpu(CPU_DATA, value)

    def read_bytes(self, offset, length):
        order = "little" if self.memory else "big"
        return b"".join(self.read_word(offset + i).to_bytes(4, order) for i in range(0, length, 4))

    def write_bytes(self, offset, data):
        order = "little" if self.memory else "big"
        for i in range(0, len(data), 4):
            self.write_word(offset + i, int.from_bytes(data[i:i+4], order))

    def read_sfp_info(self, offset):
        if offset % 4 or offset + SFP_INFO_SIZE > self.size:
            raise ValueError(f"sfp_info at 0x{offset:x} is not a word inside the WR CPU memory.")
        raw     = self.read_bytes(offset, SFP_INFO_SIZE)
        problem = check_sfp_info(raw)
        if problem:
            raise RuntimeError(f"sfp_info at 0x{offset:x}: {problem}; use the wrc.elf of the "
                "running firmware, on a host path that reaches that address.")
        return decode_sfp_info(raw)

    def write_delays(self, offset, dtx_ps, drx_ps):
        if self.cpu_type == "external":
            # A SoC-provided CPU (the Tang's AE350) may hold sfp_info in a write-back data cache:
            # the CPU would not see the host's write, and the host's read-back would not show it.
            raise RuntimeError("Cannot set the WR delays of a SoC-provided CPU from the host; "
                "build them into the firmware instead.")
        self.read_sfp_info(offset)
        self.write_bytes(offset + SFP_INFO_DTX, struct.pack("<ii", dtx_ps, drx_ps))
        info = self.read_sfp_info(offset)
        if (info["dtx_ps"], info["drx_ps"]) != (dtx_ps, drx_ps):
            raise RuntimeError("WR delay write did not read back.")
        return info

    def load_firmware(self, data, firmware_cpu=None):
        if data.startswith(WR_BOOT_MAGIC):
            image = inspect_boot_image(data, max_payload=self.size, cpu_type=self.cpu_type)
            if firmware_cpu and image["cpu_type"] and firmware_cpu != image["cpu_type"]:
                raise ValueError("Declared firmware CPU disagrees with boot image metadata.")
            firmware_cpu = image["cpu_type"] or firmware_cpu
            data = image["payload"]
        if firmware_cpu is None:
            raise ValueError("Raw and legacy images require --firmware-cpu.")
        if firmware_cpu != self.cpu_type:
            raise ValueError("Firmware CPU profile does not match the loaded hardware.")
        if not data or len(data) > self.size:
            raise ValueError("Firmware must fit in the reserved WR CPU memory.")
        if self.memory_ready and not self.memory_ready.read():
            raise RuntimeError("The memory controller is not ready for firmware upload.")
        data  = data.ljust(self.size, b"\x00")
        order = "little" if self.memory else "big"
        self.stop()
        # Use the shared SoC memory path, including any HyperRAM cache.
        words = [int.from_bytes(data[offset:offset+4], order) for offset in range(0, len(data), 4)]
        if self.memory:
            for index in range(0, len(words), 16):
                chunk = words[index:index+16]
                self.bus.write(self.memory.base + 4*index, chunk)
                # RemoteClient writes have no response. Fence each batch so a
                # slow transport cannot accumulate the entire image ahead of
                # the first read and exceed its response timeout.
                self.bus.read(self.memory.base + 4*(index + len(chunk) - 1))
            for index in range(0, len(words), 64):
                expected = words[index:index+64]
                actual   = self.bus.read(self.memory.base + 4*index, length=len(expected))
                if actual != expected:
                    raise RuntimeError(
                        f"Firmware verification failed near 0x{4*index:08x}; CPU remains in reset.")
        else:
            for index, word in enumerate(words):
                self.write_word(4*index, word)
            for index, word in enumerate(words):
                if self.read_word(4*index) != word:
                    raise RuntimeError(
                        f"Firmware verification failed at 0x{4*index:08x}; CPU remains in reset.")
        self.start()

    def status(self):
        result = dict(
            cpu_type        = self.cpu_type or "unknown (use --cpu-type)",
            memory          = "soc" if self.memory else "private",
            memory_size     = self.size,
            reset_requested = bool(self.read_cpu(CPU_RESET) & 1),
        )
        if self.info:
            status = self.reg("status").read()
            result.update(
                memory_ready         = bool(status & 1),
                link_up              = bool(status & 4),
                time_valid           = bool(status & 8),
                reset_reason         = "host CPU reset" if self.reg("reset_reason").read() else "system reset",
                reset_count          = self.reg("reset_count").read(),
                build_firmware_sha256 = f"{self.reg('firmware_hash').read():064x}",
            )
        for name, reg in self.regs.items():
            if ("wr_cpu_boot_" in name or "wr_cpu_bridge_" in name) and reg.mode == "ro":
                result[name] = reg.read()
        return result

    def read_time(self):
        banks = [name[:-8] for name in self.regs if name.endswith("wr_time_capture")]
        if len(banks) != 1:
            raise ValueError("A unique WR time snapshot bank is required.")
        prefix = banks[0] + "_"
        self.regs[prefix + "capture"].write(1)
        self.wait(lambda: self.regs[prefix + "done"].read(),
            "WR time snapshot timed out; check the PHY reference clock.")
        return {
            name: self.regs[prefix + name].read()
            for name in ("seconds", "cycles", "time_valid", "link_up", "state")
        }

# Console ------------------------------------------------------------------------------------------

class WRConsole:
    def __init__(self, bus, prefix=None, timeout=5.0):
        self.bus     = bus
        self.timeout = timeout
        regs       = vars(bus.regs)
        candidates = [name[:-5] for name in regs if name.endswith("xover_rxtx")]
        if prefix is None:
            if len(candidates) != 1:
                raise ValueError("Select the WR crossover UART with --uart-prefix.")
            prefix = candidates[0]
        self.data  = regs[prefix + "_rxtx"]
        self.empty = regs[prefix + "_rxempty"]
        self.full  = regs[prefix + "_txfull"]
        parent = prefix.rsplit("_xover", 1)[0]
        self.control  = regs.get(parent + "_control")
        self.level    = regs.get(parent + "_rxlevel")
        self.overflow = regs.get(parent + "_rxoverflow")

    @contextlib.contextmanager
    def selected(self):
        previous = self.control.read() if self.control else None
        if self.control:
            self.control.write(1) # Crossover, manual mode.
        try:
            yield self
        finally:
            if self.control:
                self.control.write(previous)

    def receive(self, limit=128):
        if self.overflow and self.overflow.read():
            raise RuntimeError(
                "WR console RX overflow; output was lost. "
                "Reload the FPGA or increase crossover_rx_depth.")
        if self.level:
            count = min(limit, self.level.read())
            if count:
                return bytes(word & 0xff for word in self.bus.read(
                    self.data.addr, length=count, burst="fixed"))
            return b""
        data = bytearray()
        for _ in range(limit):
            if self.empty.read():
                break
            data.append(self.data.read() & 0xff)
        return bytes(data)

    def send(self, data):
        for byte in data:
            deadline = time.monotonic() + self.timeout
            while self.full.read():
                if time.monotonic() >= deadline:
                    raise TimeoutError("WR console TX FIFO is full.")
                time.sleep(0.001)
            self.data.write(byte)
            time.sleep(0.03) # WRPC polls its UART; pace input like typing.

    def command(self, command, timeout=60.0):
        self.receive()
        self.send(command.encode("ascii") + b"\r")
        deadline = time.monotonic() + timeout
        output   = bytearray()
        while time.monotonic() < deadline:
            output.extend(self.receive())
            if b"wrc#" in output:
                return output.decode("utf-8", errors="replace")
            time.sleep(0.01)
        raise TimeoutError("WR console prompt timed out: " + repr(bytes(output[-500:])))

    def interactive(self):
        import tty
        old = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
        try:
            if old:
                tty.setcbreak(sys.stdin.fileno())
            while True:
                data = self.receive()
                if data:
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()
                if select.select([sys.stdin], [], [], 0.01)[0]:
                    data = sys.stdin.buffer.read(1)
                    if not data or data == b"\x1d": # Ctrl-].
                        break
                    self.send(b"\r" if data == b"\n" else data)
        finally:
            if old:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)

# Command Line -------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    # Remote connection.
    parser.add_argument("--host",    default="localhost")
    parser.add_argument("--port",    default=1234, type=int)
    parser.add_argument("--csr-csv", default="csr.csv")

    # WR integration.
    parser.add_argument("--cpu-type",      choices=tuple(CPU_TYPES.values()))
    parser.add_argument("--wr-region",     default="wr_wb_slave")
    parser.add_argument("--memory-region", default="wr_cpu_mem")
    parser.add_argument("--uart-prefix")

    # Commands.
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("status", "diagnose", "restart", "read-time"):
        commands.add_parser(command)
    console = commands.add_parser("console")
    console.add_argument("--command", dest="console_command")
    load = commands.add_parser("load-firmware")
    load.add_argument("file", type=Path)
    load.add_argument("--firmware-cpu", choices=tuple(CPU_TYPES.values()), help="Required for raw/legacy images.")
    delays = commands.add_parser("delays", help="Read or set the WR link delays (dTx/dRx) in sfp_info.")
    delays.add_argument("--elf", type=Path, required=True, help="wrc.elf of the running firmware.")
    delays.add_argument("--tx", type=int, help="Transmit delay dTx to set, in ps.")
    delays.add_argument("--rx", type=int, help="Receive delay dRx to set, in ps.")
    delays.add_argument("--no-restart", action="store_true", help="Do not restart PTP after setting them.")
    args = parser.parse_args()
    if args.command == "delays" and (args.tx is None) != (args.rx is None):
        parser.error("--tx and --rx go together.")
    bus = RemoteClient(
        host             = args.host,
        port             = args.port,
        csr_csv          = args.csr_csv,
        timeout          = 5,
        raise_on_timeout = True,
    )
    bus.open()
    try:
        if args.command == "console":
            with WRConsole(bus, prefix=args.uart_prefix).selected() as console:
                if args.console_command:
                    print(console.command(args.console_command), end="")
                else:
                    console.interactive()
        else:
            wr = WRClient(bus,
                cpu_type      = args.cpu_type,
                wr_region     = args.wr_region,
                memory_region = args.memory_region,
            )
            if args.command == "read-time":
                print(json.dumps(wr.read_time(), indent=2))
            elif args.command == "restart":
                wr.restart()
            elif args.command == "load-firmware":
                wr.load_firmware(args.file.read_bytes(), args.firmware_cpu)
            elif args.command == "delays":
                offset = elf_symbol(args.elf.read_bytes(), "sfp_info")
                if args.tx is None:
                    result = wr.read_sfp_info(offset)
                else:
                    result = wr.write_delays(offset, args.tx, args.rx)
                    if not args.no_restart:
                        # WRPC reads the delays at "ptp start".
                        with WRConsole(bus, prefix=args.uart_prefix).selected() as console:
                            for command in ("ptp stop", "ptp start"):
                                console.command(command)
                    result["ptp_restarted"] = not args.no_restart
                print(json.dumps(result, indent=2))
            else:
                result = wr.status()
                if args.command == "diagnose":
                    with WRConsole(bus, prefix=args.uart_prefix).selected() as console:
                        result["console"] = {
                            command: console.command(command)
                            for command in ("ver", "uptime", "time")
                        }
                print(json.dumps(result, indent=2))
    finally:
        bus.close()


if __name__ == "__main__":
    main()
