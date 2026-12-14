#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from operator import xor
from functools import reduce

from migen import *

from litex.gen import LiteXModule

from litex.soc.interconnect import wishbone
from litex.soc.interconnect.csr import AutoCSR, CSRField, CSRStatus

from litex_wr_nic.wr_boot import (
    WR_BOOT_FLASH_OFFSET,
    WR_BOOT_MAGIC,
    WR_BOOT_MAX_PAYLOAD,
    WR_BOOT_VERSION,
    WR_BOOT_PROFILE_VERSION,
    WR_BOOT_CPU_IDS,
    WR_BOOT_ABI,
)

# Constants ----------------------------------------------------------------------------------------

WR_CPU_MEMORY_ORIGIN     = 0x4000_0000
WR_CPU_MEMORY_SIZE       = WR_BOOT_MAX_PAYLOAD
WR_CPU_PERIPHERAL_ORIGIN = 0x0010_0000

# How the core provides WRPC's CPU. "urv" is embedded in the WR core,
# "vexriscv" is instantiated through the LiteX adapter, and "external" means
# the enclosing SoC owns the CPU (a hard core, or a LiteX CPU of its own);
# the core then exposes WRPC's peripheral window, interrupt and reset request.
WR_CPU_TYPES = ("urv", "vexriscv", "external")
# The CPUs the core instantiates itself. A target selects "external" in its
# own source, together with the peripheral window, interrupt and reset it
# wires to its CPU; it is not a command-line choice.
WR_CORE_CPU_TYPES = ("urv", "vexriscv")

# Firmware profiles, named after the CPU that runs the image: its peripheral
# window, trap vector and interrupt controller are what differ. The profile
# is named here and not by the core's wiring, so a SoC-owned VexRiscv and a
# core-instantiated one share the "vexriscv" profile, and a SoC-owned hard
# core is named on its own.
WR_CPU_PROFILES = ("urv", "vexriscv", "ae350")
WR_CPU_ADAPTERS = {
    "vexriscv": {
        "variants"        : ("lite",),
        "default_variant" : "lite",
    },
}

# WR CPU Configuration -----------------------------------------------------------------------------

def resolve_wr_cpu_variant(cpu_type, variant=None):
    """Validate a WR CPU selection and return its canonical variant."""
    if cpu_type not in WR_CPU_TYPES:
        raise ValueError(f"Unsupported WR CPU type: {cpu_type}")
    if cpu_type in ("urv", "external"):
        if variant is not None:
            raise ValueError(f"The {cpu_type} WR CPU does not accept a variant.")
        return None
    adapter = WR_CPU_ADAPTERS[cpu_type]
    if variant is None:
        variant = adapter["default_variant"]
    if variant not in adapter["variants"]:
        supported = ", ".join(adapter["variants"])
        raise ValueError(f"Unsupported {cpu_type} WR CPU variant: {variant}; supported: {supported}")
    return variant


def validate_wr_cpu_config(cpu_type, variant=None, memory="private"):
    """Validate the CPU/memory combination and return the canonical variant."""
    variant = resolve_wr_cpu_variant(cpu_type, variant)
    if cpu_type != "urv" and memory == "private":
        raise ValueError(f"WR CPU type {cpu_type} requires integrated or HyperRAM memory.")
    return variant


def wr_cpu_firmware_filename(profile, extension, target="spec_a7"):
    """Return the distinct firmware artifact built for a WR CPU profile."""
    if profile not in WR_CPU_PROFILES:
        raise ValueError(f"Unsupported WR CPU firmware profile: {profile}")
    # The uRV image keeps the historical name.
    suffix = "" if profile == "urv" else f"_{profile}"
    return f"{target}_wrc{suffix}.{extension}"

# WR CPU Interconnect ------------------------------------------------------------------------------

class WRCPUInterconnect(LiteXModule):
    """Split a LiteX CPU's WRPC memory and peripheral accesses."""

    def __init__(self, ibus, dbus):
        if ibus.data_width != 32 or dbus.data_width != 32:
            raise ValueError("WR CPUs require 32-bit instruction and data Wishbone buses.")
        if ibus.addressing != "word" or dbus.addressing != "word":
            raise ValueError("The VexRiscv WR CPU adapter expects word-addressed Wishbone buses.")

        self.memory_bus     = wishbone.Interface.like(dbus)
        self.peripheral_bus = wishbone.Interface.like(dbus)
        data_memory_bus     = wishbone.Interface.like(dbus)

        # # #

        peripheral_word = WR_CPU_PERIPHERAL_ORIGIN // 4
        self.submodules.data_decoder = wishbone.Decoder(dbus, [
            (lambda address: address < peripheral_word, data_memory_bus),
            (lambda address: address >= peripheral_word, self.peripheral_bus),
        ])
        # Match the existing uRV bridge's preference for data when an
        # instruction fill and a load/store arrive together.
        self.submodules.memory_arbiter = wishbone.Arbiter(
            masters = [data_memory_bus, ibus],
            target  = self.memory_bus,
        )

# WR CPU Peripheral Bridge -------------------------------------------------------------------------

class WRCPUPeripheralBridge(LiteXModule):
    """Adapt a LiteX classic Wishbone master to WR's pipelined bus."""

    def __init__(self, bus):
        self.cyc   = Signal()
        self.stb   = Signal()
        self.we    = Signal()
        self.adr   = Signal.like(bus.adr)
        self.sel   = Signal.like(bus.sel)
        self.dat_w = Signal.like(bus.dat_w)
        self.dat_r = Signal.like(bus.dat_r)
        self.ack   = Signal()
        self.err   = Signal()
        self.rty   = Signal()
        self.stall = Signal()

        # # #

        request_accepted = Signal()
        response_data    = Signal.like(bus.dat_r)
        response_error   = Signal()

        self.fsm = fsm = ResetInserter()(FSM(reset_state="IDLE"))
        fsm.act("IDLE",
            NextValue(request_accepted, 0),
            If(bus.cyc & bus.stb,
                NextValue(self.we, bus.we),
                NextValue(self.adr, bus.adr),
                NextValue(self.sel, bus.sel),
                NextValue(self.dat_w, bus.dat_w),
                NextState("ACCESS"),
            ),
        )
        fsm.act("ACCESS",
            self.cyc.eq(1),
            self.stb.eq(~request_accepted),
            If(~request_accepted & ~self.stall,
                NextValue(request_accepted, 1),
            ),
            If(self.ack | self.err | self.rty,
                NextValue(response_data, Mux(self.ack, self.dat_r, 0)),
                NextValue(response_error, self.err | self.rty),
                NextState("RESPONSE"),
            ),
        )
        fsm.act("RESPONSE",
            # VexRiscv-lite ignores Wishbone ERR, so every terminal response
            # also asserts ACK. ERR is retained for future LiteX CPU adapters.
            bus.ack.eq(1),
            bus.err.eq(response_error),
            bus.dat_r.eq(response_data),
            NextState("WAIT_RELEASE"),
        )
        fsm.act("WAIT_RELEASE",
            If(~bus.cyc | ~bus.stb,
                NextState("IDLE"),
            ),
        )

# LiteX WR CPU -------------------------------------------------------------------------------------

class WRLiteXCPU(LiteXModule):
    """Instantiate a supported LiteX CPU for WRPC firmware."""

    def __init__(self, platform, cpu_type,
        variant        = None,
        irq            = 0,
        software_reset = 0,
        memory_ready   = 1,
    ):
        variant = resolve_wr_cpu_variant(cpu_type, variant)

        from litex.soc.cores import cpu as litex_cpu

        cpu_cls = litex_cpu.CPUS[cpu_type]
        core    = cpu_cls(platform, variant=variant)
        for name, expected in (
            ("family", "riscv"),
            ("data_width", 32),
            ("endianness", "little"),
        ):
            if getattr(core, name, None) != expected:
                raise ValueError(f"WR CPU {cpu_type} requires {name}={expected!r}.")
        for name in ("ibus", "dbus", "interrupt", "reset"):
            if not hasattr(core, name):
                raise ValueError(f"WR CPU {cpu_type} does not expose {name}.")

        core.set_reset_address(0x0000_0000)
        self.submodules.core = ClockDomainsRenamer("wr_sys")(core)
        # The arbiter is sequential too; keep the complete CPU adapter in the
        # core's system domain, independently of the resettable PHY reference.
        self.submodules.interconnect = interconnect = ClockDomainsRenamer("wr_sys")(
            WRCPUInterconnect(core.ibus, core.dbus)
        )
        self.submodules.peripheral_bridge = peripheral_bridge = ClockDomainsRenamer("wr_sys")(
            WRCPUPeripheralBridge(interconnect.peripheral_bus)
        )
        self.memory_bus        = interconnect.memory_bus
        self.peripheral_bridge = peripheral_bridge
        self.cpu_type          = cpu_type
        self.cpu_variant       = variant

        # # #

        self.comb += [
            core.reset.eq(software_reset | ~memory_ready),
            peripheral_bridge.fsm.reset.eq(software_reset | ~memory_ready),
            # VexRiscv aggregates enabled array inputs into standard machine
            # external interrupt cause 11. Firmware selects line 0 in CSR BC0.
            core.interrupt.eq(irq),
        ]

# WR CPU Memory Monitor ----------------------------------------------------------------------------

class WRCPUMemoryMonitor(LiteXModule, AutoCSR):
    """Expose diagnostics for a WR CPU's system-side memory bus."""

    def __init__(self, monitor_bus):
        self._status = CSRStatus(fields=[
            CSRField("error", description="A WR CPU memory transaction failed."),
            CSRField("busy",  description="A WR CPU memory transaction is active."),
        ])
        self._error_count        = CSRStatus(32, description="Number of WR CPU memory bus errors/timeouts.")
        self._last_error_address = CSRStatus(32, description="Address of the most recent failed transaction.")

        # # #

        error_sticky = Signal()
        error_count  = Signal(32)
        error_addr   = Signal(32)

        self.comb += [
            self._status.fields.error.eq(error_sticky),
            self._status.fields.busy.eq(monitor_bus.cyc),
            self._error_count.status.eq(error_count),
            self._last_error_address.status.eq(error_addr),
        ]
        self.sync += If(monitor_bus.err,
            error_sticky.eq(1),
            error_count.eq(error_count + 1),
            error_addr.eq(monitor_bus.adr),
        )

# WR CPU Word Addressing ---------------------------------------------------------------------------

def wr_cpu_word_bus(module, bus):
    """Normalize CPU masters before the SoC remaps them to high RAM addresses.

    Some LiteX versions report a byte-addressed Interface.address_width two
    bits narrower than its actual address signal. Cloning that interface in
    the SoC remapper then truncates bit 30 of WR_CPU_MEMORY_ORIGIN. Explicitly
    convert to the main bus's word addressing before any remapping/cloning.
    """
    if bus.addressing == "word":
        return bus
    if bus.data_width != 32 or bus.addressing != "byte":
        raise ValueError("WR CPU memory requires 32-bit Wishbone.")
    word_bus = wishbone.Interface(data_width=32, adr_width=len(bus.adr) - 2, addressing="word")
    module.comb += [
        bus.connect(word_bus, omit={"adr"}),
        word_bus.adr.eq(bus.adr[2:]),
    ]
    return word_bus

# WR CPU Memory Bridge -----------------------------------------------------------------------------

class WRCPUMemoryBridge(LiteXModule, AutoCSR):
    """Expose the flattened WR-core CPU-memory master as LiteX Wishbone.

    The uRV wrapper is a pipelined master: it issues a request in every cycle
    where ``stall`` is low. The owner drives ``stall`` from the connected slave;
    LiteX Wishbone has no stall signal of its own.
    """

    def __init__(self, monitor_bus=None):
        self.bus = wishbone.Interface(data_width=32, address_width=32, addressing="byte")
        if monitor_bus is None:
            monitor_bus = self.bus

        self.cyc   = Signal()
        self.stb   = Signal()
        self.we    = Signal()
        self.adr   = Signal(32)
        self.sel   = Signal(4)
        self.dat_w = Signal(32)
        self.dat_r = Signal(32)
        self.ack   = Signal()
        self.err   = Signal()
        self.rty   = Signal()
        self.stall = Signal()

        self._status = CSRStatus(fields=[
            CSRField("error", description="A WR CPU memory transaction failed."),
            CSRField("busy",  description="A WR CPU memory transaction is active."),
        ])
        self._error_count        = CSRStatus(32, description="Number of WR CPU memory bus errors/timeouts.")
        self._last_error_address = CSRStatus(32, description="Address of the most recent failed transaction.")

        # # #

        error_sticky = Signal()
        error_count  = Signal(32)
        error_addr   = Signal(32)

        self.comb += [
            self.bus.cyc.eq(self.cyc),
            self.bus.stb.eq(self.stb),
            self.bus.we.eq(self.we),
            self.bus.adr.eq(self.adr),
            self.bus.sel.eq(self.sel),
            self.bus.dat_w.eq(self.dat_w),
            self.dat_r.eq(self.bus.dat_r),
            self.ack.eq(self.bus.ack),
            self.err.eq(self.bus.err),
            self.rty.eq(0),
            self._status.fields.error.eq(error_sticky),
            self._status.fields.busy.eq(monitor_bus.cyc),
            self._error_count.status.eq(error_count),
            self._last_error_address.status.eq(error_addr),
        ]
        # Monitor the system-clock side of the CDC when one is provided, so
        # error pulses and the multi-bit diagnostics remain in the CSR domain.
        self.sync += If(monitor_bus.err,
            error_sticky.eq(1),
            error_count.eq(error_count + 1),
            error_addr.eq(monitor_bus.adr),
        )

# WR CPU Local Memory ------------------------------------------------------------------------------

class WRCPULocalMemory(LiteXModule):
    """Same-clock WR CPU memory answering one pipelined request per cycle.

    ``cpu`` is the byte-addressed pipelined port of the uRV wrapper: a request
    is accepted when ``stall`` is low and acknowledged one cycle later, which
    restores the native one-fetch-per-cycle timing of the WRPC CPU. ``host`` is
    a classic word-addressed Wishbone slave for firmware loading and debug; it
    is granted the cycle after the CPU port was idle or, after ``host_wait``
    busy cycles, by stalling the CPU for one cycle.

    The memory is split into ``banks`` with a kept copy of the address mux for
    each: the fetch address is combinational from the CPU program counter,
    and one net fanning out to every block RAM of a 128 KiB memory otherwise
    dominates the cycle.
    """
    def __init__(self, size, contents=None, host_wait=16, banks=4):
        self.cpu   = wishbone.Interface(data_width=32, address_width=32, addressing="byte")
        self.stall = Signal()
        # adr_width is the word address width. LiteX's address_width counts byte address bits,
        # even with word addressing, and would drop the top two bits of the host's word address.
        self.host  = wishbone.Interface(data_width=32, adr_width=log2_int(size//4), addressing="word")
        self.size  = size

        # # #

        words      = size//4
        bank_words = words//banks
        if contents is None:
            contents = []
        contents = list(contents) + [0]*(words - len(contents))

        # Arbitration: the grant is registered, so the CPU's combinational
        # request logic stays out of the high-fanout RAM address path.
        cpu_request  = Signal()
        host_request = Signal()
        host_grant   = Signal()
        host_waited  = Signal()
        host_timer   = Signal(max=host_wait + 1)
        cpu_ack      = Signal()
        host_ack     = Signal()
        self.comb += [
            cpu_request.eq(self.cpu.cyc & self.cpu.stb),
            host_request.eq(self.host.cyc & self.host.stb & ~host_ack & ~host_grant),
            host_waited.eq(host_timer == host_wait),
            self.stall.eq(host_grant),
        ]
        self.sync += [
            host_grant.eq(host_request & (~cpu_request | host_waited)),
            If(host_request & ~(~cpu_request | host_waited),
                If(~host_waited, host_timer.eq(host_timer + 1))
            ).Else(
                host_timer.eq(0)
            ),
        ]

        # Request selection: word address, byte enables and data.
        adr   = Signal(log2_int(words))
        we    = Signal(4)
        dat_w = Signal(32)
        self.comb += [
            If(host_grant,
                adr.eq(self.host.adr),
                dat_w.eq(self.host.dat_w),
                we.eq(Replicate(self.host.we, 4) & self.host.sel),
            ).Else(
                adr.eq(self.cpu.adr[2:]),
                dat_w.eq(self.cpu.dat_w),
                we.eq(Replicate(cpu_request & self.cpu.we, 4) & self.cpu.sel),
            ),
        ]

        # Memory banks: the address is registered by each port, data returns
        # the next cycle together with the registered acknowledge.
        bank_bits = log2_int(banks)
        select    = adr[-bank_bits:] if banks > 1 else Constant(0, 1)
        select_r  = Signal(max(bank_bits, 1))
        dat_r     = Signal(32)
        cases     = {}
        for i in range(banks):
            # Keep the memory out of AutoCSR: exporting it on the CSR bus would
            # add a second RAM port.
            mem  = Memory(32, bank_words, init=contents[i*bank_words:(i + 1)*bank_words])
            port = mem.get_port(write_capable=True, we_granularity=8)
            self.specials += mem, port
            bank_adr = Signal(log2_int(bank_words), attr={("syn_keep", 1)})
            bank_we  = Signal(4, attr={("syn_keep", 1)})
            self.comb += [
                bank_adr.eq(adr[:log2_int(bank_words)]),
                bank_we.eq(we & Replicate(select == i, 4)),
                port.adr.eq(bank_adr),
                port.dat_w.eq(dat_w),
                port.we.eq(bank_we),
            ]
            cases[i] = dat_r.eq(port.dat_r)
        self.sync += select_r.eq(select)
        self.comb += Case(select_r, cases)

        self.comb += [
            self.cpu.dat_r.eq(dat_r),
            self.host.dat_r.eq(dat_r),
            self.cpu.ack.eq(cpu_ack),
            self.host.ack.eq(host_ack),
        ]
        self.sync += [
            cpu_ack.eq(cpu_request & ~host_grant),
            host_ack.eq(host_grant),
        ]

# CRC32 --------------------------------------------------------------------------------------------

def _crc32_byte(crc, data):
    # Build the reflected CRC transform as a linear XOR network. Keeping the
    # terms symbolic avoids the exponentially duplicated nested Mux tree that
    # a literal transcription of the software loop would create in Migen.
    value = [{n} for n in range(32)]
    for n in range(8):
        value[n] ^= {32 + n}
    for _ in range(8):
        lsb   = value[0]
        value = value[1:] + [set()]
        for n in range(32):
            if (0xedb8_8320 >> n) & 1:
                value[n] ^= lsb
    inputs = [crc[n] for n in range(32)] + [data[n] for n in range(8)]
    bits   = []
    for terms in value:
        bits.append(reduce(xor, (inputs[n] for n in terms), Constant(0, 1)))
    return Cat(*bits)

# WR CPU Flash Boot --------------------------------------------------------------------------------

class WRCPUFlashBoot(LiteXModule, AutoCSR):
    """Copy a packaged WR CPU image from 1-bit SPI flash to Wishbone memory."""

    ERROR_NONE       = 0
    ERROR_MAGIC      = 1
    ERROR_VERSION    = 2
    ERROR_LENGTH     = 3
    ERROR_CRC        = 4
    ERROR_WISHBONE   = 5
    ERROR_WB_TIMEOUT = 6
    ERROR_PROFILE    = 7
    ERROR_ABI        = 8
    ERROR_ADDRESS    = 9

    def __init__(self, sys_clk_freq,
        flash_offset     = WR_BOOT_FLASH_OFFSET,
        max_payload      = WR_BOOT_MAX_PAYLOAD,
        spi_clk_freq     = 15e6,
        memory_wait      = 200e-6,
        wishbone_timeout = 1024,
        cpu_type         = "urv",
        memory_ready     = 1,
        allow_legacy     = True,
    ):
        self.bus = wishbone.Interface(data_width=32, address_width=32, addressing="byte")

        self.clk   = Signal()
        self.cs_n  = Signal(reset=1)
        self.mosi  = Signal()
        self.miso  = Signal()
        self.owner = Signal(reset=1)
        self.ready = Signal()

        self._status = CSRStatus(fields=[
            CSRField("done",  description="The flash loader has completed."),
            CSRField("ready", description="The WR CPU image passed validation and is ready."),
            CSRField("owner", description="The loader currently owns the SPI flash."),
        ])
        self._error        = CSRStatus(8,  description="WR CPU flash-loader error code.")
        self._progress     = CSRStatus(32, description="Number of payload bytes copied.")
        self._length       = CSRStatus(32, description="Payload length from the boot header.")
        self._expected_crc = CSRStatus(32, description="CRC32 stored in the boot header.")
        self._actual_crc   = CSRStatus(32, description="CRC32 calculated by the loader.")

        # # #

        done         = Signal()
        error        = Signal(8)
        progress     = Signal(32)
        payload_len  = Signal(32)
        expected_crc = Signal(32)
        crc          = Signal(32, reset=0xffff_ffff)
        actual_crc   = Signal(32)
        remaining    = Signal(32)
        word_buffer  = Signal(32)
        word_address = Signal(32)
        byte_in_word = Signal(2)
        final_word   = Signal()
        wb_timeout   = Signal(max=wishbone_timeout + 1)

        self.comb += [
            self._status.fields.done.eq(done),
            self._status.fields.ready.eq(self.ready),
            self._status.fields.owner.eq(self.owner),
            self._error.status.eq(error),
            self._progress.status.eq(progress),
            self._length.status.eq(payload_len),
            self._expected_crc.status.eq(expected_crc),
            self._actual_crc.status.eq(actual_crc),
        ]

        # SPI mode-0 byte reader. It sends READ (0x03) and a 24-bit address,
        # then pauses between bytes whenever the image parser is busy.
        half_period = max(2, int(sys_clk_freq / (2 * spi_clk_freq)))
        spi_div     = Signal(max=half_period)
        spi_bits    = Signal(6)
        spi_tx      = Signal(32, reset=(0x03 << 24) | (flash_offset & 0x00ff_ffff))
        spi_rx      = Signal(8)
        byte_data   = Signal(8)
        byte_valid  = Signal()
        byte_accept = Signal()

        spi_fsm                 = FSM(reset_state="WAIT_MEMORY")
        self.submodules.spi_fsm = spi_fsm
        wait_cycles             = max(1, int(sys_clk_freq * memory_wait))
        wait_count              = Signal(max=wait_cycles + 1)

        spi_fsm.act("WAIT_MEMORY",
            self.cs_n.eq(1),
            If(memory_ready == 0,
                NextValue(wait_count, 0),
            ).Elif(wait_count == wait_cycles - 1,
                NextValue(spi_bits, 7),
                NextValue(spi_div, half_period - 1),
                NextState("WARMUP_LOW"),
            ).Else(
                NextValue(wait_count, wait_count + 1),
            )
        )
        # STARTUPE2 consumes the first three USRCCLKO cycles after EOS while
        # switching CCLK to user logic (UG470). Clock it with CS# inactive
        # before sending READ, otherwise those missing bits corrupt the command.
        spi_fsm.act("WARMUP_LOW",
            self.cs_n.eq(1),
            self.clk.eq(0),
            If(spi_div == 0,
                NextValue(spi_div, half_period - 1),
                NextState("WARMUP_HIGH"),
            ).Else(
                NextValue(spi_div, spi_div - 1),
            )
        )
        spi_fsm.act("WARMUP_HIGH",
            self.cs_n.eq(1),
            self.clk.eq(1),
            If(spi_div == 0,
                NextValue(spi_div, half_period - 1),
                If(spi_bits == 0,
                    NextValue(spi_bits, 31),
                    NextState("COMMAND_LOW"),
                ).Else(
                    NextValue(spi_bits, spi_bits - 1),
                    NextState("WARMUP_LOW"),
                )
            ).Else(
                NextValue(spi_div, spi_div - 1),
            )
        )
        spi_fsm.act("COMMAND_LOW",
            self.cs_n.eq(0),
            self.clk.eq(0),
            self.mosi.eq(spi_tx[31]),
            If(spi_div == 0,
                NextValue(spi_div, half_period - 1),
                NextState("COMMAND_HIGH"),
            ).Else(
                NextValue(spi_div, spi_div - 1),
            )
        )
        spi_fsm.act("COMMAND_HIGH",
            self.cs_n.eq(0),
            self.clk.eq(1),
            self.mosi.eq(spi_tx[31]),
            If(spi_div == 0,
                NextValue(spi_div, half_period - 1),
                NextValue(spi_tx, Cat(0, spi_tx[:-1])),
                If(spi_bits == 0,
                    NextValue(spi_bits, 7),
                    NextState("READ_LOW"),
                ).Else(
                    NextValue(spi_bits, spi_bits - 1),
                    NextState("COMMAND_LOW"),
                )
            ).Else(
                NextValue(spi_div, spi_div - 1),
            )
        )
        spi_fsm.act("READ_LOW",
            self.cs_n.eq(0),
            self.clk.eq(0),
            If(~self.owner,
                NextState("RELEASE"),
            ).Elif(byte_accept,
                NextValue(spi_div, half_period - 1),
                NextState("READ_HIGH"),
            )
        )
        spi_fsm.act("READ_HIGH",
            self.cs_n.eq(0),
            self.clk.eq(1),
            If(spi_div == 0,
                NextValue(spi_div, half_period - 1),
                NextValue(spi_rx, Cat(self.miso, spi_rx[:-1])),
                If(spi_bits == 0,
                    NextValue(byte_data, Cat(self.miso, spi_rx[:-1])),
                    NextValue(spi_bits, 7),
                    NextState("BYTE_READY"),
                ).Else(
                    NextValue(spi_bits, spi_bits - 1),
                    NextState("READ_LOW"),
                )
            ).Else(
                NextValue(spi_div, spi_div - 1),
            )
        )
        spi_fsm.act("BYTE_READY",
            self.cs_n.eq(0),
            self.clk.eq(0),
            byte_valid.eq(1),
            If(~self.owner,
                NextState("RELEASE"),
            ).Elif(byte_accept,
                NextState("READ_LOW"),
            )
        )
        spi_fsm.act("RELEASE",
            self.cs_n.eq(1),
            self.clk.eq(0),
        )

        # Boot image parser and Wishbone writer.
        header       = Array(Signal(8, name=f"header_{n}") for n in range(32))
        header_index = Signal(5)
        header_magic = Cat(*header[0:4])
        header_ver   = Cat(*header[4:8])
        header_len   = Cat(*header[8:12])
        header_crc   = Cat(*header[12:16])

        boot_fsm                 = FSM(reset_state="HEADER")
        self.submodules.boot_fsm = boot_fsm

        def fail(code):
            return [
                NextValue(error, code),
                NextValue(done, 1),
                NextValue(self.owner, 0),
                NextState("FAILED"),
            ]

        boot_fsm.act("HEADER",
            byte_accept.eq(1),
            If(byte_valid,
                NextValue(header[header_index], byte_data),
                If(header_index == 15,
                    NextState("CHECK_HEADER"),
                ).Else(
                    NextValue(header_index, header_index + 1),
                )
            )
        )
        boot_fsm.act("CHECK_HEADER",
            If(header_magic != int.from_bytes(WR_BOOT_MAGIC, "little"),
                *fail(self.ERROR_MAGIC),
            ).Elif((header_ver != WR_BOOT_PROFILE_VERSION) &
                ((header_ver != WR_BOOT_VERSION) | int(not allow_legacy)),
                *fail(self.ERROR_VERSION),
            ).Elif((header_len == 0) | (header_len[:2] != 0) | (header_len > max_payload),
                *fail(self.ERROR_LENGTH),
            ).Else(
                If(header_ver == WR_BOOT_PROFILE_VERSION,
                    NextValue(header_index, 16),
                    NextState("PROFILE"),
                ).Else(
                    NextState("START_PAYLOAD"),
                ),
            )
        )
        boot_fsm.act("PROFILE",
            byte_accept.eq(1),
            If(byte_valid,
                NextValue(header[header_index], byte_data),
                If(header_index == 31,
                    NextState("CHECK_PROFILE"),
                ).Else(
                    NextValue(header_index, header_index + 1),
                ),
            ),
        )
        boot_fsm.act("CHECK_PROFILE",
            If(Cat(*header[16:20]) != WR_BOOT_CPU_IDS[cpu_type],
                *fail(self.ERROR_PROFILE),
            ).Elif(Cat(*header[20:24]) != WR_BOOT_ABI,
                *fail(self.ERROR_ABI),
            ).Elif((Cat(*header[24:28]) != 0) | (Cat(*header[28:32]) != 0),
                *fail(self.ERROR_ADDRESS),
            ).Else(
                NextState("START_PAYLOAD"),
            ),
        )
        boot_fsm.act("START_PAYLOAD",
            NextValue(payload_len, header_len),
            NextValue(remaining, header_len),
            NextValue(expected_crc, header_crc),
            NextValue(crc, 0xffff_ffff),
            NextValue(progress, 0),
            NextState("PAYLOAD"),
        )
        boot_fsm.act("PAYLOAD",
            byte_accept.eq(1),
            If(byte_valid,
                NextValue(crc, _crc32_byte(crc, byte_data)),
                NextValue(progress, progress + 1),
                NextValue(remaining, remaining - 1),
                If(byte_in_word == 0,
                    NextValue(word_buffer, byte_data),
                ).Elif(byte_in_word == 1,
                    NextValue(word_buffer, word_buffer | (byte_data << 8)),
                ).Elif(byte_in_word == 2,
                    NextValue(word_buffer, word_buffer | (byte_data << 16)),
                ).Else(
                    NextValue(self.bus.dat_w, Cat(word_buffer[:24], byte_data)),
                    NextValue(self.bus.adr, word_address),
                    NextValue(self.bus.sel, 0xf),
                    NextValue(self.bus.we, 1),
                    NextValue(self.bus.cyc, 1),
                    NextValue(self.bus.stb, 1),
                    NextValue(final_word, remaining == 1),
                    NextValue(byte_in_word, 0),
                    NextValue(wb_timeout, 0),
                    NextState("WRITE"),
                ),
                If(byte_in_word != 3,
                    NextValue(byte_in_word, byte_in_word + 1),
                )
            )
        )
        boot_fsm.act("WRITE",
            # This is a classic Wishbone master: the cache can acknowledge
            # several cycles later, so keep STB asserted until completion.
            If(self.bus.ack,
                NextValue(self.bus.cyc, 0),
                NextValue(self.bus.stb, 0),
                NextValue(word_address, word_address + 4),
                If(final_word,
                    NextState("CHECK_CRC"),
                ).Else(
                    NextState("PAYLOAD"),
                )
            ).Elif(self.bus.err,
                NextValue(self.bus.cyc, 0),
                NextValue(self.bus.stb, 0),
                *fail(self.ERROR_WISHBONE),
            ).Elif(wb_timeout == wishbone_timeout - 1,
                NextValue(self.bus.cyc, 0),
                NextValue(self.bus.stb, 0),
                *fail(self.ERROR_WB_TIMEOUT),
            ).Else(
                NextValue(wb_timeout, wb_timeout + 1),
            )
        )
        boot_fsm.act("CHECK_CRC",
            NextValue(actual_crc, crc ^ 0xffff_ffff),
            If((crc ^ 0xffff_ffff) != expected_crc,
                *fail(self.ERROR_CRC),
            ).Else(
                NextValue(self.ready, 1),
                NextValue(self.owner, 0),
                NextValue(done, 1),
                NextState("SUCCESS"),
            )
        )
        # Empty FSM actions are omitted by Migen and fall through to HEADER,
        # which is the default case. Keep both terminal states explicit.
        boot_fsm.act("SUCCESS", NextState("SUCCESS"))
        boot_fsm.act("FAILED", NextState("FAILED"))
