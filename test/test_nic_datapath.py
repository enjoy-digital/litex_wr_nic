#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""NIC datapath between the MAC and the host memory: packet SRAMs + LitePCIe DMAs/endpoint, on a model
of the PCIe link (see nic_pcie_model.py). Data, order, drops and throughput."""

import random

from pathlib import Path
from types   import SimpleNamespace

import pytest

from migen import run_simulation
from migen.sim import passive

from litex.gen import *

from litepcie.core              import LitePCIeEndpoint
from litepcie.frontend.dma      import LitePCIeDMA
from litepcie.frontend.wishbone import LitePCIeWishboneMaster

from litex.soc.interconnect import stream

from liteeth.common import eth_phy_description

from litex_wr_nic.gateware.nic.mac import LiteEthMACPCIeInterface, LiteEthPCIeMAC
from litex_wr_nic.gateware.soc     import LiteXWRNICSoC

import sys
sys.path.insert(0, str(Path(__file__).parent))

from nic_pcie_model import PHYModel

# NIC Datapath -------------------------------------------------------------------------------------

rx_base     = 0x20_0000
tx_base     = 0x10_0000
status_base = 0x30_0000

class NICDatapath(LiteXModule):
    """As LiteXWRNICSoC.add_pcie_nic, without the MAC core and the SoC."""
    def __init__(self, nrxslots=16, ntxslots=4, with_rx_header=False, eth_phy=None, with_events=False,
        max_pending_requests=4, **phy_kwargs):
        self.nrxslots       = nrxslots
        self.ntxslots       = ntxslots
        self.with_rx_header = with_rx_header
        self.phy       = PHYModel(**phy_kwargs)
        self.endpoint  = LitePCIeEndpoint(self.phy, max_pending_requests=max_pending_requests, endianness=self.phy.endianness)
        self.dma       = LitePCIeDMA(self.phy, self.endpoint, with_table=False)
        if eth_phy is None:
            self.interface = LiteEthMACPCIeInterface(nrxslots, ntxslots,
                with_rx_header = with_rx_header,
                with_events    = with_events,
            )
        else:
            self.eth_phy   = eth_phy
            self.mac       = LiteEthPCIeMAC(eth_phy, nrxslots, ntxslots,
                with_sys_datapath = True,
                with_rx_header    = with_rx_header,
            )
            self.interface = self.mac.interface
        self.comb += self.interface.connect_dma(self.dma)
        self.writer = self.interface.sram.writer
        self.reader = self.interface.sram.reader
        if with_events:
            self.events = self.interface.sram.events
        self.interrupts = {"rx": 0, "tx": 0}

        # Registers read by the driver: pending slots at 0x00, length of slot n at 0x80 + 4*n.
        self.mmap = mmap = LitePCIeWishboneMaster(self.endpoint)
        bus       = mmap.bus
        lengths   = self.writer._pending_length.status
        self.sync += [
            bus.ack.eq(bus.stb & bus.cyc & ~bus.ack),
            bus.dat_r.eq(self.writer._pending_slots.status),
            If(bus.adr[5],
                bus.dat_r.eq(Array(lengths[32*i:32*(i + 1)] for i in reversed(range(nrxslots)))[bus.adr[:5]])
            )
        ]

def host_addrs(base, nslots):
    """CSR value: slot 0 at the lowest CSR address (most significant word)."""
    return sum((base + 2048*i) << 32*(nslots - 1 - i) for i in range(nslots))

# MAC Models ---------------------------------------------------------------------------------------

def mac_send(sink, frames, gap):
    """Can't be stalled, as the MAC."""
    for frame in frames:
        for offset in range(0, len(frame), 8):
            tail = frame[offset:offset + 8]
            yield sink.valid.eq(1)
            yield sink.data.eq(int.from_bytes(tail, "little"))
            yield sink.be.eq((1 << len(tail)) - 1)
            yield sink.last.eq(offset + 8 >= len(frame))
            yield
            assert (yield sink.ready)
        yield sink.valid.eq(0)
        for _ in range(gap(len(frame))):
            yield

@passive
def mac_receive(dut, frames, times, ready=lambda: True):
    source, current = dut.interface.source, b""
    while True:
        yield source.ready.eq(ready())
        yield
        if (yield source.valid) and (yield source.ready):
            current += (yield source.data).to_bytes(8, "little")[:(yield source.be).bit_length()]
            if (yield source.last):
                frames.append(current)
                times.append(dut.phy.cycle)
                current = b""

# Host/Driver Models -------------------------------------------------------------------------------

def host_send(dut, frames, idle=lambda: 0):
    """Slots in ring order when ready, as the driver."""
    reader = dut.reader
    yield reader._pcie_host_addrs.storage.eq(host_addrs(tx_base, dut.ntxslots))
    for n, frame in enumerate(frames):
        while not (yield reader._ready.status):
            yield
        slot = n % dut.ntxslots
        dut.phy.write_host(tx_base + 2048*slot, frame)
        yield reader._slot.storage.eq(slot)
        yield reader._length.storage.eq(len(frame))
        yield reader._start.re.eq(1)
        yield
        yield reader._start.re.eq(0)
        yield
        for _ in range(idle()):
            yield

@passive
def host_receive(dut, frames, mode, idle=lambda: 0):
    """RX driver models:
    - "scan"  : all the pending slots from slot 0, lengths from the CSRs (first driver).
    - "ring"  : pending slots read once, then consumed in ring order.
    - "header": ring order, only from the headers in host memory (cleared before the slot is reused).
    """
    writer, phy, nslots = dut.writer, dut.phy, dut.nrxslots
    offset = 16 if dut.with_rx_header else 0
    index, seq = 0, 0
    for slot in range(nslots):
        phy.write_host(rx_base + 2048*slot, bytes(16))
    yield writer._pcie_host_addrs.storage.eq(host_addrs(rx_base, nslots))
    yield writer._enable.storage.eq(1)
    while True:
        yield
        slots = []
        if mode == "header":
            while len(slots) < nslots:
                slot   = (index + len(slots)) % nslots
                header = phy.read_host(rx_base + 2048*slot, 8)
                if not header[2] & 1:
                    break
                assert int.from_bytes(header[4:], "little") == (seq + len(slots)) & 0xffffffff
                slots.append(slot)
        else:
            pending = (yield from phy.csr_read(0x00))
            slots = [slot for slot in range(nslots) if pending & (1 << slot)]
            if mode == "ring":
                ring  = [(index + i) % nslots for i in range(len(slots))]
                assert sorted(ring) == slots # Contiguous, from the driver's index.
                slots = ring
        clear = 0
        for slot in slots:
            if dut.with_rx_header:
                length = int.from_bytes(phy.read_host(rx_base + 2048*slot, 2), "little")
            else:
                length = (yield from phy.csr_read(0x80 + 4*slot))
            frames.append(phy.read_host(rx_base + 2048*slot + offset, length))
            phy.write_host(rx_base + 2048*slot, bytes(16))
            clear |= 1 << slot
        if clear:
            for _ in range(idle()):
                yield
            index = (index + len(slots)) % nslots
            seq  += len(slots)
            yield writer._pending_clear.storage.eq(clear)
            yield writer._pending_clear.re.eq(1)
            yield
            yield writer._pending_clear.re.eq(0)
            yield
            yield

# With the events: nothing is read from the registers, and the driver only looks at the host memory after
# an interrupt it has requested.

def pulse(csr, value):
    yield csr.storage.eq(value)
    yield csr.re.eq(1)
    yield
    yield csr.re.eq(0)

@passive
def monitor_interrupts(dut):
    sram = dut.interface.sram
    while True:
        yield
        for name, irq in [("rx", sram.rx_irq), ("tx", sram.tx_irq)]:
            if (yield irq):
                dut.interrupts[name] += 1

def wait_interrupt(dut, name, last):
    for _ in range(50000):
        if dut.interrupts[name] != last:
            return
        yield
    raise AssertionError(f"No {name} interrupt")

def events_send(dut, frames, idle=lambda: 0):
    reader, events, phy, nslots = dut.reader, dut.events, dut.phy, dut.ntxslots
    yield reader._pcie_host_addrs.storage.eq(host_addrs(tx_base, nslots))
    def free():
        return nslots - (n - int.from_bytes(phy.read_host(status_base, 4), "little"))
    phy.write_host(status_base, bytes(16))
    for n, frame in enumerate(frames):
        while not free():
            last = dut.interrupts["tx"]
            yield from pulse(events._tx_arm, (n - nslots + max(nslots//2, 1)) & 0xffffffff)
            yield from wait_interrupt(dut, "tx", last)
        slot = n % nslots
        phy.write_host(tx_base + 2048*slot, frame)
        yield from pulse(reader._command, (slot << 16) | len(frame))
        yield
        for _ in range(idle()):
            yield

@passive
def events_receive(dut, frames, idle=lambda: 0, usecs=0, nframes=8):
    writer, events, phy, nslots = dut.writer, dut.events, dut.phy, dut.nrxslots
    for slot in range(nslots):
        phy.write_host(rx_base + 2048*slot, bytes(16))
    yield writer._pcie_host_addrs.storage.eq(host_addrs(rx_base, nslots))
    yield events._status_addr.storage.eq(status_base)
    yield events._rx_usecs.storage.eq(usecs)
    yield events._rx_frames.storage.eq(nframes)
    yield events._enable.storage.eq(1)
    yield writer._enable.storage.eq(1)
    seq = 0
    while True:
        clear = 0
        while True:
            slot   = seq % nslots
            header = phy.read_host(rx_base + 2048*slot, 8)
            # Not cleared: an older frame has another number.
            if not (header[2] & 1) or int.from_bytes(header[4:], "little") != seq:
                break
            frames.append(phy.read_host(rx_base + 2048*slot + 16, int.from_bytes(header[:2], "little")))
            clear |= 1 << slot
            seq   += 1
            if clear.bit_count() >= max(nslots//4, 1):
                yield from pulse(writer._pending_clear, clear)
                clear = 0
        if clear:
            yield from pulse(writer._pending_clear, clear)
        for _ in range(idle()):
            yield
        last = dut.interrupts["rx"]
        yield from pulse(events._rx_arm, seq)
        while dut.interrupts["rx"] == last:
            yield

# Data ---------------------------------------------------------------------------------------------

def random_frames(rng, n):
    """Random contents, the first bytes number the frames."""
    lengths = [rng.choice([60, 64, 255, 256, 257, 505, 512, 513, 1024, 1514, 1518, 1536,
        rng.randrange(14, 1537)]) for _ in range(n)]
    return [i.to_bytes(4, "little") + rng.randbytes(length - 4) for i, length in enumerate(lengths)]

@pytest.mark.parametrize("mode, with_rx_header, nrxslots", [
    ("scan",   False, 16),
    ("ring",   False,  3),
    ("ring",   True,   4),
    ("header", True,  16),
    ("header", True,   2),
])
def test_random_full_duplex(mode, with_rx_header, nrxslots):
    # Random lengths, PCIe stalls and latencies, driver delays, MAC back-pressure on TX, RX faster
    # than the host at times (slots exhausted).
    rng = random.Random(f"{mode}{with_rx_header}{nrxslots}")
    dut = NICDatapath(nrxslots, 4, with_rx_header, stall=0.3, seed=1,
        completion_size  = rng.choice([64, 128, 256]),
        max_payload_size = rng.choice([128, 256]))
    tx, rx                 = random_frames(rng, 25), random_frames(rng, 35)
    tx_received, tx_times  = [], []
    rx_received            = []

    def bench():
        for _ in range(10):
            yield
        yield from mac_send(dut.interface.sink, rx,
            gap=lambda length: rng.choice([2, 2, 2, length//4, 1000]))
        for _ in range(20000):
            yield
            if len(tx_received) == len(tx) and len(rx_received) + (yield dut.writer._errors.status) == len(rx):
                break
        for _ in range(2000): # The driver clears the last slots.
            if (yield dut.writer._pending_slots.status) == 0:
                break
            yield
        errors = (yield dut.writer._errors.status)
        # TX: everything, in order.
        assert tx_received == tx
        assert (yield dut.reader._level.status) == 0
        # A write request of a single word could be passed by the read of the pending slots.
        assert all(nbytes >= 16 for _, _, nbytes in dut.phy.writes)
        # RX: exact data, each frame either received or counted.
        ids = [f[:4] for f in rx]
        if mode != "scan": # Arrival order.
            assert [frame[:4] for frame in rx_received] == sorted(frame[:4] for frame in rx_received)
        bad = [(frame[:4], len(frame), len(rx[int.from_bytes(frame[:4], "little")]) if frame[:4] in ids else None) for frame in rx_received if frame not in rx]
        assert not bad
        assert len(set(frame[:4] for frame in rx_received)) == len(rx_received)
        assert len(rx_received) + errors == len(rx)
        assert (errors != 0) == (nrxslots <= 4)
        assert (yield dut.writer._pending_slots.status) == 0

    run_simulation(dut, [
        bench(),
        host_send(dut, tx, idle=lambda: rng.choice([0, 0, 300])),
        host_receive(dut, rx_received, mode, idle=lambda: rng.choice([0, 0, 1500 if nrxslots <= 4 else 100])),
        mac_receive(dut, tx_received, tx_times, ready=lambda: rng.random() < 0.8),
        dut.phy.generator(),
    ])


@pytest.mark.parametrize("nrxslots, ntxslots, usecs", [(16, 16, 0), (16, 4, 2), (3, 3, 0), (1, 1, 0)])
def test_events_random_full_duplex(nrxslots, ntxslots, usecs):
    # As test_random_full_duplex, only with the requested interrupts: a lost one stops the traffic.
    rng = random.Random(f"{nrxslots}{ntxslots}{usecs}")
    dut = NICDatapath(nrxslots, ntxslots, with_rx_header=True, with_events=True, stall=0.3, seed=1,
        completion_size  = rng.choice([64, 128, 256]),
        max_payload_size = rng.choice([128, 256]))
    tx, rx                 = random_frames(rng, 25), random_frames(rng, 35)
    tx_received, tx_times  = [], []
    rx_received            = []

    def bench():
        for _ in range(10):
            yield
        yield from mac_send(dut.interface.sink, rx,
            gap=lambda length: rng.choice([2, 2, 2, length//4, 1000]))
        for _ in range(40000):
            yield
            if len(tx_received) == len(tx) and len(rx_received) + (yield dut.writer._errors.status) == len(rx):
                break
        for _ in range(1000):
            yield
        assert tx_received == tx
        ids = [int.from_bytes(frame[:4], "little") for frame in rx_received]
        assert ids == sorted(set(ids)) # Arrival order.
        assert rx_received == [rx[i] for i in ids]
        assert len(rx_received) + (yield dut.writer._errors.status) == len(rx)
        assert (yield dut.writer._pending_slots.status) == 0
        assert int.from_bytes(dut.phy.read_host(status_base, 4), "little") == len(tx)

    run_simulation(dut, [
        bench(),
        monitor_interrupts(dut),
        events_send(dut, tx, idle=lambda: rng.choice([0, 0, 300])),
        events_receive(dut, rx_received, idle=lambda: rng.choice([0, 0, 100, 1500 if nrxslots <= 4 else 100]), usecs=usecs),
        mac_receive(dut, tx_received, tx_times, ready=lambda: rng.random() < 0.8),
        dut.phy.generator(),
    ])


@pytest.mark.parametrize("length", [60, 256, 257, 1514])
def test_no_needless_pcie_data(length):
    # Only the frame, rounded to 8 bytes (TX) or 16 bytes (RX), crosses the link.
    dut     = NICDatapath(4, 4)
    tx_size =  8*((length +  7)//8)
    rx_size = 16*((length + 15)//16)
    data = random.Random(length).randbytes(length)
    tx_received, rx_received = [], []

    def bench():
        for _ in range(10):
            yield
        yield from mac_send(dut.interface.sink, [data], gap=lambda length: 0)
        while not (tx_received and rx_received):
            yield
        assert tx_received == [data] and rx_received == [data]
        assert sum(nbytes for _, _, nbytes in dut.phy.writes) == rx_size
        assert sum(nbytes for _, _, nbytes in dut.phy.reads)  == tx_size
        assert [address for _, address, _ in dut.phy.writes] == [rx_base + i for i in range(0, rx_size, 256)]

    run_simulation(dut, [bench(), host_send(dut, [data]), host_receive(dut, rx_received, "scan"),
        mac_receive(dut, tx_received, []), dut.phy.generator()])

class LoopbackPHY(LiteXModule):
    """64-bit PHY (as 5GBASE-R) looped back, without gaps in the frames."""
    dw                     = 64
    tx_clk_freq            = 161.13e6
    rx_clk_freq            = 161.13e6
    with_store_and_forward = True

    def __init__(self):
        self.sink   = stream.Endpoint(eth_phy_description(64))
        self.source = stream.Endpoint(eth_phy_description(64))
        self.comb += self.sink.connect(self.source)

def test_mac_loopback():
    # Host -> TX -> complete MAC (sys datapath, PHY at 161 MHz) -> RX -> host.
    rng      = random.Random(1)
    dut      = NICDatapath(16, 4, True, eth_phy=LoopbackPHY(), read_latency=60)
    frames   = [rng.randbytes(length) for length in (60, 64, 61, 1514, 1514, 60, 62, 63, 300, 60, 1514, 65)]
    received = []

    def bench():
        for _ in range(100): # Resets of the CDCs.
            yield
        yield from host_send(dut, frames)
        for _ in range(5000):
            yield
            if len(received) == len(frames):
                break
        assert [len(frame) for frame in received] == [len(frame) for frame in frames]
        assert received == frames
        assert (yield dut.writer._errors.status) == 0

    run_simulation(dut, [bench(), host_receive(dut, received, "header"), dut.phy.generator()],
        clocks={"sys": 80, "eth_tx": 62, "eth_rx": 62})

def test_pcie_phy_64_bit_only():
    # 16-byte writes would be a single word: a slot could be reported before its last write request.
    with pytest.raises(ValueError, match="128-bit not supported"):
        LiteXWRNICSoC.add_pcie_nic(None, pcie_phy=SimpleNamespace(data_width=128), driver="litex_nic")

# Throughput ---------------------------------------------------------------------------------------

def cycles_per_frame(times, nframes):
    first = nframes//3 # Steady state.
    return (times[nframes - 1] - times[first])/(nframes - 1 - first)

def tx_cycles_per_frame(length, nframes, ntxslots=4, **phy_kwargs):
    dut      = NICDatapath(4, ntxslots, tx_buffer=512, **phy_kwargs)
    received = []
    times    = []
    def bench():
        yield from host_send(dut, [bytes(length)]*nframes)
        while len(times) < nframes:
            yield
    run_simulation(dut, [bench(), mac_receive(dut, received, times), dut.phy.generator()])
    return cycles_per_frame(times, nframes)

def rx_cycles_per_frame(length, nframes, with_rx_header=False, **phy_kwargs):
    dut   = NICDatapath(16, 4, with_rx_header, tx_buffer=512, **phy_kwargs)
    times = []
    @passive
    def host():
        # Ideal: a slot is available again as soon as it is reported.
        yield dut.writer._pcie_host_addrs.storage.eq(host_addrs(rx_base, 16))
        yield dut.writer._enable.storage.eq(1)
        yield dut.writer._pending_clear.storage.eq(0xffff)
        yield dut.writer._pending_clear.re.eq(1)
        while True:
            yield
            if (yield dut.writer.irq):
                times.append(dut.phy.cycle)
    def frames():
        while len(times) < nframes:
            yield bytes(length)
    def bench():
        for _ in range(10):
            yield
        yield from mac_send(dut.interface.sink, frames(), gap=lambda length: 2)
    run_simulation(dut, [bench(), dut.phy.generator(), host()])
    return cycles_per_frame(times, nframes)

# Cycles per frame of the link itself (500 MB/s, 8 + 12 bytes per TLP, 256-byte payloads): 21 for 64
# bytes, 138 for 512 and 410 for 1514, 9 more with the RX header.
@pytest.mark.parametrize("length, nframes, tx_max, rx_max, rx_header_max", [
    (  64,  60,  75,  22,  31),
    ( 512,  20, 140, 140, 149),
    (1514,  10, 415, 415, 424),
])
def test_throughput_pcie_gen2_x1(length, nframes, tx_max, rx_max, rx_header_max):
    results = [
        ("TX",          tx_cycles_per_frame(length, nframes),                      tx_max),
        ("RX",          rx_cycles_per_frame(length, nframes),                      rx_max),
        ("RX (header)", rx_cycles_per_frame(length, nframes, with_rx_header=True), rx_header_max),
    ]
    for name, cycles, cycles_max in results:
        print(f"{name:11s} {length:4d} bytes: {cycles:6.1f} cycles/frame, {length/cycles:.2f} Gb/s at 125 MHz")
    for _, cycles, cycles_max in results:
        assert cycles <= cycles_max
