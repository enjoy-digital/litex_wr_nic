#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Exercise the NIC packet SRAMs with models of the MAC streams and of the PCIe DMAs."""

import random

import pytest

from migen import run_simulation
from migen.sim import passive

from litex_wr_nic.gateware.nic.ring_sram import LiteEthMACSRAM, LiteEthMACSRAMReader, LiteEthMACSRAMWriter

# Helpers ------------------------------------------------------------------------------------------

def frame(length, seed=0):
    return random.Random(1000*seed + length).randbytes(length)

def host_addrs(addrs):
    """CSR value: slot 0 at the lowest CSR address (most significant word)."""
    return sum(addr << 32*(len(addrs) - 1 - i) for i, addr in enumerate(addrs))

def wait(condition, timeout=2000):
    for _ in range(timeout):
        if (yield from condition()):
            return
        yield
    raise AssertionError("Timeout")

def pulse(csr, value):
    yield csr.storage.eq(value)
    yield csr.re.eq(1)
    yield
    yield csr.re.eq(0)

def send(sink, payload, errors=None, gaps=False):
    """MAC -> Writer. Without gaps, the frames sent one after the other are back to back."""
    for beat, offset in enumerate(range(0, len(payload), 8)):
        tail = payload[offset:offset + 8]
        yield sink.valid.eq(1)
        yield sink.data.eq(int.from_bytes(tail, "little"))
        yield sink.be.eq((1 << len(tail)) - 1)
        yield sink.last.eq(offset + 8 >= len(payload))
        yield sink.error.eq((errors or {}).get(beat, 0))
        yield
        assert (yield sink.ready)
        if gaps:
            # A bubble must not affect the packet's length or error state.
            yield sink.valid.eq(0)
            yield sink.error.eq(0xff)
            yield
    yield sink.valid.eq(0)
    yield sink.error.eq(0)

class DMAWriterModel:
    """LitePCIeDMAWriter: takes the data of its descriptors in order, IRQ after each one."""
    def __init__(self, dut, stall=0, seed=0):
        self.dut    = dut
        self.stall  = stall
        self.hold   = False # No data accepted.
        self.memory = {}
        self.descs  = []
        self.random = random.Random(seed)

    def read(self, address, length):
        return bytes(self.memory.get(address + i, 0xaa) for i in range(length))

    @passive
    def generator(self):
        desc, source = self.dut.desc, self.dut.source
        while True:
            yield desc.ready.eq(0)
            yield self.dut.done.eq(0)
            yield
            if not (yield desc.valid):
                continue
            address, length, irq_disable = (yield desc.address), (yield desc.length), (yield desc.irq_disable)
            assert address%8 == 0 and length%16 == 0 and length > 0
            self.descs.append((address, length))
            while length:
                if self.hold or self.random.random() < self.stall:
                    yield source.ready.eq(0)
                    yield
                    continue
                yield source.ready.eq(1)
                yield
                if (yield source.valid):
                    for i, byte in enumerate((yield source.data).to_bytes(8, "little")):
                        self.memory[address + i] = byte
                    address += 8
                    length  -= 8
            yield source.ready.eq(0)
            yield desc.ready.eq(1)
            yield self.dut.done.eq(not irq_disable)
            yield

# Writer (RX) --------------------------------------------------------------------------------------

@pytest.mark.parametrize("with_header", [False, True])
@pytest.mark.parametrize("nslots",      [1, 3, 4])
def test_writer_frames(with_header, nslots):
    # Every tail size and slot boundaries, compared in host memory, slots used in ring order.
    dut     = LiteEthMACSRAMWriter(depth=8, nslots=nslots, with_header=with_header)
    dma     = DMAWriterModel(dut, stall=0.2)
    addrs   = [0x1000*(i + 1) for i in range(nslots)]
    offset  = 16 if with_header else 0
    lengths = [*range(1, 18), 31, 32, 33, *range(56, 65)]
    irqs    = []

    @passive
    def count_irqs():
        while True:
            yield
            if (yield dut.irq):
                irqs.append((yield dut._pending_slots.status))

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs(addrs))
        yield dut._enable.storage.eq(1)
        for _ in range(4):
            yield
        for n, length in enumerate(lengths):
            slot = n % nslots
            yield from send(dut.sink, frame(length), gaps=n % 2)
            def pending():
                return (yield dut._pending_slots.status) != 0
            yield from wait(pending)
            assert (yield dut._pending_slots.status) == 1 << slot
            assert ((yield dut._pending_length.status) >> 32*(nslots - 1 - slot)) & 0xffffffff == length
            assert dma.read(addrs[slot] + offset, length) == frame(length)
            if with_header:
                header = dma.read(addrs[slot], 16)
                assert header == length.to_bytes(2, "little") + b"\x01\x00" + n.to_bytes(4, "little") + bytes(8)
                # The header is written last.
                assert dma.descs[-1] == (addrs[slot], 16)
                assert dma.descs[-2] == (addrs[slot] + 16, 16*((length + 15)//16))
            else:
                assert dma.descs[-1] == (addrs[slot], 16*((length + 15)//16))
            yield from pulse(dut._pending_clear, 1 << slot)
            yield
            yield
            assert (yield dut._pending_slots.status) == 0
        assert (yield dut._errors.status) == 0
        assert len(irqs) == len(lengths) and all(irqs)

    run_simulation(dut, [bench(), dma.generator(), count_irqs()])


def test_writer_pending_only_when_transfer_done():
    # The host polls the pending slots: a slot must not be reported while its DMA to host memory is
    # still running (the host would read a partial frame), also with the next frames queued.
    dut   = LiteEthMACSRAMWriter(depth=8, nslots=4)
    dma   = DMAWriterModel(dut)
    addrs = [0x1000, 0x2000, 0x3000, 0x4000]

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs(addrs))
        yield dut._enable.storage.eq(1)
        for _ in range(4):
            yield
        dma.hold = True
        for n in range(3):
            yield from send(dut.sink, frame(64, n))
        for _ in range(100):
            yield
            assert (yield dut._pending_slots.status) == 0
        dma.hold = False
        reported = 0
        for _ in range(100):
            yield
            pending = (yield dut._pending_slots.status)
            assert pending in [0b000, 0b001, 0b011, 0b111] and pending >= reported
            reported = pending
            for n in range(3):
                if pending & (1 << n):
                    assert dma.read(addrs[n], 64) == frame(64, n)
        assert reported == 0b111

    run_simulation(dut, [bench(), dma.generator()])


@pytest.mark.parametrize("with_header", [False, True])
def test_writer_slot_reused_while_stalled(with_header):
    # A SRAM slot is free once its last word is read, but this word can wait for the PCIe DMA: the
    # next frame written in the same slot must not change it.
    dut    = LiteEthMACSRAMWriter(depth=8, nslots=1, with_header=with_header)
    dma    = DMAWriterModel(dut, stall=0.98) # A word every 50 cycles: a frame is received in less.
    offset = 16 if with_header else 0
    frames = [frame(length, 1) for length in (64, 64, 16, 32, 48, 64, 1, 64)]
    checks = []

    @passive
    def driver():
        while True:
            yield
            if (yield dut._pending_slots.status):
                n = len(checks)
                checks.append(dma.read(0x1000 + offset, len(frames[n])) == frames[n])
                yield from pulse(dut._pending_clear, 1)
                yield
                yield

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000]))
        yield dut._enable.storage.eq(1)
        for _ in range(4):
            yield
        for data in frames:
            # As soon as the SRAM slot is free.
            while (yield dut.stat_fifo.source.valid):
                yield
            yield from send(dut.sink, data)
            for _ in range(5): # Until it is in stat_fifo.
                yield
        def done():
            return len(checks) == len(frames)
            yield
        yield from wait(done, timeout=10000)
        assert all(checks)
        assert (yield dut._errors.status) == 0

    run_simulation(dut, [bench(), driver(), dma.generator()])


def test_writer_slot_exhaustion_counts_drops_and_keeps_order():
    # 2 host slots + 2 SRAM slots: the next frames are dropped and counted.
    dut   = LiteEthMACSRAMWriter(depth=8, nslots=2, with_header=True)
    dma   = DMAWriterModel(dut)
    addrs = [0x1000, 0x2000]

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs(addrs))
        yield dut._enable.storage.eq(1)
        for _ in range(4):
            yield
        for n in range(4):
            yield from send(dut.sink, frame(60, n))
            for _ in range(50):
                yield
        for length in (60, 4, 60):
            yield from send(dut.sink, frame(length, 9)) # Back to back.
        for _ in range(50):
            yield
        assert (yield dut._pending_slots.status) == 0b11
        assert (yield dut._errors.status) == 3
        for n in range(4):
            slot = n % 2
            assert dma.read(addrs[slot] + 16, 60) == frame(60, n)
            assert dma.read(addrs[slot] + 4,  4) == n.to_bytes(4, "little")
            # Only the next slot of the ring is used: clearing it is needed.
            yield from pulse(dut._pending_clear, 1 << slot)
            for _ in range(50):
                yield
        assert (yield dut._pending_slots.status) == 0b00
        # Working again.
        yield from send(dut.sink, frame(60, 5))
        for _ in range(50):
            yield
        assert (yield dut._pending_slots.status) == 0b01
        assert dma.read(addrs[0] + 16, 60) == frame(60, 5)
        assert (yield dut._errors.status) == 3

    run_simulation(dut, [bench(), dma.generator()])


def test_writer_errors_and_oversize():
    dut   = LiteEthMACSRAMWriter(depth=8, nslots=4)
    dma   = DMAWriterModel(dut)
    cases = [
        # length, errors, accepted, counted.
        (17, {0: 0x01}, False, False),
        (17, {1: 0x01}, False, False),
        (17, {2: 0x01}, False, False),
        (17, {2: 0x80}, True,  False), # Error in the padding: ignored.
        (64, {},        True,  False),
        (65, {},        False, True),  # Does not fit.
        (99, {},        False, True),
        ( 4, {0: 0x01}, False, False),
        (17, {},        True,  False),
    ]

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000, 0x2000, 0x3000, 0x4000]))
        yield dut._enable.storage.eq(1)
        for _ in range(4):
            yield
        for length, errors, _, _ in cases:
            yield from send(dut.sink, frame(length), errors) # Back to back.
        for _ in range(100):
            yield
        accepted = [length for length, _, accepted, _ in cases if accepted]
        assert (yield dut._pending_slots.status) == (1 << len(accepted)) - 1
        for n, length in enumerate(accepted):
            assert dma.read(0x1000*(n + 1), length) == frame(length)
        assert (yield dut._errors.status) == sum(counted for _, _, _, counted in cases)

    run_simulation(dut, [bench(), dma.generator()])


def test_writer_disable_restarts_ring():
    dut = LiteEthMACSRAMWriter(depth=8, nslots=4, with_header=True)
    dma = DMAWriterModel(dut)

    def idle(n=60):
        for _ in range(n):
            yield

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000, 0x2000, 0x3000, 0x4000]))
        # Disabled: nothing received, a frame in progress when enabled neither.
        yield from send(dut.sink, frame(64, 1))
        for offset in range(0, 64, 8):
            yield dut._enable.storage.eq(offset >= 16)
            yield dut.sink.valid.eq(1)
            yield dut.sink.be.eq(0xff)
            yield dut.sink.last.eq(offset == 56)
            yield
        yield dut.sink.valid.eq(0)
        yield from idle()
        assert (yield dut._pending_slots.status) == 0
        assert (yield dut._errors.status) == 0
        # One frame pending, one being written, one waiting for its data to be read.
        yield from send(dut.sink, frame(64, 2))
        yield from idle()
        assert (yield dut._pending_slots.status) == 0b001
        dma.hold = True
        for _ in range(3):
            yield from send(dut.sink, frame(64, 3))
        yield from idle()
        yield dut._enable.storage.eq(0)
        yield from idle()
        # Not zero while the host slots are still being written.
        assert (yield dut._pending_slots.status) & 0b010
        dma.hold = False
        yield from idle(200)
        assert (yield dut._pending_slots.status) == 0
        ndescs = len(dma.descs)
        yield from idle()
        assert len(dma.descs) == ndescs
        # Restarts from slot 0 and sequence 0.
        yield dut._enable.storage.eq(1)
        yield from idle(4)
        yield from send(dut.sink, frame(33, 4))
        yield from idle()
        assert (yield dut._pending_slots.status) == 0b0001
        assert dma.read(0x1000, 8) == bytes([33, 0, 1, 0, 0, 0, 0, 0])
        assert dma.read(0x1010, 33) == frame(33, 4)

    run_simulation(dut, [bench(), dma.generator()])

# Reader (TX) --------------------------------------------------------------------------------------

class DMAReaderModel:
    """LitePCIeDMAReader: queues its descriptors, data in order with a latency."""
    def __init__(self, dut, memory, latency=20, stall=0, seed=0):
        self.dut     = dut
        self.memory  = memory
        self.latency = latency
        self.stall   = stall
        self.hold    = False
        self.queue   = []
        self.descs   = []
        self.words   = 0
        self.random  = random.Random(seed)

    @passive
    def requests(self):
        cycle = 0
        yield self.dut.desc.ready.eq(1)
        while True:
            yield
            cycle += 1
            if (yield self.dut.desc.valid):
                address, length = (yield self.dut.desc.address), (yield self.dut.desc.length)
                assert length%8 == 0 and length > 0
                self.descs.append((address, length))
                self.queue.append((self.latency, address, length))

    @passive
    def data(self):
        sink = self.dut.sink
        while True:
            if self.hold or not self.queue:
                yield
                continue
            latency, address, length = self.queue.pop(0)
            for _ in range(latency):
                yield
            for offset in range(0, length, 8):
                while self.hold or self.random.random() < self.stall:
                    yield
                word = self.memory.get(address, b"")[offset:offset + 8].ljust(8, b"\0")
                yield sink.valid.eq(1)
                yield sink.data.eq(int.from_bytes(word, "little"))
                yield sink.last.eq(offset + 8 == length)
                yield
                assert (yield sink.ready)
                self.words += 1
                yield sink.valid.eq(0)

class MACModel:
    """Receives the frames, a word every ``stall`` cycles."""
    def __init__(self, dut, stall=0):
        self.dut    = dut
        self.stall  = stall
        self.hold   = False
        self.frames = []

    @passive
    def generator(self):
        source, current, cycle, stalled = self.dut.source, b"", 0, None
        while True:
            yield source.ready.eq(not self.hold and (not self.stall or cycle % self.stall == 0))
            yield
            cycle += 1
            valid = (yield source.valid)
            ready = (yield source.ready)
            beat  = ((yield source.data), (yield source.be), (yield source.last))
            if stalled is not None:
                assert valid and beat == stalled
            elif current and not self.stall and not self.hold:
                assert valid # No gap in a frame.
            stalled = beat if valid and not ready else None
            if valid and ready:
                assert (yield source.error) == 0
                nbytes   = beat[1].bit_length()
                assert beat[1] == (1 << nbytes) - 1 and (beat[2] or nbytes == 8)
                current += beat[0].to_bytes(8, "little")[:nbytes]
                if beat[2]:
                    self.frames.append(current)
                    current = b""

def start(dut, slot, length):
    yield dut._slot.storage.eq(slot)
    yield dut._length.storage.eq(length)
    yield dut._start.re.eq(1)
    yield
    yield dut._start.re.eq(0)

@pytest.mark.parametrize("stall",  [False, True])
@pytest.mark.parametrize("nslots", [1, 3, 4])
def test_reader_frames(stall, nslots):
    dut     = LiteEthMACSRAMReader(depth=8, nslots=nslots)
    lengths = [*range(1, 18), 31, 32, 33, *range(56, 65)]
    frames  = [frame(length) for length in lengths]
    addrs   = [0x1000*(i + 1) for i in range(nslots)]
    memory  = {}
    dma     = DMAReaderModel(dut, memory, stall=0.3 if stall else 0)
    mac     = MACModel(dut, stall=4 if stall else 0)
    irqs    = []

    @passive
    def count_irqs():
        while True:
            yield
            if (yield dut.irq):
                irqs.append((yield dut._pending_slots.status))

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs(addrs))
        for n, length in enumerate(lengths):
            # As the driver: wait for ready, then use the next slot.
            def ready():
                return (yield dut._ready.status)
            yield from wait(ready)
            slot = n % nslots
            pending = (yield dut._pending_slots.status)
            assert bool(pending & (1 << slot)) == (n >= nslots) # The slot's previous frame is done.
            yield from pulse(dut._pending_clear, 1 << slot)
            yield
            memory[addrs[slot]] = frames[n]
            yield from start(dut, slot, length)
            yield
        def done():
            return len(mac.frames) == len(frames) and (yield dut._level.status) == 0
        yield from wait(done)
        assert mac.frames == frames
        assert len(irqs) == len(frames) and all(irqs)
        assert dma.descs == [(addrs[n % nslots], 8*((length + 7)//8)) for n, length in enumerate(lengths)]

    run_simulation(dut, [bench(), dma.requests(), dma.data(), mac.generator(), count_irqs()])


def test_reader_prefetch_and_level():
    # The next slots are fetched while the MAC is stalled on the first frame, a frame is not sent
    # before it is completely fetched.
    dut    = LiteEthMACSRAMReader(depth=8, nslots=4)
    frames = [frame(64, n) for n in range(4)]
    dma    = DMAReaderModel(dut, {0x1000*(n + 1): frames[n] for n in range(4)})
    mac    = MACModel(dut)

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000, 0x2000, 0x3000, 0x4000]))
        mac.hold = True
        for n in range(4):
            assert (yield dut._ready.status) == 1
            assert (yield dut._level.status) == n
            yield from start(dut, n, 64)
            yield
        for _ in range(20):
            yield
        assert len(dma.descs) == 4 # Requests queued back to back.
        assert (yield dut._ready.status) == 0
        # Ignored: not ready.
        yield from start(dut, 0, 8)
        for _ in range(200):
            yield
        assert dma.words == 4*8 and len(dma.descs) == 4
        assert (yield dut._pending_slots.status) == 0
        dma.hold = True # Everything is already in the SRAM.
        mac.hold = False
        for _ in range(60):
            yield
        assert mac.frames == frames
        assert (yield dut._pending_slots.status) == 0b1111
        assert (yield dut._level.status) == 0
        # Partially fetched: not sent.
        yield from start(dut, 0, 64)
        for _ in range(100):
            yield
            assert not (yield dut.source.valid)

    run_simulation(dut, [bench(), dma.requests(), dma.data(), mac.generator()])


def test_reader_slot_reused_while_stalled():
    # A slot is done once its last word is read, but this word can wait for the MAC: the next frame
    # written in the same slot must not change it.
    dut    = LiteEthMACSRAMReader(depth=8, nslots=1)
    frames = [frame(length, 1) for length in (64, 64, 8, 16, 24, 32, 40, 64, 1, 64)]
    memory = {}
    dma    = DMAReaderModel(dut, memory, latency=1)
    mac    = MACModel(dut, stall=60) # A word every 60 cycles: a frame is fetched in less.

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000]))
        for data in frames:
            def ready():
                return (yield dut._ready.status)
            yield from wait(ready)
            memory[0x1000] = data
            yield from start(dut, 0, len(data))
            yield
        def done():
            return len(mac.frames) == len(frames)
            yield
        yield from wait(done, timeout=10000)
        assert mac.frames == frames

    run_simulation(dut, [bench(), dma.requests(), dma.data(), mac.generator()])


def test_reader_zero_length():
    # Not a valid frame: must neither be a 4KB read nor stall the next ones.
    dut = LiteEthMACSRAMReader(depth=8, nslots=2)
    dma = DMAReaderModel(dut, {0x1000: frame(8), 0x2000: frame(20)})
    mac = MACModel(dut)

    def bench():
        yield dut._pcie_host_addrs.storage.eq(host_addrs([0x1000, 0x2000]))
        yield from start(dut, 0, 0)
        yield from start(dut, 1, 20)
        for _ in range(100):
            yield
        assert dma.descs == [(0x1000, 8), (0x2000, 24)]
        assert mac.frames == [frame(8), frame(20)]

    run_simulation(dut, [bench(), dma.requests(), dma.data(), mac.generator()])

# Events -------------------------------------------------------------------------------------------

status_addr = 0x8000

class EventsBench:
    """Both SRAMs with the events, and the DMA/MAC models."""
    def __init__(self, nslots=4, sys_clk_freq=10e6):
        self.dut    = LiteEthMACSRAM(8, nslots, nslots, with_rx_header=True, with_events=True, sys_clk_freq=sys_clk_freq)
        self.events = self.dut.events
        self.rx_dma = DMAWriterModel(self.dut.writer)
        self.memory = {0x1000*(i + 1): frame(64, i) for i in range(nslots)}
        self.tx_dma = DMAReaderModel(self.dut.reader, self.memory)
        self.mac    = MACModel(self.dut.reader)
        self.cycle  = 0
        self.irqs   = {"rx": [], "tx": []} # Cycles.

    @passive
    def monitor(self):
        while True:
            yield
            self.cycle += 1
            for name, irq in [("rx", self.dut.rx_irq), ("tx", self.dut.tx_irq)]:
                if (yield irq):
                    self.irqs[name].append(self.cycle)

    def enable(self, events=1, usecs=0, frames=0):
        addrs = host_addrs([0x1000*(i + 1) for i in range(4)])
        yield self.dut.writer._pcie_host_addrs.storage.eq(addrs)
        yield self.dut.reader._pcie_host_addrs.storage.eq(addrs)
        yield self.events._status_addr.storage.eq(status_addr)
        yield self.events._rx_usecs.storage.eq(usecs)
        yield self.events._rx_frames.storage.eq(frames)
        yield self.events._enable.storage.eq(events)
        yield self.dut.writer._enable.storage.eq(1)
        yield from self.idle(4)

    def idle(self, n=60):
        for _ in range(n):
            yield

    def tx(self, slot, length=64):
        yield from pulse(self.dut.reader._command, (slot << 16) | length)

    def tx_status(self):
        return int.from_bytes(self.rx_dma.read(status_addr, 4), "little")

    def run(self, bench):
        run_simulation(self.dut, [bench, self.monitor(), self.rx_dma.generator(), self.tx_dma.requests(),
            self.tx_dma.data(), self.mac.generator()])

def test_events_need_header():
    with pytest.raises(ValueError):
        LiteEthMACSRAM(8, 4, 4, with_events=True)

def test_events_disabled():
    # As without the events: an interrupt for each frame, no status.
    b = EventsBench()
    def bench():
        yield from b.enable(events=0)
        yield from pulse(b.events._rx_arm, 0)
        yield from pulse(b.events._tx_arm, 1)
        for n in range(3):
            yield from send(b.dut.sink, frame(60, n))
            yield from b.tx(n)
            yield from b.idle(100)
        assert len(b.irqs["rx"]) == 3 and len(b.irqs["tx"]) == 3
        assert status_addr not in b.rx_dma.memory
    b.run(bench())

def test_events_rx_arm():
    b = EventsBench()
    def bench():
        yield from b.enable()
        irqs = b.irqs["rx"]
        # Not requested.
        yield from send(b.dut.sink, frame(60, 0))
        yield from b.idle()
        assert len(irqs) == 0
        # Requested for a frame already written: at once, only once.
        yield from pulse(b.events._rx_arm, 0)
        yield from b.idle()
        assert len(irqs) == 1
        yield from send(b.dut.sink, frame(60, 1))
        yield from b.idle()
        assert len(irqs) == 1
        # The driver has not seen the frames: it only has to ask again.
        for n in range(2, 5):
            yield from pulse(b.events._rx_arm, 1)
            yield from b.idle()
            assert len(irqs) == n
        # Requested for the next frame: once it is written.
        yield from pulse(b.events._rx_arm, 2)
        yield from b.idle()
        assert len(irqs) == 4
        b.rx_dma.hold = True
        yield from send(b.dut.sink, frame(60, 2))
        yield from b.idle()
        assert len(irqs) == 4
        b.rx_dma.hold = False
        while len(irqs) == 4:
            yield
        assert b.rx_dma.read(0x3004, 4) == (2).to_bytes(4, "little")
        yield from b.idle()
        assert len(irqs) == 5
    b.run(bench())

def test_events_rx_moderation():
    b = EventsBench(sys_clk_freq=10e6)
    def bench():
        yield from b.enable(usecs=20, frames=3)
        irqs = b.irqs["rx"]
        # After the delay.
        yield from pulse(b.events._rx_arm, 0)
        yield from send(b.dut.sink, frame(60, 0))
        start = b.cycle
        yield from b.idle(300)
        assert len(irqs) == 1 and 190 <= irqs[0] - start <= 240
        # Or as soon as enough frames are waiting.
        yield from pulse(b.events._rx_arm, 1)
        for n in range(1, 4):
            assert len(irqs) == 1
            yield from send(b.dut.sink, frame(60, n))
            yield from b.idle(40)
        assert len(irqs) == 2 and irqs[1] - start < 500
    b.run(bench())

def test_events_tx():
    b = EventsBench()
    def bench():
        yield from b.enable()
        yield from b.idle()
        assert b.tx_status() == 0 # Written when enabled.
        irqs = b.irqs["tx"]
        for n in range(4):
            yield from b.tx(n)
            yield
        yield from pulse(b.events._tx_arm, 3)
        while not irqs:
            yield
        assert b.tx_status() >= 3 # In the host memory before the interrupt.
        yield from b.idle(100)
        assert b.tx_status() == 4 and len(irqs) == 1
        assert b.mac.frames == [frame(64, n) for n in range(4)]
        # Already reached.
        yield from pulse(b.events._tx_arm, 4)
        yield from b.idle()
        assert len(irqs) == 2
        yield from pulse(b.events._tx_arm, 5)
        yield from b.idle()
        assert len(irqs) == 2
        # RX frames always waiting: the status is still written. It does not count as a frame.
        yield from b.tx(0)
        for n in range(4):
            yield from send(b.dut.sink, frame(64, n))
        yield from b.idle(200)
        assert len(irqs) == 3 and b.tx_status() == 5
        for n in range(4):
            assert b.rx_dma.read(0x1000*(n + 1) + 4, 4)   == n.to_bytes(4, "little")
            assert b.rx_dma.read(0x1000*(n + 1) + 16, 64) == frame(64, n)
        assert (yield b.dut.writer._pending_slots.status) == 0b1111
        assert (yield b.events._tx_count.status) == 5
    b.run(bench())

def test_events_restart():
    b = EventsBench()
    def bench():
        yield from b.enable()
        for n in range(3):
            yield from send(b.dut.sink, frame(60, n))
        yield from b.tx(0)
        yield from b.idle(200)
        yield from pulse(b.events._rx_arm, 3)
        yield from pulse(b.events._tx_arm, 2)
        # Stopped with a status being written: reported in the pending slots.
        yield from b.tx(1)
        while not (yield b.dut.writer.status.valid):
            yield
        b.rx_dma.hold = True
        yield from b.idle()
        yield b.dut.writer._enable.storage.eq(0)
        yield from b.idle(4)
        assert (yield b.dut.writer._pending_slots.status) & 1
        yield from pulse(b.dut.writer._pending_clear, 0xf)
        yield from b.idle(4)
        assert (yield b.dut.writer._pending_slots.status) == 0b0001
        b.rx_dma.hold = False
        yield from b.idle()
        assert (yield b.dut.writer._pending_slots.status) == 0
        # No status while disabled.
        ndescs = len(b.rx_dma.descs)
        yield from b.tx(2)
        yield from b.idle(100)
        assert len(b.rx_dma.descs) == ndescs
        b.irqs["rx"].clear()
        # The requests of before are not for the new sequence numbers.
        yield b.dut.writer._enable.storage.eq(1)
        yield from b.idle()
        assert b.tx_status() == 3
        yield from send(b.dut.sink, frame(60, 7))
        yield from b.idle()
        assert b.irqs["rx"] == []
        yield from pulse(b.events._rx_arm, 0)
        yield from b.idle()
        assert len(b.irqs["rx"]) == 1
        assert b.rx_dma.read(0x1000, 8) == bytes([60, 0, 1, 0, 0, 0, 0, 0])
    b.run(bench())
