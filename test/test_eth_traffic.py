#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Frame generator and checker at the PHY interface (eth_traffic), against zlib's CRC and a model line."""

import importlib.util
import random
import sys
import zlib

from pathlib import Path
from types import SimpleNamespace

import pytest

from migen import *
from migen.sim import passive, run_simulation

from litex.gen import *

from litex.soc.interconnect import stream

from liteeth.common import eth_phy_description

from litex_wr_nic.gateware.eth_traffic import (EthTrafficChecker, EthTrafficGenerator,
    _Command, _Counters, add_traffic_tester)

from verilog_replay import endpoint_outputs, replay_on_verilog

PREAMBLE = [0x55]*7 + [0xd5]

# Helpers ------------------------------------------------------------------------------------------

def _fcs(data):
    return list(zlib.crc32(bytes(data)).to_bytes(4, "little"))

def _words(frame):
    return [frame[n:n + 8] for n in range(0, len(frame), 8)]

def _prbs31(sequence, nbytes):
    state = (sequence & 0xffff) | ((~sequence & 0x7fff) << 16)
    bits  = []
    for _ in range(8*nbytes):
        bit   = ((state >> 30) ^ (state >> 27)) & 1
        state = ((state << 1) & 0x7fffffff) | bit
        bits.append(bit)
    return [sum(bits[8*n + i] << i for i in range(8)) for n in range(nbytes)]

def _u32(data, offset):
    return int.from_bytes(bytes(data[offset:offset + 4]), "little")

def _test_frame(sequence, length, flags=0, timestamp=0, echo=0, echo_delay=0):
    """Frame of a generator, with its FCS."""
    frame  = [2, 0, 0, 0, 0, 1, 2, 0, 0, 0, 0, 0, 0x88, 0xb5, 0x4c, 0x58]
    for value in (sequence, flags, timestamp, echo, echo_delay, 0):
        frame += list(value.to_bytes(4, "little"))
    frame += _prbs31(sequence, 1518)
    frame  = frame[:length - 4]
    return frame + _fcs(frame)

@passive
def _collect(source, frames, prng, activity, gaps=None):
    """Frames taken from a source; gaps: cycles without a word in a frame."""
    frame = None
    while True:
        yield source.ready.eq(prng.random() < activity)
        yield
        if (yield source.valid):
            if (yield source.ready):
                assert (yield source.first) == (frame is None)
                data, be = (yield source.data), (yield source.be)
                nbytes   = bin(be).count("1")
                assert be == 2**nbytes - 1 and nbytes
                frame = (frame or []) + list(data.to_bytes(8, "little")[:nbytes])
                if (yield source.last):
                    frames.append(frame)
                    frame = None
                else:
                    assert nbytes == 8
        elif frame is not None and gaps is not None:
            gaps.append(len(frames))

def _check(frame, sequence, length):
    assert frame[:8] == PREAMBLE
    frame = frame[8:]
    assert len(frame) == length
    assert frame == _test_frame(sequence, length, *[_u32(frame, n) for n in (20, 24, 28, 32)])

# Generator ----------------------------------------------------------------------------------------

@pytest.mark.parametrize("activity", [1, 64/66, 0.5, 0.2])
@pytest.mark.parametrize("length_min, length_max", [(64, 64), (64, 90), (1518, 1518), (1500, 1510)])
def test_generator_frames(length_min, length_max, activity):
    """Content, FCS and lengths; no gap in a frame, whatever the PHY's rate."""
    dut    = EthTrafficGenerator()
    frames = []
    gaps   = []
    n      = 60 if length_max < 100 else 14
    def main():
        yield dut.length_min.eq(length_min)
        yield dut.length_max.eq(length_max)
        yield dut.output_idle.eq(1)
        for _ in range(10):
            yield
        yield dut.enable.eq(1)
        while len(frames) < n:
            yield
        yield dut.enable.eq(0)
        while (yield dut.active):
            yield
        count = len(frames)
        for _ in range(200):
            yield
        assert len(frames) == count # It stops after a whole frame, and active tells when.
        assert not (yield dut.source.valid)
    run_simulation(dut, [main(), _collect(dut.source, frames, random.Random(1), activity, gaps)])
    assert gaps == []
    for sequence, frame in enumerate(frames):
        _check(frame, sequence, length_min + sequence % (length_max - length_min + 1))

@pytest.mark.parametrize("length", [64, 65, 1518])
@pytest.mark.parametrize("gap", [0, 1, 2, 50])
def test_generator_rate(length, gap):
    """Cycles per frame: the preamble, the words and the gap (tools/eth_traffic.py computes the gap for a
    rate from it)."""
    dut    = EthTrafficGenerator()
    starts = []
    def main():
        yield dut.length_min.eq(length)
        yield dut.length_max.eq(length)
        yield dut.gap.eq(gap)
        yield dut.source.ready.eq(1)
        for _ in range(10):
            yield
        yield dut.enable.eq(1)
        for cycle in range(2500):
            if (yield dut.source.valid) and (yield dut.source.first):
                starts.append(cycle)
            yield
    run_simulation(dut, main())
    periods = {b - a for a, b in zip(starts, starts[1:])}
    assert periods == {1 + (length + 7)//8 + gap}

@pytest.mark.parametrize("length, gap", [(64, 1), (64, 60), (1518, 1), (1518, 40), (1518, 400)])
def test_generator_rate_slow_phy(length, gap):
    """A word every other cycle at most (Artix-7): the gap is after the time that the PHY takes."""
    dut    = EthTrafficGenerator(cycles_per_word=2)
    starts = []
    def main():
        yield dut.length_min.eq(length)
        yield dut.length_max.eq(length)
        yield dut.gap.eq(gap)
        for _ in range(10):
            yield
        yield dut.enable.eq(1)
        for cycle in range(6000):
            yield dut.source.ready.eq(cycle % 2 == 0 and cycle % 66 != 0)
            yield
            if (yield dut.source.valid) and (yield dut.source.first) and (yield dut.source.ready):
                starts.append(cycle)
    run_simulation(dut, main())
    starts = starts[5:]
    mean   = (starts[-1] - starts[0])/(len(starts) - 1)
    assert abs(mean - max(2*(1 + (length + 7)//8) + gap, 2*(1 + (length + 7)//8)*33/32)) < 0.7

# Checker ------------------------------------------------------------------------------------------

def _receive(dut, frames, prng, idle=0.0, gap=1, errors=()):
    """Words of the frames (with their preamble)."""
    for n, frame in enumerate(frames):
        words = _words(frame)
        for i, word in enumerate(words):
            while prng.random() < idle:
                yield dut.valid.eq(0)
                yield
            yield dut.valid.eq(1)
            yield dut.first.eq(i == 0)
            yield dut.last.eq(i == len(words) - 1)
            yield dut.data.eq(int.from_bytes(bytes(word), "little"))
            yield dut.be.eq(2**len(word) - 1)
            yield dut.error.eq(0xff if (n, i) in errors else 0)
            yield
        yield dut.valid.eq(0)
        for _ in range(gap):
            yield
    for _ in range(20):
        yield

@pytest.mark.parametrize("idle, gap", [(0, 0), (0, 1), (0.5, 1), (0.1, 3)])
def test_checker_counts(idle, gap):
    prng    = random.Random(2)
    dut     = EthTrafficChecker()
    frames  = []
    counts  = dict(frames=0, bytes=0, missing=0, late=0, errors=0, others=0)
    phy_errors = set()
    sequence = 1234
    expected = None
    for n in range(300):
        length = prng.choice([64, 65, 66, 67, 68, 69, 70, 71, 72, 100, prng.randrange(64, 200)])
        kind   = prng.choice(["good"]*4 + ["lost", "flip", "other", "short", "late", "phy"])
        if kind == "lost":
            sequence += prng.randrange(1, 5)
            kind = "good"
        if kind == "late" and expected is None:
            kind = "good"
        number = sequence - 100 if kind == "late" else sequence
        frame  = _test_frame(number, length)
        if kind == "flip":
            bit = prng.randrange(8*length)
            frame[bit//8] ^= 1 << (bit % 8)
        if kind == "other":
            frame = [prng.randrange(256) for _ in range(length - 4)]
            frame += _fcs(frame)
        if kind == "short":
            # 57 bytes and more: 8 words, as the shortest good ones.
            frame = _test_frame(number, prng.choice([prng.randrange(5, 57), prng.randrange(57, 64)]))
        if kind == "phy":
            phy_errors.add((n, prng.randrange(0, 1 + (length + 7)//8)))
        frames.append(PREAMBLE + frame)
        if kind in ["good", "late"]:
            counts["frames"] += 1
            counts["bytes"]  += length
            if kind == "late":
                counts["late"] += 1
            else:
                if expected is not None:
                    counts["missing"] += sequence - expected
                expected = sequence + 1
        else:
            counts["others" if kind == "other" else "errors"] += 1
        if kind != "late":
            sequence += 1
    result = {}
    def main():
        yield from _receive(dut, frames, prng, idle, gap, phy_errors)
        for name in counts:
            result[name] = (yield getattr(dut, name))
    run_simulation(dut, main())
    assert min(counts.values()) > 5
    assert result == counts

def test_checker_sequence_wraps_and_clear():
    dut    = EthTrafficChecker()
    result = []
    def state():
        result.append([(yield dut.frames), (yield dut.missing), (yield dut.late)])
    def main():
        prng = random.Random(3)
        yield from _receive(dut, [PREAMBLE + _test_frame(n % 2**32, 64) for n in range(2**32 - 3, 2**32 + 4)], prng)
        yield from state()
        yield dut.clear.eq(1)
        yield
        yield dut.clear.eq(0)
        yield from _receive(dut, [PREAMBLE + _test_frame(n, 64) for n in [7, 8, 10]], prng)
        yield from state()
    run_simulation(dut, main())
    assert result == [[7, 0, 0], [3, 1, 0]]

# Tester -------------------------------------------------------------------------------------------

class _PHY(LiteXModule):
    """64-bit PHY interface: only the endpoints, the line is in the test."""
    dw       = 64
    linerate = 10.3125e9
    def __init__(self, tx_clk_freq):
        self.tx_clk_freq = tx_clk_freq
        self.sink   = self.line_sink   = stream.Endpoint(eth_phy_description(64))
        self.source = self.line_source = stream.Endpoint(eth_phy_description(64))
        add_traffic_tester(self)

class _Link(LiteXModule):
    """PHYs a and b: b receives on the clock of a, and the other way round."""
    # ps, (period, advance). The clocks of a and b are 320 ppm apart (even periods: Migen takes the half).
    clocks = {"sys": 13332, "tx_a": 6206, "rx_b": (6206, 1700), "tx_b": (6208, 400), "rx_a": (6208, 3100)}
    def __init__(self):
        for name in self.clocks:
            setattr(self, f"cd_{name}", ClockDomain(name))
        self.a = ClockDomainsRenamer({"eth_tx": "tx_a", "eth_rx": "rx_a"})(_PHY(1e12/6206))
        self.b = ClockDomainsRenamer({"eth_tx": "tx_b", "eth_rx": "rx_b"})(_PHY(1e12/6208))

def _line(sink, source, delay, div=1, damage=None, sent=None, whole_frames=True):
    """(eth_tx generator, eth_rx generator) of a line of `delay` cycles; ready one cycle out of `div`, and
    12 bytes or more between frames, as the PHYs."""
    pipe = []
    @passive
    def tx():
        gap, in_frame, tick = 0, False, 0
        while True:
            tick += 1
            yield sink.ready.eq(gap == 0 and tick % div == 0)
            yield
            word = None
            if (yield sink.ready):
                assert (yield sink.valid) or not in_frame or not whole_frames # The PHYs can't send a gap in a frame.
                if (yield sink.valid):
                    word     = [(yield sink.data), (yield sink.be), (yield sink.last)]
                    in_frame = not word[2]
                    if word[2]:
                        gap = 2
                    if sent is not None:
                        sent.append(word)
                    if damage is not None:
                        word = damage(word)
            elif gap:
                gap -= 1
            pipe.append(word)
    @passive
    def rx():
        while len(pipe) < delay:
            yield
        while True:
            word = pipe.pop(0) if pipe else None
            yield source.valid.eq(word is not None)
            if word is not None:
                yield source.data.eq(word[0])
                yield source.be.eq(word[1])
                yield source.last.eq(word[2])
            yield
    return tx(), rx()

def _run(dut, main, delays=(40, 60), others={}, **kwargs):
    a_b = _line(dut.a.line_sink, dut.b.line_source, delays[0], **kwargs)
    b_a = _line(dut.b.line_sink, dut.a.line_source, delays[1], div=kwargs.get("div", 1), whole_frames=kwargs.get("whole_frames", True))
    generators = {"sys": [main], "tx_a": [a_b[0]], "rx_b": [a_b[1]], "tx_b": [b_a[0]], "rx_a": [b_a[1]]}
    for cd, generator in others.items():
        generators[cd].append(generator)
    run_simulation(dut, generators, clocks=dut.clocks)

# The fields are driven directly: only the CSR banks of a SoC connect them to the storage.
def _enable(traffic, tx=0, rx=0):
    yield traffic.control.fields.tx_enable.eq(tx)
    yield traffic.control.fields.rx_enable.eq(rx)

def _command(traffic, field):
    yield getattr(traffic.command.fields, field).eq(1)
    yield
    yield getattr(traffic.command.fields, field).eq(0)

def _counters(traffic):
    yield from _command(traffic, "snapshot")
    for _ in range(3): # Until ready is 0.
        yield
    while (yield traffic.status.fields.tx_ready) + (yield traffic.status.fields.rx_ready) != 2:
        yield
    values = {}
    for name, group in (("tx", traffic.tx), ("rx", traffic.rx)):
        for csr in group.get_csrs():
            values[f"{name}_{csr.name}"] = (yield csr.status)
    return values

def _configure(traffic, length_min=1518, length_max=None, gap=0):
    yield traffic.length.fields.min.eq(length_min)
    yield traffic.length.fields.max.eq(length_max or length_min)
    yield traffic.gap.storage.eq(gap)

def _stop(traffics):
    for traffic in traffics:
        yield from _enable(traffic, tx=0, rx=1)
    for traffic in traffics:
        for _ in range(10):
            yield
        while (yield traffic.status.fields.tx_active):
            yield
    for _ in range(100): # Frames on the line.
        yield

def _start(traffics, **kwargs):
    for traffic in traffics:
        yield from _configure(traffic, **kwargs)
        yield from _enable(traffic, tx=0, rx=1)
    for _ in range(20):
        yield
    for traffic in traffics:
        yield from _command(traffic, "clear")
    for _ in range(20):
        yield
    for traffic in traffics:
        yield from _enable(traffic, tx=1, rx=1)

@pytest.mark.parametrize("length_min, length_max, div", [(64, 64, 1), (64, 100, 2), (1518, 1518, 1)])
def test_full_rate_both_ways(length_min, length_max, div):
    """Each end receives all the frames of the other one, with the line always busy."""
    dut    = _Link()
    result = {}
    def main():
        traffics = [dut.a.traffic, dut.b.traffic]
        yield from _start(traffics, length_min=length_min, length_max=length_max)
        for _ in range(500):
            yield
        # At full rate: words and preambles sent, 2 or 3 cycles of the PHY's gap for each frame.
        first = yield from _counters(dut.a.traffic)
        for _ in range(4000):
            yield
        last  = yield from _counters(dut.a.traffic)
        yield from _stop(traffics)
        result.update(first=first, last=last,
            a=(yield from _counters(dut.a.traffic)), b=(yield from _counters(dut.b.traffic)))
    _run(dut, main(), div=div)
    a, b = result["a"], result["b"]
    for tx, rx in ((a, b), (b, a)):
        assert tx["tx_frames"] == rx["rx_frames"] > (20 if length_min > 1000 else 200)
        assert tx["tx_bytes"]  == rx["rx_bytes"]
        assert [rx[f"rx_{name}"] for name in ("missing_frames", "late_frames", "crc_errors", "other_frames")] == [0]*4
        assert rx["tx_round_trips"] == 0 # Queued: no exact timestamps.
    delta  = {name: result["last"][name] - result["first"][name] for name in a}
    length = delta["tx_bytes"]/delta["tx_frames"]
    words  = 1 + (length + 3.5)/8
    assert delta["tx_cycles"]/delta["tx_frames"] <= (words + 3.6)*div

def test_stop_at_any_time():
    """Whenever the generator is stopped, e.g. just after the start of a frame, all its frames are sent."""
    dut    = _Link()
    result = []
    def main():
        traffic, other = dut.a.traffic, dut.b.traffic
        yield from _configure(traffic, length_min=64, gap=30)
        yield from _enable(other, rx=1)
        for _ in range(20):
            yield
        for n in range(60): # 40 eth_tx cycles per frame, 2.15 per sys cycle.
            yield from _enable(traffic, tx=1, rx=1)
            for _ in range(60 + n):
                yield
            yield from _enable(traffic, tx=0, rx=1)
            for _ in range(60):
                yield
            result.append((yield traffic.status.fields.tx_active))
        sent, received = (yield from _counters(traffic)), (yield from _counters(other))
        result.append(sent["tx_frames"] - received["rx_frames"])
        assert sent["tx_frames"] > 120
    _run(dut, main())
    assert result == [0]*61

def test_commands_with_a_stopped_clock():
    """The commands wait for the clock: no old counters given as new ones."""
    class DUT(LiteXModule):
        def __init__(self):
            self.cd_sys = ClockDomain()
            self.cd_rx  = ClockDomain()
            self.i, self.counter = Signal(), Signal(8, reset=5)
            self.command  = _Command(self.i, "rx")
            self.counters = _Counters("rx", self.command.o, {"value": (self.counter, "Value.")})
            self.pulses   = Signal(8)
            self.sync.rx += self.pulses.eq(self.pulses + self.command.o)
    dut = DUT()
    def pulse():
        yield dut.i.eq(1)
        yield
        yield dut.i.eq(0)
        yield
        yield
    def main():
        yield
        for _ in range(4):
            yield from pulse()
            assert not (yield dut.command.ready)
        for _ in range(400):
            yield
        assert (yield dut.command.ready)
        assert (yield dut.counters.value.status) == 5
        assert (yield dut.pulses) == 1
    # First edge of rx: long after the commands.
    run_simulation(dut, main(), clocks={"sys": 10, "rx": (2000, 900)})

@pytest.mark.parametrize("domain", ["tx_a", "rx_a"])
def test_reset_of_one_side(domain):
    """The round trips resume, and the frames lost in the meantime are counted."""
    dut    = _Link()
    reset  = Signal()
    cd     = getattr(dut, f"cd_{domain}")
    dut.comb += cd.rst.eq(reset)
    result = []
    def main():
        traffics = [dut.a.traffic, dut.b.traffic]
        yield from _start(traffics, length_min=64, gap=100)
        for _ in range(1000):
            yield
        yield reset.eq(1)
        for _ in range(300):
            yield
        yield reset.eq(0)
        for _ in range(500):
            yield
        for traffic in traffics:
            result.append((yield from _counters(traffic)))
        for _ in range(2000):
            yield
        yield from _stop(traffics)
        for traffic in traffics:
            result.append((yield from _counters(traffic)))
    _run(dut, main(), whole_frames=False)
    a0, b0, a, b = result
    for before, after in ((a0, a), (b0, b)):
        assert after["tx_round_trips"] > before["tx_round_trips"] + 20
    if domain == "rx_a":
        assert a["rx_missing_frames"] == b["tx_frames"] - a["rx_frames"] > 0

def test_errors_and_lost_frames():
    dut    = _Link()
    count  = [0, 0]
    def damage(word):
        """Frame 10: a wrong bit; frames 20 and 21: lost."""
        frame    = count[0]
        count[1] += 1
        if word[2]:
            count[0] += 1
            count[1]  = 0
        if frame in [20, 21]:
            return None
        if frame == 10 and count[1] == 7:
            return [word[0] ^ (1 << 33), *word[1:]]
        return word
    result = {}
    def main():
        traffics = [dut.a.traffic, dut.b.traffic]
        yield from _start(traffics, length_min=200, length_max=210)
        for _ in range(3000):
            yield
        yield from _stop(traffics)
        result.update(a=(yield from _counters(dut.a.traffic)), b=(yield from _counters(dut.b.traffic)))
    _run(dut, main(), damage=damage)
    a, b = result["a"], result["b"]
    assert a["tx_frames"] == b["rx_frames"] + 3
    assert (b["rx_missing_frames"], b["rx_crc_errors"], b["rx_late_frames"], b["rx_other_frames"]) == (3, 1, 0, 0)
    assert a["rx_missing_frames"] == a["rx_crc_errors"] == 0

@pytest.mark.parametrize("delays, div", [((40, 60), 1), ((200, 37), 2)])
def test_round_trip(delays, div):
    """The time from the PHY's sink to the other one's source, both ways, with clocks 320 ppm apart."""
    dut    = _Link()
    result = {}
    times  = {}
    @passive
    def watch(name, endpoint):
        """Times of the first words of the frames: at least 20 cycles after the one before."""
        clock         = dut.clocks[name]
        period, early = clock if isinstance(clock, tuple) else (clock, 0)
        times[name]   = []
        cycle, idle   = 0, 0
        while True:
            if (yield endpoint.valid):
                if idle > 20:
                    times[name].append(cycle*period - early)
                idle = 0
            else:
                idle += 1
            cycle += 1
            yield
    def main():
        traffics = [dut.a.traffic, dut.b.traffic]
        yield from _start(traffics, length_min=64, length_max=90, gap=100)
        for _ in range(9000):
            yield
        yield from _stop(traffics)
        result.update(a=(yield from _counters(dut.a.traffic)), b=(yield from _counters(dut.b.traffic)))
    _run(dut, main(), delays=delays, div=div, others={
        "tx_a": watch("tx_a", dut.a.line_sink), "rx_b": watch("rx_b", dut.b.line_source),
        "tx_b": watch("tx_b", dut.b.line_sink), "rx_a": watch("rx_a", dut.a.line_source),
    })
    expected = 0
    for tx, rx in (("tx_a", "rx_b"), ("tx_b", "rx_a")):
        assert len(times[tx]) == len(times[rx]) > 100
        expected += sum(b - a for a, b in zip(times[tx], times[rx]))/len(times[tx])/1000
    for end in (result["a"], result["b"]):
        assert end["tx_round_trips"] > 100
        mean = end["tx_round_trip_sum"]/end["tx_round_trips"]/256
        assert abs(mean - expected) < 1
        assert end["tx_round_trip_min"]/256 <= mean <= end["tx_round_trip_max"]/256
        assert end["tx_round_trip_max"] - end["tx_round_trip_min"] < 256*6.2*(4 + 2*(div - 1))

def test_mac_frames():
    """Without the tests, the MAC and the PHY see each other's frames; enabling and disabling them never
    cuts a frame."""
    dut      = _Link()
    sent     = []
    received = []
    line     = []
    mac_tx, mac_rx = dut.a.sink, dut.b.source
    def frame(n):
        data = [2, 0, 0, 0, 0, n % 256] + [n % 256]*(58 + n % 40)
        return PREAMBLE + data + _fcs(data)
    @passive
    def tx():
        prng = random.Random(5)
        for n in range(10**6):
            words = _words(frame(n))
            for i, word in enumerate(words):
                yield mac_tx.valid.eq(1)
                yield mac_tx.first.eq(i == 0)
                yield mac_tx.last.eq(i == len(words) - 1)
                yield mac_tx.data.eq(int.from_bytes(bytes(word), "little"))
                yield mac_tx.be.eq(2**len(word) - 1)
                yield
                while not (yield mac_tx.ready):
                    yield
            sent.append(n)
            yield mac_tx.valid.eq(0)
            for _ in range(prng.randrange(4)):
                yield
    @passive
    def rx():
        current = []
        while True:
            if (yield mac_rx.valid):
                nbytes   = bin((yield mac_rx.be)).count("1")
                current += list((yield mac_rx.data).to_bytes(8, "little")[:nbytes])
                if (yield mac_rx.last):
                    received.append(current)
                    current = []
            yield
    result = {}
    def main():
        prng = random.Random(6)
        yield from _configure(dut.a.traffic, 70, 80)
        for _ in range(300):
            yield
        result["before"] = len(received)
        for _ in range(12):
            for tx_enable, rx_enable in ((1, 1), (0, 1), (0, 0), (1, 0), (0, 0)):
                yield from _enable(dut.a.traffic, tx=tx_enable)
                yield from _enable(dut.b.traffic, rx=rx_enable)
                for _ in range(prng.randrange(30, 120)):
                    yield
        count = len(received)
        for _ in range(300):
            yield
        result["after"] = len(received) - count
        yield from _command(dut.b.traffic, "snapshot")
        for _ in range(20):
            yield
        result["errors"] = (yield dut.b.traffic.rx.crc_errors.status)
    _run(dut, main(), others={"tx_a": tx(), "rx_b": rx()})
    assert result["before"] > 10 and result["after"] > 10
    assert result["errors"] == 0
    numbers, tests = [], 0
    for data in received:
        assert data[:8] == PREAMBLE
        if data[8 + 12:8 + 14] == [0x88, 0xb5]:
            tests += 1
            _check(data, _u32(data[8:], 16), len(data) - 8)
        else:
            n = data[8 + 5]
            assert data == frame(next(k for k in range(n, 4000, 256) if frame(k) == data))
            numbers.append(n)
    assert tests > 10 # tx_enable at one end, rx_enable off at the other: they get to the MAC.
    assert len(numbers) > 100
    assert numbers[:result["before"]] == [n % 256 for n in range(result["before"])]

# Verilog ------------------------------------------------------------------------------------------

@passive
def _random_ready(prng, ready, activity):
    while True:
        yield ready.eq(prng.random() < activity)
        yield

def test_generator_verilog(tmp_path):
    """Same frames from the generated Verilog."""
    def new_dut():
        dut = EthTrafficGenerator()
        return dut, [dut.enable, dut.length_min, dut.length_max, dut.gap, dut.output_idle, dut.timestamp,
            dut.echo, dut.echo_delay, dut.echo_valid, dut.source.ready], [(None, dut.start), (None, dut.active),
            *endpoint_outputs(dut.source)]
    def generators(dut):
        def main():
            for value, signal in ((64, dut.length_min), (76, dut.length_max), (3, dut.gap), (1, dut.output_idle),
                (0x12345678, dut.timestamp), (0x9abcdef0, dut.echo), (0x23456789, dut.echo_delay), (1, dut.echo_valid)):
                yield signal.eq(value)
            for _ in range(10):
                yield
            yield dut.enable.eq(1)
            for _ in range(1500):
                yield
            yield dut.enable.eq(0)
            for _ in range(200):
                yield
        return [main(), _random_ready(random.Random(1), dut.source.ready, 0.8)]
    replay_on_verilog(tmp_path, new_dut, generators)

def test_checker_verilog(tmp_path):
    counters = ["frames", "bytes", "missing", "late", "errors", "others"]
    def new_dut():
        dut = EthTrafficChecker()
        return dut, [dut.valid, dut.data, dut.be, dut.last, dut.error, dut.first, dut.clear], [
            *[(None, getattr(dut, name)) for name in counters + ["done", "good"]],
            *[(dut.good, getattr(dut, name)) for name in ("flags", "timestamp", "echo", "echo_delay")]]
    def generators(dut):
        prng   = random.Random(4)
        frames = [PREAMBLE + _test_frame(n + 3*(n > 40), 64 + n % 9, *[prng.getrandbits(31) for _ in range(4)]) for n in range(80)]
        for n in (10, 30):
            frames[n][50] ^= 4
        frames[20] = frames[20][:30]
        return [_receive(dut, frames, prng, idle=0.1)]
    replay_on_verilog(tmp_path, new_dut, generators)

# Tool ---------------------------------------------------------------------------------------------

@pytest.fixture
def tool(monkeypatch):
    path = Path(__file__).resolve().parents[1]/"tools"
    monkeypatch.syspath_prepend(str(path))
    spec   = importlib.util.spec_from_file_location("eth_traffic_tool", path/"eth_traffic.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

class _Board:
    """Registers of a port with its counters: `lose`/`damage` frames of the ones sent by the other end."""
    def __init__(self, data_rate=5000, clk_freq=161132812):
        prefix = "ethphy1_"
        self.values = {"status": 0b101, "traffic_control": 0, "traffic_length": 0, "traffic_gap": 0}
        self.peer, self.lose, self.damage = None, 0, 0
        self.log, self.copies, self.sent, self.t = [], {}, 0, 0
        self.data_rate, self.clk_freq = data_rate, clk_freq
        self.constants = SimpleNamespace(**{prefix + "traffic_tx_clk_freq": str(clk_freq), prefix + "traffic_data_rate": str(data_rate)})
        names = [*self.values, "traffic_command", "traffic_status"] + [f"traffic_{n}" for n in (
            "tx_frames", "tx_bytes", "tx_cycles", "tx_round_trips", "tx_round_trip_min", "tx_round_trip_max", "tx_round_trip_sum",
            "rx_frames", "rx_bytes", "rx_cycles", "rx_missing_frames", "rx_late_frames", "rx_crc_errors", "rx_other_frames")]
        self.close = lambda: None
        self.regs = SimpleNamespace(**{prefix + n: SimpleNamespace(read=lambda n=n: self.read(n), write=lambda v, n=n: self.write(n, v)) for n in names})

    def read(self, name):
        if name == "traffic_status":
            return 0b011
        if name in self.values:
            return self.values[name]
        return self.copies.get(name.removeprefix("traffic_"), 0)

    def write(self, name, value):
        if name == "traffic_command":
            if value & 0b10:
                self.base = (self.now(), self.peer.now())
            else:
                length = self.values["traffic_length"] & 0x7ff
                mine, other = self.now() - self.base[0], self.peer.now() - self.base[1]
                bad  = self.lose + self.damage if other else 0
                self.t += 1000000
                self.copies = {"tx_frames": mine, "tx_bytes": mine*length, "tx_cycles": self.t, "rx_cycles": self.t,
                    "rx_frames": other - bad, "rx_bytes": (other - bad)*length, "rx_missing_frames": bad,
                    "rx_crc_errors": self.damage if other else 0}
        else:
            if name == "traffic_control":
                self.log.append(value)
            self.values[name] = value

    def now(self):
        """Frames sent: 1000 per look while enabled."""
        if self.values["traffic_control"] & 1:
            self.sent += 1000
        return self.sent

def test_tool_register_names(tool):
    """The registers of the tool are the ones of the gateware."""
    traffic = _PHY(161e6).traffic
    names   = {csr.name for csr in traffic.get_csrs()}
    for side, counters in tool.Port.counters.items():
        assert {f"{side}_{name}" for name in counters} == {n for n in names if n.startswith(side + "_")}
    assert {"control", "command", "length", "gap", "status"} <= names
    assert {c.name for c in traffic.get_constants()} == {"tx_clk_freq", "data_rate"}
    assert [(f.name, f.offset) for f in traffic.status.fields.fields] == [("tx_ready", 0), ("rx_ready", 1), ("tx_active", 2)]
    assert [(f.name, f.offset) for f in traffic.command.fields.fields] == [("snapshot", 0), ("clear", 1)]
    assert [(f.name, f.offset) for f in traffic.length.fields.fields] == [("min", 0), ("max", 16)]
    assert len(traffic.gap.storage) == 20 and tool.GAP_MAX == 2**20 - 1

@pytest.mark.parametrize("data_rate, clk_freq", [(10000, 10.3125e9/64), (5000, 5.15625e9/64), (5000, 5.15625e9/32)])
def test_tool_gap(tool, data_rate, clk_freq):
    """The gap for a rate, with the generator's cycles per frame (test_generator_rate)."""
    port = tool.Port(_Board(data_rate, int(clk_freq)), 1, "A")
    for lengths in [(64, 64), (1518, 1518), (64, 1518)]:
        assert port.gap(lengths, 100) == 0
        for rate in (1, 10, 50, 80, 95):
            gap    = port.gap(lengths, rate)
            sizes  = range(lengths[0], lengths[1] + 1)
            cycles = sum(int(clk_freq*64/data_rate/1e6)*(1 + (n + 7)//8) + gap for n in sizes)
            use    = port.line_use({"tx_cycles": cycles, "tx_bytes": sum(sizes), "tx_frames": len(sizes)}, "tx")
            assert abs(use - rate) < (0.05 if rate <= 10 else rate*0.05)
    with pytest.raises(tool.TrafficError):
        port.gap((1518, 1518), 0.0001)

@pytest.mark.parametrize("lose, damage, code", [(0, 0, 0), (2, 0, 1), (0, 3, 1)])
def test_tool_test(tool, monkeypatch, capsys, lose, damage, code):
    a, b = _Board(), _Board()
    a.peer, b.peer = b, a
    b.lose, b.damage = lose, damage
    monkeypatch.setattr(tool, "open_bus", lambda name, csr_csv, buses: {"0": a, "1": b}[name])
    monkeypatch.setattr(tool.time, "sleep", lambda t: None)
    monkeypatch.setattr(sys, "argv", ["eth_traffic.py", "--a", "0,x,1", "--b", "1,x,1", "--length", "64", "--length", "1518"])
    assert tool.main() == code
    lines = [line.split() for line in capsys.readouterr().out.splitlines()[1:]]
    assert len(lines) == 4
    for line in lines:
        assert line[1:4] in (["A", "->", "B"], ["B", "->", "A"])
        assert line[-2:] == ([str(lose), str(damage)] if line[1] == "A" else ["0", "0"])
    assert a.log[-1] == b.log[-1] == 0 # Back to the MAC.

def test_tool_needs_the_tester(tool, capsys):
    board = _Board()
    with pytest.raises(tool.TrafficError):
        tool.Port(board, 0, "A")

def _tool_main(tool, monkeypatch, boards, *args):
    monkeypatch.setattr(tool, "open_bus", lambda name, csr_csv, buses: boards[int(name)])
    monkeypatch.setattr(tool.time, "sleep", lambda t: None)
    monkeypatch.setattr(sys, "argv", ["eth_traffic.py", "--a", "0,x,1", "--b", "1,x,1", *args])
    return tool.main()

def test_tool_clears_before_the_first_frame(tool, monkeypatch):
    """The writes to a litex_server are not answered: a read of each port before the generators start."""
    a, b = _Board(), _Board()
    a.peer, b.peer = b, a
    events = []
    for name, board in (("a", a), ("b", b)):
        def read(reg, name=name, read=board.read):
            events.append((name, "read"))
            return read(reg)
        def write(reg, value, name=name, write=board.write):
            events.append((name, {("traffic_command", 2): "clear"}.get((reg, value), "on" if reg == "traffic_control" and value & 1 else "write")))
            write(reg, value)
        board.read, board.write = read, write
    assert _tool_main(tool, monkeypatch, [a, b], "--length", "64") == 0
    first = min(events.index(("a", "on")), events.index(("b", "on")))
    for name in "ab":
        assert (name, "read") in events[events.index((name, "clear")):first]

def test_tool_gives_the_other_port_back(tool, monkeypatch, capsys):
    """When the access to one end fails during a test."""
    a, b = _Board(), _Board()
    a.peer, b.peer = b, a
    def broken(*args):
        raise BrokenPipeError("closed")
    def write(name, value, write=a.write):
        write(name, value)
        if name == "traffic_control" and value & 1:
            a.read = a.write = broken
    a.write = write
    assert _tool_main(tool, monkeypatch, [a, b], "--length", "64") == 1
    assert b.log[-1] == 0
    assert "A: not given back" in capsys.readouterr().err

@pytest.mark.parametrize("direction, a_on, b_on", [("ab", 0b11, 0b10), ("ba", 0b10, 0b11), ("both", 0b11, 0b11)])
def test_tool_directions(tool, monkeypatch, direction, a_on, b_on):
    """No frame to the hosts during a test, whatever its direction."""
    a, b = _Board(), _Board()
    a.peer, b.peer = b, a
    assert _tool_main(tool, monkeypatch, [a, b], "--length", "64", "--direction", direction) == 0
    assert max(a.log) == a_on and max(b.log) == b_on
