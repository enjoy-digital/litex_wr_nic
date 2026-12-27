#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Pipelined CRC32 stages of the MAC against zlib and LiteEth's ones."""

import random
import zlib

import pytest

from migen import *

from litex.gen import *
from litex.gen.sim import run_simulation, passive

from litex.soc.interconnect import stream

from liteeth.common import eth_phy_description
from liteeth.mac.crc import LiteEthMACCRC32Checker, LiteEthMACCRC32Inserter

from litex_wr_nic.gateware.mac_crc import PipelinedCRC32Checker, PipelinedCRC32Inserter


class _Inserter(LiteXModule):
    def __init__(self):
        self.sink   = stream.Endpoint(eth_phy_description(64))
        self.source = stream.Endpoint(eth_phy_description(64))
        self.logic  = PipelinedCRC32Inserter(self.sink, self.source)


class _Checker(LiteXModule):
    def __init__(self):
        self.sink   = stream.Endpoint(eth_phy_description(64))
        self.source = stream.Endpoint(eth_phy_description(64))
        self.error  = Signal()
        self.logic  = PipelinedCRC32Checker(self.sink, self.source, self.error)


def _send(endpoint, frames, prng, activity):
    """frames: (bytes, words with an error)."""
    for frame, errors in frames:
        for i in range(0, len(frame), 8):
            while prng.random() > activity:
                yield
            word = frame[i:i + 8]
            # Unused bytes are not 0.
            yield endpoint.data.eq(int.from_bytes(word + prng.randbytes(8 - len(word)), "little"))
            yield endpoint.be.eq((1 << len(word)) - 1)
            yield endpoint.error.eq(0x01 if i//8 in errors else 0)
            yield endpoint.last.eq(i + 8 >= len(frame))
            yield endpoint.valid.eq(1)
            yield
            while not (yield endpoint.ready):
                yield
            yield endpoint.valid.eq(0)
            yield endpoint.last.eq(prng.getrandbits(1))


@passive
def _receive(endpoint, frames, prng, activity):
    """frames: (bytes, error in the last word)."""
    frame, held = b"", None
    while True:
        yield endpoint.ready.eq(prng.random() < activity)
        yield
        if not (yield endpoint.valid):
            assert held is None
            continue
        beat = [(yield endpoint.data), (yield endpoint.be), (yield endpoint.last), (yield endpoint.error)]
        assert held in (None, beat)
        held = None if (yield endpoint.ready) else beat
        if held is None:
            data, be, last, error = beat
            n = be.bit_length()
            assert be == (1 << n) - 1 and (n == 8 or last)
            frame += data.to_bytes(8, "little")[:n]
            if last:
                frames.append((frame, int(error & be != 0)))
                frame = b""


@passive
def _count(signal, count):
    while True:
        count[0] += (yield signal)
        yield


def _run(dut, frames, sink_activity, source_activity, nframes, cycles=6000, count=None):
    received = []
    def main():
        yield from _send(dut.sink, frames, random.Random(1), sink_activity)
        for _ in range(cycles):
            if len(received) == nframes:
                break
            yield
        for _ in range(20):
            yield
    generators = [main(), _receive(dut.source, received, random.Random(2), source_activity)]
    if count is not None:
        generators.append(_count(dut.error, count))
    run_simulation(dut, generators)
    return received


def _fcs(frame):
    return zlib.crc32(frame).to_bytes(4, "little")


ACTIVITIES = [(1.0, 1.0), (0.5, 1.0), (1.0, 0.4), (0.7, 0.7)]

@pytest.mark.parametrize("sink_activity,source_activity", ACTIVITIES)
def test_inserter(sink_activity, source_activity):
    prng   = random.Random(3)
    frames = [prng.randbytes(n) for n in [*range(60, 77), 1514, 9, 1, 8, 4, 5, 16]]
    result = _run(_Inserter(), [(f, []) for f in frames], sink_activity, source_activity, len(frames))
    assert [f for f, _ in result] == [f + _fcs(f) for f in frames]


def test_inserter_as_liteeth_one():
    prng   = random.Random(4)
    frames = [(prng.randbytes(prng.randint(60, 200)), []) for _ in range(20)]
    results = [_run(cls, frames, 0.9, 0.9, len(frames))
        for cls in (_Inserter(), LiteEthMACCRC32Inserter(eth_phy_description(64)))]
    assert results[0] == results[1] and len(results[0]) == len(frames)


def _received_frames(prng):
    """Good frames, frames with a wrong bit and frames with an error given by the PHY."""
    frames, expected, crc_errors = [], [], 0
    for n in [*range(64, 73)]*6 + [1518, 64, 65, 72]:
        payload = prng.randbytes(n - 4)
        wire    = bytearray(payload + _fcs(payload))
        errors  = []
        kind    = prng.choice(["good", "good", "bit", "phy"])
        if kind == "bit":
            bit = prng.randrange(8*n)
            wire[bit//8] ^= 1 << (bit % 8)
            crc_errors += 1
        if kind == "phy":
            errors = [prng.randrange((n + 7)//8)]
        frames.append((bytes(wire), errors))
        expected.append((bytes(wire[:-4]), int(kind != "good")))
    return frames, expected, crc_errors


@pytest.mark.parametrize("sink_activity,source_activity", ACTIVITIES)
def test_checker(sink_activity, source_activity):
    frames, expected, crc_errors = _received_frames(random.Random(5))
    count = [0]
    assert _run(_Checker(), frames, sink_activity, source_activity, len(frames), count=count) == expected
    assert count[0] == crc_errors


def test_checker_as_liteeth_one():
    frames, _, _ = _received_frames(random.Random(6))
    results = [_run(cls, frames, 0.9, 0.9, len(frames))
        for cls in (_Checker(), LiteEthMACCRC32Checker(eth_phy_description(64)))]
    assert results[0] == results[1] and len(results[0]) == len(frames)


def test_checker_after_short_frames():
    """Frames shorter than their CRC are dropped, those of one word are given with an error, and the
    next frame is not affected."""
    payload = bytes(range(60))
    good    = payload + _fcs(payload)
    count   = [0]
    result  = _run(_Checker(), [(b"\x01\x02\x03", []), (good, []), (b"\x00"*7, []), (good, [])], 1.0, 1.0, 3, count=count)
    assert result == [(payload, 0), (b"\x00"*3, 1), (payload, 0)] and count[0] == 2
