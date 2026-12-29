#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Pipelined MAC stages and BASE-R gearboxes (161 MHz on GW5) against the stages they replace."""

import random

import pytest

from migen import *
from migen.sim import passive, run_simulation

from litex.soc.interconnect import stream
from litex.soc.interconnect.packet import PacketFIFO

from liteeth.common import eth_phy_description
from liteeth.mac.core import LiteEthMACCDC
from liteeth.phy.serial.baser.pma.gw5 import GW5BASERRXGearbox, GW5BASERTXGearbox

from litex_wr_nic.gateware.baser_pipelining import FastRXGearbox, FastTXGearbox
from litex_wr_nic.gateware.mac_pipelining import (PipelinedMACCDC, PipelinedPacketFIFO, WideBuffer,
    replace_logic)

# Helpers ------------------------------------------------------------------------------------------

def _write(sink, words, prng, idle):
    """words: (data, last)."""
    for data, last in words:
        while prng.random() < idle:
            yield sink.valid.eq(0)
            yield
        yield sink.valid.eq(1)
        yield sink.data.eq(data)
        yield sink.be.eq(data & 0xff)
        yield sink.last.eq(last)
        yield
        while not (yield sink.ready):
            yield
    yield sink.valid.eq(0)
    yield

@passive
def _read(source, received, prng, stall, trace=None):
    while True:
        yield source.ready.eq(prng.random() >= stall)
        yield
        if trace is not None:
            trace.append(((yield source.valid), (yield source.ready), (yield source.last)))
        if (yield source.valid) and (yield source.ready):
            assert (yield source.be) == (yield source.data) & 0xff
            received.append(((yield source.data), (yield source.last)))

def _drain(received, expected, cycles=20000):
    for _ in range(cycles):
        if len(received) >= expected:
            break
        yield
    for _ in range(50):
        yield

# Streams ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("idle, stall", [(0, 0), (0, 0.5), (0.5, 0), (0.3, 0.3), (0, 0.9)])
def test_wide_buffer(idle, stall):
    prng     = random.Random(1)
    dut      = WideBuffer(eth_phy_description(64))
    words    = [(prng.getrandbits(64), prng.randrange(2)) for _ in range(500)]
    received = []
    def main():
        yield from _write(dut.sink, words, prng, idle)
        yield from _drain(received, len(words))
    run_simulation(dut, [main(), _read(dut.source, received, prng, stall)])
    assert received == words

@pytest.mark.parametrize("wr_period, rd_period", [(13333, 6206), (6206, 13333), (10000, 9900)])
@pytest.mark.parametrize("idle, stall", [(0, 0), (0, 0.7), (0.7, 0)])
def test_mac_cdc(wr_period, rd_period, idle, stall):
    prng     = random.Random(2)
    layout   = eth_phy_description(64)
    dut      = LiteEthMACCDC(layout, cd_from="wr", cd_to="rd", depth=32, buffered=False)
    replace_logic(dut, PipelinedMACCDC(dut, "wr", "rd", 32))
    words    = [(prng.getrandbits(64), prng.randrange(2)) for _ in range(1000)]
    received = []
    def main():
        yield from _write(dut.sink, words, prng, idle)
        yield from _drain(received, len(words))
    run_simulation(dut, {"wr": [main()], "rd": [_read(dut.source, received, prng, stall)]},
        clocks={"wr": wr_period, "rd": rd_period})
    assert received == words

@pytest.mark.parametrize("side", ["wr", "rd"])
def test_mac_cdc_reset(side):
    """A reset of either side empties the FIFO; the words written in reset are discarded."""
    class DUT(Module):
        def __init__(self):
            self.clock_domains.cd_wr = ClockDomain("wr")
            self.clock_domains.cd_rd = ClockDomain("rd")
            layout = eth_phy_description(64)
            self.submodules.cdc = LiteEthMACCDC(layout, cd_from="wr", cd_to="rd", depth=32, buffered=False)
            replace_logic(self.cdc, PipelinedMACCDC(self.cdc, "wr", "rd", 32))
    dut      = DUT()
    prng     = random.Random(3)
    received = []
    accepted = [0]
    after    = [(prng.getrandbits(64), n == 99) for n in range(100)]
    reset    = getattr(dut, f"cd_{side}").rst
    def main():
        # Fill it: the reader is stopped.
        yield dut.cdc.sink.valid.eq(1)
        yield dut.cdc.sink.data.eq(0x5a)
        for _ in range(60):
            yield
        assert not (yield dut.cdc.sink.ready)
        yield reset.eq(1)
        for _ in range(20):
            yield
        for _ in range(20):
            yield
            accepted[0] += (yield dut.cdc.sink.ready) and not (yield dut.cdc.source.valid)
        yield dut.cdc.sink.valid.eq(0)
        yield
        yield reset.eq(0)
        for _ in range(20):
            yield
        yield from _write(dut.cdc.sink, after, prng, 0)
        yield from _drain(received, len(after))
    @passive
    def reader():
        for _ in range(100): # Stopped until the reset is over.
            yield
        while not (yield reset):
            yield
        while (yield reset):
            yield
        yield from _read(dut.cdc.source, received, prng, 0)
    run_simulation(dut, {"wr": [main()], "rd": [reader()]}, clocks={"wr": 13333, "rd": 6206})
    assert accepted[0] == 20
    assert received == after

@pytest.mark.parametrize("idle, stall", [(0, 0), (0.5, 0), (0, 0.5)])
def test_packet_fifo(idle, stall):
    """TX packet FIFO: every packet, without a gap, except the ones that do not fit in the FIFO."""
    prng     = random.Random(4)
    layout   = eth_phy_description(64)
    dut      = PacketFIFO(layout, payload_depth=64, param_depth=4, buffered=True)
    replace_logic(dut, PipelinedPacketFIFO(dut, payload_depth=64, stall=True))
    lengths  = [prng.choice([1, 2, 3, 8, 30, 59, 60, 70, 200]) for _ in range(200)]
    packets  = [[(prng.getrandbits(64), n == length - 1) for n in range(length)] for length in lengths]
    expected = [word for packet in packets if len(packet) <= 60 for word in packet]
    received = []
    trace    = []
    drops    = [0]
    def main():
        yield from _write(dut.sink, [word for packet in packets for word in packet], prng, idle)
        yield from _drain(received, len(expected))
    @passive
    def count_drops():
        while True:
            yield
            drops[0] += (yield dut.overflow)
    run_simulation(dut, [main(), _read(dut.source, received, prng, stall, trace), count_drops()])
    assert received == expected
    assert drops[0] == sum(length > 60 for length in lengths)
    in_packet = False
    for valid, ready, last in trace:
        assert valid or not in_packet
        if valid and ready:
            in_packet = not last

# Gearboxes ----------------------------------------------------------------------------------------

def _compare(ref, new, inputs, outputs, cycles, drive):
    class DUT(Module):
        def __init__(self):
            self.submodules += ref, new
            for name in inputs:
                self.comb += getattr(new, name).eq(getattr(ref, name))
    beats = [0]
    def gen():
        for _ in range(cycles):
            yield from drive()
            yield
            ce = (yield ref.ce)
            assert ce == (yield new.ce)
            beats[0] += ce
            for name, with_ce in outputs:
                if ce or not with_ce:
                    assert (yield getattr(ref, name)) == (yield getattr(new, name)), name
    run_simulation(DUT(), gen())
    return beats[0]

def test_tx_gearbox():
    prng = random.Random(5)
    ref, new = GW5BASERTXGearbox(), GW5BASERTXGearbox()
    replace_logic(new, FastTXGearbox(new))
    def drive():
        yield ref.data.eq(prng.getrandbits(64))
        yield ref.header.eq(prng.getrandbits(2))
    beats = _compare(ref, new, ["data", "header"], [("output", False)], 3300, drive)
    assert abs(beats - 3200) <= 2

@pytest.mark.parametrize("idle", [0, 0.3])
@pytest.mark.parametrize("slip", [0, 0.05, 0.5])
def test_rx_gearbox(idle, slip):
    prng = random.Random(6)
    ref, new = GW5BASERRXGearbox(), GW5BASERRXGearbox()
    replace_logic(new, FastRXGearbox(new))
    def drive():
        yield ref.input.eq(prng.getrandbits(64))
        yield ref.input_valid.eq(prng.random() >= idle)
        yield ref.slip.eq(prng.random() < slip)
    beats = _compare(ref, new, ["input", "input_valid", "slip"], [("data", True), ("header", True)], 5000, drive)
    assert beats > 3000

def test_tx_gearbox_output_register():
    # Same words, one cycle later.
    prng = random.Random(7)
    ref, new = GW5BASERTXGearbox(), GW5BASERTXGearbox()
    replace_logic(new, FastTXGearbox(new, output_register=True))
    class DUT(Module):
        def __init__(self):
            self.submodules += ref, new
            self.output = Signal(64)
            self.sync += self.output.eq(ref.output)
            self.comb += [new.data.eq(ref.data), new.header.eq(ref.header)]
    dut = DUT()
    words = set()
    def gen():
        for _ in range(3300):
            yield ref.data.eq(prng.getrandbits(64))
            yield ref.header.eq(prng.getrandbits(2))
            yield
            assert (yield ref.ce) == (yield new.ce)
            assert (yield dut.output) == (yield new.output)
            words.add((yield new.output))
    run_simulation(dut, gen())
    assert len(words) > 3200

@pytest.mark.parametrize("idle", [0, 0.3])
@pytest.mark.parametrize("slip", [0, 0.05])
def test_rx_gearbox_input_register(idle, slip):
    # Same blocks as with the input words one cycle later.
    prng = random.Random(8)
    ref, new = GW5BASERRXGearbox(), GW5BASERRXGearbox()
    replace_logic(new, FastRXGearbox(new, input_register=True))
    class DUT(Module):
        def __init__(self):
            self.submodules += ref, new
            self.sync += [ref.input.eq(new.input), ref.input_valid.eq(new.input_valid)]
            self.comb += ref.slip.eq(new.slip)
    beats = [0]
    def gen():
        for _ in range(5000):
            yield new.input.eq(prng.getrandbits(64))
            yield new.input_valid.eq(prng.random() >= idle)
            yield new.slip.eq(prng.random() < slip)
            yield
            ce = (yield ref.ce)
            assert ce == (yield new.ce)
            beats[0] += ce
            if ce:
                assert (yield ref.data)   == (yield new.data)
                assert (yield ref.header) == (yield new.header)
    run_simulation(DUT(), gen())
    assert beats[0] > 3000
