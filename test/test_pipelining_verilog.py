#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""The pipelined stages of the Tang's 5G/10G NIC: their Verilog behaves as in Migen's simulator, where the
other tests check them."""

import random
import re
import zlib

import pytest

from migen import *
from migen.sim import passive

from litex.gen import *

from litex.soc.interconnect import csr_bus, stream, wishbone

from liteeth.common import eth_phy_description
from liteeth.mac.core import LiteEthMACCore
from liteeth.phy.serial.baser.pma.gw5 import GW5BASERRXGearbox, GW5BASERTXGearbox

from litepcie.common import phy_layout
from litepcie.core.crossbar import LitePCIeCrossbar

from litex_wr_nic.gateware.baser_pipelining import FastRXGearbox, FastTXGearbox
from litex_wr_nic.gateware.gw5_pcie_pipelining import (PipelinedRXDatapath, PipelinedTXDatapath,
    add_crossbar_pipelining)
from litex_wr_nic.gateware.mac_pipelining import WideBuffer, add_mac_pipelining, replace_logic
from litex_wr_nic.gateware.wb_register import (CSRInterconnectRegister, PipelinedWishbone2CSR,
    WishboneRegister)

from verilog_replay import endpoint_inputs, endpoint_outputs, replay_on_verilog

# Helpers ------------------------------------------------------------------------------------------

@passive
def _random(prng, signal, activity):
    while True:
        yield signal.eq(prng.random() < activity)
        yield

def _random_words(prng, endpoint, cycles, activity, hold=True):
    """Random words, held until ready."""
    signals = [s for s in endpoint_inputs(endpoint) if s is not endpoint.valid]
    for _ in range(cycles):
        if not hold or not (yield endpoint.valid) or (yield endpoint.ready):
            yield endpoint.valid.eq(prng.random() < activity)
            for signal in signals:
                yield signal.eq(prng.getrandbits(len(signal)))
        yield

# MAC ----------------------------------------------------------------------------------------------

@pytest.mark.parametrize("layout", [eth_phy_description(64), phy_layout(64), [("a", 3)],
    stream.EndpointDescription([("a", 60)], [("b", 20)])])
def test_wide_buffer(tmp_path, layout):
    def new_dut():
        dut = WideBuffer(layout)
        return dut, [*endpoint_inputs(dut.sink), dut.source.ready], [(None, dut.sink.ready), *endpoint_outputs(dut.source)]
    def generators(dut):
        return [_random_words(random.Random(1), dut.sink, 500, 0.8), _random(random.Random(2), dut.source.ready, 0.7)]
    replay_on_verilog(tmp_path, new_dut, generators)
    assert "{}" not in (tmp_path / "dut.v").read_text() # Not legal in Verilog.


class _PHY(Module):
    dw = 64
    tx_clk_freq = rx_clk_freq = 161.13e6
    integrated_ifg_inserter = True
    def __init__(self):
        self.sink   = stream.Endpoint(eth_phy_description(64))
        self.source = stream.Endpoint(eth_phy_description(64))


def _frame_words(frame):
    for n in range(0, len(frame), 8):
        data = frame[n:n + 8]
        yield int.from_bytes(data, "little"), 2**len(data) - 1, n + 8 >= len(frame)


def test_mac(tmp_path):
    """Whole pipelined MAC, its clocks merged in one."""
    prng   = random.Random(3)
    frames = [[prng.randbytes(prng.choice([60, 61, 62, 63, 64, 65, 66, 67, 100, 333, 1514])) for _ in range(14)] for _ in range(2)]
    sent, received = [], []

    def new_dut():
        phy = _PHY()
        mac = LiteEthMACCore(phy, dw=64, with_sys_datapath=True, rx_cdc_depth=256, rx_cdc_buffered=True, sys_clk_freq=75e6)
        add_mac_pipelining(mac, rx_cdc_depth=256)
        mac.submodules.phy = phy
        mac.phy = phy
        mac = ClockDomainsRenamer({"eth_tx": "sys", "eth_rx": "sys"})(mac)
        return mac, [*endpoint_inputs(phy.source), phy.sink.ready, *endpoint_inputs(mac.sink), mac.source.ready], [
            (None, mac.sink.ready), *endpoint_outputs(phy.sink), *endpoint_outputs(mac.source)]

    def send(endpoint, frames, wait_ready):
        for frame in frames:
            for data, be, last in _frame_words(frame):
                yield endpoint.valid.eq(1)
                yield endpoint.data.eq(data)
                yield endpoint.be.eq(be)
                yield endpoint.last.eq(last)
                yield
                while wait_ready and not (yield endpoint.ready):
                    yield
            yield endpoint.valid.eq(0)
            for _ in range(prng.choice([1, 2, 10])):
                yield
        for _ in range(1000):
            yield

    @passive
    def receive(endpoint, frames):
        frame, error = b"", 0
        while True:
            yield
            if (yield endpoint.valid) and (yield endpoint.ready):
                be     = (yield endpoint.be)
                frame += (yield endpoint.data).to_bytes(8, "little")[:be.bit_length()]
                error |= (yield endpoint.error)
                if (yield endpoint.last):
                    frames.append((frame, bool(error)))
                    frame, error = b"", 0

    def line(frame):
        return bytes([0x55]*7 + [0xd5]) + frame + zlib.crc32(frame).to_bytes(4, "little")

    def generators(mac):
        lines = [bytearray(line(frame)) for frame in frames[0]]
        lines[5][40] ^= 1 # CRC error.
        return [send(mac.phy.source, lines, wait_ready=False), send(mac.sink, frames[1], wait_ready=True),
            _random(prng, mac.phy.sink.ready, 0.97), _random(prng, mac.source.ready, 1.0),
            receive(mac.phy.sink, sent), receive(mac.source, received)]

    replay_on_verilog(tmp_path, new_dut, generators)
    assert [frame for frame, _ in sent] == [line(frame) for frame in frames[1]]
    assert [frame for frame, error in received if not error] == frames[0][:5] + frames[0][6:]


@pytest.mark.parametrize("cls,fast", [(GW5BASERTXGearbox, FastTXGearbox), (GW5BASERRXGearbox, FastRXGearbox)])
def test_gearboxes(tmp_path, cls, fast):
    def new_dut():
        dut = cls()
        replace_logic(dut, fast(dut))
        if cls is GW5BASERTXGearbox:
            return dut, [dut.data, dut.header], [(None, dut.ce), (None, dut.output)]
        return dut, [dut.input, dut.input_valid, dut.slip], [(None, dut.ce), (dut.ce, dut.data), (dut.ce, dut.header)]
    def generators(dut):
        prng = random.Random(4)
        def main():
            for _ in range(2000):
                if cls is GW5BASERTXGearbox:
                    yield dut.data.eq(prng.getrandbits(64))
                    yield dut.header.eq(prng.getrandbits(2))
                else:
                    yield dut.input.eq(prng.getrandbits(64))
                    yield dut.input_valid.eq(prng.random() < 0.9)
                    yield dut.slip.eq(prng.random() < 0.1)
                yield
        return [main()]
    replay_on_verilog(tmp_path, new_dut, generators)

# PCIe ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("cls,widths", [(PipelinedTXDatapath, (64, 256)), (PipelinedRXDatapath, (256, 64))])
def test_pcie_datapaths(tmp_path, monkeypatch, cls, widths):
    # One clock, no common reset (tested in test_gw5_pcie_pipelining.py).
    cdc = stream.ClockDomainCrossing
    monkeypatch.setattr(stream, "ClockDomainCrossing",
        lambda *args, with_common_rst=False, **kwargs: cdc(*args, **kwargs))

    def new_dut():
        sink, source = [stream.Endpoint(phy_layout(width)) for width in widths]
        dut = cls(sink, source)
        dut.ports = (sink, source)
        return ClockDomainsRenamer({"pcie": "sys"})(dut), [*endpoint_inputs(sink), source.ready], [
            (None, sink.ready), *endpoint_outputs(source)]
    def generators(dut):
        sink, source = dut.ports
        return [_random_words(random.Random(5), sink, 400, 0.8), _random(random.Random(6), source.ready, 0.8)]
    replay_on_verilog(tmp_path, new_dut, generators)


def test_crossbar(tmp_path):
    def new_dut():
        crossbar = LitePCIeCrossbar(data_width=64, address_width=32, max_pending_requests=4)
        readers  = [crossbar.get_master_port(read_only=True) for _ in range(2)]
        writer   = crossbar.get_master_port(write_only=True)
        add_crossbar_pipelining(crossbar)
        phy = crossbar.phy_master
        crossbar.test_ports = (readers, writer, phy)
        ready   = [writer.source.ready, phy.sink.ready, *[reader.source.ready for reader in readers]]
        inputs  = [*endpoint_inputs(writer.source), *endpoint_inputs(phy.sink), phy.source.ready]
        outputs = [*[(None, r) for r in ready], *endpoint_outputs(phy.source)]
        for reader in readers:
            inputs  += [*endpoint_inputs(reader.source), reader.sink.ready]
            outputs += endpoint_outputs(reader.sink)
        return crossbar, inputs, outputs

    completed = [0]
    def generators(crossbar):
        prng = random.Random(7)
        readers, writer, phy = crossbar.test_ports
        pending = []
        def request(port, we, cycles):
            for _ in range(cycles):
                if not (yield port.source.valid) or (yield port.source.ready):
                    yield port.source.valid.eq(prng.random() < 0.5)
                    yield port.source.first.eq(1)
                    yield port.source.last.eq(1)
                    yield port.source.we.eq(we)
                    yield port.source.adr.eq(prng.getrandbits(29) << 3)
                    yield port.source.len.eq(2 if we else prng.choice([2, 8, 32]))
                    yield port.source.channel.eq(port.channel)
                    yield port.source.dat.eq(prng.getrandbits(64))
                yield
        @passive
        def host_requests():
            while True:
                yield phy.source.ready.eq(prng.random() < 0.8)
                yield
                if (yield phy.source.valid) and (yield phy.source.ready) and not (yield phy.source.we):
                    pending.append(((yield phy.source.tag), (yield phy.source.len)))
        @passive
        def host_completions():
            while True:
                while not pending:
                    yield
                tag, length = pending.pop(prng.randrange(len(pending)))
                for n in range(length//2):
                    yield phy.sink.valid.eq(1)
                    yield phy.sink.first.eq(n == 0)
                    yield phy.sink.last.eq(n == length//2 - 1)
                    yield phy.sink.end.eq(1)
                    yield phy.sink.tag.eq(tag)
                    yield phy.sink.dat.eq(prng.getrandbits(64))
                    yield
                    while not (yield phy.sink.ready):
                        yield
                    yield phy.sink.valid.eq(0)
                completed[0] += 1
        return [request(writer, 1, 300), *[request(reader, 0, 300) for reader in readers],
            *[_random(prng, reader.sink.ready, 0.8) for reader in readers], host_requests(), host_completions()]
    replay_on_verilog(tmp_path, new_dut, generators)
    assert completed[0] > 10


def test_wishbone_register(tmp_path):
    def new_dut():
        slave = wishbone.Interface()
        dut   = WishboneRegister(slave)
        m     = dut.master
        dut.slave = slave
        return dut, [m.cyc, m.stb, m.we, m.adr, m.dat_w, m.sel, slave.ack, slave.err, slave.dat_r], [
            (None, s) for s in (m.ack, m.err, m.dat_r, slave.cyc, slave.stb, slave.we, slave.adr, slave.dat_w, slave.sel)]
    def generators(dut):
        prng = random.Random(8)
        def main():
            for _ in range(1000):
                for signal in (dut.master.adr, dut.master.dat_w, dut.master.sel, dut.master.we, dut.slave.dat_r):
                    yield signal.eq(prng.getrandbits(len(signal)))
                request = prng.random() < 0.9
                yield dut.master.cyc.eq(request)
                yield dut.master.stb.eq(request)
                yield dut.slave.ack.eq(prng.random() < 0.3)
                yield dut.slave.err.eq(prng.random() < 0.05)
                yield
        return [main()]
    replay_on_verilog(tmp_path, new_dut, generators)


def test_csr_bus(tmp_path):
    def new_dut():
        class DUT(LiteXModule):
            def __init__(self):
                self.csr          = csr_bus.Interface(address_width=14, data_width=32)
                self.banks        = [csr_bus.Interface(address_width=14, data_width=32) for _ in range(3)]
                self.bus          = wishbone.Interface(data_width=32)
                self.bridge       = PipelinedWishbone2CSR(self.bus, self.csr)
                self.interconnect = CSRInterconnectRegister([self.csr], self.banks)
        dut = DUT()
        m   = dut.bus
        return dut, [m.cyc, m.stb, m.we, m.adr, m.dat_w, m.sel, *[bank.dat_r for bank in dut.banks]], [
            (None, m.ack), (m.ack, m.dat_r), *[(None, getattr(bank, name)) for bank in dut.banks for name in ("adr", "re", "we", "dat_w")]]
    def generators(dut):
        prng = random.Random(9)
        def main():
            for _ in range(1000):
                for signal in (dut.bus.adr, dut.bus.dat_w, dut.bus.sel, dut.bus.we, *[bank.dat_r for bank in dut.banks]):
                    yield signal.eq(prng.getrandbits(len(signal)))
                request = prng.random() < 0.9
                yield dut.bus.cyc.eq(request)
                yield dut.bus.stb.eq(request)
                yield
        return [main()]
    replay_on_verilog(tmp_path, new_dut, generators)
