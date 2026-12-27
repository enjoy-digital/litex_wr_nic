#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Timing changes around the GW5 PCIe controller: datapaths, Wishbone register, SerDes registers access."""

import random
import re
import shutil
import subprocess

import pytest

from migen import *

from litex.gen import *
from litex.gen.sim import run_simulation, passive

from litex.soc.interconnect import csr_bus, stream, wishbone

from litex.build.gowin.common import gowin_special_overrides
from litex.gen.fhdl import verilog

from litepcie.common import msi_layout, phy_layout
from litepcie.core.crossbar import LitePCIeCrossbar

from litex_wr_nic.gateware.gw5_drp import GW5Q1DRP
from litex_wr_nic.gateware.gw5_pcie_pipelining import (PipelinedMSICDC, PipelinedRXDatapath,
    PipelinedTXDatapath, add_crossbar_pipelining)
from litex_wr_nic.gateware.wb_register import (CSRInterconnectRegister, PipelinedWishbone2CSR,
    WishboneRegister)

# PCIe Datapaths -----------------------------------------------------------------------------------

CLOCKS = {"sys": 13333, "pcie": 8000}

def _tlp_words(prng, ntlps):
    """TLPs of 1 to 20 DWs as 64-bit words: (dat, be, first, last)."""
    tlps = []
    for _ in range(ntlps):
        dws = [prng.getrandbits(32) for _ in range(prng.randint(1, 20))]
        words = []
        for i in range(0, len(dws), 2):
            pair = dws[i:i + 2]
            words.append((sum(dw << 32*n for n, dw in enumerate(pair)), 0xff if len(pair) == 2 else 0x0f,
                int(i == 0), int(i + 2 >= len(dws))))
        tlps.append((dws, words))
    return tlps


def _drive(prng, endpoint, beats, activity):
    for dat, be, first, last in beats:
        while prng.random() > activity:
            yield
        yield endpoint.valid.eq(1)
        yield endpoint.dat.eq(dat)
        yield endpoint.be.eq(be)
        yield endpoint.first.eq(first)
        yield endpoint.last.eq(last)
        yield
        while not (yield endpoint.ready):
            yield
        yield endpoint.valid.eq(0)
        # Not driven while valid is low.
        yield endpoint.dat.eq(prng.getrandbits(64))
        yield endpoint.be.eq(prng.getrandbits(8))


def _collect(prng, endpoint, ntlps, activity, tlps):
    """Enabled DWs per TLP, delimited by last; checks that a stalled beat is held."""
    dws, held = [], None
    width = len(endpoint.dat)//32
    for _ in range(200000):
        yield endpoint.ready.eq(prng.random() < activity)
        yield
        beat = ((yield endpoint.valid), (yield endpoint.dat), (yield endpoint.be), (yield endpoint.first), (yield endpoint.last))
        if held is not None:
            assert beat == held
        held = None
        if beat[0]:
            if not (yield endpoint.ready):
                held = beat
                continue
            _, dat, be, first, last = beat
            assert first == (dws == [])
            dws += [(dat >> 32*n) & 0xffffffff for n in range(width) if (be >> 4*n) & 1]
            if last:
                tlps.append(dws)
                dws = []
                if len(tlps) == ntlps:
                    return
    raise AssertionError("timeout")


@pytest.fixture
def cdc_without_reset(monkeypatch):
    # Migen's simulator does not clock the domains created for the common reset: the resets are
    # tested with Icarus Verilog (see PCIe Reset below).
    cdc = stream.ClockDomainCrossing
    monkeypatch.setattr(stream, "ClockDomainCrossing",
        lambda *args, with_common_rst=False, **kwargs: cdc(*args, **kwargs))


class _Datapath(LiteXModule):
    def __init__(self, cls, sink_width, source_width):
        self.cd_sys   = ClockDomain()
        self.cd_pcie  = ClockDomain()
        self.sink   = stream.Endpoint(phy_layout(sink_width))
        self.source = stream.Endpoint(phy_layout(source_width))
        self.datapath = cls(self.sink, self.source)


@pytest.mark.parametrize("sink_activity,source_activity", [(1.0, 1.0), (0.5, 0.9), (0.9, 0.3)])
def test_tx_datapath(cdc_without_reset, sink_activity, source_activity):
    prng = random.Random(1)
    dut  = _Datapath(PipelinedTXDatapath, 64, 256)
    tlps, received = _tlp_words(prng, 60), []
    run_simulation(dut, {
        "sys"  : [_drive(prng, dut.sink, [w for _, words in tlps for w in words], sink_activity)],
        "pcie" : [_collect(random.Random(2), dut.source, len(tlps), source_activity, received)],
    }, clocks=CLOCKS)
    assert received == [dws for dws, _ in tlps]


def _controller_beats(tlps):
    """The TLPs as the controller sends them: a TLP of 5 DWs or more can start at DW4 of the last beat
    of the previous one (first and last both set)."""
    beats = [] # [DWs by position, first, last]
    for tlp, _ in tlps:
        position = 0
        if beats:
            dws, first, _ = beats[-1]
            if not first and max(dws) < 4 and len(tlp) > 4:
                position = 4
        for n, dw in enumerate(tlp):
            if n == 0 and position == 4:
                beats[-1][1] = 1
            elif position % 8 == 0:
                beats.append([{}, int(n == 0), 0])
            beats[-1][0][position % 8] = dw
            position += 1
        beats[-1][2] = 1
    return [(sum(dw << 32*n for n, dw in dws.items()), sum(0xf << 4*n for n in dws), first, last)
        for dws, first, last in beats]


@pytest.mark.parametrize("sink_activity,source_activity", [(1.0, 1.0), (0.5, 0.9), (0.9, 0.3)])
def test_rx_datapath(cdc_without_reset, sink_activity, source_activity):
    prng = random.Random(3)
    dut  = _Datapath(PipelinedRXDatapath, 256, 64)
    tlps = _tlp_words(prng, 90)
    beats, received = _controller_beats(tlps), []
    assert sum(first and last and be >> 16 == 0xffff and be & 0xf for _, be, first, last in beats) > 10
    run_simulation(dut, {
        "pcie" : [_drive(prng, dut.sink, beats, sink_activity)],
        "sys"  : [_collect(random.Random(4), dut.source, len(tlps), source_activity, received)],
    }, clocks=CLOCKS)
    assert received == [dws for dws, _ in tlps]

# PCIe Reset ---------------------------------------------------------------------------------------

def _litex_cdc_fixed():
    """LiteX's fix of the old words that a ClockDomainCrossing with a common reset sent again."""
    cdc = stream.ClockDomainCrossing([("data", 8)], cd_from="a", cd_to="b", with_common_rst=True)
    return f"to{cdc.duid}" in cdc._fragment.sync # Reset of the read side, registered.

needs_litex_cdc_fix = pytest.mark.skipif(not _litex_cdc_fixed(), reason="LiteX without the ClockDomainCrossing reset fix")

# PERST# resets the pcie domain, not sys: 40 of them at different times of a stream of 18-word TLPs.
# The words are numbered: {TLP, word}.
_RESET_TESTBENCH = """
`timescale 1ns/1ps
module DFFP #(parameter INIT = 1'b1) (input D, CLK, PRESET, output reg Q);
    initial Q = INIT;
    always @(posedge CLK or posedge PRESET) if (PRESET) Q <= 1; else Q <= D;
endmodule

module tb;
    localparam FROM_PCIE = @FROM_PCIE@, OUT_WORDS = @OUT_WORDS@, OUT_WIDTH = 64*OUT_WORDS;
    reg sys_clk = 0, pcie_clk = 0, sys_rst = 1, pcie_rst = 1;
    always #6.667 sys_clk  = ~sys_clk;
    always #4     pcie_clk = ~pcie_clk;
    wire i_clk = FROM_PCIE ? pcie_clk : sys_clk;
    wire o_clk = FROM_PCIE ? sys_clk  : pcie_clk;

    reg                  run = 0;
    reg  [31:0]          tlp = 0, word = 0;
    wire                 i_ready, o_valid, o_first, o_last;
    wire [OUT_WIDTH-1:0] o_dat;
    dut dut(.sys_clk(sys_clk), .sys_rst(sys_rst), .pcie_clk(pcie_clk), .pcie_rst(pcie_rst),
        .i_valid(send), .i_ready(i_ready), .i_first(word == 0), .i_last(word == 17), .i_dat({tlp, word}),
        .o_valid(o_valid), .o_ready(1'b1), .o_first(o_first), .o_last(o_last), .o_dat(o_dat));

    // Core: not reset by PERST#. The controller starts again with a new TLP, once the link is up (at
    // least the few cycles in which the CDC, leaving its reset, still loses words).
    reg  [3:0] link = 0;
    wire       send = run && (!FROM_PCIE || link == 15);
    always @(posedge i_clk) begin
        link <= pcie_rst ? 0 : (link == 15) ? 15 : link + 1;
        if (FROM_PCIE && pcie_rst) begin
            if (word != 0) tlp <= tlp + 1;
            word <= 0;
        end else if (send && i_ready) begin
            word <= (word == 17) ? 0       : word + 1;
            tlp  <= (word == 17) ? tlp + 1 : tlp;
        end
    end

    // After the first reset, words in order; after a PERST#, whole TLPs only.
    integer      errors = 0, received = 0, old = 0;
    reg          cut = 1;
    reg  [63:0]  next = 0;
    reg  [31:0]  tlp_at_release = 0;
    always @(posedge o_clk) if (o_valid && !(pcie_rst && !FROM_PCIE)) begin
        received = received + 1;
        if (o_dat[63:0] < next)                                errors = errors + 1; // Stale.
        if (o_dat[63:0] != next && !(cut && o_dat[31:0] == 0)) errors = errors + 1; // Not the next one.
        if (o_first != (o_dat[31:0] == 0))                     errors = errors + 1;
        if (o_dat[63:32] < tlp_at_release)                     old    = old    + 1;
        cut  = 0;
        next = o_last ? {o_dat[63:32] + 32'd1, 32'd0} : o_dat[63:0] + OUT_WORDS;
    end
    always @(posedge pcie_rst) cut = 1;
    always @(negedge pcie_rst) begin cut = 1; tlp_at_release = tlp; end

    integer n;
    initial begin
        repeat (20) @(posedge sys_clk);
        #1 sys_rst = 0; pcie_rst = 0;
        repeat (20) @(posedge sys_clk);
        #1 run = 1;
        for (n = 0; n < 40; n = n + 1) begin
            repeat (100 + 7*n) @(posedge pcie_clk);
            #(n % 8) pcie_rst = 1;
            repeat (n % 2 ? 20 : 500) @(posedge pcie_clk);
            #1 pcie_rst = 0;
        end
        repeat (100) @(posedge pcie_clk);
        $display("errors %0d old %0d received %0d", errors, old, received);
        $finish;
    end
endmodule
"""

# FIFO empty, then a reset of one side: nothing until the next TLP, which arrives whole.
_EMPTY_TESTBENCH = """
`timescale 1ns/1ps
module DFFP #(parameter INIT = 1'b1) (input D, CLK, PRESET, output reg Q);
    initial Q = INIT;
    always @(posedge CLK or posedge PRESET) if (PRESET) Q <= 1; else Q <= D;
endmodule

module tb;
    localparam FROM_PCIE = @FROM_PCIE@, OUT_WORDS = @OUT_WORDS@, WORDS = @WORDS@;
    reg sys_clk = 0, pcie_clk = 0, sys_rst = 1, pcie_rst = 1;
    always #6.667 sys_clk  = ~sys_clk;
    always #4     pcie_clk = ~pcie_clk;
    wire i_clk = FROM_PCIE ? pcie_clk : sys_clk;
    wire o_clk = FROM_PCIE ? sys_clk  : pcie_clk;

    reg         valid = 0;
    reg  [31:0] tlp = 0, word = 0, words = 1;
    wire        i_ready, o_valid, o_last;
    dut dut(.sys_clk(sys_clk), .sys_rst(sys_rst), .pcie_clk(pcie_clk), .pcie_rst(pcie_rst),
        .i_valid(valid), .i_ready(i_ready), .i_first(word == 0), .i_last(word == words - 1), .i_dat({tlp, word}),
        .o_valid(o_valid), .o_ready(1'b1), .o_last(o_last));
    always @(posedge i_clk) if (valid && i_ready) begin
        word <= word + 1;
        if (word == words - 1) valid <= 0;
    end

    reg     idle = 1;
    integer received = 0, old = 0, errors = 0, n;
    always @(posedge o_clk) if (o_valid) begin
        received = received + 1;
        if (idle) old = old + 1;
    end
    initial begin
        repeat (20) @(posedge sys_clk);
        #1 sys_rst = 0; pcie_rst = 0;
        repeat (40) @(posedge sys_clk);
        for (n = 0; n < 200; n = n + 1) begin
            idle = 0; received = 0; word = 0; tlp = n; words = 1 + (n % WORDS); valid = 1;
            repeat (60) @(posedge sys_clk);
            if (received != (words + OUT_WORDS - 1)/OUT_WORDS) errors = errors + 1;
            idle = 1;
            #(1 + (n*37 % 113)*0.1) if (n % 2) sys_rst = 1; else pcie_rst = 1;
            repeat (1 + (n % 5)*(n % 3)) @(posedge i_clk);
            #0.7 sys_rst = 0; pcie_rst = 0;
            repeat (60) @(posedge sys_clk);
        end
        $display("errors %0d old %0d", errors, old);
        $finish;
    end
endmodule
"""

def _simulate_resets(tmp_path, cls, sink_layout, source_layout, testbench, **params):
    if shutil.which("iverilog") is None:
        pytest.skip("Icarus Verilog is required for the PCIe reset simulation")
    dut = LiteXModule()
    dut.cd_sys  = ClockDomain()
    dut.cd_pcie = ClockDomain()
    sink, source = stream.Endpoint(sink_layout), stream.Endpoint(source_layout)
    dut.datapath = cls(sink, source)
    if hasattr(sink, "be"):
        dut.comb += sink.be.eq(2**len(sink.be) - 1)
    ios = {dut.cd_sys.clk, dut.cd_sys.rst, dut.cd_pcie.clk, dut.cd_pcie.rst}
    for prefix, endpoint in (("i", sink), ("o", source)):
        for name in ("valid", "ready", "first", "last", "dat"):
            signal = getattr(endpoint, name)
            signal.name_override = f"{prefix}_{name}"
            ios.add(signal)
    verilog.convert(dut, ios, name="dut", special_overrides=gowin_special_overrides).write(str(tmp_path / "dut.v"))
    for name, value in params.items():
        testbench = testbench.replace(f"@{name}@", str(value))
    (tmp_path / "tb.v").write_text(testbench)
    subprocess.run(["iverilog", "-g2012", "-s", "tb", "-o", "tb.vvp", "tb.v", "dut.v"], cwd=tmp_path, check=True)
    out = subprocess.run(["vvp", "tb.vvp"], cwd=tmp_path, check=True, capture_output=True, text=True).stdout
    return {name: int(n) for name, n in re.findall(r"(\w+) (\d+)", out)}


class _RXDatapath(LiteXModule):
    """RX datapath fed with 64-bit TLPs, one word per beat of the controller."""
    def __init__(self, sink, source):
        beats = stream.Endpoint(phy_layout(256))
        self.comb += sink.connect(beats)
        self.datapath = PipelinedRXDatapath(beats, source)


@needs_litex_cdc_fix
def test_tx_datapath_sends_whole_and_new_tlps_after_perst(tmp_path):
    r = _simulate_resets(tmp_path, PipelinedTXDatapath, phy_layout(64), phy_layout(256), _RESET_TESTBENCH,
        FROM_PCIE=0, OUT_WORDS=4)
    assert r["errors"] == 0 and r["old"] == 0 and r["received"] > 1000


@needs_litex_cdc_fix
def test_rx_datapath_has_no_stale_word_after_perst(tmp_path):
    r = _simulate_resets(tmp_path, _RXDatapath, phy_layout(64), phy_layout(64), _RESET_TESTBENCH,
        FROM_PCIE=1, OUT_WORDS=1)
    assert r["errors"] == 0 and r["old"] == 0 and r["received"] > 1000


@needs_litex_cdc_fix
@pytest.mark.parametrize("cls,layouts,params", [
    (PipelinedTXDatapath, (phy_layout(64), phy_layout(256)), dict(FROM_PCIE=0, OUT_WORDS=4, WORDS=19)),
    (_RXDatapath,         (phy_layout(64), phy_layout(64)),  dict(FROM_PCIE=1, OUT_WORDS=1, WORDS=19)),
    (PipelinedMSICDC,     (msi_layout(),   msi_layout()),    dict(FROM_PCIE=0, OUT_WORDS=1, WORDS=1)),
])
def test_reset_of_an_empty_crossing(tmp_path, cls, layouts, params):
    r = _simulate_resets(tmp_path, cls, *layouts, _EMPTY_TESTBENCH, **params)
    assert r == {"errors": 0, "old": 0}

# Wishbone Register --------------------------------------------------------------------------------

def test_wishbone_register():
    class DUT(LiteXModule):
        def __init__(self):
            self.ram      = wishbone.SRAM(64*4)
            self.register = WishboneRegister(self.ram.bus)
            self.bus      = self.register.master
    dut    = DUT()
    writes = []

    @passive
    def monitor():
        while True:
            bus = dut.ram.bus
            if (yield bus.cyc) & (yield bus.stb) & (yield bus.ack) & (yield bus.we):
                writes.append(((yield bus.adr), (yield bus.dat_w)))
            yield

    def master():
        prng, model = random.Random(5), {}
        for _ in range(200):
            adr = prng.randrange(64)
            if adr not in model or prng.random() < 0.5:
                model[adr] = prng.getrandbits(32)
                yield from dut.bus.write(adr, model[adr])
            else:
                assert (yield from dut.bus.read(adr)) == model[adr]
            assert not (yield dut.ram.bus.cyc) # One access per request.
        assert len(writes) == len(set(writes))
    run_simulation(dut, [master(), monitor()])


def test_csr_bus_with_registers():
    """One CSR access per request, also back to back, with the read data of its CSR."""
    class DUT(LiteXModule):
        def __init__(self):
            self.csr          = csr_bus.Interface(address_width=14, data_width=32)
            self.banks        = [csr_bus.Interface(address_width=14, data_width=32) for _ in range(2)]
            self.bus          = wishbone.Interface(data_width=32)
            self.bridge       = PipelinedWishbone2CSR(self.bus, self.csr)
            self.interconnect = CSRInterconnectRegister([self.csr], self.banks)
            for n, bank in enumerate(self.banks): # Even/odd addresses, registered read data.
                self.sync += bank.dat_r.eq(Mux(bank.adr[0] == n, bank.adr*3, 0))
    dut  = DUT()
    logs = [[], []]

    @passive
    def monitor():
        while True:
            for bank, log in zip(dut.banks, logs):
                if (yield bank.we):
                    log.append(("w", (yield bank.adr), (yield bank.dat_w)))
                if (yield bank.re):
                    log.append(("r", (yield bank.adr)))
            yield

    def master():
        expected = []
        yield dut.bus.sel.eq(0xf)
        for n in range(20):
            if n % 3:
                yield from dut.bus.write(n, 100 + n)
                expected.append(("w", n, 100 + n))
            else:
                assert (yield from dut.bus.read(n)) == 3*n
                expected.append(("r", n))
            for _ in range(n % 4):
                yield
        assert logs == [expected]*2
        # Request held after the response (cyc and stb not released between two accesses).
        del logs[0][:], logs[1][:]
        yield dut.bus.cyc.eq(1)
        yield dut.bus.stb.eq(1)
        yield dut.bus.we.eq(0)
        yield dut.bus.adr.eq(40)
        for n in range(40, 45):
            yield
            while not (yield dut.bus.ack):
                yield
            assert (yield dut.bus.dat_r) == 3*n
            yield dut.bus.adr.eq(n + 1)
        yield dut.bus.cyc.eq(0)
        yield
        yield
        assert logs == [[("r", n) for n in range(40, 45)]]*2
        # Request given up before its response (interconnect timeout): the next one gets its own.
        yield dut.bus.adr.eq(50)
        yield dut.bus.cyc.eq(1)
        yield
        yield
        yield dut.bus.cyc.eq(0)
        yield
        assert (yield from dut.bus.read(61)) == 3*61
    run_simulation(dut, [master(), monitor()])


def test_wishbone_register_forwards_errors_and_drops_abandoned_accesses():
    slave = wishbone.Interface()
    dut   = WishboneRegister(slave)

    def generator():
        yield dut.master.cyc.eq(1)
        yield dut.master.stb.eq(1)
        for _ in range(4):
            yield
            assert not (yield dut.master.ack) | (yield dut.master.err)
        assert (yield slave.cyc)
        yield slave.err.eq(1)
        yield
        yield slave.err.eq(0)
        yield
        assert (yield dut.master.err) and not (yield dut.master.ack)
        yield
        # The access goes on (request held): given up by the master.
        yield
        yield
        assert (yield slave.cyc)
        yield dut.master.cyc.eq(0)
        yield
        yield
        yield
        assert not (yield slave.cyc)
        for _ in range(4):
            assert not (yield dut.master.ack) | (yield dut.master.err)
            yield
    run_simulation(dut, generator())

# SerDes Registers ---------------------------------------------------------------------------------

def test_q1_registers_access():
    dut  = GW5Q1DRP(cd="pcie", timeout=100)
    regs = {0x9085dc: 0x12345678}
    log  = []

    @passive
    def arbiter():
        # As Gowin's arbiter: ready/rd_valid for one cycle, several cycles after the held request.
        while True:
            address = (yield dut.drp_addr)
            if address != 0x900000: # No answer.
                if (yield dut.drp_wr):
                    for _ in range(8):
                        yield
                        assert (yield dut.drp_wr) and (yield dut.drp_addr) == address
                    regs[address] = (yield dut.drp_wdata)
                    log.append(address)
                    yield dut.drp_ready.eq(1)
                    yield
                    yield dut.drp_ready.eq(0)
                    yield
                    yield
                elif (yield dut.drp_rd):
                    for _ in range(8):
                        yield
                    yield dut.drp_rdata.eq(regs.get(address, 0))
                    yield dut.drp_rvalid.eq(1)
                    yield
                    yield dut.drp_rvalid.eq(0)
                    yield dut.drp_rdata.eq(0)
                    yield
                    yield
            yield

    def access(address, ctrl, wdata=0):
        yield dut._addr.storage.eq(address)
        yield dut._wdata.storage.eq(wdata)
        yield dut._ctrl.fields.write.eq(ctrl & 1)
        yield dut._ctrl.fields.read.eq(ctrl >> 1)
        yield
        yield dut._ctrl.fields.write.eq(0)
        yield dut._ctrl.fields.read.eq(0)
        yield
        yield
        assert (yield dut._status.fields.busy)
        while (yield dut._status.fields.busy):
            yield
        return (yield dut._rdata.status), (yield dut._status.fields.error)

    def generator():
        assert (yield from access(0x085dc, 2)) == (0x12345678, 0)
        yield from access(0x083dc, 1, wdata=0x31)
        assert (yield from access(0x083dc, 2)) == (0x31, 0)
        assert log == [0x9083dc] and regs[0x9083dc] == 0x31
        # No answer: error, then usable again.
        assert (yield from access(0x00000, 2))[1] == 1
        assert (yield from access(0x085dc, 2)) == (0x12345678, 0)
    run_simulation(dut, {"sys": generator(), "pcie": arbiter()}, clocks=CLOCKS)


def test_only_q1_registers_can_be_reached():
    dut = GW5Q1DRP(cd="pcie")
    assert len(dut._addr.storage) == 20

    def generator():
        yield dut._addr.storage.eq(0xfffff)
        yield
        yield
        assert (yield dut.drp_addr) == 0x9fffff
    run_simulation(dut, {"sys": generator()}, clocks=CLOCKS)

# PCIe Crossbar ------------------------------------------------------------------------------------

@pytest.mark.parametrize("activity", [1.0, 0.5])
@pytest.mark.parametrize("pipelined", [False, True])
def test_crossbar(pipelined, activity):
    """Two read ports and a write port: Completions answered out of order reach their port in request
    order, and the write port keeps its latency."""
    prng     = random.Random(7)
    crossbar = LitePCIeCrossbar(data_width=64, address_width=32, max_pending_requests=4)
    readers  = [crossbar.get_master_port(read_only=True) for _ in range(2)]
    writer   = crossbar.get_master_port(write_only=True)
    if pipelined:
        add_crossbar_pipelining(crossbar)
    requests = [[(prng.getrandbits(30) & ~0x7, prng.choice([2, 8, 32])) for _ in range(40)] for _ in range(2)]
    writes   = [prng.getrandbits(64) for _ in range(200)]
    received = [[], []]
    written  = []
    latency  = []
    pending  = []

    def word(adr, n):
        return (adr << 32) | n

    def request(port, items):
        for adr, length in items:
            yield port.source.valid.eq(1)
            yield port.source.first.eq(1)
            yield port.source.last.eq(1)
            yield port.source.adr.eq(adr)
            yield port.source.len.eq(length)
            yield port.source.channel.eq(port.channel)
            yield
            while not (yield port.source.ready):
                yield
            yield port.source.valid.eq(0)
            while prng.random() > activity:
                yield

    def write(port):
        yield port.source.we.eq(1)
        yield port.source.first.eq(1)
        yield port.source.last.eq(1)
        for data in writes:
            yield port.source.valid.eq(1)
            yield port.source.dat.eq(data)
            yield
            while not (yield port.source.ready):
                yield
            # Accepted by the PHY side in the same cycle: not held in the crossbar.
            latency.append((yield crossbar.phy_master.source.valid) and (yield crossbar.phy_master.source.we))
            yield port.source.valid.eq(0)
            while prng.random() > activity:
                yield

    @passive
    def read(port, data):
        while True:
            yield port.sink.ready.eq(prng.random() <= activity)
            yield
            if (yield port.sink.valid) and (yield port.sink.ready):
                assert not (yield port.sink.err)
                data.append(((yield port.sink.dat), (yield port.sink.last) and (yield port.sink.end)))

    @passive
    def host_requests():
        source = crossbar.phy_master.source
        while True:
            yield source.ready.eq(prng.random() <= activity)
            yield
            if (yield source.valid) and (yield source.ready):
                if (yield source.we):
                    written.append((yield source.dat))
                else:
                    pending.append(((yield source.tag), (yield source.adr), (yield source.len)))

    def host_completions():
        sink = crossbar.phy_master.sink
        for _ in range(sum(len(r) for r in requests)):
            while not pending:
                yield
            for _ in range(prng.randrange(20)):
                yield
            tag, adr, length = pending.pop(prng.randrange(len(pending)))
            for n in range(length//2):
                yield sink.valid.eq(1)
                yield sink.first.eq(n == 0)
                yield sink.last.eq(n == length//2 - 1)
                yield sink.end.eq(1)
                yield sink.tag.eq(tag)
                yield sink.dat.eq(word(adr, n))
                yield
                while not (yield sink.ready):
                    yield
                yield sink.valid.eq(0)
        for _ in range(300):
            yield

    run_simulation(crossbar, [host_completions(), host_requests(), write(writer),
        *[request(port, items) for port, items in zip(readers, requests)],
        *[read(port, data) for port, data in zip(readers, received)]])
    for data, items in zip(received, requests):
        assert data == [(word(adr, n), n == length//2 - 1) for adr, length in items for n in range(length//2)]
    assert written == writes
    assert all(latency)


@pytest.mark.parametrize("pipelined", [False, True])
def test_crossbar_host_requests(pipelined):
    """The host's requests reach their slave in order, its Completions go straight back."""
    prng     = random.Random(11)
    crossbar = LitePCIeCrossbar(data_width=64, address_width=32, max_pending_requests=4)
    slaves   = [crossbar.get_slave_port(address_decoder=lambda adr, n=n: adr[12] == n) for n in range(2)]
    phy      = crossbar.phy_slave
    if pipelined:
        add_crossbar_pipelining(crossbar)
    requests = [(prng.getrandbits(1), prng.getrandbits(16) << 2, prng.getrandbits(64), prng.getrandbits(8)) for _ in range(200)]
    received = [[], []]
    replies  = []

    def host():
        for we, adr, dat, tag in requests:
            yield phy.sink.valid.eq(1)
            yield phy.sink.first.eq(1)
            yield phy.sink.last.eq(1)
            yield phy.sink.we.eq(we)
            yield phy.sink.adr.eq(adr)
            yield phy.sink.dat.eq(dat)
            yield phy.sink.tag.eq(tag)
            yield
            while not (yield phy.sink.ready):
                yield
            yield phy.sink.valid.eq(0)
            while prng.random() > 0.7:
                yield
        for _ in range(20):
            yield

    @passive
    def slave(port, log):
        while True:
            yield port.sink.ready.eq(prng.random() < 0.7)
            yield
            if (yield port.sink.valid) and (yield port.sink.ready):
                log.append(((yield port.sink.we), (yield port.sink.adr), (yield port.sink.dat), (yield port.sink.tag)))

    def completions():
        yield phy.source.ready.eq(1)
        for n in range(20):
            port = slaves[n % 2]
            yield port.source.valid.eq(1)
            yield port.source.first.eq(1)
            yield port.source.last.eq(1)
            yield port.source.dat.eq(n)
            yield
            while not (yield port.source.ready):
                yield
            replies.append((yield phy.source.dat))
            yield port.source.valid.eq(0)
            yield

    run_simulation(crossbar, [host(), completions(), *[slave(port, log) for port, log in zip(slaves, received)]])
    for n, log in enumerate(received):
        assert log == [r for r in requests if (r[1] >> 12) & 1 == n]
    assert replies == list(range(20))
