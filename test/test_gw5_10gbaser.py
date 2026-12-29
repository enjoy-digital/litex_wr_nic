#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""GW5_10GBASER/GW5_5GBASER: SerDes configuration for both Q1 lanes, and the datapath in simulation
with a sys clock slower than the line (frames sent without gaps, line rate bursts received)."""

import hashlib
import random
import re
import zlib

import pytest

from migen import *
from migen.fhdl.structure import _Assign

from litex.gen.sim import run_simulation, passive
from litex.soc.interconnect import stream

from litex_boards.platforms import sipeed_tang_mega_138k_pro

from liteeth.common import eth_phy_description
from liteeth.fifo import PacketDropFIFO
from liteeth.mac.core import LiteEthMACCore

from liteeth.phy.parallel.xgmii import (LiteEthPHYXGMIIPads, LiteEthPHYXGMIIRX,
    LiteEthPHYXGMIITX)
from liteeth.phy.serial.baser.pcs.ber_mon import PCSRXBERMonitor
from liteeth.phy.serial.baser.pcs.common import *
from liteeth.phy.serial.baser.pcs.encoder import XGMIIBaseREncoder
from liteeth.phy.serial.baser.pcs.watchdog import PCSRXWatchdog

from litex_wr_nic.gateware.baser_pipelining import (PCSRXFastBERMonitor, PCSRXFastWatchdog,
    XGMIIAlignedTX, XGMIIFastBaseREncoder, XGMIIFastRX)
from litex_wr_nic.gateware.gw5_10gbaser import GW5_10GBASER, GW5_5GBASER
from litex_wr_nic.gateware.gw5_q1_2500_config import serdes_2500_csr
from litex_wr_nic.gateware.gw5_q1_10g_config import (serdes_baser_csr, serdes_baser_generated,
    serdes_baser_toml)
from litex_wr_nic.gateware.gw5_q1_dual_config import dual_serdes_csr
from litex_wr_nic.gateware.mac_pipelining import (PipelinedPacketFIFO,
    add_mac_pipelining, add_resynchronized_domain, replace_logic)
from litex_wr_nic.gateware.nic.ring_sram import LiteEthMACSRAMWriter

# Clock periods in ps: 75 MHz sys, 161.13 MHz lanes.
CLOCKS = {"sys": 13333, "eth_tx": 6206, "eth_rx": 6206}

# SerDes Configuration -----------------------------------------------------------------------------

def _writes(csr):
    return [(int(a, 16), int(v, 16)) for a, v in
        re.findall(r"upar_write_driver\((0x[0-9a-fA-F]+),(0x[0-9a-fA-F]+)\)", csr)]


@pytest.mark.parametrize("linerate,checksum", [
    (10.3125e9, "406fd741d0e76f91cbb3236abd94ff2493ec0f75ae625361364863f7b7e1caa8"),
    (5.15625e9, "a26ba187d7188799f1f6f9962db07b3da395f5659e0b47b3eeaaf92576cb30af"),
])
def test_configuration_matches_the_generator(linerate, checksum):
    # SHA256 of Gowin 1.9.12.04's ordered register writes for serdes_baser_toml(linerate).
    writes = re.findall(r"^upar_write_driver\([^)]*\)", serdes_baser_generated(linerate), re.M)
    assert hashlib.sha256(("\n".join(writes) + "\n").encode()).hexdigest() == checksum
    toml = serdes_baser_toml(linerate)
    assert toml.count(f'"{linerate/1e9:g}G"') == 4 and toml.count("enable = true") >= 3


def test_configuration_changes_to_the_generated_writes():
    generated, used = _writes(serdes_baser_generated()), _writes(serdes_baser_csr())
    # The Q0 write the tested PCIe images do not have is dropped, the rest stays in order.
    generated.remove((0x808708, 0x101))
    # Lane 1's own RX couple mode register is also written, as lane 0's.
    assert used.count((0x9083dc, 0x31)) == used.count((0x9082dc, 0x31)) == 1
    used.remove((0x9083dc, 0x31))
    # Manual CTLE on lane 1 only.
    for write in [(0x9083d0, 0x99991), (0x9083d4, 0x44441), (0x9005a2, 0x10000)]:
        assert used.count(write) == 1
        used.remove(write)
    assert len(generated) == len(used)
    changes = [(g, u) for g, u in zip(generated, used) if g != u]
    # CDR VCO bias 14 on both lanes (LiteEth's override), signal detect threshold and CTLE mode of lane 1.
    assert sorted(changes) == [((0x90025c, 0xd1), (0x90025c, 0x7d)), ((0x90045c, 0xd1), (0x90045c, 0x5d)),
        ((0x9005a7, 0), (0x9005a7, 0x60000000))]
    # 5 Gb/s: the generator's bias, signal detect threshold 3 instead of 6 on both lanes.
    generated = _writes(serdes_baser_generated(5.15625e9))
    generated.remove((0x808708, 0x101))
    used = _writes(serdes_baser_csr(5.15625e9))
    used.remove((0x9083dc, 0x31))
    assert len(generated) == len(used)
    changes = [(g, u) for g, u in zip(generated, used) if g != u]
    assert sorted(changes) == [((0x90025c, 0xd1), (0x90025c, 0x71)), ((0x90045c, 0xd1), (0x90045c, 0x71))]


def test_signal_detect_threshold():
    """Thresholds ([7:5]) of both lanes: SFP1 lost its link with the generator's 6, and with 4 at 10.3125 Gb/s."""
    for linerate, thresholds in ((10.3125e9, [3, 2]), (5.15625e9, [3, 3])):
        used = dict(_writes(serdes_baser_csr(linerate)))
        assert [used[address] >> 5 for address in (0x90025c, 0x90045c)] == thresholds


@pytest.mark.parametrize("linerate", [10.3125e9, 5.15625e9])
def test_configuration_writes_outside_q1_as_the_basex_ones(linerate):
    """PCIe (Q0) must see exactly the writes of the configurations tested with it."""
    def outside_q1(csr):
        return [(a, v) for a, v in _writes(csr) if (a >> 20) != 0x9]
    assert outside_q1(serdes_baser_csr(linerate)) == outside_q1(serdes_2500_csr)
    assert outside_q1(serdes_baser_csr(linerate)) == outside_q1(dual_serdes_csr)


def test_lanes_match_liteeth_single_lane_configurations():
    from liteeth.phy.serial.baser.pma.gw5_config import _serdes_csr
    dual = dict(_writes(serdes_baser_csr()))
    for lane in (0, 1):
        single = dict(_writes(_serdes_csr[lane]))
        # Lane blocks: PCS (0x909000), CPLL (0x90a000), PMA (0x908200, 0x900200).
        ranges = [(0x909000 + 0x200*lane, 0x200), (0x90a000 + 0x200*lane, 0x200),
            (0x908200 + 0x100*lane, 0x100), (0x900200 + 0x200*lane, 0x200)]
        regs = [r for r in single if any(base <= r < base + size for base, size in ranges)]
        assert len(regs) > 80
        if lane == 1:
            regs.remove(0x9005a7) # Manual CTLE.
            regs.remove(0x90045c) # Signal detect threshold.
        for reg in regs:
            assert dual[reg] == single[reg], hex(reg)

# Datapath -----------------------------------------------------------------------------------------

def _frame(n, length):
    return [(i*7 + n) & 0xff for i in range(length)]


def _words(frame):
    for i in range(0, len(frame), 8):
        word = frame[i:i + 8]
        yield sum(b << 8*n for n, b in enumerate(word)), (1 << len(word)) - 1, i + 8 >= len(frame)


def _send(endpoint, frames, gap=0):
    for frame in frames:
        for data, be, last in _words(frame):
            yield endpoint.valid.eq(1)
            yield endpoint.data.eq(data)
            yield endpoint.be.eq(be)
            yield endpoint.last.eq(last)
            yield
            while not (yield endpoint.ready):
                yield
        yield endpoint.valid.eq(0)
        yield endpoint.last.eq(0)
        for _ in range(gap):
            yield


@passive
def _receive(endpoint, frames):
    frame = []
    yield endpoint.ready.eq(1)
    while True:
        if (yield endpoint.valid):
            assert not ((yield endpoint.error) & (yield endpoint.be))
            data, be = (yield endpoint.data), (yield endpoint.be)
            frame += [(data >> 8*n) & 0xff for n in range(8) if be & (1 << n)]
            if (yield endpoint.last):
                frames.append(frame)
                frame = []
        yield


def _wait(condition, cycles):
    for _ in range(cycles):
        if (yield condition):
            return
        yield
    raise AssertionError("timeout")


def _phy(cls=GW5_10GBASER, delay=0, **kwargs):
    """PHY with its lane looped back, the serial stream delayed by `delay` bits."""
    phy   = cls(sipeed_tang_mega_138k_pro.Platform(), lane=1, with_csr=False, **kwargs)
    lane  = phy.serdes
    words = Signal(128)
    phy.line_errors = Signal(64) # Bits to flip in the word sent.
    phy.sync.eth_tx += words.eq(Cat(words[64:],
        Cat(*[lane.tx_data[10*n:10*n + 8] for n in range(8)]) ^ phy.line_errors))
    rx_word = words[64 - delay:128 - delay]
    phy.comb += [
        lane.rx_data.eq(Cat(*[Cat(rx_word[8*n:8*(n + 1)], Constant(0, 2)) for n in range(8)])),
        lane.rx_valid.eq(1),
        lane.pll_lock.eq(1),
        lane.cdr_lock.eq(1),
    ]
    return phy


@pytest.mark.parametrize("cls", [GW5_10GBASER, GW5_5GBASER])
def test_phy_has_no_quad_or_configuration(cls):
    platform = sipeed_tang_mega_138k_pro.Platform()
    phy = cls(platform, lane=0, sys_clk_freq=75e6, link_down_reset_time=2.0)
    assert platform.toolchain.additional_tcl_commands == []
    assert not [s for s in phy.pma._fragment.specials if getattr(s, "of", None) == "GTR12_QUAD"]
    assert phy.tx_clk_freq == phy.linerate/64 and len(phy.serdes.tx_data) == 80
    assert hasattr(phy, "_link_resets")


@pytest.mark.parametrize("delay", [0, 37])
def test_mac_and_phy_with_a_sys_clock_slower_than_the_line(delay):
    """Back-to-back frames through the MAC (stages in sys) and the PHY: none lost, no gap in a frame
    at the PHY although sys only feeds it at half the line rate."""
    phy = _phy(delay=delay)
    dut = LiteEthMACCore(phy, dw=64, with_sys_datapath=True, rx_cdc_depth=phy.mac_rx_cdc_depth,
        rx_cdc_buffered=True, sys_clk_freq=75e6)
    add_mac_pipelining(dut, rx_cdc_depth=GW5_10GBASER.mac_rx_cdc_depth)
    dut.submodules.phy = phy
    dut.clock_domains.cd_sys = ClockDomain()
    frames   = [_frame(n, length) for n, length in enumerate([1514, 1514, 1514, 60, 61, 1513, 64, 1514])]
    received = []
    gaps     = []

    @passive
    def check_tx_gaps():
        in_frame = False
        while True:
            valid, ready, last = (yield phy.sink.valid), (yield phy.sink.ready), (yield phy.sink.last)
            if in_frame and not valid:
                gaps.append(1)
            if valid and ready:
                in_frame = not last
            yield

    def tx():
        yield from _wait(phy.pcs.rx_block_lock, 6000)
        for _ in range(100):
            yield
        yield from _send(dut.sink, frames)
        for _ in range(2500):
            if len(received) == len(frames):
                break
            yield

    run_simulation(dut, {"sys": [tx(), _receive(dut.source, received)], "eth_tx": [check_tx_gaps()]},
        clocks=CLOCKS)
    # Frames come back without preamble/FCS, short ones not padded beyond 60 bytes.
    assert received == frames
    assert gaps == []


class _LinePHY(Module):
    """A PHY interface at the 10GBASE-R lane clock (frames driven by the test)."""
    dw          = 64
    tx_clk_freq = GW5_10GBASER.tx_clk_freq
    rx_clk_freq = GW5_10GBASER.rx_clk_freq
    def __init__(self):
        self.sink   = stream.Endpoint(eth_phy_description(64))
        self.source = stream.Endpoint(eth_phy_description(64))
        self.clock_domains.cd_eth_tx = ClockDomain(reset_less=True)
        self.clock_domains.cd_eth_rx = ClockDomain(reset_less=True)
        self.comb += self.sink.ready.eq(1)


def _wire(frame):
    return [0x55]*7 + [0xd5] + frame + list(zlib.crc32(bytes(frame)).to_bytes(4, "little"))


@pytest.mark.parametrize("nframes,lossless", [(10, True), (24, False)])
def test_line_rate_bursts(nframes, lossless):
    """Line rate bursts into a 75 MHz sys: 10 full-size frames fit; in longer ones whole frames are
    dropped, the others stay complete and in order, up to the NIC's SRAM writer (which needs a cycle
    between frames: the removed preamble gives it)."""
    phy = _LinePHY()
    dut = LiteEthMACCore(phy, dw=64, with_sys_datapath=True,
        rx_cdc_depth=GW5_10GBASER.mac_rx_cdc_depth, rx_cdc_buffered=True, sys_clk_freq=75e6)
    add_mac_pipelining(dut, rx_cdc_depth=GW5_10GBASER.mac_rx_cdc_depth)
    dut.submodules.phy = phy
    dut.clock_domains.cd_sys = ClockDomain()
    writer = LiteEthMACSRAMWriter(256, nslots=32)
    dut.submodules.writer = writer
    dut.comb += [
        dut.source.connect(writer.sink),
        writer.desc.ready.eq(1),   # PCIe DMA that takes everything.
        writer.source.ready.eq(1),
    ]
    frames   = [_frame(n, 1514 - n) for n in range(nframes)]
    received = []
    lengths  = []
    errors   = {}

    @passive
    def slots():
        yield writer._enable.storage.eq(1)
        yield writer._pending_clear.storage.eq(2**32 - 1)
        yield writer._pending_clear.re.eq(1)
        while True:
            if (yield writer.stat_fifo.source.valid) and (yield writer.stat_fifo.source.ready):
                lengths.append((yield writer.stat_fifo.source.length))
            yield

    @passive
    def dma():
        while True:
            if (yield writer.busy_fifo.source.valid):
                yield writer.done.eq(1)
                yield
                yield writer.done.eq(0)
                yield
                yield
            yield

    def line():
        for _ in range(50):
            yield
        yield from _send(phy.source, [_wire(f) for f in frames], gap=1)
        for _ in range(8000):
            yield
        errors["crc"]      = (yield dut.rx_datapath.crc_errors.status)
        errors["preamble"] = (yield dut.rx_datapath.preamble_errors.status)
        errors["drops"]    = (yield dut.rx_datapath.drops.status)
        errors["slots"]    = (yield writer._errors.status)

    run_simulation(dut, {"sys": [slots(), dma(), _receive(dut.source, received)], "eth_rx": [line()]},
        clocks=CLOCKS)
    assert lengths == [len(f) for f in received]
    kept = [frames.index(f) for f in received]
    assert kept == sorted(kept)
    assert errors == {"crc": 0, "preamble": 0, "slots": 0, "drops": nframes - len(kept)}
    assert (len(kept) == nframes) if lossless else (10 <= len(kept) < nframes)


def test_prbs31_errors():
    """PRBS31 over the looped back line: no error, then 3 counts per flipped bit."""
    phy = _phy(with_prbs=True)
    dut = Module()
    dut.submodules.phy = phy
    dut.clock_domains.cd_sys = ClockDomain()
    counts = []

    def flip(bits):
        yield phy.line_errors.eq(bits)
        yield
        yield phy.line_errors.eq(0)

    def generator():
        yield phy.tx_prbs31_enable.eq(1)
        for _ in range(200):
            yield
        yield phy.rx_prbs31_enable.eq(1)
        # First count: a slip requested before the checker was enabled can add errors, according to
        # the phase of the blocks. Then, no more error without flipped bits.
        for bits in (0, 0, 1 << 5, (1 << 40) | (1 << 3), 0b111):
            yield from flip(bits)
            for _ in range(200):
                yield
            counts.append((yield phy.rx_prbs_errors))

    run_simulation(dut, {"eth_tx": generator()}, clocks=CLOCKS)
    assert [count - counts[0] for count in counts] == [0, 0, 3, 9, 18]


def test_link_down_without_a_recovered_clock():
    """The PCS status keeps its value when the recovered clock stops: the eth_rx reset (CDR lock lost)
    still takes the link down, and resets the PHY."""
    phy = GW5_10GBASER(sipeed_tang_mega_138k_pro.Platform(), lane=0, with_csr=False,
        sys_clk_freq=1e6, link_down_reset_time=100e-6)
    # Stopped clock: its registers replaced by constants.
    pcs = phy.pcs
    status, = [s for s in phy._fragment.comb if isinstance(s, _Assign) and s.r is pcs.rx_status]
    phy._fragment.comb.remove(status)
    phy.comb += status.l.eq(1)
    phy.clock_domains.cd_sys = ClockDomain()
    results = []
    def gen():
        yield phy.serdes.cdr_lock.eq(1)
        for _ in range(300):
            yield
        results.append(((yield phy.link_up), (yield phy.link_down_reset.count)))
        yield phy.serdes.cdr_lock.eq(0)
        for _ in range(300):
            yield
        results.append(((yield phy.link_up), (yield phy.link_down_reset.count)))
    run_simulation(phy, {"sys": [gen()]}, clocks={"sys": 1000000, "eth_tx": 6206, "eth_rx": 6206})
    assert results == [(1, 0), (0, 1)]


def test_link_down_reset():
    """The PHY resets itself while the link is down (no loopback: no block lock)."""
    phy = GW5_10GBASER(sipeed_tang_mega_138k_pro.Platform(), lane=0, with_csr=False,
        sys_clk_freq=1e6, link_down_reset_time=100e-6)
    phy.clock_domains.cd_sys = ClockDomain()
    resets = []
    def gen():
        for _ in range(3000):
            resets.append((yield phy.serdes.reset))
            yield
    run_simulation(phy, {"sys": [gen()]}, clocks={"sys": 10, "eth_tx": 10, "eth_rx": 10})
    assert sum(1 for a, b in zip(resets, resets[1:]) if b and not a) >= 2


def test_no_link_down_reset_with_the_prbs31_checker():
    """PRBS31 has no blocks, so no link: the checker's enable (CSR) holds the reset off."""
    phy = GW5_10GBASER(sipeed_tang_mega_138k_pro.Platform(), lane=0, with_prbs=True,
        sys_clk_freq=1e6, link_down_reset_time=100e-6)
    phy.clock_domains.cd_sys = ClockDomain()
    counts = []
    def gen():
        for enable in (1, 0):
            yield phy._control.fields.rx_prbs31_enable.eq(enable)
            start = (yield phy.link_down_reset.count)
            for _ in range(1500):
                yield
            counts.append((yield phy.link_down_reset.count) - start)
    run_simulation(phy, {"sys": [gen()]}, clocks={"sys": 10, "eth_tx": 10, "eth_rx": 10})
    assert counts[0] == 0 and counts[1] >= 1


@pytest.mark.parametrize("seed", range(6))
def test_monitors_behave_as_liteeth_ones(seed):
    """Same outputs as LiteEth's monitors, whose inputs are delayed by the added input register."""
    window = 40 if seed % 2 else 1500 # 1500: more than the 1023 bad blocks of a bad window.
    class DUT(Module):
        def __init__(self):
            for name in ("ref", "fast"):
                ber      = PCSRXBERMonitor(count_125us=window, threshold=4 if seed % 2 else 16)
                watchdog = PCSRXWatchdog(count_125us=window)
                if name == "fast":
                    replace_logic(ber,      PCSRXFastBERMonitor(ber))
                    replace_logic(watchdog, PCSRXFastWatchdog(watchdog, count_125us=window))
                setattr(self.submodules, f"{name}_ber", ber)
                setattr(self.submodules, f"{name}_watchdog", watchdog)
    dut = DUT()
    prng    = random.Random(seed)
    inputs  = []
    outputs = {"ref": [], "fast": []}

    def gen():
        idle  = dict(hdr=0b10, lock=0, bad=0, seq=0, hi_ber=0)
        previous = idle
        for cycle in range(45*window if seed % 2 else 20*window):
            if cycle % (3*window) == 0:
                bad_hdr  = prng.choice([0, 0, 0.02, 0.2])
                bad      = prng.choice([0, 0, 0, 0.95])
                unlocks  = prng.choice([0, 0, 0.002])
                # 0/1: a good link, then bad blocks/no control blocks.
                if seed in (0, 1): bad_hdr, bad, unlocks = 0, 0.95*(cycle > 18*window), 0
            valid_hdrs = [0b10] if (seed == 1 and cycle > 18*window) else [0b01, 0b10]
            now = dict(
                hdr    = prng.choice([0b00, 0b11] if prng.random() < bad_hdr else valid_hdrs),
                lock   = int(cycle > 5 and prng.random() >= unlocks),
                bad    = int(prng.random() < bad),
                seq    = int(prng.random() < bad),
                hi_ber = int(prng.random() < unlocks))
            for name, i in (("ref", previous), ("fast", now)):
                ber, watchdog = getattr(dut, name + "_ber"), getattr(dut, name + "_watchdog")
                yield ber.serdes_rx_hdr.eq(i["hdr"])
                yield ber.block_lock.eq(i["lock"])
                yield watchdog.serdes_rx_hdr.eq(i["hdr"])
                yield watchdog.rx_block_lock.eq(i["lock"])
                yield watchdog.rx_bad_block.eq(i["bad"])
                yield watchdog.rx_sequence_error.eq(i["seq"])
                yield watchdog.rx_high_ber.eq(i["hi_ber"])
                outputs[name].append(((yield ber.rx_high_ber), (yield watchdog.rx_status),
                    (yield watchdog.serdes_rx_reset_req)))
            previous = now
            yield

    run_simulation(dut, gen())
    assert outputs["fast"] == outputs["ref"]
    if seed in (0, 1):
        assert any(o[1] for o in outputs["ref"]) # Status, and reset request.
        assert any(o[2] for o in outputs["ref"]) or seed == 0


def test_encoder_behaves_as_liteeth_one():
    class DUT(Module):
        def __init__(self):
            self.submodules.ref  = XGMIIBaseREncoder(with_pipelining=True)
            self.submodules.fast = XGMIIBaseREncoder(with_pipelining=True)
            replace_logic(self.fast, XGMIIFastBaseREncoder(self.fast))
    dut   = DUT()
    prng  = random.Random(0)
    codes = list(CTRL_CODES) + [XGMII_START, XGMII_TERM, XGMII_SEQ_OS, XGMII_SIG_OS]
    txcs  = [0x00, 0x1f, 0x11, 0x01, 0xf1, 0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe0, 0xc0, 0x80]
    seen  = set()
    outputs = {"ref": [], "fast": []}

    def transfer():
        txc = prng.choice(txcs) if prng.random() < 0.95 else prng.getrandbits(8)
        txd = [prng.choice(codes if prng.random() < 0.5 else [XGMII_IDLE]) if txc & (1 << n)
            else prng.getrandbits(8) for n in range(8)]
        # Mostly transfers with a block format.
        if prng.random() < 0.8 and txc:
            first = (txc & -txc).bit_length() - 1
            if txc == (0xff << first) & 0xff: txd[first] = prng.choice([XGMII_TERM, XGMII_IDLE])
            if txc in (0x01, 0x11, 0xf1):     txd[0]     = prng.choice([XGMII_START, XGMII_SEQ_OS])
            if txc in (0x1f, 0x11):           txd[4]     = prng.choice([XGMII_START, XGMII_SEQ_OS])
        return txc, int.from_bytes(bytes(txd), "little")

    def gen():
        for _ in range(20000):
            txc, txd = transfer()
            for name in outputs:
                encoder = getattr(dut, name)
                yield encoder.xgmii_txc.eq(txc)
                yield encoder.xgmii_txd.eq(txd)
                outputs[name].append(((yield encoder.encoded_tx_data), (yield encoder.encoded_tx_hdr),
                    (yield encoder.tx_bad_block)))
            yield

    run_simulation(dut, gen())
    assert outputs["fast"][10:] == outputs["ref"][9:-1]
    blocks = {(data & 0xff) for data, hdr, bad in outputs["ref"][10:] if hdr == SYNC_CTRL and not bad}
    assert blocks == set(BLOCK_TYPES)


@pytest.mark.parametrize("seed", range(4))
def test_packet_drop_fifo(seed):
    """Only whole packets, in order, and as many drops as packets missing."""
    prng   = random.Random(seed)
    layout = eth_phy_description(64)
    dut    = PacketDropFIFO(layout, payload_depth=64)
    replace_logic(dut, PipelinedPacketFIFO(dut, payload_depth=64))
    packets  = [[prng.getrandbits(64) for _ in range(prng.choice([1, 2, 3, 20, 59, 60, 63, 64, 80]))] for _ in range(300)]
    received = []
    drops    = [0]
    slow     = seed/3

    def writer():
        for packet in packets:
            for n, data in enumerate(packet):
                yield dut.sink.valid.eq(1)
                yield dut.sink.data.eq(data)
                yield dut.sink.last.eq(n == len(packet) - 1)
                yield
                if prng.random() < 0.1:
                    yield dut.sink.valid.eq(0)
                    yield
            yield dut.sink.valid.eq(0)
            for _ in range(prng.choice([0, 1, 10])):
                yield
        for _ in range(1000):
            yield

    @passive
    def reader():
        packet = []
        while True:
            yield dut.source.ready.eq(prng.random() >= 0.6*slow)
            yield
            if (yield dut.source.valid) and (yield dut.source.ready):
                packet.append((yield dut.source.data))
                if (yield dut.source.last):
                    received.append(packet)
                    packet = []

    @passive
    def count_drops():
        while True:
            drops[0] += (yield dut.drop)
            yield

    run_simulation(dut, [writer(), reader(), count_drops()])
    kept = iter(packets)
    assert all(packet in kept for packet in received) # In order, complete.
    assert len(received) + drops[0] == len(packets)
    assert drops[0] >= sum(len(p) == 80 for p in packets)
    assert len(received) > 100


def test_xgmii_receiver_behaves_as_liteeth_one():
    """Frames of all lengths and start lanes, also cut or without preamble: the same stream."""
    class DUT(Module):
        def __init__(self):
            self.pads = LiteEthPHYXGMIIPads()
            self.submodules.ref  = LiteEthPHYXGMIIRX(self.pads, 64, with_pipelining=True)
            self.submodules.fast = LiteEthPHYXGMIIRX(self.pads, 64, with_pipelining=True)
            replace_logic(self.fast, XGMIIFastRX(self.fast, self.pads))
    dut   = DUT()
    prng  = random.Random(0)
    chars = [] # (control, character)
    for n in range(400):
        while len(chars) % 4:
            chars.append((1, XGMII_IDLE))
        frame = [prng.choice([prng.getrandbits(8), XGMII_TERM, XGMII_START]) for _ in range(prng.choice([n % 40, 60]))]
        start = [(1, XGMII_START)] + [(0, 0x55)]*6 + [(0, 0xd5 if prng.random() < 0.9 else 0x55)]
        chars += start + [(0, c) for c in frame] + [(1, XGMII_TERM)]
        chars += [(1, XGMII_IDLE)]*prng.choice([5, 6, 7, 11, 12, 13, 40])
    outputs = {"ref": [], "fast": []}

    def gen():
        for i in range(0, len(chars) - 8, 8):
            yield dut.pads.rx_ctl.eq(sum(c << n for n, (c, _) in enumerate(chars[i:i + 8])))
            yield dut.pads.rx_data.eq(sum(d << 8*n for n, (_, d) in enumerate(chars[i:i + 8])))
            for name, out in outputs.items():
                source = getattr(dut, name).source
                beat   = 0
                if (yield source.valid):
                    beat = ((yield source.data), (yield source.be), (yield source.first), (yield source.last))
                out.append(beat)
            yield

    run_simulation(dut, gen())
    # Same beats, a fixed number of cycles later.
    assert outputs["fast"][1:] == outputs["ref"][:-1]
    assert sum(1 for beat in outputs["ref"] if beat and beat[3]) > 300


def test_xgmii_transmitter():
    """Through LiteEth's receiver: the frames sent; and 12 bytes or more between frames."""
    class DUT(Module):
        def __init__(self):
            self.pads = LiteEthPHYXGMIIPads()
            self.submodules.tx = LiteEthPHYXGMIITX(self.pads, 64)
            self.tx.pads = self.pads
            replace_logic(self.tx, XGMIIAlignedTX(self.tx, valid=self.tx.sink.valid))
            self.submodules.rx = LiteEthPHYXGMIIRX(self.pads, 64)
            self.comb += [
                self.pads.rx_ctl.eq(self.pads.tx_ctl),
                self.pads.rx_data.eq(self.pads.tx_data),
            ]
    dut      = DUT()
    frames   = [[0x55]*7 + [0xd5] + _frame(n, 64 + n % 9) for n in range(40)]
    received = []
    chars    = []

    @passive
    def monitor():
        while True:
            ctl, data = (yield dut.pads.tx_ctl), (yield dut.pads.tx_data)
            chars.extend(((ctl >> n) & 1, (data >> 8*n) & 0xff) for n in range(8))
            yield

    def gen():
        yield from _send(dut.tx.sink, frames)
        for _ in range(20):
            yield

    run_simulation(dut, [gen(), _receive(dut.rx.source, received), monitor()])
    assert received == frames
    starts = [n for n, c in enumerate(chars) if c == (1, XGMII_START)]
    ends   = [n for n, c in enumerate(chars) if c == (1, XGMII_TERM)]
    assert len(starts) == len(ends) == len(frames)
    assert all(12 <= s - e <= 24 for e, s in zip(ends, starts[1:]))


def test_resynchronized_domain():
    """The MAC domain: same clock, reset synchronizer preset by the PHY one (also without a clock)."""
    from litex.build.gowin.common import GowinAsyncResetSynchronizer
    from migen.fhdl.verilog import convert
    from migen.genlib.resetsync import AsyncResetSynchronizer
    class DUT(Module):
        def __init__(self):
            self.clock_domains.cd_eth_tx = ClockDomain()
            add_resynchronized_domain(self, "mac_tx", self.cd_eth_tx)
            self.count = Signal(4, reset_less=True)
            self.sync.mac_tx += self.count.eq(self.count + 1)
    dut = DUT()
    verilog = str(convert(dut, {dut.cd_eth_tx.clk, dut.cd_eth_tx.rst, dut.count},
        special_overrides={AsyncResetSynchronizer: GowinAsyncResetSynchronizer}))
    assert set(re.findall(r"posedge (\w+)", verilog)) == {"eth_tx_clk"}
    assert verilog.count("DFFP ") == 2 and verilog.count(".PRESET(eth_tx_rst)") == 2
    assert ".Q(mac_tx_rst)" in verilog
