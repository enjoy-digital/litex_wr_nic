#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from types import SimpleNamespace

from migen import *
from migen.sim import passive

from litex.soc.cores.code_8b10b import K, Encoder

from litex_wr_nic.gateware.wr_phy import GW5WRPHY, CommaAligner, gw5_disable_word_align

# Helpers ------------------------------------------------------------------------------------------

class RawLoopback:
    def __init__(self, lane, valid=1, aligned=1):
        self.lane    = lane
        self.valid   = valid
        self.aligned = aligned

    def lower(self, instance):
        assert instance.of == "GTR12_QUAD"
        n       = self.lane
        model   = Module()
        reset_n = instance.get_io(f"FABRIC_LN{n}_RSTN_I")
        model.comb += [
            instance.get_io(f"FABRIC_LN{n}_RXDATA_O").eq(instance.get_io(f"FABRIC_LN{n}_TXDATA_I")),
            instance.get_io(f"FABRIC_LN{n}_RX_VLD_OUT").eq(reset_n & self.valid),
            instance.get_io(f"LANE{n}_RX_IF_FIFO_EMPTY").eq(~(reset_n & self.valid)),
            instance.get_io(f"FABRIC_LANE{n}_CMU_OK_O").eq(reset_n),
            instance.get_io(f"FABRIC_LN{n}_PMA_RX_LOCK_O").eq(reset_n),
            instance.get_io(f"LANE{n}_ALIGN_LINK").eq(reset_n & self.aligned),
        ]
        return model

class ShiftedLoopback(RawLoopback):
    """Raw loopback that delays the bit stream by ``shift`` bits (an unaligned word boundary)."""
    def __init__(self, lane, shift):
        super().__init__(lane)
        self.shift = shift

    def lower(self, instance):
        model = Module()
        n     = self.lane
        rx, tx = instance.get_io(f"FABRIC_LN{n}_RXDATA_O"), instance.get_io(f"FABRIC_LN{n}_TXDATA_I")
        previous = Signal(10)
        model.sync.wr_phy_tx += previous.eq(tx[:10])
        window = Cat(previous, tx[:10])
        model.comb += [
            rx.eq(window[10 - self.shift:20 - self.shift] if self.shift else tx[:10]),
            instance.get_io(f"FABRIC_LN{n}_RX_VLD_OUT").eq(instance.get_io(f"FABRIC_LN{n}_RSTN_I")),
            instance.get_io(f"LANE{n}_RX_IF_FIFO_EMPTY").eq(~instance.get_io(f"FABRIC_LN{n}_RSTN_I")),
            instance.get_io(f"FABRIC_LANE{n}_CMU_OK_O").eq(instance.get_io(f"FABRIC_LN{n}_RSTN_I")),
            instance.get_io(f"FABRIC_LN{n}_PMA_RX_LOCK_O").eq(instance.get_io(f"FABRIC_LN{n}_RSTN_I")),
            instance.get_io(f"LANE{n}_ALIGN_LINK").eq(0),
        ]
        return model

# Gowin WR PHY Tests -------------------------------------------------------------------------------

def test_raw_phy_preserves_data_and_control_symbols_on_both_lanes():
    for lane in (0, 1):
        platform = SimpleNamespace(devicename="GW5AST-138B",
            toolchain=SimpleNamespace(additional_tcl_commands=[]))
        dut = GW5WRPHY(platform, lane=lane)
        dut.cd_sys = ClockDomain("sys")
        seen = []
        expected = [(n, 0) for n in range(256)] + [(K(x, y), 1)
            for x, y in [(28, 5), (27, 7), (29, 7), (30, 7), (23, 7), (28, 7)]]

        @passive
        def receiver():
            while True:
                if not (yield dut.rx_error):
                    seen.append(((yield dut.rx_data), (yield dut.rx_k)))
                yield

        def sender():
            yield dut.tx_data.eq(K(28, 5))
            yield dut.tx_k.eq(1)
            for _ in range(20):
                yield
            for value, k in expected:
                yield dut.tx_data.eq(value)
                yield dut.tx_k.eq(k)
                yield
            yield dut.tx_data.eq(K(28, 5))
            yield dut.tx_k.eq(1)
            for _ in range(20):
                yield
            assert any(seen[i:i+len(expected)] == expected for i in range(len(seen)))

        run_simulation(dut, {"wr_phy_tx": sender(), "wr_phy_rx": receiver()},
            clocks            = {"sys": 16, "wr_phy_tx": 8, "wr_phy_rx": 8},
            special_overrides = {Instance: RawLoopback(lane)},
        )


def test_receive_gaps_follow_decoder_latency_and_alignment_loss_recovers():
    platform = SimpleNamespace(devicename="GW5AST-138B",
        toolchain=SimpleNamespace(additional_tcl_commands=[]))
    dut = GW5WRPHY(platform)
    dut.cd_sys = ClockDomain("sys")
    valid   = Signal(reset=1)
    aligned = Signal(reset=1)

    def stimulus():
        yield dut.tx_data.eq(K(28, 5))
        yield dut.tx_k.eq(1)
        for _ in range(20):
            yield
        assert (yield dut.ready)
        assert (yield from dut.status.read()) == 0x1f
        # Both qualifiers must follow the symbol through the decoder pipeline.
        for qualifier in (valid, aligned):
            history = [1, 1]
            for value in [1, 0, 1, 1, 0, 0, 1, 1, 1]:
                yield qualifier.eq(value)
                yield
                assert (yield dut.rx_error) == (not history.pop(0))
                history.append(value)
        yield aligned.eq(0)
        for _ in range(12):
            yield
        assert not (yield dut.ready)
        assert (yield dut.rx_error)
        assert (yield from dut.status.read()) == 0x0b
        yield aligned.eq(1)
        for _ in range(12):
            yield
        assert (yield dut.ready)
        assert (yield from dut.status.read()) == 0x1f
        assert not (yield dut.rx_error)
        yield dut.reset.eq(1)
        for _ in range(12):
            yield
        assert not (yield dut.ready)
        assert (yield from dut.status.read()) == 0
        yield dut.reset.eq(0)
        for _ in range(20):
            yield
        assert (yield dut.ready)
        assert (yield from dut.status.read()) == 0x1f
        assert not (yield dut.rx_error)

    run_simulation(dut, {"wr_phy_rx": stimulus()},
        clocks            = {"sys": 16, "wr_phy_tx": 8, "wr_phy_rx": 8},
        special_overrides = {Instance: RawLoopback(0, valid, aligned)},
    )


# Portable Source Preparation ----------------------------------------------------------------------

def test_source_overlays_apply_to_the_pinned_checkout(tmp_path, monkeypatch):
    """Every override matches its pinned upstream source exactly once."""
    from pathlib import Path as _Path

    import pytest

    from litex_wr_nic.gateware import wr_phy

    root = _Path(__file__).resolve().parents[1]
    if not (root / "wr-cores/modules/wr_pps_gen/xwr_pps_gen.vhd").exists():
        pytest.skip("The pinned wr-cores checkout is required")

    prepared = {}

    class Platform:
        def add_source(self, filename):
            prepared.setdefault("verilog", []).append(filename)

    for name in ("wr_core_init", "patch_wr_subsystem_mux_class",
                 "patch_wr_clock_monitor_presc_cdc", "patch_wr_external_cpu_memory",
                 "patch_wr_diags_control_word"):
        monkeypatch.setattr(f"litex_wr_nic.gateware.wr_common.{name}", lambda: None)
    monkeypatch.chdir(root)
    sources = wr_phy.phy8_sources(Platform())

    # The overridden files are replaced by copies outside the shared checkout.
    copies = [s for s in sources if "/.litex-phy8/" in s]
    assert {_Path(s).name for s in copies} == {
        "uart_async_tx.vhd", "wrc_diags_dpram.vhd", "ep_timestamping_unit.vhd",
        "ep_packet_filter.vhd", "xwr_pps_gen.vhd", "gc_sync.vhd",
    }
    # Each copy differs from the upstream file it was taken from.
    for filename in wr_phy.phy8_source_overrides():
        upstream = (root / filename).read_text()
        copy = root / "wr-cores/.litex-phy8" / _Path(filename).name
        assert copy.read_text() != upstream
    # The shared checkout is untouched by the overlay.
    pps = (root / "wr-cores/modules/wr_pps_gen/xwr_pps_gen.vhd").read_text()
    assert "width_zero" not in pps
    sync = (root / "wr-cores/ip_cores/general-cores/modules/common/gc_sync.vhd").read_text()
    assert 'keep of sync1' in sync
    # The replicable copy keeps the first stage protected.
    copy = next(s for s in copies if s.endswith("gc_sync.vhd"))
    text = _Path(copy).read_text()
    assert 'keep of sync0          : signal is "true"' in text
    assert 'async_reg of sync1 : signal is "true"' in text
    assert 'attribute keep of sync1' not in text
    assert 'attribute keep_hierarchy' not in text


def aligner_run(shift, symbols):
    """Feed ``symbols`` (10-bit, bit 0 first) delayed by ``shift`` bits; return (out, cycles, dut)."""
    dut  = CommaAligner()
    bits = [0] * shift + [(w >> i) & 1 for w in symbols for i in range(10)]
    words = [sum(b << i for i, b in enumerate(bits[10*n:10*n + 10])) for n in range(len(bits) // 10)]
    out = []

    def gen():
        for n, word in enumerate(words):
            yield dut.input.eq(word)
            yield dut.valid.eq(1)
            yield
            if (yield dut.output_valid) and (yield dut.aligned):
                out.append((n, (yield dut.output)))
        assert (yield dut.position) == shift
        assert (yield dut.slip) == 9 - shift

    run_simulation(dut, gen())
    return out


def test_comma_aligner_finds_every_offset_and_reports_constant_latency():
    encoded = []
    def collect():
        enc = Encoder(lsb_first=True)
        stream = [(K(28, 5), 1), (0x50, 0)] * 8 + [(n, 0) for n in range(0, 256, 7)] + [(K(28, 5), 1), (0x50, 0)] * 4
        def gen():
            for value, k in stream:
                yield enc.d[0].eq(value)
                yield enc.k[0].eq(k)
                yield
                encoded.append((yield enc.output[0]))
            for _ in range(3):
                yield
                encoded.append((yield enc.output[0]))
        run_simulation(enc, gen())
    collect()
    encoded = encoded[3:]
    latencies = set()
    for shift in range(10):
        out = aligner_run(shift, encoded)
        values = [v for _, v in out]
        # Every aligned symbol is a symbol of the encoded stream, in order.
        starts = [i for i in range(len(encoded)) if encoded[i:i + len(values)] == values]
        assert len(starts) == 1
        start = starts[0]
        # Symbol m starts at stream bit shift + 10*m and leaves the aligner after input word n.
        n, _ = out[0]
        latency_bits = 10 * n - (shift + 10 * start)
        # WR adds the bitslide to the receive delay: latency minus slip must not depend on shift.
        latencies.add(latency_bits - (9 - shift))
    assert len(latencies) == 1


def test_fabric_aligned_phy_links_on_unaligned_stream_and_reports_slip():
    for shift in (0, 3, 9):
        platform = SimpleNamespace(devicename="GW5AST-138B",
            toolchain=SimpleNamespace(additional_tcl_commands=[]))
        dut = GW5WRPHY(platform, fabric_align=True)
        csr = " ".join(platform.toolchain.additional_tcl_commands)
        assert "upar_write_driver(0x909068,0x000001FF)" in csr
        assert "upar_write_driver(0x909068,0x000001FB)" not in csr
        dut.cd_sys = ClockDomain("sys")
        seen = []

        @passive
        def receiver():
            while True:
                if not (yield dut.rx_error):
                    seen.append(((yield dut.rx_data), (yield dut.rx_k)))
                yield

        def sender():
            for _ in range(30):
                yield dut.tx_data.eq(K(28, 5))
                yield dut.tx_k.eq(1)
                yield
                yield dut.tx_data.eq(0x50)
                yield dut.tx_k.eq(0)
                yield
            for value in range(40):
                yield dut.tx_data.eq(value)
                yield dut.tx_k.eq(0)
                yield
            yield dut.tx_data.eq(K(28, 5))
            yield dut.tx_k.eq(1)
            for _ in range(10):
                yield
            assert (yield dut.ready)
            assert (yield dut.aligner.position) == shift
            assert (yield dut.rx_bitslide) == 9 - shift
            assert any(seen[i:i+40] == [(v, 0) for v in range(40)] for i in range(len(seen)))

        run_simulation(dut, {"wr_phy_tx": sender(), "wr_phy_rx": receiver()},
            clocks            = {"sys": 16, "wr_phy_tx": 8, "wr_phy_rx": 8},
            special_overrides = {Instance: ShiftedLoopback(0, shift)},
        )


def test_word_align_patch_requires_the_expected_configuration():
    platform = SimpleNamespace(toolchain=SimpleNamespace(additional_tcl_commands=["puts {}"]))
    try:
        gw5_disable_word_align(platform, 0)
    except ValueError:
        pass
    else:
        raise AssertionError("missing configuration accepted")
