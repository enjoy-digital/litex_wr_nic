#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os

from pathlib import Path

from migen import *
from migen.genlib.cdc import MultiReg
from migen.genlib.resetsync import AsyncResetSynchronizer

from litex.gen import *

from litex.soc.interconnect.csr import CSRField, CSRStatus, CSRStorage

from litex.soc.cores.code_8b10b import Encoder, Decoder

# Portable Source Preparation ----------------------------------------------------------------------

def pps_width_replacements():
    """Track the PPS pulse-width counter's zero state in a register.

    The upstream process compares the whole 28-bit counter with zero on the
    reference clock; on GW5A that comparison does not meet 125 MHz once the
    PPS output is used. The register is set when the counter is loaded with
    zero and when it reaches one, which is the same condition one cycle
    earlier. See test/hdl/wr_pps_width_tb.vhd for the equivalence check.
    """
    return [
        ("  signal width_cntr : unsigned(27 downto 0);",
         "  signal width_cntr : unsigned(27 downto 0);\n"
         "  signal width_zero : std_logic;"),
        ("        width_cntr  <= (others => '0');",
         "        width_cntr  <= (others => '0');\n"
         "        width_zero <= '1';"),
        ("          width_cntr  <= unsigned(ppsg_cr_pwidth);",
         "          width_cntr  <= unsigned(ppsg_cr_pwidth);\n"
         "          if unsigned(ppsg_cr_pwidth) = 0 then\n"
         "            width_zero <= '1';\n"
         "          else\n"
         "            width_zero <= '0';\n"
         "          end if;"),
        ("if(width_cntr = to_unsigned(0, width_cntr'length)) then",
         "if(width_zero = '1') then"),
        ("            width_cntr <= width_cntr -1;",
         "            width_cntr <= width_cntr -1;\n"
         "            if width_cntr = 1 then\n"
         "              width_zero <= '1';\n"
         "            end if;"),
    ]

# Sources ------------------------------------------------------------------------------------------

def phy8_source_overrides():
    """Portable replacements applied to copies of the pinned WR sources."""
    return {
        # GHDL treats unspecified std_logic states as a latch. The eight
        # binary selector values are already exhaustive.
        "wr-cores/ip_cores/general-cores/modules/wishbone/wb_uart/uart_async_tx.vhd": (
            "      when others => null;", "      when others => muxbit <= '0';"),
        # GW5 DPB does not support read-first. The diagnostic RAM explicitly
        # allows don't-care read-during-write data, so write-first is valid.
        "wr-cores/modules/wrc_core/wrc_diags_dpram.vhd": (
            'g_addr_conflict_resolution => "dont_care"',
            'g_addr_conflict_resolution => "write_first"'),
        # Give the falling-edge timestamp registers a local reset register.
        "wr-cores/modules/wr_endpoint/ep_timestamping_unit.vhd": [(
            "architecture syn of ep_timestamping_unit is",
            "architecture syn of ep_timestamping_unit is\n"
            "  signal rst_n_ref_f : std_logic := '0';"), (
            "  take_f : process(clk_ref_i)\n"
            "  begin\n"
            "    if falling_edge(clk_ref_i) then\n"
            "      if rst_n_ref_i = '0' then",
            "  p_reset_f : process(clk_ref_i)\n"
            "  begin\n"
            "    if falling_edge(clk_ref_i) then\n"
            "      rst_n_ref_f <= rst_n_ref_i;\n"
            "    end if;\n"
            "  end process;\n\n"
            "  take_f : process(clk_ref_i)\n"
            "  begin\n"
            "    if falling_edge(clk_ref_i) then\n"
            "      if rst_n_ref_f = '0' then")],
        # Factor the inversion bit out of the packet-filter ALU. This avoids
        # a deep eight-way operation mux after GHDL conversion on GW5.
        "wr-cores/modules/wr_endpoint/ep_packet_filter.vhd": (
            """    case op_t is
      when "000"  => r := a and b;
      when "100"  => r := a nand b;
      when "001"  => r := a or b;
      when "101"  => r := a nor b;
      when "010"  => r := a xor b;
      when "110"  => r := a xnor b;
      when "011"  => r := a;
      when "111"  => r := not a;
      when others => null;
    end case;
    return r;""",
            """    case op_t(1 downto 0) is
      when "00" => r := a and b;
      when "01" => r := a or b;
      when "10" => r := a xor b;
      when "11" => r := a;
      when others => r := 'X';
    end case;
    return r xor op_t(2);"""),
        # Track the pulse-width counter's zero state in a register.
        "wr-cores/modules/wr_pps_gen/xwr_pps_gen.vhd": pps_width_replacements(),
        # Let the synthesizer replicate the second synchronizer stage. WR
        # resynchronizes its network reset with gc_sync and distributes it to
        # a whole clock domain; on GW5A that single kept register cannot meet
        # 125 MHz across the receive PCS. Each replica is still driven by the
        # first stage, which keeps its attributes, so the two-register
        # synchronizer and its metastability margin are unchanged, and only
        # the fan-out registers are duplicated. keep_hierarchy would prevent
        # that duplication as well.
        "wr-cores/ip_cores/general-cores/modules/common/gc_sync.vhd": [(
            '  attribute keep of sync1          : signal is "true";',
            '  -- sync1 is replicable on GW5A; see the LiteX-WR-NIC overlay.'), (
            '  attribute keep_hierarchy         : string;\n'
            '  attribute keep_hierarchy of arch : architecture is "true";',
            '  -- keep_hierarchy would prevent that replication.')],
    }


def phy8_sources(platform):
    """Portable WR logic; keep SerDes, clocking and pads out of VHDL."""
    from litex_wr_nic.gateware.wr_common import (
        wr_core_init,
        wr_core_files,
        patch_wr_subsystem_mux_class,
        patch_wr_clock_monitor_presc_cdc,
        patch_wr_external_cpu_memory,
        patch_wr_diags_control_word,
        _replace_once,
    )
    wr_core_init()
    patch_wr_subsystem_mux_class()
    patch_wr_clock_monitor_presc_cdc()
    patch_wr_external_cpu_memory()
    patch_wr_diags_control_word()
    overrides = phy8_source_overrides()
    sources = []
    for filename in wr_core_files:
        if any(part in filename for part in ("/platform/", "/board/litex_wr_nic/", "/ps_gen/")):
            continue
        # The Altera variant is ordinary inferred RTL; the Xilinx variant
        # explicitly instantiates SRLC32E for short shift registers.
        filename = filename.replace(
            "genrams/xilinx/gc_shiftreg.vhd", "genrams/altera/gc_shiftreg.vhd")
        if filename.endswith(".v"):
            platform.add_source(filename)
        else:
            if filename in overrides:
                # Keep vendor-specific changes out of the shared upstream tree.
                copy = Path("wr-cores/.litex-phy8") / Path(filename).name
                copy.parent.mkdir(parents=True, exist_ok=True)
                copy.write_bytes(Path(filename).read_bytes())
                replacements = overrides[filename]
                if isinstance(replacements, tuple):
                    replacements = [replacements]
                for before, after in replacements:
                    _replace_once(copy, before, after)
                filename = str(copy)
            sources.append(os.path.abspath(filename))
    for filename in (
        "wr_irig/wr_irig_master.vhd",
        "wr_nmea/nmea_master_regs.vhd",
        "wr_nmea/wr_nmea_master.vhd",
        "wr_nmea/xwr_nmea_master.vhd",
        "wr_auxclk_gen/auxclk_regs.vhd",
        "wr_auxclk_gen/xwr_auxclk_gen.vhd",
    ):
        sources.append(os.path.abspath("wr-cores/modules/" + filename))
    sources.append(os.path.join(
        os.path.dirname(__file__), "wr-cores/board/litex_wr_nic/xwrc_litex_phy8.vhd"))
    return sources

# Comma Aligner ------------------------------------------------------------------------------------

class CommaAligner(LiteXModule):
    """Align a raw LSB-first 10-bit stream on K28.5 and report the slip.

    ``input`` holds the bits in reception order (bit 0 first). The previous and
    current words form a 20-bit window; a K28.5 found at bit ``k`` of it gives
    the symbol boundary, and ``output`` is ``window[k:k+10]``. The pipeline
    depth does not depend on ``k``, so a symbol found at ``k`` leaves the
    aligner ``9 - k`` bits sooner than one found at bit 9: ``slip`` is that
    extra receive latency, in bit periods. A position is taken after
    ``lock_count`` commas at the same bit and dropped after as many commas
    elsewhere.
    """
    commas = (0b0101111100, 0b1010000011) # K28.5 RD-/RD+, bit 0 first.

    def __init__(self, lock_count=4):
        self.input        = Signal(10)
        self.valid        = Signal()
        self.output       = Signal(10)
        self.output_valid = Signal()
        self.aligned      = Signal()
        self.position     = Signal(4)
        self.slip         = Signal(4)

        # # #

        window  = Signal(20)
        window1 = Signal(20)
        valid1  = Signal()
        matches = Signal(10)
        self.sync += [
            If(self.valid, window.eq(Cat(window[10:], self.input))),
            window1.eq(window),
            valid1.eq(self.valid),
        ]
        self.sync += [matches[k].eq(
            Reduce("OR", [window[k:k + 10] == comma for comma in self.commas]))
            for k in range(10)]

        found     = Signal(4)
        has_comma = Signal()
        self.comb += [
            has_comma.eq(matches != 0),
            found.eq(0),
        ]
        for k in reversed(range(10)):
            self.comb += If(matches[k], found.eq(k))

        good = Signal(max=lock_count + 1)
        bad  = Signal(max=lock_count + 1)
        self.sync += If(valid1 & has_comma,
            If(found == self.position,
                bad.eq(0),
                If(good != lock_count, good.eq(good + 1)),
                If(good == lock_count - 1, self.aligned.eq(1)),
            ).Elif(~self.aligned | (bad == lock_count - 1),
                self.position.eq(found),
                self.aligned.eq(0),
                good.eq(1),
                bad.eq(0),
            ).Else(
                bad.eq(bad + 1),
            )
        )
        self.sync += [
            Case(self.position, {k: self.output.eq(window1[k:k + 10]) for k in range(10)}),
            self.output_valid.eq(valid1),
        ]
        self.comb += self.slip.eq(9 - self.position)

# Gowin WR PHY -------------------------------------------------------------------------------------

# GTR12 lane PCS register that enables the hardware word aligner (bit 2 clear). Regenerated with
# Gowin 1.9.12.02 SP2 from LiteEth's SerDes TOML with word_align_enable = false; only this write
# differs from the checked-in configuration.
_gw5_word_align_off = {
    0: ("upar_write_driver(0x909068,0x000001FB)", "upar_write_driver(0x909068,0x000001FF)"),
    1: ("upar_write_driver(0x909268,0x000001FB)", "upar_write_driver(0x909268,0x000001FF)"),
}

def gw5_disable_word_align(platform, lane):
    """Disable the GTR hardware word aligner in the SerDes configuration written at build time."""
    old, new = _gw5_word_align_off[lane]
    commands = platform.toolchain.additional_tcl_commands
    matches  = [i for i, command in enumerate(commands) if old in command]
    if len(matches) != 1:
        raise ValueError(f"GW5 SerDes configuration for lane {lane} not found.")
    commands[matches[0]] = commands[matches[0]].replace(old, new)

class GW5WRPHY(LiteXModule):
    """WR's 8-bit PCS interface on LiteEth's raw Gowin SerDes.

    The hardware comma aligner does not report its slip: across
    re-acquisitions the receive latency moves by whole bits (800 ps), which WR
    sees as a round-trip delay change. With ``fabric_align`` the hardware
    aligner is disabled and ``CommaAligner`` aligns the raw stream in fabric,
    so its slip can be reported to WR as ``rx_bitslide``
    (``control.bitslide_source``). Otherwise the latency is a fixed offset of
    the link, measured with ``control.bitslide`` and the WR receive delay.
    The FIFO occupancies, the alignment-event counters and the PHY reset
    support that measurement across re-acquisitions.
    """
    def __init__(self, platform, lane=0, fabric_align=False):
        from liteeth.phy.gw5_1000basex import GW5SerDes

        self.reset        = Signal()
        self.loopback     = Signal()
        self.tx_data      = Signal(8)
        self.tx_k         = Signal()
        self.tx_disparity = Signal()
        self.tx_error     = Signal()
        self.rx_data      = Signal(8)
        self.rx_k         = Signal()
        self.rx_error     = Signal()
        self.rx_bitslide  = Signal(4)
        self.ready        = Signal()

        self.cd_wr_phy_tx    = ClockDomain()
        self.cd_wr_phy_rx    = ClockDomain()
        self.cd_wr_phy_ready = ClockDomain()

        self.status = CSRStatus(fields=[
            CSRField("pll_lock", description="TX PLL locked."),
            CSRField("cdr_lock", description="RX CDR locked."),
            CSRField("aligned",  description="RX comma alignment acquired."),
            CSRField("rx_valid", description="Raw RX symbol valid."),
            CSRField("ready",    description="WR PHY ready; synchronized to the RX clock."),
        ])
        self.fifo_levels = CSRStatus(fields=[
            CSRField("rx", size=5, description="SerDes RX interface FIFO occupancy (words)."),
            CSRField("tx", size=5, description="SerDes TX interface FIFO occupancy (words)."),
        ])
        self.link_events = CSRStatus(fields=[
            CSRField("aligned", size=16, description="Comma alignment acquisitions since reset."),
            CSRField("lost",    size=16, description="Comma alignment losses since reset."),
        ])
        self.control = CSRStorage(fields=[
            CSRField("reset", size=1,
                description="Reset the SerDes and PCS, forcing CDR lock and comma alignment again."),
            CSRField("bitslide", size=4, offset=8,
                description="Receive bit-slip offset reported to WR, in 800 ps bit periods. "
                            "The hardware comma aligner does not report its slip; set a measured "
                            "value here, or leave it at zero and calibrate the receive delay."),
            CSRField("bitslide_source", size=2, offset=12, reset=1 if fabric_align else 0,
                values=[
                    ("``0b00``", "``bitslide`` field."),
                    ("``0b01``", "Fabric aligner slip (``9 - position``)."),
                    ("``0b10``", "Fabric aligner position."),
                ],
                description="Bitslide reported to WR; the fabric sources need ``fabric_align``."),
        ])
        self.align = CSRStatus(fields=[
            CSRField("position", size=4, description="Fabric aligner comma position (bits)."),
        ])

        # # #

        # SerDes clocks/resets.
        self.serdes = serdes = GW5SerDes(platform, lane=lane)
        if fabric_align:
            gw5_disable_word_align(platform, lane)
        self.tx_clk   = serdes.tx_clk
        self.rx_clk   = serdes.rx_clk
        self.pll_lock = serdes.pll_lock
        self.comb += [
            serdes.reset.eq(self.reset | self.control.fields.reset | ResetSignal("sys")),
            self.cd_wr_phy_tx.clk.eq(self.tx_clk),
            self.cd_wr_phy_rx.clk.eq(self.rx_clk),
            self.cd_wr_phy_ready.clk.eq(self.rx_clk),
            self.ready.eq(~self.cd_wr_phy_ready.rst),
            self.tx_error.eq(0),
        ]

        # Comma alignment: GTR hardware aligner, or fabric aligner with a known slip.
        aligned = Signal()
        if fabric_align:
            self.aligner = aligner = ClockDomainsRenamer("wr_phy_rx")(CommaAligner())
            self.comb += [
                aligner.input.eq(serdes.rx_data[:10]),
                aligner.valid.eq(serdes.rx_valid),
                aligned.eq(aligner.aligned),
            ]
            rx_symbol, rx_symbol_valid = aligner.output, aligner.output_valid
            self.specials += MultiReg(aligner.position, self.align.fields.position)
            bitslide_source = self.control.fields.bitslide_source
            self.comb += Case(bitslide_source, {
                1         : self.rx_bitslide.eq(aligner.slip),
                2         : self.rx_bitslide.eq(aligner.position),
                "default" : self.rx_bitslide.eq(self.control.fields.bitslide),
            })
        else:
            self.comb += [
                aligned.eq(serdes.aligned),
                self.rx_bitslide.eq(self.control.fields.bitslide),
            ]
            rx_symbol, rx_symbol_valid = serdes.rx_data[:10], serdes.rx_valid
        self.specials += [
            AsyncResetSynchronizer(self.cd_wr_phy_tx, serdes.reset | ~serdes.pll_lock),
            AsyncResetSynchronizer(self.cd_wr_phy_rx, serdes.reset | ~serdes.cdr_lock),
            # WR uses ready to release its RX logic. Deassert even if the
            # recovered clock stops, and release only on recovered RX edges.
            AsyncResetSynchronizer(self.cd_wr_phy_ready,
                serdes.reset | ~serdes.pll_lock | ~serdes.cdr_lock | ~aligned),
        ]

        # 8b/10b coding.
        self.encoder = encoder = ClockDomainsRenamer("wr_phy_tx")(Encoder(lsb_first=True))
        self.decoder = decoder = ClockDomainsRenamer("wr_phy_rx")(Decoder(lsb_first=True))
        self.comb += [
            encoder.d[0].eq(self.tx_data),
            encoder.k[0].eq(self.tx_k),
        ]
        self.sync.wr_phy_tx += [
            serdes.tx_data.eq(encoder.output[0]),
            self.tx_disparity.eq(encoder.disparity[0]),
        ]
        # Keep every symbol, including idle/configuration words. WR owns the PCS,
        # autonegotiation and timestamps; no LiteEth MAC or packet buffer intervenes.
        rx_valid = Signal(2)
        self.sync.wr_phy_rx += [
            decoder.input.eq(rx_symbol),
            rx_valid.eq(Cat(rx_symbol_valid & aligned, rx_valid[0])),
        ]
        self.comb += [
            self.rx_data.eq(decoder.d),
            self.rx_k.eq(decoder.k),
            self.rx_error.eq(decoder.invalid | ~rx_valid[1]),
        ]

        # Synchronize each diagnostic flag into the CSR clock domain.
        self.specials += MultiReg(
            Cat(serdes.pll_lock, serdes.cdr_lock, aligned, serdes.rx_valid, self.ready),
            Cat(self.status.fields.pll_lock, self.status.fields.cdr_lock,
                self.status.fields.aligned, self.status.fields.rx_valid, self.status.fields.ready),
        )
        # FIFO occupancies are steady once the link runs; alignment edges are
        # counted in the CSR domain from the synchronized flag.
        self.specials += MultiReg(Cat(serdes.rx_fifo_level, serdes.tx_fifo_level),
            Cat(self.fifo_levels.fields.rx, self.fifo_levels.fields.tx))
        aligned_d = Signal()
        self.sync += [
            aligned_d.eq(self.status.fields.aligned),
            If(self.status.fields.aligned & ~aligned_d,
                self.link_events.fields.aligned.eq(self.link_events.fields.aligned + 1)),
            If(~self.status.fields.aligned & aligned_d,
                self.link_events.fields.lost.eq(self.link_events.fields.lost + 1)),
        ]
