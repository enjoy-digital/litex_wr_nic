#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2024 Warsaw University of Technology
# Copyright (c) 2024 Enjoy-Digital <enjoy-digital.fr>
# Copyright (c) 2022 Tongchen126 <https://github.com/tongchen126>
# SPDX-License-Identifier: BSD-2-Clause

import sys

from migen import *

from litex.build    import tools
from litex.build.io import SDROutput

from litex.gen import *

from litex.soc.interconnect import wishbone

from litex.soc.integration.soc      import SoCRegion
from litex.soc.integration.soc_core import *

from litescope import LiteScopeAnalyzer

from litepcie.frontend.ptm  import PTMCapabilities, PTMRequester

from litex_wr_nic.gateware.nic import sram
sys.modules["liteeth.mac.sram"] = sram #  Replace Liteeth SRAM with our custom implementation.
from litex_wr_nic.gateware.nic.dma import LitePCIe2WishboneDMA

from litex_wr_nic.gateware.wr_core import WhiteRabbitCore, add_white_rabbit

# LiteX WR NIC SoC ---------------------------------------------------------------------------------

class LiteXWRNICSoC(SoCMini):
    csr_map = {
        # Common (0-7).
        "identifier_mem"          : 1,
        "ctrl"                    : 2,
        "leds"                    : 3,
        "clk_measurement"         : 4,

        # PCIe (8-15).
        "pcie_endpoint"           : 8,
        "pcie_msi"                : 9,
        "pcie_phy"                : 10,
        "pcie_dma0"               : 11,
        "ptm_requester"           : 12,

        # Ethernet (16-20).
        "ethmac0"                 : 16,
        "ethmac1"                 : 17,

        # White Rabbit (20-31).
        "refclk_pll"              : 20,
        "refclk_dac"              : 21,
        "dmtd_dac"                : 22,
        "rf_out_pll"              : 23,
        "sync_in_pll"             : 24,
        "time_generator"          : 25,
        "pps_in_macro_delay"      : 26,
        "pps_out_macro_delay"     : 27,
        "pps_out_coarse_delay"    : 28,
        "clk10m_macro_delay"      : 29,
        "clk10m_out_coarse_delay" : 30,
        "fine_delay"              : 31,
        "wr_cpu_bridge"           : 5,
        "wr_cpu_boot"             : 6,
        "hyperram"                : 7,
    }
    mem_map = {
        "csr"      : 0x0000_0000,
        "ethmac0"  : 0x0002_0000,
        "ethmac1"  : 0x0004_0000,
        "ethmac2"  : 0x0006_0000,
    }

    # Add White Rabbit Core ------------------------------------------------------------------------
    def add_wr_core(self, *args, **kwargs):
        return add_white_rabbit(self, *args, **kwargs)

    def add_pcie_pipe_clock_constraints(self):
        # Vivado can retain either name of an unbuffered MMCM output alias.
        # Resolve both names, and fail if neither survives. The PIPE mux's
        # 125/250 MHz modes are mutually exclusive; time each mode normally.
        phy = self.pcie_phy
        self.platform.toolchain.pre_placement_commands.add(
            "set_clock_groups -logically_exclusive "
            "-group [get_clocks -of_objects [get_nets -quiet [list {pclk125} {out125}]]] "
            "-group [get_clocks -of_objects [get_nets -quiet [list {pclk250} {out250}]]]",
            pclk125=phy.cd_pclk125.clk, out125=phy.mmcm.clkouts[4][0],
            pclk250=phy.cd_pclk250.clk, out250=phy.mmcm.clkouts[5][0],
        )

    # Add PCIe NIC ---------------------------------------------------------------------------------

    def add_pcie_nic(self, pcie_phy=None, eth_phys=[], eth_ntxslots=4, eth_nrxslots=4, with_timing_constraints=True,
        with_ptm=True):
        # The NIC's SRAM slot logic (pending slots/clear) and the driver are 32-bit: 32 slots at most.
        for slots in [eth_ntxslots, eth_nrxslots]:
            if not (1 <= slots <= 32):
                raise ValueError(f"Ethernet slots: {slots} not supported (1 to 32 per direction).")

        # PCIe MSIs.
        # ----------
        pcie_msis = {}
        for n in range(len(eth_phys)):
            pcie_msis.update({
                f"ethmac{n}_rx" : Signal(),
                f"ethmac{n}_tx" : Signal(),
            })

        # PCIe Core.
        # ----------
        self.add_pcie(name="pcie", phy=pcie_phy,
            ndmas                = len(eth_phys),
            max_pending_requests = 4,
            data_width           = 64,
            with_dma_buffering   = False,
            with_dma_loopback    = False,
            with_dma_table       = False,
            with_ptm             = with_ptm, # PHYs without PTM support (Gowin) disable it.
            with_msi             = True,
            msis                 = pcie_msis,
        )

        # Ethernet PHYs/MACs.
        # -------------------
        for n, eth_phy in enumerate(eth_phys):
            pcie_dma = self.get_module(f"pcie_dma{n}")

            # Ethernet MAC.
            # -------------
            ethmac_name = f"ethmac{n}"
            eth_phy_cd  = "eth"
            if len(eth_phys) > 1:
                eth_phy_cd = f"ethphy{n}_eth"
            if getattr(eth_phy, "mac_sys_datapath", False):
                self.add_ethernet_sys_datapath(
                    name       = ethmac_name,
                    phy        = eth_phy,
                    phy_cd     = eth_phy_cd,
                    ntxslots   = eth_ntxslots,
                    nrxslots   = eth_nrxslots,
                    with_timing_constraints = with_timing_constraints,
                )
                ethmac = self.get_module(ethmac_name)
            else:
                self.add_ethernet(
                    name       = ethmac_name,
                    phy        = eth_phy,
                    phy_cd     = eth_phy_cd,
                    data_width = 64,
                    ntxslots   = eth_ntxslots,
                    nrxslots   = eth_nrxslots,
                    with_timing_constraints = with_timing_constraints,
                )
                ethmac = self.get_module(ethmac_name)
                del self.bus.slaves[f"{ethmac_name}_tx"] # Remove from SoC bus since directly connected to PCIe.
                del self.bus.slaves[f"{ethmac_name}_rx"] # Remove from SoC bus since directly connected to PCIe.

            # RX Datapath: Ethernet (RX) -> PCIe -> Host.
            # -------------------------------------------
            align_bits = log2_int(512)
            pcie_wb2pcie_dma = LitePCIe2WishboneDMA(
                endpoint   = self.pcie_endpoint,
                dma        = pcie_dma.writer,
                data_width = 64,
                mode       = "wb2pcie",
            )
            self.add_module(name=f"pcie_wb2pcie_dma{n}", module=pcie_wb2pcie_dma)
            self.comb += [
                pcie_wb2pcie_dma.desc.valid.eq(ethmac.interface.sram.writer.start),
                ethmac.interface.sram.writer.ready.eq(pcie_wb2pcie_dma.desc.ready),
                pcie_wb2pcie_dma.desc.bus_addr.eq(ethmac.interface.sram.writer.stat_fifo.source.slot * ethmac.slot_size.constant),
                pcie_wb2pcie_dma.desc.host_addr.eq(ethmac.interface.sram.writer.pcie_host_addr),
                pcie_wb2pcie_dma.desc.length[align_bits:].eq(ethmac.interface.sram.writer.stat_fifo.source.length[align_bits:] + 1),
            ]
            self.submodules += wishbone.InterconnectPointToPoint(
                master = pcie_wb2pcie_dma.bus,
                slave  = ethmac.bus_rx,
            )

            # TX Datapath: Host -> PCIe -> Ethernet (TX).
            # -------------------------------------------
            align_bits = log2_int(512)
            pcie_pcie2wb_dma = LitePCIe2WishboneDMA(
                endpoint   = self.pcie_endpoint,
                dma        = pcie_dma.reader,
                data_width = 64,
                mode       = "pcie2wb",
            )
            self.add_module(name=f"pcie_pcie2wb_dma{n}", module=pcie_pcie2wb_dma)
            self.comb += [
                pcie_pcie2wb_dma.desc.valid.eq(ethmac.interface.sram.reader.start),
                ethmac.interface.sram.reader.ready.eq(pcie_pcie2wb_dma.desc.ready),
                pcie_pcie2wb_dma.desc.bus_addr.eq(ethmac.interface.sram.reader.cmd_fifo.source.slot * ethmac.slot_size.constant),
                pcie_pcie2wb_dma.desc.host_addr.eq(ethmac.interface.sram.reader.pcie_host_addr),
                pcie_pcie2wb_dma.desc.length[align_bits:].eq(ethmac.interface.sram.reader.cmd_fifo.source.length[align_bits:] + 1),
            ]
            self.submodules += wishbone.InterconnectPointToPoint(
                master = pcie_pcie2wb_dma.bus,
                slave  = ethmac.bus_tx,
            )

            # Connect MSIs.
            # -------------
            self.comb += [
                self.msis[f"{ethmac_name}_rx"].eq(ethmac.interface.sram.writer.pcie_irq),
                self.msis[f"{ethmac_name}_tx"].eq(ethmac.interface.sram.reader.pcie_irq),
            ]

    # Add Ethernet MAC (sys datapath) -------------------------------------------------------------

    def add_ethernet_sys_datapath(self, name, phy, phy_cd, ntxslots, nrxslots,
        with_timing_constraints = True):
        """64-bit Wishbone MAC with its preamble/CRC/padding stages in sys, for PHYs whose clock is
        too fast for them (mac_sys_datapath): only the CDCs and the packet FIFOs run at the PHY clocks.
        LiteX's add_ethernet only does that at 32-bit. Its SRAM is only reached by the PCIe DMAs: no
        SoC bus slaves."""
        from liteeth.mac import LiteEthMAC
        self.check_if_exists(name)
        ethmac = LiteEthMAC(
            phy               = phy,
            dw                = 64,
            interface         = "wishbone",
            endianness        = self.cpu.endianness,
            nrxslots          = nrxslots,
            ntxslots          = ntxslots,
            with_sys_datapath = True,
        )
        # The CDCs and packet FIFOs are still in the PHY's eth_tx/eth_rx domains.
        ethmac = ClockDomainsRenamer({
            "eth_tx": phy_cd + "_tx",
            "eth_rx": phy_cd + "_rx"})(ethmac)
        self.add_module(name=name, module=ethmac)
        self.bus.add_region(name, SoCRegion(
            origin = self.mem_map.get(name, None),
            size   = (ethmac.rx_slots.constant + ethmac.tx_slots.constant)*ethmac.slot_size.constant,
            linker = True,
            cached = False,
        ))
        if self.irq.enabled:
            self.irq.add(name, use_loc_if_exists=True)
        if with_timing_constraints:
            self.add_ethernet_timing_constraints(phy)

    # Add PCIe PTM ---------------------------------------------------------------------------------

    def add_pcie_ptm(self):
        # The PHY owns the receive tap and validates its post-synthesis wiring.
        self.pcie_ptm_sniffer = self.pcie_phy.create_ptm_sniffer()

        # PTM Capabilities.
        self.ptm_capabilities = PTMCapabilities(
            pcie_endpoint     = self.pcie_endpoint,
            requester_capable = True,
        )

        # PTM Requester.
        self.ptm_requester = PTMRequester(
            pcie_endpoint    = self.pcie_endpoint,
            pcie_ptm_sniffer = self.pcie_ptm_sniffer,
            sys_clk_freq     = self.sys_clk_freq,
        )

    # Add Sources ----------------------------------------------------------------------------------

    def add_sources(self):
        WhiteRabbitCore.add_sources(self.platform)

    # Add Probes -----------------------------------------------------------------------------------

    def add_wishbone_fabric_interface_probe(self):
       analyzer_signals = [
           self.wrf_stream2wb.bus,
           self.wrf_stream2wb.sink,
           self.wrf_stream2wb.fsm,

           self.wrf_wb2stream.bus,
           self.wrf_wb2stream.source,
           self.wrf_wb2stream.fsm,
       ]
       self.analyzer = LiteScopeAnalyzer(analyzer_signals,
           depth        = 256,
           clock_domain = "wr",
           samplerate   = int(62.5e6),
           register     = True,
           csr_csv      = "test/analyzer.csv"
       )

    def add_wishbone_slave_probe(self):
        analyzer_signals = [
            self.wb_slave_sys,
            self.wb_slave_wr,
        ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
           depth        = 256,
           clock_domain = "sys",
           samplerate   = 125e6,
           register     = True,
           csr_csv      = "test/analyzer.csv"
       )

    def add_dac_vcxo_probe(self):
        analyzer_signals = [
            self.refclk_pll._done.status,
            self.refclk_dac._current.status,
            self.dmtd_dac._current.status,
        ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 512,
            clock_domain = "wr",
            samplerate   = int(62.5e6),
            register     = True,
            csr_csv      = "test/analyzer.csv"
        )

    def add_time_pps_probe(self):
        analyzer_signals = [
            self.platform.lookup_request("pps_in"),
            self.pps_in,
            self.pps_out,
            self.pps_out_pulse,
            self.tm_link_up,
            self.tm_time_valid,
            self.tm_seconds,
            self.tm_cycles,
        ]
        if hasattr(self, "time_generator"):
            analyzer_signals += [
                self.time_generator.time_sync,
                self.time_generator.time_seconds,
                self.time_generator.time,
            ]
        self.analyzer = LiteScopeAnalyzer(analyzer_signals,
            depth        = 512,
            clock_domain = "wr",
            samplerate   = int(62.5e6),
            register     = True,
            csr_csv      = "test/analyzer.csv"
        )
