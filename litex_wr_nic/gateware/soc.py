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
from litepcie.phy.s7pciephy import S7PCIEPHY

from litex_wr_nic.gateware.nic import sram
sys.modules["liteeth.mac.sram"] = sram #  Replace Liteeth SRAM with our custom implementation.
from litex_wr_nic.gateware.nic.dma import LitePCIe2WishboneDMA
from litex_wr_nic.gateware.nic.link import LINK_SPEEDS
from litex_wr_nic.gateware.nic.mac import LiteEthPCIeMAC
from litex_wr_nic.gateware.wb_register import (CSRInterconnectRegister, PipelinedWishbone2CSR,
    replace_logic)

from litex_wr_nic.gateware.driver_table import (NIC_PCI_DEVICE_ID, reserve_driver_table,
    set_driver_table)
from litex_wr_nic.gateware.wr_core import WhiteRabbitCore, add_white_rabbit

# LiteX WR NIC SoC ---------------------------------------------------------------------------------

class LiteXWRNICSoC(SoCMini):
    csr_map = {
        # Common (0-7).
        "identifier_mem"          : 1, # The litex_nic driver reads its table there (see driver_table.py).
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
    # Register the CSR accesses in both directions (slow fabrics, 2 more cycles per access): each CSR
    # bank has its own copy of the bus, and the read data does not go straight to the bus masters.
    with_csr_register = False

    # Add CSR Bridge -------------------------------------------------------------------------------
    def add_csr_bridge(self, name="csr", origin=None, with_register=False):
        SoCMini.add_csr_bridge(self, name=name, origin=origin,
            with_register=with_register or self.with_csr_register)
        if self.with_csr_register:
            bridge = getattr(self, f"{name}_bridge")
            replace_logic(bridge, PipelinedWishbone2CSR(bridge.wishbone, bridge.csr))

    def _finalize_csr(self):
        SoCMini._finalize_csr(self)
        if self.with_csr_register:
            replace_logic(self.csr_interconnect, CSRInterconnectRegister(
                masters = list(self.csr.masters.values()),
                slaves  = self.csr_bankarray.get_buses()))

    # Driver Table ---------------------------------------------------------------------------------
    with_driver_table = False

    def finalize(self):
        if self.finalized:
            return
        SoCMini.finalize(self)
        if self.with_driver_table:
            set_driver_table(self)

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
        driver="litepcie", with_ptm=True, with_rx_header=False, with_events=False, max_pending_requests=4, msi_type="msi"):
        """PCIe NIC: LitePCIe core, one Ethernet MAC and PCIe DMA per PHY.

        - ``driver``: Linux driver of the board. ``litepcie`` (software/kernel) is built with the headers of
          the image; ``litex_nic`` (software/litex_nic) runs on all the boards made for it: it has its own
          PCI ID and reads the registers in the image (see driver_table.py). Its boards have the ring
          datapath (nic/ring_sram.py), the ones of ``litepcie`` keep the serial one (nic/sram.py).

        Only with ``litex_nic``:

        - ``with_rx_header``: write a header with the frame length before the RX frames in the host
          buffers (ETHMACn_RX_HEADER constant, see LiteEthMACSRAMWriter).
        - ``with_events``: interrupts on request and TX status in the host memory (ETHMACn_EVENTS
          constant, see LiteEthMACEvents). Off until the driver enables it.

        - ``max_pending_requests``: outstanding PCIe reads, shared by the ports.
        - ``msi_type``: of LitePCIe, the PHY has to be configured for the same one.

        ``with_ptm`` is for both: the PHYs without PTM support (Gowin) disable it."""
        if driver not in ["litepcie", "litex_nic"]:
            raise ValueError(f"Unsupported driver: {driver}")
        if driver == "litepcie" and (with_rx_header or with_events):
            raise ValueError("The RX header and the events need the litex_nic driver.")
        if driver == "litex_nic":
            # The SRAM slot logic (pending slots/clear) and the driver are 32-bit: 32 slots at most.
            for slots in [eth_ntxslots, eth_nrxslots]:
                if not (1 <= slots <= 32):
                    raise ValueError(f"Ethernet slots: {slots} not supported (1 to 32 per direction).")
            # The packet SRAMs are 64-bit, and a RX slot is only reported after its last write request with
            # 2 PHY words or more per request (see LiteEthMACSRAMWriter).
            if pcie_phy.data_width != 64:
                raise ValueError(f"PCIe PHY data width: {pcie_phy.data_width}-bit not supported (64-bit).")
            if isinstance(pcie_phy, S7PCIEPHY): # The Tang's target sets it in its SerDes configuration.
                pcie_phy.update_config({"Device_ID": f"{NIC_PCI_DEVICE_ID:04X}"})
            reserve_driver_table(self)
            self.with_driver_table = True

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
            max_pending_requests = max_pending_requests,
            data_width           = 64,
            with_dma_buffering   = False,
            with_dma_loopback    = False,
            with_dma_table       = False,
            with_ptm             = with_ptm,
            with_msi             = True,
            msi_type             = msi_type,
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
            if driver == "litex_nic":
                self.add_ethernet_pcie_mac(
                    name           = ethmac_name,
                    phy            = eth_phy,
                    phy_cd         = eth_phy_cd,
                    ntxslots       = eth_ntxslots,
                    nrxslots       = eth_nrxslots,
                    with_rx_header = with_rx_header,
                    with_events    = with_events,
                    with_timing_constraints = with_timing_constraints,
                )
                ethmac = self.get_module(ethmac_name)
                self.comb += [
                    # Ethernet <-> PCIe.
                    *ethmac.interface.connect_dma(pcie_dma),
                    # MSIs.
                    self.msis[f"{ethmac_name}_rx"].eq(ethmac.interface.sram.rx_irq),
                    self.msis[f"{ethmac_name}_tx"].eq(ethmac.interface.sram.tx_irq),
                ]
                continue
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

    # Add Ethernet MAC (PCIe) ----------------------------------------------------------------------

    def add_ethernet_pcie_mac(self, name, phy, phy_cd, ntxslots, nrxslots, with_rx_header=False,
        with_events=False, with_timing_constraints=True):
        """64-bit MAC with its SRAMs only reached by the PCIe DMAs: no SoC bus slaves.

        For the PHYs whose clock is too fast for them (mac_sys_datapath), the preamble/CRC/padding
        stages are in sys: only the CDCs and the packet FIFOs run at the PHY clocks. A PHY faster than
        sys can ask for a deeper RX CDC (mac_rx_cdc_depth words, in block RAM) to absorb its bursts,
        and for more pipelining (mac_pipelining) to close timing."""
        self.check_if_exists(name)
        ethmac = LiteEthPCIeMAC(
            phy               = phy,
            nrxslots          = nrxslots,
            ntxslots          = ntxslots,
            with_sys_datapath = getattr(phy, "mac_sys_datapath", False),
            with_rx_header    = with_rx_header,
            with_events       = with_events,
            sys_clk_freq      = self.sys_clk_freq,
            rx_cdc_depth      = getattr(phy, "mac_rx_cdc_depth", 32),
        )
        # The CDCs and packet FIFOs are still in the PHY's eth_tx/eth_rx domains.
        cds = {"eth_tx": phy_cd + "_tx", "eth_rx": phy_cd + "_rx"}
        if getattr(phy, "mac_pipelining", False):
            from litex_wr_nic.gateware.mac_pipelining import (add_mac_pipelining,
                add_resynchronized_domain)
            add_mac_pipelining(ethmac.core, rx_cdc_depth=getattr(phy, "mac_rx_cdc_depth", 32))
            for cd in cds:
                add_resynchronized_domain(self, f"{name}_{cd}", getattr(phy, f"cd_{cd}"))
                cds[cd] = f"{name}_{cd}"
        ethmac = ClockDomainsRenamer(cds)(ethmac)
        self.add_module(name=name, module=ethmac)
        self.add_constant(f"{name}_LINK_SPEED", LINK_SPEEDS[getattr(phy, "linerate", 1.25e9)])
        self.bus.add_region(name, SoCRegion(
            origin = self.mem_map.get(name, None),
            size   = (nrxslots + ntxslots)*ethmac.slot_size.constant,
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
