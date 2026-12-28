#
# This file is part of LiteX-WR-NIC.
#
# Copyright (c) 2026 Enjoy-Digital <enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""GW5AST-138 PCIe (Q0) and raw SerDes lanes (Q1) in one Gowin SerDes wrapper.

Gowin place and route only accepts the GTR12 quads of a design in the same module as the GTR12_UPAR
and GTR12_PMAC blocks: a Q1 quad instantiated beside the PCIe IP's wrapper (GW5APCIEPHY_Top) is
rejected pin by pin (PA2056). Gowin's flow puts all protocols of the SerDes in one wrapper, generated
by GowinModGen from a .mod file listing them.

GW5APCIEPHYQ1 regenerates GW5APCIEPHY_Top at build time with the PCIe controller on Q0 and
"Customized PHY" lanes on Q1. The PCIe part of that wrapper is the same as the LitePCIe IP's
(same quad, UPAR, PMAC, controller and arbiter instances and connections). The Q1 quad pins go
through a Customized_PHY_Top module, which Gowin's IDE would generate separately: this one is
plain wiring from its lane ports to the quad pins, the same connections as LiteEth's GW5SerDes, so
a LiteEth 1000BASE-X PCS drives the lane as it does with its own quad. The lane configuration still
comes from the SerDes configuration (csr), as with LiteEth's own quad.
"""

import os
import re
import shutil
import subprocess

from migen import *

from litepcie.phy.gw5apciephy import GW5APCIEPHY

from litex_wr_nic.gateware.gw5_drp import GW5Q1DRP

# Customized PHY lane port -> Q1 quad pin (lane L). Outputs of the module first, then its inputs.
_lane_outputs = {
    "rx_data_o"        : "Q1_FABRIC_LN{L}_RXDATA_O",
    "rx_valid_o"       : "Q1_FABRIC_LN{L}_RX_VLD_OUT",
    "rx_fifo_empty_o"  : "Q1_LANE{L}_RX_IF_FIFO_EMPTY",
    "rx_fifo_aempty_o" : "Q1_LANE{L}_RX_IF_FIFO_AEMPTY",
    "rx_fifo_rdusewd_o": "Q1_LANE{L}_RX_IF_FIFO_RDUSEWD",
    "tx_fifo_wrusewd_o": "Q1_LANE{L}_TX_IF_FIFO_WRUSEWD",
    "tx_fifo_afull_o"  : "Q1_LANE{L}_TX_IF_FIFO_AFULL",
    "tx_fifo_full_o"   : "Q1_LANE{L}_TX_IF_FIFO_FULL",
    "rx_pcs_clkout_o"  : "Q1_LANE{L}_PCS_RX_O_FABRIC_CLK",
    "tx_pcs_clkout_o"  : "Q1_LANE{L}_PCS_TX_O_FABRIC_CLK",
    "pll_lock_o"       : "Q1_FABRIC_LANE{L}_CMU_OK_O",
    "rx_cdr_lock_o"    : "Q1_FABRIC_LN{L}_PMA_RX_LOCK_O",
    "ready_o"          : "Q1_LANE{L}_ALIGN_LINK", # Comma alignment (not Gowin's ready).
    "refclk_o"         : "Q1_FABRIC_LANE{L}_CMU_CK_REF_O",
}
_lane_inputs = {
    "pma_rstn_i"       : "Q1_FABRIC_LN{L}_RSTN_I",
    "pcs_rx_rst_i"     : "Q1_LANE{L}_PCS_RX_RST",
    "pcs_tx_rst_i"     : "Q1_LANE{L}_PCS_TX_RST",
    "rx_clk_i"         : "Q1_LANE{L}_FABRIC_RX_CLK",
    "tx_clk_i"         : "Q1_LANE{L}_FABRIC_TX_CLK",
    "tx_data_i"        : "Q1_FABRIC_LN{L}_TXDATA_I",
    "tx_fifo_wren_i"   : "Q1_FABRIC_LN{L}_TX_VLD_IN",
    "rx_fifo_rden_i"   : "Q1_LANE{L}_RX_IF_FIFO_RDEN",
}
# Quad inputs that LiteEth ties low.
_quad_inputs_low = ["Q1_LANE{L}_FABRIC_C2I_CLK", "Q1_LANE{L}_CHBOND_START"]


def _modgen_mod(path, platform, lanes):
    # The part number is only recorded in the generated file's header.
    lines = [
        "-type SERDES",
        f"-path {path}/",
        "-file_type vlg",
        "-file_name gw5apciephy",
        "-mod_name GW5APCIEPHY_Top",
        "-series GW5AST",
        "-device GW5AST-138",
        "-device_version B",
        "-package FCPBGA676A",
        f"-part_number {platform.device}",
        "",
        "-protocol_module_name0 PCIE_Controller_Top",
        "-PCIE_Controller_Topprotocol_module_type pcie",
        "-PCIE_Controller_TopReferenceClockSource Q0REFCLK0",
    ] + [f"-PCIE_Controller_TopQ0Lane{n} true" for n in range(4)] + [
        "-PCIE_Controller_TopEnableMSI true",
        "-PCIE_Controller_TopLaneWidth X4",
        "-PCIE_Controller_TopEnableDRP true",
        "-protocol_module_name1 Customized_PHY_Top",
        "-Customized_PHY_Topprotocol_module_type customized",
    ] + [f"-Customized_PHY_TopQ1Lane{n} true" for n in sorted(lanes)] + [
        "-Customized_PHY_TopClock_Correction None",
        "-Customized_PHY_TopWord_Alignment false",
        "-Customized_PHY_TopRX_Channel_Bonding None",
        "-Customized_PHY_TopEnableDRP false",
        "-Customized_PHY_TopDRPPorts false",
    ]
    return "\n".join(lines) + "\n"


def customized_phy_top(wrapper):
    """Customized_PHY_Top as wiring, for the ports the generated wrapper connects."""
    widths = {name: int(msb) + 1 for msb, name in re.findall(r"wire \[(\d+):0\] (\w+);", wrapper)}
    m = re.search(r"Customized_PHY_Top Customized_PHY_Top_inst \((.*?)\);", wrapper, re.S)
    if m is None:
        raise ValueError("No Customized_PHY_Top instance in the generated wrapper.")
    ports = {}
    for port, net in re.findall(r"\.(\w+)\(([^)]*)\)", m.group(1)):
        n = re.match(r"(\w+)(\[(\d+):0\])?", net.strip())
        ports[port] = int(n.group(3)) + 1 if n.group(2) else widths.get(n.group(1), 1)
    lanes   = sorted({int(p[5]) for p in ports if p.startswith("q1_ln")})
    outputs = {}
    for lane in lanes:
        f = lambda s: s.format(L=lane)
        for port, pin in _lane_outputs.items():
            outputs[f"q1_ln{lane}_{port}"] = f(pin)
        for port, pin in _lane_inputs.items():
            outputs[f(pin)] = f"q1_ln{lane}_{port}"
        for pin in _quad_inputs_low:
            outputs[f(pin)] = None
    decls, assigns = [], []
    for port, width in ports.items():
        vector = f"[{width - 1}:0] " if width > 1 else ""
        if port in outputs:
            decls.append(f"output {vector}{port};")
            src = outputs[port]
            if src is None or src not in ports:
                assigns.append(f"assign {port} = {width}'d0;")
            else:
                assigns.append(f"assign {port} = {src};")
        elif port.startswith("q1_ln") and port.endswith("_o"):
            decls.append(f"output {vector}{port};")
            assigns.append(f"assign {port} = {width}'d0;")
        else:
            decls.append(f"input {vector}{port};")
    return "\n".join([
        "// Generated by litex_wr_nic/gateware/gw5_pcie_serdes.py: Q1 lane ports wired to the quad pins.",
        f"module Customized_PHY_Top ({', '.join(ports)});",
        *decls, *assigns,
        "endmodule",
    ]) + "\n"


class GW5APCIEPHYQ1(GW5APCIEPHY):
    """GW5APCIEPHY whose SerDes wrapper also holds Q1 lanes (add_q1_lane)."""
    def __init__(self, platform, pads, **kwargs):
        GW5APCIEPHY.__init__(self, platform, pads, **kwargs)
        self.q1_lanes = []

    def add_q1_lane(self, lane, serdes):
        """Connect a LiteEth GW5SerDes (or alike, without its own quad) to Q1 lane `lane` of the wrapper."""
        assert lane in (0, 1) and lane not in self.q1_lanes
        self.q1_lanes.append(lane)
        p = f"Customized_PHY_Top_q1_ln{lane}_"
        tx_data = serdes.tx_data # The wrapper's port is 80-bit.
        if len(tx_data) < 80:
            tx_data = Cat(tx_data, Constant(0, 80 - len(tx_data)))
        self.ip_params.update({
            f"i_{p}pma_rstn_i"        : ~serdes.reset,
            f"i_{p}pcs_rx_rst_i"      : serdes.reset,
            f"i_{p}pcs_tx_rst_i"      : serdes.reset,
            f"i_{p}tx_clk_i"          : serdes.tx_clk,
            f"i_{p}rx_clk_i"          : serdes.rx_clk,
            f"i_{p}tx_data_i"         : tx_data,
            f"i_{p}tx_fifo_wren_i"    : 1,
            f"i_{p}rx_fifo_rden_i"    : ~serdes.rx_empty,
            f"o_{p}tx_pcs_clkout_o"   : serdes.tx_clk,
            f"o_{p}rx_pcs_clkout_o"   : serdes.rx_clk,
            f"o_{p}rx_data_o"         : serdes.rx_data,
            f"o_{p}rx_valid_o"        : serdes.rx_valid,
            f"o_{p}rx_fifo_empty_o"   : serdes.rx_empty,
            f"o_{p}pll_lock_o"        : serdes.pll_lock,
            f"o_{p}rx_cdr_lock_o"     : serdes.cdr_lock,
            f"o_{p}ready_o"           : serdes.aligned,
            f"o_{p}rx_fifo_rdusewd_o" : serdes.rx_fifo_level,
            f"o_{p}tx_fifo_wrusewd_o" : serdes.tx_fifo_level,
        })

    def add_q1_drp(self):
        """CSR access to the Q1 registers, through the PCIe controller's DRP port (see gw5_drp.py)."""
        drp = GW5Q1DRP(cd="crg_pcie") # Clock of the controller, not reset by PERST#.
        p   = "PCIE_Controller_Top_pcie_tl_drp_"
        self.ip_params.update({
            f"i_{p}addr_i"     : drp.drp_addr,
            f"i_{p}wrdata_i"   : drp.drp_wdata,
            f"i_{p}strb_i"     : Constant(0xff, 8),
            f"i_{p}wr_i"       : drp.drp_wr,
            f"i_{p}rd_i"       : drp.drp_rd,
            f"o_{p}ready_o"    : drp.drp_ready,
            f"o_{p}rd_valid_o" : drp.drp_rvalid,
            f"o_{p}rddata_o"   : drp.drp_rdata,
        })
        return drp

    def do_finalize(self):
        GW5APCIEPHY.do_finalize(self)
        if not self.q1_lanes:
            return
        # Regenerate the wrapper with the Q1 lanes, in place of the IP's PCIe-only one.
        gw_sh = shutil.which("gw_sh")
        if gw_sh is None:
            raise OSError("GowinModGen (next to gw_sh, in PATH) is needed for PCIe with Q1 lanes.")
        ide = os.path.dirname(os.path.dirname(os.path.realpath(gw_sh)))
        out = os.path.join(os.path.abspath(self.platform.output_dir), "gw5apciephy_q1")
        os.makedirs(out, exist_ok=True)
        mod = os.path.join(out, "gw5apciephy.mod")
        with open(mod, "w") as f:
            f.write(_modgen_mod(out, self.platform, self.q1_lanes))
        env = dict(os.environ)
        env["LD_LIBRARY_PATH"] = os.path.join(ide, "lib") + ":" + env.get("LD_LIBRARY_PATH", "")
        subprocess.run([os.path.join(ide, "bin", "GowinModGen"), "-do", mod],
            cwd=out, env=env, check=True)
        with open(os.path.join(out, "gw5apciephy.v")) as f:
            wrapper = f.read()
        with open(os.path.join(out, "customized_phy_top.v"), "w") as f:
            f.write(customized_phy_top(wrapper))
        sources = self.platform.sources
        for i, (filename, *rest) in enumerate(sources):
            if filename.endswith(os.path.join("gw5apciephy", f"gw5apciephyx{self.nlanes}", "gw5apciephy.v")):
                sources[i] = (os.path.join(out, "gw5apciephy.v"), *rest)
                break
        else:
            raise ValueError("GW5APCIEPHY wrapper source not found.")
        self.platform.add_source(os.path.join(out, "customized_phy_top.v"))
